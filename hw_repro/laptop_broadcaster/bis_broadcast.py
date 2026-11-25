#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Minimal BIS broadcaster driven over raw HCI (HCI user channel).

Starts an extended + periodic advertising set named BIS-REPRO and a one-BIS, unencrypted BIG, and
keeps it running until Ctrl-C (or --duration). No ISO data is sent: the BIG itself is all the
receiver needs to get a BIS connection object.

It talks to the controller directly, so BlueZ must not be using the adapter:

    sudo systemctl stop bluetooth        # or: sudo btmgmt -i hci0 power off
    sudo hciconfig hci0 down
    sudo python3 bis_broadcast.py --dev 0

This takes the adapter away from the desktop Bluetooth stack while it runs (mouse, headset...).
Start it again afterwards with: sudo systemctl start bluetooth

Not run against a real controller by the author of this file. Use --selftest to check the packet
encoding without hardware.
"""

import argparse
import ctypes
import os
import select
import signal
import socket
import struct
import sys
import time

AF_BLUETOOTH = 31
BTPROTO_HCI = 1
HCI_CHANNEL_USER = 1


def opcode(ogf, ocf):
    return (ogf << 10) | ocf


OP_RESET = opcode(0x03, 0x0003)
OP_SET_EVENT_MASK = opcode(0x03, 0x0001)
OP_LE_SET_EVENT_MASK = opcode(0x08, 0x0001)
OP_LE_READ_LOCAL_FEATURES = opcode(0x08, 0x0003)
OP_LE_READ_BUFFER_SIZE_V2 = opcode(0x08, 0x0060)
OP_LE_SET_HOST_FEATURE = opcode(0x08, 0x0074)
OP_LE_SET_ADV_SET_RANDOM_ADDR = opcode(0x08, 0x0035)
OP_LE_SET_EXT_ADV_PARAMS = opcode(0x08, 0x0036)
OP_LE_SET_EXT_ADV_DATA = opcode(0x08, 0x0037)
OP_LE_SET_EXT_ADV_ENABLE = opcode(0x08, 0x0039)
OP_LE_SET_PER_ADV_PARAMS = opcode(0x08, 0x003E)
OP_LE_SET_PER_ADV_ENABLE = opcode(0x08, 0x0040)
OP_LE_TERMINATE_BIG = opcode(0x08, 0x006A)
OP_LE_CREATE_BIG = opcode(0x08, 0x0068)  # 0x006B is LE BIG Create Sync (receiver side)

EVT_CMD_COMPLETE = 0x0E
EVT_CMD_STATUS = 0x0F
EVT_LE_META = 0x3E
SUBEVT_BIG_COMPLETE = 0x1B
SUBEVT_BIG_TERMINATE = 0x1C

ADV_HANDLE = 0
BIG_HANDLE = 0


def say(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


def u24(value):
    return struct.pack("<I", value)[:3]


# ---- Command parameter encoding ---------------------------------------------------------------


def ext_adv_params(handle, interval_ms, own_addr_type):
    interval = int(interval_ms / 0.625)
    params = (
        bytes([handle])
        + struct.pack("<H", 0x0000)  # Properties: non-connectable, non-scannable, extended
        + u24(interval)  # Primary interval min
        + u24(interval)  # Primary interval max
        + bytes([0x07])  # All three primary channels
        + bytes([own_addr_type, 0x00])  # Own address type, peer address type
        + bytes(6)  # Peer address
        + bytes([0x00])  # Filter policy
        + bytes([0x7F])  # TX power: no preference
        + bytes([0x01])  # Primary PHY: LE 1M
        + bytes([0x00])  # Secondary max skip
        + bytes([0x01])  # Secondary PHY: LE 1M
        + bytes([0x00])  # SID
        + bytes([0x00])  # Scan request notification disabled
    )
    assert len(params) == 25
    return params


def adv_set_random_addr(handle, addr):
    assert len(addr) == 6
    return bytes([handle]) + addr


def ext_adv_data(handle, name):
    ad = bytes([len(name) + 1, 0x09]) + name.encode()  # Complete local name
    params = bytes([handle, 0x03, 0x01, len(ad)]) + ad  # Complete data, no fragmentation
    assert len(params) == 4 + len(ad)
    return params


def per_adv_params(handle, interval_ms):
    interval = int(interval_ms / 1.25)
    params = bytes([handle]) + struct.pack("<HHH", interval, interval, 0x0000)
    assert len(params) == 7
    return params


def per_adv_enable(handle, enable):
    return bytes([0x01 if enable else 0x00, handle])


def ext_adv_enable(handle, enable):
    if not enable:
        return bytes([0x00, 0x00])  # Disable all sets
    params = bytes([0x01, 0x01, handle]) + struct.pack("<H", 0) + bytes([0])
    assert len(params) == 6
    return params


def create_big(big_handle, adv_handle, sdu_interval_us, max_sdu, latency_ms, rtn, phy_mask,
               packing=0, framing=0):
    params = (
        bytes([big_handle, adv_handle, 1])  # One BIS
        + u24(sdu_interval_us)
        + struct.pack("<HH", max_sdu, latency_ms)
        + bytes([rtn, phy_mask, packing, framing, 0x00])  # RTN, PHY, packing, framing, unencrypted
        + bytes(16)  # Broadcast code
    )
    assert len(params) == 31
    return params


def terminate_big(big_handle, reason):
    return bytes([big_handle, reason])


# ---- HCI transport ----------------------------------------------------------------------------


class BigRejected(RuntimeError):
    """The controller rejected every BIG parameter combination that was tried."""


class Hci:
    trace = False

    def __init__(self, dev):
        self.pending = []  # Events seen while waiting for a command response
        self.sock = socket.socket(AF_BLUETOOTH, socket.SOCK_RAW | socket.SOCK_CLOEXEC, BTPROTO_HCI)

        class SockaddrHci(ctypes.Structure):
            _fields_ = [
                ("hci_family", ctypes.c_ushort),
                ("hci_dev", ctypes.c_ushort),
                ("hci_channel", ctypes.c_ushort),
            ]

        addr = SockaddrHci(AF_BLUETOOTH, dev, HCI_CHANNEL_USER)
        libc = ctypes.CDLL("libc.so.6", use_errno=True)
        if libc.bind(self.sock.fileno(), ctypes.byref(addr), ctypes.sizeof(addr)) != 0:
            err = ctypes.get_errno()
            raise OSError(
                err,
                f"bind to hci{dev} user channel failed: {os.strerror(err)} "
                "(is the adapter down and not in use by bluetoothd?)",
            )

    def read_event(self, timeout):
        ready, _, _ = select.select([self.sock], [], [], timeout)
        if not ready:
            return None
        data = self.sock.recv(1024)
        if self.trace:
            print(f"  < {data.hex()}", flush=True)
        if len(data) < 3 or data[0] != 0x04:
            return self.read_event(timeout)
        return data[1], data[3 : 3 + data[2]]

    def send(self, op, params):
        pkt = b"\x01" + struct.pack("<HB", op, len(params)) + params
        if self.trace:
            print(f"  > {pkt.hex()}", flush=True)
        self.sock.send(pkt)

    def command(self, op, params=b"", timeout=3.0):
        self.send(op, params)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            evt = self.read_event(max(0.0, deadline - time.monotonic()))
            if evt is None:
                break
            code, data = evt
            if code == EVT_CMD_COMPLETE and struct.unpack_from("<H", data, 1)[0] == op:
                return data[3] if len(data) > 3 else 0
            if code == EVT_CMD_STATUS and struct.unpack_from("<H", data, 2)[0] == op:
                return data[0]
            self.pending.append(evt)
        raise TimeoutError(f"no response to opcode 0x{op:04x}")

    def command_response(self, op, params=b"", timeout=3.0):
        """Like command(), but returns the Command Complete return parameters (status first)."""
        self.send(op, params)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            evt = self.read_event(max(0.0, deadline - time.monotonic()))
            if evt is None:
                break
            code, data = evt
            if code == EVT_CMD_COMPLETE and struct.unpack_from("<H", data, 1)[0] == op:
                return data[3:]
            self.pending.append(evt)
        return None

    def wait_le_event(self, subevent, timeout):
        for i, (code, data) in enumerate(self.pending):
            if code == EVT_LE_META and data and data[0] == subevent:
                del self.pending[i]
                return data
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            evt = self.read_event(max(0.0, deadline - time.monotonic()))
            if evt is None:
                break
            code, data = evt
            if code == EVT_LE_META and data and data[0] == subevent:
                return data
        return None


STATUS_NAMES = {
    0x01: "Unknown HCI Command",
    0x0C: "Command Disallowed",
    0x11: "Unsupported Feature or Parameter Value",
    0x12: "Invalid HCI Command Parameters",
    0x1F: "Unspecified Error",
    0x42: "Unknown Advertising Identifier",
}


def status_str(status):
    return f"0x{status:02x} ({STATUS_NAMES.get(status, 'see Core spec Vol 1 Part F')})"


def check(status, what):
    if status != 0:
        raise RuntimeError(f"{what} failed with HCI status {status_str(status)}")


# ---- Main flow --------------------------------------------------------------------------------


def run(args):
    Hci.trace = args.trace
    hci = Hci(args.dev)
    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append(True))
    signal.signal(signal.SIGTERM, lambda *_: stop.append(True))

    check(hci.command(OP_RESET), "Reset")
    check(hci.command(OP_SET_EVENT_MASK, bytes.fromhex("ffffffffffff3f20")), "Set Event Mask")
    # All events up to and including LE BIG Complete (subevent 0x1B -> bit 26)
    check(hci.command(OP_LE_SET_EVENT_MASK, bytes.fromhex("ffffffff00000000")), "LE Set Event Mask")

    # ISO needs the host to declare "Isochronous Channels (Host Support)" (LE feature bit 32), and
    # HCI Reset clears it. Controllers may reject ISO commands without it.
    status = hci.command(OP_LE_SET_HOST_FEATURE, bytes([32, 1]))
    print(f"LE Set Host Feature (Isochronous Channels): status {status_str(status)}", flush=True)

    rsp = hci.command_response(OP_LE_READ_LOCAL_FEATURES)
    if rsp is not None and len(rsp) >= 9:
        features = int.from_bytes(rsp[1:9], "little")
        print(
            "Controller LE features: "
            f"Isochronous Broadcaster={bool(features >> 30 & 1)}, "
            f"Synchronized Receiver={bool(features >> 31 & 1)}",
            flush=True,
        )
        if not features >> 30 & 1:
            print("WARNING: the controller does not report Isochronous Broadcaster support", flush=True)

    rsp = hci.command_response(OP_LE_READ_BUFFER_SIZE_V2)
    if rsp is not None and len(rsp) >= 7 and rsp[0] == 0:
        iso_len, iso_num = struct.unpack_from("<HB", rsp, 4)
        print(f"Controller ISO buffers: {iso_num} x {iso_len} octets", flush=True)
        if iso_len == 0 or iso_num == 0:
            print("WARNING: no ISO buffers reported, the controller cannot run a BIG", flush=True)
    else:
        print(f"LE Read Buffer Size [v2] gave no usable answer: {rsp.hex() if rsp else None}", flush=True)

    own_addr_type = 0x01  # Random: not every adapter has a usable public address
    check(
        hci.command(OP_LE_SET_EXT_ADV_PARAMS, ext_adv_params(ADV_HANDLE, args.adv_interval_ms, own_addr_type)),
        "LE Set Extended Advertising Parameters",
    )
    check(
        hci.command(
            OP_LE_SET_ADV_SET_RANDOM_ADDR,
            adv_set_random_addr(ADV_HANDLE, bytes.fromhex("1122334455c6")),  # Static random
        ),
        "LE Set Advertising Set Random Address",
    )
    check(hci.command(OP_LE_SET_EXT_ADV_DATA, ext_adv_data(ADV_HANDLE, args.name)), "LE Set Extended Advertising Data")
    check(
        hci.command(OP_LE_SET_PER_ADV_PARAMS, per_adv_params(ADV_HANDLE, args.per_interval_ms)),
        "LE Set Periodic Advertising Parameters",
    )

    def start_adv():
        check(hci.command(OP_LE_SET_PER_ADV_ENABLE, per_adv_enable(ADV_HANDLE, True)), "Periodic Advertising Enable")
        check(hci.command(OP_LE_SET_EXT_ADV_ENABLE, ext_adv_enable(ADV_HANDLE, True)), "Extended Advertising Enable")

    def start_big():
        # Different controllers accept different BIG parameters, so try a few combinations
        def uniq(values):
            return list(dict.fromkeys(values))

        tried = 0
        statuses = set()
        for framing in (0,):
            for max_sdu in uniq([args.max_sdu]):
                for phy in uniq([args.phy_mask, 0x02, 0x01]):
                    for latency in uniq([args.latency_ms, 10, 40, 65]):
                        for rtn in uniq([args.rtn, 1, 3]):
                            desc = (
                                f"framing={framing} max_sdu={max_sdu} phy_mask=0x{phy:02x} "
                                f"latency={latency}ms rtn={rtn}"
                            )
                            params = create_big(
                                BIG_HANDLE, ADV_HANDLE, args.sdu_interval_us, max_sdu, latency,
                                rtn, phy, framing=framing,
                            )
                            status = hci.command(OP_LE_CREATE_BIG, params)
                            tried += 1
                            if status != 0:
                                statuses.add(status)
                                if args.verbose:
                                    print(f"  rejected {status_str(status)}: {desc}", flush=True)
                                if status not in (0x11, 0x12):
                                    raise RuntimeError(f"LE Create BIG {status_str(status)} with {desc}")
                                continue
                            say(f"LE Create BIG accepted with {desc}")
                            return
        names = ", ".join(status_str(v) for v in sorted(statuses))
        raise BigRejected(f"all {tried} BIG parameter combinations were rejected ({names})")

    def wait_big_complete():
        # Some controllers only complete the BIG once periodic advertising is running
        evt = hci.wait_le_event(SUBEVT_BIG_COMPLETE, 15.0)
        if evt is None:
            raise RuntimeError("no LE BIG Complete event within 15 s, even with advertising running")
        if evt[1] != 0:
            raise RuntimeError(f"LE BIG Complete {status_str(evt[1])}")
        say("BIG created")

    if args.no_big:
        # Only advertise (extended + periodic), no BIG: shows whether the receiver can sync to PA
        start_adv()
        say(f'Broadcasting "{args.name}" without a BIG (periodic advertising only). Ctrl-C to stop.')
        end = time.monotonic() + args.duration if args.duration else None
        while not stop and (end is None or time.monotonic() < end):
            hci.read_event(0.5)
        say("Stopping...")
        hci.command(OP_LE_SET_PER_ADV_ENABLE, per_adv_enable(ADV_HANDLE, False))
        hci.command(OP_LE_SET_EXT_ADV_ENABLE, ext_adv_enable(ADV_HANDLE, False))
        return

    if args.enable_first:
        start_adv()
        start_big()
    else:
        # Same order as the Zephyr bsim test: create the BIG, then start advertising
        try:
            start_big()
        except BigRejected as exc:
            print(f"{exc}\nRetrying with advertising enabled first", flush=True)
            start_adv()
            start_big()
        else:
            start_adv()
    wait_big_complete()

    say(f'Broadcasting "{args.name}" with one BIS. Ctrl-C to stop.')
    end = time.monotonic() + args.duration if args.duration else None
    while not stop and (end is None or time.monotonic() < end):
        hci.read_event(0.5)  # Drain events

    say("Stopping...")
    try:
        hci.command(OP_LE_TERMINATE_BIG, terminate_big(BIG_HANDLE, 0x13))
        hci.wait_le_event(SUBEVT_BIG_TERMINATE, 5.0)
        hci.command(OP_LE_SET_EXT_ADV_ENABLE, ext_adv_enable(ADV_HANDLE, False))
    except Exception as exc:  # Best effort
        print(f"Cleanup problem: {exc}", file=sys.stderr)


def selftest():
    assert len(ext_adv_params(0, 100, 1)) == 25
    assert ext_adv_params(0, 100, 1)[3:6] == u24(160)
    assert ext_adv_data(0, "BIS-REPRO") == bytes([0, 3, 1, 11, 10, 9]) + b"BIS-REPRO"
    assert per_adv_params(0, 100) == bytes([0]) + struct.pack("<HHH", 80, 80, 0)
    assert len(create_big(0, 0, 10000, 100, 20, 2, 2)) == 31
    assert create_big(0, 0, 10000, 100, 20, 2, 2)[3:6] == u24(10000)
    assert ext_adv_enable(0, True) == bytes([1, 1, 0, 0, 0, 0])
    assert terminate_big(0, 0x13) == bytes([0, 0x13])
    assert OP_LE_CREATE_BIG == 0x2068 and OP_LE_TERMINATE_BIG == 0x206A
    assert OP_LE_SET_EXT_ADV_PARAMS == 0x2036 and OP_RESET == 0x0C03
    print("selftest ok")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--dev", type=int, default=0, help="HCI device index (hciN)")
    parser.add_argument("--name", default="BIS-REPRO", help="advertised name, must match the receiver")
    parser.add_argument("--duration", type=float, default=0, help="stop after this many seconds (0 = until Ctrl-C)")
    parser.add_argument("--adv-interval-ms", type=float, default=100)
    parser.add_argument("--per-interval-ms", type=float, default=100)
    parser.add_argument("--sdu-interval-us", type=int, default=10000)
    parser.add_argument("--max-sdu", type=int, default=100)
    parser.add_argument("--latency-ms", type=int, default=20)
    parser.add_argument("--rtn", type=int, default=2)
    parser.add_argument("--phy-mask", type=lambda v: int(v, 0), default=0x02, help="BIG PHY mask: 1=1M, 2=2M, 4=Coded")
    parser.add_argument("--enable-first", action="store_true", help="enable advertising before creating the BIG")
    parser.add_argument("--no-big", action="store_true", help="advertise only, do not create a BIG (diagnostic)")
    parser.add_argument("--trace", action="store_true", help="hex-dump every HCI packet sent and received")
    parser.add_argument("--verbose", action="store_true", help="print every rejected BIG parameter combination")
    parser.add_argument("--selftest", action="store_true", help="check packet encoding and exit")
    args = parser.parse_args()

    if args.selftest:
        selftest()
        return
    run(args)


if __name__ == "__main__":
    main()
