# ISO RX buffer leak (issue #126761): real-hardware reproducer

This directory is for demonstration only. It is not a Zephyr test, it is not run by CI, and it is
not meant to be merged. The upstream test is the BabbleSim one,
`tests/bsim/bluetooth/host/iso/bis` (`receiver_rx_start_leak`).

It shows that the leak found in #126761 also happens on real hardware, with a real BIG: when a BIG
sync ends while a BIS holds a Start fragment (`iso->rx != NULL`), `cleanup_big()` drops the last
reference to the BIS connection object, and the ISO RX buffer is never returned to the pool,
because the BIS never reaches `BT_CONN_DISCONNECTED` and `bt_conn_reset_rx_state()` never runs.

## Contents

| Directory | What it is |
|-----------|------------|
| `xiao_receiver/` | Zephyr BIS receiver app (Seeed XIAO nRF54LM20A). Syncs to the BIG, injects a Start fragment, ends the BIG sync, and checks the ISO RX pool. |
| `laptop_broadcaster/` | Python script that makes a laptop's Bluetooth controller broadcast a one-BIS BIG over raw HCI (BlueZ HCI user channel). |

## Setup used

* Receiver: Seeed XIAO nRF54LM20A (`xiao_nrf54lm20a/nrf54lm20a/cpuapp`), Zephyr controller, Zephyr
  `v4.4.0-23796-ga6889695ccaa`, console on the USB CDC port (115200).
* Broadcaster: a laptop with a BlueZ stack and an ISO-capable controller, driven over raw HCI.

## 1. Laptop (broadcaster)

The script talks to the controller directly, so BlueZ must release the adapter. This disconnects
Bluetooth mice and headsets while it runs.

    sudo systemctl stop bluetooth
    sudo hciconfig hci0 down
    sudo python3 laptop_broadcaster/bis_broadcast.py --dev 0

Wait for `BIG created` and `Broadcasting "BIS-REPRO" with one BIS. Ctrl-C to stop.` Leave it
running. Afterwards: `sudo systemctl start bluetooth`.

Useful options: `--trace` (hex-dump all HCI traffic), `--verbose` (print rejected BIG parameter
combinations), `--no-big` (periodic advertising only, to check that the receiver can sync at all).
The script tries several BIG parameter combinations because controllers differ in what they accept.
Do not change its ordering of commands without testing; it was tuned against one controller.

## 2. XIAO (receiver)

From the Zephyr tree:

    west build -b xiao_nrf54lm20a/nrf54lm20a/cpuapp -d build_hw hw_repro/xiao_receiver -p
    west flash -d build_hw

Open the serial console and read the `RESULT:` line.

| Mode | Build option | What it does |
|------|--------------|--------------|
| 0 | (default) | Inject, then you Ctrl-C the laptop script. Tests the BIG Sync Lost path. |
| 1 | `-- -DEXTRA_CONF_FILE=mode1.conf` | Inject, then the app calls `bt_iso_big_terminate()`. Tests the application-thread path. |

Mode 0 sequence: the receiver finds `BIS-REPRO`, syncs to the PA and the BIG, checks that all 4 ISO
RX buffers are free, injects the Start fragment (50 octets announced, 10 delivered), checks that 3
are free, prints `Now stop the broadcast on the laptop`, and waits. After you Ctrl-C the script the
BIS is disconnected (reason `0x13`) and the receiver counts the free buffers again.

## Result

| Mode | Build | Free buffers: before, fragment held, after | Result |
|------|-------|--------------------------------------------|--------|
| 0 (Sync Lost, BIS disconnected with reason `0x13`) | Without the fix | 4, 3, **3** | `RESULT: FAIL - ISO RX buffer leaked` |
| 0 | With `bt_conn_reset_rx_state(bis->iso);` in `cleanup_big()` | 4, 3, **4** | `RESULT: PASS - no ISO RX buffer leaked` |
| 1 (`bt_iso_big_terminate()`, reason `0x16`) | Without the fix | 4, 3, **3** | `RESULT: FAIL - ISO RX buffer leaked` |
| 1 | With the fix | 4, 3, **4** | `RESULT: PASS - no ISO RX buffer leaked` |

The same numbers as the BabbleSim test.

## Caveats

* The injection is synthetic. A Zephyr controller does not send a lone Start fragment, so the app
  calls `bt_hci_recv()` itself. This shows that the host leaks the buffer when a BIG ends during
  reassembly, not that a given controller sends such a fragment today.
* Both modes have been run on hardware, with and without the fix.
* This does not exercise the possible race between `bt_iso_big_terminate()` and the host RX thread.
* No ISO data path is set up, so no real SDUs are received.
* The broadcaster name must match `CONFIG_REPRO_BROADCAST_NAME` (default `BIS-REPRO`) and the BIG
  must be unencrypted.
* If the receiver floods the console, do not enable `CONFIG_BT_LOG_LEVEL_DBG`: it turns on debug
  output for every Bluetooth module, controller included. `CONFIG_BT_ISO_LOG_LEVEL_DBG` is enough.
* PA sync failures with reason `0x3e` mean the sync could not be established. The laptop script
  first needs to be at `Broadcasting ...`, and `--no-big` helps to tell a PA problem from a BIG
  problem.
