/*
 * BIS receiver that reproduces the ISO RX buffer leak on real hardware.
 *
 * Syncs to a broadcaster (see ../laptop_broadcaster), injects the first fragment of an SDU for the
 * BIS into the host as if it came from the controller, and then ends the BIG sync. If the host does
 * not reset the BIS RX state when it cleans up the BIG, one ISO RX buffer stays allocated.
 *
 * CONFIG_REPRO_MODE:
 *   0  The broadcaster ends the BIG (stop the laptop script) -> BIG Sync Lost path.
 *   1  This application calls bt_iso_big_terminate()          -> application thread path.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/bluetooth.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/buf.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/bluetooth/iso.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(repro, LOG_LEVEL_INF);

#define SDU_LEN  50U /* Announced SDU length of the injected packet */
#define FRAG_LEN 10U /* Octets of it that are actually delivered (the rest never arrives) */

#define PA_SYNC_INTERVAL_TO_TIMEOUT_RATIO 5U

static const struct device *const hci_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_bt_hci));

static struct bt_iso_chan iso_chan;

static K_SEM_DEFINE(sem_found, 0, 1);
static K_SEM_DEFINE(sem_pa_synced, 0, 1);
static K_SEM_DEFINE(sem_biginfo, 0, 1);
static K_SEM_DEFINE(sem_bis_up, 0, 1);
static K_SEM_DEFINE(sem_bis_down, 0, 1);

static atomic_t scan_done;
static bt_addr_le_t found_addr;
static uint8_t found_sid;
static uint16_t found_interval;
static bool biginfo_encrypted;

/* printk() is used as well as LOG: it does not go through the deferred logger, so it still
 * shows up if the application faults shortly afterwards.
 */
static void report(bool pass, const char *what)
{
	printk("RESULT: %s - %s\n", pass ? "PASS" : "FAIL", what);
	if (pass) {
		LOG_INF("RESULT: PASS - %s", what);
	} else {
		LOG_ERR("RESULT: FAIL - %s", what);
	}
}

/* ---- ISO buffer pool helpers ---------------------------------------------------------------- */

/* Count the free buffers in the ISO RX pool by draining it and putting everything back */
static size_t count_free_iso_rx_bufs(void)
{
	struct net_buf *bufs[CONFIG_BT_ISO_RX_BUF_COUNT];
	size_t cnt = 0U;

	while (cnt < ARRAY_SIZE(bufs)) {
		bufs[cnt] = bt_buf_get_rx(BT_BUF_ISO_IN, K_NO_WAIT);
		if (bufs[cnt] == NULL) {
			break;
		}
		cnt++;
	}

	for (size_t i = 0U; i < cnt; i++) {
		net_buf_unref(bufs[i]);
	}

	return cnt;
}

/* Inject the first fragment (PB_Flag = Start) of an SDU for the BIS, as if it came from the
 * controller. The SDU is announced as SDU_LEN octets, but only FRAG_LEN are delivered.
 */
static int inject_start_fragment(uint16_t handle)
{
	static const uint8_t data[FRAG_LEN] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9};
	struct bt_hci_iso_hdr hdr;
	struct bt_hci_iso_sdu_hdr sdu_hdr;
	struct net_buf *buf;

	buf = bt_buf_get_rx(BT_BUF_ISO_IN, K_NO_WAIT);
	if (buf == NULL) {
		return -ENOMEM;
	}

	hdr.handle = sys_cpu_to_le16(bt_iso_handle_pack(handle, BT_ISO_START, 0));
	hdr.len = sys_cpu_to_le16(sizeof(sdu_hdr) + sizeof(data));
	sdu_hdr.sn = sys_cpu_to_le16(0U);
	sdu_hdr.slen = sys_cpu_to_le16(bt_iso_pkt_len_pack(SDU_LEN, BT_ISO_DATA_VALID));

	net_buf_add_mem(buf, &hdr, sizeof(hdr));
	net_buf_add_mem(buf, &sdu_hdr, sizeof(sdu_hdr));
	net_buf_add_mem(buf, data, sizeof(data));

	bt_hci_recv(hci_dev, buf);

	return 0;
}

/* ---- ISO channel ---------------------------------------------------------------------------- */

static void iso_recv(struct bt_iso_chan *chan, const struct bt_iso_recv_info *info,
		     struct net_buf *buf)
{
	/* No data path is set up, so this is not expected */
	LOG_WRN("Unexpected ISO data (len %u)", buf->len);
}

static void iso_connected(struct bt_iso_chan *chan)
{
	LOG_INF("BIS connected");
	k_sem_give(&sem_bis_up);
}

static void iso_disconnected(struct bt_iso_chan *chan, uint8_t reason)
{
	LOG_INF("BIS disconnected (reason 0x%02x)", reason);
	k_sem_give(&sem_bis_down);
}

static struct bt_iso_chan_ops iso_ops = {
	.recv = iso_recv,
	.connected = iso_connected,
	.disconnected = iso_disconnected,
};

static struct bt_iso_chan_io_qos iso_rx = {
	.sdu = CONFIG_BT_ISO_RX_MTU,
};

static struct bt_iso_chan_qos iso_qos = {
	.rx = &iso_rx,
};

/* ---- Scan and PA sync ----------------------------------------------------------------------- */

static bool ad_name_matches(struct bt_data *data, void *user_data)
{
	bool *match = user_data;

	if ((data->type == BT_DATA_NAME_COMPLETE || data->type == BT_DATA_NAME_SHORTENED ||
	     data->type == BT_DATA_BROADCAST_NAME) &&
	    data->data_len == strlen(CONFIG_REPRO_BROADCAST_NAME) &&
	    memcmp(data->data, CONFIG_REPRO_BROADCAST_NAME, data->data_len) == 0) {
		*match = true;
		return false;
	}

	return true;
}

static void scan_recv(const struct bt_le_scan_recv_info *info, struct net_buf_simple *ad)
{
	bool match = false;

	if (atomic_get(&scan_done) || info->interval == 0U) {
		/* Already found one, or not a periodic advertiser */
		return;
	}

	bt_data_parse(ad, ad_name_matches, &match);
	if (!match) {
		return;
	}

	atomic_set(&scan_done, 1);
	bt_addr_le_copy(&found_addr, info->addr);
	found_sid = info->sid;
	found_interval = info->interval;
	k_sem_give(&sem_found);
}

static void pa_synced(struct bt_le_per_adv_sync *sync, struct bt_le_per_adv_sync_synced_info *info)
{
	LOG_INF("PA synced");
	k_sem_give(&sem_pa_synced);
}

static void pa_term(struct bt_le_per_adv_sync *sync, const struct bt_le_per_adv_sync_term_info *info)
{
	LOG_WRN("PA sync terminated (reason 0x%02x)", info->reason);
}

static void pa_biginfo(struct bt_le_per_adv_sync *sync, const struct bt_iso_biginfo *biginfo)
{
	if (k_sem_count_get(&sem_biginfo) == 0U) {
		LOG_INF("BIGInfo received (num_bis %u, encrypted %d)", biginfo->num_bis,
			biginfo->encryption);
		biginfo_encrypted = biginfo->encryption;
		k_sem_give(&sem_biginfo);
	}
}

static uint16_t interval_to_sync_timeout(uint16_t pa_interval)
{
	uint32_t interval_us = BT_GAP_PER_ADV_INTERVAL_TO_US(pa_interval);
	uint32_t timeout = BT_GAP_US_TO_PER_ADV_SYNC_TIMEOUT(interval_us) *
			   PA_SYNC_INTERVAL_TO_TIMEOUT_RATIO;

	return CLAMP(timeout, BT_GAP_PER_ADV_MIN_TIMEOUT, BT_GAP_PER_ADV_MAX_TIMEOUT);
}

static int find_and_sync_pa(struct bt_le_per_adv_sync **out_sync)
{
	struct bt_le_per_adv_sync_param param = {0};
	int err;

	LOG_INF("Scanning for broadcaster \"%s\"", CONFIG_REPRO_BROADCAST_NAME);
	err = bt_le_scan_start(BT_LE_SCAN_ACTIVE, NULL);
	if (err != 0) {
		LOG_ERR("Scan start failed: %d", err);
		return err;
	}

	if (k_sem_take(&sem_found, K_SECONDS(60)) != 0) {
		LOG_ERR("Broadcaster not found");
		(void)bt_le_scan_stop();
		return -ETIMEDOUT;
	}

	(void)bt_le_scan_stop();

	bt_addr_le_copy(&param.addr, &found_addr);
	param.options = BT_LE_PER_ADV_SYNC_OPT_FILTER_DUPLICATE;
	param.sid = found_sid;
	param.skip = 0U;
	param.timeout = interval_to_sync_timeout(found_interval);

	err = bt_le_per_adv_sync_create(&param, out_sync);
	if (err != 0) {
		LOG_ERR("PA sync create failed: %d", err);
		return err;
	}

	if (k_sem_take(&sem_pa_synced, K_SECONDS(30)) != 0 ||
	    k_sem_take(&sem_biginfo, K_SECONDS(30)) != 0) {
		LOG_ERR("PA sync or BIGInfo timed out");
		return -ETIMEDOUT;
	}

	if (biginfo_encrypted) {
		LOG_ERR("The BIG is encrypted, this reproducer does not support that");
		return -ENOTSUP;
	}

	return 0;
}

/* ---- BIG sync ------------------------------------------------------------------------------- */

static int sync_big(struct bt_le_per_adv_sync *sync, struct bt_iso_big **out_big)
{
	struct bt_iso_chan *channels[1] = {&iso_chan};
	struct bt_iso_big_sync_param param = {
		.sync_timeout = interval_to_sync_timeout(found_interval),
		.bis_bitfield = BIT(0),
		.bis_channels = channels,
		.mse = BT_ISO_SYNC_MSE_MIN,
		.encryption = false,
		.num_bis = 1,
	};
	int err;

	k_sem_reset(&sem_bis_up);
	k_sem_reset(&sem_bis_down);

	err = bt_iso_big_sync(sync, &param, out_big);
	if (err != 0) {
		LOG_ERR("BIG sync failed: %d", err);
		return err;
	}

	if (k_sem_take(&sem_bis_up, K_SECONDS(15)) != 0) {
		LOG_ERR("BIG sync timed out");
		return -ETIMEDOUT;
	}

	return 0;
}

/* ---- Modes ---------------------------------------------------------------------------------- */

static void mode_single(struct bt_le_per_adv_sync *sync, bool local_terminate)
{
	struct bt_iso_big *big;
	uint16_t handle;
	size_t before;
	size_t after;
	int err;

	if (sync_big(sync, &big) != 0) {
		report(false, "could not sync to the BIG");
		return;
	}

	before = count_free_iso_rx_bufs();
	LOG_INF("Free ISO RX buffers before injection: %zu", before);
	if (before != CONFIG_BT_ISO_RX_BUF_COUNT) {
		report(false, "ISO RX pool not full before the test");
		return;
	}

	err = bt_hci_get_conn_handle(iso_chan.iso, &handle);
	if (err != 0) {
		LOG_ERR("bt_hci_get_conn_handle failed: %d", err);
		report(false, "could not get the BIS handle");
		return;
	}

	err = inject_start_fragment(handle);
	if (err != 0) {
		LOG_ERR("Injection failed: %d", err);
		report(false, "could not inject the Start fragment");
		return;
	}

	/* Let the host RX thread process it */
	k_msleep(200);

	after = count_free_iso_rx_bufs();
	LOG_INF("Free ISO RX buffers with Start fragment in reassembly: %zu", after);
	if (after != before - 1U) {
		report(false, "the Start fragment is not held in reassembly");
		return;
	}

	if (local_terminate) {
		LOG_INF("Calling bt_iso_big_terminate()");
		err = bt_iso_big_terminate(big);
		if (err != 0) {
			LOG_ERR("bt_iso_big_terminate failed: %d", err);
			report(false, "terminate failed");
			return;
		}
	} else {
		LOG_INF("Now stop the broadcast on the laptop (Ctrl-C the script)");
		if (k_sem_take(&sem_bis_down, K_SECONDS(CONFIG_REPRO_WAIT_S)) != 0) {
			report(false, "timed out waiting for the BIG sync to end");
			return;
		}
	}

	/* Let the host finish the cleanup */
	k_msleep(200);

	after = count_free_iso_rx_bufs();
	LOG_INF("Free ISO RX buffers after the BIG sync ended: %zu of %zu", after, before);
	report(after == before, after == before ? "no ISO RX buffer leaked"
						 : "ISO RX buffer leaked");
}

/* ---- main ----------------------------------------------------------------------------------- */

int main(void)
{
	static struct bt_le_per_adv_sync_cb pa_cbs = {
		.synced = pa_synced,
		.term = pa_term,
		.biginfo = pa_biginfo,
	};
	static struct bt_le_scan_cb scan_cbs = {
		.recv = scan_recv,
	};
	struct bt_le_per_adv_sync *sync = NULL;
	int err;

	printk("\n*** ISO RX leak repro started (mode %d, looking for \"%s\") ***\n",
	       CONFIG_REPRO_MODE, CONFIG_REPRO_BROADCAST_NAME);

	if (!device_is_ready(hci_dev)) {
		LOG_ERR("HCI device not ready");
		return 0;
	}

	err = bt_enable(NULL);
	if (err != 0) {
		printk("bt_enable failed: %d\n", err);
		LOG_ERR("bt_enable failed: %d", err);
		return 0;
	}
	printk("Bluetooth enabled\n");

	iso_chan.ops = &iso_ops;
	iso_chan.qos = &iso_qos;
	bt_le_per_adv_sync_cb_register(&pa_cbs);
	bt_le_scan_cb_register(&scan_cbs);

	if (find_and_sync_pa(&sync) != 0) {
		report(false, "could not sync to the broadcaster");
		return 0;
	}
	printk("Synced to the broadcaster, syncing to the BIG\n");

#if CONFIG_REPRO_MODE == 0
	mode_single(sync, false);
#else
	mode_single(sync, true);
#endif

	return 0;
}
