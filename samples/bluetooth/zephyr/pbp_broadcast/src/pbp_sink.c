/* Copyright (C) Alif Semiconductor - All Rights Reserved.
 * Use, distribution and modification of this code is permitted under the
 * terms stated in the Alif Semiconductor Software License Agreement
 *
 * You should have received a copy of the Alif Semiconductor Software
 * License Agreement with this file. If not, please write to:
 * contact@alifsemi.com, or visit: https://alifsemi.com/license
 *
 * Based on Zephyr's pbp_public_broadcast_sink sample:
 * Copyright 2023 NXP
 * Copyright (c) 2024 Nordic Semiconductor ASA
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <string.h>

#include <zephyr/bluetooth/audio/audio.h>
#include <zephyr/bluetooth/audio/bap.h>
#include <zephyr/bluetooth/audio/pacs.h>
#include <zephyr/bluetooth/audio/pbp.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/bluetooth/iso.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/printk.h>

#include "bluetooth/le_audio/audio_decoder.h"
#include "bluetooth/le_audio/audio_sink_i2s.h"
#include "bluetooth/le_audio/sdu_queue.h"

#include "pbp_sink.h"
#include "pbp_time.h"

#define SINK_STREAMS CONFIG_BT_BAP_BROADCAST_SNK_STREAM_COUNT
#define SEM_TIMEOUT  K_SECONDS(10)

static bool sink_run;
#if IS_ENABLED(CONFIG_ZEPHYR_PBP_STATS)
static atomic_t rx_sdu;
#endif
static bool pbs_found;
static uint32_t bcast_id;
static struct bt_le_per_adv_sync *bcast_pa_sync;
static struct bt_bap_broadcast_sink *broadcast_sink;
static struct audio_decoder *decoder;
static struct bt_bap_stream streams[SINK_STREAMS];
static struct bt_bap_stream *streams_p[SINK_STREAMS];
static uint32_t bis_index_bitfield;
static const uint32_t bis_index_mask = BIT_MASK(SINK_STREAMS + 1U);

K_THREAD_STACK_DEFINE(sink_stack, 4096);
static struct k_thread sink_thread_data;
static k_tid_t sink_tid;
static void sink_thread(void *a, void *b, void *c);
static int pbp_sink_init(void);

static K_SEM_DEFINE(sem_pa_synced, 0, 1);
static K_SEM_DEFINE(sem_base_received, 0, 1);
static K_SEM_DEFINE(sem_syncable, 0, 1);
static K_SEM_DEFINE(sem_stopped, 0, 1);

static char broadcast_name[BT_AUDIO_BROADCAST_NAME_LEN_MAX + 1] = CONFIG_ZEPHYR_PBP_BROADCAST_NAME;

BUILD_ASSERT(sizeof(CONFIG_ZEPHYR_PBP_BROADCAST_NAME) > BT_AUDIO_BROADCAST_NAME_LEN_MIN);
BUILD_ASSERT(sizeof(CONFIG_ZEPHYR_PBP_BROADCAST_NAME) <= sizeof(broadcast_name));

#if IS_ENABLED(CONFIG_ZEPHYR_PBP_STATS)
unsigned long pbp_sink_rx_count(void)
{
	return (unsigned long)atomic_get(&rx_sdu);
}
#endif

const char *pbp_broadcast_name(void)
{
	return broadcast_name;
}

int pbp_broadcast_name_set(const char *name)
{
	size_t len;

	if (name == NULL) {
		return -EINVAL;
	}

	len = strlen(name);
	if (!IN_RANGE(len, BT_AUDIO_BROADCAST_NAME_LEN_MIN, BT_AUDIO_BROADCAST_NAME_LEN_MAX)) {
		return -EINVAL;
	}

	memcpy(broadcast_name, name, len);
	broadcast_name[len] = '\0';
	return 0;
}

static const struct bt_audio_codec_cap codec_cap = BT_AUDIO_CODEC_CAP_LC3(
	BT_AUDIO_CODEC_CAP_FREQ_48KHZ, BT_AUDIO_CODEC_CAP_DURATION_10,
	BT_AUDIO_CODEC_CAP_CHAN_COUNT_SUPPORT(2), 30U, 155U, 1U, BT_AUDIO_CONTEXT_TYPE_MEDIA);

static struct bt_pacs_cap pacs_cap = {
	.codec_cap = &codec_cap,
};

static void stream_recv_cb(struct bt_bap_stream *stream, const struct bt_iso_recv_info *info,
			   struct net_buf *buf)
{
	size_t idx = stream - streams;
	struct sdu_queue *queue = audio_decoder_sdu_queue_get(decoder, idx);
	struct audio_sdu_buf *sdu = NULL;
	size_t len;

	if (queue == NULL || buf == NULL || buf->len == 0U) {
		return;
	}

	if (idx == 0U) {
		pbp_time_probe();
		pbp_time_on_rx(info->ts, (info->flags & BT_ISO_FLAGS_TS) != 0U);
	}

#if IS_ENABLED(CONFIG_ZEPHYR_PBP_STATS)
	atomic_inc(&rx_sdu);
#endif

	if (k_mem_slab_alloc(&queue->slab, (void **)&sdu, K_NO_WAIT) != 0 || sdu == NULL) {
		return;
	}

	len = MIN(buf->len, queue->payload_size);
	sdu->seq_num = info->seq_num;
	sdu->sdu_len = len;
	sdu->timestamp = (info->flags & BT_ISO_FLAGS_TS) ? info->ts : 0U;
	sdu->status = (info->flags & BT_ISO_FLAGS_ERROR) ? 1U : 0U;
	memcpy(sdu->data, buf->data, len);
	if (k_msgq_put(&queue->msgq, &sdu, K_NO_WAIT) != 0) {
		k_mem_slab_free(&queue->slab, sdu);
	}
}

static struct bt_bap_stream_ops stream_ops = {
	.recv = stream_recv_cb,
};

static struct bt_le_scan_cb broadcast_scan_cb;

static void sync_broadcast_pa(const struct bt_le_scan_recv_info *info, uint32_t broadcast_id)
{
	struct bt_le_per_adv_sync_param param;
	int err;

	bt_le_scan_cb_unregister(&broadcast_scan_cb);
	err = bt_le_scan_stop();
	if (err != 0 && err != -EALREADY) {
		printk("Could not stop scan: %d\n", err);
	}

	bt_addr_le_copy(&param.addr, info->addr);
	param.options = 0;
	param.sid = info->sid;
	param.skip = 5;
	param.timeout = 0x4000;
	err = bt_le_per_adv_sync_create(&param, &bcast_pa_sync);
	if (err != 0) {
		printk("Could not sync to PA: %d\n", err);
	} else {
		bcast_id = broadcast_id;
	}
}

static bool scan_parse(struct bt_data *data, void *user_data)
{
	uint32_t *broadcast_id = user_data;
	struct bt_uuid_16 adv_uuid;
	const char *want = pbp_broadcast_name();

	if (data->type == BT_DATA_BROADCAST_NAME) {
		if (data->data_len == strlen(want) &&
		    memcmp(data->data, want, data->data_len) == 0) {
			pbs_found = true;
		}
		return true;
	}

	if (data->type != BT_DATA_SVC_DATA16) {
		return true;
	}

	if (!bt_uuid_create(&adv_uuid.uuid, data->data, BT_UUID_SIZE_16)) {
		return true;
	}

	if (!bt_uuid_cmp(&adv_uuid.uuid, BT_UUID_BROADCAST_AUDIO)) {
		*broadcast_id = sys_get_le24(data->data + BT_UUID_SIZE_16);
	}

	return true;
}

static void broadcast_scan_recv(const struct bt_le_scan_recv_info *info, struct net_buf_simple *ad)
{
	uint32_t broadcast_id = BT_BAP_INVALID_BROADCAST_ID;

	if (!sink_run || (info->adv_props & BT_GAP_ADV_PROP_CONNECTABLE) || info->interval == 0) {
		return;
	}

	pbs_found = false;
	bt_data_parse(ad, scan_parse, &broadcast_id);
	if (pbs_found && broadcast_id != BT_BAP_INVALID_BROADCAST_ID) {
		sync_broadcast_pa(info, broadcast_id);
	}
}

static void broadcast_pa_synced(struct bt_le_per_adv_sync *sync,
				struct bt_le_per_adv_sync_synced_info *info)
{
	ARG_UNUSED(info);

	if (sync == bcast_pa_sync) {
		printk("PA synced, broadcast ID 0x%06X\n", bcast_id);
		k_sem_give(&sem_pa_synced);
	}
}

static void broadcast_pa_terminated(struct bt_le_per_adv_sync *sync,
				    const struct bt_le_per_adv_sync_term_info *info)
{
	if (sync == bcast_pa_sync) {
		printk("PA sync lost, reason %u\n", info->reason);
		bcast_pa_sync = NULL;
		k_sem_give(&sem_stopped);
	}
}

static struct bt_le_per_adv_sync_cb broadcast_sync_cb = {
	.synced = broadcast_pa_synced,
	.term = broadcast_pa_terminated,
};

static bool pa_decode_base(struct bt_data *data, void *user_data)
{
	const struct bt_bap_base *base = bt_bap_base_get_base_from_ad(data);
	uint32_t indexes = 0U;

	ARG_UNUSED(user_data);

	if (base == NULL) {
		return true;
	}

	if (bt_bap_base_get_bis_indexes(base, &indexes) == 0) {
		bis_index_bitfield = indexes & bis_index_mask;
		k_sem_give(&sem_base_received);
	}

	return false;
}

static void broadcast_pa_recv(struct bt_le_per_adv_sync *sync,
			      const struct bt_le_per_adv_sync_recv_info *info,
			      struct net_buf_simple *buf)
{
	ARG_UNUSED(sync);
	ARG_UNUSED(info);

	bt_data_parse(buf, pa_decode_base, NULL);
}

static void syncable_cb(struct bt_bap_broadcast_sink *sink, const struct bt_iso_biginfo *biginfo)
{
	ARG_UNUSED(sink);
	ARG_UNUSED(biginfo);

	k_sem_give(&sem_syncable);
}

static struct bt_bap_broadcast_sink_cb broadcast_sink_cbs = {
	.syncable = syncable_cb,
};

static int sink_listen(void)
{
	int err;

	broadcast_scan_cb.recv = broadcast_scan_recv;
	bt_le_scan_cb_register(&broadcast_scan_cb);
	err = bt_le_scan_start(BT_LE_SCAN_PASSIVE, NULL);
	if (err != 0 && err != -EALREADY) {
		printk("Scan start failed: %d\n", err);
		return err;
	}

	printk("Scanning for \"%s\"\n", pbp_broadcast_name());
	if (k_sem_take(&sem_pa_synced, K_FOREVER) != 0 || !sink_run) {
		return -ECANCELED;
	}

	if (k_sem_take(&sem_base_received, SEM_TIMEOUT) != 0) {
		printk("BASE not received\n");
		return -ETIMEDOUT;
	}

	err = bt_bap_broadcast_sink_create(bcast_pa_sync, bcast_id, &broadcast_sink);
	if (err != 0) {
		printk("Broadcast sink create failed: %d\n", err);
		return err;
	}

	if (k_sem_take(&sem_syncable, SEM_TIMEOUT) != 0) {
		printk("Sink not syncable\n");
		return -ETIMEDOUT;
	}

	err = bt_bap_broadcast_sink_sync(broadcast_sink, bis_index_bitfield, streams_p, NULL);
	if (err != 0) {
		printk("Broadcast sync failed: %d\n", err);
		return err;
	}

	printk("Sink synced\n");
	return 0;
}

int pbp_sink_start(void)
{
	const struct device *i2s = DEVICE_DT_GET(DT_ALIAS(i2s_bus));
	struct audio_decoder_params dec_params = {
		.i2s_dev = i2s,
		.frame_duration_us = IS_ENABLED(CONFIG_ALIF_BLE_AUDIO_FRAME_DURATION_10MS) ? 10000
											    : 7500,
		.sampling_rate_hz = CONFIG_ALIF_BLE_AUDIO_FS_HZ,
		.pres_delay_us = CONFIG_ALIF_BLE_AUDIO_MIN_PRESENTATION_DELAY_MS * 1000U,
	};
	int err;

	if (sink_run) {
		return 0;
	}

	decoder = audio_decoder_create(&dec_params);
	if (decoder == NULL) {
		printk("Audio decoder create failed\n");
		return -ENOMEM;
	}

	err = audio_decoder_register_cb(decoder, audio_sink_i2s_notify_buffer_available, NULL);
	if (err != 0) {
		return err;
	}

	for (size_t i = 0; i < ARRAY_SIZE(streams); i++) {
		streams[i].ops = &stream_ops;
		streams_p[i] = &streams[i];
		err = audio_decoder_add_channel(decoder,
						CONFIG_ALIF_BLE_AUDIO_OCTETS_PER_CODEC_FRAME, i);
		if (err != 0) {
			return err;
		}
		err = audio_decoder_start_channel(decoder, i);
		if (err != 0) {
			return err;
		}
	}

	err = pbp_sink_init();
	if (err != 0) {
		audio_decoder_delete(decoder);
		decoder = NULL;
		return err;
	}

	sink_run = true;
	/* Blocks on semaphores, then calls the host. Stay below the BT RX
	 * thread, which runs the ISO callbacks.
	 */
	sink_tid = k_thread_create(&sink_thread_data, sink_stack, K_THREAD_STACK_SIZEOF(sink_stack),
				   sink_thread, NULL, NULL, NULL, CONFIG_BT_RX_PRIO + 1, 0,
				   K_NO_WAIT);
	k_thread_name_set(sink_tid, "pbp_sink");
	return 0;
}

static void sink_thread(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);

	if (sink_listen() != 0 && sink_run) {
		printk("Sink stopped\n");
	}
}

void pbp_sink_stop(void)
{
	sink_run = false;
	bt_le_scan_stop();
	k_sem_give(&sem_pa_synced);
	k_sem_give(&sem_base_received);
	k_sem_give(&sem_syncable);
	if (sink_tid != NULL) {
		k_thread_join(sink_tid, K_SECONDS(3));
		sink_tid = NULL;
	}

	/* Drop the gives used to wake the thread, so the next start waits
	 * for a real periodic sync and BASE.
	 */
	k_sem_reset(&sem_pa_synced);
	k_sem_reset(&sem_base_received);
	k_sem_reset(&sem_syncable);

	if (broadcast_sink != NULL) {
		bt_bap_broadcast_sink_stop(broadcast_sink);
		bt_bap_broadcast_sink_delete(broadcast_sink);
		broadcast_sink = NULL;
	}

	if (bcast_pa_sync != NULL) {
		bt_le_per_adv_sync_delete(bcast_pa_sync);
		bcast_pa_sync = NULL;
	}

	if (decoder != NULL) {
		audio_decoder_delete(decoder);
		decoder = NULL;
	}
}

static int pbp_sink_init(void)
{
	static bool pacs_registered;
	const struct bt_pacs_register_param pacs_param = {
		.snk_pac = true,
		.snk_loc = true,
	};
	int err;

	bt_bap_broadcast_sink_register_cb(&broadcast_sink_cbs);
	bt_le_per_adv_sync_cb_register(&broadcast_sync_cb);
	broadcast_sync_cb.recv = broadcast_pa_recv;

	if (pacs_registered) {
		return 0;
	}

	err = bt_pacs_register(&pacs_param);
	if (err != 0 && err != -EALREADY) {
		printk("PACS register failed: %d\n", err);
		return err;
	}

	err = bt_pacs_cap_register(BT_AUDIO_DIR_SINK, &pacs_cap);
	if (err != 0 && err != -EALREADY) {
		printk("PACS capability register failed: %d\n", err);
		return err;
	}

	pacs_registered = true;
	return 0;
}
