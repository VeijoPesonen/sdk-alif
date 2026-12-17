/* Copyright (C) 2026 Alif Semiconductor - All Rights Reserved.
 * Use, distribution and modification of this code is permitted under the
 * terms stated in the Alif Semiconductor Software License Agreement
 *
 * You should have received a copy of the Alif Semiconductor Software
 * License Agreement with this file. If not, please write to:
 * contact@alifsemi.com, or visit: https://alifsemi.com/license
 *
 * Based on Zephyr's pbp_public_broadcast_source sample:
 * Copyright 2023 NXP
 * Copyright (c) 2024 Nordic Semiconductor ASA
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/autoconf.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/bluetooth/audio/audio.h>
#include <zephyr/bluetooth/audio/bap.h>
#include <zephyr/bluetooth/audio/cap.h>
#include <zephyr/bluetooth/audio/lc3.h>
#include <zephyr/bluetooth/audio/pbp.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/byteorder.h>
#include <zephyr/bluetooth/crypto.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/bluetooth/iso.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/audio/codec.h>
#include <zephyr/kernel.h>
#include <zephyr/net_buf.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>
#include <zephyr/types.h>

#include "bluetooth/le_audio/audio_encoder.h"
#include "bluetooth/le_audio/audio_queue.h"
#include "bluetooth/le_audio/sdu_queue.h"
#include "pbp_sink.h"
#include "pbp_time.h"

#define BROADCAST_ENQUEUE_COUNT 2U
#define PROGRAM_INFO_MAX        32

#if CONFIG_ALIF_BLE_AUDIO_FS_HZ == 8000
#define LC3_FREQ BT_AUDIO_CODEC_CFG_FREQ_8KHZ
#elif CONFIG_ALIF_BLE_AUDIO_FS_HZ == 16000
#define LC3_FREQ BT_AUDIO_CODEC_CFG_FREQ_16KHZ
#elif CONFIG_ALIF_BLE_AUDIO_FS_HZ == 24000
#define LC3_FREQ BT_AUDIO_CODEC_CFG_FREQ_24KHZ
#elif CONFIG_ALIF_BLE_AUDIO_FS_HZ == 32000
#define LC3_FREQ BT_AUDIO_CODEC_CFG_FREQ_32KHZ
#elif CONFIG_ALIF_BLE_AUDIO_FS_HZ == 48000
#define LC3_FREQ BT_AUDIO_CODEC_CFG_FREQ_48KHZ
#else
#error "Datapath sampling rate is not a supported LC3 rate"
#endif

#if IS_ENABLED(CONFIG_ALIF_BLE_AUDIO_FRAME_DURATION_10MS)
#define FRAME_DURATION_US 10000
#define LC3_DURATION      BT_AUDIO_CODEC_CFG_DURATION_10
#else
#define FRAME_DURATION_US 7500
#define LC3_DURATION      BT_AUDIO_CODEC_CFG_DURATION_7_5
#endif

#define FRAME_SAMPLES ((CONFIG_ALIF_BLE_AUDIO_FS_HZ * FRAME_DURATION_US) / 1000000)
#define FRAME_BYTES CONFIG_ALIF_BLE_AUDIO_OCTETS_PER_CODEC_FRAME
#define PRESENTATION_DELAY_US (CONFIG_ALIF_BLE_AUDIO_MIN_PRESENTATION_DELAY_MS * 1000U)

#if CONFIG_ALIF_BLE_AUDIO_NMB_CHANNELS > 1
#define LC3_LOCATION 0
#else
#define LC3_LOCATION BT_AUDIO_LOCATION_FRONT_LEFT
#endif

BUILD_ASSERT(sizeof(CONFIG_ZEPHYR_PBP_PROGRAM_INFO) <= PROGRAM_INFO_MAX);
BUILD_ASSERT(CONFIG_BT_ISO_TX_MTU >= FRAME_BYTES);
BUILD_ASSERT(FRAME_SAMPLES > 0);
BUILD_ASSERT(FRAME_SAMPLES <= MAX_SAMPLES_PER_AUDIO_BLOCK);
BUILD_ASSERT(CONFIG_BT_BAP_BROADCAST_SRC_STREAM_COUNT == CONFIG_ALIF_BLE_AUDIO_NMB_CHANNELS);

NET_BUF_POOL_FIXED_DEFINE(tx_pool,
			  (BROADCAST_ENQUEUE_COUNT * CONFIG_BT_BAP_BROADCAST_SRC_STREAM_COUNT),
			  BT_ISO_SDU_BUF_SIZE(CONFIG_BT_ISO_TX_MTU),
			  CONFIG_BT_CONN_TX_USER_DATA_SIZE, NULL);

static K_SEM_DEFINE(sem_broadcast_started, 0, 1);

static struct bt_cap_stream broadcast_source_streams[CONFIG_BT_BAP_BROADCAST_SRC_STREAM_COUNT];

#if CONFIG_ALIF_BLE_AUDIO_NMB_CHANNELS > 1
static uint8_t left_codec_data[] = {
	BT_AUDIO_CODEC_DATA(BT_AUDIO_CODEC_CFG_CHAN_ALLOC,
			    BT_BYTES_LIST_LE32(BT_AUDIO_LOCATION_FRONT_LEFT)),
};
static uint8_t right_codec_data[] = {
	BT_AUDIO_CODEC_DATA(BT_AUDIO_CODEC_CFG_CHAN_ALLOC,
			    BT_BYTES_LIST_LE32(BT_AUDIO_LOCATION_FRONT_RIGHT)),
};
#endif

static uint8_t appearance_addata[] = {
	BT_BYTES_LIST_LE16(BT_APPEARANCE_AUDIO_SOURCE_BROADCASTING_DEVICE),
};

static struct bt_audio_codec_cfg codec_cfg =
	BT_AUDIO_CODEC_LC3_CONFIG(LC3_FREQ, LC3_DURATION, LC3_LOCATION, FRAME_BYTES, 1,
				  BT_AUDIO_CONTEXT_TYPE_MEDIA);

static struct bt_bap_qos_cfg broadcast_qos =
	BT_BAP_QOS_CFG_UNFRAMED(FRAME_DURATION_US, FRAME_BYTES, CONFIG_ALIF_BLE_AUDIO_RTN,
				CONFIG_ALIF_BLE_AUDIO_MAX_TLATENCY, PRESENTATION_DELAY_US);

static const struct bt_data ad[] = {
	BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME, sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

static struct bt_cap_initiator_broadcast_stream_param
	stream_params[CONFIG_BT_BAP_BROADCAST_SRC_STREAM_COUNT];
static struct bt_cap_initiator_broadcast_subgroup_param subgroup_param;
static struct bt_cap_initiator_broadcast_create_param create_param;
static struct bt_cap_broadcast_source *broadcast_source;
static struct k_work_delayable audio_send_work[CONFIG_BT_BAP_BROADCAST_SRC_STREAM_COUNT];
static struct bt_le_ext_adv *ext_adv;

enum pbp_role {
	PBP_ROLE_NONE = 0,
	PBP_ROLE_SOURCE,
	PBP_ROLE_SINK,
};

static atomic_t streams_started;
static enum pbp_role role;
static enum pbp_role requested;
static struct gpio_callback button_cb;
static struct k_work mode_work;

static const char *role_name(enum pbp_role value)
{
	switch (value) {
	case PBP_ROLE_SOURCE:
		return "source";
	case PBP_ROLE_SINK:
		return "sink";
	default:
		return "none";
	}
}

static struct audio_encoder *audio_enc;
static struct audio_sdu_buf *pending_sdu[CONFIG_BT_BAP_BROADCAST_SRC_STREAM_COUNT];

#if IS_ENABLED(CONFIG_ZEPHYR_PBP_STATS)
static atomic_t tx_cb;
static atomic_t tx_ok;
static atomic_t tx_err;
static atomic_t tx_nodata;
#define PBP_STAT_INC(counter) atomic_inc(&(counter))
#else
#define PBP_STAT_INC(counter)
#endif

#define CODEC_NODE DT_ALIAS(audio_codec)
#define I2S_NODE   DT_ALIAS(i2s_bus)

static size_t stream_index(const struct bt_bap_stream *stream)
{
	for (size_t i = 0; i < ARRAY_SIZE(broadcast_source_streams); i++) {
		if (&broadcast_source_streams[i].bap_stream == stream) {
			return i;
		}
	}

	return 0;
}

static void schedule_retry(struct bt_bap_stream *stream)
{
	size_t idx = stream_index(stream);

	k_work_schedule(&audio_send_work[idx], K_USEC(broadcast_qos.interval));
}

static void broadcast_started_cb(struct bt_bap_stream *stream)
{
	printk("Stream %p started\n", (void *)stream);
	if (atomic_inc(&streams_started) + 1 == ARRAY_SIZE(broadcast_source_streams)) {
		k_sem_give(&sem_broadcast_started);
	}
}

static void broadcast_stopped_cb(struct bt_bap_stream *stream, uint8_t reason)
{
	if (reason == BT_HCI_ERR_LOCALHOST_TERM_CONN) {
		printk("Stream %p ended\n", (void *)stream);
	} else {
		printk("Stream %p stopped with reason 0x%02X\n", (void *)stream, reason);
	}
}

static void broadcast_sent_cb(struct bt_bap_stream *stream)
{
	struct net_buf *buf;
	struct sdu_queue *queue;
	struct audio_sdu_buf *sdu;
	int ret;
	size_t idx = stream_index(stream);

	PBP_STAT_INC(tx_cb);

	if (broadcast_qos.sdu > CONFIG_BT_ISO_TX_MTU) {
		printk("Invalid SDU %u for the MTU: %d\n", broadcast_qos.sdu, CONFIG_BT_ISO_TX_MTU);
		return;
	}

	sdu = pending_sdu[idx];
	if (sdu == NULL) {
		queue = audio_encoder_sdu_queue_get(audio_enc, idx);
		if (queue == NULL || k_msgq_get(&queue->msgq, &sdu, K_NO_WAIT) != 0 ||
		    sdu == NULL) {
			PBP_STAT_INC(tx_nodata);
			schedule_retry(stream);
			return;
		}
		pending_sdu[idx] = sdu;
	} else {
		queue = audio_encoder_sdu_queue_get(audio_enc, idx);
	}

	buf = net_buf_alloc(&tx_pool, K_NO_WAIT);
	if (buf == NULL) {
		printk("Could not allocate buffer when sending on %p\n", (void *)stream);
		schedule_retry(stream);
		return;
	}

	net_buf_reserve(buf, BT_ISO_CHAN_SEND_RESERVE);
	net_buf_add_mem(buf, sdu->data, sdu->sdu_len);
	ret = bt_bap_stream_send(stream, buf, sdu->seq_num);
	if (ret < 0) {
		PBP_STAT_INC(tx_err);
		printk("Could not send on %p: %d\n", (void *)stream, ret);
		net_buf_unref(buf);
		schedule_retry(stream);
		return;
	}

	PBP_STAT_INC(tx_ok);

	if (idx == 0U) {
		pbp_time_on_tx(stream);
	}

	if (queue != NULL) {
		k_mem_slab_free(&queue->slab, sdu);
	}
	pending_sdu[idx] = NULL;
}

static void audio_timer_timeout(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	size_t idx = dwork - audio_send_work;

	broadcast_sent_cb(&broadcast_source_streams[idx].bap_stream);
}

static struct bt_bap_stream_ops broadcast_stream_ops = {
	.started = broadcast_started_cb,
	.stopped = broadcast_stopped_cb,
	.sent = broadcast_sent_cb,
};

static int setup_extended_adv(struct bt_le_ext_adv **adv)
{
	int err;

	err = bt_le_ext_adv_create(BT_LE_EXT_ADV_NCONN, NULL, adv);
	if (err != 0) {
		printk("Unable to create extended advertising set: %d\n", err);
		return err;
	}

	err = bt_le_ext_adv_set_data(*adv, ad, ARRAY_SIZE(ad), NULL, 0);
	if (err) {
		printk("Failed to set advertising data (err %d)\n", err);
		return err;
	}

	err = bt_le_per_adv_set_param(*adv, BT_LE_PER_ADV_DEFAULT);
	if (err) {
		printk("Failed to set periodic advertising parameters: %d\n", err);
		return err;
	}

	return 0;
}

static int setup_extended_adv_data(struct bt_cap_broadcast_source *source,
				   struct bt_le_ext_adv *adv)
{
	NET_BUF_SIMPLE_DEFINE(ad_buf, BT_UUID_SIZE_16 + BT_AUDIO_BROADCAST_ID_SIZE);
	NET_BUF_SIMPLE_DEFINE(base_buf, 128);
	NET_BUF_SIMPLE_DEFINE(pbp_ad_buf, BT_PBP_MIN_PBA_SIZE + 2 + PROGRAM_INFO_MAX);
	uint8_t pba_metadata[2 + PROGRAM_INFO_MAX];
	size_t program_len = strlen(CONFIG_ZEPHYR_PBP_PROGRAM_INFO);
	enum bt_pbp_announcement_feature pba_feature =
		BT_PBP_ANNOUNCEMENT_FEATURE_STANDARD_QUALITY;
	struct bt_data ext_ad[4];
	struct bt_data per_ad;
	uint32_t broadcast_id;
	int err;

	err = bt_rand(&broadcast_id, BT_AUDIO_BROADCAST_ID_SIZE);
	if (err) {
		printk("Unable to generate broadcast ID: %d\n", err);
		return err;
	}

	ext_ad[0].type = BT_DATA_GAP_APPEARANCE;
	ext_ad[0].data_len = 2;
	ext_ad[0].data = appearance_addata;

	ext_ad[1].type = BT_DATA_BROADCAST_NAME;
	ext_ad[1].data_len = strlen(pbp_broadcast_name());
	ext_ad[1].data = pbp_broadcast_name();

	net_buf_simple_add_le16(&ad_buf, BT_UUID_BROADCAST_AUDIO_VAL);
	net_buf_simple_add_le24(&ad_buf, broadcast_id);
	ext_ad[2].type = BT_DATA_SVC_DATA16;
	ext_ad[2].data_len = ad_buf.len;
	ext_ad[2].data = ad_buf.data;

	pba_metadata[0] = (uint8_t)(1U + program_len);
	pba_metadata[1] = BT_AUDIO_METADATA_TYPE_PROGRAM_INFO;
	memcpy(&pba_metadata[2], CONFIG_ZEPHYR_PBP_PROGRAM_INFO, program_len);
#if IS_ENABLED(CONFIG_ZEPHYR_PBP_BT_L3)
	pba_feature = BT_PBP_ANNOUNCEMENT_FEATURE_HIGH_QUALITY;
#endif
	err = bt_pbp_get_announcement(pba_metadata, 2U + program_len, pba_feature, &pbp_ad_buf);
	if (err != 0) {
		printk("Failed to create public broadcast announcement: %d\n", err);
		return err;
	}

	ext_ad[3].type = BT_DATA_SVC_DATA16;
	ext_ad[3].data_len = pbp_ad_buf.len;
	ext_ad[3].data = pbp_ad_buf.data;
	err = bt_le_ext_adv_set_data(adv, ext_ad, ARRAY_SIZE(ext_ad), NULL, 0);
	if (err != 0) {
		printk("Failed to set extended advertising data: %d\n", err);
		return err;
	}

	err = bt_cap_initiator_broadcast_get_base(source, &base_buf);
	if (err != 0) {
		printk("Failed to get encoded BASE: %d\n", err);
		return err;
	}

	per_ad.type = BT_DATA_SVC_DATA16;
	per_ad.data_len = base_buf.len;
	per_ad.data = base_buf.data;
	err = bt_le_per_adv_set_data(adv, &per_ad, 1);
	if (err != 0) {
		printk("Failed to set periodic advertising data: %d\n", err);
		return err;
	}

	return 0;
}

static int start_extended_adv(struct bt_le_ext_adv *adv)
{
	int err;

	err = bt_le_ext_adv_start(adv, BT_LE_EXT_ADV_START_DEFAULT);
	if (err) {
		printk("Failed to start extended advertising: %d\n", err);
		return err;
	}

	err = bt_le_per_adv_start(adv);
	if (err) {
		printk("Failed to enable periodic advertising: %d\n", err);
		return err;
	}

	return 0;
}

static int configure_line_in(void)
{
	const struct device *codec = DEVICE_DT_GET(CODEC_NODE);
	struct audio_codec_cfg codec_cfg = {
		.dai_type = AUDIO_DAI_TYPE_I2S,
		.dai_cfg = {
			.i2s = {
				.word_size = AUDIO_PCM_WIDTH_16_BITS,
				.channels = 2,
				.format = I2S_FMT_DATA_FORMAT_I2S,
				.frame_clk_freq = CONFIG_ALIF_BLE_AUDIO_FS_HZ,
			},
		},
	};
	int ret;

	if (!device_is_ready(codec)) {
		printk("Audio codec is not ready\n");
		return -ENODEV;
	}

	ret = audio_codec_configure(codec, &codec_cfg);
	if (ret != 0) {
		printk("Audio codec configure failed: %d\n", ret);
		return ret;
	}

	audio_codec_start_output(codec);
	return 0;
}

static int start_encoder(void)
{
	const struct device *i2s = DEVICE_DT_GET(I2S_NODE);
	struct audio_encoder_params enc_params = {
		.i2s_dev = i2s,
		.frame_duration_us = FRAME_DURATION_US,
		.sampling_rate_hz = CONFIG_ALIF_BLE_AUDIO_FS_HZ,
		.audio_buffer_len_us = PRESENTATION_DELAY_US,
	};
	int ret;

	if (!device_is_ready(i2s)) {
		printk("I2S is not ready\n");
		return -ENODEV;
	}

	ret = configure_line_in();
	if (ret != 0) {
		return ret;
	}

	audio_enc = audio_encoder_create(&enc_params);
	if (audio_enc == NULL) {
		printk("Audio encoder create failed\n");
		return -ENOMEM;
	}

	for (size_t i = 0; i < ARRAY_SIZE(broadcast_source_streams); i++) {
		ret = audio_encoder_add_channel(audio_enc, FRAME_BYTES, i);
		if (ret != 0) {
			printk("Audio encoder channel %zu failed: %d\n", i, ret);
			return ret;
		}

		ret = audio_encoder_start_channel(audio_enc, i);
		if (ret != 0) {
			printk("Audio encoder start %zu failed: %d\n", i, ret);
			return ret;
		}
	}

	return 0;
}

static int cap_initiator_init(void)
{
	for (size_t i = 0; i < ARRAY_SIZE(broadcast_source_streams); i++) {
		bt_bap_stream_cb_register(&broadcast_source_streams[i].bap_stream,
					  &broadcast_stream_ops);
	}

	for (size_t i = 0; i < ARRAY_SIZE(audio_send_work); i++) {
		k_work_init_delayable(&audio_send_work[i], audio_timer_timeout);
	}

	return 0;
}

static void cap_initiator_setup(void)
{
	int err;

#if CONFIG_ALIF_BLE_AUDIO_NMB_CHANNELS > 1
	/* One location per BIS. The subgroup then carries none. */
	err = bt_audio_codec_cfg_unset_val(&codec_cfg, BT_AUDIO_CODEC_CFG_CHAN_ALLOC);
	if (err < 0) {
		printk("Failed to drop subgroup channel allocation: %d\n", err);
		return;
	}
#endif

	for (size_t i = 0; i < ARRAY_SIZE(stream_params); i++) {
		stream_params[i].stream = &broadcast_source_streams[i];
#if CONFIG_ALIF_BLE_AUDIO_NMB_CHANNELS > 1
		if (i == 0U) {
			stream_params[i].data = left_codec_data;
			stream_params[i].data_len = ARRAY_SIZE(left_codec_data);
		} else {
			stream_params[i].data = right_codec_data;
			stream_params[i].data_len = ARRAY_SIZE(right_codec_data);
		}
#else
		stream_params[i].data = NULL;
		stream_params[i].data_len = 0;
#endif
	}

	subgroup_param.stream_count = ARRAY_SIZE(stream_params);
	subgroup_param.stream_params = stream_params;
	subgroup_param.codec_cfg = &codec_cfg;

	create_param.subgroup_count = 1U;
	create_param.subgroup_params = &subgroup_param;
	create_param.qos = &broadcast_qos;
	create_param.packing = BT_ISO_PACKING_SEQUENTIAL;
	create_param.encryption = false;

	err = setup_extended_adv(&ext_adv);
	if (err != 0) {
		printk("Unable to setup extended advertiser: %d\n", err);
		return;
	}

	err = bt_cap_initiator_broadcast_audio_create(&create_param, &broadcast_source);
	if (err != 0) {
		printk("Unable to create broadcast source: %d\n", err);
		return;
	}

	err = bt_cap_initiator_broadcast_audio_start(broadcast_source, ext_adv);
	if (err != 0) {
		printk("Unable to start broadcast source: %d\n", err);
		return;
	}

	err = setup_extended_adv_data(broadcast_source, ext_adv);
	if (err != 0) {
		printk("Unable to setup extended advertising data: %d\n", err);
		return;
	}

	err = start_extended_adv(ext_adv);
	if (err != 0) {
		printk("Unable to start extended advertiser: %d\n", err);
		return;
	}

	printk("Starting public broadcast \"%s\", %u Hz, %u us, %u octets, latency %u, %u BIS\n",
	       pbp_broadcast_name(), CONFIG_ALIF_BLE_AUDIO_FS_HZ, FRAME_DURATION_US,
	       FRAME_BYTES, CONFIG_ALIF_BLE_AUDIO_MAX_TLATENCY,
	       CONFIG_BT_BAP_BROADCAST_SRC_STREAM_COUNT);
	k_sem_take(&sem_broadcast_started, K_FOREVER);
	pbp_time_probe();

	for (size_t i = 0; i < ARRAY_SIZE(broadcast_source_streams); i++) {
		for (unsigned int j = 0U; j < BROADCAST_ENQUEUE_COUNT; j++) {
			broadcast_sent_cb(&broadcast_source_streams[i].bap_stream);
		}
	}

	role = PBP_ROLE_SOURCE;
	printk("Mode: source\n");
}

static void stop_source(void)
{
	if (role != PBP_ROLE_SOURCE) {
		return;
	}

	bt_cap_initiator_broadcast_audio_stop(broadcast_source);
	k_sleep(K_MSEC(200));
	if (ext_adv != NULL) {
		bt_le_per_adv_stop(ext_adv);
		bt_le_ext_adv_stop(ext_adv);
		bt_le_ext_adv_delete(ext_adv);
		ext_adv = NULL;
	}
	if (broadcast_source != NULL) {
		bt_cap_initiator_broadcast_audio_delete(broadcast_source);
		broadcast_source = NULL;
	}
	if (audio_enc != NULL) {
		audio_encoder_delete(audio_enc);
		audio_enc = NULL;
	}

	atomic_set(&streams_started, 0);
	k_sem_reset(&sem_broadcast_started);
	role = PBP_ROLE_NONE;
	printk("Source stopped\n");
}

static void apply_role(enum pbp_role want)
{
	int err;

	/* Repeating source restarts the broadcast. That is how a new
	 * broadcast name replaces the one already on the air. Sink and
	 * idle do not restart when asked for again.
	 */
	if (want == role && want != PBP_ROLE_SOURCE) {
		printk("Mode: %s\n", role_name(role));
		return;
	}

	if (want == PBP_ROLE_SINK) {
		printk("Switching to sink\n");
		stop_source();
		err = pbp_sink_start();
		if (err != 0) {
			printk("Sink start failed: %d\n", err);
			return;
		}
		role = PBP_ROLE_SINK;
		printk("Mode: sink\n");
		return;
	}

	printk("Switching to source\n");
	if (role == PBP_ROLE_SINK) {
		pbp_sink_stop();
		role = PBP_ROLE_NONE;
	} else if (role == PBP_ROLE_SOURCE) {
		stop_source();
	}
	err = start_encoder();
	if (err != 0) {
		printk("Encoder start failed: %d\n", err);
		return;
	}
	cap_initiator_setup();
}

static void mode_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	apply_role(requested);
}

static void request_role(enum pbp_role want)
{
	requested = want;
	k_work_submit(&mode_work);
}

static int cmd_pbp_source(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(sh);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	request_role(PBP_ROLE_SOURCE);
	return 0;
}

static int cmd_pbp_sink(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(sh);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	request_role(PBP_ROLE_SINK);
	return 0;
}

static int cmd_pbp_status(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	shell_print(sh, "Mode: %s", role_name(role));
#if IS_ENABLED(CONFIG_ZEPHYR_PBP_STATS)
#if IS_ENABLED(CONFIG_ALIF_BLE_AUDIO_PRESENTATION_TIMING)
	struct pbp_time_status timing;
#endif
	shell_print(sh, "tx cb %ld ok %ld err %ld nodata %ld rx %ld",
		    (long)atomic_get(&tx_cb), (long)atomic_get(&tx_ok),
		    (long)atomic_get(&tx_err), (long)atomic_get(&tx_nodata),
		    (long)pbp_sink_rx_count());
#if IS_ENABLED(CONFIG_ALIF_BLE_AUDIO_PRESENTATION_TIMING)
	pbp_time_get_status(&timing);
	shell_print(sh, "corr %ld us, anchor %lu, local %s %lu->%lu",
		    (long)timing.last_corr_us, (unsigned long)timing.anchor_delta_us,
		    timing.probed ? (timing.live ? "advancing" : "stuck") : "pending",
		    (unsigned long)timing.first_us, (unsigned long)timing.second_us);
#endif
#endif
	return 0;
}

static int cmd_pbp_name(const struct shell *sh, size_t argc, char **argv)
{
	int err;

	if (argc < 2) {
		shell_print(sh, "Name: %s", pbp_broadcast_name());
		return 0;
	}

	err = pbp_broadcast_name_set(argv[1]);
	if (err != 0) {
		shell_error(sh, "Broadcast name length is %u to %u characters",
			    BT_AUDIO_BROADCAST_NAME_LEN_MIN, BT_AUDIO_BROADCAST_NAME_LEN_MAX);
		return err;
	}

	shell_print(sh, "Name: %s", pbp_broadcast_name());
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(pbp_cmds,
	SHELL_CMD_ARG(source, NULL, "Switch to public broadcast source", cmd_pbp_source, 1, 0),
	SHELL_CMD_ARG(sink, NULL, "Switch to public broadcast sink", cmd_pbp_sink, 1, 0),
	SHELL_CMD_ARG(status, NULL, "Print source or sink", cmd_pbp_status, 1, 0),
	SHELL_CMD_ARG(name, NULL, "[broadcast name]", cmd_pbp_name, 1, 1),
	SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(pbp, &pbp_cmds, "Public broadcast mode", NULL);

static void button_pressed(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	static int64_t last;
	int64_t now = k_uptime_get();

	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);

	if (now - last < 300) {
		return;
	}
	last = now;

	request_role(role == PBP_ROLE_SOURCE ? PBP_ROLE_SINK : PBP_ROLE_SOURCE);
}

static int button_init(void)
{
	const struct gpio_dt_spec button = GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);
	int err;

	if (!gpio_is_ready_dt(&button)) {
		printk("Mode button is not ready\n");
		return -ENODEV;
	}

	err = gpio_pin_configure_dt(&button, GPIO_INPUT);
	if (err != 0) {
		return err;
	}

	err = gpio_pin_interrupt_configure_dt(&button, GPIO_INT_EDGE_TO_ACTIVE);
	if (err != 0) {
		return err;
	}

	gpio_init_callback(&button_cb, button_pressed, BIT(button.pin));
	return gpio_add_callback(button.port, &button_cb);
}

int main(void)
{
	int err;

	err = bt_enable(NULL);
	if (err != 0) {
		printk("Bluetooth enable failed (err %d)\n", err);
		return err;
	}

	printk("Bluetooth initialized\n");
	printk("pbp source|sink|status, or SW0, switches mode\n");

	k_work_init(&mode_work, mode_work_handler);
	button_init();

	err = cap_initiator_init();
	if (err != 0) {
		return err;
	}

	err = start_encoder();
	if (err != 0) {
		return err;
	}

	cap_initiator_setup();
	return 0;
}
