/* Copyright (c) Analog Devices, Inc. All Rights Reserved. */

#include <zephyr/autoconf.h>
#include <zephyr/bluetooth/audio/bap.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/printk.h>

#include "bluetooth/le_audio/audio_sink_i2s.h"
#include "bluetooth/le_audio/audio_source_i2s.h"
#include "pbp_time.h"

#define FRAME_US           10000
#define SINK_STEP_MAX_US   1000
#define SOURCE_STEP_MAX_US 2000
#define SOURCE_PERIOD_MS   100

static struct k_work tx_work;
static atomic_t probe_started;
static atomic_t ready;
static bool probed;
static int32_t last_corr;
static uint32_t last_anchor_delta;

static bool have_rx;
static uint32_t last_rx_ts;
static uint32_t last_played;

static struct bt_bap_stream *tx_stream;
static int64_t tx_next;
static bool have_tx;
static uint32_t last_anchor;
static uint32_t last_cap;
static int32_t source_acc;

static int32_t clamp_step(int32_t value, int32_t limit)
{
	if (value > limit) {
		return limit;
	}
	if (value < -limit) {
		return -limit;
	}
	return value;
}

static void tx_fn(struct k_work *work)
{
	struct bt_iso_tx_info info;
	struct bt_bap_stream *stream = tx_stream;
	uint32_t cap;
	uint32_t anchor_delta;
	uint32_t cap_delta;
	int32_t measured;

	ARG_UNUSED(work);

	if (stream == NULL) {
		return;
	}
	if (bt_bap_stream_get_tx_sync(stream, &info) != 0) {
		return;
	}

	cap = audio_source_i2s_captured_us();
	if (have_tx) {
		anchor_delta = info.ts - last_anchor;
		last_anchor_delta = anchor_delta;
		cap_delta = cap - last_cap;
		/* One sample about every 100 ms, with room for schedule jitter. */
		if (anchor_delta >= 50000U && anchor_delta <= 200000U) {
			measured = clamp_step((int32_t)anchor_delta - (int32_t)cap_delta,
					      SOURCE_STEP_MAX_US);
			last_corr = measured;
			source_acc += measured;
			if (source_acc >= FRAME_US) {
				audio_source_i2s_apply_timing_correction(FRAME_US);
				source_acc -= FRAME_US;
			} else if (source_acc <= -FRAME_US) {
				audio_source_i2s_apply_timing_correction(-FRAME_US);
				source_acc += FRAME_US;
			}
		}
	}

	last_anchor = info.ts;
	last_cap = cap;
	have_tx = true;
}

static void ensure_init(void)
{
	if (!atomic_cas(&ready, 0, 1)) {
		return;
	}

	k_work_init(&tx_work, tx_fn);
}

void pbp_time_probe(void)
{
	if (!IS_ENABLED(CONFIG_ALIF_BLE_AUDIO_PRESENTATION_TIMING)) {
		return;
	}

	ensure_init();
	if (!atomic_cas(&probe_started, 0, 1)) {
		return;
	}

	/* The ROM local-time call bus-faults on this image. The rate
	 * correction compares controller timestamps with I2S samples.
	 */
	probed = true;
	printk("Local time unavailable (ROM clock not started)\n");
}

void pbp_time_on_rx(uint32_t timestamp, bool has_timestamp)
{
	if (!IS_ENABLED(CONFIG_ALIF_BLE_AUDIO_PRESENTATION_TIMING)) {
		return;
	}

	uint32_t played;
	uint32_t ctrl_delta;
	uint32_t played_delta;
	int32_t corr = 0;
	bool apply = false;

	if (!has_timestamp) {
		return;
	}

	played = audio_sink_i2s_played_us();
	if (have_rx) {
		ctrl_delta = timestamp - last_rx_ts;
		played_delta = played - last_played;
		/* One 10 ms frame. A gap is not a clock error. */
		if (ctrl_delta >= 5000U && ctrl_delta <= 30000U) {
			corr = clamp_step((int32_t)ctrl_delta - (int32_t)played_delta,
					  SINK_STEP_MAX_US);
			apply = corr != 0;
		}
	}

	last_rx_ts = timestamp;
	last_played = played;
	have_rx = true;
	if (apply) {
		audio_sink_i2s_apply_timing_correction(corr);
		last_corr = corr;
	}
}

void pbp_time_on_tx(struct bt_bap_stream *stream)
{
	int64_t now;

	if (!IS_ENABLED(CONFIG_ALIF_BLE_AUDIO_PRESENTATION_TIMING)) {
		return;
	}

	now = k_uptime_get();

	ensure_init();
	if (now < tx_next) {
		return;
	}

	tx_next = now + SOURCE_PERIOD_MS;
	tx_stream = stream;
	k_work_submit(&tx_work);
}

void pbp_time_get_status(struct pbp_time_status *status)
{
	if (status == NULL) {
		return;
	}

	status->probed = probed;
	status->live = false;
	status->first_us = 0U;
	status->second_us = 0U;
	status->last_corr_us = last_corr;
	status->anchor_delta_us = last_anchor_delta;
}
