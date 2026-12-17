/* Copyright (c) Analog Devices, Inc. All Rights Reserved. */

#ifndef PBP_TIME_H_
#define PBP_TIME_H_

#include <stdbool.h>
#include <stdint.h>

struct bt_bap_stream;

struct pbp_time_status {
	bool probed;
	bool live;
	uint32_t first_us;
	uint32_t second_us;
	int32_t last_corr_us;
	uint32_t anchor_delta_us;
};

void pbp_time_probe(void);
void pbp_time_on_rx(uint32_t timestamp, bool has_timestamp);
void pbp_time_on_tx(struct bt_bap_stream *stream);
void pbp_time_get_status(struct pbp_time_status *status);

#endif
