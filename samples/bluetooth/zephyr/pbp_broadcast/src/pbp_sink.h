/* Copyright (C) Alif Semiconductor - All Rights Reserved.
 * Use, distribution and modification of this code is permitted under the
 * terms stated in the Alif Semiconductor Software License Agreement
 *
 * You should have received a copy of the Alif Semiconductor Software
 * License Agreement with this file. If not, please write to:
 * contact@alifsemi.com, or visit: https://alifsemi.com/license
 */

#ifndef PBP_SINK_H_
#define PBP_SINK_H_

int pbp_sink_start(void);
void pbp_sink_stop(void);
const char *pbp_broadcast_name(void);
int pbp_broadcast_name_set(const char *name);

#if IS_ENABLED(CONFIG_ZEPHYR_PBP_STATS)
unsigned long pbp_sink_rx_count(void);
#endif

#endif
