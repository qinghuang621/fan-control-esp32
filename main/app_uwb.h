#pragma once

#include <stdint.h>

void app_uwb_init(void);
int app_uwb_dist_raw(void);
int app_uwb_dist_cm(void);
int app_uwb_snr_db(void);
uint32_t app_uwb_frames(void);
int64_t app_uwb_last_us(void);
