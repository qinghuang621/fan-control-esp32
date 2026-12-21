#pragma once

#include <stdbool.h>

void app_led_init(void);
void app_led_selftest(void);
void app_led_flush(void);
void app_led_set_on(bool on);
void app_led_set_color(char color);
bool app_led_is_on(void);
char app_led_get_color(void);
