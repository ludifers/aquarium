#pragma once
#include <stdbool.h>

void lcd_start(void);
void lcd_show_lux(float lux, bool ok);
void lcd_show_status(const char *text, bool bright);
