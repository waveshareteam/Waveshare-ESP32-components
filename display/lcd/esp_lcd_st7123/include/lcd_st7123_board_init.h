#pragma once

#include <stddef.h>
#include "esp_lcd_st7123.h"

#ifdef __cplusplus
extern "C" {
#endif
const st7123_lcd_init_cmd_t *lcd_st7123_board_init_cmds(size_t *count);
#ifdef __cplusplus
}
#endif
