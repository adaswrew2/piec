#include "modules.h"
#include <stdint.h>

__attribute__((weak)) int modules_get_th_temp10(uint8_t idx_1to2, int16_t *out_temp10)
{
  (void)idx_1to2;
  if (out_temp10) *out_temp10 = 0;
  return -1;
}

__attribute__((weak)) int modules_get_th_hum10(uint8_t idx_1to2, uint16_t *out_hum10)
{
  (void)idx_1to2;
  if (out_hum10) *out_hum10 = 0;
  return -1;
}

__attribute__((weak)) int modules_get_th_last_rc(uint8_t idx_1to2, int *out_rc)
{
  (void)idx_1to2;
  if (out_rc) *out_rc = 0;
  return -1;
}
