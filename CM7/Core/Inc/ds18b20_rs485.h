#pragma once
#include <stdint.h>
#include "modbus_rtu.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  modbus_rtu_t *mb;
  uint8_t addr;

  uint8_t main_ch;      /* 1..8 */
  uint32_t poll_ms;
  uint32_t next_ms;
  uint32_t holdoff_until_ms;

  uint8_t valid;
  int16_t temp10_main;

  /* last raw registers (CH1..CH8) */
  uint16_t regs[8];

  uint8_t cfg_done;
  uint8_t cfg_tries;
} ds18b20_rs485_t;

/* init:
 * - slave_addr: Modbus address
 * - main_ch: 1..8 used for TEMP output
 * - poll_ms: periodic read interval
 */
void ds18b20_rs485_init(ds18b20_rs485_t *dev, modbus_rtu_t *mb, uint8_t slave_addr,
                        uint8_t main_ch, uint32_t poll_ms);

/* call frequently */
void ds18b20_rs485_task(ds18b20_rs485_t *dev, uint32_t now_ms);

/* request earlier update; non-blocking */
void ds18b20_rs485_request(ds18b20_rs485_t *dev);

/* Get temp in 0.1°C for given channel (1..8). Returns 0 if available and valid. */
int  ds18b20_rs485_get_temp10(const ds18b20_rs485_t *dev, uint8_t ch_1to8, int16_t *out_temp10);

uint8_t ds18b20_rs485_valid(const ds18b20_rs485_t *dev);

/* Raw register value for channel (1..8), without validity filtering. */
int  ds18b20_rs485_get_raw_u16(const ds18b20_rs485_t *dev, uint8_t ch_1to8, uint16_t *out_raw);
int  ds18b20_rs485_get_signal_diag(const ds18b20_rs485_t *dev,
                                   uint8_t ch_1to8,
                                   uint32_t *out_low_reject_count,
                                   uint8_t *out_low_pending,
                                   uint8_t *out_low_pending_count);

/* Driver diagnostics for GETD and low-level troubleshooting. */
int  ds18b20_rs485_get_diag(const ds18b20_rs485_t *dev,
                            int *out_last_rc,
                            uint8_t *out_fail_streak,
                            uint32_t *out_last_ok_ms,
                            uint8_t *out_last_fc,
                            uint8_t *out_last_valid_count,
                            uint32_t *out_recover_count);

#ifdef __cplusplus
}
#endif
