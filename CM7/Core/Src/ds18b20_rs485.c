#include "ds18b20_rs485.h"

// --- Robustness: tolerate short RS485/Modbus glitches without zeroing out temps ---
#define DS18_STALE_MS          8000u   // keep last good temps for up to 8s
#define DS18_READ_RETRY_COUNT  1u      // extra read attempt on failure (same timeouts)
#define DS18_RETRY_DELAY_MS    2u      // small gap before retry

static uint32_t s_last_ok_ms = 0;
static uint8_t  s_fail_streak = 0;
static int      s_last_rc = 0;


#ifndef DS18_NO_SENSOR_RAW
#define DS18_NO_SENSOR_RAW (0x8000u)  /* RS485: brak czujnika / brak danych */
#endif

#include "app_config.h"

/*
 * DS18B20 RS485 module (Modbus RTU)
 *
 * This file is aligned to the current modbus_rtu.h API used in this project:
 * - modbus_rtu_write_single_reg_u16()
 * - modbus_rtu_read_holding_buf(..., out, out_cap)
 * - modbus_rtu_t has rx_timeout_ms / tx_timeout_ms (no timeout_us)
 */

#define DS18_AUTO_REPORT_REG   (0x00FDu)  /* commonly used on these modules */

void ds18b20_rs485_init(ds18b20_rs485_t *dev, modbus_rtu_t *mb, uint8_t slave_addr,
                        uint8_t main_ch, uint32_t poll_ms)
{

  // reset internal stats (single instance expected)
  s_last_ok_ms = 0;
  s_fail_streak = 0;
  s_last_rc = 0;
if (!dev) return;
  dev->mb = mb;
  dev->addr = slave_addr;
  dev->main_ch = (main_ch >= 1u && main_ch <= 8u) ? main_ch : 1u;
  dev->poll_ms = poll_ms ? poll_ms : 1000u;
  dev->next_ms = 0;
  dev->valid = 0;
  dev->temp10_main = 0;
  for (int i = 0; i < 8; i++) dev->regs[i] = 0;
  dev->cfg_done = 0;
}

void ds18b20_rs485_request(ds18b20_rs485_t *dev)
{
  if (!dev) return;
  dev->next_ms = 0; /* force read on next task() */
}

static void ds18_try_config(ds18b20_rs485_t *dev)
{
  if (!dev || !dev->mb || dev->cfg_done) return;

  /*
   * Disable unsolicited auto-report frames (query mode).
   * IMPORTANT: do NOT mark cfg_done if the write failed; otherwise we keep auto-report enabled
   * and it can periodically collide with our Modbus reads (NA / timeouts).
   */
  int rc = modbus_rtu_write_single_reg_u16(dev->mb, dev->addr, (uint16_t)DS18_AUTO_REPORT_REG, 0u);
  if (rc == 0) {
    dev->cfg_done = 1;
  }
}

void ds18b20_rs485_task(ds18b20_rs485_t *dev, uint32_t now_ms)
{
  if (!dev || !dev->mb) return;

  if (dev->next_ms != 0 && (int32_t)(now_ms - dev->next_ms) < 0)
    return;

  dev->next_ms = now_ms + dev->poll_ms;

  ds18_try_config(dev);

  uint16_t regs[8] = {0};
  int rc = modbus_rtu_read_holding_buf(dev->mb, dev->addr, 0x0000u, 8u, regs, 8u);

  // One quick retry helps with occasional line noise / turn-around glitches (no timeout changes).
  if (rc != 0)
  {
    s_last_rc = rc;
    if (DS18_READ_RETRY_COUNT > 0u)
    {
      HAL_Delay(DS18_RETRY_DELAY_MS);
      rc = modbus_rtu_read_holding_buf(dev->mb, dev->addr, 0x0000u, 8u, regs, 8u);
    }
  }

  if (rc != 0)
  {
    // Do NOT immediately drop to NA for short glitches — keep last good values for a limited time.
    s_last_rc = rc;
    if (s_fail_streak < 255u) s_fail_streak++;

    if (s_last_ok_ms != 0u && (uint32_t)(now_ms - s_last_ok_ms) <= DS18_STALE_MS)
    {
      dev->valid = 1u; // still within stale window; regs stay unchanged
    }
    else
    {
      dev->valid = 0u;
    }
    return;
  }

  // Successful read
  s_last_rc = 0;
  s_fail_streak = 0u;
  for (int i = 0; i < 8; i++) dev->regs[i] = regs[i];

  /* Validity: treat the module as valid if ANY channel has a sensor. */
  uint8_t any_ok = 0u;
  for (int i = 0; i < 8; i++)
  {
    if (dev->regs[i] != DS18_NO_SENSOR_RAW) { any_ok = 1u; break; }
  }

  /* Main channel (TEMP=...) */
  const uint8_t idx = (uint8_t)(dev->main_ch - 1u);
  const uint16_t raw = dev->regs[idx];
  if (raw != DS18_NO_SENSOR_RAW)
  {
    dev->temp10_main = (int16_t)raw;
  }

  dev->valid = any_ok;
  if (any_ok) { s_last_ok_ms = now_ms; }
  else        { s_last_ok_ms = 0u; }
}

int ds18b20_rs485_get_temp10(const ds18b20_rs485_t *dev, uint8_t ch_1to8, int16_t *out_temp10)
{
  if (!dev || !out_temp10) return -1;
  if (ch_1to8 < 1u || ch_1to8 > 8u) return -2;

  const uint16_t raw = dev->regs[ch_1to8 - 1u];
  if (!dev->valid) return -3;
  if (raw == DS18_NO_SENSOR_RAW) return -4;

  *out_temp10 = (int16_t)raw;
  return 0;
}

uint8_t ds18b20_rs485_valid(const ds18b20_rs485_t *dev)
{
  return dev ? dev->valid : 0u;
}
