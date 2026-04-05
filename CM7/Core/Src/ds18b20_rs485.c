#include "ds18b20_rs485.h"
#include "app_config.h"
#include <string.h>

// --- Robustness: stale-hold is configurable; raw mode sets it to 0 ---
#define DS18_STALE_MS          ((uint32_t)APP_DS18_STALE_MS)
#define DS18_READ_RETRY_COUNT  1u      // extra read attempt on failure (same timeouts)
#define DS18_RETRY_DELAY_MS    2u      // small gap before retry

static uint32_t s_last_ok_ms = 0;
static uint8_t  s_fail_streak = 0;
static int      s_last_rc = 0;
static uint8_t  s_last_fc = 3u;
static uint8_t  s_last_valid_count = 0u;
static uint32_t s_recover_count = 0u;
static uint32_t s_low_valid_since_ms = 0u;
static uint32_t s_required_missing_since_ms = 0u;
static uint32_t s_last_recover_ms = 0u;
static uint8_t  s_autoreport_restore_pending = 0u;
static uint32_t s_autoreport_restore_due_ms = 0u;
static uint8_t  s_long_mode_restore_pending = 0u;
static uint8_t  s_addr_bias = 0u; /* 0 => start reg 0x0000, 1 => start reg 0x0001 */
static uint8_t  s_probe_reads_left = 0u;
static uint32_t s_last_alt_probe_ms = 0u;
static uint32_t s_low_reject_count[8] = {0u};
static uint32_t s_low_pending_ms[8] = {0u};
static int16_t  s_low_pending_temp10[8] = {0};
static uint8_t  s_low_pending[8] = {0u};
static uint8_t  s_low_pending_count[8] = {0u};
static uint16_t s_boot_pending_regs[8] = {0u};
static uint32_t s_boot_pending_ms = 0u;
static uint8_t  s_boot_pending = 0u;
static uint8_t  s_boot_pending_count = 0u;


#ifndef DS18_NO_SENSOR_RAW
#define DS18_NO_SENSOR_RAW (0x8000u)  /* RS485: brak czujnika / brak danych */
#endif

#ifndef APP_DS18_TEMP_MIN10
#define APP_DS18_TEMP_MIN10 (-550)   /* -55.0C: physical DS18 lower bound */
#endif

#ifndef APP_DS18_TEMP_MAX10
#define APP_DS18_TEMP_MAX10 (1250)   /* 125.0C: physical DS18 upper bound */
#endif

/*
 * DS18B20 RS485 module (Modbus RTU)
 *
 * This file is aligned to the current modbus_rtu.h API used in this project:
 * - modbus_rtu_write_single_reg_u16()
 * - modbus_rtu_read_holding_buf(..., out, out_cap)
 * - modbus_rtu_t has rx_timeout_ms / tx_timeout_ms (no timeout_us)
 */

#define DS18_AUTO_REPORT_REG   (0x00FDu)  /* commonly used on these modules */
#define DS18_LONG_CABLE_REG    (0x00F3u)  /* N4DSC08: long probe cable compensation */

static void ds18_invalidate_all(ds18b20_rs485_t *dev)
{
  if (!dev) return;
  dev->valid = 0u;
  dev->temp10_main = 0;
  for (uint8_t i = 0u; i < 8u; i++)
    dev->regs[i] = DS18_NO_SENSOR_RAW;
}

static uint16_t ds18_cfg_reg(uint16_t base_reg)
{
  return (uint16_t)(base_reg + (uint16_t)s_addr_bias);
}

static uint8_t ds18_count_valid(const uint16_t *regs)
{
  uint8_t n = 0u;
  for (uint8_t i = 0u; i < 8u; i++)
  {
    const int16_t temp10 = (int16_t)regs[i];
    if ((regs[i] != DS18_NO_SENSOR_RAW) &&
        (temp10 >= (int16_t)APP_DS18_TEMP_MIN10) &&
        (temp10 <= (int16_t)APP_DS18_TEMP_MAX10)) n++;
  }
  return n;
}

static uint8_t ds18_raw_plausible(uint16_t raw)
{
  const int16_t temp10 = (int16_t)raw;
  return (uint8_t)((raw != DS18_NO_SENSOR_RAW) &&
                   (temp10 >= (int16_t)APP_DS18_TEMP_MIN10) &&
                   (temp10 <= (int16_t)APP_DS18_TEMP_MAX10));
}

static uint8_t ds18_raw_zero_like(uint16_t raw)
{
  if (ds18_raw_plausible(raw) == 0u) return 0u;
  return (uint8_t)(((int16_t)raw) <= (int16_t)APP_DS18_ZERO_SUSPECT10);
}

static uint8_t ds18_raw_present(uint16_t raw)
{
  return ds18_raw_plausible(raw);
}

static uint8_t ds18_present_mask(const uint16_t *regs)
{
  uint8_t mask = 0u;
  if (!regs) return 0u;
  for (uint8_t i = 0u; i < 8u; i++)
  {
    if (ds18_raw_present(regs[i]) != 0u)
      mask |= (uint8_t)(1u << i);
  }
  return mask;
}

static uint8_t ds18_required_mask(const ds18b20_rs485_t *dev)
{
  uint8_t mask = 0u;
  if (!dev) return 0u;

  if ((dev->main_ch >= 1u) && (dev->main_ch <= 8u))
    mask |= (uint8_t)(1u << (uint8_t)(dev->main_ch - 1u));
#if ((APP_DS18_CH_CWU >= 1u) && (APP_DS18_CH_CWU <= 8u))
  mask |= (uint8_t)(1u << (uint8_t)(APP_DS18_CH_CWU - 1u));
#endif
#if ((APP_DS18_CH_ZCWU >= 1u) && (APP_DS18_CH_ZCWU <= 8u))
  mask |= (uint8_t)(1u << (uint8_t)(APP_DS18_CH_ZCWU - 1u));
#endif
  return mask;
}

static uint8_t ds18_required_missing_mask(const ds18b20_rs485_t *dev, const uint16_t *regs)
{
  const uint8_t required = ds18_required_mask(dev);
  const uint8_t present = ds18_present_mask(regs);
  return (uint8_t)(required & (uint8_t)(~present));
}

static uint8_t ds18_prefix_present_count(const uint16_t *regs)
{
  uint8_t n = 0u;
  if (!regs) return 0u;
  for (uint8_t i = 0u; i < 8u; i++)
  {
    if (ds18_raw_present(regs[i]) == 0u) break;
    n++;
  }
  return n;
}

static uint32_t ds18_frame_score(const uint16_t *regs, uint8_t main_idx, uint8_t required_mask)
{
  uint32_t score = 0u;
  uint8_t absent_seen = 0u;
  const uint8_t valid_cnt = ds18_count_valid(regs);
  const uint8_t prefix_cnt = ds18_prefix_present_count(regs);

  if (!regs || main_idx >= 8u) return 0xFFFFFFFFu;
  if (ds18_raw_present(regs[main_idx]) == 0u) score += 100000u;
  {
    const uint8_t missing_required = (uint8_t)(required_mask & (uint8_t)(~ds18_present_mask(regs)));
    for (uint8_t i = 0u; i < 8u; i++)
    {
      if ((missing_required & (uint8_t)(1u << i)) != 0u)
        score += (uint32_t)(25000u + (uint32_t)i * 1000u);
    }
  }
  score += (uint32_t)(8u - valid_cnt) * 1000u;
  score += (uint32_t)(8u - prefix_cnt) * 100u;

  for (uint8_t i = 0u; i < 8u; i++)
  {
    const uint16_t raw = regs[i];
    const uint8_t present = ds18_raw_present(raw);
    const uint8_t zero_like = ds18_raw_zero_like(raw);
    if (present == 0u) absent_seen = 1u;
    if ((absent_seen != 0u) && (present != 0u)) score += 50u;
    if (zero_like != 0u) score += (uint32_t)(200u + (uint32_t)i * 10u);
  }

  return score;
}

static uint8_t ds18_frame_better(const uint16_t *cur, const uint16_t *cand, uint8_t main_idx, uint8_t required_mask)
{
  const uint32_t score_cur = ds18_frame_score(cur, main_idx, required_mask);
  const uint32_t score_cand = ds18_frame_score(cand, main_idx, required_mask);
  if (score_cand < score_cur) return 1u;
  if (score_cand > score_cur) return 0u;
  if (ds18_raw_present(cur[main_idx]) == 0u && ds18_raw_present(cand[main_idx]) != 0u) return 1u;
  return 0u;
}

static int16_t ds18_abs16(int16_t v)
{
  return (v < 0) ? (int16_t)(-v) : v;
}

static void ds18_low_pending_clear(uint8_t idx)
{
  if (idx >= 8u) return;
  s_low_pending[idx] = 0u;
  s_low_pending_count[idx] = 0u;
  s_low_pending_ms[idx] = 0u;
  s_low_pending_temp10[idx] = 0;
}

static void ds18_boot_pending_clear(void)
{
  memset(s_boot_pending_regs, 0, sizeof(s_boot_pending_regs));
  s_boot_pending_ms = 0u;
  s_boot_pending = 0u;
  s_boot_pending_count = 0u;
}

static uint8_t ds18_boot_frame_match(const uint16_t *a, const uint16_t *b, uint8_t main_idx)
{
  if (!a || !b) return 0u;
  if (main_idx >= 8u) return 0u;
  if (ds18_raw_present(a[main_idx]) == 0u || ds18_raw_present(b[main_idx]) == 0u) return 0u;
  if (ds18_count_valid(a) != ds18_count_valid(b)) return 0u;

  for (uint8_t i = 0u; i < 8u; i++)
  {
    const uint8_t a_na = (ds18_raw_present(a[i]) == 0u) ? 1u : 0u;
    const uint8_t b_na = (ds18_raw_present(b[i]) == 0u) ? 1u : 0u;
    if (a_na != b_na) return 0u;
    if (a_na == 0u)
    {
      const int16_t diff10 = ds18_abs16((int16_t)((int16_t)a[i] - (int16_t)b[i]));
      if (diff10 > (int16_t)APP_DS18_BOOT_CONFIRM_MATCH10)
        return 0u;
    }
  }
  return 1u;
}

static uint8_t ds18_boot_frame_accept(const uint16_t *regs, uint32_t now_ms, uint8_t main_idx)
{
  uint8_t count;

  if (!regs) return 0u;
  if ((uint8_t)APP_DS18_BOOT_CONFIRM_COUNT <= 1u) return 1u;
  if (main_idx >= 8u) return 0u;
  if (ds18_raw_present(regs[main_idx]) == 0u) return 0u;

  if ((s_boot_pending == 0u) ||
      ((uint32_t)(now_ms - s_boot_pending_ms) > (uint32_t)APP_DS18_BOOT_PENDING_MAX_MS) ||
      (ds18_boot_frame_match(s_boot_pending_regs, regs, main_idx) == 0u))
  {
    memcpy(s_boot_pending_regs, regs, sizeof(s_boot_pending_regs));
    s_boot_pending_ms = now_ms;
    s_boot_pending = 1u;
    s_boot_pending_count = 1u;
    return 0u;
  }

  count = s_boot_pending_count;
  if (count < 0xFFu) count++;
  s_boot_pending_count = count;
  memcpy(s_boot_pending_regs, regs, sizeof(s_boot_pending_regs));
  s_boot_pending_ms = now_ms;
  if (count >= (uint8_t)APP_DS18_BOOT_CONFIRM_COUNT)
  {
    ds18_boot_pending_clear();
    return 1u;
  }
  return 0u;
}

static uint8_t ds18_is_suspicious_low(uint16_t prev_raw, uint16_t curr_raw)
{
  int16_t prev10;
  int16_t curr10;
  int16_t delta10;

  if (ds18_raw_plausible(prev_raw) == 0u || ds18_raw_plausible(curr_raw) == 0u) return 0u;

  prev10 = (int16_t)prev_raw;
  curr10 = (int16_t)curr_raw;
  delta10 = ds18_abs16((int16_t)(curr10 - prev10));

  if (curr10 > (int16_t)APP_DS18_LOW_SUSPECT10) return 0u;
  if (prev10 < (int16_t)(APP_DS18_LOW_SUSPECT10 + APP_DS18_LOW_DROP10)) return 0u;
  if (delta10 < (int16_t)APP_DS18_LOW_DROP10) return 0u;
  return 1u;
}

static uint8_t ds18_low_required_count(int16_t curr10)
{
  return (uint8_t)((curr10 <= (int16_t)APP_DS18_ZERO_SUSPECT10)
                     ? APP_DS18_ZERO_CONFIRM_COUNT
                     : APP_DS18_LOW_CONFIRM_COUNT);
}

static uint8_t ds18_low_pending_accept(uint8_t idx, int16_t curr10, uint32_t now_ms)
{
  int16_t diff10;
  uint8_t count;
  uint8_t need;

  if (idx >= 8u) return 0u;
  if (s_low_pending[idx] == 0u) return 0u;

  if ((uint32_t)(now_ms - s_low_pending_ms[idx]) > (uint32_t)APP_DS18_LOW_PENDING_MAX_MS)
  {
    ds18_low_pending_clear(idx);
    return 0u;
  }

  diff10 = ds18_abs16((int16_t)(curr10 - s_low_pending_temp10[idx]));
  if (diff10 > (int16_t)APP_DS18_LOW_CONFIRM10)
  {
    s_low_pending_temp10[idx] = curr10;
    s_low_pending_ms[idx] = now_ms;
    s_low_pending_count[idx] = 1u;
    return 0u;
  }

  count = s_low_pending_count[idx];
  if (count < 0xFFu) count++;
  s_low_pending_count[idx] = count;
  s_low_pending_temp10[idx] = curr10;
  s_low_pending_ms[idx] = now_ms;

  need = ds18_low_required_count(curr10);
  return (uint8_t)((count >= need) ? 1u : 0u);
}

static int ds18_read_fc(ds18b20_rs485_t *dev, uint8_t fc, uint16_t start_reg, uint16_t *out_regs)
{
  int rc;
  if (fc == 4u)
  {
    rc = modbus_rtu_read_input_buf(dev->mb, dev->addr, start_reg, 8u, out_regs, 8u);
    if (rc != 0 && DS18_READ_RETRY_COUNT > 0u)
    {
      HAL_Delay(DS18_RETRY_DELAY_MS);
      rc = modbus_rtu_read_input_buf(dev->mb, dev->addr, start_reg, 8u, out_regs, 8u);
    }
    return rc;
  }

  rc = modbus_rtu_read_holding_buf(dev->mb, dev->addr, start_reg, 8u, out_regs, 8u);
  if (rc != 0 && DS18_READ_RETRY_COUNT > 0u)
  {
    HAL_Delay(DS18_RETRY_DELAY_MS);
    rc = modbus_rtu_read_holding_buf(dev->mb, dev->addr, start_reg, 8u, out_regs, 8u);
  }
  return rc;
}

static int ds18_read_frame(ds18b20_rs485_t *dev, uint16_t start_reg, uint16_t *out_regs, uint8_t *out_fc)
{
  if (!dev || !out_regs) return -1;
  if (out_fc) *out_fc = 3u;
  return ds18_read_fc(dev, 3u, start_reg, out_regs);
}

static int ds18_read_best_variant(ds18b20_rs485_t *dev, uint16_t *out_regs, uint8_t *out_fc, uint16_t *out_start_reg)
{
  uint16_t best_regs[8] = {0u};
  uint16_t regs[8] = {0u};
  uint16_t starts[2] = {0u, 0u};
  uint8_t fcs[2] = {0u, 0u};
  uint8_t start_count = 1u;
  uint8_t fc_count = 1u;
  uint8_t best_fc = 3u;
  uint16_t best_start = 0u;
  uint8_t have_best = 0u;
  const uint8_t main_idx = (uint8_t)(dev->main_ch - 1u);
  const uint8_t required_mask = ds18_required_mask(dev);

  if (!dev || !out_regs) return -1;

  starts[0] = (uint16_t)s_addr_bias;
#if defined(APP_DS18_ADDR_BIAS_AUTODETECT) && (APP_DS18_ADDR_BIAS_AUTODETECT)
  starts[1] = (uint16_t)((s_addr_bias == 0u) ? 1u : 0u);
  start_count = 2u;
#endif

  fcs[0] = (s_last_fc == 4u) ? 4u : 3u;
#if defined(APP_DS18_TRY_FC04_FALLBACK) && (APP_DS18_TRY_FC04_FALLBACK)
  fcs[1] = (fcs[0] == 4u) ? 3u : 4u;
  fc_count = 2u;
#endif

  for (uint8_t si = 0u; si < start_count; si++)
  {
    for (uint8_t fi = 0u; fi < fc_count; fi++)
    {
      if (ds18_read_fc(dev, fcs[fi], starts[si], regs) != 0)
        continue;

      if ((have_best == 0u) || (ds18_frame_better(best_regs, regs, main_idx, required_mask) != 0u))
      {
        memcpy(best_regs, regs, sizeof(best_regs));
        best_fc = fcs[fi];
        best_start = starts[si];
        have_best = 1u;
      }
    }
  }

  if (have_best == 0u)
    return -1;

  memcpy(out_regs, best_regs, sizeof(best_regs));
  if (out_fc) *out_fc = best_fc;
  if (out_start_reg) *out_start_reg = best_start;
  return 0;
}

static void ds18_trigger_recovery(ds18b20_rs485_t *dev, uint32_t now_ms)
{
  if (!dev) return;
  if (s_last_recover_ms != 0u)
  {
    if ((uint32_t)(now_ms - s_last_recover_ms) < (uint32_t)APP_DS18_RECOVERY_RETRY_MS)
      return;
  }

  s_last_recover_ms = now_ms;
  if (s_recover_count < 0xFFFFFFFFu) s_recover_count++;

  /* Re-arm the same quiet-start sequence used on boot. */
  dev->cfg_done = 0u;
  dev->cfg_tries = 0u;
  dev->holdoff_until_ms = now_ms + (uint32_t)APP_DS18_RECOVERY_QUIET_MS;
  dev->next_ms = dev->holdoff_until_ms;
  s_low_valid_since_ms = 0u;
  s_required_missing_since_ms = 0u;
  s_probe_reads_left = (uint8_t)APP_DS18_PROBE_SUCCESS_BUDGET;
  s_last_alt_probe_ms = 0u;
  s_autoreport_restore_pending = 0u;
  s_autoreport_restore_due_ms = 0u;
  s_long_mode_restore_pending = 0u;
  ds18_invalidate_all(dev);
  memset(s_low_pending_ms, 0, sizeof(s_low_pending_ms));
  memset(s_low_pending_temp10, 0, sizeof(s_low_pending_temp10));
  memset(s_low_pending, 0, sizeof(s_low_pending));
  memset(s_low_pending_count, 0, sizeof(s_low_pending_count));
  ds18_boot_pending_clear();
}

#if defined(APP_DS18_REQUIRED_RECOVERY_ENABLE) && (APP_DS18_REQUIRED_RECOVERY_ENABLE)
static void ds18_trigger_required_rescan(ds18b20_rs485_t *dev, uint32_t now_ms)
{
  if (!dev) return;
  if (s_last_recover_ms != 0u)
  {
    if ((uint32_t)(now_ms - s_last_recover_ms) < (uint32_t)APP_DS18_RECOVERY_RETRY_MS)
      return;
  }

#if defined(APP_DS18_RECOVERY_WRITE_LONG_MODE) && (APP_DS18_RECOVERY_WRITE_LONG_MODE)
  if (s_long_mode_restore_pending == 0u)
  {
    const uint16_t pulse_v = (APP_DS18_LONG_CABLE_MODE != 0u) ? 0u : 1u;
    int rc_pulse = modbus_rtu_write_single_reg_u16(dev->mb, dev->addr,
                                                   ds18_cfg_reg((uint16_t)DS18_LONG_CABLE_REG),
                                                   pulse_v);
    if (rc_pulse == 0)
    {
      s_last_recover_ms = now_ms;
      if (s_recover_count < 0xFFFFFFFFu) s_recover_count++;
      s_long_mode_restore_pending = 1u;
      ds18_invalidate_all(dev);
      dev->cfg_done = 0u;
      dev->cfg_tries = 0u;
      dev->holdoff_until_ms = now_ms + (uint32_t)APP_DS18_RECOVERY_QUIET_MS;
      dev->next_ms = dev->holdoff_until_ms;
      s_required_missing_since_ms = 0u;
      s_last_alt_probe_ms = 0u;
      return;
    }
  }
#endif

#if defined(APP_DS18_RECOVERY_TOGGLE_AUTOREPORT) && (APP_DS18_RECOVERY_TOGGLE_AUTOREPORT)
  if (s_autoreport_restore_pending == 0u)
  {
    const uint16_t v = (uint16_t)APP_DS18_RECOVERY_AUTOREPORT_SEC;
    int rc = modbus_rtu_write_single_reg_u16(dev->mb, dev->addr, ds18_cfg_reg((uint16_t)DS18_AUTO_REPORT_REG), v);
    if (rc == 0)
    {
      s_last_recover_ms = now_ms;
      if (s_recover_count < 0xFFFFFFFFu) s_recover_count++;
      s_autoreport_restore_pending = 1u;
      ds18_invalidate_all(dev);
      s_autoreport_restore_due_ms = now_ms + (uint32_t)APP_DS18_RECOVERY_QUIET_MS;
      dev->holdoff_until_ms = s_autoreport_restore_due_ms;
      dev->next_ms = dev->holdoff_until_ms;
      s_required_missing_since_ms = 0u;
      s_last_alt_probe_ms = 0u;
      return;
    }
  }
#endif

  ds18_trigger_recovery(dev, now_ms);
}
#endif

void ds18b20_rs485_init(ds18b20_rs485_t *dev, modbus_rtu_t *mb, uint8_t slave_addr,
                        uint8_t main_ch, uint32_t poll_ms)
{

  // reset internal stats (single instance expected)
  s_last_ok_ms = 0;
  s_fail_streak = 0;
  s_last_rc = 0;
  s_last_fc = 3u;
  s_last_valid_count = 0u;
  s_recover_count = 0u;
  s_low_valid_since_ms = 0u;
  s_required_missing_since_ms = 0u;
  s_last_recover_ms = 0u;
  s_autoreport_restore_pending = 0u;
  s_autoreport_restore_due_ms = 0u;
  s_long_mode_restore_pending = 0u;
  s_addr_bias = (uint8_t)((APP_DS18_ADDR_BIAS_DEFAULT != 0u) ? 1u : 0u);
  s_probe_reads_left = (uint8_t)APP_DS18_PROBE_SUCCESS_BUDGET;
  s_last_alt_probe_ms = 0u;
  memset(s_low_reject_count, 0, sizeof(s_low_reject_count));
  memset(s_low_pending_ms, 0, sizeof(s_low_pending_ms));
  memset(s_low_pending_temp10, 0, sizeof(s_low_pending_temp10));
  memset(s_low_pending, 0, sizeof(s_low_pending));
  memset(s_low_pending_count, 0, sizeof(s_low_pending_count));
  ds18_boot_pending_clear();
  if (!dev) return;
  dev->mb = mb;
  dev->addr = slave_addr;
  dev->main_ch = (main_ch >= 1u && main_ch <= 8u) ? main_ch : 1u;
  dev->poll_ms = poll_ms ? poll_ms : 1000u;
  dev->holdoff_until_ms = HAL_GetTick() + (uint32_t)APP_DS18_BOOT_QUIET_MS;
  dev->next_ms = dev->holdoff_until_ms;
  dev->valid = 0;
  dev->temp10_main = 0;
  for (int i = 0; i < 8; i++) dev->regs[i] = DS18_NO_SENSOR_RAW;
  dev->cfg_done = 0;
  dev->cfg_tries = 0;
}

void ds18b20_rs485_request(ds18b20_rs485_t *dev)
{
  if (!dev) return;
  if ((int32_t)(HAL_GetTick() - dev->holdoff_until_ms) < 0)
  {
    dev->next_ms = dev->holdoff_until_ms;
  }
  else
  {
    dev->next_ms = 0; /* force read on next task() */
  }
}

static uint8_t ds18_try_config(ds18b20_rs485_t *dev, uint32_t now_ms)
{
  if (!dev || !dev->mb) return 0u;

  if (dev->cfg_done != 0u) return 0u;

#if !(defined(APP_DS18_DISABLE_AUTOREPORT_WRITE) && (APP_DS18_DISABLE_AUTOREPORT_WRITE)) && \
    !(defined(APP_DS18_LONG_CABLE_MODE_WRITE) && (APP_DS18_LONG_CABLE_MODE_WRITE))
  (void)now_ms;
  dev->cfg_done = 1u;
  dev->cfg_tries = 0u;
  s_autoreport_restore_pending = 0u;
  s_autoreport_restore_due_ms = 0u;
  s_long_mode_restore_pending = 0u;
  return 0u;
#else
  if (dev->cfg_tries >= (uint8_t)APP_DS18_CFG_RETRY_MAX)
  {
    dev->cfg_done = 1u;
    s_autoreport_restore_pending = 0u;
    s_autoreport_restore_due_ms = 0u;
    s_long_mode_restore_pending = 0u;
    return 0u;
  }

#if defined(APP_DS18_DISABLE_AUTOREPORT_WRITE) && (APP_DS18_DISABLE_AUTOREPORT_WRITE)
  if (modbus_rtu_write_single_reg_u16(dev->mb, dev->addr,
                                      ds18_cfg_reg((uint16_t)DS18_AUTO_REPORT_REG),
                                      0u) != 0)
  {
    if (dev->cfg_tries < 0xFFu) dev->cfg_tries++;
    return 0u;
  }
#endif

#if defined(APP_DS18_LONG_CABLE_MODE_WRITE) && (APP_DS18_LONG_CABLE_MODE_WRITE)
  if (modbus_rtu_write_single_reg_u16(dev->mb, dev->addr,
                                      ds18_cfg_reg((uint16_t)DS18_LONG_CABLE_REG),
                                      (uint16_t)((APP_DS18_LONG_CABLE_MODE != 0u) ? 1u : 0u)) != 0)
  {
    if (dev->cfg_tries < 0xFFu) dev->cfg_tries++;
    return 0u;
  }
#endif

  dev->cfg_done = 1u;
  dev->cfg_tries = 0u;
  s_autoreport_restore_pending = 0u;
  s_autoreport_restore_due_ms = 0u;
  s_long_mode_restore_pending = 0u;

#if defined(APP_DS18_CFG_SETTLE_MS) && (APP_DS18_CFG_SETTLE_MS > 0u)
  dev->holdoff_until_ms = now_ms + (uint32_t)APP_DS18_CFG_SETTLE_MS;
  dev->next_ms = dev->holdoff_until_ms;
  return 1u;
#else
  (void)now_ms;
  return 0u;
#endif
#endif
}

void ds18b20_rs485_task(ds18b20_rs485_t *dev, uint32_t now_ms)
{
  if (!dev || !dev->mb) return;

  if ((int32_t)(now_ms - dev->holdoff_until_ms) < 0)
    return;

  if (dev->next_ms != 0 && (int32_t)(now_ms - dev->next_ms) < 0)
    return;

  dev->next_ms = now_ms + dev->poll_ms;

  if (ds18_try_config(dev, now_ms) != 0u)
    return;

  uint16_t regs[8] = {0};
  uint8_t fc_used = 3u;
  int rc = ds18_read_frame(dev, (uint16_t)s_addr_bias, regs, &fc_used);

#if defined(APP_DS18_ADDR_BIAS_AUTODETECT) && (APP_DS18_ADDR_BIAS_AUTODETECT)
  if (rc == 0)
  {
    uint8_t try_alt = 0u;
    const uint8_t valid_now = ds18_count_valid(regs);
    const uint8_t missing_required_now = ds18_required_missing_mask(dev, regs);
    if (s_probe_reads_left > 0u)
    {
      try_alt = 1u;
    }
#if defined(APP_DS18_EXPECT_MIN_VALID) && (APP_DS18_EXPECT_MIN_VALID > 0u)
    else if ((((valid_now < (uint8_t)APP_DS18_EXPECT_MIN_VALID) &&
               (s_last_alt_probe_ms == 0u || (uint32_t)(now_ms - s_last_alt_probe_ms) >= (uint32_t)APP_DS18_ALT_PROBE_MS))) ||
             ((missing_required_now != 0u) &&
              (s_last_alt_probe_ms == 0u || (uint32_t)(now_ms - s_last_alt_probe_ms) >= (uint32_t)APP_DS18_REQUIRED_PROBE_MS)))
    {
      try_alt = 1u;
    }
#else
    if (s_last_alt_probe_ms == 0u || (uint32_t)(now_ms - s_last_alt_probe_ms) >= (uint32_t)APP_DS18_ALT_PROBE_MS)
      try_alt = 1u;
#endif
    if (try_alt != 0u)
    {
      uint16_t regs_best[8] = {0u};
      uint8_t fc_best = fc_used;
      uint16_t start_best = (uint16_t)s_addr_bias;
      s_last_alt_probe_ms = now_ms;
      if (ds18_read_best_variant(dev, regs_best, &fc_best, &start_best) == 0)
      {
        const uint8_t main_idx = (uint8_t)(dev->main_ch - 1u);
        if (ds18_frame_better(regs, regs_best, main_idx, ds18_required_mask(dev)) != 0u)
        {
          memcpy(regs, regs_best, sizeof(regs_best));
          fc_used = fc_best;
          s_addr_bias = (uint8_t)start_best;
        }
      }
    }
  }
#endif

  if (rc == 0) s_last_fc = fc_used;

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
      ds18_invalidate_all(dev);
    }
    return;
  }

  // Successful read
  s_last_rc = 0;
  s_fail_streak = 0u;

  const uint8_t valid_cnt = ds18_count_valid(regs);
  const uint8_t missing_required = ds18_required_missing_mask(dev, regs);
  s_last_valid_count = valid_cnt;
  if (s_probe_reads_left > 0u) s_probe_reads_left--;

  {
    const uint8_t main_idx = (uint8_t)(dev->main_ch - 1u);
    if ((s_last_ok_ms == 0u) && (valid_cnt > 0u))
    {
      if (ds18_boot_frame_accept(regs, now_ms, main_idx) == 0u)
      {
        s_last_rc = -35;
        ds18_invalidate_all(dev);
        return;
      }
    }
    else
    {
      ds18_boot_pending_clear();
    }
  }

#if defined(APP_DS18_EXPECT_MIN_VALID) && (APP_DS18_EXPECT_MIN_VALID > 0u)
  if (valid_cnt < (uint8_t)APP_DS18_EXPECT_MIN_VALID)
  {
    if (dev->cfg_done == 0u)
    {
      s_low_valid_since_ms = 0u;
    }
    else if (s_low_valid_since_ms == 0u)
    {
      s_low_valid_since_ms = now_ms;
    }
    else if ((uint32_t)(now_ms - s_low_valid_since_ms) >= (uint32_t)APP_DS18_RECOVERY_HOLD_MS)
    {
      ds18_trigger_recovery(dev, now_ms);
    }
    s_required_missing_since_ms = 0u;
  }
  else
  {
    s_low_valid_since_ms = 0u;
    if (missing_required != 0u)
    {
      if (s_autoreport_restore_pending != 0u)
      {
        s_required_missing_since_ms = 0u;
      }
      else if (s_required_missing_since_ms == 0u)
      {
        s_required_missing_since_ms = now_ms;
      }
#if defined(APP_DS18_REQUIRED_RECOVERY_ENABLE) && (APP_DS18_REQUIRED_RECOVERY_ENABLE)
      else if ((uint32_t)(now_ms - s_required_missing_since_ms) >= (uint32_t)APP_DS18_REQUIRED_RECOVERY_HOLD_MS)
      {
        ds18_trigger_required_rescan(dev, now_ms);
      }
#endif
    }
    else
    {
      s_required_missing_since_ms = 0u;
    }
  }
#endif

  for (int i = 0; i < 8; i++)
  {
    const uint16_t prev_raw = dev->regs[i];
    const uint16_t curr_raw = regs[i];
    const uint8_t is_main = (uint8_t)(i == (int)(dev->main_ch - 1u));

    if ((curr_raw != DS18_NO_SENSOR_RAW) && (ds18_raw_plausible(curr_raw) == 0u))
    {
      if (s_low_reject_count[i] < 0xFFFFFFFFu) s_low_reject_count[i]++;
      regs[i] = (ds18_raw_plausible(prev_raw) != 0u) ? prev_raw : DS18_NO_SENSOR_RAW;
      ds18_low_pending_clear((uint8_t)i);
      continue;
    }

    if ((is_main == 0u) &&
        (ds18_raw_zero_like(curr_raw) != 0u) &&
        (prev_raw == DS18_NO_SENSOR_RAW || ds18_raw_zero_like(prev_raw) != 0u))
    {
      dev->regs[i] = DS18_NO_SENSOR_RAW;
      ds18_low_pending_clear((uint8_t)i);
      continue;
    }

    if (ds18_is_suspicious_low(prev_raw, curr_raw) != 0u)
    {
      if (ds18_low_pending_accept((uint8_t)i, (int16_t)curr_raw, now_ms) != 0u)
      {
        ds18_low_pending_clear((uint8_t)i);
      }
      else
      {
        if (s_low_pending[i] == 0u)
        {
          s_low_pending[i] = 1u;
          s_low_pending_count[i] = 1u;
          s_low_pending_ms[i] = now_ms;
          s_low_pending_temp10[i] = (int16_t)curr_raw;
        }
        if (s_low_reject_count[i] < 0xFFFFFFFFu) s_low_reject_count[i]++;
        regs[i] = prev_raw;
        continue;
      }
    }
    else
    {
      ds18_low_pending_clear((uint8_t)i);
    }

    dev->regs[i] = regs[i];
  }

  /* Validity: treat the module as valid if ANY channel has a sensor. */
  uint8_t any_ok = 0u;
  for (int i = 0; i < 8; i++)
  {
    if (ds18_raw_present(dev->regs[i]) != 0u) { any_ok = 1u; break; }
  }

  /* Main channel (TEMP=...) */
  const uint8_t idx = (uint8_t)(dev->main_ch - 1u);
  const uint16_t raw = dev->regs[idx];
  if (ds18_raw_present(raw) != 0u)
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
  if (ds18_raw_present(raw) == 0u) return -4;

  *out_temp10 = (int16_t)raw;
  return 0;
}

uint8_t ds18b20_rs485_valid(const ds18b20_rs485_t *dev)
{
  return dev ? dev->valid : 0u;
}

int ds18b20_rs485_get_raw_u16(const ds18b20_rs485_t *dev, uint8_t ch_1to8, uint16_t *out_raw)
{
  if (!dev || !out_raw) return -1;
  if (ch_1to8 < 1u || ch_1to8 > 8u) return -2;
  *out_raw = dev->regs[ch_1to8 - 1u];
  return 0;
}

int ds18b20_rs485_get_signal_diag(const ds18b20_rs485_t *dev,
                                  uint8_t ch_1to8,
                                  uint32_t *out_low_reject_count,
                                  uint8_t *out_low_pending,
                                  uint8_t *out_low_pending_count)
{
  const uint8_t idx = (uint8_t)(ch_1to8 - 1u);
  if (!dev) return -1;
  if (ch_1to8 < 1u || ch_1to8 > 8u) return -2;
  if (out_low_reject_count) *out_low_reject_count = s_low_reject_count[idx];
  if (out_low_pending) *out_low_pending = s_low_pending[idx];
  if (out_low_pending_count) *out_low_pending_count = s_low_pending_count[idx];
  return 0;
}

int ds18b20_rs485_get_diag(const ds18b20_rs485_t *dev,
                           int *out_last_rc,
                           uint8_t *out_fail_streak,
                           uint32_t *out_last_ok_ms,
                           uint8_t *out_last_fc,
                           uint8_t *out_last_valid_count,
                           uint32_t *out_recover_count)
{
  if (!dev) return -1;
  if (out_last_rc) *out_last_rc = s_last_rc;
  if (out_fail_streak) *out_fail_streak = s_fail_streak;
  if (out_last_ok_ms) *out_last_ok_ms = s_last_ok_ms;
  if (out_last_fc) *out_last_fc = s_last_fc;
  if (out_last_valid_count) *out_last_valid_count = s_last_valid_count;
  if (out_recover_count) *out_recover_count = s_recover_count;
  return 0;
}
