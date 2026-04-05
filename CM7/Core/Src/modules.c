#include "modules.h"
#include "app_config.h"
#include "main.h"               /* HAL + global handles */
#include "lwip.h"               /* MX_LWIP_Process() */
#include <string.h>             /* memset */
#include <stddef.h>             /* offsetof */

#include "modbus_rtu.h"
#include "app_diag.h"
#include "ds18b20_rs485.h"
#include "dev_relay8_di8_modbus.h"

/* UART used for RS485 Modbus (from CubeMX) */
extern UART_HandleTypeDef huart4;

static inline uint16_t u16_bswap(uint16_t v)
{
  return (uint16_t)((uint16_t)(v << 8) | (uint16_t)(v >> 8));
}


/* --- IWDG (independent watchdog) "last resort" reset ---
   Implemented at register level to avoid HAL module dependency.
   If the main loop stalls (e.g., netcmd/modbus deadlock), MCU will reset.
*/
#ifndef APP_IWDG_ENABLE
#define APP_IWDG_ENABLE 1
#endif
#ifndef APP_IWDG_TIMEOUT_MS
#define APP_IWDG_TIMEOUT_MS 30000u
#endif
#ifndef APP_IWDG_LSI_HZ
#define APP_IWDG_LSI_HZ 32000u
#endif
static uint8_t g_iwdg1_started = 0u;

static void iwdg1_start_once(void)
{
#if APP_IWDG_ENABLE
  if (g_iwdg1_started) return;

  uint32_t timeout_ms = (uint32_t)APP_IWDG_TIMEOUT_MS;
  if (timeout_ms < 1000u) timeout_ms = 1000u;
  /* With LSI~32kHz, prescaler /256 and reload up to 0x0FFF, max is ~32.8s */
  if (timeout_ms > 32000u) timeout_ms = 32000u;

  const uint32_t presc_div = 256u;
  const uint32_t presc_reg = 6u; /* /256 */

  uint32_t reload = (timeout_ms * (uint32_t)APP_IWDG_LSI_HZ) / (presc_div * 1000u);
  if (reload == 0u) reload = 1u;
  reload -= 1u;
  if (reload > 0x0FFFu) reload = 0x0FFFu;

  /* Enable write access */
  IWDG1->KR = 0x5555u;
  /* Set prescaler and reload */
  IWDG1->PR  = presc_reg;
  IWDG1->RLR = reload;
  /* Wait for registers update (PVU/RVU/WVU) to clear */
  for (volatile uint32_t guard = 0u; guard < 200000u; guard++)
  {
    if (IWDG1->SR == 0u) break;
  }
  /* Reload and start */
  IWDG1->KR = 0xAAAAu;
  IWDG1->KR = 0xCCCCu;

  g_iwdg1_started = 1u;
#endif
}

static inline void iwdg1_kick(void)
{
#if APP_IWDG_ENABLE
  if (g_iwdg1_started)
  {
    IWDG1->KR = 0xAAAAu;
  }
#endif
}



/* Strong override for Modbus/LwIP long loops */
void app_watchdog_kick(void)
{
  iwdg1_kick();

  /*
   * Modbus/RS485 jest tu robiony blokujÄ…co (polling) i potrafi blokowaÄ‡ pÄ™tlÄ™ gĹ‚ĂłwnÄ…
   * przez setki ms (a w skrajnych przypadkach sekundy, gdy urzÄ…dzenie nie odpowiada).
   * JeĹĽeli w tym czasie nie woĹ‚amy MX_LWIP_Process(), to LwIP nie obsĹ‚uguje stosu TCP
   * i z zewnÄ…trz widaÄ‡ losowe opĂłĹşnienia / brak odpowiedzi ("empty response").
   *
   * Dlatego w dĹ‚ugich pÄ™tlach (modbus_rtu.c woĹ‚a app_watchdog_kick()) wykonujemy
   * odĹ›wieĹĽenie LwIP z lekkim throttlingiem.
   */
  static uint32_t last_lwip_ms = 0;
  uint32_t now = HAL_GetTick();
  if ((uint32_t)(now - last_lwip_ms) >= 5u) {
    extern uint8_t app_lwip_process_busy(void);
    if (app_lwip_process_busy()) {
      return;
    }
    last_lwip_ms = now;
    MX_LWIP_Process();
  }
}

typedef struct {
  modbus_rtu_t mb;

  ds18b20_rs485_t ds18;

#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
  uint8_t  ds18_last_tx[8];
  uint8_t  ds18_last_tx_len;
  uint8_t  ds18_last_rx[64];
  uint8_t  ds18_last_rx_len;
  uint32_t ds18_mb_last_isr;
  uint32_t ds18_mb_last_tx_ms;
  uint32_t ds18_mb_last_rx_ms;
  int32_t  ds18_mb_last_rc;
  uint32_t ds18_mb_tx_cnt;
  uint32_t ds18_mb_rx_cnt;
  uint32_t ds18_mb_ok_cnt;
  uint32_t ds18_mb_short_cnt;
  uint32_t ds18_mb_crc_cnt;
  uint32_t ds18_mb_exc_cnt;
#endif

  relay8_di8_modbus_t io1;
  relay8_di8_modbus_t io2;

#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
  int16_t  t3_temp10[3];
  uint8_t  t3_valid[3];
  int      t3_last_rc[3];
  uint32_t t3_last_ok_ms[3];
  uint32_t t3_next_poll_ms[3];
  uint8_t  t3_read_mode[3];
  uint16_t t3_last_raw[3];
  uint32_t t3_jump_reject_count[3];
  uint32_t t3_low_reject_count[3];
  int16_t  t3_step_pending_temp10[3];
  uint32_t t3_step_pending_ms[3];
  uint8_t  t3_step_pending[3];
  uint8_t  t3_step_pending_count[3];
  int16_t  t3_low_pending_temp10[3];
  uint32_t t3_low_pending_ms[3];
  uint8_t  t3_low_pending[3];
  uint8_t  t3_low_pending_count[3];
  uint32_t t3_mb_last_tx_ms[3];
  uint32_t t3_mb_last_rx_ms[3];
  uint32_t t3_mb_last_isr[3];
  int32_t  t3_mb_last_rc[3];
  uint32_t t3_mb_tx_cnt[3];
  uint32_t t3_mb_rx_cnt[3];
  uint32_t t3_mb_ok_cnt[3];
  uint32_t t3_mb_short_cnt[3];
  uint32_t t3_mb_crc_cnt[3];
  uint32_t t3_mb_exc_cnt[3];
#endif

  

#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
  int16_t  th_temp10[2];
  uint16_t th_hum10[2];
  uint8_t  th_valid[2];
  int      th_last_rc[2];
  uint32_t th_next_poll_ms[2];

  // Diagnostics / debugging (last successful read)
  uint16_t th_last_raw[2][2];   // [idx][0]=reg0, [idx][1]=reg1
  uint8_t  th_last_fmt[2];      // bit0=byteswap16, bit1=wordswap
  uint32_t th_last_ok_ms[2];    // timestamp of last rc==0


  // Modbus RTU diagnostics (TH configured addresses)
  uint8_t  th_last_tx[2][8];
  uint8_t  th_last_tx_len[2];
  uint8_t  th_last_rx[2][64];
  uint8_t  th_last_rx_len[2];
  uint32_t th_mb_last_isr[2];
  uint32_t th_mb_last_tx_ms[2];
  uint32_t th_mb_last_rx_ms[2];
  int32_t  th_mb_last_rc[2];
  uint32_t th_mb_tx_cnt[2];
  uint32_t th_mb_rx_cnt[2];
  uint32_t th_mb_ok_cnt[2];
  uint32_t th_mb_short_cnt[2];
  uint32_t th_mb_crc_cnt[2];
  uint32_t th_mb_exc_cnt[2];
  uint8_t  th_mb_last_addr;
#endif

#if defined(APP_FLAME_MB_ENABLE) && (APP_FLAME_MB_ENABLE)
  uint8_t  flame_valid;
  uint8_t  flame_state;
  uint8_t  flame_raw_digital;
  uint8_t  flame_event_known;
  uint8_t  flame_event_state;
  uint16_t flame_analog;
  uint16_t flame_uptime_s;
  uint16_t flame_last_regs[4];
  int      flame_last_rc;
  uint32_t flame_last_ok_ms;
  uint32_t flame_next_poll_ms;
  uint32_t flame_hold_until_ms;
  uint32_t flame_on_seq;
#endif

int16_t  temp10;
  uint8_t  temp_valid;

  uint16_t rel16; /* bit0=R1 ... bit15=R16 */
  uint16_t di16;  /* bit0=DI1 ... bit15=DI16 */

  uint32_t rs485_recover_count;
  uint32_t rs485_last_recover_ms;
  uint32_t rs485_blackout_since_ms;
  uint8_t  rs485_blackout_active;
  uint32_t rs485_diag_quiet_until_ms;

  /* Last direct-VFD command/result (RS485 Modbus path). */
  uint8_t  vfd_run;
  uint16_t vfd_hz10;
  int32_t  vfd_last_rc;
  uint32_t vfd_last_ms;
} modules_ctx_t;

static modules_ctx_t g_mod;
static void delay_watchdog_ms(uint32_t delay_ms);
static uint8_t g_t3_fail_streak[3] = {0u, 0u, 0u};
static uint8_t g_th_fail_streak[2] = {0u, 0u};
static uint8_t g_th_uart_mode[2] = { 0xFFu, 0xFFu };
static uint8_t g_th_reg_phase[2] = { 0u, 0u };
static uint8_t g_th_raw_mask[2] = { 0u, 0u };
static uint32_t g_th_raw_ms[2][2] = { {0u, 0u}, {0u, 0u} };

// Last Modbus addr seen in TX (only for TH diag)
static volatile uint8_t g_th_mb_last_addr = 0;
#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
static volatile uint8_t g_ds18_mb_last_addr = 0;
#endif

static inline uint8_t rs485_bg_poll_enabled(uint32_t now_ms)
{
  const uint32_t until_ms = g_mod.rs485_diag_quiet_until_ms;
  if (until_ms == 0u) return 1u;
  return (uint8_t)(((int32_t)(now_ms - until_ms) >= 0) ? 1u : 0u);
}

static inline uint8_t th_slot_enabled(uint8_t idx_0to1)
{
  if (idx_0to1 == 0u) return (uint8_t)(((uint8_t)APP_TH_ADDR1) != 0u);
  if (idx_0to1 == 1u) return (uint8_t)(((uint8_t)APP_TH_ADDR2) != 0u);
  return 0u;
}

static inline uint32_t th_slot_poll_ms(uint8_t idx_0to1)
{
  uint32_t ms = (idx_0to1 == 0u) ? (uint32_t)APP_TH_POLL_MS1 : (uint32_t)APP_TH_POLL_MS2;
  if (ms < 100u) ms = 100u;
  return ms;
}

static inline uint8_t th_slot_interleave_regs(uint8_t idx_0to1)
{
  if (idx_0to1 == 0u) return (uint8_t)((uint8_t)APP_TH_INTERLEAVE_REGS1 != 0u);
  if (idx_0to1 == 1u) return (uint8_t)((uint8_t)APP_TH_INTERLEAVE_REGS2 != 0u);
  return 0u;
}

static inline uint32_t th_slot_interleave_max_age_ms(uint8_t idx_0to1)
{
  uint32_t base_ms = th_slot_poll_ms(idx_0to1);
  if (base_ms > 0x7FFFFFFFu / 2u) base_ms = 0x7FFFFFFFu / 2u;
  base_ms <<= 1u;
  if (base_ms > (0xFFFFFFFFu - (uint32_t)APP_TH_INTERLEAVE_MAX_AGE_EXTRA_MS))
    return 0xFFFFFFFFu;
  return base_ms + (uint32_t)APP_TH_INTERLEAVE_MAX_AGE_EXTRA_MS;
}

static inline uint8_t th_due_slot(uint32_t now_ms)
{
  for (uint8_t probe = 0u; probe < 2u; probe++)
  {
    const uint8_t idx = probe;
    if (th_slot_enabled(idx) == 0u) continue;
    if ((int32_t)(now_ms - g_mod.th_next_poll_ms[idx]) >= 0) return idx;
  }
  return 0xFFu;
}
#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
static volatile uint8_t g_t3_mb_last_addr = 0u;
#endif

/* --------------------------------------------------------------------------
 * Persistent boiler settings (A/B slots + CRC32)
 * -------------------------------------------------------------------------- */
#ifndef APP_SETTINGS_BANK
#define APP_SETTINGS_BANK FLASH_BANK_1
#endif
#ifndef APP_SETTINGS_SLOT_A_SECTOR
#define APP_SETTINGS_SLOT_A_SECTOR FLASH_SECTOR_6
#endif
#ifndef APP_SETTINGS_SLOT_B_SECTOR
#define APP_SETTINGS_SLOT_B_SECTOR FLASH_SECTOR_7
#endif

#define BOILER_PERSIST_MAGIC   (0x53505242u) /* "BPRS" */
#define BOILER_PERSIST_VERSION (9u)

typedef struct __attribute__((packed, aligned(32))) {
  uint32_t magic;
  uint16_t version;
  uint16_t size;
  uint32_t seq;
  int16_t sp_target10;
  int16_t sp_max10;
  int16_t pump_unlock10;
  uint8_t mode;
  uint8_t autostart;
  uint8_t alarm_latched;
  uint8_t profile_active;
  uint8_t profile_source;
  uint8_t schedule_enabled;
  uint8_t speed_cwu_en;
  uint16_t speed_cwu_fan_hz10;
  uint8_t speed_cwu_ab_force;
  uint8_t speed_cwu_auto_off_lt_cwu;
  int16_t rtc_tz_min;
  uint8_t rtc_synced;
  uint8_t reserved0;
  uint32_t rtc_epoch_s;
  uint16_t shadow_pumps;
  uint16_t sch_minute_of_day[3];
  uint8_t sch_profile[3];
  uint8_t cwu_prio_en;
  uint8_t flame_shift_en;
  int16_t cwu_prio_temp10;
  int16_t tspr_temp10;
  uint16_t tspr_on_s;
  uint16_t feeder_shift_s;
  uint8_t fan_enable;
  uint8_t purge_fan_pct;
  uint8_t ign_fan_pct;
  uint8_t hi_fan_pct;
  uint8_t mid_fan_pct;
  uint8_t lo_fan_pct;
  uint8_t hold_fan_pct;
  uint8_t burnout_fan_pct;
  uint16_t fan_max_hz10;
  int16_t fan_hi_delta10;
  int16_t fan_mid_delta10;
  int16_t fan_lo_delta10;
  uint8_t ab_enable;
  int16_t ab_diff10;
  int16_t ab_hold_diff10;
  uint32_t ab_min_pause_ms;
  uint32_t ab_on_ms;
  int16_t burnout_spaliny10;
  uint8_t reserved[9];
  uint32_t crc32;
} boiler_persist_record_t;

typedef struct __attribute__((packed, aligned(32))) {
  uint32_t magic;
  uint16_t version;
  uint16_t size;
  uint32_t seq;
  int16_t sp_target10;
  int16_t sp_max10;
  int16_t pump_unlock10;
  uint8_t mode;
  uint8_t autostart;
  uint8_t alarm_latched;
  uint8_t profile_active;
  uint8_t profile_source;
  uint8_t schedule_enabled;
  uint8_t speed_cwu_en;
  uint16_t speed_cwu_fan_hz10;
  uint8_t speed_cwu_ab_force;
  uint8_t speed_cwu_auto_off_lt_cwu;
  int16_t rtc_tz_min;
  uint8_t rtc_synced;
  uint8_t reserved0;
  uint32_t rtc_epoch_s;
  uint16_t shadow_pumps;
  uint16_t sch_minute_of_day[3];
  uint8_t sch_profile[3];
  uint8_t cwu_prio_en;
  uint8_t reserved1;
  int16_t cwu_prio_temp10;
  int16_t tspr_temp10;
  uint16_t tspr_on_s;
  uint8_t fan_enable;
  uint8_t purge_fan_pct;
  uint8_t ign_fan_pct;
  uint8_t hi_fan_pct;
  uint8_t mid_fan_pct;
  uint8_t lo_fan_pct;
  uint8_t hold_fan_pct;
  uint8_t burnout_fan_pct;
  uint16_t fan_max_hz10;
  int16_t fan_hi_delta10;
  int16_t fan_mid_delta10;
  int16_t fan_lo_delta10;
  uint8_t ab_enable;
  int16_t ab_diff10;
  int16_t ab_hold_diff10;
  uint32_t ab_min_pause_ms;
  uint32_t ab_on_ms;
  int16_t burnout_spaliny10;
  uint8_t reserved[9];
  uint32_t crc32;
} boiler_persist_record_v8_t;

typedef struct __attribute__((packed, aligned(32))) {
  uint32_t magic;
  uint16_t version;
  uint16_t size;
  uint32_t seq;
  int16_t sp_target10;
  int16_t sp_max10;
  int16_t pump_unlock10;
  uint8_t mode;
  uint8_t autostart;
  uint8_t alarm_latched;
  uint8_t profile_active;
  uint8_t profile_source;
  uint8_t schedule_enabled;
  uint8_t speed_cwu_en;
  uint16_t speed_cwu_fan_hz10;
  uint8_t speed_cwu_ab_force;
  uint8_t speed_cwu_auto_off_lt_cwu;
  int16_t rtc_tz_min;
  uint8_t rtc_synced;
  uint8_t reserved0;
  uint32_t rtc_epoch_s;
  uint16_t shadow_pumps;
  uint16_t sch_minute_of_day[3];
  uint8_t sch_profile[3];
  uint8_t cwu_prio_en;
  uint8_t reserved1;
  int16_t cwu_prio_temp10;
  int16_t tspr_temp10;
  uint16_t tspr_on_s;
  uint8_t fan_enable;
  uint8_t purge_fan_pct;
  uint8_t ign_fan_pct;
  uint8_t hi_fan_pct;
  uint8_t mid_fan_pct;
  uint8_t lo_fan_pct;
  uint8_t hold_fan_pct;
  uint8_t burnout_fan_pct;
  uint16_t fan_max_hz10;
  int16_t fan_hi_delta10;
  int16_t fan_mid_delta10;
  int16_t fan_lo_delta10;
  uint8_t ab_enable;
  int16_t ab_diff10;
  uint32_t ab_min_pause_ms;
  uint32_t ab_on_ms;
  int16_t burnout_spaliny10;
  uint8_t reserved[9];
  uint32_t crc32;
} boiler_persist_record_v7_t;

typedef struct __attribute__((packed, aligned(32))) {
  uint32_t magic;
  uint16_t version;
  uint16_t size;
  uint32_t seq;
  int16_t sp_target10;
  int16_t sp_max10;
  int16_t pump_unlock10;
  uint8_t mode;
  uint8_t autostart;
  uint8_t alarm_latched;
  uint8_t profile_active;
  uint8_t profile_source;
  uint8_t schedule_enabled;
  uint8_t speed_cwu_en;
  uint16_t speed_cwu_fan_hz10;
  uint8_t speed_cwu_ab_force;
  uint8_t speed_cwu_auto_off_lt_cwu;
  int16_t rtc_tz_min;
  uint8_t rtc_synced;
  uint8_t reserved0;
  uint32_t rtc_epoch_s;
  uint16_t shadow_pumps;
  uint16_t sch_minute_of_day[3];
  uint8_t sch_profile[3];
  uint8_t cwu_prio_en;
  uint8_t reserved1;
  int16_t cwu_prio_temp10;
  int16_t tspr_temp10;
  uint16_t tspr_on_s;
  uint8_t fan_enable;
  uint8_t purge_fan_pct;
  uint8_t ign_fan_pct;
  uint8_t hi_fan_pct;
  uint8_t mid_fan_pct;
  uint8_t lo_fan_pct;
  uint8_t hold_fan_pct;
  uint8_t burnout_fan_pct;
  uint16_t fan_max_hz10;
  int16_t fan_hi_delta10;
  int16_t fan_mid_delta10;
  int16_t fan_lo_delta10;
  uint8_t ab_enable;
  int16_t ab_diff10;
  uint32_t ab_min_pause_ms;
  uint32_t ab_on_ms;
  uint8_t reserved[9];
  uint32_t crc32;
} boiler_persist_record_v6_t;

typedef struct __attribute__((packed, aligned(32))) {
  uint32_t magic;
  uint16_t version;
  uint16_t size;
  uint32_t seq;
  int16_t sp_target10;
  int16_t sp_max10;
  int16_t pump_unlock10;
  uint8_t mode;
  uint8_t autostart;
  uint8_t alarm_latched;
  uint8_t profile_active;
  uint8_t profile_source;
  uint8_t schedule_enabled;
  uint8_t speed_cwu_en;
  uint16_t speed_cwu_fan_hz10;
  uint8_t speed_cwu_ab_force;
  uint8_t speed_cwu_auto_off_lt_cwu;
  int16_t rtc_tz_min;
  uint8_t rtc_synced;
  uint8_t reserved0;
  uint32_t rtc_epoch_s;
  uint16_t shadow_pumps;
  uint16_t sch_minute_of_day[3];
  uint8_t sch_profile[3];
  uint8_t cwu_prio_en;
  uint8_t reserved1;
  int16_t cwu_prio_temp10;
  int16_t tspr_temp10;
  uint16_t tspr_on_s;
  uint8_t fan_enable;
  uint8_t purge_fan_pct;
  uint8_t ign_fan_pct;
  uint8_t hi_fan_pct;
  uint8_t mid_fan_pct;
  uint8_t lo_fan_pct;
  uint8_t hold_fan_pct;
  uint8_t burnout_fan_pct;
  uint16_t fan_max_hz10;
  int16_t fan_hi_delta10;
  int16_t fan_mid_delta10;
  int16_t fan_lo_delta10;
  uint8_t reserved[9];
  uint32_t crc32;
} boiler_persist_record_v5_t;

typedef struct __attribute__((packed, aligned(32))) {
  uint32_t magic;
  uint16_t version;
  uint16_t size;
  uint32_t seq;
  int16_t sp_target10;
  int16_t sp_max10;
  int16_t pump_unlock10;
  uint8_t mode;
  uint8_t autostart;
  uint8_t alarm_latched;
  uint8_t profile_active;
  uint8_t profile_source;
  uint8_t schedule_enabled;
  uint8_t speed_cwu_en;
  uint16_t speed_cwu_fan_hz10;
  uint8_t speed_cwu_ab_force;
  uint8_t speed_cwu_auto_off_lt_cwu;
  int16_t rtc_tz_min;
  uint8_t rtc_synced;
  uint8_t reserved0;
  uint32_t rtc_epoch_s;
  uint16_t shadow_pumps;
  uint16_t sch_minute_of_day[3];
  uint8_t sch_profile[3];
  uint8_t cwu_prio_en;
  uint8_t reserved1;
  int16_t cwu_prio_temp10;
  int16_t tspr_temp10;
  uint16_t tspr_on_s;
  uint8_t reserved[9];
  uint32_t crc32;
} boiler_persist_record_v4_t;

typedef struct __attribute__((packed, aligned(32))) {
  uint32_t magic;
  uint16_t version;
  uint16_t size;
  uint32_t seq;
  int16_t sp_target10;
  int16_t sp_max10;
  int16_t pump_unlock10;
  uint8_t mode;
  uint8_t autostart;
  uint8_t alarm_latched;
  uint8_t profile_active;
  uint8_t profile_source;
  uint8_t schedule_enabled;
  uint8_t speed_cwu_en;
  uint16_t speed_cwu_fan_hz10;
  uint8_t speed_cwu_ab_force;
  uint8_t speed_cwu_auto_off_lt_cwu;
  int16_t rtc_tz_min;
  uint8_t rtc_synced;
  uint8_t reserved0;
  uint32_t rtc_epoch_s;
  uint16_t shadow_pumps;
  uint16_t sch_minute_of_day[3];
  uint8_t sch_profile[3];
  int16_t tspr_temp10;
  uint16_t tspr_on_s;
  uint8_t reserved[9];
  uint32_t crc32;
} boiler_persist_record_v3_t;

typedef struct __attribute__((packed, aligned(32))) {
  uint32_t magic;
  uint16_t version;
  uint16_t size;
  uint32_t seq;
  int16_t sp_target10;
  int16_t sp_max10;
  int16_t pump_unlock10;
  uint8_t mode;
  uint8_t autostart;
  uint8_t alarm_latched;
  uint8_t profile_active;
  uint8_t profile_source;
  uint8_t schedule_enabled;
  uint8_t speed_cwu_en;
  uint16_t speed_cwu_fan_hz10;
  uint8_t speed_cwu_ab_force;
  uint8_t speed_cwu_auto_off_lt_cwu;
  int16_t rtc_tz_min;
  uint8_t rtc_synced;
  uint8_t reserved0;
  uint32_t rtc_epoch_s;
  uint16_t shadow_pumps;
  uint16_t sch_minute_of_day[3];
  uint8_t sch_profile[3];
  uint8_t reserved[9];
  uint32_t crc32;
} boiler_persist_record_v2_t;

typedef struct __attribute__((packed, aligned(32))) {
  uint32_t magic;
  uint16_t version;
  uint16_t size;
  uint32_t seq;
  int16_t sp_target10;
  int16_t sp_max10;
  int16_t pump_unlock10;
  uint8_t mode;
  uint8_t autostart;
  uint8_t alarm_latched;
  uint8_t reserved[7];
  uint32_t crc32;
} boiler_persist_record_v1_t;

typedef struct {
  uint8_t loaded;
  uint8_t active_slot; /* 0=A, 1=B */
  uint32_t seq;
} boiler_persist_state_t;

static boiler_persist_state_t g_persist = {0u, 0u, 0u};

typedef struct {
  uint8_t profile_active;
  uint8_t profile_source;
  uint8_t schedule_enabled;
  modules_schedule_slot_t slots[3];
  uint8_t speed_cwu_en;
  uint16_t speed_cwu_fan_hz10;
  uint8_t speed_cwu_ab_force;
  uint8_t speed_cwu_auto_off_lt_cwu;
  uint8_t rtc_synced;
  uint32_t rtc_epoch_s;
  uint32_t rtc_sync_tick_ms;
  int16_t rtc_tz_min;
  uint32_t sch_last_minute_stamp;
} boiler_runtime_cfg_t;

static boiler_runtime_cfg_t g_rt = {0};

/* Used by runtime/time/profile setters defined before full boiler section. */
static void boiler_persist_mark_dirty(uint32_t now_ms);

/* --------------------------------------------------------------------------
 * Communication quality window (rolling 15 min, 1-minute buckets)
 * -------------------------------------------------------------------------- */
typedef struct {
  uint32_t minute_idx;
  uint16_t total;
  uint16_t lost;
} quality_bucket_t;

static quality_bucket_t g_q15m[15];
static uint32_t g_q_last_sample_ms = 0u;

/* --------------------------------------------------------------------------
 * Event ring (lightweight diagnostics, consumed by GETEV).
 * -------------------------------------------------------------------------- */
#ifndef APP_EVENT_RING_SIZE
#define APP_EVENT_RING_SIZE 256u
#endif

enum {
  MOD_EV_STATE_TRANSITION = 1u,
  MOD_EV_ALARM_SET = 2u,
  MOD_EV_ALARM_RESET = 3u,
  MOD_EV_START_BLOCKED = 4u,
  MOD_EV_OUT_WRITE_FAIL = 5u,
  MOD_EV_OUT_WRITE_RECOVER = 6u,
  MOD_EV_PUMP_BLOCK = 7u,
  MOD_EV_LINK_DOWN = 8u,
  MOD_EV_LINK_RECOVER = 9u,
  MOD_EV_HW_FAILSAFE = 10u,
  MOD_EV_RELAY_SELFTEST = 11u,
  MOD_EV_PROFILE_SWITCH = 12u,
  MOD_EV_TSPR_TRIGGER = 13u,
  MOD_EV_TSPR_CYCLE_DONE = 14u,
  MOD_EV_FEEDER_ON = 15u,
  MOD_EV_FEEDER_OFF = 16u,
  MOD_EV_RESET_CAUSE = 17u,
  MOD_EV_RELAY_CHANGE = 18u,
  MOD_EV_RS485_RECOVER = 19u,
  MOD_EV_MODE_CHANGE = 20u,
  MOD_EV_STATE_REASON = 21u,
  MOD_EV_CWU_PRIO_ENTER = 22u,
  MOD_EV_CWU_PRIO_EXIT = 23u,
  MOD_EV_CWU_PRIO_ENTER_CTX = 24u,
  MOD_EV_CWU_PRIO_EXIT_CTX = 25u,
  MOD_EV_FLAME_SENSOR_ON = 26u,
  MOD_EV_FLAME_SENSOR_OFF = 27u,
};

static modules_event_t g_ev_ring[APP_EVENT_RING_SIZE];
static uint16_t g_ev_head = 0u;   /* next write position */
static uint16_t g_ev_count = 0u;  /* valid entries in ring */
static uint32_t g_ev_dropped = 0u;

static void event_push_ts(uint32_t ts_ms, uint16_t code, int16_t v1, int16_t v2)
{
  if (g_ev_count >= APP_EVENT_RING_SIZE)
  {
    g_ev_dropped++;
  }
  modules_event_t *e = &g_ev_ring[g_ev_head];
  e->ts_ms = ts_ms;
  e->code = code;
  e->v1 = v1;
  e->v2 = v2;
  g_ev_head = (uint16_t)((g_ev_head + 1u) % APP_EVENT_RING_SIZE);
  if (g_ev_count < APP_EVENT_RING_SIZE) g_ev_count++;
}

static void event_push(uint16_t code, int16_t v1, int16_t v2)
{
  event_push_ts(HAL_GetTick(), code, v1, v2);
}

uint16_t modules_events_count(void)
{
  return g_ev_count;
}

uint32_t modules_events_dropped_count(void)
{
  return g_ev_dropped;
}

uint16_t modules_events_snapshot(modules_event_t *out, uint16_t max_events)
{
  if (!out || max_events == 0u) return 0u;
  uint16_t n = g_ev_count;
  if (n > max_events) n = max_events;
  const uint16_t start = (uint16_t)((g_ev_head + APP_EVENT_RING_SIZE - n) % APP_EVENT_RING_SIZE);
  for (uint16_t i = 0u; i < n; i++)
  {
    const uint16_t idx = (uint16_t)((start + i) % APP_EVENT_RING_SIZE);
    out[i] = g_ev_ring[idx];
  }
  return n;
}

const char *modules_event_code_name(uint16_t code)
{
  switch (code)
  {
    case MOD_EV_STATE_TRANSITION: return "state_transition";
    case MOD_EV_ALARM_SET: return "alarm_set";
    case MOD_EV_ALARM_RESET: return "alarm_reset";
    case MOD_EV_START_BLOCKED: return "start_blocked";
    case MOD_EV_OUT_WRITE_FAIL: return "output_write_fail";
    case MOD_EV_OUT_WRITE_RECOVER: return "output_write_recover";
    case MOD_EV_PUMP_BLOCK: return "pump_block";
    case MOD_EV_LINK_DOWN: return "link_down";
    case MOD_EV_LINK_RECOVER: return "link_recover";
    case MOD_EV_HW_FAILSAFE: return "hw_failsafe";
    case MOD_EV_RELAY_SELFTEST: return "relay_selftest";
    case MOD_EV_PROFILE_SWITCH: return "profile_switch";
    case MOD_EV_TSPR_TRIGGER: return "tspr_trigger";
    case MOD_EV_TSPR_CYCLE_DONE: return "tspr_cycle_done";
    case MOD_EV_FEEDER_ON: return "feeder_on";
    case MOD_EV_FEEDER_OFF: return "feeder_off";
    case MOD_EV_RESET_CAUSE: return "reset_cause";
    case MOD_EV_RELAY_CHANGE: return "relay_change";
    case MOD_EV_RS485_RECOVER: return "rs485_recover";
    case MOD_EV_MODE_CHANGE: return "mode_change";
    case MOD_EV_STATE_REASON: return "state_reason";
    case MOD_EV_CWU_PRIO_ENTER: return "cwu_prio_enter";
    case MOD_EV_CWU_PRIO_EXIT: return "cwu_prio_exit";
    case MOD_EV_CWU_PRIO_ENTER_CTX: return "cwu_prio_enter_ctx";
    case MOD_EV_CWU_PRIO_EXIT_CTX: return "cwu_prio_exit_ctx";
    case MOD_EV_FLAME_SENSOR_ON: return "flame_sensor_on";
    case MOD_EV_FLAME_SENSOR_OFF: return "flame_sensor_off";
    default: return "unknown";
  }
}

/* --------------------------------------------------------------------------
 * Per-link quality (drop/recovery counters + durations)
 * -------------------------------------------------------------------------- */
typedef struct {
  uint8_t init;
  uint8_t was_valid;
  uint32_t down_since_ms;
  uint32_t down_count;
  uint32_t recover_count;
  uint32_t last_recover_ms;
  uint32_t worst_recover_ms;
} link_quality_t;

enum {
  LINK_MAIN_TEMP = 0u,
  LINK_T3_1 = 1u,
  LINK_T3_2 = 2u,
  LINK_T3_3 = 3u,
  LINK_TH_1 = 4u,
  LINK_TH_2 = 5u,
  LINK_COUNT = 6u,
};

static link_quality_t g_link_q[LINK_COUNT];

static void link_quality_update(uint8_t link_idx, uint8_t valid, uint32_t now_ms)
{
  if (link_idx >= LINK_COUNT) return;
  link_quality_t *q = &g_link_q[link_idx];
  if (q->init == 0u)
  {
    q->init = 1u;
    q->was_valid = (uint8_t)(valid ? 1u : 0u);
    return;
  }
  const uint8_t v = (uint8_t)(valid ? 1u : 0u);
  if (q->was_valid != 0u && v == 0u)
  {
    q->down_count++;
    q->down_since_ms = now_ms;
    event_push(MOD_EV_LINK_DOWN, (int16_t)(link_idx + 1u), 0);
  }
  else if (q->was_valid == 0u && v != 0u)
  {
    q->recover_count++;
    if (q->down_since_ms != 0u)
    {
      const uint32_t d = (uint32_t)(now_ms - q->down_since_ms);
      q->last_recover_ms = d;
      if (d > q->worst_recover_ms) q->worst_recover_ms = d;
      event_push(MOD_EV_LINK_RECOVER, (int16_t)(link_idx + 1u), (int16_t)((d > 32767u) ? 32767u : d));
    }
    q->down_since_ms = 0u;
  }
  q->was_valid = v;
}

int modules_link_quality_get(uint8_t link_id,
                             uint8_t *out_valid,
                             uint32_t *out_down_count,
                             uint32_t *out_recover_count,
                             uint32_t *out_last_recover_ms,
                             uint32_t *out_worst_recover_ms)
{
  if (link_id < MODULES_LINK_MAIN_TEMP || link_id > MODULES_LINK_TH_2) return -1;
  const uint8_t idx = (uint8_t)(link_id - 1u);
  if (idx >= LINK_COUNT) return -1;
  const link_quality_t *q = &g_link_q[idx];
  if (out_valid) *out_valid = q->was_valid;
  if (out_down_count) *out_down_count = q->down_count;
  if (out_recover_count) *out_recover_count = q->recover_count;
  if (out_last_recover_ms) *out_last_recover_ms = q->last_recover_ms;
  if (out_worst_recover_ms) *out_worst_recover_ms = q->worst_recover_ms;
  return 0;
}

static uint8_t profile_is_valid(uint8_t profile)
{
  return (uint8_t)(profile <= MODULES_PROFILE_MOC ? 1u : 0u);
}

static int16_t profile_target10(uint8_t profile)
{
  switch (profile)
  {
    case MODULES_PROFILE_ECO: return (int16_t)APP_PROFILE_ECO_TARGET10;
    case MODULES_PROFILE_MOC: return (int16_t)APP_PROFILE_MOC_TARGET10;
    case MODULES_PROFILE_KOMFORT:
    default: return (int16_t)APP_PROFILE_KOMFORT_TARGET10;
  }
}

static void runtime_cfg_defaults(void)
{
  memset(&g_rt, 0, sizeof(g_rt));
  g_rt.profile_active = MODULES_PROFILE_KOMFORT;
  g_rt.profile_source = MODULES_PROFILE_SOURCE_MANUAL;
  g_rt.schedule_enabled = 0u;
  g_rt.slots[0].minute_of_day = 360u;  g_rt.slots[0].profile = MODULES_PROFILE_KOMFORT; /* 06:00 */
  g_rt.slots[1].minute_of_day = 960u;  g_rt.slots[1].profile = MODULES_PROFILE_MOC;     /* 16:00 */
  g_rt.slots[2].minute_of_day = 1320u; g_rt.slots[2].profile = MODULES_PROFILE_ECO;     /* 22:00 */
  g_rt.speed_cwu_en = 0u;
  g_rt.speed_cwu_fan_hz10 = 550u;
  g_rt.speed_cwu_ab_force = 1u;
  g_rt.speed_cwu_auto_off_lt_cwu = 1u;
  g_rt.rtc_synced = 0u;
  g_rt.rtc_epoch_s = 0u;
  g_rt.rtc_sync_tick_ms = 0u;
  g_rt.rtc_tz_min = (int16_t)APP_RTC_TZ_MIN;
  g_rt.sch_last_minute_stamp = 0u;
}

uint32_t modules_time_epoch_now(uint32_t now_ms)
{
  if (g_rt.rtc_synced == 0u) return 0u;
  return g_rt.rtc_epoch_s + (uint32_t)((now_ms - g_rt.rtc_sync_tick_ms) / 1000u);
}

uint8_t modules_time_is_synced(void)
{
  return (uint8_t)(g_rt.rtc_synced ? 1u : 0u);
}

int modules_time_sync_epoch(uint32_t epoch_s, uint32_t now_ms)
{
  g_rt.rtc_synced = 1u;
  g_rt.rtc_epoch_s = epoch_s;
  g_rt.rtc_sync_tick_ms = now_ms;
  g_rt.sch_last_minute_stamp = 0u;
  boiler_persist_mark_dirty(now_ms);
  return 0;
}

void modules_time_set_tz_min(int16_t tz_min)
{
  if (tz_min < -720) tz_min = -720;
  if (tz_min >  840) tz_min = 840;
  if (g_rt.rtc_tz_min != tz_min)
  {
    g_rt.rtc_tz_min = tz_min;
    boiler_persist_mark_dirty(HAL_GetTick());
  }
}

int16_t modules_time_get_tz_min(void)
{
  return g_rt.rtc_tz_min;
}

static uint16_t rtc_local_minute_of_day(uint32_t now_ms, uint32_t *out_minute_stamp)
{
  const uint32_t epoch_s = modules_time_epoch_now(now_ms);
  int64_t local_s = (int64_t)epoch_s + (int64_t)g_rt.rtc_tz_min * 60ll;
  if (local_s < 0) local_s = 0;
  if (out_minute_stamp) *out_minute_stamp = (uint32_t)(local_s / 60ll);
  return (uint16_t)(((uint64_t)local_s % 86400ull) / 60ull);
}

static void profile_apply_setpoint(uint8_t profile, uint8_t source, uint32_t now_ms)
{
  uint8_t changed = 0u;
  if (profile_is_valid(profile) == 0u) profile = MODULES_PROFILE_KOMFORT;
  if (source > MODULES_PROFILE_SOURCE_SCHEDULE) source = MODULES_PROFILE_SOURCE_MANUAL;
  if (g_rt.profile_active != profile) { g_rt.profile_active = profile; changed = 1u; }
  if (g_rt.profile_source != source) { g_rt.profile_source = source; changed = 1u; }
  (void)modules_boiler_set_target10(profile_target10(profile));
  if (changed != 0u) boiler_persist_mark_dirty(now_ms);
}

static void schedule_task(uint32_t now_ms)
{
  if (g_rt.schedule_enabled == 0u) return;
  if (g_rt.rtc_synced == 0u) return;

  uint32_t minute_stamp = 0u;
  const uint16_t minute_now = rtc_local_minute_of_day(now_ms, &minute_stamp);
  if ((g_rt.sch_last_minute_stamp != 0u) && (g_rt.sch_last_minute_stamp == minute_stamp)) return;
  g_rt.sch_last_minute_stamp = minute_stamp;

  uint8_t best_idx = 0xFFu;
  uint16_t best_min = 0u;
  for (uint8_t i = 0u; i < 3u; i++)
  {
    const uint16_t m = g_rt.slots[i].minute_of_day;
    if (m > 1439u) continue;
    if (m <= minute_now)
    {
      if (best_idx == 0xFFu || m >= best_min)
      {
        best_idx = i;
        best_min = m;
      }
    }
  }
  if (best_idx == 0xFFu)
  {
    for (uint8_t i = 0u; i < 3u; i++)
    {
      const uint16_t m = g_rt.slots[i].minute_of_day;
      if (m > 1439u) continue;
      if (best_idx == 0xFFu || m > best_min)
      {
        best_idx = i;
        best_min = m;
      }
    }
  }
  if (best_idx == 0xFFu) return;
  {
    uint8_t prof = g_rt.slots[best_idx].profile;
    if (profile_is_valid(prof) == 0u) prof = MODULES_PROFILE_KOMFORT;
    if ((g_rt.profile_source != MODULES_PROFILE_SOURCE_SCHEDULE) || (g_rt.profile_active != prof))
    {
      profile_apply_setpoint(prof, MODULES_PROFILE_SOURCE_SCHEDULE, now_ms);
      event_push(MOD_EV_PROFILE_SWITCH, (int16_t)prof, (int16_t)MODULES_PROFILE_SOURCE_SCHEDULE);
    }
  }
}

int modules_schedule_next_get(uint32_t now_ms, uint32_t *out_epoch_s, uint8_t *out_profile)
{
  if (out_epoch_s) *out_epoch_s = 0u;
  if (out_profile) *out_profile = g_rt.profile_active;
  if ((g_rt.schedule_enabled == 0u) || (g_rt.rtc_synced == 0u)) return -1;

  uint32_t minute_stamp = 0u;
  const uint16_t minute_now = rtc_local_minute_of_day(now_ms, &minute_stamp);
  uint16_t best_delta = 0xFFFFu;
  uint8_t best_idx = 0xFFu;
  for (uint8_t i = 0u; i < 3u; i++)
  {
    const uint16_t m = g_rt.slots[i].minute_of_day;
    if (m > 1439u) continue;
    uint16_t delta = (m >= minute_now) ? (uint16_t)(m - minute_now) : (uint16_t)(1440u - minute_now + m);
    if (delta == 0u) delta = 1440u;
    if (delta < best_delta)
    {
      best_delta = delta;
      best_idx = i;
    }
  }
  if (best_idx == 0xFFu) return -2;
  if (out_profile) *out_profile = g_rt.slots[best_idx].profile;
  if (out_epoch_s) *out_epoch_s = modules_time_epoch_now(now_ms) + (uint32_t)best_delta * 60u;
  return 0;
}

static uint8_t th_addr_is_match(uint8_t cfg, uint8_t addr)
{
  if (cfg == 0u) return 0u;
  if (addr == cfg) return 1u;
  if ((cfg >= 128u) && (addr == (uint8_t)(cfg - 128u))) return 1u;
  if ((cfg <= 119u) && (addr == (uint8_t)(cfg + 128u))) return 1u;
  return 0u;
}

static inline int th_addr_to_idx(uint8_t addr)
{
  if (th_addr_is_match((uint8_t)APP_TH_ADDR1, addr)) return 0;
  if (th_addr_is_match((uint8_t)APP_TH_ADDR2, addr)) return 1;
  return -1;
}

#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
static inline int t3_addr_to_idx(uint8_t addr)
{
  if (addr == (uint8_t)APP_T3_ADDR1) return 0;
  if (addr == (uint8_t)APP_T3_ADDR2) return 1;
  if (addr == (uint8_t)APP_T3_ADDR3) return 2;
  return -1;
}
#endif

void modbus_diag_tx(const uint8_t *buf, uint16_t len, uint32_t isr)
{
  if (!buf || len == 0)
  {
    g_th_mb_last_addr = 0u;
#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
    g_ds18_mb_last_addr = 0u;
#endif
#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
    g_t3_mb_last_addr = 0u;
#endif
    return;
  }
#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
  if (buf[0] == (uint8_t)APP_DS18_ADDR)
  {
    g_th_mb_last_addr = 0u;
    g_ds18_mb_last_addr = buf[0];
#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
    g_t3_mb_last_addr = 0u;
#endif
    g_mod.ds18_mb_tx_cnt++;
    g_mod.ds18_mb_last_tx_ms = HAL_GetTick();
    g_mod.ds18_mb_last_isr = isr;
    {
      const uint8_t copy_len = (len > 8u) ? 8u : (uint8_t)len;
      g_mod.ds18_last_tx_len = copy_len;
      for (uint8_t i = 0u; i < copy_len; i++) g_mod.ds18_last_tx[i] = buf[i];
    }
    return;
  }
#endif
#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
  {
    const int t3_idx = t3_addr_to_idx(buf[0]);
    if (t3_idx >= 0)
    {
      g_th_mb_last_addr = 0u;
#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
      g_ds18_mb_last_addr = 0u;
#endif
      g_t3_mb_last_addr = buf[0];
      g_mod.t3_mb_tx_cnt[t3_idx]++;
      g_mod.t3_mb_last_tx_ms[t3_idx] = HAL_GetTick();
      g_mod.t3_mb_last_rx_ms[t3_idx] = 0u;
      g_mod.t3_mb_last_isr[t3_idx] = isr;
      return;
    }
  }
#endif
  const int idx = th_addr_to_idx(buf[0]);
  if (idx < 0)
  {
    g_th_mb_last_addr = 0u;
#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
    g_ds18_mb_last_addr = 0u;
#endif
#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
    g_t3_mb_last_addr = 0u;
#endif
    return;
  }
  g_th_mb_last_addr = buf[0];
#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
  g_ds18_mb_last_addr = 0u;
#endif
#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
  g_t3_mb_last_addr = 0u;
#endif
  g_mod.th_mb_tx_cnt[idx]++;
  g_mod.th_mb_last_tx_ms[idx] = HAL_GetTick();
  g_mod.th_mb_last_isr[idx] = isr;
  const uint8_t copy_len = (len > 8u) ? 8u : (uint8_t)len;
  g_mod.th_last_tx_len[idx] = copy_len;
  for (uint8_t i=0;i<copy_len;i++) g_mod.th_last_tx[idx][i] = buf[i];
}

void modbus_diag_rx(const uint8_t *buf, uint16_t len, uint32_t isr)
{
  if (!buf || len == 0) return;
#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
  if (buf[0] == (uint8_t)APP_DS18_ADDR)
  {
    g_mod.ds18_mb_rx_cnt++;
    g_mod.ds18_mb_last_rx_ms = HAL_GetTick();
    g_mod.ds18_mb_last_isr = isr;
    {
      const uint8_t copy_len = (len > 64u) ? 64u : (uint8_t)len;
      g_mod.ds18_last_rx_len = copy_len;
      for (uint8_t i = 0u; i < copy_len; i++) g_mod.ds18_last_rx[i] = buf[i];
    }
    return;
  }
#endif
#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
  {
    const int t3_idx = t3_addr_to_idx(buf[0]);
    if (t3_idx >= 0)
    {
      g_mod.t3_mb_rx_cnt[t3_idx]++;
      g_mod.t3_mb_last_rx_ms[t3_idx] = HAL_GetTick();
      g_mod.t3_mb_last_isr[t3_idx] = isr;
      return;
    }
  }
#endif
  const int idx = th_addr_to_idx(buf[0]);
  if (idx < 0) return;
  g_mod.th_mb_rx_cnt[idx]++;
  g_mod.th_mb_last_rx_ms[idx] = HAL_GetTick();
  g_mod.th_mb_last_isr[idx] = isr;
  const uint8_t copy_len = (len > 64u) ? 64u : (uint8_t)len;
  g_mod.th_last_rx_len[idx] = copy_len;
  for (uint8_t i=0;i<copy_len;i++) g_mod.th_last_rx[idx][i] = buf[i];
}

void modbus_diag_done(int rc, uint16_t got, uint32_t isr)
{
  (void)got;
#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
  if (g_ds18_mb_last_addr == (uint8_t)APP_DS18_ADDR)
  {
    g_mod.ds18_mb_last_rc = rc;
    g_mod.ds18_mb_last_isr = isr;
    if (rc == 0) g_mod.ds18_mb_ok_cnt++;
    else if (rc == -3) g_mod.ds18_mb_short_cnt++;
    else if (rc == -4 || rc == -12) g_mod.ds18_mb_crc_cnt++;
    else if (rc == -11) g_mod.ds18_mb_exc_cnt++;
    return;
  }
#endif
#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
  {
    const int t3_idx = t3_addr_to_idx(g_t3_mb_last_addr);
    if (t3_idx >= 0)
    {
      g_mod.t3_mb_last_rc[t3_idx] = rc;
      g_mod.t3_mb_last_isr[t3_idx] = isr;
      if (rc == 0) g_mod.t3_mb_ok_cnt[t3_idx]++;
      else if (rc == -3) g_mod.t3_mb_short_cnt[t3_idx]++;
      else if (rc == -4 || rc == -12) g_mod.t3_mb_crc_cnt[t3_idx]++;
      else if (rc == -11) g_mod.t3_mb_exc_cnt[t3_idx]++;
      return;
    }
  }
#endif
  const int idx = th_addr_to_idx(g_th_mb_last_addr);
  if (idx < 0) return;
  g_mod.th_mb_last_rc[idx] = rc;
  g_mod.th_mb_last_isr[idx] = isr;
  if (rc == 0) g_mod.th_mb_ok_cnt[idx]++;
  else if (rc == -3) g_mod.th_mb_short_cnt[idx]++;
  else if (rc == -4 || rc == -12) g_mod.th_mb_crc_cnt[idx]++;
  else if (rc == -11) g_mod.th_mb_exc_cnt[idx]++;
}


/* Diagnostic: reset flags captured at boot (RCC CSR). */
static uint32_t g_reset_flags = 0u;

static uint32_t read_reset_flags_once(void)
{
  uint32_t f = 0u;
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_BORRST))   f |= (1u << 0);
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST))   f |= (1u << 1);
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST))   f |= (1u << 2);
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST))   f |= (1u << 3);
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDG1RST)) f |= (1u << 4);
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDG1RST)) f |= (1u << 5);
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWR1RST)) f |= (1u << 6);
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWR2RST)) f |= (1u << 7);
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDG2RST)) f |= (1u << 8);
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDG2RST)) f |= (1u << 9);
  return f;
}

uint32_t modules_get_reset_flags(void)
{
  return g_reset_flags;
}

int modules_get_rs485_recover_diag(uint32_t *out_count,
                                    uint32_t *out_last_ms,
                                    uint8_t *out_blackout_active)
{
  if (out_count) *out_count = g_mod.rs485_recover_count;
  if (out_last_ms) *out_last_ms = g_mod.rs485_last_recover_ms;
  if (out_blackout_active) *out_blackout_active = g_mod.rs485_blackout_active;
  return 0;
}

void modules_rs485_diag_quiet_for(uint32_t now_ms, uint32_t duration_ms)
{
  if (duration_ms == 0u)
  {
    g_mod.rs485_diag_quiet_until_ms = 0u;
    return;
  }
  g_mod.rs485_diag_quiet_until_ms = now_ms + duration_ms;
}

uint32_t modules_rs485_diag_quiet_remaining_ms(uint32_t now_ms)
{
  const uint32_t until_ms = g_mod.rs485_diag_quiet_until_ms;
  if (until_ms == 0u) return 0u;
  if ((int32_t)(now_ms - until_ms) >= 0)
  {
    g_mod.rs485_diag_quiet_until_ms = 0u;
    return 0u;
  }
  return (uint32_t)(until_ms - now_ms);
}

static int rs485_uart_reinit_default(void)
{
  huart4.Init.BaudRate = 9600u;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  huart4.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart4.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart4.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

  (void)HAL_UART_DeInit(&huart4);
  if (HAL_UART_Init(&huart4) != HAL_OK) return -1;
  if (HAL_UARTEx_SetTxFifoThreshold(&huart4, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK) return -1;
  if (HAL_UARTEx_SetRxFifoThreshold(&huart4, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK) return -1;
  if (HAL_UARTEx_DisableFifoMode(&huart4) != HAL_OK) return -1;
  return 0;
}

static uint8_t rs485_sensor_blackout_now(void)
{
  uint8_t ds18_down = 1u;
  uint8_t t3_down = 1u;

#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
  ds18_down = (uint8_t)((g_mod.ds18_mb_tx_cnt > 0u) &&
                        (g_mod.ds18.valid == 0u) &&
                        (g_mod.ds18_mb_last_rc == -3));
#endif

#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
  for (uint8_t i = 0u; i < 3u; i++)
  {
    if ((g_mod.t3_mb_tx_cnt[i] == 0u) ||
        (g_mod.t3_valid[i] != 0u) ||
        (g_mod.t3_last_rc[i] != -3) ||
        (g_mod.t3_mb_last_rc[i] != -3))
    {
      t3_down = 0u;
      break;
    }
  }
#else
  t3_down = 0u;
#endif

  return (uint8_t)((ds18_down != 0u) && (t3_down != 0u));
}

static void rs485_sensor_bus_recover(uint32_t now_ms)
{
  const uint32_t quiet_ms = (uint32_t)APP_RS485_RECOVERY_SENSOR_QUIET_MS;
  if (rs485_uart_reinit_default() != 0) return;

  modbus_rtu_init(&g_mod.mb, &huart4,
                  (uint32_t)APP_MB_TX_TIMEOUT_MS,
                  (uint32_t)APP_MB_RX_TIMEOUT_MS,
                  (uint32_t)APP_MB_GAP_MS);

#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
  ds18b20_rs485_init(&g_mod.ds18, &g_mod.mb, (uint8_t)APP_DS18_ADDR,
                     (uint8_t)APP_DS18_MAIN_CH, (uint32_t)APP_DS18_POLL_MS);
  g_mod.ds18.holdoff_until_ms = now_ms + quiet_ms;
  g_mod.ds18.next_ms = g_mod.ds18.holdoff_until_ms;
#endif

#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
  for (uint8_t i = 0u; i < 3u; i++)
  {
    g_mod.t3_valid[i] = 0u;
    g_mod.t3_last_rc[i] = -3;
    g_mod.t3_last_ok_ms[i] = 0u;
    g_mod.t3_next_poll_ms[i] = now_ms + quiet_ms;
    g_mod.t3_step_pending_temp10[i] = 0;
    g_mod.t3_step_pending_ms[i] = 0u;
    g_mod.t3_step_pending[i] = 0u;
    g_mod.t3_step_pending_count[i] = 0u;
    g_mod.t3_low_pending_temp10[i] = 0;
    g_mod.t3_low_pending_ms[i] = 0u;
    g_mod.t3_low_pending[i] = 0u;
    g_mod.t3_low_pending_count[i] = 0u;
    g_t3_fail_streak[i] = 0u;
  }
#endif

#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
  for (uint8_t i = 0u; i < 2u; i++)
  {
    g_mod.th_valid[i] = 0u;
    g_mod.th_last_rc[i] = -3;
    g_th_uart_mode[i] = 0xFFu;
    g_th_fail_streak[i] = 0u;
    g_th_reg_phase[i] = (uint8_t)((i == 1u) ? 1u : 0u);
    g_th_raw_mask[i] = 0u;
    g_th_raw_ms[i][0] = 0u;
    g_th_raw_ms[i][1] = 0u;
    g_mod.th_next_poll_ms[i] = now_ms + quiet_ms;
  }
#endif

#if defined(APP_IO2_ENABLE) && (APP_IO2_ENABLE)
  g_mod.io1.mb = &g_mod.mb;
  g_mod.io2.mb = &g_mod.mb;
  g_mod.io1.valid = 0u;
  g_mod.io2.valid = 0u;
  g_mod.io1.fail_streak = 0u;
  g_mod.io2.fail_streak = 0u;
  g_mod.io1.next_ms = now_ms + quiet_ms;
  g_mod.io2.next_ms = now_ms + quiet_ms;
#endif

#if defined(APP_FLAME_MB_ENABLE) && (APP_FLAME_MB_ENABLE)
  g_mod.flame_valid = 0u;
  g_mod.flame_event_known = 0u;
  g_mod.flame_event_state = 0u;
  g_mod.flame_last_rc = -3;
  g_mod.flame_last_ok_ms = 0u;
  g_mod.flame_next_poll_ms = now_ms + quiet_ms;
  g_mod.flame_hold_until_ms = 0u;
  g_mod.flame_on_seq = 0u;
#endif

  g_mod.rs485_blackout_active = 0u;
  g_mod.rs485_blackout_since_ms = 0u;
  g_mod.rs485_last_recover_ms = now_ms;
  if (g_mod.rs485_recover_count < 0xFFFFFFFFu) g_mod.rs485_recover_count++;
#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
  ds18b20_rs485_request(&g_mod.ds18);
#endif
  event_push(MOD_EV_RS485_RECOVER,
             (int16_t)((g_mod.rs485_recover_count > 32767u) ? 32767u : g_mod.rs485_recover_count),
             0);
}

static uint32_t crc32_calc(const uint8_t *data, uint32_t len)
{
  uint32_t crc = 0xFFFFFFFFu;
  if (!data) return 0u;
  for (uint32_t i = 0; i < len; i++)
  {
    crc ^= (uint32_t)data[i];
    for (uint32_t b = 0; b < 8u; b++)
    {
      const uint32_t mask = (uint32_t)(-(int32_t)(crc & 1u));
      crc = (crc >> 1) ^ (0xEDB88320u & mask);
    }
  }
  return ~crc;
}

static uint32_t persist_slot_addr(uint8_t slot_idx)
{
  return (slot_idx == 0u) ? (uint32_t)APP_SETTINGS_SLOT_A_ADDR : (uint32_t)APP_SETTINGS_SLOT_B_ADDR;
}

static uint32_t persist_slot_sector(uint8_t slot_idx)
{
  return (slot_idx == 0u) ? (uint32_t)APP_SETTINGS_SLOT_A_SECTOR : (uint32_t)APP_SETTINGS_SLOT_B_SECTOR;
}

static void persist_apply_fan_defaults(boiler_persist_record_t *rec)
{
  if (!rec) return;
  rec->fan_enable = 1u;
  rec->purge_fan_pct = 40u;
  rec->ign_fan_pct = 55u;
  rec->hi_fan_pct = 95u;
  rec->mid_fan_pct = 70u;
  rec->lo_fan_pct = 55u;
  rec->hold_fan_pct = 30u;
  rec->burnout_fan_pct = 60u;
  rec->fan_max_hz10 = (uint16_t)APP_VFD_AUTO_MAX_HZ10_DEFAULT;
  rec->fan_hi_delta10 = 100;
  rec->fan_mid_delta10 = 40;
  rec->fan_lo_delta10 = 10;
}

static void persist_apply_afterburner_defaults(boiler_persist_record_t *rec)
{
  if (!rec) return;
  rec->ab_enable = 0u;
  rec->flame_shift_en = (uint8_t)(APP_FLAME_SHIFT_TRIGGER_DEFAULT ? 1u : 0u);
  rec->ab_diff10 = 100;
  rec->ab_hold_diff10 = (int16_t)APP_AB_HOLD_DIFF10_DEFAULT;
  rec->ab_min_pause_ms = 30000u;
  rec->ab_on_ms = 5000u;
}

static void persist_apply_burnout_defaults(boiler_persist_record_t *rec)
{
  if (!rec) return;
  rec->burnout_spaliny10 = 500; /* 50.0C */
}

static void persist_apply_feeder_shift_defaults(boiler_persist_record_t *rec)
{
  if (!rec) return;
  rec->feeder_shift_s = 60u; /* 1 min */
}

static int persist_slot_read(uint8_t slot_idx, boiler_persist_record_t *out_rec)
{
  const uint8_t *base = (const uint8_t *)(uintptr_t)persist_slot_addr(slot_idx);
  const boiler_persist_record_t *rec = (const boiler_persist_record_t *)base;
  uint32_t crc = 0u;
  if (!out_rec) return -1;
  memset(out_rec, 0, sizeof(*out_rec));

  if (rec->magic != BOILER_PERSIST_MAGIC) return -2;
  if ((rec->version == BOILER_PERSIST_VERSION) && (rec->size == sizeof(boiler_persist_record_t)))
  {
    crc = crc32_calc((const uint8_t *)rec, (uint32_t)offsetof(boiler_persist_record_t, crc32));
    if (crc != rec->crc32) return -5;
    memcpy(out_rec, rec, sizeof(*out_rec));
    return 0;
  }
  if ((rec->version == 8u) && (rec->size == sizeof(boiler_persist_record_v8_t)))
  {
    const boiler_persist_record_v8_t *v8 = (const boiler_persist_record_v8_t *)base;
    crc = crc32_calc((const uint8_t *)v8, (uint32_t)offsetof(boiler_persist_record_v8_t, crc32));
    if (crc != v8->crc32) return -5;

    out_rec->magic = BOILER_PERSIST_MAGIC;
    out_rec->version = BOILER_PERSIST_VERSION;
    out_rec->size = sizeof(boiler_persist_record_t);
    out_rec->seq = v8->seq;
    out_rec->sp_target10 = v8->sp_target10;
    out_rec->sp_max10 = v8->sp_max10;
    out_rec->pump_unlock10 = v8->pump_unlock10;
    out_rec->mode = v8->mode;
    out_rec->autostart = v8->autostart;
    out_rec->alarm_latched = v8->alarm_latched;
    out_rec->profile_active = v8->profile_active;
    out_rec->profile_source = v8->profile_source;
    out_rec->schedule_enabled = v8->schedule_enabled;
    out_rec->speed_cwu_en = v8->speed_cwu_en;
    out_rec->speed_cwu_fan_hz10 = v8->speed_cwu_fan_hz10;
    out_rec->speed_cwu_ab_force = v8->speed_cwu_ab_force;
    out_rec->speed_cwu_auto_off_lt_cwu = v8->speed_cwu_auto_off_lt_cwu;
    out_rec->rtc_tz_min = v8->rtc_tz_min;
    out_rec->rtc_synced = v8->rtc_synced;
    out_rec->reserved0 = v8->reserved0;
    out_rec->rtc_epoch_s = v8->rtc_epoch_s;
    out_rec->shadow_pumps = v8->shadow_pumps;
    memcpy(out_rec->sch_minute_of_day, v8->sch_minute_of_day, sizeof(out_rec->sch_minute_of_day));
    memcpy(out_rec->sch_profile, v8->sch_profile, sizeof(out_rec->sch_profile));
    out_rec->cwu_prio_en = v8->cwu_prio_en;
    out_rec->flame_shift_en = (uint8_t)(v8->reserved1 ? 1u : 0u);
    out_rec->cwu_prio_temp10 = v8->cwu_prio_temp10;
    out_rec->tspr_temp10 = v8->tspr_temp10;
    out_rec->tspr_on_s = v8->tspr_on_s;
    persist_apply_feeder_shift_defaults(out_rec);
    out_rec->fan_enable = v8->fan_enable;
    out_rec->purge_fan_pct = v8->purge_fan_pct;
    out_rec->ign_fan_pct = v8->ign_fan_pct;
    out_rec->hi_fan_pct = v8->hi_fan_pct;
    out_rec->mid_fan_pct = v8->mid_fan_pct;
    out_rec->lo_fan_pct = v8->lo_fan_pct;
    out_rec->hold_fan_pct = v8->hold_fan_pct;
    out_rec->burnout_fan_pct = v8->burnout_fan_pct;
    out_rec->fan_max_hz10 = v8->fan_max_hz10;
    out_rec->fan_hi_delta10 = v8->fan_hi_delta10;
    out_rec->fan_mid_delta10 = v8->fan_mid_delta10;
    out_rec->fan_lo_delta10 = v8->fan_lo_delta10;
    out_rec->ab_enable = v8->ab_enable;
    out_rec->ab_diff10 = v8->ab_diff10;
    out_rec->ab_hold_diff10 = v8->ab_hold_diff10;
    out_rec->ab_min_pause_ms = v8->ab_min_pause_ms;
    out_rec->ab_on_ms = v8->ab_on_ms;
    out_rec->burnout_spaliny10 = v8->burnout_spaliny10;
    memcpy(out_rec->reserved, v8->reserved, sizeof(v8->reserved));
    return 0;
  }
  if ((rec->version == 7u) && (rec->size == sizeof(boiler_persist_record_v7_t)))
  {
    const boiler_persist_record_v7_t *v7 = (const boiler_persist_record_v7_t *)base;
    crc = crc32_calc((const uint8_t *)v7, (uint32_t)offsetof(boiler_persist_record_v7_t, crc32));
    if (crc != v7->crc32) return -5;

    out_rec->magic = BOILER_PERSIST_MAGIC;
    out_rec->version = BOILER_PERSIST_VERSION;
    out_rec->size = sizeof(boiler_persist_record_t);
    out_rec->seq = v7->seq;
    out_rec->sp_target10 = v7->sp_target10;
    out_rec->sp_max10 = v7->sp_max10;
    out_rec->pump_unlock10 = v7->pump_unlock10;
    out_rec->mode = v7->mode;
    out_rec->autostart = v7->autostart;
    out_rec->alarm_latched = v7->alarm_latched;
    out_rec->profile_active = v7->profile_active;
    out_rec->profile_source = v7->profile_source;
    out_rec->schedule_enabled = v7->schedule_enabled;
    out_rec->speed_cwu_en = v7->speed_cwu_en;
    out_rec->speed_cwu_fan_hz10 = v7->speed_cwu_fan_hz10;
    out_rec->speed_cwu_ab_force = v7->speed_cwu_ab_force;
    out_rec->speed_cwu_auto_off_lt_cwu = v7->speed_cwu_auto_off_lt_cwu;
    out_rec->rtc_tz_min = v7->rtc_tz_min;
    out_rec->rtc_synced = v7->rtc_synced;
    out_rec->reserved0 = v7->reserved0;
    out_rec->rtc_epoch_s = v7->rtc_epoch_s;
    out_rec->shadow_pumps = v7->shadow_pumps;
    memcpy(out_rec->sch_minute_of_day, v7->sch_minute_of_day, sizeof(out_rec->sch_minute_of_day));
    memcpy(out_rec->sch_profile, v7->sch_profile, sizeof(out_rec->sch_profile));
    out_rec->cwu_prio_en = v7->cwu_prio_en;
    out_rec->flame_shift_en = (uint8_t)(v7->reserved1 ? 1u : 0u);
    out_rec->cwu_prio_temp10 = v7->cwu_prio_temp10;
    out_rec->tspr_temp10 = v7->tspr_temp10;
    out_rec->tspr_on_s = v7->tspr_on_s;
    out_rec->fan_enable = v7->fan_enable;
    out_rec->purge_fan_pct = v7->purge_fan_pct;
    out_rec->ign_fan_pct = v7->ign_fan_pct;
    out_rec->hi_fan_pct = v7->hi_fan_pct;
    out_rec->mid_fan_pct = v7->mid_fan_pct;
    out_rec->lo_fan_pct = v7->lo_fan_pct;
    out_rec->hold_fan_pct = v7->hold_fan_pct;
    out_rec->burnout_fan_pct = v7->burnout_fan_pct;
    out_rec->fan_max_hz10 = v7->fan_max_hz10;
    out_rec->fan_hi_delta10 = v7->fan_hi_delta10;
    out_rec->fan_mid_delta10 = v7->fan_mid_delta10;
    out_rec->fan_lo_delta10 = v7->fan_lo_delta10;
    out_rec->ab_enable = v7->ab_enable;
    out_rec->ab_diff10 = v7->ab_diff10;
    out_rec->ab_hold_diff10 = (int16_t)APP_AB_HOLD_DIFF10_DEFAULT;
    out_rec->ab_min_pause_ms = v7->ab_min_pause_ms;
    out_rec->ab_on_ms = v7->ab_on_ms;
    out_rec->burnout_spaliny10 = v7->burnout_spaliny10;
    memcpy(out_rec->reserved, v7->reserved, sizeof(v7->reserved));
    return 0;
  }
  if ((rec->version == 6u) && (rec->size == sizeof(boiler_persist_record_v6_t)))
  {
    const boiler_persist_record_v6_t *v6 = (const boiler_persist_record_v6_t *)base;
    crc = crc32_calc((const uint8_t *)v6, (uint32_t)offsetof(boiler_persist_record_v6_t, crc32));
    if (crc != v6->crc32) return -5;

    out_rec->magic = BOILER_PERSIST_MAGIC;
    out_rec->version = BOILER_PERSIST_VERSION;
    out_rec->size = sizeof(boiler_persist_record_t);
    out_rec->seq = v6->seq;
    out_rec->sp_target10 = v6->sp_target10;
    out_rec->sp_max10 = v6->sp_max10;
    out_rec->pump_unlock10 = v6->pump_unlock10;
    out_rec->mode = v6->mode;
    out_rec->autostart = v6->autostart;
    out_rec->alarm_latched = v6->alarm_latched;
    out_rec->profile_active = v6->profile_active;
    out_rec->profile_source = v6->profile_source;
    out_rec->schedule_enabled = v6->schedule_enabled;
    out_rec->speed_cwu_en = v6->speed_cwu_en;
    out_rec->speed_cwu_fan_hz10 = v6->speed_cwu_fan_hz10;
    out_rec->speed_cwu_ab_force = v6->speed_cwu_ab_force;
    out_rec->speed_cwu_auto_off_lt_cwu = v6->speed_cwu_auto_off_lt_cwu;
    out_rec->rtc_tz_min = v6->rtc_tz_min;
    out_rec->rtc_synced = v6->rtc_synced;
    out_rec->reserved0 = v6->reserved0;
    out_rec->rtc_epoch_s = v6->rtc_epoch_s;
    out_rec->shadow_pumps = v6->shadow_pumps;
    memcpy(out_rec->sch_minute_of_day, v6->sch_minute_of_day, sizeof(out_rec->sch_minute_of_day));
    memcpy(out_rec->sch_profile, v6->sch_profile, sizeof(out_rec->sch_profile));
    out_rec->cwu_prio_en = v6->cwu_prio_en;
    out_rec->flame_shift_en = (uint8_t)(v6->reserved1 ? 1u : 0u);
    out_rec->cwu_prio_temp10 = v6->cwu_prio_temp10;
    out_rec->tspr_temp10 = v6->tspr_temp10;
    out_rec->tspr_on_s = v6->tspr_on_s;
    out_rec->fan_enable = v6->fan_enable;
    out_rec->purge_fan_pct = v6->purge_fan_pct;
    out_rec->ign_fan_pct = v6->ign_fan_pct;
    out_rec->hi_fan_pct = v6->hi_fan_pct;
    out_rec->mid_fan_pct = v6->mid_fan_pct;
    out_rec->lo_fan_pct = v6->lo_fan_pct;
    out_rec->hold_fan_pct = v6->hold_fan_pct;
    out_rec->burnout_fan_pct = v6->burnout_fan_pct;
    out_rec->fan_max_hz10 = v6->fan_max_hz10;
    out_rec->fan_hi_delta10 = v6->fan_hi_delta10;
    out_rec->fan_mid_delta10 = v6->fan_mid_delta10;
    out_rec->fan_lo_delta10 = v6->fan_lo_delta10;
    out_rec->ab_enable = v6->ab_enable;
    out_rec->ab_diff10 = v6->ab_diff10;
    out_rec->ab_min_pause_ms = v6->ab_min_pause_ms;
    out_rec->ab_on_ms = v6->ab_on_ms;
    memcpy(out_rec->reserved, v6->reserved, sizeof(out_rec->reserved));
    persist_apply_burnout_defaults(out_rec);
    return 0;
  }
  if ((rec->version == 5u) && (rec->size == sizeof(boiler_persist_record_v5_t)))
  {
    const boiler_persist_record_v5_t *v5 = (const boiler_persist_record_v5_t *)base;
    crc = crc32_calc((const uint8_t *)v5, (uint32_t)offsetof(boiler_persist_record_v5_t, crc32));
    if (crc != v5->crc32) return -5;

    out_rec->magic = BOILER_PERSIST_MAGIC;
    out_rec->version = BOILER_PERSIST_VERSION;
    out_rec->size = sizeof(boiler_persist_record_t);
    out_rec->seq = v5->seq;
    out_rec->sp_target10 = v5->sp_target10;
    out_rec->sp_max10 = v5->sp_max10;
    out_rec->pump_unlock10 = v5->pump_unlock10;
    out_rec->mode = v5->mode;
    out_rec->autostart = v5->autostart;
    out_rec->alarm_latched = v5->alarm_latched;
    out_rec->profile_active = v5->profile_active;
    out_rec->profile_source = v5->profile_source;
    out_rec->schedule_enabled = v5->schedule_enabled;
    out_rec->speed_cwu_en = v5->speed_cwu_en;
    out_rec->speed_cwu_fan_hz10 = v5->speed_cwu_fan_hz10;
    out_rec->speed_cwu_ab_force = v5->speed_cwu_ab_force;
    out_rec->speed_cwu_auto_off_lt_cwu = v5->speed_cwu_auto_off_lt_cwu;
    out_rec->rtc_tz_min = v5->rtc_tz_min;
    out_rec->rtc_synced = v5->rtc_synced;
    out_rec->reserved0 = v5->reserved0;
    out_rec->rtc_epoch_s = v5->rtc_epoch_s;
    out_rec->shadow_pumps = v5->shadow_pumps;
    memcpy(out_rec->sch_minute_of_day, v5->sch_minute_of_day, sizeof(out_rec->sch_minute_of_day));
    memcpy(out_rec->sch_profile, v5->sch_profile, sizeof(out_rec->sch_profile));
    out_rec->cwu_prio_en = v5->cwu_prio_en;
    out_rec->flame_shift_en = (uint8_t)(v5->reserved1 ? 1u : 0u);
    out_rec->cwu_prio_temp10 = v5->cwu_prio_temp10;
    out_rec->tspr_temp10 = v5->tspr_temp10;
    out_rec->tspr_on_s = v5->tspr_on_s;
    out_rec->fan_enable = v5->fan_enable;
    out_rec->purge_fan_pct = v5->purge_fan_pct;
    out_rec->ign_fan_pct = v5->ign_fan_pct;
    out_rec->hi_fan_pct = v5->hi_fan_pct;
    out_rec->mid_fan_pct = v5->mid_fan_pct;
    out_rec->lo_fan_pct = v5->lo_fan_pct;
    out_rec->hold_fan_pct = v5->hold_fan_pct;
    out_rec->burnout_fan_pct = v5->burnout_fan_pct;
    out_rec->fan_max_hz10 = v5->fan_max_hz10;
    out_rec->fan_hi_delta10 = v5->fan_hi_delta10;
    out_rec->fan_mid_delta10 = v5->fan_mid_delta10;
    out_rec->fan_lo_delta10 = v5->fan_lo_delta10;
    memcpy(out_rec->reserved, v5->reserved, sizeof(out_rec->reserved));
    persist_apply_afterburner_defaults(out_rec);
    persist_apply_burnout_defaults(out_rec);
    return 0;
  }
  if ((rec->version == 4u) && (rec->size == sizeof(boiler_persist_record_v4_t)))
  {
    const boiler_persist_record_v4_t *v4 = (const boiler_persist_record_v4_t *)base;
    crc = crc32_calc((const uint8_t *)v4, (uint32_t)offsetof(boiler_persist_record_v4_t, crc32));
    if (crc != v4->crc32) return -5;

    out_rec->magic = BOILER_PERSIST_MAGIC;
    out_rec->version = BOILER_PERSIST_VERSION;
    out_rec->size = sizeof(boiler_persist_record_t);
    out_rec->seq = v4->seq;
    out_rec->sp_target10 = v4->sp_target10;
    out_rec->sp_max10 = v4->sp_max10;
    out_rec->pump_unlock10 = v4->pump_unlock10;
    out_rec->mode = v4->mode;
    out_rec->autostart = v4->autostart;
    out_rec->alarm_latched = v4->alarm_latched;
    out_rec->profile_active = v4->profile_active;
    out_rec->profile_source = v4->profile_source;
    out_rec->schedule_enabled = v4->schedule_enabled;
    out_rec->speed_cwu_en = v4->speed_cwu_en;
    out_rec->speed_cwu_fan_hz10 = v4->speed_cwu_fan_hz10;
    out_rec->speed_cwu_ab_force = v4->speed_cwu_ab_force;
    out_rec->speed_cwu_auto_off_lt_cwu = v4->speed_cwu_auto_off_lt_cwu;
    out_rec->rtc_tz_min = v4->rtc_tz_min;
    out_rec->rtc_synced = v4->rtc_synced;
    out_rec->reserved0 = v4->reserved0;
    out_rec->rtc_epoch_s = v4->rtc_epoch_s;
    out_rec->shadow_pumps = v4->shadow_pumps;
    memcpy(out_rec->sch_minute_of_day, v4->sch_minute_of_day, sizeof(out_rec->sch_minute_of_day));
    memcpy(out_rec->sch_profile, v4->sch_profile, sizeof(out_rec->sch_profile));
    out_rec->cwu_prio_en = v4->cwu_prio_en;
    out_rec->flame_shift_en = (uint8_t)(v4->reserved1 ? 1u : 0u);
    out_rec->cwu_prio_temp10 = v4->cwu_prio_temp10;
    out_rec->tspr_temp10 = v4->tspr_temp10;
    out_rec->tspr_on_s = v4->tspr_on_s;
    memcpy(out_rec->reserved, v4->reserved, sizeof(out_rec->reserved));
    persist_apply_fan_defaults(out_rec);
    persist_apply_afterburner_defaults(out_rec);
    persist_apply_burnout_defaults(out_rec);
    return 0;
  }
  if ((rec->version == 3u) && (rec->size == sizeof(boiler_persist_record_v3_t)))
  {
    const boiler_persist_record_v3_t *v3 = (const boiler_persist_record_v3_t *)base;
    crc = crc32_calc((const uint8_t *)v3, (uint32_t)offsetof(boiler_persist_record_v3_t, crc32));
    if (crc != v3->crc32) return -5;

    out_rec->magic = BOILER_PERSIST_MAGIC;
    out_rec->version = BOILER_PERSIST_VERSION;
    out_rec->size = sizeof(boiler_persist_record_t);
    out_rec->seq = v3->seq;
    out_rec->sp_target10 = v3->sp_target10;
    out_rec->sp_max10 = v3->sp_max10;
    out_rec->pump_unlock10 = v3->pump_unlock10;
    out_rec->mode = v3->mode;
    out_rec->autostart = v3->autostart;
    out_rec->alarm_latched = v3->alarm_latched;
    out_rec->profile_active = v3->profile_active;
    out_rec->profile_source = v3->profile_source;
    out_rec->schedule_enabled = v3->schedule_enabled;
    out_rec->speed_cwu_en = v3->speed_cwu_en;
    out_rec->speed_cwu_fan_hz10 = v3->speed_cwu_fan_hz10;
    out_rec->speed_cwu_ab_force = v3->speed_cwu_ab_force;
    out_rec->speed_cwu_auto_off_lt_cwu = v3->speed_cwu_auto_off_lt_cwu;
    out_rec->rtc_tz_min = v3->rtc_tz_min;
    out_rec->rtc_synced = v3->rtc_synced;
    out_rec->reserved0 = v3->reserved0;
    out_rec->rtc_epoch_s = v3->rtc_epoch_s;
    out_rec->shadow_pumps = v3->shadow_pumps;
    memcpy(out_rec->sch_minute_of_day, v3->sch_minute_of_day, sizeof(out_rec->sch_minute_of_day));
    memcpy(out_rec->sch_profile, v3->sch_profile, sizeof(out_rec->sch_profile));
    out_rec->cwu_prio_en = APP_CWU_PRIO_DEFAULT_EN ? 1u : 0u;
    out_rec->flame_shift_en = 0u;
    out_rec->cwu_prio_temp10 = v3->sp_target10;
    out_rec->tspr_temp10 = v3->tspr_temp10;
    out_rec->tspr_on_s = v3->tspr_on_s;
    memcpy(out_rec->reserved, v3->reserved, sizeof(out_rec->reserved));
    persist_apply_fan_defaults(out_rec);
    persist_apply_afterburner_defaults(out_rec);
    persist_apply_burnout_defaults(out_rec);
    return 0;
  }
  if ((rec->version == 2u) && (rec->size == sizeof(boiler_persist_record_v2_t)))
  {
    const boiler_persist_record_v2_t *v2 = (const boiler_persist_record_v2_t *)base;
    crc = crc32_calc((const uint8_t *)v2, (uint32_t)offsetof(boiler_persist_record_v2_t, crc32));
    if (crc != v2->crc32) return -5;

    out_rec->magic = BOILER_PERSIST_MAGIC;
    out_rec->version = BOILER_PERSIST_VERSION;
    out_rec->size = sizeof(boiler_persist_record_t);
    out_rec->seq = v2->seq;
    out_rec->sp_target10 = v2->sp_target10;
    out_rec->sp_max10 = v2->sp_max10;
    out_rec->pump_unlock10 = v2->pump_unlock10;
    out_rec->mode = v2->mode;
    out_rec->autostart = v2->autostart;
    out_rec->alarm_latched = v2->alarm_latched;
    out_rec->profile_active = v2->profile_active;
    out_rec->profile_source = v2->profile_source;
    out_rec->schedule_enabled = v2->schedule_enabled;
    out_rec->speed_cwu_en = v2->speed_cwu_en;
    out_rec->speed_cwu_fan_hz10 = v2->speed_cwu_fan_hz10;
    out_rec->speed_cwu_ab_force = v2->speed_cwu_ab_force;
    out_rec->speed_cwu_auto_off_lt_cwu = v2->speed_cwu_auto_off_lt_cwu;
    out_rec->rtc_tz_min = v2->rtc_tz_min;
    out_rec->rtc_synced = v2->rtc_synced;
    out_rec->reserved0 = v2->reserved0;
    out_rec->rtc_epoch_s = v2->rtc_epoch_s;
    out_rec->shadow_pumps = v2->shadow_pumps;
    memcpy(out_rec->sch_minute_of_day, v2->sch_minute_of_day, sizeof(out_rec->sch_minute_of_day));
    memcpy(out_rec->sch_profile, v2->sch_profile, sizeof(out_rec->sch_profile));
    out_rec->cwu_prio_en = APP_CWU_PRIO_DEFAULT_EN ? 1u : 0u;
    out_rec->flame_shift_en = 0u;
    out_rec->cwu_prio_temp10 = v2->sp_target10;
    out_rec->tspr_temp10 = 0;
    out_rec->tspr_on_s = 0u;
    memcpy(out_rec->reserved, v2->reserved, sizeof(out_rec->reserved));
    persist_apply_fan_defaults(out_rec);
    persist_apply_afterburner_defaults(out_rec);
    persist_apply_burnout_defaults(out_rec);
    return 0;
  }
  if ((rec->version == 1u) && (rec->size == sizeof(boiler_persist_record_v1_t)))
  {
    const boiler_persist_record_v1_t *v1 = (const boiler_persist_record_v1_t *)base;
    crc = crc32_calc((const uint8_t *)v1, (uint32_t)offsetof(boiler_persist_record_v1_t, crc32));
    if (crc != v1->crc32) return -5;

    out_rec->magic = BOILER_PERSIST_MAGIC;
    out_rec->version = BOILER_PERSIST_VERSION;
    out_rec->size = sizeof(boiler_persist_record_t);
    out_rec->seq = v1->seq;
    out_rec->sp_target10 = v1->sp_target10;
    out_rec->sp_max10 = v1->sp_max10;
    out_rec->pump_unlock10 = v1->pump_unlock10;
    out_rec->mode = v1->mode;
    out_rec->autostart = v1->autostart;
    out_rec->alarm_latched = v1->alarm_latched;
    out_rec->profile_active = MODULES_PROFILE_KOMFORT;
    out_rec->profile_source = MODULES_PROFILE_SOURCE_MANUAL;
    out_rec->schedule_enabled = 0u;
    out_rec->speed_cwu_en = 0u;
    out_rec->speed_cwu_fan_hz10 = 550u;
    out_rec->speed_cwu_ab_force = 1u;
    out_rec->speed_cwu_auto_off_lt_cwu = 1u;
    out_rec->rtc_tz_min = (int16_t)APP_RTC_TZ_MIN;
    out_rec->rtc_synced = 0u;
    out_rec->rtc_epoch_s = 0u;
    out_rec->shadow_pumps = 0u;
    out_rec->sch_minute_of_day[0] = 360u;
    out_rec->sch_minute_of_day[1] = 960u;
    out_rec->sch_minute_of_day[2] = 1320u;
    out_rec->sch_profile[0] = MODULES_PROFILE_KOMFORT;
    out_rec->sch_profile[1] = MODULES_PROFILE_MOC;
    out_rec->sch_profile[2] = MODULES_PROFILE_ECO;
    out_rec->cwu_prio_en = APP_CWU_PRIO_DEFAULT_EN ? 1u : 0u;
    out_rec->flame_shift_en = 0u;
    out_rec->cwu_prio_temp10 = v1->sp_target10;
    out_rec->tspr_temp10 = 0;
    out_rec->tspr_on_s = 0u;
    persist_apply_fan_defaults(out_rec);
    persist_apply_afterburner_defaults(out_rec);
    persist_apply_burnout_defaults(out_rec);
    return 0;
  }
  return -3;
}

static int persist_slot_erase(uint8_t slot_idx)
{
  FLASH_EraseInitTypeDef er = {0};
  uint32_t sector_err = 0u;

  er.TypeErase = FLASH_TYPEERASE_SECTORS;
  er.Banks = APP_SETTINGS_BANK;
  er.Sector = persist_slot_sector(slot_idx);
  er.NbSectors = 1u;
  er.VoltageRange = FLASH_VOLTAGE_RANGE_3;

  if (HAL_FLASH_Unlock() != HAL_OK) return -1;
  if (HAL_FLASHEx_Erase(&er, &sector_err) != HAL_OK)
  {
    (void)HAL_FLASH_Lock();
    return -2;
  }
  if (HAL_FLASH_Lock() != HAL_OK) return -3;
  return 0;
}

static int persist_slot_write(uint8_t slot_idx, const boiler_persist_record_t *rec_in)
{
  boiler_persist_record_t rec;
  enum { FLASHWORD_SZ = 32u };
  uint8_t prog[((sizeof(boiler_persist_record_t) + FLASHWORD_SZ - 1u) / FLASHWORD_SZ) * FLASHWORD_SZ] __attribute__((aligned(32)));
  const uint32_t addr = persist_slot_addr(slot_idx);
  int rc = 0;

  if (!rec_in) return -1;
  memset(&rec, 0, sizeof(rec));
  memcpy(&rec, rec_in, sizeof(rec));
  rec.crc32 = crc32_calc((const uint8_t *)&rec, (uint32_t)offsetof(boiler_persist_record_t, crc32));
  memset(prog, 0xFF, sizeof(prog));
  memcpy(prog, &rec, sizeof(rec));

  rc = persist_slot_erase(slot_idx);
  if (rc != 0) return -2;

  if (HAL_FLASH_Unlock() != HAL_OK) return -3;
  {
    for (uint32_t off = 0u; off < (uint32_t)sizeof(prog); off += FLASHWORD_SZ)
    {
      if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,
                            addr + off,
                            (uint32_t)(uintptr_t)(prog + off)) != HAL_OK)
      {
        (void)HAL_FLASH_Lock();
        return -4;
      }
    }
  }
  if (HAL_FLASH_Lock() != HAL_OK) return -5;

  {
    boiler_persist_record_t verify;
    if (persist_slot_read(slot_idx, &verify) != 0) return -6;
    if (verify.seq != rec.seq) return -7;
  }
  return 0;
}

static void quality_sample_1s(uint32_t now_ms, uint8_t temp_valid)
{
  const uint32_t minute_idx = now_ms / 60000u;
  const uint32_t slot = minute_idx % 15u;
  quality_bucket_t *b = &g_q15m[slot];
  if (b->minute_idx != minute_idx)
  {
    b->minute_idx = minute_idx;
    b->total = 0u;
    b->lost = 0u;
  }
  if (b->total < 0xFFFFu) b->total++;
  if ((temp_valid == 0u) && (b->lost < 0xFFFFu)) b->lost++;
}

void modules_quality_get_15m(uint32_t *out_total_samples, uint32_t *out_lost_samples)
{
  const uint32_t now_min = HAL_GetTick() / 60000u;
  uint32_t total = 0u;
  uint32_t lost = 0u;
  for (uint32_t i = 0u; i < 15u; i++)
  {
    const quality_bucket_t *b = &g_q15m[i];
    if (b->minute_idx <= now_min && (now_min - b->minute_idx) < 15u)
    {
      total += b->total;
      lost += b->lost;
    }
  }
  if (out_total_samples) *out_total_samples = total;
  if (out_lost_samples) *out_lost_samples = lost;
}

/* ========================================================================
 * CWU PRIORITY (PUMP OVERRIDE)
 * ========================================================================
 * Priorytet CWU:
 *   - jeĹ›li T_piec > T_CWU + DELTA_ON -> wĹ‚Ä…cz priorytet: tylko pompa CWU ON
 *   - jeĹ›li T_piec <= T_CWU + DELTA_OFF -> wyĹ‚Ä…cz priorytet i przywrĂłÄ‡ stany
 *
 * W czasie priorytetu zapamiÄ™tujemy ĹĽÄ…dane stany przekaĹşnikĂłw pomp z RPi/UI
 * (shadow_pumps) i po zakoĹ„czeniu priorytetu je odtwarzamy.
 */
#if APP_CWU_PRIO_ENABLE
static uint8_t g_cwu_internal_write = 0u; /* guard: internal override must not overwrite shadow */

typedef struct {
  uint8_t  active;
  uint32_t last_change_ms;
  uint16_t shadow_pumps; /* desired states from external commands */
  uint8_t  shadow_valid;
  uint32_t sensors_ok_since_ms;
  uint32_t sensors_bad_since_ms;
  uint32_t enter_pending_since_ms;
  uint32_t active_since_ms;
  uint32_t cwu_on_since_ms;
  uint8_t  cwu_prev_actual;
  uint8_t  cwu_zcwu_blocked;
} cwu_prio_ctrl_t;

static cwu_prio_ctrl_t g_cwu = {0};
static int16_t g_pump_unlock_temp10 = (int16_t)APP_PUMP_UNLOCK_TEMP10;

enum {
  TSPR_DISABLED = 0u,
  TSPR_ARMED = 1u,
  TSPR_ACTIVE = 2u,
  TSPR_WAIT_REARM = 3u,
  TSPR_WAIT_RISE = 4u,
};

typedef struct {
  uint8_t manual_intent;
  uint8_t auto_active;
  uint8_t sensor_ok;
  uint8_t state;
  uint32_t active_until_ms;
  uint32_t below_since_ms;
  uint32_t last_trigger_ms;
  int16_t cycle_peak10;
  int16_t cycle_floor10;
} tunnel_sprinkler_ctrl_t;

static tunnel_sprinkler_ctrl_t g_tspr = {0};

static inline uint16_t relay_bit_u16(uint8_t relay_1to16)
{
  if (relay_1to16 < 1u || relay_1to16 > 16u) return 0u;
  return (uint16_t)(1u << (relay_1to16 - 1u));
}

static uint16_t cwu_pump_bit(void)
{
  return relay_bit_u16((uint8_t)APP_RELAY_POMPA_CWU);
}

static uint16_t cyr_pump_bit(void)
{
  return relay_bit_u16((uint8_t)APP_RELAY_POMPA_CYR);
}

static uint8_t cwu_temp_plausible10(int16_t temp10)
{
  return (uint8_t)((temp10 >= (int16_t)APP_CWU_TEMP_MIN10) &&
                   (temp10 <= (int16_t)APP_CWU_TEMP_MAX10));
}

static uint8_t cwu_temp_read10(int16_t *out_temp10)
{
#if ((APP_DS18_CH_CWU >= 1u) && (APP_DS18_CH_CWU <= 8u))
  int16_t temp10 = 0;
  if (!out_temp10) return 0u;
  if (modules_get_ds18_temp10((uint8_t)APP_DS18_CH_CWU, &temp10) != 0) return 0u;
  if (cwu_temp_plausible10(temp10) == 0u) return 0u;
  *out_temp10 = temp10;
  return 1u;
#else
  (void)out_temp10;
  return 0u;
#endif
}

static uint8_t zcwu_temp_read10(int16_t *out_temp10)
{
#if ((APP_DS18_CH_ZCWU >= 1u) && (APP_DS18_CH_ZCWU <= 8u))
  int16_t temp10 = 0;
  if (!out_temp10) return 0u;
  if (modules_get_ds18_temp10((uint8_t)APP_DS18_CH_ZCWU, &temp10) != 0) return 0u;
  if (cwu_temp_plausible10(temp10) == 0u) return 0u;
  *out_temp10 = temp10;
  return 1u;
#else
  (void)out_temp10;
  return 0u;
#endif
}

static uint16_t cwu_pumps_mask(void)
{
  /* include CWU pump itself so it is also restored when priority ends */
  uint16_t m = 0u;
  m |= relay_bit_u16((uint8_t)APP_RELAY_POMPA_CWU);
  m |= relay_bit_u16((uint8_t)APP_RELAY_POMPA_CYR);
  m |= relay_bit_u16((uint8_t)APP_RELAY_POMPA_BUFOR);
  m |= relay_bit_u16((uint8_t)APP_RELAY_POMPA_DOM_CO);
  m |= relay_bit_u16((uint8_t)APP_RELAY_POMPA_DOM_PODL);
  m |= relay_bit_u16((uint8_t)APP_RELAY_POMPA_WARSZTAT_CO);
  m |= relay_bit_u16((uint8_t)APP_RELAY_POMPA_WARSZTAT_HTR);
  m |= relay_bit_u16((uint8_t)APP_RELAY_POMPA_WARSZTAT_HTR2);
  m |= relay_bit_u16((uint8_t)APP_RELAY_POMPA_PSIARNIA_CO);
  m |= relay_bit_u16((uint8_t)APP_RELAY_POMPA_PSIARNIA_PODL);
  return m;
}

static uint16_t overheat_pumps_mask(void)
{
  /* Overheat should force only real circulation pumps that help dissipate
     boiler heat. Do not force Buffer pump here and never include any UI-only
     "heater" aliases. */
  uint16_t m = 0u;
  m |= relay_bit_u16((uint8_t)APP_RELAY_POMPA_CWU);
  m |= relay_bit_u16((uint8_t)APP_RELAY_POMPA_CYR);
  m |= relay_bit_u16((uint8_t)APP_RELAY_POMPA_DOM_CO);
  m |= relay_bit_u16((uint8_t)APP_RELAY_POMPA_DOM_PODL);
  m |= relay_bit_u16((uint8_t)APP_RELAY_POMPA_WARSZTAT_CO);
  m |= relay_bit_u16((uint8_t)APP_RELAY_POMPA_WARSZTAT_HTR);
  m |= relay_bit_u16((uint8_t)APP_RELAY_POMPA_WARSZTAT_HTR2);
  m |= relay_bit_u16((uint8_t)APP_RELAY_POMPA_PSIARNIA_CO);
  m |= relay_bit_u16((uint8_t)APP_RELAY_POMPA_PSIARNIA_PODL);
  return m;
}

static uint16_t non_cwu_cyr_pumps_mask(void)
{
  uint16_t m = cwu_pumps_mask();
  m &= (uint16_t)~(cwu_pump_bit() | cyr_pump_bit());
  return m;
}

static uint16_t pump_unlock_apply_mask(uint16_t desired_mask, uint8_t tb_ok, int16_t tb10)
{
  const uint16_t non_cwu_mask = non_cwu_cyr_pumps_mask();
  int16_t release10 = 0;

  if ((tb_ok == 0u) || (g_pump_unlock_temp10 <= 0) || (non_cwu_mask == 0u))
    return desired_mask;

  release10 = (int16_t)(g_pump_unlock_temp10 - (int16_t)APP_PUMP_UNLOCK_HYST10);
  if (release10 < 0)
    release10 = 0;

  if (tb10 < release10)
    return (uint16_t)(desired_mask & (uint16_t)~non_cwu_mask);

  if (tb10 < g_pump_unlock_temp10)
  {
    const uint16_t actual_non_cwu_on = (uint16_t)(g_mod.rel16 & non_cwu_mask);
    const uint16_t keep_on = (uint16_t)(desired_mask & actual_non_cwu_on);
    const uint16_t block_mask = (uint16_t)(non_cwu_mask & (uint16_t)~keep_on);
    return (uint16_t)(desired_mask & (uint16_t)~block_mask);
  }

  return desired_mask;
}

static int16_t cwu_prio_event_temp_or_sentinel(uint8_t ok, int16_t temp10)
{
  return (ok != 0u) ? temp10 : (int16_t)-32768;
}

static void cwu_prio_log_transition(uint32_t now_ms, uint8_t entering)
{
  const uint8_t tb_ok = g_mod.temp_valid;
  const int16_t tb10 = g_mod.temp10;
  int16_t tcwu10 = 0;
  int16_t tzcwu10 = 0;
  const uint8_t tcwu_ok = cwu_temp_read10(&tcwu10);
  const uint8_t tzcwu_ok = zcwu_temp_read10(&tzcwu10);
  const int16_t tb_evt10 = cwu_prio_event_temp_or_sentinel(tb_ok, tb10);
  const int16_t tcwu_evt10 = cwu_prio_event_temp_or_sentinel(tcwu_ok, tcwu10);
  const int16_t tzcwu_evt10 = cwu_prio_event_temp_or_sentinel(tzcwu_ok, tzcwu10);
  int16_t diff10 = (int16_t)-32768;

  if ((tb_ok != 0u) && (tcwu_ok != 0u))
    diff10 = (int16_t)(tb10 - tcwu10);

  event_push_ts(now_ms,
                (uint16_t)(entering ? MOD_EV_CWU_PRIO_ENTER : MOD_EV_CWU_PRIO_EXIT),
                tb_evt10,
                tcwu_evt10);
  event_push_ts(now_ms,
                (uint16_t)(entering ? MOD_EV_CWU_PRIO_ENTER_CTX : MOD_EV_CWU_PRIO_EXIT_CTX),
                tzcwu_evt10,
                diff10);
}

static void cwu_prio_set_active(uint8_t active, uint32_t now_ms)
{
  const uint8_t next = (uint8_t)(active ? 1u : 0u);

  if (g_cwu.active == next)
  {
    if (next == 0u)
      g_cwu.active_since_ms = 0u;
    else if (g_cwu.active_since_ms == 0u)
      g_cwu.active_since_ms = now_ms;
    return;
  }

  g_cwu.active = next;
  g_cwu.last_change_ms = now_ms;
  g_cwu.enter_pending_since_ms = 0u;
  g_cwu.active_since_ms = (next != 0u) ? now_ms : 0u;
  cwu_prio_log_transition(now_ms, next);
}

static uint8_t overheat_pump_force_active(void)
{
  if (g_mod.temp_valid == 0u) return 0u;
  return (uint8_t)((g_mod.temp10 >= modules_boiler_get_max10()) ? 1u : 0u);
}

static uint8_t cwu_pump_delta_blocked(uint8_t current_on,
                                      uint8_t tb_ok,
                                      int16_t tb10,
                                      uint8_t tcwu_ok,
                                      int16_t tcwu10)
{
  const int16_t delta_on10 = (APP_CWU_PRIO_DELTA_ON10 > 0) ? (int16_t)APP_CWU_PRIO_DELTA_ON10 : 0;
  const int16_t delta_off10 = (APP_CWU_PRIO_DELTA_OFF10 > 0) ? (int16_t)APP_CWU_PRIO_DELTA_OFF10 : 0;
  if ((tb_ok == 0u) || (tcwu_ok == 0u)) return 0u;
  if (current_on != 0u)
    return (uint8_t)(tb10 <= (int16_t)(tcwu10 + delta_off10));
  return (uint8_t)(tb10 < (int16_t)(tcwu10 + delta_on10));
}

static uint8_t cwu_pump_block_reason(uint8_t current_on,
                                     uint32_t now_ms,
                                     uint8_t tb_ok,
                                     int16_t tb10,
                                     uint8_t tcwu_ok,
                                     int16_t tcwu10,
                                     uint8_t tzcwu_ok,
                                     int16_t tzcwu10)
{
  if ((tcwu_ok != 0u) && (tzcwu_ok != 0u) && (tzcwu10 < tcwu10))
  {
    const uint32_t guard_ms = (uint32_t)APP_CWU_ZCWU_GUARD_MS;
    if (current_on != 0u)
    {
      if ((guard_ms == 0u) ||
          ((g_cwu.cwu_on_since_ms != 0u) && ((uint32_t)(now_ms - g_cwu.cwu_on_since_ms) >= guard_ms)))
        return 2u;
    }
  }
  if (cwu_pump_delta_blocked(current_on, tb_ok, tb10, tcwu_ok, tcwu10) != 0u) return 1u;
  return 0u;
}

static void cwu_shadow_set(uint8_t relay_1to16, uint8_t on)
{
  const uint16_t b = relay_bit_u16(relay_1to16);
  if (b == 0u) return;
  if ((cwu_pumps_mask() & b) == 0u) return;

  if (on) g_cwu.shadow_pumps |= b;
  else    g_cwu.shadow_pumps &= (uint16_t)~b;
  g_cwu.shadow_valid = 1u;
}

static int set_relay16_internal(uint8_t relay_1to16, uint8_t on)
{
  g_cwu_internal_write = 1u;
  const int rc = modules_set_relay16(relay_1to16, on);
  g_cwu_internal_write = 0u;
  return rc;
}

static void cwu_prio_task(uint32_t now_ms)
{
  const uint16_t mask = cwu_pumps_mask();
  const uint16_t overheat_mask = overheat_pumps_mask();
  const uint16_t b_cwu = cwu_pump_bit();
  const uint8_t overheat_force = overheat_pump_force_active();
  if (mask == 0u || b_cwu == 0u) return;

  if (!g_cwu.shadow_valid)
  {
    g_cwu.shadow_pumps = (uint16_t)(g_mod.rel16 & mask);
    g_cwu.shadow_valid = 1u;
  }

  {
    const uint8_t cwu_actual_on = (uint8_t)((g_mod.rel16 & b_cwu) ? 1u : 0u);
    if (cwu_actual_on != 0u)
    {
      if (g_cwu.cwu_prev_actual == 0u)
        g_cwu.cwu_on_since_ms = now_ms;
    }
    else if (g_cwu.cwu_prev_actual != 0u)
    {
      g_cwu.cwu_on_since_ms = 0u;
    }
    g_cwu.cwu_prev_actual = cwu_actual_on;
  }

  /* Safety override:
     if boiler temperature is at/above SP_MAX, force all circulation pumps ON.
     This does not modify shadow_pumps nor the current CWU-priority state, so
     user intent and pre-overheat priority state are restored automatically
     after temperature falls below SP_MAX. */
  if (overheat_force != 0u)
  {
    g_cwu.enter_pending_since_ms = 0u;
    g_cwu.cwu_zcwu_blocked = 0u;
    {
      const uint16_t desired = overheat_mask;
      const uint16_t diff = (uint16_t)((g_mod.rel16 ^ desired) & overheat_mask);
      if (diff != 0u)
      {
        uint8_t writes = 0u;
        for (uint8_t r = 1u; r <= 16u && writes < 2u; r++)
        {
          const uint16_t b = relay_bit_u16(r);
          if ((diff & b) == 0u) continue;
          (void)set_relay16_internal(r, 1u);
          writes++;
        }
      }
    }
    return;
  }

  /* Do not interfere with explicit MANUAL mode. */
  if (modules_boiler_get_mode() == MODULES_BOILER_MODE_MANUAL)
  {
    g_cwu.enter_pending_since_ms = 0u;
    g_cwu.cwu_zcwu_blocked = 0u;
    cwu_prio_set_active(0u, now_ms);
    {
      const uint16_t desired = (uint16_t)(g_cwu.shadow_pumps & mask);
      const uint16_t diff = (uint16_t)((g_mod.rel16 ^ desired) & mask);
      if (diff != 0u)
      {
        uint8_t writes = 0u;
        for (uint8_t r = 1u; r <= 16u && writes < 2u; r++)
        {
          const uint16_t b = relay_bit_u16(r);
          if ((diff & b) == 0u) continue;
          (void)set_relay16_internal(r, (desired & b) ? 1u : 0u);
          writes++;
        }
      }
    }
    return;
  }

  /* Explicit MODE=OFF disables CWU priority logic, but still allows pumps to
     run from user intent (e.g. wood firing with feeder disabled). Do not use
     STATE=OFF here, because AUTO+STATE=OFF is the exact case where CWU
     priority should still be able to work. */
  if (modules_boiler_get_mode() == MODULES_BOILER_MODE_OFF)
  {
    g_cwu.enter_pending_since_ms = 0u;
    g_cwu.cwu_zcwu_blocked = 0u;
    cwu_prio_set_active(0u, now_ms);

    /* In OFF we keep user intent, but still enforce the non-CWU/non-CYR
       unlock threshold so circulation pumps do not keep running below the
       configured boiler temperature. CWU priority itself must stay disabled.
       Otherwise the priority logic can re-arm every few seconds and fight
       with OFF-state restoration, causing relay chatter on CWU/DOM_CO relays. */
    {
      uint16_t desired = (uint16_t)(g_cwu.shadow_pumps & mask);
      const uint8_t tb_ok = g_mod.temp_valid;
      const int16_t tb10 = g_mod.temp10;
      const uint8_t cwu_actual_on = (uint8_t)((g_mod.rel16 & b_cwu) ? 1u : 0u);
      int16_t tcwu10 = 0;
      int16_t tzcwu10 = 0;
      uint8_t tcwu_ok = 0u;
      uint8_t tzcwu_ok = 0u;
      tcwu_ok = cwu_temp_read10(&tcwu10);
      tzcwu_ok = zcwu_temp_read10(&tzcwu10);

      if (((desired & b_cwu) != 0u) &&
          (cwu_pump_block_reason(cwu_actual_on, now_ms, tb_ok, tb10, tcwu_ok, tcwu10, tzcwu_ok, tzcwu10) != 0u))
      {
        desired &= (uint16_t)~b_cwu;
      }

      desired = pump_unlock_apply_mask(desired, tb_ok, tb10);

      const uint16_t diff = (uint16_t)((g_mod.rel16 ^ desired) & mask);
      if (diff != 0u)
      {
        uint8_t writes = 0u;
        for (uint8_t r = 1u; r <= 16u && writes < 2u; r++)
        {
          const uint16_t b = relay_bit_u16(r);
          if ((diff & b) == 0u) continue;
          (void)set_relay16_internal(r, (desired & b) ? 1u : 0u);
          writes++;
        }
      }
    }
    return;
  }

  /* Suspend CWU-priority overrides during non-overheat alarms, but do not
     force circulation pumps OFF. This avoids turning a boiler alarm into
     secondary pump-side blocked_alarm noise. */
  if ((modules_boiler_get_alarm() != MODULES_BOILER_ALARM_NONE) &&
      (modules_boiler_get_alarm() != MODULES_BOILER_ALARM_OVERHEAT))
  {
    g_cwu.enter_pending_since_ms = 0u;
    g_cwu.cwu_zcwu_blocked = 0u;
    return;
  }

  /* Read temperatures (0.1Â°C) */
  const uint8_t tb_ok = g_mod.temp_valid;
  const int16_t tb10 = g_mod.temp10;

  int16_t tcwu10 = 0;
  int16_t tzcwu10 = 0;
  uint8_t tcwu_ok = 0u;
  uint8_t tzcwu_ok = 0u;
  uint8_t sensors_ok = 0u;
  uint8_t sensors_stable = 0u;
  const int16_t delta_on10 = (APP_CWU_PRIO_DELTA_ON10 > 0) ? (int16_t)APP_CWU_PRIO_DELTA_ON10 : 0;
  const int16_t delta_off10 = (APP_CWU_PRIO_DELTA_OFF10 > 0) ? (int16_t)APP_CWU_PRIO_DELTA_OFF10 : 0;
  tcwu_ok = cwu_temp_read10(&tcwu10);
  tzcwu_ok = zcwu_temp_read10(&tzcwu10);
  /* CWU priority requires both boiler and CWU temperatures.
     CWU target decides whether there is still a heating demand, while
     DELTA_ON / DELTA_OFF provide the boiler-vs-CWU hysteresis band. */
  sensors_ok = (uint8_t)((tb_ok != 0u) && (tcwu_ok != 0u));

  if (sensors_ok != 0u)
  {
    if (g_cwu.sensors_ok_since_ms == 0u)
      g_cwu.sensors_ok_since_ms = now_ms;
    g_cwu.sensors_bad_since_ms = 0u;
    sensors_stable = (uint8_t)((now_ms - g_cwu.sensors_ok_since_ms) >= (uint32_t)APP_CWU_PRIO_SENSOR_STABLE_MS);
  }
  else
  {
    g_cwu.sensors_ok_since_ms = 0u;
    if (g_cwu.sensors_bad_since_ms == 0u)
      g_cwu.sensors_bad_since_ms = now_ms;
  }

  if (sensors_ok == 0u)
  {
    g_cwu.enter_pending_since_ms = 0u;
    /* Brief CWU sensor glitches must not flap pumps. */
    if (g_cwu.active)
    {
      if (((uint32_t)(now_ms - g_cwu.sensors_bad_since_ms) >= (uint32_t)APP_CWU_PRIO_SENSOR_LOSS_MS) &&
          ((uint32_t)(now_ms - g_cwu.last_change_ms) >= (uint32_t)APP_CWU_PRIO_MIN_ON_MS))
      {
        cwu_prio_set_active(0u, now_ms);
      }
    }
  }
  else
  {
    uint8_t prio_enabled = 0u;
    int16_t target10 = 0;
    int16_t target_off10 = 0;
    int16_t diff10 = 0;
    modules_cwu_prio_get_cfg(&prio_enabled, &target10);
    target_off10 = (int16_t)(target10 - (int16_t)APP_CWU_PRIO_TARGET_OFF_MARGIN10);
    if (target_off10 < 0) target_off10 = 0;
    diff10 = (int16_t)(tb10 - tcwu10);
    const uint8_t cwu_needs_priority = (uint8_t)((tcwu10 < target_off10) ? 1u : 0u);
    const uint8_t boiler_hot_enough_on = (uint8_t)(diff10 >= delta_on10 ? 1u : 0u);
    const uint8_t boiler_hot_enough_keep = (uint8_t)(diff10 > delta_off10 ? 1u : 0u);

    if (prio_enabled == 0u)
    {
      g_cwu.enter_pending_since_ms = 0u;
      cwu_prio_set_active(0u, now_ms);
    }
    else if (!g_cwu.active)
    {
      if ((sensors_stable != 0u) &&
          (cwu_needs_priority != 0u) &&
          (boiler_hot_enough_on != 0u))
      {
        if ((uint32_t)(now_ms - g_cwu.last_change_ms) >= (uint32_t)APP_CWU_PRIO_MIN_OFF_MS)
        {
          if (g_cwu.enter_pending_since_ms == 0u)
            g_cwu.enter_pending_since_ms = now_ms;
          if ((uint32_t)(now_ms - g_cwu.enter_pending_since_ms) >= (uint32_t)APP_CWU_PRIO_ENTER_CONFIRM_MS)
            cwu_prio_set_active(1u, now_ms);
        }
        else
        {
          g_cwu.enter_pending_since_ms = 0u;
        }
      }
      else
      {
        g_cwu.enter_pending_since_ms = 0u;
      }
    }
    else
    {
      g_cwu.enter_pending_since_ms = 0u;
      /* Disable priority when CWU reaches the configured threshold band
         or the boiler is no longer hotter than CWU by DELTA_OFF. */
      const uint8_t cwu_near_target = (uint8_t)((tcwu10 >= target_off10) ? 1u : 0u);
      if ((cwu_near_target != 0u) || (boiler_hot_enough_keep == 0u))
      {
        if ((uint32_t)(now_ms - g_cwu.last_change_ms) >= (uint32_t)APP_CWU_PRIO_MIN_ON_MS)
        {
          cwu_prio_set_active(0u, now_ms);
        }
      }
    }
  }

  /* Desired pump states */
  uint16_t desired = (uint16_t)(g_cwu.shadow_pumps & mask);
  uint8_t blocked_zcwu_now = 0u;
  if (g_cwu.active)
  {
    /* CWU priority blocks other circulation pumps, but cyrkulacja stays under
       user intent and is not suppressed by the priority itself. */
    desired = (uint16_t)(b_cwu | (g_cwu.shadow_pumps & cyr_pump_bit()));
    if ((g_cwu.active_since_ms != 0u) &&
        ((uint32_t)(now_ms - g_cwu.active_since_ms) < (uint32_t)APP_CWU_PRIO_OTHER_PUMPS_DELAY_MS))
    {
      desired |= (uint16_t)(g_cwu.shadow_pumps & non_cwu_cyr_pumps_mask());
    }
  }

  /* Additional unlock threshold:
     if T_piec is below threshold, block non-CWU/non-CYR pumps. */
  desired = pump_unlock_apply_mask(desired, g_mod.temp_valid, tb10);

  /* Use the boiler-vs-CWU hysteresis for the CWU pump itself:
     - start only when boiler >= CWU + DELTA_ON
     - once running, keep it until either ZCWU < CWU or the legacy
       boiler-vs-CWU fallback says the pump must stop */
  if (((desired & b_cwu) != 0u) &&
      (cwu_pump_block_reason((uint8_t)((g_mod.rel16 & b_cwu) ? 1u : 0u),
                             now_ms,
                             tb_ok, tb10, tcwu_ok, tcwu10, tzcwu_ok, tzcwu10) != 0u))
  {
    blocked_zcwu_now = (uint8_t)(cwu_pump_block_reason((uint8_t)((g_mod.rel16 & b_cwu) ? 1u : 0u),
                                                       now_ms,
                                                       tb_ok, tb10, tcwu_ok, tcwu10, tzcwu_ok, tzcwu10) == 2u);
    desired &= (uint16_t)~b_cwu;
  }

  if (blocked_zcwu_now != 0u)
  {
    g_cwu.cwu_zcwu_blocked = 1u;
  }
  else if (((g_cwu.shadow_pumps & b_cwu) == 0u) ||
           ((g_mod.rel16 & b_cwu) != 0u) ||
           (tcwu_ok == 0u) ||
           (tzcwu_ok == 0u) ||
           (tzcwu10 >= tcwu10))
  {
    g_cwu.cwu_zcwu_blocked = 0u;
  }

  /* Apply changes gradually to avoid Modbus storms (max 2 relay writes per tick). */
  const uint16_t diff = (uint16_t)((g_mod.rel16 ^ desired) & mask);
  if (diff)
  {
    uint8_t writes = 0u;
    for (uint8_t r = 1u; r <= 16u && writes < 2u; r++)
    {
      const uint16_t b = relay_bit_u16(r);
      if ((diff & b) == 0u) continue;
      const uint8_t on = (desired & b) ? 1u : 0u;
      (void)set_relay16_internal(r, on);
      writes++;
    }
  }
}

#else
static void cwu_prio_task(uint32_t now_ms) { (void)now_ms; }
#endif

/* Forward decl (boiler control) */
void modules_boiler_init(uint32_t now_ms);
static void boiler_cfg_defaults(void);
static void boiler_outputs_off(void);
static void boiler_apply_outputs(uint32_t now_ms);
static void boiler_task(uint32_t now_ms);
static int  boiler_persist_load(void);
static void boiler_persist_task(uint32_t now_ms);
static void boiler_persist_mark_dirty_urgent(uint32_t now_ms);
static void boiler_persist_mark_dirty(uint32_t now_ms);
static void pump_reason_events_task(uint32_t now_ms);
static void boiler_output_mismatch_task(uint32_t now_ms);
static void tunnel_sprinkler_task(uint32_t now_ms);
static uint8_t boiler_start_interlock_ok(uint32_t now_ms, const char **out_reason);
static int16_t start_block_reason_code(const char *reason);
static void hw_failsafe_task(uint32_t now_ms);
static uint8_t relay_level(uint8_t relay_1to16);
static uint8_t boiler_fan_inhibit_active(uint32_t now_ms);
static void fan_inhibit_button_task(uint32_t now_ms);
static inline uint8_t modbus_budget_ok(uint32_t start_ms);
static void runtime_cfg_defaults(void);
static void schedule_task(uint32_t now_ms);
static uint8_t profile_is_valid(uint8_t profile);
static int16_t profile_target10(uint8_t profile);
static void profile_apply_setpoint(uint8_t profile, uint8_t source, uint32_t now_ms);
static void relay_map_selftest(void);

#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
enum
{
  T3_READ_HOLD_REG = 0u,
  T3_READ_HOLD_REGM1 = 1u,
  T3_READ_INPUT_REG = 2u,
  T3_READ_INPUT_REGM1 = 3u,
  T3_READ_MODE_COUNT = 4u,
  T3_READ_MODE_UNKNOWN = 0xFFu
};

static int read_temp10_mode(uint8_t addr, uint16_t reg, uint8_t mode, uint16_t *out_raw)
{
  switch (mode)
  {
    case T3_READ_HOLD_REG:
      return modbus_rtu_read_holding_u16(&g_mod.mb, addr, reg, out_raw);
    case T3_READ_HOLD_REGM1:
      if (reg == 0u) return -1;
      return modbus_rtu_read_holding_u16(&g_mod.mb, addr, (uint16_t)(reg - 1u), out_raw);
    case T3_READ_INPUT_REG:
      return modbus_rtu_read_input_u16(&g_mod.mb, addr, reg, out_raw);
    case T3_READ_INPUT_REGM1:
      if (reg == 0u) return -1;
      return modbus_rtu_read_input_u16(&g_mod.mb, addr, (uint16_t)(reg - 1u), out_raw);
    default:
      return -1;
  }
}

static int read_temp10_probe(uint8_t addr, uint16_t reg, uint8_t preferred_mode, uint16_t *out_raw, uint8_t *out_mode)
{
  int rc = -1;
  if (preferred_mode < (uint8_t)T3_READ_MODE_COUNT)
  {
    rc = read_temp10_mode(addr, reg, preferred_mode, out_raw);
    if (rc == 0)
    {
      if (out_mode) *out_mode = preferred_mode;
      return 0;
    }
  }
  for (uint8_t mode = 0u; mode < (uint8_t)T3_READ_MODE_COUNT; mode++)
  {
    if (mode == preferred_mode) continue;
    rc = read_temp10_mode(addr, reg, mode, out_raw);
    if (rc == 0)
    {
      if (out_mode) *out_mode = mode;
      return 0;
    }
  }
  return rc;
}

static int read_temp10_probe_valid(uint8_t addr,
                                   uint16_t reg,
                                   uint8_t preferred_mode,
                                   int16_t t10_min,
                                   int16_t t10_max,
                                   uint16_t *out_raw,
                                   uint8_t *out_mode)
{
  int rc_last = -1;
  uint16_t raw = 0u;
  uint8_t found = 0u;
  uint8_t best_mode = (uint8_t)T3_READ_MODE_UNKNOWN;
  uint16_t best_raw = 0u;
  uint32_t best_score = 0xFFFFFFFFu;
  const uint8_t tunnel_like_range =
    (uint8_t)((t10_max <= (int16_t)APP_T3_MAX10_TUNEL) ? 1u : 0u);

  for (uint8_t pass = 0u; pass < (uint8_t)T3_READ_MODE_COUNT; pass++)
  {
    const uint8_t mode =
      (preferred_mode < (uint8_t)T3_READ_MODE_COUNT)
        ? (uint8_t)((preferred_mode + pass) % (uint8_t)T3_READ_MODE_COUNT)
        : pass;
    const int rc = read_temp10_mode(addr, reg, mode, &raw);
    uint32_t score = 0u;
    int16_t t10;

    if (rc != 0)
    {
      rc_last = rc;
      continue;
    }

    t10 = (int16_t)raw;
    if (t10 < t10_min || t10 > t10_max)
    {
      rc_last = -30;
      continue;
    }

    if ((tunnel_like_range != 0u) && (t10 <= (int16_t)APP_T3_ZERO_SUSPECT10))
    {
      /* Tunnel sensors should never lock onto a stable 0.0C after reboot.
         Treat zero-like probe candidates as invalid so the channel stays in
         reprobe instead of learning a wrong mode. */
      rc_last = -35;
      continue;
    }

    if (t10 <= (int16_t)APP_T3_ZERO_SUSPECT10)
    {
      /* Zero-like reads on tunnel modules after reboot are a known wrong-mode artifact.
         Keep them as a last resort, but let any non-zero candidate win. */
      score += 10000u + (uint32_t)((t10 < 0) ? -t10 : t10);
    }

    if ((preferred_mode < (uint8_t)T3_READ_MODE_COUNT) && (mode == preferred_mode) && (score > 0u))
      score -= 1u;

    if ((found == 0u) || (score < best_score))
    {
      found = 1u;
      best_score = score;
      best_mode = mode;
      best_raw = raw;
    }
  }

  if (found != 0u)
  {
    if (out_raw) *out_raw = best_raw;
    if (out_mode) *out_mode = best_mode;
    return 0;
  }

  return rc_last;
}

static int16_t t3_abs16(int16_t v)
{
  return (v < 0) ? (int16_t)(-v) : v;
}

static void t3_low_pending_clear(uint8_t idx)
{
  if (idx >= 3u) return;
  g_mod.t3_low_pending[idx] = 0u;
  g_mod.t3_low_pending_count[idx] = 0u;
  g_mod.t3_low_pending_ms[idx] = 0u;
  g_mod.t3_low_pending_temp10[idx] = 0;
}

static void t3_step_pending_clear(uint8_t idx)
{
  if (idx >= 3u) return;
  g_mod.t3_step_pending[idx] = 0u;
  g_mod.t3_step_pending_count[idx] = 0u;
  g_mod.t3_step_pending_ms[idx] = 0u;
  g_mod.t3_step_pending_temp10[idx] = 0;
}

static uint8_t t3_cluster_pending_accept(uint8_t idx, int16_t curr10, uint32_t now_ms, int16_t allowed_match10, uint8_t need_count)
{
  int16_t match10;
  uint8_t count;

  if (idx >= 3u) return 0u;
  if (need_count <= 1u)
  {
    t3_step_pending_clear(idx);
    return 1u;
  }

  if (g_mod.t3_step_pending[idx] == 0u)
  {
    g_mod.t3_step_pending[idx] = 1u;
    g_mod.t3_step_pending_count[idx] = 1u;
    g_mod.t3_step_pending_temp10[idx] = curr10;
    g_mod.t3_step_pending_ms[idx] = now_ms;
    return 0u;
  }

  if ((uint32_t)(now_ms - g_mod.t3_step_pending_ms[idx]) > (uint32_t)APP_T3_CENTER_STEP_PENDING_MAX_MS)
  {
    g_mod.t3_step_pending_count[idx] = 1u;
    g_mod.t3_step_pending_temp10[idx] = curr10;
    g_mod.t3_step_pending_ms[idx] = now_ms;
    return 0u;
  }

  match10 = t3_abs16((int16_t)(curr10 - g_mod.t3_step_pending_temp10[idx]));
  if (match10 > allowed_match10)
  {
    g_mod.t3_step_pending_count[idx] = 1u;
    g_mod.t3_step_pending_temp10[idx] = curr10;
    g_mod.t3_step_pending_ms[idx] = now_ms;
    return 0u;
  }

  count = g_mod.t3_step_pending_count[idx];
  if (count < 0xFFu) count++;
  g_mod.t3_step_pending_count[idx] = count;
  g_mod.t3_step_pending_ms[idx] = now_ms;
  if (count >= need_count)
  {
    t3_step_pending_clear(idx);
    return 1u;
  }
  return 0u;
}

static uint8_t t3_is_suspicious_low(uint8_t idx, int16_t prev10, int16_t curr10)
{
  const int16_t low10 = (int16_t)((idx == 0u) ? APP_T3_LOW_SUSPECT10_SPALINY : APP_T3_LOW_SUSPECT10_TUNEL);
  const int16_t drop10 = (int16_t)((idx == 0u) ? APP_T3_LOW_DROP10_SPALINY : APP_T3_LOW_DROP10_TUNEL);
  const int16_t delta10 = t3_abs16((int16_t)(curr10 - prev10));

  if (curr10 > low10) return 0u;
  if (prev10 < (int16_t)(low10 + drop10)) return 0u;
  if (delta10 < drop10) return 0u;
  return 1u;
}

static uint8_t t3_low_pending_match(uint8_t idx, int16_t curr10, uint32_t now_ms)
{
  int16_t diff10;
  uint8_t count;
  uint8_t need;
  if (idx >= 3u) return 0u;
  if (g_mod.t3_low_pending[idx] == 0u) return 0u;
  if ((uint32_t)(now_ms - g_mod.t3_low_pending_ms[idx]) > (uint32_t)APP_T3_LOW_PENDING_MAX_MS)
  {
    t3_low_pending_clear(idx);
    return 0u;
  }
  diff10 = t3_abs16((int16_t)(curr10 - g_mod.t3_low_pending_temp10[idx]));
  if (diff10 > (int16_t)APP_T3_LOW_CONFIRM10)
  {
    g_mod.t3_low_pending_temp10[idx] = curr10;
    g_mod.t3_low_pending_ms[idx] = now_ms;
    g_mod.t3_low_pending_count[idx] = 1u;
    return 0u;
  }
  count = g_mod.t3_low_pending_count[idx];
  if (count < 0xFFu) count++;
  g_mod.t3_low_pending_count[idx] = count;
  g_mod.t3_low_pending_temp10[idx] = curr10;
  g_mod.t3_low_pending_ms[idx] = now_ms;
  need = (uint8_t)((curr10 <= (int16_t)APP_T3_ZERO_SUSPECT10)
                     ? APP_T3_ZERO_CONFIRM_COUNT
                     : APP_T3_LOW_CONFIRM_COUNT);
  return (uint8_t)((count >= need) ? 1u : 0u);
}

static uint8_t t3_step_pending_accept(uint8_t idx, int16_t prev10, int16_t curr10, uint32_t now_ms)
{
  int16_t delta10;
  int16_t match10;
  int16_t confirm10;
  int16_t allowed_match10;
  uint8_t count;
  uint8_t need_count;

  if (idx >= 3u) return 1u;
  if (idx == 0u)
  {
    t3_step_pending_clear(idx);
    return 1u;
  }

  confirm10 = (int16_t)((idx == 1u) ? APP_T3_FRONT_STEP_CONFIRM10 : APP_T3_CENTER_STEP_CONFIRM10);
  allowed_match10 = (int16_t)((idx == 1u) ? APP_T3_FRONT_STEP_MATCH10 : APP_T3_CENTER_STEP_MATCH10);
  need_count = (uint8_t)((idx == 1u) ? APP_T3_FRONT_STEP_CONFIRM_COUNT : APP_T3_CENTER_STEP_CONFIRM_COUNT);

  delta10 = t3_abs16((int16_t)(curr10 - prev10));
  if (delta10 < confirm10)
  {
    t3_step_pending_clear(idx);
    return 1u;
  }

  if (g_mod.t3_step_pending[idx] == 0u)
  {
    return t3_cluster_pending_accept(idx, curr10, now_ms, allowed_match10, need_count);
  }

  match10 = t3_abs16((int16_t)(curr10 - g_mod.t3_step_pending_temp10[idx]));
  (void)match10;
  count = g_mod.t3_step_pending_count[idx];
  (void)count;
  return t3_cluster_pending_accept(idx, curr10, now_ms, allowed_match10, need_count);
}

static uint8_t t3_front_burst_accept(uint8_t addr,
                                     uint8_t mode,
                                     int16_t t10_min,
                                     int16_t t10_max,
                                     int16_t *io_t10,
                                     uint16_t *io_raw)
{
  int16_t vals[1u + (uint8_t)APP_T3_FRONT_BURST_EXTRA_READS];
  uint16_t raws[1u + (uint8_t)APP_T3_FRONT_BURST_EXTRA_READS];
  uint8_t valid = 0u;
  const uint8_t max_reads = (uint8_t)(1u + (uint8_t)APP_T3_FRONT_BURST_EXTRA_READS);
  const int16_t match10 = (int16_t)APP_T3_FRONT_BURST_MATCH10;
  uint8_t found_pair = 0u;
  uint8_t chosen = 0u;
  uint8_t have_ref = 0u;
  int16_t ref10 = 0;
  uint32_t best_score = 0xFFFFFFFFu;

  if (!io_t10 || !io_raw) return 0u;
  if (mode >= (uint8_t)T3_READ_MODE_COUNT) return 0u;

  if ((g_mod.t3_valid[1u] != 0u) && (g_mod.t3_last_ok_ms[1u] != 0u))
  {
    ref10 = g_mod.t3_temp10[1u];
    have_ref = 1u;
  }
  else if ((g_mod.t3_valid[2u] != 0u) && (g_mod.t3_temp10[2u] > (int16_t)APP_T3_ZERO_SUSPECT10))
  {
    ref10 = g_mod.t3_temp10[2u];
    have_ref = 1u;
  }

  vals[0] = *io_t10;
  raws[0] = *io_raw;
  valid = 1u;

  for (uint8_t k = 1u; k < max_reads; k++)
  {
    uint16_t raw_k = 0u;
    const int rc = read_temp10_mode(addr, (uint16_t)APP_T_TEMP10_REG, mode, &raw_k);
    if (rc != 0)
      continue;

    {
      const int16_t t10_k = (int16_t)raw_k;
      if (t10_k < t10_min || t10_k > t10_max)
        continue;
      vals[valid] = t10_k;
      raws[valid] = raw_k;
      valid++;
    }
  }

  if (valid < (uint8_t)APP_T3_FRONT_BURST_VALID_MIN)
    return 0u;

  for (uint8_t i = 0u; i < valid; i++)
  {
    for (uint8_t j = (uint8_t)(i + 1u); j < valid; j++)
    {
      if (t3_abs16((int16_t)(vals[i] - vals[j])) <= match10)
      {
        uint8_t chosen_pair = i;
        uint32_t score;
        if (have_ref != 0u)
        {
          const int16_t di = t3_abs16((int16_t)(vals[i] - ref10));
          const int16_t dj = t3_abs16((int16_t)(vals[j] - ref10));
          if (dj < di) chosen_pair = j;
          score = ((uint32_t)((dj < di) ? dj : di) << 4) +
                  (uint32_t)t3_abs16((int16_t)(vals[i] - vals[j]));
        }
        else
        {
          const int16_t di = t3_abs16((int16_t)(vals[i] - *io_t10));
          const int16_t dj = t3_abs16((int16_t)(vals[j] - *io_t10));
          if (dj < di) chosen_pair = j;
          score = ((uint32_t)((dj < di) ? dj : di) << 4) +
                  (uint32_t)t3_abs16((int16_t)(vals[i] - vals[j]));
        }
        if ((found_pair == 0u) || (score < best_score))
        {
          chosen = chosen_pair;
          best_score = score;
          found_pair = 1u;
        }
      }
    }
  }

  if (found_pair == 0u)
    return 0u;

  *io_t10 = vals[chosen];
  *io_raw = raws[chosen];
  return 1u;
}

static uint8_t t3_center_burst_accept(uint8_t addr,
                                      uint8_t mode,
                                      int16_t t10_min,
                                      int16_t t10_max,
                                      int16_t *io_t10,
                                      uint16_t *io_raw)
{
  int16_t vals[1u + (uint8_t)APP_T3_CENTER_BURST_EXTRA_READS];
  uint16_t raws[1u + (uint8_t)APP_T3_CENTER_BURST_EXTRA_READS];
  uint8_t valid = 0u;
  const uint8_t max_reads = (uint8_t)(1u + (uint8_t)APP_T3_CENTER_BURST_EXTRA_READS);
  const int16_t match10 = (int16_t)APP_T3_CENTER_BURST_MATCH10;
  uint8_t found_pair = 0u;
  uint8_t chosen = 0u;
  uint8_t have_ref = 0u;
  int16_t ref10 = 0;
  uint32_t best_score = 0xFFFFFFFFu;

  if (!io_t10 || !io_raw) return 0u;
  if (mode >= (uint8_t)T3_READ_MODE_COUNT) return 0u;

  if ((g_mod.t3_valid[2u] != 0u) && (g_mod.t3_last_ok_ms[2u] != 0u))
  {
    ref10 = g_mod.t3_temp10[2u];
    have_ref = 1u;
  }
  else if ((g_mod.t3_valid[1u] != 0u) && (g_mod.t3_temp10[1u] > (int16_t)APP_T3_ZERO_SUSPECT10))
  {
    ref10 = g_mod.t3_temp10[1u];
    have_ref = 1u;
  }

  vals[0] = *io_t10;
  raws[0] = *io_raw;
  valid = 1u;

  for (uint8_t k = 1u; k < max_reads; k++)
  {
    uint16_t raw_k = 0u;
    const int rc = read_temp10_mode(addr, (uint16_t)APP_T_TEMP10_REG, mode, &raw_k);
    if (rc != 0)
      continue;

    {
      const int16_t t10_k = (int16_t)raw_k;
      if (t10_k < t10_min || t10_k > t10_max)
        continue;
      if (t10_k <= (int16_t)APP_T3_ZERO_SUSPECT10)
        continue;
      vals[valid] = t10_k;
      raws[valid] = raw_k;
      valid++;
    }
  }

  if (valid < (uint8_t)APP_T3_CENTER_BURST_VALID_MIN)
    return 0u;

  for (uint8_t i = 0u; i < valid; i++)
  {
    for (uint8_t j = (uint8_t)(i + 1u); j < valid; j++)
    {
      if (t3_abs16((int16_t)(vals[i] - vals[j])) <= match10)
      {
        uint8_t chosen_pair = i;
        uint32_t score;
        if (have_ref != 0u)
        {
          const int16_t di = t3_abs16((int16_t)(vals[i] - ref10));
          const int16_t dj = t3_abs16((int16_t)(vals[j] - ref10));
          if (dj < di) chosen_pair = j;
          score = ((uint32_t)((dj < di) ? dj : di) << 4) +
                  (uint32_t)t3_abs16((int16_t)(vals[i] - vals[j]));
        }
        else
        {
          const int16_t di = t3_abs16((int16_t)(vals[i] - *io_t10));
          const int16_t dj = t3_abs16((int16_t)(vals[j] - *io_t10));
          if (dj < di) chosen_pair = j;
          score = ((uint32_t)((dj < di) ? dj : di) << 4) +
                  (uint32_t)t3_abs16((int16_t)(vals[i] - vals[j]));
        }
        if ((found_pair == 0u) || (score < best_score))
        {
          chosen = chosen_pair;
          best_score = score;
          found_pair = 1u;
        }
      }
    }
  }

  if (found_pair == 0u)
    return 0u;

  *io_t10 = vals[chosen];
  *io_raw = raws[chosen];
  return 1u;
}

static int t3_front_probe_stable(uint8_t addr,
                                 uint8_t preferred_mode,
                                 int16_t t10_min,
                                 int16_t t10_max,
                                 uint16_t *out_raw,
                                 int16_t *out_t10,
                                 uint8_t *out_mode)
{
  uint8_t best_mode = (uint8_t)T3_READ_MODE_UNKNOWN;
  uint16_t best_raw = 0u;
  int16_t best_t10 = 0;
  uint32_t best_score = 0xFFFFFFFFu;
  uint8_t found = 0u;
  uint8_t best_zero_like = 0u;
  uint8_t have_ref = 0u;
  int16_t ref10 = 0;

  if ((g_mod.t3_valid[2u] != 0u) &&
      (g_mod.t3_temp10[2u] > (int16_t)APP_T3_ZERO_SUSPECT10) &&
      ((g_mod.t3_valid[1u] == 0u) || (g_mod.t3_last_rc[1u] != 0) || (g_mod.t3_last_ok_ms[1u] == 0u)))
  {
    /* D2 reprobe after a failure must prefer the neighboring tunnel sensor over
       its own stale last-good sample; otherwise a wrong mode can keep re-locking
       to a previous bogus plateau after reboot. */
    ref10 = g_mod.t3_temp10[2u];
    have_ref = 1u;
  }
  else if ((g_mod.t3_valid[1u] != 0u) && (g_mod.t3_last_ok_ms[1u] != 0u))
  {
    ref10 = g_mod.t3_temp10[1u];
    have_ref = 1u;
  }
  else if ((g_mod.t3_valid[2u] != 0u) && (g_mod.t3_temp10[2u] > (int16_t)APP_T3_ZERO_SUSPECT10))
  {
    ref10 = g_mod.t3_temp10[2u];
    have_ref = 1u;
  }

  for (uint8_t pass = 0u; pass < (uint8_t)T3_READ_MODE_COUNT; pass++)
  {
    uint8_t mode = pass;
    uint16_t raw = 0u;
    int16_t t10 = 0;
    int rc;
    uint32_t score = 0u;
    uint8_t zero_like = 0u;

    if (preferred_mode < (uint8_t)T3_READ_MODE_COUNT)
    {
      mode = (pass == 0u) ? preferred_mode
                          : (uint8_t)((preferred_mode + pass) % (uint8_t)T3_READ_MODE_COUNT);
    }

    rc = read_temp10_mode(addr, (uint16_t)APP_T_TEMP10_REG, mode, &raw);
    if (rc != 0)
      continue;

    t10 = (int16_t)raw;
    if (t10 < t10_min || t10 > t10_max)
      continue;

    if (t3_front_burst_accept(addr, mode, t10_min, t10_max, &t10, &raw) == 0u)
    {
      if ((have_ref == 0u) && (t10 > (int16_t)APP_T3_ZERO_SUSPECT10))
      {
        /* Cold boot with no neighbor reference: keep a single non-zero candidate
           as provisional and let the time-domain confirmer validate it over the
           next polls. This avoids D2 getting stuck at NA after power cycle just
           because one 3-read burst did not form a tight pair yet. */
        score += 5000u;
      }
      else
      {
        continue;
      }
    }

    zero_like = (uint8_t)((raw == 0u) || (t10 <= (int16_t)APP_T3_ZERO_SUSPECT10));
    if (have_ref != 0u)
    {
      score += (uint32_t)t3_abs16((int16_t)(t10 - ref10));
    }
    else
    {
      score += (uint32_t)t3_abs16(t10);
    }

    /* Stable 0x0000 from a wrong Modbus mode is a known failure mode for D2 after reboot.
       Score all modes first and strongly de-prioritize zero-like clusters instead of
       accepting the first formally valid candidate. */
    if (zero_like != 0u)
      score += 10000u;
    if ((preferred_mode < (uint8_t)T3_READ_MODE_COUNT) && (mode == preferred_mode) && (score > 0u))
      score -= 1u;

    if ((found == 0u) || (score < best_score))
    {
      found = 1u;
      best_score = score;
      best_mode = mode;
      best_raw = raw;
      best_t10 = t10;
      best_zero_like = zero_like;
    }
  }

  if (found == 0u)
    return -1;

  if ((best_zero_like != 0u) && (have_ref == 0u))
  {
    return -35;
  }

  if ((best_zero_like != 0u) && (have_ref != 0u))
  {
    const int16_t ref_diff10 = t3_abs16((int16_t)(best_t10 - ref10));
    if (ref_diff10 > (int16_t)APP_T3_LOW_DROP10_TUNEL)
      return -35;
  }

  if (out_raw) *out_raw = best_raw;
  if (out_t10) *out_t10 = best_t10;
  if (out_mode) *out_mode = best_mode;
  return 0;
}

static int t3_center_probe_stable(uint8_t addr,
                                  uint8_t preferred_mode,
                                  int16_t t10_min,
                                  int16_t t10_max,
                                  uint16_t *out_raw,
                                  int16_t *out_t10,
                                  uint8_t *out_mode)
{
  uint8_t best_mode = (uint8_t)T3_READ_MODE_UNKNOWN;
  uint16_t best_raw = 0u;
  int16_t best_t10 = 0;
  uint32_t best_score = 0xFFFFFFFFu;
  uint8_t found = 0u;
  uint8_t have_ref = 0u;
  int16_t ref10 = 0;

  if ((g_mod.t3_valid[2u] != 0u) && (g_mod.t3_last_ok_ms[2u] != 0u))
  {
    ref10 = g_mod.t3_temp10[2u];
    have_ref = 1u;
  }
  else if ((g_mod.t3_valid[1u] != 0u) && (g_mod.t3_temp10[1u] > (int16_t)APP_T3_ZERO_SUSPECT10))
  {
    ref10 = g_mod.t3_temp10[1u];
    have_ref = 1u;
  }

  for (uint8_t pass = 0u; pass < (uint8_t)T3_READ_MODE_COUNT; pass++)
  {
    uint8_t mode = pass;
    int16_t vals[1u + (uint8_t)APP_T3_CENTER_BURST_EXTRA_READS];
    uint16_t raws[1u + (uint8_t)APP_T3_CENTER_BURST_EXTRA_READS];
    uint8_t valid = 0u;
    uint8_t found_pair = 0u;
    uint8_t chosen = 0u;
    uint32_t score = 0u;
    uint32_t best_pair_score = 0xFFFFFFFFu;

    if (preferred_mode < (uint8_t)T3_READ_MODE_COUNT)
    {
      mode = (pass == 0u) ? preferred_mode
                          : (uint8_t)((preferred_mode + pass) % (uint8_t)T3_READ_MODE_COUNT);
    }

    for (uint8_t k = 0u; k < (uint8_t)(1u + (uint8_t)APP_T3_CENTER_BURST_EXTRA_READS); k++)
    {
      uint16_t raw = 0u;
      int16_t t10 = 0;
      if (read_temp10_mode(addr, (uint16_t)APP_T_TEMP10_REG, mode, &raw) != 0)
        continue;
      t10 = (int16_t)raw;
      if (t10 < t10_min || t10 > t10_max)
        continue;
      if (t10 <= (int16_t)APP_T3_ZERO_SUSPECT10)
        continue;
      vals[valid] = t10;
      raws[valid] = raw;
      valid++;
    }

    if (valid < (uint8_t)APP_T3_CENTER_BURST_VALID_MIN)
      continue;

    for (uint8_t i = 0u; i < valid; i++)
    {
      for (uint8_t j = (uint8_t)(i + 1u); j < valid; j++)
      {
        if (t3_abs16((int16_t)(vals[i] - vals[j])) <= (int16_t)APP_T3_CENTER_BURST_MATCH10)
        {
          uint8_t chosen_pair = i;
          uint32_t pair_score;
          if (have_ref != 0u)
          {
            const int16_t di = t3_abs16((int16_t)(vals[i] - ref10));
            const int16_t dj = t3_abs16((int16_t)(vals[j] - ref10));
            if (dj < di) chosen_pair = j;
            pair_score = ((uint32_t)((dj < di) ? dj : di) << 4) +
                         (uint32_t)t3_abs16((int16_t)(vals[i] - vals[j]));
          }
          else
          {
            const int16_t di = t3_abs16(vals[i]);
            const int16_t dj = t3_abs16(vals[j]);
            if (dj < di) chosen_pair = j;
            pair_score = ((uint32_t)((dj < di) ? dj : di) << 4) +
                         (uint32_t)t3_abs16((int16_t)(vals[i] - vals[j]));
          }
          if ((found_pair == 0u) || (pair_score < best_pair_score))
          {
            chosen = chosen_pair;
            best_pair_score = pair_score;
            found_pair = 1u;
          }
        }
      }
    }

    if (found_pair == 0u)
      continue;

    if (have_ref != 0u)
      score += (uint32_t)t3_abs16((int16_t)(vals[chosen] - ref10));
    else
      score += (uint32_t)t3_abs16(vals[chosen]);

    if ((preferred_mode < (uint8_t)T3_READ_MODE_COUNT) && (mode == preferred_mode) && (score > 0u))
      score -= 1u;

    if ((found == 0u) || (score < best_score))
    {
      found = 1u;
      best_score = score;
      best_mode = mode;
      best_raw = raws[chosen];
      best_t10 = vals[chosen];
    }
  }

  if (found == 0u)
    return -1;

  if (out_raw) *out_raw = best_raw;
  if (out_t10) *out_t10 = best_t10;
  if (out_mode) *out_mode = best_mode;
  return 0;
}
#endif

#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
typedef struct
{
  uint16_t hum10;
  int16_t  temp10;
  uint8_t  fmt;
} th_decoded_t;

static uint8_t th_primary_fc(void)
{
  return ((uint8_t)APP_TH_PRIMARY_FC == 4u) ? 4u : 3u;
}

static uint8_t th_forced_fmt(uint8_t idx_0to1)
{
  const uint8_t fmt = (idx_0to1 == 0u) ? (uint8_t)APP_TH_FORCE_FMT1 : (uint8_t)APP_TH_FORCE_FMT2;
  return (fmt <= 3u) ? fmt : 0xFFu;
}

#ifndef APP_TH_TRY_ALT_BAUDS
#define APP_TH_TRY_ALT_BAUDS (1u)
#endif

#ifndef APP_TH_STRICT_9600N81
#define APP_TH_STRICT_9600N81 (0u)
#endif

#ifndef APP_TH_TRY_ADDR_OFFSET128
#define APP_TH_TRY_ADDR_OFFSET128 (1u)
#endif

#ifndef APP_TH_MB_RX_TIMEOUT_MS
#define APP_TH_MB_RX_TIMEOUT_MS (120u)
#endif

typedef struct
{
  uint32_t baud;
  uint32_t word_len;
  uint32_t stop_bits;
  uint32_t parity;
} th_uart_profile_t;

static const th_uart_profile_t g_th_uart_profiles[] = {
  {  9600u, UART_WORDLENGTH_8B, UART_STOPBITS_1, UART_PARITY_NONE },
  {  9600u, UART_WORDLENGTH_8B, UART_STOPBITS_2, UART_PARITY_NONE },
#if !defined(APP_TH_STRICT_9600N81) || !(APP_TH_STRICT_9600N81)
  {  9600u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_EVEN },
  {  9600u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_ODD  },
#if defined(APP_TH_TRY_ALT_BAUDS) && (APP_TH_TRY_ALT_BAUDS)
  {  4800u, UART_WORDLENGTH_8B, UART_STOPBITS_1, UART_PARITY_NONE },
  {  4800u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_EVEN },
  {  4800u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_ODD  },
  { 19200u, UART_WORDLENGTH_8B, UART_STOPBITS_1, UART_PARITY_NONE },
  { 19200u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_EVEN },
  { 19200u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_ODD  },
  {  2400u, UART_WORDLENGTH_8B, UART_STOPBITS_1, UART_PARITY_NONE },
  {  2400u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_EVEN },
  {  2400u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_ODD  },
  { 38400u, UART_WORDLENGTH_8B, UART_STOPBITS_1, UART_PARITY_NONE },
  { 38400u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_EVEN },
  { 38400u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_ODD  },
#endif
#endif
};

enum
{
  TH_UART_MODE_DEFAULT = 0u,
  TH_UART_MODE_CNT = (uint8_t)(sizeof(g_th_uart_profiles) / sizeof(g_th_uart_profiles[0]))
};

/* Per-sensor learned UART profile for TH devices. 0xFF = unknown (probe modes). */

static int th_uart_apply_mode(uint8_t mode)
{
  if (mode >= TH_UART_MODE_CNT) return -1;

  const th_uart_profile_t *p = &g_th_uart_profiles[mode];

  if ((huart4.Init.BaudRate == p->baud) &&
      (huart4.Init.WordLength == p->word_len) &&
      (huart4.Init.StopBits == p->stop_bits) &&
      (huart4.Init.Parity == p->parity))
  {
    return 0;
  }

  huart4.Init.BaudRate = p->baud;
  huart4.Init.WordLength = p->word_len;
  huart4.Init.StopBits = p->stop_bits;
  huart4.Init.Parity = p->parity;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  huart4.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart4.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart4.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

  (void)HAL_UART_DeInit(&huart4);
  if (HAL_UART_Init(&huart4) != HAL_OK) return -1;
  if (HAL_UARTEx_SetTxFifoThreshold(&huart4, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK) return -1;
  if (HAL_UARTEx_SetRxFifoThreshold(&huart4, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK) return -1;
  if (HAL_UARTEx_DisableFifoMode(&huart4) != HAL_OK) return -1;
  return 0;
}

#if !defined(APP_TH_SPLIT_REG_READS) || !(APP_TH_SPLIT_REG_READS)
static int th_read_buf_fc(uint8_t addr, uint8_t fc, uint16_t start_reg, uint16_t qty, uint16_t *out_regs)
{
  if (fc == 4u) return modbus_rtu_read_input_buf(&g_mod.mb, addr, start_reg, qty, out_regs, qty);
  return modbus_rtu_read_holding_buf(&g_mod.mb, addr, start_reg, qty, out_regs, qty);
}
#endif

static int th_read_u16_fc(uint8_t addr, uint8_t fc, uint16_t reg, uint16_t *out_val)
{
  if (!out_val) return -1;
  if (fc == 4u) return modbus_rtu_read_input_u16(&g_mod.mb, addr, reg, out_val);
  return modbus_rtu_read_holding_u16(&g_mod.mb, addr, reg, out_val);
}

static int th_read_u16_fc_try(uint8_t addr, uint8_t fc, uint16_t reg, uint16_t *out_val)
{
  int rc = th_read_u16_fc(addr, fc, reg, out_val);
  if (rc == 0) return 0;

#if defined(APP_TH_TRY_REG_MINUS1_FALLBACK) && (APP_TH_TRY_REG_MINUS1_FALLBACK)
  if (reg > 0u)
  {
    rc = th_read_u16_fc(addr, fc, (uint16_t)(reg - 1u), out_val);
    if (rc == 0) return 0;
  }
#endif

#if defined(APP_TH_TRY_REG_PLUS1_FALLBACK) && (APP_TH_TRY_REG_PLUS1_FALLBACK)
  if (reg < 0xFFFFu)
  {
    rc = th_read_u16_fc(addr, fc, (uint16_t)(reg + 1u), out_val);
    if (rc == 0) return 0;
  }
#endif

  return rc;
}

static int th_read_pair_fc_shift(uint8_t addr, uint8_t fc, int32_t reg_hum, int32_t reg_temp,
                                 uint16_t *out_hum, uint16_t *out_temp)
{
  if (!out_hum || !out_temp) return -1;
  if (reg_hum < 0 || reg_hum > 0xFFFF) return -1;
  if (reg_temp < 0 || reg_temp > 0xFFFF) return -1;

  const uint16_t r_h = (uint16_t)reg_hum;
  const uint16_t r_t = (uint16_t)reg_temp;

#if defined(APP_TH_SPLIT_REG_READS) && (APP_TH_SPLIT_REG_READS)
  int rc = th_read_u16_fc(addr, fc, r_h, out_hum);
  if (rc != 0) return rc;
  return th_read_u16_fc(addr, fc, r_t, out_temp);
#else
  const uint16_t start = (r_h < r_t) ? r_h : r_t;
  const uint16_t end = (r_h > r_t) ? r_h : r_t;
  const uint16_t qty = (uint16_t)(end - start + 1u);

  /* TH map should be compact (HUM/TEMP next to each other). */
  if (qty == 0u || qty > 4u) return -1;

  uint16_t regs[4] = { 0u, 0u, 0u, 0u };
  const int rc = th_read_buf_fc(addr, fc, start, qty, regs);
  if (rc != 0) return rc;

  *out_hum  = regs[(uint16_t)(r_h - start)];
  *out_temp = regs[(uint16_t)(r_t - start)];
  return 0;
#endif
}

static int th_read_pair_fc_try(uint8_t addr, uint8_t fc, uint16_t reg_hum, uint16_t reg_temp,
                               uint16_t *out_hum, uint16_t *out_temp)
{
  int rc = th_read_pair_fc_shift(addr, fc, (int32_t)reg_hum, (int32_t)reg_temp, out_hum, out_temp);
  if (rc == 0) return 0;

#if defined(APP_TH_TRY_REG_MINUS1_FALLBACK) && (APP_TH_TRY_REG_MINUS1_FALLBACK)
  rc = th_read_pair_fc_shift(addr, fc, (int32_t)reg_hum - 1, (int32_t)reg_temp - 1, out_hum, out_temp);
  if (rc == 0) return 0;
#endif

#if defined(APP_TH_TRY_REG_PLUS1_FALLBACK) && (APP_TH_TRY_REG_PLUS1_FALLBACK)
  rc = th_read_pair_fc_shift(addr, fc, (int32_t)reg_hum + 1, (int32_t)reg_temp + 1, out_hum, out_temp);
  if (rc == 0) return 0;
#endif

  return rc;
}

#define TH_RC_PARTIAL_WAIT (-31)

static int th_read_pair_try_mode(uint8_t idx_0to1, uint8_t addr, uint16_t *out_reg0, uint16_t *out_reg1)
{
  const uint16_t reg_hum  = (uint16_t)APP_TH_REG_HUM;
  const uint16_t reg_temp = (uint16_t)APP_TH_REG_TEMP;
  const uint8_t primary = th_primary_fc();
  uint8_t reg_sel = 0u;
  uint8_t other_sel = 0u;
  uint16_t reg_addr = reg_hum;
  uint16_t raw = 0u;
  int rc = -1;

  if (th_slot_interleave_regs(idx_0to1) != 0u)
  {
    const uint32_t now_ms = HAL_GetTick();
    const uint32_t max_age_ms = th_slot_interleave_max_age_ms(idx_0to1);

    reg_sel = (uint8_t)(g_th_reg_phase[idx_0to1] & 1u);
    other_sel = (uint8_t)(reg_sel ^ 1u);
    reg_addr = (reg_sel == 0u) ? reg_hum : reg_temp;

    rc = th_read_u16_fc_try(addr, primary, reg_addr, &raw);
#if defined(APP_TH_TRY_FC04_FALLBACK) && (APP_TH_TRY_FC04_FALLBACK)
    if (rc != 0)
    {
      const uint8_t fallback = (primary == 4u) ? 3u : 4u;
      rc = th_read_u16_fc_try(addr, fallback, reg_addr, &raw);
    }
#endif
    g_th_reg_phase[idx_0to1] = (uint8_t)(other_sel & 1u);
    if (rc != 0) return rc;

    g_mod.th_last_raw[idx_0to1][reg_sel] = raw;
    g_th_raw_mask[idx_0to1] |= (uint8_t)(1u << reg_sel);
    g_th_raw_ms[idx_0to1][reg_sel] = now_ms;

    if ((g_th_raw_mask[idx_0to1] & 0x03u) != 0x03u) return TH_RC_PARTIAL_WAIT;
    if ((uint32_t)(now_ms - g_th_raw_ms[idx_0to1][other_sel]) > max_age_ms) return TH_RC_PARTIAL_WAIT;

    *out_reg0 = g_mod.th_last_raw[idx_0to1][0];
    *out_reg1 = g_mod.th_last_raw[idx_0to1][1];
    return 0;
  }

  rc = th_read_pair_fc_try(addr, primary, reg_hum, reg_temp, out_reg0, out_reg1);
  if (rc == 0) return 0;

#if defined(APP_TH_TRY_FC04_FALLBACK) && (APP_TH_TRY_FC04_FALLBACK)
  {
    const uint8_t fallback = (primary == 4u) ? 3u : 4u;
    rc = th_read_pair_fc_try(addr, fallback, reg_hum, reg_temp, out_reg0, out_reg1);
  }
#endif

  return rc;
}

static int th_read_pair_try(uint8_t idx_0to1, uint8_t addr, uint16_t *out_reg0, uint16_t *out_reg1)
{
  uint16_t r0 = 0u;
  uint16_t r1 = 0u;
  const uint32_t saved_rx_to = g_mod.mb.rx_timeout_ms;
  const uint32_t saved_gap_ms = g_mod.mb.gap_ms;
  int rc = -1;
  uint8_t first = TH_UART_MODE_DEFAULT;
  uint8_t learned = 0xFFu;
  if (idx_0to1 < 2u) learned = g_th_uart_mode[idx_0to1];
  if (learned < TH_UART_MODE_CNT) first = learned;

  if ((uint32_t)APP_TH_MB_RX_TIMEOUT_MS > 0u)
  {
    g_mod.mb.rx_timeout_ms = (uint32_t)APP_TH_MB_RX_TIMEOUT_MS;
  }
  if ((uint32_t)APP_TH_MB_GAP_MS > g_mod.mb.gap_ms)
  {
    g_mod.mb.gap_ms = (uint32_t)APP_TH_MB_GAP_MS;
  }

  for (uint8_t pass = 0u; pass < TH_UART_MODE_CNT; pass++)
  {
    const uint8_t mode = (uint8_t)((first + pass) % TH_UART_MODE_CNT);
    if (th_uart_apply_mode(mode) != 0) continue;
    if ((uint32_t)APP_TH_UART_SETTLE_MS > 0u)
    {
      delay_watchdog_ms((uint32_t)APP_TH_UART_SETTLE_MS);
    }

    rc = th_read_pair_try_mode(idx_0to1, addr, &r0, &r1);
    if (rc == 0)
    {
      *out_reg0 = r0;
      *out_reg1 = r1;
      if (idx_0to1 < 2u) g_th_uart_mode[idx_0to1] = mode;
      g_mod.mb.rx_timeout_ms = saved_rx_to;
      g_mod.mb.gap_ms = saved_gap_ms;
      (void)th_uart_apply_mode(TH_UART_MODE_DEFAULT);
      return 0;
    }
    if (rc == TH_RC_PARTIAL_WAIT)
    {
      if (idx_0to1 < 2u) g_th_uart_mode[idx_0to1] = mode;
      g_mod.mb.rx_timeout_ms = saved_rx_to;
      g_mod.mb.gap_ms = saved_gap_ms;
      (void)th_uart_apply_mode(TH_UART_MODE_DEFAULT);
      return rc;
    }
  }

  g_mod.mb.rx_timeout_ms = saved_rx_to;
  g_mod.mb.gap_ms = saved_gap_ms;
  (void)th_uart_apply_mode(TH_UART_MODE_DEFAULT);
  return rc;
}

static uint8_t th_is_plausible(uint16_t hum10, int16_t temp10)
{
  return (uint8_t)((hum10 <= 1000u) && (temp10 >= -500) && (temp10 <= 1500));
}

static uint32_t th_abs_i32(int32_t v)
{
  return (uint32_t)((v < 0) ? -v : v);
}

static int th_decode_pick(uint8_t idx_0to1, uint16_t raw0, uint16_t raw1, th_decoded_t *out_dec)
{
  struct th_cand
  {
    uint16_t hum10;
    int16_t  temp10;
  };

  const struct th_cand cands[4] = {
    { raw0,                 (int16_t)raw1               },
    { u16_bswap(raw0),      (int16_t)u16_bswap(raw1)    },
    { raw1,                 (int16_t)raw0               },
    { u16_bswap(raw1),      (int16_t)u16_bswap(raw0)    },
  };

  uint8_t valid[4] = { 0u, 0u, 0u, 0u };
  uint8_t any_valid = 0u;
  for (uint8_t k = 0u; k < 4u; k++)
  {
    if (th_is_plausible(cands[k].hum10, cands[k].temp10))
    {
      valid[k] = 1u;
      any_valid = 1u;
    }
  }
  if (!any_valid) return -30;

  uint8_t chosen = 0xFFu;
  const uint8_t forced = th_forced_fmt(idx_0to1);
  if (forced <= 3u && valid[forced])
  {
    chosen = forced;
  }
  else if (g_mod.th_last_fmt[idx_0to1] <= 3u && valid[g_mod.th_last_fmt[idx_0to1]])
  {
    chosen = g_mod.th_last_fmt[idx_0to1];
  }
  else
  {
    const uint8_t have_prev = (g_mod.th_last_ok_ms[idx_0to1] != 0u) ? 1u : 0u;
    uint32_t best_score = 0xFFFFFFFFu;
    for (uint8_t k = 0u; k < 4u; k++)
    {
      if (!valid[k]) continue;

      uint32_t score = 0u;
      if (have_prev)
      {
        score = th_abs_i32((int32_t)cands[k].hum10 - (int32_t)g_mod.th_hum10[idx_0to1]) +
                th_abs_i32((int32_t)cands[k].temp10 - (int32_t)g_mod.th_temp10[idx_0to1]);
      }
      else
      {
        score = (uint32_t)k;
      }

      if (score < best_score)
      {
        best_score = score;
        chosen = k;
      }
    }
  }

  if (chosen > 3u) return -30;

  out_dec->hum10 = cands[chosen].hum10;
  out_dec->temp10 = cands[chosen].temp10;
  out_dec->fmt = chosen;
  return 0;
}
#endif


void modules_init(void)
{
  const uint32_t now_ms = HAL_GetTick();
  const app_diag_t *diag = app_diag_get();
  memset(&g_mod, 0, sizeof(g_mod));
  g_mod.vfd_last_rc = -999;
  memset(g_link_q, 0, sizeof(g_link_q));
  memset(g_ev_ring, 0, sizeof(g_ev_ring));
  g_ev_head = 0u;
  g_ev_count = 0u;
  g_ev_dropped = 0u;
  runtime_cfg_defaults();

  g_reset_flags = read_reset_flags_once();
  __HAL_RCC_CLEAR_RESET_FLAGS();
  event_push_ts(now_ms,
                MOD_EV_RESET_CAUSE,
                (int16_t)(g_reset_flags & 0x7FFFu),
                (int16_t)((diag != NULL) ? ((diag->boot_count > 32767u) ? 32767u : diag->boot_count) : 0u));
  modbus_rtu_init(&g_mod.mb, &huart4,
                  (uint32_t)APP_MB_TX_TIMEOUT_MS,
                  (uint32_t)APP_MB_RX_TIMEOUT_MS,
                  (uint32_t)APP_MB_GAP_MS);

#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
  for (uint32_t i = 0; i < 3u; i++)
  {
    g_mod.t3_valid[i] = 0u;
    g_mod.t3_last_rc[i] = -3;
    g_mod.t3_last_ok_ms[i] = 0u;
    g_mod.t3_next_poll_ms[i] = now_ms + (uint32_t)APP_T3_BOOT_QUIET_MS;
    g_mod.t3_read_mode[i] = (uint8_t)T3_READ_MODE_UNKNOWN;
    g_mod.t3_last_raw[i] = 0u;
    g_mod.t3_jump_reject_count[i] = 0u;
    g_mod.t3_low_reject_count[i] = 0u;
    g_mod.t3_step_pending_temp10[i] = 0;
    g_mod.t3_step_pending_ms[i] = 0u;
    g_mod.t3_step_pending[i] = 0u;
    g_mod.t3_step_pending_count[i] = 0u;
    g_mod.t3_low_pending_temp10[i] = 0;
    g_mod.t3_low_pending_ms[i] = 0u;
    g_mod.t3_low_pending[i] = 0u;
    g_mod.t3_low_pending_count[i] = 0u;
    g_mod.t3_mb_last_tx_ms[i] = 0u;
    g_mod.t3_mb_last_rx_ms[i] = 0u;
    g_mod.t3_mb_last_isr[i] = 0u;
    g_mod.t3_mb_last_rc[i] = -3;
    g_mod.t3_mb_tx_cnt[i] = 0u;
    g_mod.t3_mb_rx_cnt[i] = 0u;
    g_mod.t3_mb_ok_cnt[i] = 0u;
    g_mod.t3_mb_short_cnt[i] = 0u;
    g_mod.t3_mb_crc_cnt[i] = 0u;
    g_mod.t3_mb_exc_cnt[i] = 0u;
  }
#endif

#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
  for (uint32_t i = 0; i < 2u; i++)
  {
    g_mod.th_last_rc[i] = -3;
    g_mod.th_valid[i] = 0u;
    g_mod.th_last_fmt[i] = 0xFFu;
    g_th_reg_phase[i] = (uint8_t)((i == 1u) ? 1u : 0u);
    g_th_raw_mask[i] = 0u;
    g_th_raw_ms[i][0] = 0u;
    g_th_raw_ms[i][1] = 0u;
    g_mod.th_next_poll_ms[i] = now_ms + (uint32_t)APP_TH_BOOT_QUIET_MS;
  }
#endif

#if defined(APP_FLAME_MB_ENABLE) && (APP_FLAME_MB_ENABLE)
  g_mod.flame_valid = 0u;
  g_mod.flame_state = 0u;
  g_mod.flame_raw_digital = 0u;
  g_mod.flame_event_known = 0u;
  g_mod.flame_event_state = 0u;
  g_mod.flame_analog = 0u;
  g_mod.flame_uptime_s = 0u;
  g_mod.flame_last_rc = -3;
  g_mod.flame_last_ok_ms = 0u;
  g_mod.flame_next_poll_ms = now_ms + (uint32_t)APP_IO_POLL_MS;
  g_mod.flame_hold_until_ms = 0u;
  g_mod.flame_on_seq = 0u;
  for (uint8_t i = 0u; i < 4u; i++) g_mod.flame_last_regs[i] = 0u;
#endif

#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
  ds18b20_rs485_init(&g_mod.ds18, &g_mod.mb, (uint8_t)APP_DS18_ADDR,
                     (uint8_t)APP_DS18_MAIN_CH, (uint32_t)APP_DS18_POLL_MS);
  ds18b20_rs485_request(&g_mod.ds18); /* driver enforces boot quiet/settle before first read */
#endif

#if defined(APP_IO2_ENABLE) && (APP_IO2_ENABLE)
  relay8_di8_init(&g_mod.io1, &g_mod.mb, (uint8_t)APP_IO1_ADDR,
                  (uint16_t)APP_IO_COIL_BASE, (uint16_t)APP_IO_DI_BASE, (uint32_t)APP_IO_POLL_MS);
  relay8_di8_init(&g_mod.io2, &g_mod.mb, (uint8_t)APP_IO2_ADDR,
                  (uint16_t)APP_IO_COIL_BASE, (uint16_t)APP_IO_DI_BASE, (uint32_t)APP_IO_POLL_MS);
#endif

  /* Boiler control: defaults + safe OFF outputs on boot */
  modules_boiler_init(HAL_GetTick());
  relay_map_selftest();

  /* Start watchdog after init (will reset if main loop stalls) */
  iwdg1_start_once();
  iwdg1_kick();

}

void modules_task(uint32_t now_ms)
{
  static uint8_t io_rr = 0u;
  static uint8_t t3_rr = 0u;
  static uint8_t th_rr = 0u;
  const uint32_t budget_t0_ms = HAL_GetTick();
  const uint8_t rs485_bg_ok = rs485_bg_poll_enabled(now_ms);
#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
  const uint8_t th_due_now = th_due_slot(now_ms);
#else
  const uint8_t th_due_now = 0xFFu;
#endif

  /* Watchdog: if we ever stall, IWDG will reset the MCU */
  iwdg1_kick();

#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
  /* Thermocouples first: keep D1..D3 responsive even when other Modbus nodes timeout. */
  if ((rs485_bg_ok != 0u) && (th_due_now == 0xFFu) && (modbus_budget_ok(budget_t0_ms) != 0u))
  {
    const uint8_t addrs[3] = { (uint8_t)APP_T3_ADDR1, (uint8_t)APP_T3_ADDR2, (uint8_t)APP_T3_ADDR3 };
    const uint32_t tries = (uint32_t)APP_T3_RETRY_COUNT + 1u;
    uint8_t i = 0xFFu;
    uint8_t used_mode = (uint8_t)T3_READ_MODE_UNKNOWN;
    uint8_t preferred_mode = (uint8_t)T3_READ_MODE_UNKNOWN;
    uint8_t need_probe = 0u;
    int16_t t10_min = 0;
    int16_t t10_max = 0;
    uint16_t raw = 0;
    int rc = -3;

    /* Pick first due channel in round-robin order (per-channel schedule). */
    for (uint8_t probe = 0u; probe < 3u; probe++)
    {
      const uint8_t idx = (uint8_t)((t3_rr + probe) % 3u);
      if ((int32_t)(now_ms - g_mod.t3_next_poll_ms[idx]) >= 0)
      {
        i = idx;
        break;
      }
    }
    if (i != 0xFFu)
    {
      t10_min = (int16_t)APP_T3_MIN10;
      t10_max = (int16_t)((i == 0u) ? APP_T3_MAX10_SPALINY : APP_T3_MAX10_TUNEL);
      preferred_mode = g_mod.t3_read_mode[i];
      need_probe =
        (uint8_t)((preferred_mode >= (uint8_t)T3_READ_MODE_COUNT) ||
                  (g_t3_fail_streak[i] >= (uint8_t)APP_T3_REPROBE_FAILS) ||
                  (g_mod.t3_last_ok_ms[i] == 0u));
      for (uint32_t t = 0u; t < tries; t++)
      {
        if (need_probe != 0u)
        {
          rc = read_temp10_probe_valid(addrs[i], (uint16_t)APP_T_TEMP10_REG, preferred_mode,
                                       t10_min, t10_max, &raw, &used_mode);
        }
        else
        {
          used_mode = preferred_mode;
          rc = read_temp10_mode(addrs[i], (uint16_t)APP_T_TEMP10_REG, preferred_mode, &raw);
        }
        if (rc == 0) break;
        app_watchdog_kick();
      }
    }

    if (i != 0xFFu)
    {
      if (rc == 0)
      {
        int16_t t10 = (int16_t)raw; /* temperature * 10 */
        g_mod.t3_last_raw[i] = raw;
        if (t10 >= t10_min && t10 <= t10_max)
        {
          t3_step_pending_clear(i);
          t3_low_pending_clear(i);
          g_mod.t3_temp10[i] = t10;
          g_mod.t3_valid[i]  = 1u;
          g_mod.t3_last_rc[i] = 0;
          g_mod.t3_last_ok_ms[i] = now_ms;
          if (used_mode < (uint8_t)T3_READ_MODE_COUNT)
            g_mod.t3_read_mode[i] = used_mode;
        }
        else
        {
          g_mod.t3_last_rc[i] = -30;
        }
        t3_commit_done:;
      }
      else
      {
        g_mod.t3_last_rc[i] = rc;
      }

      if (g_mod.t3_last_rc[i] != 0)
      {
        if (g_mod.t3_last_rc[i] != -33 && g_mod.t3_last_rc[i] != -35)
        {
          t3_step_pending_clear(i);
        }
        uint32_t stale_ms = (uint32_t)APP_T3_STALE_MS;
        if (g_mod.t3_last_rc[i] == -30 || g_mod.t3_last_rc[i] == -31 || g_mod.t3_last_rc[i] == -32 || g_mod.t3_last_rc[i] == -33 || g_mod.t3_last_rc[i] == -34 || g_mod.t3_last_rc[i] == -35)
        {
          /* Short-range / confirm / low glitches are frequent on long thermocouple lines.
             Keep last good sample longer to avoid UI flicker on transient bad reads. */
          if ((uint32_t)APP_T3_RANGE_GLITCH_STALE_MS > stale_ms)
            stale_ms = (uint32_t)APP_T3_RANGE_GLITCH_STALE_MS;
        }
        if ((stale_ms > 0u) &&
            (g_mod.t3_last_ok_ms[i] != 0u) &&
            ((uint32_t)(now_ms - g_mod.t3_last_ok_ms[i]) <= stale_ms))
        {
          g_mod.t3_valid[i] = 1u;
        }
        else
        {
          g_mod.t3_valid[i] = 0u;
        }
      }

      t3_rr = (uint8_t)((t3_rr + 1u) % 3u);
      {
        uint32_t base_step_ms = ((uint32_t)APP_T3_POLL_MS / 3u);
        uint32_t step_ms;
        if (base_step_ms < 80u) base_step_ms = 80u;
        step_ms = base_step_ms;
        if (g_mod.t3_last_rc[i] == 0)
        {
          g_t3_fail_streak[i] = 0u;
        }
      else
      {
        if (g_mod.t3_last_rc[i] == -30 || g_mod.t3_last_rc[i] == -31 || g_mod.t3_last_rc[i] == -32 || g_mod.t3_last_rc[i] == -33 || g_mod.t3_last_rc[i] == -34 || g_mod.t3_last_rc[i] == -35)
        {
          /* Soft-fail (range/confirm/low-glitch): keep fast retry cadence, but still
             accumulate enough streak to force a full reprobe. Otherwise D2/D3 can stay
             stuck on a bad learned mode forever after reboot. */
          if (g_t3_fail_streak[i] < (uint8_t)APP_T3_REPROBE_FAILS) g_t3_fail_streak[i]++;
          g_mod.t3_next_poll_ms[i] = now_ms + base_step_ms;
          goto t3_schedule_done;
        }
          uint32_t since_ok_ms = 0xFFFFFFFFu;
          if (g_mod.t3_last_ok_ms[i] != 0u)
            since_ok_ms = (uint32_t)(now_ms - g_mod.t3_last_ok_ms[i]);

          if (((uint32_t)APP_T3_RECENT_OK_GRACE_MS > 0u) &&
              (since_ok_ms <= (uint32_t)APP_T3_RECENT_OK_GRACE_MS))
          {
            /* Recently healthy channel: retry quickly to avoid UI flapping on short glitches. */
            if (g_t3_fail_streak[i] < 1u) g_t3_fail_streak[i] = 1u;
            step_ms = base_step_ms;
          }
          else
          {
            uint8_t s = g_t3_fail_streak[i];
            if (s < 7u) s++;
            g_t3_fail_streak[i] = s;
            {
              uint8_t sh = s;
              if (sh > (uint8_t)APP_T3_FAILSHIFT_MAX) sh = (uint8_t)APP_T3_FAILSHIFT_MAX;
              step_ms <<= sh;
            }
            if (step_ms > (uint32_t)APP_T3_OFFLINE_BACKOFF_MAX_MS)
              step_ms = (uint32_t)APP_T3_OFFLINE_BACKOFF_MAX_MS;
          }
        }
        g_mod.t3_next_poll_ms[i] = now_ms + step_ms;
        t3_schedule_done:;
      }
    }
  }
#endif

#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
  /* DS18 after thermocouples (shared Modbus budget). */
  if ((rs485_bg_ok != 0u) && (th_due_now == 0xFFu) && (modbus_budget_ok(budget_t0_ms) != 0u))
  {
    ds18b20_rs485_task(&g_mod.ds18, now_ms);
  }
#endif

#if defined(APP_IO2_ENABLE) && (APP_IO2_ENABLE)
  /* IO modules (relay + DI) */
  if ((rs485_bg_ok != 0u) && (th_due_now == 0xFFu) && (modbus_budget_ok(budget_t0_ms) != 0u))
  {
    if (io_rr == 0u) relay8_di8_task(&g_mod.io1, now_ms);
    else             relay8_di8_task(&g_mod.io2, now_ms);
    io_rr ^= 1u;
  }

  const uint16_t r1 = (uint16_t)relay8_di8_get_relays(&g_mod.io1) & 0x00FFu;
  const uint16_t r2 = (uint16_t)relay8_di8_get_relays(&g_mod.io2) & 0x00FFu;
  const uint16_t d1 = (uint16_t)relay8_di8_get_inputs(&g_mod.io1) & 0x00FFu;
  const uint16_t d2 = (uint16_t)relay8_di8_get_inputs(&g_mod.io2) & 0x00FFu;

  g_mod.rel16 = (uint16_t)(r1 | (uint16_t)(r2 << 8));
  g_mod.di16  = (uint16_t)(d1 | (uint16_t)(d2 << 8));
#endif

#if defined(APP_FLAME_MB_ENABLE) && (APP_FLAME_MB_ENABLE)
  if ((rs485_bg_ok != 0u) &&
      (th_due_now == 0xFFu) &&
      (modbus_budget_ok(budget_t0_ms) != 0u) &&
      ((uint8_t)APP_FLAME_MB_ADDR != 0u) &&
      ((int32_t)(now_ms - g_mod.flame_next_poll_ms) >= 0))
  {
    uint16_t regs[4] = {0u, 0u, 0u, 0u};
    int rc = modbus_rtu_read_holding_buf(&g_mod.mb,
                                         (uint8_t)APP_FLAME_MB_ADDR,
                                         0u,
                                         4u,
                                         regs,
                                         4u);
    g_mod.flame_last_rc = rc;
    if (rc == 0)
    {
      const uint8_t flame_state_raw = (uint8_t)((regs[0] != 0u) ? 1u : 0u);
      const uint8_t flame_raw = (uint8_t)((regs[1] != 0u) ? 1u : 0u);
      uint8_t flame_state = flame_state_raw;
      for (uint8_t i = 0u; i < 4u; i++) g_mod.flame_last_regs[i] = regs[i];
      g_mod.flame_raw_digital = flame_raw;
      g_mod.flame_analog = regs[2];
      g_mod.flame_uptime_s = regs[3];
      g_mod.flame_last_ok_ms = now_ms;
      if (flame_state_raw != 0u)
      {
        g_mod.flame_hold_until_ms = now_ms + (uint32_t)APP_FLAME_MB_HOLD_MS;
      }
      if ((flame_state == 0u) &&
          (g_mod.flame_hold_until_ms != 0u) &&
          ((int32_t)(g_mod.flame_hold_until_ms - now_ms) > 0))
      {
        flame_state = 1u;
      }
      g_mod.flame_state = flame_state;
      g_mod.flame_valid = 1u;
      if (g_mod.flame_event_known == 0u)
      {
        g_mod.flame_event_known = 1u;
        g_mod.flame_event_state = flame_state;
      }
      else if (g_mod.flame_event_state != flame_state)
      {
        event_push((uint16_t)((flame_state != 0u) ? MOD_EV_FLAME_SENSOR_ON : MOD_EV_FLAME_SENSOR_OFF),
                   (int16_t)g_mod.flame_analog,
                   (int16_t)flame_raw);
        if (flame_state != 0u)
          g_mod.flame_on_seq++;
        g_mod.flame_event_state = flame_state;
      }
    }
    else
    {
      const uint32_t stale_ms = (uint32_t)APP_FLAME_MB_STALE_MS;
      if ((stale_ms > 0u) &&
          (g_mod.flame_last_ok_ms != 0u) &&
          ((uint32_t)(now_ms - g_mod.flame_last_ok_ms) <= stale_ms))
      {
        g_mod.flame_valid = 1u;
      }
      else
      {
        g_mod.flame_valid = 0u;
      }
    }
    g_mod.flame_next_poll_ms = now_ms + (uint32_t)APP_FLAME_MB_POLL_MS;
  }
#endif

#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
  /* Temperature+Humidity (TH) sensors:
     - two Modbus RTU devices configured in app_config.h
     - configurable register/function fallback + robust decode */
  if ((rs485_bg_ok != 0u) &&
      (modbus_budget_ok(budget_t0_ms) != 0u))
  {
    const uint8_t addrs[2] = { (uint8_t)APP_TH_ADDR1, (uint8_t)APP_TH_ADDR2 };
    const uint8_t e0 = th_slot_enabled(0u);
    const uint8_t e1 = th_slot_enabled(1u);
    uint8_t i = 0xFFu;
    uint16_t raw0 = 0u;
    uint16_t raw1 = 0u;
    int rc = -3;
    uint8_t partial_wait = 0u;
    const uint32_t tries = (uint32_t)APP_TH_RETRY_COUNT + 1u;

    if ((e0 == 0u) && (e1 == 0u))
    {
      goto th_poll_done;
    }

    for (uint8_t probe = 0u; probe < 2u; probe++)
    {
      const uint8_t idx = (uint8_t)((th_rr + probe) % 2u);
      if (th_slot_enabled(idx) == 0u) continue;
      if ((int32_t)(now_ms - g_mod.th_next_poll_ms[idx]) >= 0)
      {
        i = idx;
        break;
      }
    }
    if (i == 0xFFu) goto th_poll_done;
    if ((uint32_t)APP_TH_PRE_TX_QUIET_MS > 0u)
    {
      delay_watchdog_ms((uint32_t)APP_TH_PRE_TX_QUIET_MS);
    }
#if defined(APP_TH_TRY_ADDR_OFFSET128) && (APP_TH_TRY_ADDR_OFFSET128)
    uint8_t cand[2];
    uint8_t cand_n = 0u;

    cand[cand_n++] = addrs[i];
    if (addrs[i] >= 128u)
    {
      cand[cand_n++] = (uint8_t)(addrs[i] - 128u);
    }
    else if (addrs[i] <= 119u)
    {
      cand[cand_n++] = (uint8_t)(addrs[i] + 128u);
    }
#else
    uint8_t cand[1];
    uint8_t cand_n = 1u;
    cand[0] = addrs[i];
#endif

    for (uint8_t ca = 0u; ca < cand_n; ca++)
    {
      for (uint32_t t = 0u; t < tries; t++)
      {
        rc = th_read_pair_try(i, cand[ca], &raw0, &raw1);
        if (rc == 0 || rc == TH_RC_PARTIAL_WAIT) break;
        app_watchdog_kick();
      }
      if (rc == 0 || rc == TH_RC_PARTIAL_WAIT) break;
    }

    partial_wait = (uint8_t)((rc == TH_RC_PARTIAL_WAIT) ? 1u : 0u);
    g_mod.th_last_rc[i] = rc;

    if (rc == 0)
    {
      g_mod.th_last_raw[i][0] = raw0;
      g_mod.th_last_raw[i][1] = raw1;

      th_decoded_t dec = {0};
      rc = th_decode_pick(i, raw0, raw1, &dec);
      if (rc == 0)
      {
        g_mod.th_hum10[i] = dec.hum10;
        g_mod.th_temp10[i] = dec.temp10;
        g_mod.th_last_fmt[i] = dec.fmt;
        g_mod.th_last_ok_ms[i] = now_ms;
        g_mod.th_valid[i] = 1u;
        g_mod.th_last_rc[i] = 0;
      }
      else
      {
        g_mod.th_last_fmt[i] = 0xFFu;
        g_mod.th_last_rc[i] = rc;
      }
    }

    if (partial_wait != 0u)
    {
      g_th_fail_streak[i] = 0u;
      if ((g_mod.th_last_ok_ms[i] != 0u) &&
          ((uint32_t)(now_ms - g_mod.th_last_ok_ms[i]) <= th_slot_interleave_max_age_ms(i)))
      {
        g_mod.th_valid[i] = 1u;
      }
      else
      {
        g_mod.th_valid[i] = 0u;
      }
      g_mod.th_last_rc[i] = TH_RC_PARTIAL_WAIT;
    }
    else if (g_mod.th_last_rc[i] == 0)
    {
      g_th_fail_streak[i] = 0u;
      g_mod.th_valid[i] = 1u;
    }
    else
    {
      uint8_t s = g_th_fail_streak[i];
      if (s < 7u) s++;
      g_th_fail_streak[i] = s;

      const uint32_t stale_ms = (uint32_t)APP_TH_STALE_MS;
      if ((stale_ms > 0u) &&
          (g_mod.th_last_ok_ms[i] != 0u) &&
          ((uint32_t)(now_ms - g_mod.th_last_ok_ms[i]) <= stale_ms))
      {
        g_mod.th_valid[i] = 1u;
      }
      else if ((g_mod.th_last_ok_ms[i] != 0u) &&
               (s < (uint8_t)APP_TH_INVALIDATE_FAILS))
      {
        g_mod.th_valid[i] = 1u;
      }
      else
      {
        g_mod.th_valid[i] = 0u;
      }
    }

    if ((e0 != 0u) && (e1 != 0u))
      th_rr = (uint8_t)((th_rr + 1u) % 2u);
    else
      th_rr = i;
    {
      uint32_t base_step_ms = th_slot_poll_ms(i);
      uint32_t step_ms;
      step_ms = base_step_ms;
      if ((g_mod.th_last_rc[i] != 0) && (partial_wait == 0u))
      {
        const uint8_t s = g_th_fail_streak[i];
        {
          uint8_t sh = s;
          if (sh > 5u) sh = 5u;
          step_ms <<= sh;
        }
        if (step_ms > (uint32_t)APP_TH_OFFLINE_BACKOFF_MAX_MS)
          step_ms = (uint32_t)APP_TH_OFFLINE_BACKOFF_MAX_MS;
        if (step_ms < base_step_ms)
          step_ms = base_step_ms;
      }
      g_mod.th_next_poll_ms[i] = now_ms + step_ms;
    }
th_poll_done:
    ;
  }
#endif

#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE) && defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
  {
    const uint8_t blackout = rs485_sensor_blackout_now();
    if (blackout != 0u)
    {
      if (g_mod.rs485_blackout_since_ms == 0u)
        g_mod.rs485_blackout_since_ms = now_ms;
      g_mod.rs485_blackout_active = 1u;

      if (((uint32_t)(now_ms - g_mod.rs485_blackout_since_ms) >= (uint32_t)APP_RS485_BLACKOUT_HOLD_MS) &&
          ((g_mod.rs485_last_recover_ms == 0u) ||
           ((uint32_t)(now_ms - g_mod.rs485_last_recover_ms) >= (uint32_t)APP_RS485_RECOVERY_COOLDOWN_MS)))
      {
        rs485_sensor_bus_recover(now_ms);
      }
    }
    else
    {
      g_mod.rs485_blackout_active = 0u;
      g_mod.rs485_blackout_since_ms = 0u;
    }
  }
#endif

#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
  int16_t t10 = 0;
  if (ds18b20_rs485_get_temp10(&g_mod.ds18, (uint8_t)APP_DS18_MAIN_CH, &t10) == 0)
  {
    g_mod.temp10 = t10;
    g_mod.temp_valid = 1u;
  }
  else
  {
    /* Do not substitute spaliny (T3#1) for boiler temperature at runtime.
       That fallback can fabricate huge "boiler" temperatures after DS18 glitches/reboots
       and directly trips false OVERHEAT. */
    g_mod.temp_valid = 0u;
  }
#else
  /* If DS18 is disabled, expose T3#1 as TEMP (so UI has a "main temperature"). */
#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
  if (g_mod.t3_valid[0])
  {
    g_mod.temp10 = g_mod.t3_temp10[0];
    g_mod.temp_valid = 1u;
  }
  else
  {
    g_mod.temp_valid = 0u;
  }
#else
  g_mod.temp_valid = 0u;
#endif
#endif

  /* Per-link quality tracking (drop/recovery). */
  link_quality_update(LINK_MAIN_TEMP, g_mod.temp_valid, now_ms);
#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
  link_quality_update(LINK_T3_1, g_mod.t3_valid[0], now_ms);
  link_quality_update(LINK_T3_2, g_mod.t3_valid[1], now_ms);
  link_quality_update(LINK_T3_3, g_mod.t3_valid[2], now_ms);
#endif
#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
  link_quality_update(LINK_TH_1, g_mod.th_valid[0], now_ms);
  link_quality_update(LINK_TH_2, g_mod.th_valid[1], now_ms);
#endif

  /* Profile/schedule switch (STM-local logic). */
  schedule_task(now_ms);

  /* Optional external hardware failsafe input check. */
  hw_failsafe_task(now_ms);
  fan_inhibit_button_task(now_ms);

  /* Boiler control (runs independent of RPi) */
  boiler_task(now_ms);

  /* CWU priority (pump-only override) */
  cwu_prio_task(now_ms);
  tunnel_sprinkler_task(now_ms);
  pump_reason_events_task(now_ms);
  boiler_output_mismatch_task(now_ms);

  /* Persist settings in background (debounced) and update comm-quality sample. */
  boiler_persist_task(now_ms);
  if ((uint32_t)(now_ms - g_q_last_sample_ms) >= 1000u)
  {
    g_q_last_sample_ms = now_ms;
    quality_sample_1s(now_ms, g_mod.temp_valid);
  }
}


int modules_request_temp_now(void)
{
#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
  ds18b20_rs485_request(&g_mod.ds18);
  return 0;
#else
  return -1;
#endif
}

static int set_relay_one(relay8_di8_modbus_t *dev, uint8_t ch_1to8, uint8_t on)
{
  if (!dev) return -1;

  int rc = relay8_di8_set_relay(dev, ch_1to8, on);

  /* Some boards miss the first reply after long silence; retry once. */
  if (rc == -3)
  {
    for (volatile uint32_t i = 0; i < 50000u; i++) { __NOP(); }
    rc = relay8_di8_set_relay(dev, ch_1to8, on);
  }

  iwdg1_kick();

  return rc;

}

int modules_set_relay16(uint8_t relay_1to16, uint8_t on)
{
#if defined(APP_IO2_ENABLE) && (APP_IO2_ENABLE)
  if (relay_1to16 < 1u || relay_1to16 > 16u) return -2;
  const uint16_t bit = (uint16_t)(1u << (relay_1to16 - 1u));
  const uint16_t force_off_mask = (uint16_t)APP_RELAY_FORCE_OFF_MASK;
  const uint8_t force_off = (uint8_t)(((force_off_mask & bit) != 0u) ? 1u : 0u);
  const uint8_t on_u8 = (uint8_t)((on != 0u && force_off == 0u) ? 1u : 0u);
  const uint8_t prev_on = ((g_mod.rel16 & bit) != 0u) ? 1u : 0u;
  const uint32_t cmd_ts_ms = HAL_GetTick();

  relay8_di8_modbus_t *dev = (relay_1to16 <= 8u) ? &g_mod.io1 : &g_mod.io2;
  const uint8_t ch = (relay_1to16 <= 8u) ? relay_1to16 : (uint8_t)(relay_1to16 - 8u);

  const int rc = set_relay_one(dev, ch, on_u8);
  if (rc == 0)
  {
    if (on_u8) g_mod.rel16 |= bit;
    else    g_mod.rel16 &= (uint16_t)~bit;

    if (prev_on != on_u8)
    {
      event_push_ts(cmd_ts_ms,
                    MOD_EV_RELAY_CHANGE,
                    (int16_t)relay_1to16,
                    (int16_t)on_u8);
    }

    if ((relay_1to16 == 1u) && (prev_on != on_u8))
    {
      const int16_t temp10_ev = (g_mod.temp_valid != 0u) ? g_mod.temp10 : (int16_t)-32768;
      event_push_ts(cmd_ts_ms,
                    (on_u8 != 0u) ? MOD_EV_FEEDER_ON : MOD_EV_FEEDER_OFF,
                    (int16_t)modules_boiler_get_state(),
                    temp10_ev);
    }

#if APP_CWU_PRIO_ENABLE
    /* Intencja pomp obiegowych ma byc trwala i zmieniana tylko przez
       modules_pump_intent_set()/SET PUMP_INTENT.
       Surowe SET Rn (manual/off guard/backend retries) steruja stanem fizycznym
       i nie moga nadpisywac shadow_pumps, bo wtedy intencja ginie po OFF/ON. */
    (void)g_cwu_internal_write;
#endif
  }
  return rc;
#else
  (void)relay_1to16; (void)on;
  return -1;
#endif
}

uint16_t modules_get_relays16(void) { return g_mod.rel16; }
uint16_t modules_get_inputs16(void) { return g_mod.di16; }

void modules_get_states(int16_t *out_temp10, uint8_t *out_temp_valid,
                        uint16_t *out_rel16, uint16_t *out_di16)
{
  if (out_temp10)     *out_temp10 = g_mod.temp10;
  if (out_temp_valid) *out_temp_valid = g_mod.temp_valid;
  if (out_rel16)      *out_rel16 = g_mod.rel16;
  if (out_di16)       *out_di16 = g_mod.di16;
}


int modules_get_ds18_temp10(uint8_t ch_1to8, int16_t *out_temp10)
{
#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
  return ds18b20_rs485_get_temp10(&g_mod.ds18, ch_1to8, out_temp10);
#else
  (void)ch_1to8; (void)out_temp10;
  return -1;
#endif
}


int modules_get_t3_temp10(uint8_t idx_1to3, int16_t *out_temp10)
{
#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
  if (!out_temp10) return -1;
  if (idx_1to3 < 1u || idx_1to3 > 3u) return -2;
  const uint8_t i = (uint8_t)(idx_1to3 - 1u);
  if (!g_mod.t3_valid[i]) return -3;
  *out_temp10 = g_mod.t3_temp10[i];
  return 0;
#else
  (void)idx_1to3; (void)out_temp10;
  return -1;
#endif


}

int modules_get_t3_last_rc(uint8_t idx_1to3, int *out_rc)
{
#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
  if (!out_rc) return -1;
  if (idx_1to3 < 1u || idx_1to3 > 3u) return -2;
  const uint8_t i = (uint8_t)(idx_1to3 - 1u);
  *out_rc = g_mod.t3_last_rc[i];
  return 0;
#else
  (void)idx_1to3; (void)out_rc;
  return -1;
#endif
}

int modules_get_ds18_raw_u16(uint8_t ch_1to8, uint16_t *out_raw)
{
#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
  return ds18b20_rs485_get_raw_u16(&g_mod.ds18, ch_1to8, out_raw);
#else
  (void)ch_1to8; (void)out_raw;
  return -1;
#endif
}

int modules_get_ds18_signal_diag(uint8_t ch_1to8,
                                 uint32_t *out_low_reject_count,
                                 uint8_t *out_low_pending,
                                 uint8_t *out_low_pending_count)
{
#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
  return ds18b20_rs485_get_signal_diag(&g_mod.ds18, ch_1to8,
                                       out_low_reject_count,
                                       out_low_pending,
                                       out_low_pending_count);
#else
  (void)ch_1to8; (void)out_low_reject_count; (void)out_low_pending; (void)out_low_pending_count;
  return -1;
#endif
}

int modules_get_ds18_diag(int *out_last_rc, uint8_t *out_fail_streak, uint32_t *out_last_ok_ms, uint8_t *out_last_fc, uint8_t *out_last_valid_count, uint32_t *out_recover_count)
{
#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
  return ds18b20_rs485_get_diag(&g_mod.ds18, out_last_rc, out_fail_streak, out_last_ok_ms, out_last_fc, out_last_valid_count, out_recover_count);
#else
  (void)out_last_rc; (void)out_fail_streak; (void)out_last_ok_ms; (void)out_last_fc; (void)out_last_valid_count; (void)out_recover_count;
  return -1;
#endif
}

uint8_t modules_ds18_valid(void)
{
#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
  return ds18b20_rs485_valid(&g_mod.ds18);
#else
  return 0u;
#endif
}

static inline uint8_t modbus_budget_ok(uint32_t start_ms)
{
  return (uint8_t)(((uint32_t)(HAL_GetTick() - start_ms) < (uint32_t)APP_MODBUS_TASK_BUDGET_MS) ? 1u : 0u);
}

int modules_get_t3_last_ok_ms(uint8_t idx_1to3, uint32_t *out_ms)
{
#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
  if (!out_ms) return -1;
  if (idx_1to3 < 1u || idx_1to3 > 3u) return -2;
  const uint8_t i = (uint8_t)(idx_1to3 - 1u);
  *out_ms = g_mod.t3_last_ok_ms[i];
  return 0;
#else
  (void)idx_1to3; (void)out_ms;
  return -1;
#endif
}

int modules_get_t3_signal_diag(uint8_t idx_1to3,
                               uint16_t *out_last_raw,
                               uint8_t *out_read_mode,
                               uint32_t *out_jump_reject_count,
                               uint32_t *out_low_reject_count,
                               uint8_t *out_low_pending)
{
#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
  if (idx_1to3 < 1u || idx_1to3 > 3u) return -2;
  {
    const uint8_t i = (uint8_t)(idx_1to3 - 1u);
    if (out_last_raw) *out_last_raw = g_mod.t3_last_raw[i];
    if (out_read_mode) *out_read_mode = g_mod.t3_read_mode[i];
    if (out_jump_reject_count) *out_jump_reject_count = g_mod.t3_jump_reject_count[i];
    if (out_low_reject_count) *out_low_reject_count = g_mod.t3_low_reject_count[i];
    if (out_low_pending) *out_low_pending = g_mod.t3_low_pending[i];
  }
  return 0;
#else
  (void)idx_1to3;
  (void)out_last_raw;
  (void)out_read_mode;
  (void)out_jump_reject_count;
  (void)out_low_reject_count;
  (void)out_low_pending;
  return -1;
#endif
}

int modules_get_t3_mbdiag(uint8_t idx_1to3,
                          uint32_t *out_last_tx_ms,
                          uint32_t *out_last_rx_ms,
                          uint32_t *out_last_isr,
                          int32_t *out_last_rc,
                          uint32_t *out_tx_cnt,
                          uint32_t *out_rx_cnt,
                          uint32_t *out_ok_cnt,
                          uint32_t *out_short_cnt,
                          uint32_t *out_crc_cnt,
                          uint32_t *out_exc_cnt)
{
#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
  if (idx_1to3 < 1u || idx_1to3 > 3u) return -2;
  {
    const uint8_t i = (uint8_t)(idx_1to3 - 1u);
    if (out_last_tx_ms) *out_last_tx_ms = g_mod.t3_mb_last_tx_ms[i];
    if (out_last_rx_ms) *out_last_rx_ms = g_mod.t3_mb_last_rx_ms[i];
    if (out_last_isr) *out_last_isr = g_mod.t3_mb_last_isr[i];
    if (out_last_rc) *out_last_rc = g_mod.t3_mb_last_rc[i];
    if (out_tx_cnt) *out_tx_cnt = g_mod.t3_mb_tx_cnt[i];
    if (out_rx_cnt) *out_rx_cnt = g_mod.t3_mb_rx_cnt[i];
    if (out_ok_cnt) *out_ok_cnt = g_mod.t3_mb_ok_cnt[i];
    if (out_short_cnt) *out_short_cnt = g_mod.t3_mb_short_cnt[i];
    if (out_crc_cnt) *out_crc_cnt = g_mod.t3_mb_crc_cnt[i];
    if (out_exc_cnt) *out_exc_cnt = g_mod.t3_mb_exc_cnt[i];
  }
  return 0;
#else
  (void)idx_1to3;
  (void)out_last_tx_ms;
  (void)out_last_rx_ms;
  (void)out_last_isr;
  (void)out_last_rc;
  (void)out_tx_cnt;
  (void)out_rx_cnt;
  (void)out_ok_cnt;
  (void)out_short_cnt;
  (void)out_crc_cnt;
  (void)out_exc_cnt;
  return -1;
#endif
}

int modules_get_th_temp10(uint8_t idx_1to2, int16_t *out_temp10)
{
#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
  if (!out_temp10) return -1;
  if (idx_1to2 < 1u || idx_1to2 > 2u) return -2;
  const uint8_t i = (uint8_t)(idx_1to2 - 1u);
  if (!g_mod.th_valid[i]) return -3;
  *out_temp10 = g_mod.th_temp10[i];
  return 0;
#else
  (void)idx_1to2; (void)out_temp10;
  return -1;
#endif
}

int modules_get_th_hum10(uint8_t idx_1to2, uint16_t *out_hum10)
{
#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
  if (!out_hum10) return -1;
  if (idx_1to2 < 1u || idx_1to2 > 2u) return -2;
  const uint8_t i = (uint8_t)(idx_1to2 - 1u);
  if (!g_mod.th_valid[i]) return -3;
  *out_hum10 = g_mod.th_hum10[i];
  return 0;
#else
  (void)idx_1to2; (void)out_hum10;
  return -1;
#endif
}

int modules_get_th_last_rc(uint8_t idx_1to2, int *out_rc)
{
#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
  if (!out_rc) return -1;
  if (idx_1to2 < 1u || idx_1to2 > 2u) return -2;
  const uint8_t i = (uint8_t)(idx_1to2 - 1u);
  *out_rc = g_mod.th_last_rc[i];
  return 0;
#else
  (void)idx_1to2; (void)out_rc;
  return -1;
#endif
}

int modules_get_th_valid(uint8_t idx_1to2, uint8_t *out_valid)
{
#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
  if (!out_valid) return -1;
  if (idx_1to2 < 1u || idx_1to2 > 2u) return -2;
  const uint8_t i = (uint8_t)(idx_1to2 - 1u);
  *out_valid = g_mod.th_valid[i];
  return 0;
#else
  (void)idx_1to2; (void)out_valid;
  return -1;
#endif
}

int modules_get_th_last_raw(uint8_t idx_1to2, uint16_t *out_reg0, uint16_t *out_reg1)
{
#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
  if (!out_reg0 || !out_reg1) return -1;
  if (idx_1to2 < 1u || idx_1to2 > 2u) return -2;
  const uint8_t i = (uint8_t)(idx_1to2 - 1u);
  *out_reg0 = g_mod.th_last_raw[i][0];
  *out_reg1 = g_mod.th_last_raw[i][1];
  return 0;
#else
  (void)idx_1to2; (void)out_reg0; (void)out_reg1;
  return -1;
#endif
}

int modules_get_th_last_fmt(uint8_t idx_1to2, uint8_t *out_fmt)
{
#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
  if (!out_fmt) return -1;
  if (idx_1to2 < 1u || idx_1to2 > 2u) return -2;
  const uint8_t i = (uint8_t)(idx_1to2 - 1u);
  *out_fmt = g_mod.th_last_fmt[i];
  return 0;
#else
  (void)idx_1to2; (void)out_fmt;
  return -1;
#endif
}

int modules_get_th_last_ok_ms(uint8_t idx_1to2, uint32_t *out_ms)
{
#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
  if (!out_ms) return -1;
  if (idx_1to2 < 1u || idx_1to2 > 2u) return -2;
  const uint8_t i = (uint8_t)(idx_1to2 - 1u);
  *out_ms = g_mod.th_last_ok_ms[i];
  return 0;
#else
  (void)idx_1to2; (void)out_ms;
  return -1;
#endif
}

int modules_get_flame_mb(uint8_t *out_valid,
                         uint8_t *out_state,
                         uint8_t *out_raw,
                         uint16_t *out_analog,
                         uint16_t *out_uptime_s,
                         int *out_rc,
                         uint32_t *out_last_ok_ms)
{
#if defined(APP_FLAME_MB_ENABLE) && (APP_FLAME_MB_ENABLE)
  if (out_valid) *out_valid = g_mod.flame_valid;
  if (out_state) *out_state = g_mod.flame_state;
  if (out_raw) *out_raw = g_mod.flame_raw_digital;
  if (out_analog) *out_analog = g_mod.flame_analog;
  if (out_uptime_s) *out_uptime_s = g_mod.flame_uptime_s;
  if (out_rc) *out_rc = g_mod.flame_last_rc;
  if (out_last_ok_ms) *out_last_ok_ms = g_mod.flame_last_ok_ms;
  return 0;
#else
  (void)out_valid; (void)out_state; (void)out_raw; (void)out_analog;
  (void)out_uptime_s; (void)out_rc; (void)out_last_ok_ms;
  return -1;
#endif
}

int modules_get_th_mbdiag_tx(uint8_t idx_1to2, uint8_t *out, uint8_t out_cap, uint8_t *out_len)
{
#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
  if (!out || !out_len) return -1;
  if (idx_1to2 < 1u || idx_1to2 > 2u) return -2;
  const uint8_t i = (uint8_t)(idx_1to2 - 1u);
  uint8_t len = g_mod.th_last_tx_len[i];
  if (len > out_cap) len = out_cap;
  for (uint8_t k = 0; k < len; k++) out[k] = g_mod.th_last_tx[i][k];
  *out_len = len;
  return 0;
#else
  (void)idx_1to2; (void)out; (void)out_cap; (void)out_len;
  return -1;
#endif
}

int modules_get_th_mbdiag_rx(uint8_t idx_1to2, uint8_t *out, uint8_t out_cap, uint8_t *out_len)
{
#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
  if (!out || !out_len) return -1;
  if (idx_1to2 < 1u || idx_1to2 > 2u) return -2;
  const uint8_t i = (uint8_t)(idx_1to2 - 1u);
  uint8_t len = g_mod.th_last_rx_len[i];
  if (len > out_cap) len = out_cap;
  for (uint8_t k = 0; k < len; k++) out[k] = g_mod.th_last_rx[i][k];
  *out_len = len;
  return 0;
#else
  (void)idx_1to2; (void)out; (void)out_cap; (void)out_len;
  return -1;
#endif
}

int modules_get_th_mbdiag_isr(uint8_t idx_1to2, uint32_t *out_isr)
{
#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
  if (!out_isr) return -1;
  if (idx_1to2 < 1u || idx_1to2 > 2u) return -2;
  const uint8_t i = (uint8_t)(idx_1to2 - 1u);
  *out_isr = g_mod.th_mb_last_isr[i];
  return 0;
#else
  (void)idx_1to2; (void)out_isr;
  return -1;
#endif
}


// Compatibility wrappers (netcmd expects *_last_* getters)
int modules_get_th_mbdiag_last_tx(uint8_t idx_1to2, uint8_t *out, uint8_t out_cap, uint8_t *out_len)
{
  return modules_get_th_mbdiag_tx(idx_1to2, out, out_cap, out_len);
}

int modules_get_th_mbdiag_last_rx(uint8_t idx_1to2, uint8_t *out, uint8_t out_cap, uint8_t *out_len)
{
  return modules_get_th_mbdiag_rx(idx_1to2, out, out_cap, out_len);
}

int modules_get_th_mbdiag_last_isr(uint8_t idx_1to2, uint32_t *out_isr)
{
  return modules_get_th_mbdiag_isr(idx_1to2, out_isr);
}

int modules_get_th_mbdiag_last_rc(uint8_t idx_1to2, int32_t *out_rc)
{
#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
  if (!out_rc) return -1;
  if (idx_1to2 < 1u || idx_1to2 > 2u) return -2;
  const uint8_t i = (uint8_t)(idx_1to2 - 1u);
  *out_rc = g_mod.th_mb_last_rc[i];
  return 0;
#else
  (void)idx_1to2; (void)out_rc;
  return -1;
#endif
}

int modules_get_th_mbdiag_counts(uint8_t idx_1to2, uint32_t *out_tx, uint32_t *out_rx, uint32_t *out_ok, uint32_t *out_short, uint32_t *out_crc, uint32_t *out_exc, uint32_t *out_last_tx_ms, uint32_t *out_last_rx_ms)
{
#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
  if (!out_tx || !out_rx || !out_ok || !out_short || !out_crc || !out_exc) return -1;
  if (idx_1to2 < 1u || idx_1to2 > 2u) return -2;
  const uint8_t i = (uint8_t)(idx_1to2 - 1u);
  *out_tx = g_mod.th_mb_tx_cnt[i];
  *out_rx = g_mod.th_mb_rx_cnt[i];
  *out_ok = g_mod.th_mb_ok_cnt[i];
  *out_short = g_mod.th_mb_short_cnt[i];
  *out_crc = g_mod.th_mb_crc_cnt[i];
  *out_exc = g_mod.th_mb_exc_cnt[i];
  if (out_last_tx_ms) *out_last_tx_ms = g_mod.th_mb_last_tx_ms[i];
  if (out_last_rx_ms) *out_last_rx_ms = g_mod.th_mb_last_rx_ms[i];
  return 0;
#else
  (void)idx_1to2; (void)out_tx; (void)out_rx; (void)out_ok; (void)out_short; (void)out_crc; (void)out_exc;
  return -1;
#endif
}

#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
int modules_get_ds18_mbdiag_last_tx(uint8_t *out_buf, uint8_t max_len, uint8_t *out_len)
{
  uint8_t len;
  if (!out_buf || !out_len) return -1;
  len = g_mod.ds18_last_tx_len;
  if (len > max_len) len = max_len;
  for (uint8_t i = 0u; i < len; i++) out_buf[i] = g_mod.ds18_last_tx[i];
  *out_len = len;
  return 0;
}

int modules_get_ds18_mbdiag_last_rx(uint8_t *out_buf, uint8_t max_len, uint8_t *out_len)
{
  uint8_t len;
  if (!out_buf || !out_len) return -1;
  len = g_mod.ds18_last_rx_len;
  if (len > max_len) len = max_len;
  for (uint8_t i = 0u; i < len; i++) out_buf[i] = g_mod.ds18_last_rx[i];
  *out_len = len;
  return 0;
}

int modules_get_ds18_mbdiag_last_isr(uint32_t *out_isr)
{
  if (!out_isr) return -1;
  *out_isr = g_mod.ds18_mb_last_isr;
  return 0;
}

int modules_get_ds18_mbdiag_last_rc(int32_t *out_rc)
{
  if (!out_rc) return -1;
  *out_rc = g_mod.ds18_mb_last_rc;
  return 0;
}

int modules_get_ds18_mbdiag_counts(uint32_t *out_tx, uint32_t *out_rx, uint32_t *out_ok,
                                   uint32_t *out_short, uint32_t *out_crc, uint32_t *out_exc,
                                   uint32_t *out_last_tx_ms, uint32_t *out_last_rx_ms)
{
  if (!out_tx || !out_rx || !out_ok || !out_short || !out_crc || !out_exc) return -1;
  *out_tx = g_mod.ds18_mb_tx_cnt;
  *out_rx = g_mod.ds18_mb_rx_cnt;
  *out_ok = g_mod.ds18_mb_ok_cnt;
  *out_short = g_mod.ds18_mb_short_cnt;
  *out_crc = g_mod.ds18_mb_crc_cnt;
  *out_exc = g_mod.ds18_mb_exc_cnt;
  if (out_last_tx_ms) *out_last_tx_ms = g_mod.ds18_mb_last_tx_ms;
  if (out_last_rx_ms) *out_last_rx_ms = g_mod.ds18_mb_last_rx_ms;
  return 0;
}

int modules_ds18_probe_frame(uint8_t fc, uint16_t start_reg, uint16_t *out_regs, uint16_t out_cap)
{
  if (!out_regs || out_cap < 8u) return -1;
  if (fc == 3u)
    return modbus_rtu_read_holding_buf(&g_mod.mb, (uint8_t)APP_DS18_ADDR, start_reg, 8u, out_regs, out_cap);
  if (fc == 4u)
    return modbus_rtu_read_input_buf(&g_mod.mb, (uint8_t)APP_DS18_ADDR, start_reg, 8u, out_regs, out_cap);
  return -1;
}
#else
int modules_get_ds18_mbdiag_last_tx(uint8_t *out_buf, uint8_t max_len, uint8_t *out_len)
{
  (void)out_buf; (void)max_len; (void)out_len;
  return -1;
}

int modules_get_ds18_mbdiag_last_rx(uint8_t *out_buf, uint8_t max_len, uint8_t *out_len)
{
  (void)out_buf; (void)max_len; (void)out_len;
  return -1;
}

int modules_get_ds18_mbdiag_last_isr(uint32_t *out_isr)
{
  (void)out_isr;
  return -1;
}

int modules_get_ds18_mbdiag_last_rc(int32_t *out_rc)
{
  (void)out_rc;
  return -1;
}

int modules_get_ds18_mbdiag_counts(uint32_t *out_tx, uint32_t *out_rx, uint32_t *out_ok,
                                   uint32_t *out_short, uint32_t *out_crc, uint32_t *out_exc,
                                   uint32_t *out_last_tx_ms, uint32_t *out_last_rx_ms)
{
  (void)out_tx; (void)out_rx; (void)out_ok; (void)out_short; (void)out_crc; (void)out_exc;
  (void)out_last_tx_ms; (void)out_last_rx_ms;
  return -1;
}

int modules_ds18_probe_frame(uint8_t fc, uint16_t start_reg, uint16_t *out_regs, uint16_t out_cap)
{
  (void)fc; (void)start_reg; (void)out_regs; (void)out_cap;
  return -1;
}
#endif


int modules_modbus_read_u16(uint8_t addr, uint8_t fc, uint16_t reg, uint16_t *out_u16)
{
  if (!out_u16) return -1;
  if (!(fc == 3u || fc == 4u)) return -1;

  if (fc == 3u)
    return modbus_rtu_read_holding_u16(&g_mod.mb, addr, reg, out_u16);
  else
    return modbus_rtu_read_input_u16(&g_mod.mb, addr, reg, out_u16);
}

int modules_modbus_read_buf(uint8_t addr, uint8_t fc, uint16_t start_reg, uint16_t qty,
                            uint16_t *out_regs, uint16_t out_cap)
{
  if (!out_regs) return -1;
  if (!(fc == 3u || fc == 4u)) return -1;
  if (qty == 0u || out_cap < qty) return -1;

  if (fc == 3u)
    return modbus_rtu_read_holding_buf(&g_mod.mb, addr, start_reg, qty, out_regs, out_cap);
  else
    return modbus_rtu_read_input_buf(&g_mod.mb, addr, start_reg, qty, out_regs, out_cap);
}

int modules_modbus_read_bits(uint8_t addr, uint8_t fc, uint16_t start_bit, uint16_t qty,
                             uint8_t *out_bits, uint16_t out_cap)
{
  if (!out_bits) return -1;
  if (!(fc == 1u || fc == 2u)) return -1;
  if (qty == 0u || out_cap < qty) return -1;
  return modbus_rtu_read_bits(&g_mod.mb, addr, fc, start_bit, qty, out_bits, out_cap);
}

static void delay_watchdog_ms(uint32_t delay_ms);

typedef struct
{
  uint32_t baud;
  uint32_t word_len;
  uint32_t stop_bits;
  uint32_t parity;
} modbus_probe_uart_profile_t;

static const modbus_probe_uart_profile_t g_modbus_probe_uart_profiles[] = {
  {   1200u, UART_WORDLENGTH_8B, UART_STOPBITS_1, UART_PARITY_NONE },
  {   1200u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_EVEN },
  {   1200u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_ODD  },
  {   9600u, UART_WORDLENGTH_8B, UART_STOPBITS_1, UART_PARITY_NONE },
  {   9600u, UART_WORDLENGTH_8B, UART_STOPBITS_2, UART_PARITY_NONE },
  {   9600u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_EVEN },
  {   9600u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_ODD  },
  {  19200u, UART_WORDLENGTH_8B, UART_STOPBITS_1, UART_PARITY_NONE },
  {  19200u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_EVEN },
  {  19200u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_ODD  },
  {  38400u, UART_WORDLENGTH_8B, UART_STOPBITS_1, UART_PARITY_NONE },
  {  38400u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_EVEN },
  {  38400u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_ODD  },
  {   4800u, UART_WORDLENGTH_8B, UART_STOPBITS_1, UART_PARITY_NONE },
  {   4800u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_EVEN },
  {   4800u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_ODD  },
  {   2400u, UART_WORDLENGTH_8B, UART_STOPBITS_1, UART_PARITY_NONE },
  {   2400u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_EVEN },
  {   2400u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_ODD  },
  {  57600u, UART_WORDLENGTH_8B, UART_STOPBITS_1, UART_PARITY_NONE },
  {  57600u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_EVEN },
  {  57600u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_ODD  },
  { 115200u, UART_WORDLENGTH_8B, UART_STOPBITS_1, UART_PARITY_NONE },
  { 115200u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_EVEN },
  { 115200u, UART_WORDLENGTH_9B, UART_STOPBITS_1, UART_PARITY_ODD  }
};

static int modbus_probe_uart_apply_mode(uint8_t mode)
{
  if (mode >= (uint8_t)(sizeof(g_modbus_probe_uart_profiles) / sizeof(g_modbus_probe_uart_profiles[0]))) return -1;

  const modbus_probe_uart_profile_t *p = &g_modbus_probe_uart_profiles[mode];

  if ((huart4.Init.BaudRate == p->baud) &&
      (huart4.Init.WordLength == p->word_len) &&
      (huart4.Init.StopBits == p->stop_bits) &&
      (huart4.Init.Parity == p->parity))
  {
    return 0;
  }

  huart4.Init.BaudRate = p->baud;
  huart4.Init.WordLength = p->word_len;
  huart4.Init.StopBits = p->stop_bits;
  huart4.Init.Parity = p->parity;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  huart4.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart4.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart4.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

  (void)HAL_UART_DeInit(&huart4);
  if (HAL_UART_Init(&huart4) != HAL_OK) return -1;
  if (HAL_UARTEx_SetTxFifoThreshold(&huart4, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK) return -1;
  if (HAL_UARTEx_SetRxFifoThreshold(&huart4, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK) return -1;
  if (HAL_UARTEx_DisableFifoMode(&huart4) != HAL_OK) return -1;
  return 0;
}

int modules_modbus_probe_u16(uint8_t addr,
                             uint8_t fc,
                             uint16_t reg,
                             uint16_t *out_u16,
                             uint32_t *out_baud,
                             uint8_t *out_parity,
                             uint8_t *out_modes_tried,
                             int32_t *out_last_rc)
{
  if (!out_u16) return -1;
  if (!(fc == 3u || fc == 4u)) return -1;
  if (addr < 1u || addr > 247u) return -1;

  *out_u16 = 0u;
  if (out_baud) *out_baud = 0u;
  if (out_parity) *out_parity = 0u;
  if (out_modes_tried) *out_modes_tried = 0u;
  if (out_last_rc) *out_last_rc = -1;

  int rc = -1;
  const uint8_t profile_count = (uint8_t)(sizeof(g_modbus_probe_uart_profiles) / sizeof(g_modbus_probe_uart_profiles[0]));
  const uint32_t now_ms = HAL_GetTick();

  for (uint8_t mode = 0u; mode < profile_count; mode++)
  {
    if (out_modes_tried) *out_modes_tried = (uint8_t)(mode + 1u);
    if (modbus_probe_uart_apply_mode(mode) != 0)
    {
      rc = -1;
      continue;
    }

    modbus_rtu_init(&g_mod.mb, &huart4,
                    (uint32_t)APP_MB_TX_TIMEOUT_MS,
                    (uint32_t)APP_MB_RX_TIMEOUT_MS,
                    (uint32_t)APP_MB_GAP_MS);
    delay_watchdog_ms(4u);

    if (fc == 3u)
      rc = modbus_rtu_read_holding_u16(&g_mod.mb, addr, reg, out_u16);
    else
      rc = modbus_rtu_read_input_u16(&g_mod.mb, addr, reg, out_u16);

    if (rc == 0)
    {
      if (out_baud) *out_baud = g_modbus_probe_uart_profiles[mode].baud;
      if (out_parity)
      {
        const uint32_t parity = g_modbus_probe_uart_profiles[mode].parity;
        *out_parity = (uint8_t)((parity == UART_PARITY_EVEN) ? 'E' :
                                (parity == UART_PARITY_ODD)  ? 'O' : 'N');
      }
      if (out_last_rc) *out_last_rc = 0;
      rs485_sensor_bus_recover(now_ms);
      return 0;
    }
  }

  if (out_last_rc) *out_last_rc = (int32_t)rc;
  rs485_sensor_bus_recover(now_ms);
  return rc;
}

static uint16_t vfd_hz10_to_raw(uint16_t hz10, uint16_t scale10)
{
  if (scale10 == 0u) scale10 = 10u;
  {
    uint32_t raw = ((uint32_t)hz10 * (uint32_t)scale10 + 5u) / 10u;
    if (raw > 65535u) raw = 65535u;
    return (uint16_t)raw;
  }
}

static uint8_t vfd_write_is_retryable_rc(int rc)
{
  return (uint8_t)((rc == -11 || rc == -3 || rc == -2 || rc == -4) ? 1u : 0u);
}

static void delay_watchdog_ms(uint32_t delay_ms)
{
  if (delay_ms == 0u) return;
  {
    uint32_t t0 = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - t0) < delay_ms)
    {
      app_watchdog_kick();
    }
  }
}

static int modbus_write_u16_retry(modbus_rtu_t *mb, uint8_t addr, uint16_t reg, uint16_t val)
{
  int rc = -1;
  uint32_t attempts = (uint32_t)APP_VFD_WRITE_RETRY_COUNT + 1u;
  if (attempts == 0u) attempts = 1u;

  for (uint32_t n = 0u; n < attempts; n++)
  {
    rc = modbus_rtu_write_single_reg_u16(mb, addr, reg, val);
    if (rc == 0) return 0;
    if (vfd_write_is_retryable_rc(rc) == 0u) break;
    if ((n + 1u) < attempts)
    {
      delay_watchdog_ms((uint32_t)APP_VFD_WRITE_RETRY_DELAY_MS);
    }
  }
  return rc;
}

int modules_vfd_set_modbus(uint8_t addr,
                           uint16_t run_reg,
                           uint16_t freq_reg,
                           uint16_t run_on_val,
                           uint16_t run_off_val,
                           uint16_t hz10,
                           uint16_t scale10)
{
  int rc = 0;
  uint16_t freq_raw = 0u;

  if (addr < 1u || addr > 247u) return -1;
  if (hz10 > 1000u) hz10 = 1000u;
  if (scale10 == 0u) scale10 = 10u;

  freq_raw = vfd_hz10_to_raw(hz10, scale10);

  if (hz10 > 0u)
  {
    /* Typical VFD sequence: set frequency first, then RUN. */
    rc = modbus_write_u16_retry(&g_mod.mb, addr, freq_reg, freq_raw);
    if (rc == 0)
    {
      rc = modbus_write_u16_retry(&g_mod.mb, addr, run_reg, run_on_val);
    }
    g_mod.vfd_run = (uint8_t)((rc == 0) ? 1u : 0u);
  }
  else
  {
    /* Stop first, then zero frequency (most drives tolerate both orders). */
    rc = modbus_write_u16_retry(&g_mod.mb, addr, run_reg, run_off_val);
    if (rc == 0)
    {
      rc = modbus_write_u16_retry(&g_mod.mb, addr, freq_reg, 0u);
    }
    g_mod.vfd_run = 0u;
  }

  g_mod.vfd_hz10 = hz10;
  g_mod.vfd_last_rc = (int32_t)rc;
  g_mod.vfd_last_ms = HAL_GetTick();
  iwdg1_kick();
  return rc;
}

void modules_vfd_get_status(uint8_t *out_run,
                            uint16_t *out_hz10,
                            int32_t *out_last_rc,
                            uint32_t *out_last_ms)
{
  if (out_run) *out_run = g_mod.vfd_run;
  if (out_hz10) *out_hz10 = g_mod.vfd_hz10;
  if (out_last_rc) *out_last_rc = g_mod.vfd_last_rc;
  if (out_last_ms) *out_last_ms = g_mod.vfd_last_ms;
}

/* ========================================================================
 * BOILER CONTROL (AUTOMAT PIECA)
 * ========================================================================
 * States:
 *   OFF -> (START) -> ROZPALANIE(purge+ignition) -> DOGRZEWANIE -> PODTRZYMANIE
 *      -> (STOP) -> WYGASZANIE -> OFF
 *   Any state -> ALARM (temp invalid / overheat / ignition failed)
 *
 * This logic runs fully on STM32 (independent of RPi).
 *
 * Outputs are mapped to relays by default:
 *   R1  = podajnik
 *   R13 = wentylator (ON/OFF unless you later add real PWM)
 *   R14 = zapalarka
 *
 * You can override relay mapping in app_config.h (optional):
 *   #define APP_RELAY_PODAJNIK    1
 *   #define APP_RELAY_WENTYLATOR  13
 *   #define APP_RELAY_ZAPALARKA   14
 */
#ifndef APP_RELAY_PODAJNIK
#define APP_RELAY_PODAJNIK    1u
#endif
#ifndef APP_RELAY_WENTYLATOR
#define APP_RELAY_WENTYLATOR  13u
#endif
#ifndef APP_RELAY_ZAPALARKA
#define APP_RELAY_ZAPALARKA   14u
#endif

static void relay_map_selftest(void)
{
#if (APP_RELAY_SELFTEST_ENABLE != 0u)
  uint8_t used[17];
  uint8_t invalid = 0u;
  uint8_t dup = 0u;
  memset(used, 0, sizeof(used));

  const uint8_t rels[] = {
    (uint8_t)APP_RELAY_PODAJNIK, (uint8_t)APP_RELAY_ZAPALARKA,
    (uint8_t)APP_RELAY_POMPA_CWU, (uint8_t)APP_RELAY_POMPA_CYR, (uint8_t)APP_RELAY_POMPA_BUFOR,
    (uint8_t)APP_RELAY_POMPA_DOM_CO, (uint8_t)APP_RELAY_POMPA_DOM_PODL,
    (uint8_t)APP_RELAY_POMPA_WARSZTAT_CO, (uint8_t)APP_RELAY_POMPA_WARSZTAT_HTR,
    (uint8_t)APP_RELAY_POMPA_WARSZTAT_HTR2, (uint8_t)APP_RELAY_ZRASZACZ_TUNELU,
    (uint8_t)APP_RELAY_POMPA_PSIARNIA_CO, (uint8_t)APP_RELAY_POMPA_PSIARNIA_PODL
  };
  for (uint8_t i = 0u; i < (uint8_t)(sizeof(rels) / sizeof(rels[0])); i++)
  {
    const uint8_t r = rels[i];
    if (r == 0u) continue;
    if (r < 1u || r > 16u)
    {
      invalid++;
      continue;
    }
    if (used[r] != 0u) dup++;
    used[r] = 1u;
  }
  event_push(MOD_EV_RELAY_SELFTEST, (int16_t)((invalid == 0u && dup == 0u) ? 1 : 0), (int16_t)((uint16_t)invalid << 8 | dup));
#else
  event_push(MOD_EV_RELAY_SELFTEST, 0, 0);
#endif
}

/* Modes exposed to the outside world (RPi/UI can switch them later via netcmd). */
typedef enum {
  BOILER_MODE_OFF    = 0,
  BOILER_MODE_AUTO   = 1,
  BOILER_MODE_MANUAL = 2,
} boiler_mode_t;

/* Internal states */
typedef enum {
  BOILER_ST_OFF = 0,
  BOILER_ST_IGN_PURGE,
  BOILER_ST_IGNITION,
  BOILER_ST_RETRY_PURGE,
  BOILER_ST_WARMUP,
  BOILER_ST_HOLD,
  BOILER_ST_BURNOUT,
  BOILER_ST_ALARM,
} boiler_state_t;

typedef enum {
  BOILER_ALARM_NONE = 0,
  BOILER_ALARM_TEMP_INVALID,
  BOILER_ALARM_OVERHEAT,
  BOILER_ALARM_IGNITION_FAIL,
  BOILER_ALARM_OUTPUT_MISMATCH,
  BOILER_ALARM_HW_FAILSAFE,
  BOILER_ALARM_TEMP_DEGRADED_LONG,
} boiler_alarm_t;

typedef enum {
  BOILER_TR_NONE = 0,
  BOILER_TR_BOOT_INIT,
  BOILER_TR_MODE_SWITCH,
  BOILER_TR_USER_START,
  BOILER_TR_USER_STOP,
  BOILER_TR_PURGE_DONE,
  BOILER_TR_FLAME_DETECTED,
  BOILER_TR_IGN_RETRY,
  BOILER_TR_IGN_FAIL,
  BOILER_TR_RETRY_PURGE_DONE,
  BOILER_TR_TARGET_REACHED,
  BOILER_TR_HYST_LOW_REHEAT,
  BOILER_TR_BURNOUT_DONE,
  BOILER_TR_TEMP_DEGRADED_LONG,
  BOILER_TR_TEMP_INVALID,
  BOILER_TR_OVERHEAT,
  BOILER_TR_AUTOSTART_RESUME,
  BOILER_TR_ALARM_RESET,
  BOILER_TR_START_INTERLOCK,
  BOILER_TR_OUTPUT_MISMATCH,
  BOILER_TR_HW_FAILSAFE,
  BOILER_TR_LOW_SPALINY_TIMEOUT,
  BOILER_TR_OVERHEAT_CLEAR,
} boiler_transition_reason_t;

static void boiler_start_internal(uint32_t now_ms, boiler_transition_reason_t reason);

typedef struct {
  /* Tunables (0.1Â°C for temps). */
  int16_t sp_target10;   /* Cel */
  int16_t sp_max10;      /* Max */

  /* Hysteresis in hold. */
  int16_t hyst_low10;    /* target - 2.0Â°C */
  int16_t hyst_high10;   /* target + 1.0Â°C */

  /* Ignition pulsing */
  uint32_t ign_feed_on_ms;
  uint32_t ign_feed_off_ms;

  /* Warmup (power levels) */
  uint32_t hi_on_ms,  hi_off_ms;  uint8_t hi_fan_pct;
  uint32_t mid_on_ms, mid_off_ms; uint8_t mid_fan_pct;
  uint32_t lo_on_ms,  lo_off_ms;  uint8_t lo_fan_pct;

  /* Hold */
  uint32_t hold_on_ms;
  uint32_t hold_off_ms;
  uint8_t  hold_fan_pct;

  /* Purge / burnout */
  uint8_t  purge_fan_pct;
  uint8_t  ign_fan_pct;
  uint8_t  burnout_fan_pct;
  uint8_t  fan_enable;
  uint16_t fan_max_hz10;
  int16_t  hi_delta10;
  int16_t  mid_delta10;
  int16_t  lo_delta10;

  /* Timing limits */
  uint32_t purge_ms;
  uint32_t ign_max_ms;
  uint32_t ign_fallback_ms;
  uint8_t  ign_retry_max;
  uint32_t retry_purge_ms;
  uint32_t burnout_min_ms;
  uint32_t burnout_max_ms;
  uint32_t overheat_burn_ms;

  /* Flame detect (spaliny) */
  int16_t  flame_abs10;      /* spaliny >= 100.0Â°C */
  int16_t  flame_rise10;     /* rise >= 15.0Â°C */
  int16_t  burnout_spaliny10;/* spaliny < 50.0Â°C */

  /* AFTERBURNER (WARMUP + optional HOLD) */
  uint8_t  ab_enable;            /* 0/1 */
  uint8_t  flame_shift_en;       /* 0/1: flame detect may trigger feeder shift */
  int16_t  ab_diff10;            /* WARMUP: (TUNEL_PRZOD - TUNEL_SRODEK) >= ab_diff10 -> impuls */
  int16_t  ab_hold_diff10;       /* HOLD: same condition; 0 disables afterburner in HOLD */
  uint32_t ab_min_pause_ms;  /* minimalny odstÄ™p miÄ™dzy STARTAMI podajnika */
  uint32_t ab_on_ms;         /* dĹ‚ugoĹ›Ä‡ impulsu podajnika */

  /* CWU priority runtime configuration. */
  uint8_t  cwu_prio_enable;
  int16_t  cwu_prio_temp10;

  /* Tunnel sprinkler automation (sensor source: TUNEL_SRODEK / T3#3). */
  int16_t  tspr_temp10;
  uint32_t tspr_on_ms;
  uint32_t feeder_shift_ms;
} boiler_cfg_t;

typedef struct {
  boiler_mode_t  mode;
  boiler_state_t st;
  boiler_alarm_t alarm;
  uint8_t alarm_latched;

  uint32_t st_t0_ms;
  uint32_t st_deadline_ms;
  uint8_t  retry_count;

  /* Pulsing */
  uint8_t  pulse_on;
  uint8_t  pulse_force_start_off;
  uint32_t pulse_next_ms;
  uint32_t pulse_on_ms;
  uint32_t pulse_off_ms;

  /* Flame detection */
  uint8_t  spaliny_valid0;
  int16_t  spaliny0_10;

  /* Burnout trend */
  uint32_t trend_t0_ms;
  int16_t  trend_t0_temp10;

  /* Output commands (requested) */
  uint8_t out_podajnik;
  uint8_t out_podajnik_ab;
  uint8_t out_podajnik_shift;
  uint8_t out_zapalarka;
  uint8_t out_fan_pct;

  /* Afterburner runtime */
  uint32_t ab_until_ms;
  uint32_t flame_shift_seen_seq;
  uint32_t feeder_shift_until_ms;
  uint32_t last_pod_start_ms;
  uint32_t last_pod_stop_ms;
  uint32_t last_pod_cycle_stop_ms;
  uint8_t  out_pod_prev;
  uint8_t  pod_active_from_ab;

  uint8_t  ab_active;
  /* Last applied outputs (avoid redundant Modbus writes) */
  uint8_t last_podajnik;
  uint8_t last_zapalarka;
  uint8_t last_fan_on;
  uint16_t last_fan_hz10;
  uint8_t  vfd_auto_owned;
  uint32_t vfd_auto_next_ms;

  /* Runtime policy */
  uint8_t autostart_en;
  uint8_t resume_pending;
  uint32_t resume_at_ms;
  uint8_t manual_resume_wanted;
  uint8_t manual_prev_mode;
  uint8_t manual_prev_state;
  uint8_t manual_prev_autostart;

  /* Persistent save debounce */
  uint8_t persist_dirty;
  uint32_t persist_due_ms;

  /* Last state transition diagnostics */
  uint8_t last_state_from;
  uint8_t last_state_to;
  uint8_t last_transition_reason;
  uint32_t last_transition_ms;

  /* Output-application retries (critical relays). */
  uint8_t out_retry_pending[3];
  uint8_t out_retry_desired[3];
  uint8_t out_retry_tries[3];
  uint32_t out_retry_next_ms[3];
  uint32_t out_retry_last_fail_ms[3];

  /* Output mismatch watchdog */
  uint8_t out_mm_active[3];
  uint32_t out_mm_since_ms[3];
  uint32_t out_mm_suspend_until_ms;

  /* Start interlock diagnostics */
  const char *last_start_block_reason;

  /* Main temperature degraded mode */
  uint8_t temp_degraded;
  uint8_t temp_degraded_event_sent;
  uint32_t temp_last_ok_ms;
  int16_t temp_last_ok10;
  uint32_t temp_startup_grace_until_ms;
  uint32_t temp_recover_since_ms;
  uint8_t temp_fault_active;
  uint8_t temp_fault_reset_used;
  uint8_t temp_fault_reset_pulse_active;
  uint8_t temp_fault_reset_prev_level;
  uint32_t temp_fault_since_ms;
  uint32_t temp_fault_valid_since_ms;
  uint32_t temp_fault_reset_restore_ms;
  uint32_t low_spaliny_since_ms;
  uint32_t fan_inhibit_until_ms;
  uint32_t overheat_since_ms;
  uint8_t overheat_resume_valid;
  uint8_t overheat_resume_state;

  /* Persistence wear-limiting */
  uint8_t persist_urgent;
  uint32_t persist_last_ok_ms;
} boiler_ctrl_t;

static boiler_cfg_t  g_bcfg;
static boiler_ctrl_t g_b;
static uint8_t g_boiler_inited = 0u;

static void boiler_set_state(boiler_state_t st, uint32_t now_ms, boiler_transition_reason_t why);

static uint16_t boiler_fan_pct_to_hz10(uint8_t fan_pct)
{
  uint32_t hz10 = 0u;
  uint16_t max_hz10 = g_bcfg.fan_max_hz10;
  if (g_bcfg.fan_enable == 0u) return 0u;
  if (fan_pct == 0u) return 0u;
  if (max_hz10 == 0u) max_hz10 = (uint16_t)APP_VFD_AUTO_MAX_HZ10_DEFAULT;
  hz10 = ((uint32_t)fan_pct * (uint32_t)max_hz10 + 50u) / 100u;
  if (hz10 > 1000u) hz10 = 1000u;
  return (uint16_t)hz10;
}

static int16_t boiler_hold_enter_delta10(void)
{
  int16_t hold_enter10 = g_bcfg.hyst_low10;

  if (hold_enter10 < 0) hold_enter10 = 0;
  if (g_bcfg.lo_delta10 < hold_enter10) hold_enter10 = g_bcfg.lo_delta10;
  return hold_enter10;
}

static uint8_t boiler_lerp_pct(uint8_t a_pct,
                               uint8_t b_pct,
                               int16_t x10,
                               int16_t x0_10,
                               int16_t x1_10)
{
  const int32_t span = (int32_t)x1_10 - (int32_t)x0_10;
  int32_t num = 0;
  if (span <= 0) return b_pct;
  if (x10 <= x0_10) return a_pct;
  if (x10 >= x1_10) return b_pct;

  num = ((int32_t)(b_pct - a_pct) * ((int32_t)x10 - (int32_t)x0_10));
  if (num >= 0)
    return (uint8_t)((int32_t)a_pct + ((num + (span / 2)) / span));
  return (uint8_t)((int32_t)a_pct + ((num - (span / 2)) / span));
}

static uint8_t boiler_warmup_fan_pct_for_error10(int16_t e10)
{
  if (e10 <= g_bcfg.lo_delta10) return g_bcfg.lo_fan_pct;
  if (e10 >= g_bcfg.hi_delta10) return g_bcfg.hi_fan_pct;

  if (e10 >= g_bcfg.mid_delta10)
  {
    return boiler_lerp_pct(g_bcfg.mid_fan_pct,
                           g_bcfg.hi_fan_pct,
                           e10,
                           g_bcfg.mid_delta10,
                           g_bcfg.hi_delta10);
  }

  return boiler_lerp_pct(g_bcfg.lo_fan_pct,
                         g_bcfg.mid_fan_pct,
                         e10,
                         g_bcfg.lo_delta10,
                         g_bcfg.mid_delta10);
}

static void boiler_vfd_auto_sync(uint32_t now_ms)
{
#if (APP_VFD_AUTO_ENABLE != 0u)
  uint16_t desired_hz10 = 0u;
  uint8_t should_drive = 0u;

  if (g_bcfg.fan_enable == 0u)
  {
    desired_hz10 = 0u;
    should_drive = (uint8_t)(((g_b.mode == BOILER_MODE_AUTO) ||
                              (g_b.vfd_auto_owned != 0u) ||
                              (g_mod.vfd_run != 0u) ||
                              (g_mod.vfd_hz10 != 0u)) ? 1u : 0u);
  }
  else if (g_b.mode == BOILER_MODE_AUTO)
  {
    desired_hz10 = boiler_fan_pct_to_hz10(g_b.out_fan_pct);
    should_drive = 1u;
  }
  else if (g_b.vfd_auto_owned != 0u)
  {
    desired_hz10 = 0u;
    should_drive = 1u;
  }

  if (should_drive == 0u) return;
  if ((g_b.vfd_auto_owned != 0u) && (desired_hz10 == g_b.last_fan_hz10)) return;
  if ((int32_t)(now_ms - g_b.vfd_auto_next_ms) < 0) return;

  if (modules_vfd_set_modbus((uint8_t)APP_VFD_AUTO_ADDR,
                             (uint16_t)APP_VFD_AUTO_RUN_REG,
                             (uint16_t)APP_VFD_AUTO_FREQ_REG,
                             (uint16_t)APP_VFD_AUTO_RUN_ON_VAL,
                             (uint16_t)APP_VFD_AUTO_RUN_OFF_VAL,
                             desired_hz10,
                             (uint16_t)APP_VFD_AUTO_SCALE10) == 0)
  {
    g_b.last_fan_hz10 = desired_hz10;
    g_b.vfd_auto_owned = (uint8_t)((g_b.mode == BOILER_MODE_AUTO) ? 1u : 0u);
  }
  g_b.vfd_auto_next_ms = now_ms + (uint32_t)APP_VFD_AUTO_MIN_CMD_INTERVAL_MS;
#else
  (void)now_ms;
#endif
}

static void boiler_cfg_defaults(void)
{
  g_bcfg.sp_target10 = 600; /* 60.0Â°C */
  g_bcfg.sp_max10    = 900; /* 90.0Â°C */

  g_bcfg.hyst_low10  = 20;  /* -2.0Â°C */
  g_bcfg.hyst_high10 = 10;  /* +1.0Â°C */

  g_bcfg.purge_fan_pct   = 40;
  g_bcfg.ign_fan_pct     = 55;
  g_bcfg.burnout_fan_pct = 60;
  g_bcfg.fan_enable      = 1u;
  g_bcfg.fan_max_hz10    = (uint16_t)APP_VFD_AUTO_MAX_HZ10_DEFAULT;
  g_bcfg.hi_delta10      = 100;
  g_bcfg.mid_delta10     = 40;
  g_bcfg.lo_delta10      = 10;

  g_bcfg.ign_feed_on_ms  = 1500;
  g_bcfg.ign_feed_off_ms = 8000;

  /* Dogrzewanie (H/M/L) â€“ startowe nastawy */
  g_bcfg.hi_on_ms  = 2000; g_bcfg.hi_off_ms  = 6000;  g_bcfg.hi_fan_pct  = 95;
  g_bcfg.mid_on_ms = 1500; g_bcfg.mid_off_ms = 9000;  g_bcfg.mid_fan_pct = 70;
  g_bcfg.lo_on_ms  = 1000; g_bcfg.lo_off_ms  = 14000; g_bcfg.lo_fan_pct  = 55;

  /* Podtrzymanie */
  g_bcfg.hold_on_ms  = 1000;
  g_bcfg.hold_off_ms = 45000;
  g_bcfg.hold_fan_pct = 30;

  /* Timings */
  g_bcfg.purge_ms        = 15000;
  g_bcfg.ign_max_ms      = 600000;
  g_bcfg.ign_fallback_ms = 240000;
  g_bcfg.ign_retry_max   = 3;
  g_bcfg.retry_purge_ms  = 60000;
  g_bcfg.burnout_min_ms  = 120000;  /* minimum 2 min */
  g_bcfg.burnout_max_ms  = 900000;  /* 15 min */
  g_bcfg.overheat_burn_ms = 300000; /* 5 min */

  /* Flame detect */
  g_bcfg.flame_abs10       = 1000; /* 100.0Â°C */
  g_bcfg.flame_rise10      = 150; /* 15.0Â°C */
  g_bcfg.burnout_spaliny10 = 500; /* 50.0Â°C */

  /* Afterburner defaults (bezpieczne, ale moĹĽesz zmieniÄ‡ w runtime przez komendy) */
  /* Default OFF to avoid automatic activation after cold boot/restart. */
  g_bcfg.ab_enable = 0;
  g_bcfg.flame_shift_en = (uint8_t)(APP_FLAME_SHIFT_TRIGGER_DEFAULT ? 1u : 0u);
  g_bcfg.ab_diff10 = 100;        /* 10.0Â°C */
  g_bcfg.ab_hold_diff10 = (int16_t)APP_AB_HOLD_DIFF10_DEFAULT; /* 0 = disabled in HOLD */
  g_bcfg.ab_min_pause_ms = 30000; /* 30 s */
  g_bcfg.ab_on_ms = 5000;         /* 5 s */

  g_bcfg.cwu_prio_enable = (uint8_t)(APP_CWU_PRIO_DEFAULT_EN ? 1u : 0u);
  g_bcfg.cwu_prio_temp10 = (int16_t)APP_CWU_PRIO_DEFAULT_TEMP10;
  if (g_bcfg.cwu_prio_temp10 < 200) g_bcfg.cwu_prio_temp10 = 200;
  if (g_bcfg.cwu_prio_temp10 > 900) g_bcfg.cwu_prio_temp10 = 900;

  /* Tunnel sprinkler defaults: disabled until configured. */
  g_bcfg.tspr_temp10 = 0;
  g_bcfg.tspr_on_ms = 0u;
  g_bcfg.feeder_shift_ms = 60000u; /* 1 min */
}


static void boiler_outputs_off(void)
{
  g_b.out_podajnik  = 0u;
  g_b.out_podajnik_ab = 0u;
  g_b.out_podajnik_shift = 0u;
  g_b.out_zapalarka = 0u;
  g_b.out_fan_pct   = 0u;
  g_b.ab_until_ms   = 0u;
  g_b.feeder_shift_until_ms = 0u;
  g_b.ab_active     = 0u;
}

static void boiler_overheat_resume_set(boiler_state_t st)
{
  g_b.overheat_resume_valid = 1u;
  g_b.overheat_resume_state = (uint8_t)st;
}

static boiler_state_t boiler_overheat_resume_resolve(void)
{
  boiler_state_t st = BOILER_ST_OFF;

  if (g_b.mode != BOILER_MODE_AUTO)
    return BOILER_ST_OFF;

  if (g_b.overheat_resume_valid == 0u)
    return BOILER_ST_HOLD;

  st = (boiler_state_t)g_b.overheat_resume_state;
  switch (st)
  {
    case BOILER_ST_OFF:
    case BOILER_ST_BURNOUT:
      return st;
    case BOILER_ST_WARMUP:
    case BOILER_ST_HOLD:
      return st;
    case BOILER_ST_IGN_PURGE:
    case BOILER_ST_IGNITION:
    case BOILER_ST_RETRY_PURGE:
      return BOILER_ST_HOLD;
    case BOILER_ST_ALARM:
    default:
      return BOILER_ST_HOLD;
  }
}

static void boiler_overheat_resume_clear(void)
{
  g_b.overheat_since_ms = 0u;
  g_b.overheat_resume_valid = 0u;
  g_b.overheat_resume_state = (uint8_t)BOILER_ST_OFF;
}

static void boiler_overheat_release(uint32_t now_ms)
{
  const boiler_state_t target = boiler_overheat_resume_resolve();

  g_b.alarm = BOILER_ALARM_NONE;
  g_b.alarm_latched = 0u;
  g_b.st_deadline_ms = 0u;
  boiler_overheat_resume_clear();

  if (target != g_b.st)
  {
    boiler_set_state(target, now_ms, BOILER_TR_OVERHEAT_CLEAR);
  }
  else
  {
    g_b.last_transition_reason = (uint8_t)BOILER_TR_OVERHEAT_CLEAR;
    g_b.last_transition_ms = now_ms;
  }

  event_push(MOD_EV_ALARM_RESET, (int16_t)BOILER_ALARM_OVERHEAT, (int16_t)BOILER_TR_OVERHEAT_CLEAR);
  boiler_persist_mark_dirty_urgent(now_ms);
}

static void boiler_set_state(boiler_state_t st, uint32_t now_ms, boiler_transition_reason_t why)
{
  const boiler_state_t prev = g_b.st;
  g_b.st = st;
  g_b.st_t0_ms = now_ms;
  g_b.st_deadline_ms = 0u;

  /* reset afterburner */
  g_b.ab_until_ms = 0u;
  g_b.feeder_shift_until_ms = 0u;
  g_b.flame_shift_seen_seq = g_mod.flame_on_seq;

  /* reset pulser */
  g_b.pulse_on = 0u;
  g_b.pulse_next_ms = 0u;
  g_b.pulse_on_ms = 0u;
  g_b.pulse_off_ms = 0u;

  /* reset trend */
  g_b.trend_t0_ms = now_ms;
  g_b.trend_t0_temp10 = 0;
  g_b.low_spaliny_since_ms = 0u;

  g_b.last_state_from = (uint8_t)prev;
  g_b.last_state_to = (uint8_t)st;
  g_b.last_transition_reason = (uint8_t)why;
  g_b.last_transition_ms = now_ms;
  event_push(MOD_EV_STATE_TRANSITION, (int16_t)prev, (int16_t)st);
  event_push(MOD_EV_STATE_REASON, (int16_t)st, (int16_t)why);
}

void modules_boiler_init(uint32_t now_ms)
{
  /* Defaults + safe OFF on boot */
  boiler_cfg_defaults();
  runtime_cfg_defaults();
  memset(&g_b, 0, sizeof(g_b));
  memset(&g_tspr, 0, sizeof(g_tspr));

  g_b.mode = BOILER_MODE_OFF;
  g_b.alarm = BOILER_ALARM_NONE;
  g_b.alarm_latched = 0u;
  g_b.last_start_block_reason = "none";
  g_b.temp_startup_grace_until_ms = now_ms + (uint32_t)APP_TEMP_STARTUP_GRACE_MS;
  g_b.temp_recover_since_ms = 0u;
  g_b.temp_fault_active = 0u;
  g_b.temp_fault_reset_used = 0u;
  g_b.temp_fault_reset_pulse_active = 0u;
  g_b.temp_fault_reset_prev_level = 0u;
  g_b.temp_fault_since_ms = 0u;
  g_b.temp_fault_valid_since_ms = 0u;
  g_b.temp_fault_reset_restore_ms = 0u;

  /* Force a first Modbus write to switch outputs OFF */
  g_b.last_podajnik  = 0xFFu;
  g_b.last_zapalarka = 0xFFu;
  g_b.last_fan_on    = 0xFFu;
#if (APP_VFD_AUTO_ENABLE != 0u)
  /* After MCU reboot the drive may still be running from a previous session,
     so force one explicit STOP/0Hz sync even while we boot into OFF. */
  g_b.last_fan_hz10 = 0xFFFFu;
  g_b.vfd_auto_owned = 1u;
  g_b.vfd_auto_next_ms = 0u;
#endif

  boiler_outputs_off();
  boiler_set_state(BOILER_ST_OFF, now_ms, BOILER_TR_BOOT_INIT);

  /* Restore persisted settings (if valid). */
  if (boiler_persist_load() == 0)
  {
    boiler_set_state(BOILER_ST_OFF, now_ms, BOILER_TR_BOOT_INIT);
    if ((g_b.autostart_en != 0u) &&
        (g_b.mode == BOILER_MODE_AUTO) &&
        (g_b.alarm_latched == 0u))
    {
      g_b.resume_pending = 1u;
      g_b.resume_at_ms = now_ms + (uint32_t)APP_AUTOSTART_DELAY_MS;
      g_b.pulse_force_start_off = 1u;
    }
  }
  else
  {
    g_b.mode = BOILER_MODE_OFF;
    g_b.autostart_en = 0u;
    (void)modules_boiler_set_target10(profile_target10(g_rt.profile_active));
  }

  boiler_apply_outputs(now_ms);
  g_boiler_inited = 1u;
}


static void boiler_pulser_cfg(uint32_t now_ms, uint32_t on_ms, uint32_t off_ms)
{
  const uint8_t force_start_off = g_b.pulse_force_start_off;
  g_b.pulse_force_start_off = 0u;
  g_b.pulse_on_ms  = on_ms;
  g_b.pulse_off_ms = off_ms;

  if (on_ms == 0u)
  {
    g_b.pulse_on = 0u;
    g_b.pulse_next_ms = now_ms + off_ms;
  }
  else if ((force_start_off != 0u) && (off_ms > 0u))
  {
    g_b.pulse_on = 0u;
    g_b.pulse_next_ms = now_ms + off_ms;
  }
  else
  {
    g_b.pulse_on = 1u;
    g_b.pulse_next_ms = now_ms + on_ms;
  }
}

static uint8_t boiler_state_allows_afterburner(boiler_state_t st, int16_t *out_required_diff10)
{
  if (st == BOILER_ST_WARMUP)
  {
    if (out_required_diff10) *out_required_diff10 = g_bcfg.ab_diff10;
    return 1u;
  }
  if (st == BOILER_ST_HOLD && (g_bcfg.ab_hold_diff10 > 0))
  {
    if (out_required_diff10) *out_required_diff10 = g_bcfg.ab_hold_diff10;
    return 1u;
  }
  return 0u;
}

static uint8_t boiler_afterburner_apply(uint8_t pod, uint32_t now_ms)
{
  int16_t t_przod10 = 0, t_srodek10 = 0;
  int16_t required_diff10 = 0;
  int rc_przod = -1, rc_srodek = -1;

  g_b.out_podajnik_ab = 0u;

  if ((boiler_state_allows_afterburner(g_b.st, &required_diff10) == 0u) ||
      (g_bcfg.ab_enable == 0u) ||
      (g_bcfg.ab_on_ms == 0u))
  {
    g_b.ab_until_ms = 0u;
    g_b.ab_active = 0u;
    return pod;
  }

  /* Continue current afterburner pulse */
  if (g_b.ab_until_ms != 0u && (int32_t)(now_ms - g_b.ab_until_ms) < 0)
  {
    g_b.ab_active = 1u;
    g_b.out_podajnik_ab = 1u;
    return 1u;
  }

  g_b.ab_until_ms = 0u;
  g_b.ab_active = 0u;

  /* Start only when base pulser/feed is OFF */
  if (pod != 0u)
    return pod;

  rc_przod = modules_get_t3_temp10(2u, &t_przod10);
  rc_srodek = modules_get_t3_temp10(3u, &t_srodek10);

  if ((rc_przod == 0) && (rc_srodek == 0))
  {
    const int16_t dt10 = (int16_t)(t_przod10 - t_srodek10);
    if (dt10 >= required_diff10)
    {
      const uint32_t since_ms = (uint32_t)(now_ms - g_b.last_pod_start_ms);
      if (since_ms >= g_bcfg.ab_min_pause_ms)
      {
        g_b.ab_until_ms = now_ms + g_bcfg.ab_on_ms;
        g_b.ab_active = 1u;
        g_b.out_podajnik_ab = 1u;
        return 1u;
      }
    }
  }

  return pod;
}

static uint8_t boiler_state_allows_flame_shift(boiler_state_t st)
{
  return (uint8_t)((st == BOILER_ST_WARMUP) || (st == BOILER_ST_HOLD));
}

static uint8_t boiler_flame_shift_apply(uint8_t pod, uint32_t now_ms)
{
  const uint8_t flame_shift_pending =
    (uint8_t)((g_bcfg.flame_shift_en != 0u) &&
              (g_mod.flame_valid != 0u) &&
              (g_mod.flame_state != 0u) &&
              (g_mod.flame_on_seq != g_b.flame_shift_seen_seq));

  g_b.out_podajnik_shift = 0u;

  if ((boiler_state_allows_flame_shift(g_b.st) == 0u) ||
      (g_bcfg.feeder_shift_ms == 0u) ||
      (g_bcfg.flame_shift_en == 0u))
  {
    g_b.feeder_shift_until_ms = 0u;
    g_b.flame_shift_seen_seq = g_mod.flame_on_seq;
    return pod;
  }

  if ((g_b.feeder_shift_until_ms != 0u) &&
      ((int32_t)(now_ms - g_b.feeder_shift_until_ms) < 0))
  {
    g_b.out_podajnik_shift = 1u;
    if (flame_shift_pending != 0u)
      g_b.flame_shift_seen_seq = g_mod.flame_on_seq;
    return 1u;
  }

  g_b.feeder_shift_until_ms = 0u;

  if (pod != 0u)
    return pod;

  if (flame_shift_pending != 0u)
  {
    g_b.feeder_shift_until_ms = now_ms + g_bcfg.feeder_shift_ms;
    g_b.out_podajnik_shift = 1u;
    g_b.flame_shift_seen_seq = g_mod.flame_on_seq;
    return 1u;
  }

  return pod;
}

static uint8_t boiler_pulser_run(uint32_t now_ms)
{
  if (g_b.pulse_on_ms == 0u && g_b.pulse_off_ms == 0u) return 0u;

  if ((int32_t)(now_ms - g_b.pulse_next_ms) >= 0)
  {
    if (g_b.pulse_on)
    {
      g_b.pulse_on = 0u;
      g_b.pulse_next_ms = now_ms + g_b.pulse_off_ms;
    }
    else
    {
      g_b.pulse_on = 1u;
      g_b.pulse_next_ms = now_ms + g_b.pulse_on_ms;
    }
  }
  return g_b.pulse_on;
}

static uint8_t boiler_output_relay(uint8_t out_idx)
{
  switch (out_idx)
  {
    case 0u: return (uint8_t)APP_RELAY_PODAJNIK;
    case 1u: return (uint8_t)APP_RELAY_ZAPALARKA;
    case 2u: return (uint8_t)APP_RELAY_WENTYLATOR;
    default: return 0u;
  }
}

/* Reconfigure cycle timings without forcing immediate podajnik start.
   Used when operator edits timings live from UI. */
static void boiler_pulser_cfg_preserve_phase(uint32_t now_ms, uint32_t on_ms, uint32_t off_ms)
{
  const uint8_t had_prev = (uint8_t)((g_b.pulse_on_ms != 0u) || (g_b.pulse_off_ms != 0u));
  const uint8_t was_on = g_b.pulse_on;

  g_b.pulse_on_ms = on_ms;
  g_b.pulse_off_ms = off_ms;

  if (on_ms == 0u)
  {
    g_b.pulse_on = 0u;
    g_b.pulse_next_ms = now_ms + off_ms;
    return;
  }
  if (off_ms == 0u)
  {
    g_b.pulse_on = 1u;
    g_b.pulse_next_ms = now_ms + on_ms;
    return;
  }

  /* If there was no active pulse config yet, start safely from OFF phase. */
  if (had_prev == 0u)
  {
    g_b.pulse_on = 0u;
    g_b.pulse_next_ms = now_ms + off_ms;
    return;
  }

  g_b.pulse_on = (uint8_t)(was_on ? 1u : 0u);
  g_b.pulse_next_ms = now_ms + (was_on ? on_ms : off_ms);
}

static uint8_t boiler_pod_start_pause_ok(uint32_t now_ms)
{
  const uint32_t required_off_ms = g_b.pulse_off_ms;
  if (required_off_ms == 0u) return 1u;

  /* Guard only a NEW start while the real podajnik relay is currently OFF. */
  if (g_b.last_podajnik != 0u) return 1u;
  if (g_b.last_pod_cycle_stop_ms == 0u) return 1u;

  return (uint8_t)(((uint32_t)(now_ms - g_b.last_pod_cycle_stop_ms) >= required_off_ms) ? 1u : 0u);
}

static void boiler_pod_enforce_min_pause(uint32_t now_ms)
{
  if ((g_b.out_podajnik != 0u) &&
      (g_b.out_podajnik_ab == 0u) &&
      (g_b.out_podajnik_shift == 0u) &&
      (boiler_pod_start_pause_ok(now_ms) == 0u))
  {
    g_b.out_podajnik = 0u;
  }
}

static uint8_t boiler_output_desired(uint8_t out_idx)
{
  switch (out_idx)
  {
    case 0u: return g_b.out_podajnik;
    case 1u: return g_b.out_zapalarka;
    case 2u: return (uint8_t)(((g_bcfg.fan_enable != 0u) && (g_b.out_fan_pct > 0u)) ? 1u : 0u);
    default: return 0u;
  }
}

static uint8_t *boiler_output_last_ptr(uint8_t out_idx)
{
  switch (out_idx)
  {
    case 0u: return &g_b.last_podajnik;
    case 1u: return &g_b.last_zapalarka;
    case 2u: return &g_b.last_fan_on;
    default: return NULL;
  }
}

static uint32_t boiler_output_backoff_ms(uint8_t tries)
{
  uint32_t v = (uint32_t)APP_BOILER_OUTPUT_RETRY_BACKOFF_MS;
  if (v == 0u) v = 80u;
  for (uint8_t i = 1u; i < tries; i++)
  {
    if (v >= (uint32_t)(APP_BOILER_OUTPUT_RETRY_MAX_BACKOFF_MS / 2u))
    {
      v = (uint32_t)APP_BOILER_OUTPUT_RETRY_MAX_BACKOFF_MS;
      break;
    }
    v *= 2u;
  }
  if (v > (uint32_t)APP_BOILER_OUTPUT_RETRY_MAX_BACKOFF_MS)
    v = (uint32_t)APP_BOILER_OUTPUT_RETRY_MAX_BACKOFF_MS;
  return v;
}

static void boiler_output_apply_one(uint8_t out_idx, uint8_t desired, uint32_t now_ms)
{
  uint8_t *last = boiler_output_last_ptr(out_idx);
  const uint8_t relay = boiler_output_relay(out_idx);
  if (!last || relay < 1u || relay > 16u) return;
  const uint8_t prev = *last;
  const uint8_t actual = relay_level(relay);

  if ((out_idx == 0u) &&
      (prev != 0u) &&
      (desired != 0u) &&
      (g_b.pod_active_from_ab != 0u) &&
      (g_b.out_podajnik_ab == 0u) &&
      (g_b.out_podajnik_shift == 0u))
  {
    /* Afterburner pulse flowed directly into the normal feeder ON phase.
       Treat the remainder as a normal cycle so its OFF edge re-arms the
       standard work pause. */
    g_b.pod_active_from_ab = 0u;
  }

  if ((g_b.out_retry_pending[out_idx] != 0u) &&
      (g_b.out_retry_desired[out_idx] != desired))
  {
    /* New command supersedes old pending retry. */
    g_b.out_retry_desired[out_idx] = desired;
    g_b.out_retry_tries[out_idx] = 0u;
    g_b.out_retry_next_ms[out_idx] = now_ms;
  }

  if ((g_b.out_retry_pending[out_idx] != 0u) &&
      ((int32_t)(now_ms - g_b.out_retry_next_ms[out_idx]) < 0))
  {
    return;
  }
  if ((g_b.out_retry_pending[out_idx] == 0u) && (*last == desired) && (actual == desired))
  {
    return;
  }

  const int rc = modules_set_relay16(relay, desired);
  if (rc == 0)
  {
    if (out_idx == 0u)
    {
      if ((prev == 0u) && (desired != 0u))
      {
        g_b.last_pod_start_ms = now_ms;
        g_b.pod_active_from_ab = (uint8_t)(((g_b.out_podajnik_ab != 0u) || (g_b.out_podajnik_shift != 0u)) ? 1u : 0u);
      }
      else if ((prev == 1u) && (desired == 0u))
      {
        g_b.last_pod_stop_ms = now_ms;
        if (g_b.pod_active_from_ab == 0u)
          g_b.last_pod_cycle_stop_ms = now_ms;
        g_b.pod_active_from_ab = 0u;
      }
    }
    *last = desired;
    g_b.out_retry_desired[out_idx] = desired;
    if (g_b.out_retry_pending[out_idx] != 0u)
    {
      event_push(MOD_EV_OUT_WRITE_RECOVER, (int16_t)(out_idx + 1u), (int16_t)g_b.out_retry_tries[out_idx]);
    }
    g_b.out_retry_pending[out_idx] = 0u;
    g_b.out_retry_tries[out_idx] = 0u;
    g_b.out_retry_next_ms[out_idx] = 0u;
  }
  else
  {
    if (g_b.out_retry_pending[out_idx] == 0u)
    {
      const int16_t rc16 = (int16_t)((rc < -32767) ? -32767 : (rc > 32767 ? 32767 : rc));
      event_push(MOD_EV_OUT_WRITE_FAIL, (int16_t)(out_idx + 1u), rc16);
    }
    g_b.out_retry_pending[out_idx] = 1u;
    g_b.out_retry_desired[out_idx] = desired;
    if (g_b.out_retry_tries[out_idx] < (uint8_t)APP_BOILER_OUTPUT_RETRY_MAX_ATTEMPTS)
      g_b.out_retry_tries[out_idx]++;
    g_b.out_retry_last_fail_ms[out_idx] = now_ms;
    g_b.out_retry_next_ms[out_idx] = now_ms + boiler_output_backoff_ms(g_b.out_retry_tries[out_idx]);
  }
}

static void boiler_apply_outputs(uint32_t now_ms)
{
  boiler_output_apply_one(0u, g_b.out_podajnik, now_ms);
  boiler_output_apply_one(1u, g_b.out_zapalarka, now_ms);
  boiler_output_apply_one(2u,
                          (uint8_t)(((g_bcfg.fan_enable != 0u) && (g_b.out_fan_pct > 0u)) ? 1u : 0u),
                          now_ms);
  boiler_vfd_auto_sync(now_ms);
}

static void boiler_alarm(boiler_alarm_t a, uint32_t now_ms)
{
  boiler_transition_reason_t tr = BOILER_TR_NONE;
  g_b.alarm = a;
  g_b.alarm_latched = 1u;
  memset(g_b.out_mm_active, 0, sizeof(g_b.out_mm_active));
  memset(g_b.out_mm_since_ms, 0, sizeof(g_b.out_mm_since_ms));
  g_b.out_mm_suspend_until_ms = now_ms + (uint32_t)APP_BOILER_MODE_SWITCH_MISMATCH_GRACE_MS;
  boiler_outputs_off();
  if (a == BOILER_ALARM_TEMP_DEGRADED_LONG) tr = BOILER_TR_TEMP_DEGRADED_LONG;
  else if (a == BOILER_ALARM_TEMP_INVALID) tr = BOILER_TR_TEMP_INVALID;
  else if (a == BOILER_ALARM_OVERHEAT) tr = BOILER_TR_OVERHEAT;
  else if (a == BOILER_ALARM_IGNITION_FAIL) tr = BOILER_TR_IGN_FAIL;
  else if (a == BOILER_ALARM_OUTPUT_MISMATCH) tr = BOILER_TR_OUTPUT_MISMATCH;
  else if (a == BOILER_ALARM_HW_FAILSAFE) tr = BOILER_TR_HW_FAILSAFE;
  boiler_set_state(BOILER_ST_ALARM, now_ms, tr);
  event_push(MOD_EV_ALARM_SET, (int16_t)a, (int16_t)tr);
  boiler_persist_mark_dirty_urgent(now_ms);
}

/* Public (RPi/UI) API â€“ declared here (we will wire protocol in netcmd.c next). */
uint8_t  modules_boiler_get_mode(void)      { return (uint8_t)g_b.mode; }
uint8_t  modules_boiler_get_state(void)     { return (uint8_t)g_b.st; }
uint8_t  modules_boiler_get_alarm(void)     { return (uint8_t)g_b.alarm; }
uint8_t  modules_boiler_get_alarm_latched(void) { return (uint8_t)g_b.alarm_latched; }
uint8_t  modules_boiler_get_autostart(void) { return (uint8_t)(g_b.autostart_en ? 1u : 0u); }
int16_t  modules_boiler_get_target10(void)  { return g_bcfg.sp_target10; }
int16_t  modules_boiler_get_max10(void)     { return g_bcfg.sp_max10; }
uint8_t  modules_boiler_get_fan_pct(void)   { return g_b.out_fan_pct; }
uint32_t modules_boiler_get_fan_inhibit_rem_ms(void)
{
  const uint32_t now_ms = HAL_GetTick();
  if (boiler_fan_inhibit_active(now_ms) == 0u) return 0u;
  return g_b.fan_inhibit_until_ms - now_ms;
}
uint8_t  modules_boiler_get_last_state_from(void) { return g_b.last_state_from; }
uint8_t  modules_boiler_get_last_state_to(void) { return g_b.last_state_to; }
uint8_t  modules_boiler_get_last_transition_reason(void) { return g_b.last_transition_reason; }
uint32_t modules_boiler_get_last_transition_ms(void) { return g_b.last_transition_ms; }
uint8_t  modules_boiler_get_temp_degraded(void) { return (uint8_t)(g_b.temp_degraded ? 1u : 0u); }

const char *modules_boiler_transition_reason_name(uint8_t reason)
{
  switch ((boiler_transition_reason_t)reason)
  {
    case BOILER_TR_BOOT_INIT: return "boot_init";
    case BOILER_TR_MODE_SWITCH: return "mode_switch";
    case BOILER_TR_USER_START: return "user_start";
    case BOILER_TR_USER_STOP: return "user_stop";
    case BOILER_TR_PURGE_DONE: return "purge_done";
    case BOILER_TR_FLAME_DETECTED: return "flame_detected";
    case BOILER_TR_IGN_RETRY: return "ign_retry";
    case BOILER_TR_IGN_FAIL: return "ign_fail";
    case BOILER_TR_RETRY_PURGE_DONE: return "retry_purge_done";
    case BOILER_TR_TARGET_REACHED: return "target_reached";
    case BOILER_TR_HYST_LOW_REHEAT: return "hyst_low_reheat";
    case BOILER_TR_BURNOUT_DONE: return "burnout_done";
    case BOILER_TR_TEMP_DEGRADED_LONG: return "temp_degraded_long";
    case BOILER_TR_TEMP_INVALID: return "temp_invalid";
    case BOILER_TR_OVERHEAT: return "overheat";
    case BOILER_TR_AUTOSTART_RESUME: return "autostart_resume";
    case BOILER_TR_ALARM_RESET: return "alarm_reset";
    case BOILER_TR_START_INTERLOCK: return "start_interlock";
    case BOILER_TR_OUTPUT_MISMATCH: return "output_mismatch";
    case BOILER_TR_HW_FAILSAFE: return "hw_failsafe";
    case BOILER_TR_LOW_SPALINY_TIMEOUT: return "low_spaliny_timeout";
    case BOILER_TR_OVERHEAT_CLEAR: return "overheat_clear";
    case BOILER_TR_NONE:
    default: return "none";
  }
}

uint8_t modules_boiler_get_start_interlock_ok(void)
{
  const char *r = NULL;
  return boiler_start_interlock_ok(HAL_GetTick(), &r);
}

const char *modules_boiler_get_last_start_block_reason(void)
{
  return (g_b.last_start_block_reason != NULL) ? g_b.last_start_block_reason : "none";
}

const char *modules_boiler_get_current_start_block_reason(void)
{
  const char *r = NULL;
  if (boiler_start_interlock_ok(HAL_GetTick(), &r) != 0u)
    return "none";
  return (r != NULL) ? r : "unknown";
}

uint8_t  modules_cwu_prio_get_active(void)
{
#if APP_CWU_PRIO_ENABLE
  return (uint8_t)(g_cwu.active ? 1u : 0u);
#else
  return 0u;
#endif
}

int modules_cwu_prio_set_enabled(uint8_t en)
{
#if APP_CWU_PRIO_ENABLE
  const uint8_t v = (uint8_t)(en ? 1u : 0u);
  if (g_bcfg.cwu_prio_enable != v)
  {
    g_bcfg.cwu_prio_enable = v;
    if (v == 0u)
    {
      g_cwu.active = 0u;
      g_cwu.sensors_ok_since_ms = 0u;
      g_cwu.sensors_bad_since_ms = 0u;
      g_cwu.last_change_ms = HAL_GetTick();
    }
    boiler_persist_mark_dirty(HAL_GetTick());
  }
  return 0;
#else
  (void)en;
  return -1;
#endif
}

int modules_cwu_prio_set_temp10(int16_t temp10)
{
#if APP_CWU_PRIO_ENABLE
  if (temp10 < 200) temp10 = 200;
  if (temp10 > 900) temp10 = 900;
  if (g_bcfg.cwu_prio_temp10 != temp10)
  {
    g_bcfg.cwu_prio_temp10 = temp10;
    boiler_persist_mark_dirty(HAL_GetTick());
  }
  return 0;
#else
  (void)temp10;
  return -1;
#endif
}

void modules_cwu_prio_get_cfg(uint8_t *out_en, int16_t *out_temp10)
{
#if APP_CWU_PRIO_ENABLE
  if (out_en) *out_en = (uint8_t)(g_bcfg.cwu_prio_enable ? 1u : 0u);
  if (out_temp10) *out_temp10 = g_bcfg.cwu_prio_temp10;
#else
  if (out_en) *out_en = 0u;
  if (out_temp10) *out_temp10 = 0;
#endif
}

uint8_t modules_profile_get_active(void)
{
  return g_rt.profile_active;
}

uint8_t modules_profile_get_source(void)
{
  return g_rt.profile_source;
}

int modules_profile_set_active(uint8_t profile, uint8_t source)
{
  if (profile_is_valid(profile) == 0u) return -1;
  if (source > MODULES_PROFILE_SOURCE_SCHEDULE) return -2;
  profile_apply_setpoint(profile, source, HAL_GetTick());
  event_push(MOD_EV_PROFILE_SWITCH, (int16_t)profile, (int16_t)source);
  return 0;
}

uint8_t modules_schedule_get_enabled(void)
{
  return (uint8_t)(g_rt.schedule_enabled ? 1u : 0u);
}

void modules_schedule_set_enabled(uint8_t en)
{
  const uint8_t v = (uint8_t)(en ? 1u : 0u);
  if (g_rt.schedule_enabled == v) return;
  g_rt.schedule_enabled = v;
  g_rt.sch_last_minute_stamp = 0u;
  if ((v == 0u) && (g_rt.profile_source == MODULES_PROFILE_SOURCE_SCHEDULE))
  {
    g_rt.profile_source = MODULES_PROFILE_SOURCE_MANUAL;
  }
  boiler_persist_mark_dirty(HAL_GetTick());
  if (v != 0u) schedule_task(HAL_GetTick());
}

int modules_schedule_slot_set(uint8_t idx_1to3, uint16_t minute_of_day, uint8_t profile)
{
  if (idx_1to3 < 1u || idx_1to3 > 3u) return -1;
  if (minute_of_day > 1439u) return -2;
  if (profile_is_valid(profile) == 0u) return -3;
  g_rt.slots[idx_1to3 - 1u].minute_of_day = minute_of_day;
  g_rt.slots[idx_1to3 - 1u].profile = profile;
  g_rt.sch_last_minute_stamp = 0u;
  boiler_persist_mark_dirty(HAL_GetTick());
  return 0;
}

int modules_schedule_slot_get(uint8_t idx_1to3, modules_schedule_slot_t *out_slot)
{
  if (!out_slot) return -1;
  if (idx_1to3 < 1u || idx_1to3 > 3u) return -2;
  *out_slot = g_rt.slots[idx_1to3 - 1u];
  return 0;
}

void modules_speed_cwu_get(uint8_t *out_en, uint16_t *out_fan_hz10,
                           uint8_t *out_ab_force, uint8_t *out_auto_off_lt_cwu)
{
  if (out_en) *out_en = g_rt.speed_cwu_en;
  if (out_fan_hz10) *out_fan_hz10 = g_rt.speed_cwu_fan_hz10;
  if (out_ab_force) *out_ab_force = g_rt.speed_cwu_ab_force;
  if (out_auto_off_lt_cwu) *out_auto_off_lt_cwu = g_rt.speed_cwu_auto_off_lt_cwu;
}

int modules_speed_cwu_set(uint8_t en, uint16_t fan_hz10, uint8_t ab_force, uint8_t auto_off_lt_cwu)
{
  if (fan_hz10 > 1000u) return -1;
  g_rt.speed_cwu_en = (uint8_t)(en ? 1u : 0u);
  g_rt.speed_cwu_fan_hz10 = fan_hz10;
  g_rt.speed_cwu_ab_force = (uint8_t)(ab_force ? 1u : 0u);
  g_rt.speed_cwu_auto_off_lt_cwu = (uint8_t)(auto_off_lt_cwu ? 1u : 0u);
  boiler_persist_mark_dirty(HAL_GetTick());
  return 0;
}

int modules_pump_unlock_temp_set10(int16_t temp10)
{
  int16_t prev = modules_pump_unlock_temp_get10();
  if (temp10 < 0) temp10 = 0;
  if (temp10 > 1100) temp10 = 1100;
#if APP_CWU_PRIO_ENABLE
  g_pump_unlock_temp10 = temp10;
#else
  (void)temp10;
#endif
  if (prev != temp10) boiler_persist_mark_dirty(HAL_GetTick());
  return 0;
}

int16_t modules_pump_unlock_temp_get10(void)
{
#if APP_CWU_PRIO_ENABLE
  return g_pump_unlock_temp10;
#else
  return (int16_t)APP_PUMP_UNLOCK_TEMP10;
#endif
}

static uint8_t tspr_cfg_enabled(void)
{
  return (uint8_t)((g_bcfg.tspr_temp10 > 0) && (g_bcfg.tspr_on_ms > 0u));
}

static uint8_t tspr_effective_demand(void)
{
  return (uint8_t)((g_tspr.manual_intent != 0u) || (g_tspr.auto_active != 0u));
}

static const char *tspr_state_name(uint8_t state)
{
  switch (state)
  {
    case TSPR_DISABLED: return "DISABLED";
    case TSPR_ARMED: return "ARMED";
    case TSPR_ACTIVE: return "ACTIVE";
    case TSPR_WAIT_REARM: return "WAIT_REARM";
    case TSPR_WAIT_RISE: return "WAIT_RISE";
    default: return "UNKNOWN";
  }
}

int modules_tspr_set_temp10(int16_t temp10)
{
  if (temp10 < 0 || temp10 > 1200) return -1;
  if (g_bcfg.tspr_temp10 != temp10)
  {
    g_bcfg.tspr_temp10 = temp10;
    boiler_persist_mark_dirty(HAL_GetTick());
  }
  return 0;
}

int modules_tspr_set_on_ms(uint32_t on_ms)
{
  if (on_ms > 600000u) return -1;
  if (g_bcfg.tspr_on_ms != on_ms)
  {
    g_bcfg.tspr_on_ms = on_ms;
    boiler_persist_mark_dirty(HAL_GetTick());
  }
  return 0;
}

int modules_feeder_shift_set_ms(uint32_t on_ms)
{
  if (on_ms < 60000u) on_ms = 60000u;
  if (on_ms > 300000u) on_ms = 300000u;
  if (g_bcfg.feeder_shift_ms != on_ms)
  {
    g_bcfg.feeder_shift_ms = on_ms;
    boiler_persist_mark_dirty(HAL_GetTick());
  }
  return 0;
}

int modules_boiler_set_burnout_spaliny10(int16_t temp10)
{
  if (temp10 < 200) temp10 = 200;
  if (temp10 > 1200) temp10 = 1200;
  if (g_bcfg.burnout_spaliny10 != temp10)
  {
    g_bcfg.burnout_spaliny10 = temp10;
    boiler_persist_mark_dirty(HAL_GetTick());
  }
  return 0;
}

int16_t modules_boiler_get_burnout_spaliny10(void)
{
  return g_bcfg.burnout_spaliny10;
}

void modules_tspr_get_cfg(int16_t *out_temp10, uint32_t *out_on_ms)
{
  if (out_temp10) *out_temp10 = g_bcfg.tspr_temp10;
  if (out_on_ms) *out_on_ms = g_bcfg.tspr_on_ms;
}

uint32_t modules_feeder_shift_get_ms(void)
{
  return g_bcfg.feeder_shift_ms;
}

const char *modules_tspr_get_state_name(void)
{
  return tspr_state_name(g_tspr.state);
}

void modules_tspr_get_status(uint8_t *out_auto_active,
                             uint8_t *out_sensor_ok,
                             uint32_t *out_remain_ms,
                             uint32_t *out_last_trigger_ms)
{
  const uint32_t now_ms = HAL_GetTick();
  uint32_t remain_ms = 0u;
  if ((g_tspr.auto_active != 0u) &&
      (g_tspr.active_until_ms != 0u) &&
      ((int32_t)(g_tspr.active_until_ms - now_ms) > 0))
  {
    remain_ms = g_tspr.active_until_ms - now_ms;
  }
  if (out_auto_active) *out_auto_active = (uint8_t)(g_tspr.auto_active ? 1u : 0u);
  if (out_sensor_ok) *out_sensor_ok = (uint8_t)(g_tspr.sensor_ok ? 1u : 0u);
  if (out_remain_ms) *out_remain_ms = remain_ms;
  if (out_last_trigger_ms) *out_last_trigger_ms = g_tspr.last_trigger_ms;
}

static uint16_t pump_bit_from_relay(uint8_t relay_1to16)
{
  if (relay_1to16 < 1u || relay_1to16 > 16u) return 0u;
  return (uint16_t)(1u << (relay_1to16 - 1u));
}

static int pump_key_to_relay(uint8_t pump_key, uint8_t *out_relay)
{
  if (!out_relay) return -1;
  switch (pump_key)
  {
    case MODULES_PUMP_CWU:           *out_relay = (uint8_t)APP_RELAY_POMPA_CWU; break;
    case MODULES_PUMP_CYR:           *out_relay = (uint8_t)APP_RELAY_POMPA_CYR; break;
    case MODULES_PUMP_DOM_CO:        *out_relay = (uint8_t)APP_RELAY_POMPA_DOM_CO; break;
    case MODULES_PUMP_DOM_PODL:      *out_relay = (uint8_t)APP_RELAY_POMPA_DOM_PODL; break;
    case MODULES_PUMP_WARSZTAT_CO:   *out_relay = (uint8_t)APP_RELAY_POMPA_WARSZTAT_CO; break;
    case MODULES_PUMP_WARSZTAT_HTR:  *out_relay = (uint8_t)APP_RELAY_POMPA_WARSZTAT_HTR; break;
    case MODULES_PUMP_WARSZTAT_HTR2: *out_relay = (uint8_t)APP_RELAY_POMPA_WARSZTAT_HTR2; break;
    case MODULES_PUMP_ZRASZACZ_TUNELU: *out_relay = (uint8_t)APP_RELAY_ZRASZACZ_TUNELU; break;
    case MODULES_PUMP_PSIARNIA_CO:   *out_relay = (uint8_t)APP_RELAY_POMPA_PSIARNIA_CO; break;
    case MODULES_PUMP_PSIARNIA_PODL: *out_relay = (uint8_t)APP_RELAY_POMPA_PSIARNIA_PODL; break;
    default: return -2;
  }
  if (*out_relay < 1u || *out_relay > 16u) return -3;
  return 0;
}

int modules_pump_intent_set(uint8_t pump_key, uint8_t on)
{
  uint8_t relay = 0u;
  if (pump_key == MODULES_PUMP_ZRASZACZ_TUNELU)
  {
    g_tspr.manual_intent = (uint8_t)(on ? 1u : 0u);
    return 0;
  }
  if (pump_key_to_relay(pump_key, &relay) != 0) return -2;

#if APP_CWU_PRIO_ENABLE
  const uint16_t before = g_cwu.shadow_pumps;
  cwu_shadow_set(relay, (uint8_t)(on ? 1u : 0u));
  g_cwu.shadow_valid = 1u;
  if (before != g_cwu.shadow_pumps)
  {
    boiler_persist_mark_dirty_urgent(HAL_GetTick());
    (void)modules_settings_save_now();
  }
  return 0;
#else
  return modules_set_relay16(relay, (uint8_t)(on ? 1u : 0u));
#endif
}

int modules_pump_intent_get(uint8_t pump_key, uint8_t *out_on)
{
  uint8_t relay = 0u;
  uint16_t bit = 0u;
  if (!out_on) return -1;
  if (pump_key == MODULES_PUMP_ZRASZACZ_TUNELU)
  {
    *out_on = tspr_effective_demand();
    return 0;
  }
  if (pump_key_to_relay(pump_key, &relay) != 0) return -2;
  bit = pump_bit_from_relay(relay);
  if (bit == 0u) return -3;

#if APP_CWU_PRIO_ENABLE
  if (g_cwu.shadow_valid)
    *out_on = (uint8_t)((g_cwu.shadow_pumps & bit) ? 1u : 0u);
  else
    *out_on = (uint8_t)((g_mod.rel16 & bit) ? 1u : 0u);
#else
  *out_on = (uint8_t)((g_mod.rel16 & bit) ? 1u : 0u);
#endif
  return 0;
}

int modules_pump_actual_get(uint8_t pump_key, uint8_t *out_on)
{
  uint8_t relay = 0u;
  uint16_t bit = 0u;
  if (!out_on) return -1;
  if (pump_key_to_relay(pump_key, &relay) != 0) return -2;
  bit = pump_bit_from_relay(relay);
  if (bit == 0u) return -3;
  *out_on = (uint8_t)((g_mod.rel16 & bit) ? 1u : 0u);
  return 0;
}

const char *modules_pump_reason_get(uint8_t pump_key)
{
  uint8_t intent = 0u, actual = 0u;
  const int16_t unlock10 = modules_pump_unlock_temp_get10();
  const uint8_t overheat_force = overheat_pump_force_active();
  int16_t tcwu10 = 0;
  int16_t tzcwu10 = 0;
  uint8_t tcwu_ok = 0u;
  uint8_t tzcwu_ok = 0u;
  tcwu_ok = cwu_temp_read10(&tcwu10);
  tzcwu_ok = zcwu_temp_read10(&tzcwu10);
  if (modules_pump_intent_get(pump_key, &intent) != 0) return "unknown";
  if (modules_pump_actual_get(pump_key, &actual) != 0) return "unknown";

  if (pump_key == MODULES_PUMP_ZRASZACZ_TUNELU)
  {
    const uint8_t auto_cfg_enabled = tspr_cfg_enabled();
    const uint8_t effective = tspr_effective_demand();
    if ((auto_cfg_enabled == 0u) && (g_tspr.manual_intent == 0u) && (actual == 0u))
      return "sprinkler_disabled";
    if ((g_tspr.auto_active != 0u) && (actual != 0u))
      return "sprinkler_auto_active";
    if (((g_tspr.state == TSPR_WAIT_REARM) || (g_tspr.state == TSPR_WAIT_RISE)) &&
        (g_tspr.manual_intent == 0u) &&
        (actual == 0u))
      return "sprinkler_wait_rearm";
    if ((auto_cfg_enabled != 0u) && (g_tspr.sensor_ok == 0u) && (g_tspr.manual_intent == 0u) && (actual == 0u))
      return "blocked_tunnel_middle_invalid";
    if ((g_tspr.manual_intent != 0u) && (actual != 0u))
      return "manual_on_applied";
    if ((g_tspr.manual_intent == 0u) && (g_tspr.auto_active == 0u) && (actual == 0u))
      return "intent_off_applied";
    if (effective != actual)
      return "failsafe";
    return "unknown";
  }

  if (modules_boiler_get_mode() == MODULES_BOILER_MODE_MANUAL)
  {
    if ((intent == 0u) && (actual != 0u))
      return "relay_on_with_intent_off";
    if ((intent != 0u) && (actual == 0u))
      return "blocked_or_waiting";
  }

  if ((overheat_force != 0u) && (actual != 0u))
    return "overheat_forced";

  if ((g_mod.temp_valid == 0u) && (intent != 0u) && (actual == 0u))
    return "blocked_sensor_invalid";

  if ((pump_key == MODULES_PUMP_CWU) &&
      (intent != 0u) &&
      (actual == 0u) &&
      (cwu_pump_block_reason(actual, HAL_GetTick(), g_mod.temp_valid, g_mod.temp10, tcwu_ok, tcwu10, tzcwu_ok, tzcwu10) == 2u))
    return "blocked_zcwu_lt_cwu";

  if ((pump_key == MODULES_PUMP_CWU) &&
      (intent != 0u) &&
      (actual == 0u) &&
      (cwu_pump_block_reason(actual, HAL_GetTick(), g_mod.temp_valid, g_mod.temp10, tcwu_ok, tcwu10, tzcwu_ok, tzcwu10) == 1u))
    return "blocked_cwu_temp_lt_cwu";

#if APP_CWU_PRIO_ENABLE
  if ((pump_key == MODULES_PUMP_CWU) &&
      (g_cwu.active != 0u) &&
      (actual != 0u))
    return "cwu_priority";

  if ((g_cwu.active != 0u) &&
      (pump_key != MODULES_PUMP_CWU) &&
      (pump_key != MODULES_PUMP_CYR) &&
      (intent != actual))
    return "cwu_priority";
#endif

  if ((pump_key != MODULES_PUMP_CWU) &&
      (pump_key != MODULES_PUMP_CYR) &&
      (unlock10 > 0) &&
      (g_mod.temp_valid != 0u) &&
      (g_mod.temp10 < unlock10) &&
      (intent != 0u) &&
      (actual == 0u))
    return "blocked_unlock_temp";

  if ((modules_boiler_get_alarm() != MODULES_BOILER_ALARM_NONE) &&
      (modules_boiler_get_alarm() != MODULES_BOILER_ALARM_OVERHEAT) &&
      (intent != 0u) && (actual == 0u))
    return "blocked_alarm";

  if ((intent != 0u) && (actual != 0u)) return "intent_on_applied";
  if ((intent == 0u) && (actual == 0u)) return "intent_off_applied";
  if ((intent != 0u) && (actual == 0u)) return "failsafe";
  return "unknown";
}

static uint8_t boiler_mode_sanitize(uint8_t mode_u8)
{
  if (mode_u8 == (uint8_t)BOILER_MODE_OFF) return mode_u8;
  if (mode_u8 == (uint8_t)BOILER_MODE_AUTO) return mode_u8;
  if (mode_u8 == (uint8_t)BOILER_MODE_MANUAL) return mode_u8;
  return (uint8_t)BOILER_MODE_OFF;
}

static void boiler_persist_mark_dirty_ex(uint32_t now_ms, uint8_t urgent)
{
  uint32_t due = now_ms + (uint32_t)APP_SETTINGS_SAVE_DEBOUNCE_MS;
  if ((urgent == 0u) && (g_b.persist_last_ok_ms != 0u))
  {
    const uint32_t min_due = g_b.persist_last_ok_ms + (uint32_t)APP_SETTINGS_SAVE_MIN_INTERVAL_MS;
    if ((int32_t)(due - min_due) < 0) due = min_due;
  }
  g_b.persist_dirty = 1u;
  if (urgent != 0u) g_b.persist_urgent = 1u;
  if (g_b.persist_due_ms == 0u)
  {
    g_b.persist_due_ms = due;
  }
  else if (urgent != 0u)
  {
    if ((int32_t)(due - g_b.persist_due_ms) < 0) g_b.persist_due_ms = due;
  }
  else
  {
    if ((int32_t)(due - g_b.persist_due_ms) > 0) g_b.persist_due_ms = due;
  }
}

static void boiler_persist_mark_dirty_urgent(uint32_t now_ms)
{
  boiler_persist_mark_dirty_ex(now_ms, 1u);
}

static void boiler_persist_mark_dirty(uint32_t now_ms)
{
  boiler_persist_mark_dirty_ex(now_ms, 0u);
}

static void persist_res_set_u16(uint8_t *res, uint8_t off, uint16_t v)
{
  if (!res || off > 7u) return;
  res[off] = (uint8_t)(v & 0xFFu);
  res[(uint8_t)(off + 1u)] = (uint8_t)((v >> 8) & 0xFFu);
}

static uint16_t persist_res_get_u16(const uint8_t *res, uint8_t off)
{
  if (!res || off > 7u) return 0u;
  return (uint16_t)((uint16_t)res[off] | ((uint16_t)res[(uint8_t)(off + 1u)] << 8));
}

static void boiler_persist_build_record(boiler_persist_record_t *rec, uint32_t seq)
{
  if (!rec) return;
  memset(rec, 0, sizeof(*rec));
  rec->magic = BOILER_PERSIST_MAGIC;
  rec->version = BOILER_PERSIST_VERSION;
  rec->size = sizeof(*rec);
  rec->seq = seq;
  rec->sp_target10 = g_bcfg.sp_target10;
  rec->sp_max10 = g_bcfg.sp_max10;
  rec->pump_unlock10 = modules_pump_unlock_temp_get10();
  rec->mode = boiler_mode_sanitize((uint8_t)g_b.mode);
  rec->autostart = (uint8_t)(g_b.autostart_en ? 1u : 0u);
  rec->alarm_latched = (uint8_t)(g_b.alarm_latched ? 1u : 0u);
  rec->profile_active = g_rt.profile_active;
  rec->profile_source = g_rt.profile_source;
  rec->schedule_enabled = g_rt.schedule_enabled;
  rec->speed_cwu_en = g_rt.speed_cwu_en;
  rec->speed_cwu_fan_hz10 = g_rt.speed_cwu_fan_hz10;
  rec->speed_cwu_ab_force = g_rt.speed_cwu_ab_force;
  rec->speed_cwu_auto_off_lt_cwu = g_rt.speed_cwu_auto_off_lt_cwu;
  rec->rtc_tz_min = g_rt.rtc_tz_min;
  rec->rtc_synced = g_rt.rtc_synced;
  rec->rtc_epoch_s = modules_time_epoch_now(HAL_GetTick());
#if APP_CWU_PRIO_ENABLE
  rec->shadow_pumps = g_cwu.shadow_pumps;
#else
  rec->shadow_pumps = 0u;
#endif
  for (uint8_t i = 0u; i < 3u; i++)
  {
    rec->sch_minute_of_day[i] = g_rt.slots[i].minute_of_day;
    rec->sch_profile[i] = g_rt.slots[i].profile;
  }
  rec->cwu_prio_en = (uint8_t)(g_bcfg.cwu_prio_enable ? 1u : 0u);
  rec->flame_shift_en = (uint8_t)(g_bcfg.flame_shift_en ? 1u : 0u);
  rec->cwu_prio_temp10 = g_bcfg.cwu_prio_temp10;
  rec->tspr_temp10 = g_bcfg.tspr_temp10;
  rec->tspr_on_s = (uint16_t)((g_bcfg.tspr_on_ms + 500u) / 1000u);
  rec->feeder_shift_s = (uint16_t)((g_bcfg.feeder_shift_ms + 500u) / 1000u);
  rec->fan_enable = (uint8_t)(g_bcfg.fan_enable ? 1u : 0u);
  rec->purge_fan_pct = g_bcfg.purge_fan_pct;
  rec->ign_fan_pct = g_bcfg.ign_fan_pct;
  rec->hi_fan_pct = g_bcfg.hi_fan_pct;
  rec->mid_fan_pct = g_bcfg.mid_fan_pct;
  rec->lo_fan_pct = g_bcfg.lo_fan_pct;
  rec->hold_fan_pct = g_bcfg.hold_fan_pct;
  rec->burnout_fan_pct = g_bcfg.burnout_fan_pct;
  rec->fan_max_hz10 = g_bcfg.fan_max_hz10;
  rec->fan_hi_delta10 = g_bcfg.hi_delta10;
  rec->fan_mid_delta10 = g_bcfg.mid_delta10;
  rec->fan_lo_delta10 = g_bcfg.lo_delta10;
  rec->ab_enable = (uint8_t)(g_bcfg.ab_enable ? 1u : 0u);
  rec->ab_diff10 = g_bcfg.ab_diff10;
  rec->ab_hold_diff10 = g_bcfg.ab_hold_diff10;
  rec->ab_min_pause_ms = g_bcfg.ab_min_pause_ms;
  rec->ab_on_ms = g_bcfg.ab_on_ms;
  rec->burnout_spaliny10 = g_bcfg.burnout_spaliny10;
  /* Persist cycle timings in reserved bytes (0.1s units) for backward compatibility. */
  {
    uint32_t won = (g_bcfg.hi_on_ms + 50u) / 100u;
    uint32_t woff = (g_bcfg.hi_off_ms + 50u) / 100u;
    uint32_t hon = (g_bcfg.hold_on_ms + 50u) / 100u;
    uint32_t hoff = (g_bcfg.hold_off_ms + 50u) / 100u;
    if (won > 65535u) won = 65535u;
    if (woff > 65535u) woff = 65535u;
    if (hon > 65535u) hon = 65535u;
    if (hoff > 65535u) hoff = 65535u;
    persist_res_set_u16(rec->reserved, 0u, (uint16_t)won);
    persist_res_set_u16(rec->reserved, 2u, (uint16_t)woff);
    persist_res_set_u16(rec->reserved, 4u, (uint16_t)hon);
    persist_res_set_u16(rec->reserved, 6u, (uint16_t)hoff);
    rec->reserved[8] = 0xA5u;
  }
}

static int boiler_persist_validate_payload(const boiler_persist_record_t *rec)
{
  if (!rec) return -1;
  if (rec->sp_target10 < 0 || rec->sp_target10 > 950) return -2;
  if (rec->sp_max10 < 300 || rec->sp_max10 > 1100) return -3;
  if (rec->pump_unlock10 < 0 || rec->pump_unlock10 > 1100) return -4;
  if (boiler_mode_sanitize(rec->mode) != rec->mode) return -5;
  if (profile_is_valid(rec->profile_active) == 0u) return -6;
  if (rec->profile_source > MODULES_PROFILE_SOURCE_SCHEDULE) return -7;
  for (uint8_t i = 0u; i < 3u; i++)
  {
    if (rec->sch_minute_of_day[i] > 1439u) return -8;
    if (profile_is_valid(rec->sch_profile[i]) == 0u) return -9;
  }
  if (rec->speed_cwu_fan_hz10 > 1000u) return -10;
  if (rec->rtc_tz_min < -720 || rec->rtc_tz_min > 840) return -11;
  if (rec->cwu_prio_en > 1u) return -12;
  if (rec->flame_shift_en > 1u) return -27;
  if (rec->cwu_prio_temp10 < 200 || rec->cwu_prio_temp10 > 900) return -13;
  if (rec->tspr_temp10 < 0 || rec->tspr_temp10 > 1200) return -14;
  if (rec->tspr_on_s > 600u) return -15;
  if (rec->feeder_shift_s > 300u) return -26;
  if (rec->fan_enable > 1u) return -16;
  if (rec->purge_fan_pct > 100u || rec->ign_fan_pct > 100u ||
      rec->hi_fan_pct > 100u || rec->mid_fan_pct > 100u ||
      rec->lo_fan_pct > 100u || rec->hold_fan_pct > 100u ||
      rec->burnout_fan_pct > 100u) return -17;
  if (rec->fan_max_hz10 > 1000u) return -18;
  if (rec->fan_hi_delta10 < 0 || rec->fan_mid_delta10 < 0 || rec->fan_lo_delta10 < 0) return -19;
  if (!(rec->fan_hi_delta10 >= rec->fan_mid_delta10 && rec->fan_mid_delta10 >= rec->fan_lo_delta10)) return -20;
  if (rec->ab_enable > 1u) return -21;
  if (rec->ab_diff10 < 0 || rec->ab_diff10 > 800) return -22;
  if (rec->ab_hold_diff10 < 0 || rec->ab_hold_diff10 > 1000) return -23;
  if (rec->ab_min_pause_ms > 600000u) return -24;
  if (rec->ab_on_ms > 60000u) return -25;
  if (rec->burnout_spaliny10 < 200 || rec->burnout_spaliny10 > 1200) return -25;
  return 0;
}

static int boiler_persist_load(void)
{
  boiler_persist_record_t a;
  boiler_persist_record_t b;
  int ra = persist_slot_read(0u, &a);
  int rb = persist_slot_read(1u, &b);
  const boiler_persist_record_t *best = NULL;
  uint8_t best_slot = 0u;

  if (ra == 0 && boiler_persist_validate_payload(&a) != 0) ra = -100;
  if (rb == 0 && boiler_persist_validate_payload(&b) != 0) rb = -100;

  if (ra == 0 && rb == 0)
  {
    if ((int32_t)(a.seq - b.seq) >= 0)
    {
      best = &a;
      best_slot = 0u;
    }
    else
    {
      best = &b;
      best_slot = 1u;
    }
  }
  else if (ra == 0)
  {
    best = &a;
    best_slot = 0u;
  }
  else if (rb == 0)
  {
    best = &b;
    best_slot = 1u;
  }
  else
  {
    g_persist.loaded = 0u;
    g_persist.active_slot = 0u;
    g_persist.seq = 0u;
    return -1;
  }

  g_bcfg.sp_target10 = best->sp_target10;
  g_bcfg.sp_max10 = best->sp_max10;
  g_pump_unlock_temp10 = best->pump_unlock10;
  if (g_pump_unlock_temp10 < 0) g_pump_unlock_temp10 = 0;
  if (g_pump_unlock_temp10 > 1100) g_pump_unlock_temp10 = 1100;
  g_b.mode = (boiler_mode_t)boiler_mode_sanitize(best->mode);
  g_b.autostart_en = (uint8_t)(best->autostart ? 1u : 0u);
  g_b.alarm_latched = (uint8_t)(best->alarm_latched ? 1u : 0u);
  g_rt.profile_active = profile_is_valid(best->profile_active) ? best->profile_active : MODULES_PROFILE_KOMFORT;
  g_rt.profile_source = (best->profile_source <= MODULES_PROFILE_SOURCE_SCHEDULE) ? best->profile_source : MODULES_PROFILE_SOURCE_MANUAL;
  g_rt.schedule_enabled = (uint8_t)(best->schedule_enabled ? 1u : 0u);
  g_rt.speed_cwu_en = (uint8_t)(best->speed_cwu_en ? 1u : 0u);
  g_rt.speed_cwu_fan_hz10 = (best->speed_cwu_fan_hz10 <= 1000u) ? best->speed_cwu_fan_hz10 : 550u;
  g_rt.speed_cwu_ab_force = (uint8_t)(best->speed_cwu_ab_force ? 1u : 0u);
  g_rt.speed_cwu_auto_off_lt_cwu = (uint8_t)(best->speed_cwu_auto_off_lt_cwu ? 1u : 0u);
  g_rt.rtc_tz_min = best->rtc_tz_min;
  if (g_rt.rtc_tz_min < -720) g_rt.rtc_tz_min = -720;
  if (g_rt.rtc_tz_min > 840) g_rt.rtc_tz_min = 840;
  g_rt.rtc_synced = (uint8_t)(best->rtc_synced ? 1u : 0u);
  g_rt.rtc_epoch_s = best->rtc_epoch_s;
  g_rt.rtc_sync_tick_ms = HAL_GetTick();
  g_rt.sch_last_minute_stamp = 0u;
  g_bcfg.cwu_prio_enable = (uint8_t)(best->cwu_prio_en ? 1u : 0u);
  g_bcfg.flame_shift_en = (uint8_t)(best->flame_shift_en ? 1u : 0u);
  g_bcfg.cwu_prio_temp10 = best->cwu_prio_temp10;
  if (g_bcfg.cwu_prio_temp10 < 200) g_bcfg.cwu_prio_temp10 = 200;
  if (g_bcfg.cwu_prio_temp10 > 900) g_bcfg.cwu_prio_temp10 = 900;
  g_bcfg.tspr_temp10 = best->tspr_temp10;
  if (g_bcfg.tspr_temp10 < 0) g_bcfg.tspr_temp10 = 0;
  if (g_bcfg.tspr_temp10 > 1200) g_bcfg.tspr_temp10 = 1200;
  g_bcfg.tspr_on_ms = (uint32_t)((best->tspr_on_s > 600u ? 600u : best->tspr_on_s) * 1000u);
  g_bcfg.feeder_shift_ms = (uint32_t)((best->feeder_shift_s > 300u ? 300u : best->feeder_shift_s) * 1000u);
  if (g_bcfg.feeder_shift_ms < 60000u) g_bcfg.feeder_shift_ms = 60000u;
  g_bcfg.fan_enable = (uint8_t)(best->fan_enable ? 1u : 0u);
  g_bcfg.purge_fan_pct = (best->purge_fan_pct <= 100u) ? best->purge_fan_pct : 40u;
  g_bcfg.ign_fan_pct = (best->ign_fan_pct <= 100u) ? best->ign_fan_pct : 55u;
  g_bcfg.hi_fan_pct = (best->hi_fan_pct <= 100u) ? best->hi_fan_pct : 95u;
  g_bcfg.mid_fan_pct = (best->mid_fan_pct <= 100u) ? best->mid_fan_pct : 70u;
  g_bcfg.lo_fan_pct = (best->lo_fan_pct <= 100u) ? best->lo_fan_pct : 55u;
  g_bcfg.hold_fan_pct = (best->hold_fan_pct <= 100u) ? best->hold_fan_pct : 30u;
  g_bcfg.burnout_fan_pct = (best->burnout_fan_pct <= 100u) ? best->burnout_fan_pct : 60u;
  g_bcfg.fan_max_hz10 = (best->fan_max_hz10 > 0u && best->fan_max_hz10 <= 1000u)
                      ? best->fan_max_hz10
                      : (uint16_t)APP_VFD_AUTO_MAX_HZ10_DEFAULT;
  g_bcfg.hi_delta10 = (best->fan_hi_delta10 >= 0) ? best->fan_hi_delta10 : 100;
  g_bcfg.mid_delta10 = (best->fan_mid_delta10 >= 0) ? best->fan_mid_delta10 : 40;
  g_bcfg.lo_delta10 = (best->fan_lo_delta10 >= 0) ? best->fan_lo_delta10 : 10;
  if (g_bcfg.hi_delta10 < g_bcfg.mid_delta10) g_bcfg.hi_delta10 = g_bcfg.mid_delta10;
  if (g_bcfg.mid_delta10 < g_bcfg.lo_delta10) g_bcfg.mid_delta10 = g_bcfg.lo_delta10;
  g_bcfg.ab_enable = (uint8_t)(best->ab_enable ? 1u : 0u);
  g_bcfg.ab_diff10 = best->ab_diff10;
  if (g_bcfg.ab_diff10 < 0) g_bcfg.ab_diff10 = 0;
  if (g_bcfg.ab_diff10 > 800) g_bcfg.ab_diff10 = 800;
  g_bcfg.ab_hold_diff10 = best->ab_hold_diff10;
  if (g_bcfg.ab_hold_diff10 < 0) g_bcfg.ab_hold_diff10 = 0;
  if (g_bcfg.ab_hold_diff10 > 1000) g_bcfg.ab_hold_diff10 = 1000;
  g_bcfg.ab_min_pause_ms = best->ab_min_pause_ms;
  if (g_bcfg.ab_min_pause_ms < 30000u) g_bcfg.ab_min_pause_ms = 30000u;
  if (g_bcfg.ab_min_pause_ms > 120000u) g_bcfg.ab_min_pause_ms = 120000u;
  g_bcfg.ab_on_ms = (best->ab_on_ms <= 60000u) ? best->ab_on_ms : 60000u;
  g_bcfg.burnout_spaliny10 = best->burnout_spaliny10;
  if (g_bcfg.burnout_spaliny10 < 200 || g_bcfg.burnout_spaliny10 > 1200) g_bcfg.burnout_spaliny10 = 500;
  for (uint8_t i = 0u; i < 3u; i++)
  {
    g_rt.slots[i].minute_of_day = (best->sch_minute_of_day[i] <= 1439u) ? best->sch_minute_of_day[i] : (uint16_t)(i == 0u ? 360u : (i == 1u ? 960u : 1320u));
    g_rt.slots[i].profile = profile_is_valid(best->sch_profile[i]) ? best->sch_profile[i] : MODULES_PROFILE_KOMFORT;
  }
  if (best->reserved[8] == 0xA5u)
  {
    const uint32_t won = (uint32_t)persist_res_get_u16(best->reserved, 0u) * 100u;
    const uint32_t woff = (uint32_t)persist_res_get_u16(best->reserved, 2u) * 100u;
    const uint32_t hon = (uint32_t)persist_res_get_u16(best->reserved, 4u) * 100u;
    const uint32_t hoff = (uint32_t)persist_res_get_u16(best->reserved, 6u) * 100u;
    if (won <= 120000u && woff <= 600000u && hon <= 120000u && hoff <= 600000u)
    {
      g_bcfg.hi_on_ms = won;
      g_bcfg.mid_on_ms = won;
      g_bcfg.lo_on_ms = won;
      g_bcfg.hi_off_ms = woff;
      g_bcfg.mid_off_ms = woff;
      g_bcfg.lo_off_ms = woff;
      g_bcfg.hold_on_ms = hon;
      g_bcfg.hold_off_ms = hoff;
    }
  }
#if APP_CWU_PRIO_ENABLE
  g_cwu.shadow_pumps = best->shadow_pumps;
  g_cwu.shadow_valid = 1u;
#endif
  if (g_b.alarm_latched != 0u)
  {
    g_b.mode = BOILER_MODE_OFF;
    g_b.autostart_en = 0u;
  }

  g_persist.loaded = 1u;
  g_persist.active_slot = best_slot;
  g_persist.seq = best->seq;
  g_b.persist_last_ok_ms = HAL_GetTick();
  return 0;
}

static int boiler_persist_save_now(void)
{
  boiler_persist_record_t rec;
  uint8_t target_slot = 0u;
  uint32_t seq = g_persist.seq + 1u;

  if (seq == 0u) seq = 1u;
  target_slot = (uint8_t)(g_persist.active_slot ? 0u : 1u);

  boiler_persist_build_record(&rec, seq);
  if (boiler_persist_validate_payload(&rec) != 0) return -1;
  if (persist_slot_write(target_slot, &rec) != 0)
  {
    const uint8_t alt_slot = (uint8_t)(target_slot ? 0u : 1u);
    if (persist_slot_write(alt_slot, &rec) != 0) return -2;
    target_slot = alt_slot;
  }

  g_persist.active_slot = target_slot;
  g_persist.seq = seq;
  g_persist.loaded = 1u;
  return 0;
}

static void boiler_persist_task(uint32_t now_ms)
{
  if (g_b.persist_dirty == 0u) return;
  if ((int32_t)(now_ms - g_b.persist_due_ms) < 0) return;

  if (boiler_persist_save_now() == 0)
  {
    g_b.persist_dirty = 0u;
    g_b.persist_urgent = 0u;
    g_b.persist_last_ok_ms = now_ms;
    g_b.persist_due_ms = 0u;
  }
  else
  {
    g_b.persist_due_ms = now_ms + 5000u;
  }
}

int modules_settings_save_now(void)
{
  const uint32_t now_ms = HAL_GetTick();
  g_b.persist_dirty = 1u;
  g_b.persist_urgent = 1u;
  g_b.persist_due_ms = now_ms;
  boiler_persist_task(now_ms);
  return (g_b.persist_dirty == 0u) ? 0 : -1;
}

int modules_boiler_set_target10(int16_t target10)
{
  /* sanity: 0..95Â°C */
  if (target10 < 0 || target10 > 950) return -1;
  if (g_bcfg.sp_target10 != target10)
  {
    g_bcfg.sp_target10 = target10;
    boiler_persist_mark_dirty(HAL_GetTick());
  }
  return 0;
}

int modules_boiler_set_max10(int16_t max10)
{
  /* sanity: 30..110Â°C */
  if (max10 < 300 || max10 > 1100) return -1;
  if (g_bcfg.sp_max10 != max10)
  {
    g_bcfg.sp_max10 = max10;
    boiler_persist_mark_dirty(HAL_GetTick());
  }
  return 0;
}

uint16_t modules_boiler_get_fan_hz10(void)
{
  return g_b.last_fan_hz10;
}

int modules_boiler_set_fan_enable(uint8_t en)
{
  const uint8_t v = (uint8_t)(en ? 1u : 0u);
  if (g_bcfg.fan_enable == v) return 0;
  g_bcfg.fan_enable = v;
#if (APP_VFD_AUTO_ENABLE != 0u)
  /* Force an immediate VFD re-sync after changing FAN_EN.
     This guarantees that disabling auto fan issues an explicit STOP/0Hz
     even if the drive was still running from the previous cycle. */
  g_b.last_fan_hz10 = 0xFFFFu;
  g_b.vfd_auto_next_ms = 0u;
  if (v == 0u)
  {
    g_b.vfd_auto_owned = 1u;
  }
#endif
  boiler_persist_mark_dirty(HAL_GetTick());
  return 0;
}

int modules_boiler_set_fan_max_hz10(uint16_t max_hz10)
{
  if (max_hz10 > 1000u) return -1;
  if (g_bcfg.fan_max_hz10 == max_hz10) return 0;
  g_bcfg.fan_max_hz10 = max_hz10;
  boiler_persist_mark_dirty(HAL_GetTick());
  return 0;
}

int modules_boiler_set_fan_thresholds10(int16_t hi_delta10, int16_t mid_delta10, int16_t lo_delta10)
{
  if (hi_delta10 < 0 || mid_delta10 < 0 || lo_delta10 < 0) return -1;
  if (!(hi_delta10 >= mid_delta10 && mid_delta10 >= lo_delta10)) return -2;
  if (g_bcfg.hi_delta10 == hi_delta10 &&
      g_bcfg.mid_delta10 == mid_delta10 &&
      g_bcfg.lo_delta10 == lo_delta10)
  {
    return 0;
  }
  g_bcfg.hi_delta10 = hi_delta10;
  g_bcfg.mid_delta10 = mid_delta10;
  g_bcfg.lo_delta10 = lo_delta10;
  boiler_persist_mark_dirty(HAL_GetTick());
  return 0;
}

int modules_boiler_set_fan_profile_pct(uint8_t purge_pct,
                                       uint8_t ign_pct,
                                       uint8_t hi_pct,
                                       uint8_t mid_pct,
                                       uint8_t lo_pct,
                                       uint8_t hold_pct,
                                       uint8_t burnout_pct)
{
  if (purge_pct > 100u || ign_pct > 100u || hi_pct > 100u ||
      mid_pct > 100u || lo_pct > 100u || hold_pct > 100u ||
      burnout_pct > 100u)
  {
    return -1;
  }
  if (g_bcfg.purge_fan_pct == purge_pct &&
      g_bcfg.ign_fan_pct == ign_pct &&
      g_bcfg.hi_fan_pct == hi_pct &&
      g_bcfg.mid_fan_pct == mid_pct &&
      g_bcfg.lo_fan_pct == lo_pct &&
      g_bcfg.hold_fan_pct == hold_pct &&
      g_bcfg.burnout_fan_pct == burnout_pct)
  {
    return 0;
  }
  g_bcfg.purge_fan_pct = purge_pct;
  g_bcfg.ign_fan_pct = ign_pct;
  g_bcfg.hi_fan_pct = hi_pct;
  g_bcfg.mid_fan_pct = mid_pct;
  g_bcfg.lo_fan_pct = lo_pct;
  g_bcfg.hold_fan_pct = hold_pct;
  g_bcfg.burnout_fan_pct = burnout_pct;
  boiler_persist_mark_dirty(HAL_GetTick());
  return 0;
}

void modules_boiler_get_fan_cfg(uint8_t *out_enable,
                                uint16_t *out_max_hz10,
                                int16_t *out_hi_delta10,
                                int16_t *out_mid_delta10,
                                int16_t *out_lo_delta10,
                                uint8_t *out_purge_pct,
                                uint8_t *out_ign_pct,
                                uint8_t *out_hi_pct,
                                uint8_t *out_mid_pct,
                                uint8_t *out_lo_pct,
                                uint8_t *out_hold_pct,
                                uint8_t *out_burnout_pct)
{
  if (out_enable) *out_enable = (uint8_t)(g_bcfg.fan_enable ? 1u : 0u);
  if (out_max_hz10) *out_max_hz10 = g_bcfg.fan_max_hz10;
  if (out_hi_delta10) *out_hi_delta10 = g_bcfg.hi_delta10;
  if (out_mid_delta10) *out_mid_delta10 = g_bcfg.mid_delta10;
  if (out_lo_delta10) *out_lo_delta10 = g_bcfg.lo_delta10;
  if (out_purge_pct) *out_purge_pct = g_bcfg.purge_fan_pct;
  if (out_ign_pct) *out_ign_pct = g_bcfg.ign_fan_pct;
  if (out_hi_pct) *out_hi_pct = g_bcfg.hi_fan_pct;
  if (out_mid_pct) *out_mid_pct = g_bcfg.mid_fan_pct;
  if (out_lo_pct) *out_lo_pct = g_bcfg.lo_fan_pct;
  if (out_hold_pct) *out_hold_pct = g_bcfg.hold_fan_pct;
  if (out_burnout_pct) *out_burnout_pct = g_bcfg.burnout_fan_pct;
}

int modules_boiler_cycle_set_ms(uint32_t work_on_ms, uint32_t work_off_ms,
                                uint32_t hold_on_ms, uint32_t hold_off_ms)
{
  if (work_on_ms > 120000u || hold_on_ms > 120000u) return -1;
  if (work_off_ms > 600000u || hold_off_ms > 600000u) return -1;

  if (g_bcfg.hi_on_ms == work_on_ms &&
      g_bcfg.hi_off_ms == work_off_ms &&
      g_bcfg.hold_on_ms == hold_on_ms &&
      g_bcfg.hold_off_ms == hold_off_ms)
  {
    return 0;
  }

  g_bcfg.hi_on_ms = work_on_ms;
  g_bcfg.mid_on_ms = work_on_ms;
  g_bcfg.lo_on_ms = work_on_ms;
  g_bcfg.hi_off_ms = work_off_ms;
  g_bcfg.mid_off_ms = work_off_ms;
  g_bcfg.lo_off_ms = work_off_ms;
  g_bcfg.hold_on_ms = hold_on_ms;
  g_bcfg.hold_off_ms = hold_off_ms;

  {
    const uint32_t now_ms = HAL_GetTick();
    if (g_b.st == BOILER_ST_WARMUP)
      boiler_pulser_cfg_preserve_phase(now_ms, work_on_ms, work_off_ms);
    else if (g_b.st == BOILER_ST_HOLD)
      boiler_pulser_cfg_preserve_phase(now_ms, hold_on_ms, hold_off_ms);
    boiler_persist_mark_dirty(now_ms);
  }

  return 0;
}

void modules_boiler_cycle_get_ms(uint32_t *out_work_on_ms, uint32_t *out_work_off_ms,
                                 uint32_t *out_hold_on_ms, uint32_t *out_hold_off_ms)
{
  if (out_work_on_ms) *out_work_on_ms = g_bcfg.hi_on_ms;
  if (out_work_off_ms) *out_work_off_ms = g_bcfg.hi_off_ms;
  if (out_hold_on_ms) *out_hold_on_ms = g_bcfg.hold_on_ms;
  if (out_hold_off_ms) *out_hold_off_ms = g_bcfg.hold_off_ms;
}

void modules_boiler_set_autostart(uint8_t en)
{
  const uint8_t v = (uint8_t)(en ? 1u : 0u);
  if (g_b.autostart_en == v) return;
  g_b.autostart_en = v;
  if (v == 0u) g_b.resume_pending = 0u;
  boiler_persist_mark_dirty_urgent(HAL_GetTick());
  (void)modules_settings_save_now();
}

int modules_boiler_ab_set(uint8_t en, int16_t diff10, uint32_t min_pause_ms, uint32_t on_ms)
{
  /* diff10: 0..80.0Â°C (0..800) */
  if (diff10 < 0 || diff10 > 800) return -1;
  /* min_pause_ms: 30..120 s */
  if (min_pause_ms < 30000u) min_pause_ms = 30000u;
  if (min_pause_ms > 120000u) min_pause_ms = 120000u;
  /* on_ms: 0..60 s */
  if (on_ms > 60000u) return -1;

  g_bcfg.ab_enable = (en ? 1u : 0u);
  g_bcfg.ab_diff10 = diff10;
  g_bcfg.ab_min_pause_ms = min_pause_ms;
  g_bcfg.ab_on_ms = on_ms;
  return 0;
}

int modules_boiler_ab_set_hold_diff10(int16_t hold_diff10)
{
  if (hold_diff10 < 0 || hold_diff10 > 1000) return -1;
  g_bcfg.ab_hold_diff10 = hold_diff10;
  return 0;
}

int modules_feeder_shift_set_flame_trigger(uint8_t en)
{
  g_bcfg.flame_shift_en = (uint8_t)(en ? 1u : 0u);
  if (g_bcfg.flame_shift_en == 0u)
  {
    g_b.flame_shift_seen_seq = g_mod.flame_on_seq;
    g_b.feeder_shift_until_ms = 0u;
  }
  return 0;
}

void modules_boiler_ab_get(uint8_t* en, int16_t* diff10, uint32_t* min_pause_ms, uint32_t* on_ms)
{
  if (en) *en = g_bcfg.ab_enable;
  if (diff10) *diff10 = g_bcfg.ab_diff10;
  if (min_pause_ms) *min_pause_ms = g_bcfg.ab_min_pause_ms;
  if (on_ms) *on_ms = g_bcfg.ab_on_ms;
}

void modules_boiler_ab_get_hold_diff10(int16_t* hold_diff10)
{
  if (hold_diff10) *hold_diff10 = g_bcfg.ab_hold_diff10;
}

void modules_feeder_shift_get_flame_trigger(uint8_t* en)
{
  if (en) *en = g_bcfg.flame_shift_en;
}

uint8_t modules_boiler_ab_get_active(void)
{
  return (uint8_t)(g_b.ab_active ? 1u : 0u);
}

void modules_boiler_alarm_reset(uint32_t now_ms)
{
  const uint8_t was_alarm_state = (uint8_t)((g_b.st == BOILER_ST_ALARM) ? 1u : 0u);
  g_b.alarm = BOILER_ALARM_NONE;
  g_b.alarm_latched = 0u;
  boiler_overheat_resume_clear();
  memset(g_b.out_mm_active, 0, sizeof(g_b.out_mm_active));
  memset(g_b.out_mm_since_ms, 0, sizeof(g_b.out_mm_since_ms));
  memset(g_b.out_retry_pending, 0, sizeof(g_b.out_retry_pending));
  memset(g_b.out_retry_tries, 0, sizeof(g_b.out_retry_tries));
  if (was_alarm_state != 0u)
  {
    boiler_set_state(BOILER_ST_OFF, now_ms, BOILER_TR_ALARM_RESET);
  }
  else
  {
    g_b.last_state_from = (uint8_t)g_b.st;
    g_b.last_state_to = (uint8_t)g_b.st;
    g_b.last_transition_reason = (uint8_t)BOILER_TR_ALARM_RESET;
    g_b.last_transition_ms = now_ms;
  }
  event_push(MOD_EV_ALARM_RESET, 0, 0);
  boiler_persist_mark_dirty_urgent(now_ms);
  if (g_b.mode == BOILER_MODE_OFF)
  {
    boiler_outputs_off();
    boiler_apply_outputs(now_ms);
  }
}

void modules_boiler_set_mode(uint8_t mode_u8, uint32_t now_ms)
{
  boiler_mode_t mode = (boiler_mode_t)mode_u8;
  const uint8_t prev_mode = (uint8_t)g_b.mode;
  const uint8_t prev_autostart = g_b.autostart_en;
  const uint8_t prev_state = (uint8_t)g_b.st;
  const uint8_t prev_manual_resume = g_b.manual_resume_wanted;
  if (!(mode == BOILER_MODE_OFF || mode == BOILER_MODE_AUTO || mode == BOILER_MODE_MANUAL))
    return;

  /* On any mode switch â€“ hard-stop critical outputs first (requirement). */
  boiler_outputs_off();
  boiler_apply_outputs(now_ms);
  memset(g_b.out_mm_active, 0, sizeof(g_b.out_mm_active));
  memset(g_b.out_mm_since_ms, 0, sizeof(g_b.out_mm_since_ms));

  if (g_b.alarm == BOILER_ALARM_OVERHEAT)
    boiler_overheat_resume_set(BOILER_ST_OFF);

  if (mode == BOILER_MODE_MANUAL)
  {
    g_b.manual_prev_mode = prev_mode;
    g_b.manual_prev_state = prev_state;
    g_b.manual_prev_autostart = prev_autostart;
    g_b.manual_resume_wanted = (uint8_t)(
      (prev_mode == (uint8_t)BOILER_MODE_AUTO) &&
      (prev_state != (uint8_t)BOILER_ST_OFF) &&
      (g_b.alarm == BOILER_ALARM_NONE)
    );
  }
  else if (mode == BOILER_MODE_OFF)
  {
    g_b.manual_resume_wanted = 0u;
    g_b.manual_prev_mode = (uint8_t)BOILER_MODE_OFF;
    g_b.manual_prev_state = (uint8_t)BOILER_ST_OFF;
    g_b.manual_prev_autostart = 0u;
  }

  g_b.mode = mode;
  if (prev_mode != (uint8_t)g_b.mode)
  {
    event_push(MOD_EV_MODE_CHANGE, (int16_t)prev_mode, (int16_t)g_b.mode);
  }
  if (mode == BOILER_MODE_OFF || mode == BOILER_MODE_MANUAL)
  {
    g_b.autostart_en = 0u;
    g_b.resume_pending = 0u;
  }
  if (mode == BOILER_MODE_OFF)
  {
    boiler_set_state(BOILER_ST_OFF, now_ms, BOILER_TR_MODE_SWITCH);
  }
  else if (mode == BOILER_MODE_MANUAL)
  {
    /* user controls relays directly; controller stays idle */
    boiler_set_state(BOILER_ST_OFF, now_ms, BOILER_TR_MODE_SWITCH);
  }
  else /* AUTO */
  {
    const uint8_t resume_from_manual = (uint8_t)(
      (prev_mode == (uint8_t)BOILER_MODE_MANUAL) &&
      (
        (g_b.manual_resume_wanted != 0u) ||
        (
          (g_b.manual_prev_mode == (uint8_t)BOILER_MODE_AUTO) &&
          (g_b.manual_prev_state != (uint8_t)BOILER_ST_OFF) &&
          (g_b.manual_prev_autostart != 0u) &&
          (g_b.alarm == BOILER_ALARM_NONE)
        )
      )
    );
    if (resume_from_manual != 0u)
    {
      const char *why = NULL;
      g_b.autostart_en = 1u;
      g_b.last_start_block_reason = "none";
      g_b.manual_resume_wanted = 0u;
      g_b.manual_prev_mode = (uint8_t)BOILER_MODE_OFF;
      g_b.manual_prev_state = (uint8_t)BOILER_ST_OFF;
      g_b.manual_prev_autostart = 0u;
      if (boiler_start_interlock_ok(now_ms, &why) != 0u)
      {
        g_b.resume_pending = 0u;
        boiler_start_internal(now_ms, BOILER_TR_AUTOSTART_RESUME);
      }
      else
      {
        g_b.resume_pending = 1u;
        g_b.resume_at_ms = now_ms + 1000u;
        g_b.last_start_block_reason = (why != NULL) ? why : "unknown";
        boiler_set_state(BOILER_ST_OFF, now_ms, BOILER_TR_MODE_SWITCH);
      }
    }
    else
    {
      g_b.manual_resume_wanted = 0u;
      g_b.manual_prev_mode = (uint8_t)BOILER_MODE_OFF;
      g_b.manual_prev_state = (uint8_t)BOILER_ST_OFF;
      g_b.manual_prev_autostart = 0u;
      /* Return to AUTO. If MANUAL did not interrupt active work, stay idle in OFF. */
      boiler_set_state(BOILER_ST_OFF, now_ms, BOILER_TR_MODE_SWITCH);
    }
  }

  if ((prev_mode != (uint8_t)g_b.mode) ||
      (prev_autostart != g_b.autostart_en) ||
      (prev_manual_resume != g_b.manual_resume_wanted))
  {
    boiler_persist_mark_dirty_urgent(now_ms);
    (void)modules_settings_save_now();
  }
}

static void boiler_start_internal(uint32_t now_ms, boiler_transition_reason_t reason)
{
  g_b.mode = BOILER_MODE_AUTO;
  g_b.alarm = BOILER_ALARM_NONE;
  g_b.alarm_latched = 0u;
  boiler_overheat_resume_clear();
  g_b.retry_count = 0u;
  g_b.pulse_force_start_off = (uint8_t)((reason == BOILER_TR_AUTOSTART_RESUME) ? 1u : 0u);
  memset(g_b.out_mm_active, 0, sizeof(g_b.out_mm_active));
  memset(g_b.out_mm_since_ms, 0, sizeof(g_b.out_mm_since_ms));
  memset(g_b.out_retry_pending, 0, sizeof(g_b.out_retry_pending));
  memset(g_b.out_retry_tries, 0, sizeof(g_b.out_retry_tries));
  boiler_set_state(BOILER_ST_IGN_PURGE, now_ms, reason);
}

void modules_boiler_start(uint32_t now_ms)
{
  const char *why = NULL;
  if (boiler_start_interlock_ok(now_ms, &why) == 0u)
  {
    g_b.last_start_block_reason = (why != NULL) ? why : "unknown";
    event_push(MOD_EV_START_BLOCKED, start_block_reason_code(g_b.last_start_block_reason), 0);
    g_b.last_transition_reason = (uint8_t)BOILER_TR_START_INTERLOCK;
    g_b.last_transition_ms = now_ms;
    return;
  }
  g_b.autostart_en = 1u;
  g_b.resume_pending = 0u;
  g_b.last_start_block_reason = "none";
  boiler_start_internal(now_ms, BOILER_TR_USER_START);
  boiler_persist_mark_dirty_urgent(now_ms);
  (void)modules_settings_save_now();
}

void modules_boiler_stop(uint32_t now_ms)
{
  if (g_b.mode != BOILER_MODE_AUTO) return;
  g_b.autostart_en = 0u;
  g_b.resume_pending = 0u;
  if (g_b.alarm == BOILER_ALARM_OVERHEAT)
    boiler_overheat_resume_set(BOILER_ST_BURNOUT);
  boiler_set_state(BOILER_ST_BURNOUT, now_ms, BOILER_TR_USER_STOP);
  boiler_persist_mark_dirty_urgent(now_ms);
  (void)modules_settings_save_now();
}

static void boiler_init_once(void)
{
  if (g_boiler_inited) return;
  modules_boiler_init(HAL_GetTick());
}

static uint8_t relay_level(uint8_t relay_1to16)
{
  if (relay_1to16 < 1u || relay_1to16 > 16u) return 0u;
  return (uint8_t)((g_mod.rel16 >> (relay_1to16 - 1u)) & 1u);
}

static void boiler_temp_fault_reset_tracking(void)
{
  g_b.temp_fault_active = 0u;
  g_b.temp_fault_reset_used = 0u;
  g_b.temp_fault_since_ms = 0u;
  g_b.temp_fault_valid_since_ms = 0u;
}

static void boiler_temp_fault_restore_relay_if_needed(void)
{
#if defined(APP_RELAY_DS18_RESET) && (APP_RELAY_DS18_RESET >= 1u) && (APP_RELAY_DS18_RESET <= 16u)
  if (g_b.temp_fault_reset_pulse_active != 0u)
  {
    (void)modules_set_relay16((uint8_t)APP_RELAY_DS18_RESET, g_b.temp_fault_reset_prev_level);
  }
#endif
  g_b.temp_fault_reset_pulse_active = 0u;
  g_b.temp_fault_reset_restore_ms = 0u;
}

static void boiler_temp_fault_clear_all(void)
{
  boiler_temp_fault_restore_relay_if_needed();
  boiler_temp_fault_reset_tracking();
}

static uint8_t boiler_temp_fault_start_ds_reset(uint32_t now_ms)
{
#if defined(APP_RELAY_DS18_RESET) && (APP_RELAY_DS18_RESET >= 1u) && (APP_RELAY_DS18_RESET <= 16u)
  const uint8_t relay = (uint8_t)APP_RELAY_DS18_RESET;
  const uint8_t prev = relay_level(relay);
  const uint8_t pulse = (uint8_t)(prev ? 0u : 1u);
  if (modules_set_relay16(relay, pulse) == 0)
  {
    g_b.temp_fault_reset_used = 1u;
    g_b.temp_fault_reset_pulse_active = 1u;
    g_b.temp_fault_reset_prev_level = prev;
    g_b.temp_fault_reset_restore_ms = now_ms + (uint32_t)APP_RELAY_DS18_RESET_PULSE_MS;
    g_b.temp_fault_since_ms = 0u;
    g_b.temp_fault_valid_since_ms = 0u;
    return 1u;
  }
#else
  (void)now_ms;
#endif
  return 0u;
}

static void boiler_temp_fault_tick(uint32_t now_ms)
{
  if ((g_b.temp_fault_reset_pulse_active != 0u) &&
      g_b.temp_fault_reset_restore_ms &&
      ((int32_t)(now_ms - g_b.temp_fault_reset_restore_ms) >= 0))
  {
    boiler_temp_fault_restore_relay_if_needed();
    g_b.temp_fault_since_ms = now_ms;
  }
}

static uint8_t boiler_output_actual(uint8_t out_idx)
{
  if ((out_idx == 2u) && (boiler_output_relay(out_idx) == 0u))
  {
    return (uint8_t)(g_mod.vfd_run ? 1u : 0u);
  }
  return relay_level(boiler_output_relay(out_idx));
}

static uint8_t boiler_start_interlock_ok(uint32_t now_ms, const char **out_reason)
{
  const char *reason = "ok";
  if (g_b.alarm_latched != 0u || g_b.alarm != BOILER_ALARM_NONE)
  {
    reason = "alarm_latched";
    goto fail;
  }
  if (g_mod.temp_valid == 0u)
  {
    reason = "main_temp_invalid";
    goto fail;
  }
#if (APP_HW_FAILSAFE_DI >= 1u) && (APP_HW_FAILSAFE_DI <= 16u)
  {
    const uint8_t lv = (uint8_t)((g_mod.di16 >> ((uint8_t)APP_HW_FAILSAFE_DI - 1u)) & 1u);
    const uint8_t tr = (APP_HW_FAILSAFE_ACTIVE_LOW != 0u) ? (uint8_t)(lv == 0u) : lv;
    if (tr != 0u)
    {
      reason = "hw_failsafe_active";
      goto fail;
    }
  }
#endif
  for (uint8_t i = 0u; i < 3u; i++)
  {
    const uint8_t relay = boiler_output_relay(i);
    if ((i == 2u) && (relay == 0u))
    {
      continue;
    }
    if (relay < 1u || relay > 16u)
    {
      reason = "critical_relay_map_invalid";
      goto fail;
    }
    if ((g_b.out_retry_pending[i] != 0u) &&
        ((int32_t)(now_ms - g_b.out_retry_last_fail_ms[i]) < (int32_t)APP_BOILER_START_INTERLOCK_ERR_HOLD_MS))
    {
      reason = "output_path_unstable";
      goto fail;
    }
    if ((g_b.out_retry_last_fail_ms[i] != 0u) &&
        ((int32_t)(now_ms - g_b.out_retry_last_fail_ms[i]) < (int32_t)APP_BOILER_START_INTERLOCK_ERR_HOLD_MS))
    {
      reason = "output_path_recent_error";
      goto fail;
    }
  }
  if (out_reason) *out_reason = reason;
  return 1u;
fail:
  if (out_reason) *out_reason = reason;
  return 0u;
}

static int16_t start_block_reason_code(const char *reason)
{
  if (!reason) return 0;
  if (strcmp(reason, "alarm_latched") == 0) return 1;
  if (strcmp(reason, "main_temp_invalid") == 0) return 2;
  if (strcmp(reason, "hw_failsafe_active") == 0) return 3;
  if (strcmp(reason, "critical_relay_map_invalid") == 0) return 4;
  if (strcmp(reason, "output_path_unstable") == 0) return 5;
  if (strcmp(reason, "output_path_recent_error") == 0) return 6;
  return 99;
}

static void hw_failsafe_task(uint32_t now_ms)
{
#if (APP_HW_FAILSAFE_DI >= 1u) && (APP_HW_FAILSAFE_DI <= 16u)
  static uint8_t latched = 0u;
  static uint32_t active_since_ms = 0u;
  const uint8_t lv = (uint8_t)((g_mod.di16 >> ((uint8_t)APP_HW_FAILSAFE_DI - 1u)) & 1u);
  const uint8_t active = (APP_HW_FAILSAFE_ACTIVE_LOW != 0u) ? (uint8_t)(lv == 0u) : lv;
  if (active != 0u)
  {
    if (active_since_ms == 0u) active_since_ms = now_ms;
    if ((int32_t)(now_ms - active_since_ms) >= 300)
    {
      if (latched == 0u)
      {
        latched = 1u;
        event_push(MOD_EV_HW_FAILSAFE, (int16_t)APP_HW_FAILSAFE_DI, (int16_t)lv);
      }
      if (g_b.alarm != BOILER_ALARM_HW_FAILSAFE)
      {
        boiler_alarm(BOILER_ALARM_HW_FAILSAFE, now_ms);
        g_b.mode = BOILER_MODE_OFF;
      }
    }
  }
  else
  {
    active_since_ms = 0u;
  }
#else
  (void)now_ms;
#endif
}

static uint8_t boiler_fan_inhibit_active(uint32_t now_ms)
{
#if (APP_FAN_INHIBIT_DI >= 1u) && (APP_FAN_INHIBIT_DI <= 16u)
  return (uint8_t)((g_b.fan_inhibit_until_ms != 0u) &&
                   ((int32_t)(now_ms - g_b.fan_inhibit_until_ms) < 0));
#else
  (void)now_ms;
  return 0u;
#endif
}

static void fan_inhibit_button_task(uint32_t now_ms)
{
#if (APP_FAN_INHIBIT_DI >= 1u) && (APP_FAN_INHIBIT_DI <= 16u)
  static uint8_t raw_prev = 0u;
  static uint8_t stable = 0u;
  static uint8_t init = 0u;
  static uint32_t raw_since_ms = 0u;
  const uint8_t lv = (uint8_t)((g_mod.di16 >> ((uint8_t)APP_FAN_INHIBIT_DI - 1u)) & 1u);
  const uint8_t raw_active = (APP_FAN_INHIBIT_ACTIVE_LOW != 0u) ? (uint8_t)(lv == 0u) : lv;

  if (init == 0u)
  {
    init = 1u;
    raw_prev = raw_active;
    stable = raw_active;
    raw_since_ms = now_ms;
    return;
  }

  if (raw_active != raw_prev)
  {
    raw_prev = raw_active;
    raw_since_ms = now_ms;
    return;
  }

  if (stable == raw_active) return;
  if ((uint32_t)(now_ms - raw_since_ms) < (uint32_t)APP_FAN_INHIBIT_DEBOUNCE_MS) return;

  g_b.fan_inhibit_until_ms = now_ms + (uint32_t)APP_FAN_INHIBIT_HOLD_MS;
  stable = raw_active;
#else
  (void)now_ms;
#endif
}

static void boiler_output_mismatch_task(uint32_t now_ms)
{
  static uint8_t pump_mm_active[MODULES_PUMP_COUNT];
  static uint32_t pump_mm_since_ms[MODULES_PUMP_COUNT];
  if ((int32_t)(now_ms - g_b.out_mm_suspend_until_ms) < 0)
  {
    memset(g_b.out_mm_active, 0, sizeof(g_b.out_mm_active));
    memset(g_b.out_mm_since_ms, 0, sizeof(g_b.out_mm_since_ms));
    memset(pump_mm_active, 0, sizeof(pump_mm_active));
    memset(pump_mm_since_ms, 0, sizeof(pump_mm_since_ms));
    return;
  }
  if (g_b.mode != BOILER_MODE_AUTO) return;
  for (uint8_t i = 0u; i < 3u; i++)
  {
    const uint8_t desired = boiler_output_desired(i);
    const uint8_t actual = boiler_output_actual(i);
    if (desired != actual)
    {
      if (g_b.out_mm_active[i] == 0u)
      {
        g_b.out_mm_active[i] = 1u;
        g_b.out_mm_since_ms[i] = now_ms;
      }
      else if ((g_b.alarm == BOILER_ALARM_NONE) &&
               ((int32_t)(now_ms - g_b.out_mm_since_ms[i]) >= (int32_t)APP_BOILER_OUTPUT_MISMATCH_ALARM_MS))
      {
        boiler_alarm(BOILER_ALARM_OUTPUT_MISMATCH, now_ms);
        return;
      }
    }
    else
    {
      g_b.out_mm_active[i] = 0u;
      g_b.out_mm_since_ms[i] = 0u;
    }
  }

  for (uint8_t p = 0u; p < (uint8_t)MODULES_PUMP_COUNT; p++)
  {
    uint8_t intent = 0u, actual = 0u;
    const char *reason = modules_pump_reason_get(p);
    if ((modules_pump_intent_get(p, &intent) != 0) || (modules_pump_actual_get(p, &actual) != 0))
    {
      pump_mm_active[p] = 0u;
      pump_mm_since_ms[p] = 0u;
      continue;
    }
    if ((intent != actual) && reason && (strcmp(reason, "failsafe") == 0))
    {
      if (pump_mm_active[p] == 0u)
      {
        pump_mm_active[p] = 1u;
        pump_mm_since_ms[p] = now_ms;
      }
      else if ((g_b.alarm == BOILER_ALARM_NONE) &&
               ((int32_t)(now_ms - pump_mm_since_ms[p]) >= (int32_t)APP_BOILER_OUTPUT_MISMATCH_ALARM_MS))
      {
        boiler_alarm(BOILER_ALARM_OUTPUT_MISMATCH, now_ms);
        return;
      }
    }
    else
    {
      pump_mm_active[p] = 0u;
      pump_mm_since_ms[p] = 0u;
    }
  }
}

static uint8_t is_block_reason(const char *reason)
{
  if (!reason) return 0u;
  if (strncmp(reason, "blocked_", 8u) == 0) return 1u;
  if (strcmp(reason, "cwu_priority") == 0) return 1u;
  if (strcmp(reason, "failsafe") == 0) return 1u;
  return 0u;
}

static int16_t pump_reason_code(const char *reason)
{
  if (!reason) return 0;
  if (strcmp(reason, "blocked_manual_mode") == 0) return 1;
  if (strcmp(reason, "blocked_alarm") == 0) return 2;
  if (strcmp(reason, "blocked_sensor_invalid") == 0) return 3;
  if (strcmp(reason, "blocked_cwu_temp_lt_cwu") == 0) return 4;
  if (strcmp(reason, "blocked_zcwu_lt_cwu") == 0) return 10;
  if (strcmp(reason, "cwu_priority") == 0) return 5;
  if (strcmp(reason, "blocked_unlock_temp") == 0) return 6;
  if (strcmp(reason, "failsafe") == 0) return 7;
  if (strcmp(reason, "blocked_tunnel_middle_invalid") == 0) return 8;
  if (strcmp(reason, "overheat_forced") == 0) return 9;
  return 99;
}

static void pump_reason_events_task(uint32_t now_ms)
{
  static const char *last_reason[MODULES_PUMP_COUNT];
  static uint32_t last_emit_ms[MODULES_PUMP_COUNT];
  for (uint8_t p = 0u; p < (uint8_t)MODULES_PUMP_COUNT; p++)
  {
    const char *r = modules_pump_reason_get(p);
    if (!r) r = "unknown";
    if ((last_reason[p] == NULL) || (strcmp(last_reason[p], r) != 0))
    {
      if (is_block_reason(r) != 0u)
      {
        event_push(MOD_EV_PUMP_BLOCK, (int16_t)(p + 1u), pump_reason_code(r));
        last_emit_ms[p] = now_ms;
      }
      last_reason[p] = r;
    }
    else if ((is_block_reason(r) != 0u) &&
             ((uint32_t)(now_ms - last_emit_ms[p]) >= 30000u))
    {
      event_push(MOD_EV_PUMP_BLOCK, (int16_t)(p + 1u), pump_reason_code(r));
      last_emit_ms[p] = now_ms;
    }
  }
}

static void tunnel_sprinkler_trigger(uint32_t now_ms, int16_t temp10)
{
  g_tspr.auto_active = 1u;
  g_tspr.active_until_ms = now_ms + g_bcfg.tspr_on_ms;
  g_tspr.below_since_ms = 0u;
  g_tspr.last_trigger_ms = now_ms;
  g_tspr.cycle_peak10 = temp10;
  g_tspr.cycle_floor10 = temp10;
  g_tspr.state = TSPR_ACTIVE;
  event_push(MOD_EV_TSPR_TRIGGER, temp10, (int16_t)((g_bcfg.tspr_on_ms + 500u) / 1000u));
}

static void tunnel_sprinkler_task(uint32_t now_ms)
{
  int16_t temp10 = 0;
  uint8_t sensor_ok = 0u;
  uint8_t state_changed = 0u;

#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
  sensor_ok = (uint8_t)(g_mod.t3_valid[2] ? 1u : 0u);
  if (sensor_ok != 0u) temp10 = g_mod.t3_temp10[2];
#endif
  g_tspr.sensor_ok = sensor_ok;

  if (tspr_cfg_enabled() == 0u)
  {
    g_tspr.auto_active = 0u;
    g_tspr.active_until_ms = 0u;
    g_tspr.below_since_ms = 0u;
    g_tspr.state = TSPR_DISABLED;
  }
  else
  {
    if (g_tspr.state == TSPR_DISABLED)
      g_tspr.state = TSPR_ARMED;

    if (g_tspr.state == TSPR_ACTIVE)
    {
      if ((sensor_ok != 0u) && (temp10 > g_tspr.cycle_peak10))
        g_tspr.cycle_peak10 = temp10;
      if ((g_tspr.active_until_ms != 0u) &&
          ((int32_t)(now_ms - g_tspr.active_until_ms) >= 0))
      {
        g_tspr.auto_active = 0u;
        g_tspr.below_since_ms = 0u;
        g_tspr.cycle_floor10 = (sensor_ok != 0u) ? temp10 : g_tspr.cycle_peak10;
        g_tspr.state = TSPR_WAIT_REARM;
        event_push(MOD_EV_TSPR_CYCLE_DONE, (sensor_ok != 0u) ? temp10 : g_tspr.cycle_peak10, 0);
      }
    }

    if (g_tspr.state == TSPR_ARMED)
    {
      if ((sensor_ok != 0u) && (temp10 >= g_bcfg.tspr_temp10))
        tunnel_sprinkler_trigger(now_ms, temp10);
    }
    else if (g_tspr.state == TSPR_WAIT_REARM)
    {
      if (sensor_ok != 0u)
      {
        if (temp10 < g_tspr.cycle_floor10) g_tspr.cycle_floor10 = temp10;
        if (temp10 <= (int16_t)(g_bcfg.tspr_temp10 - (int16_t)APP_TSPR_HYST10_DEFAULT))
        {
          if (g_tspr.below_since_ms == 0u) g_tspr.below_since_ms = now_ms;
          else if ((uint32_t)(now_ms - g_tspr.below_since_ms) >= (uint32_t)APP_TSPR_REARM_CONFIRM_MS)
          {
            g_tspr.state = TSPR_ARMED;
            g_tspr.below_since_ms = 0u;
            state_changed = 1u;
          }
        }
        else
        {
          g_tspr.below_since_ms = 0u;
        }

        if ((state_changed == 0u) &&
            ((int16_t)(g_tspr.cycle_peak10 - g_tspr.cycle_floor10) >= (int16_t)APP_TSPR_REARM_DROP10))
        {
          g_tspr.state = TSPR_WAIT_RISE;
        }
      }
      else
      {
        g_tspr.below_since_ms = 0u;
      }
    }

    if (g_tspr.state == TSPR_WAIT_RISE)
    {
      if (sensor_ok != 0u)
      {
        if (temp10 < g_tspr.cycle_floor10) g_tspr.cycle_floor10 = temp10;
        if (temp10 <= (int16_t)(g_bcfg.tspr_temp10 - (int16_t)APP_TSPR_HYST10_DEFAULT))
        {
          if (g_tspr.below_since_ms == 0u) g_tspr.below_since_ms = now_ms;
          else if ((uint32_t)(now_ms - g_tspr.below_since_ms) >= (uint32_t)APP_TSPR_REARM_CONFIRM_MS)
          {
            g_tspr.state = TSPR_ARMED;
            g_tspr.below_since_ms = 0u;
          }
        }
        else
        {
          g_tspr.below_since_ms = 0u;
          if ((temp10 >= g_bcfg.tspr_temp10) &&
              (temp10 >= (int16_t)(g_tspr.cycle_floor10 + (int16_t)APP_TSPR_RETRIGGER_RISE10)))
          {
            tunnel_sprinkler_trigger(now_ms, temp10);
          }
        }
      }
      else
      {
        g_tspr.below_since_ms = 0u;
      }
    }
  }

  {
    const uint8_t desired = tspr_effective_demand();
    const uint16_t bit = relay_bit_u16((uint8_t)APP_RELAY_ZRASZACZ_TUNELU);
    const uint8_t actual = (uint8_t)((bit != 0u && (g_mod.rel16 & bit) != 0u) ? 1u : 0u);
    if (desired != actual)
      (void)modules_set_relay16((uint8_t)APP_RELAY_ZRASZACZ_TUNELU, desired);
  }
}

static void boiler_task(uint32_t now_ms)
{
  boiler_init_once();
  boiler_temp_fault_tick(now_ms);

  if ((g_b.resume_pending != 0u) &&
      (g_b.mode == BOILER_MODE_AUTO) &&
      (g_b.st == BOILER_ST_OFF) &&
      ((int32_t)(now_ms - g_b.resume_at_ms) >= 0))
  {
    const char *why = NULL;
    if (boiler_start_interlock_ok(now_ms, &why) != 0u)
    {
      g_b.resume_pending = 0u;
      g_b.last_start_block_reason = "none";
      boiler_start_internal(now_ms, BOILER_TR_AUTOSTART_RESUME);
    }
    else
    {
      g_b.last_start_block_reason = (why != NULL) ? why : "unknown";
      event_push(MOD_EV_START_BLOCKED, start_block_reason_code(g_b.last_start_block_reason), 1);
      g_b.resume_at_ms = now_ms + 1000u;
    }
  }

  /* In MANUAL or OFF: controller does not drive outputs. */
  if (g_b.mode != BOILER_MODE_AUTO)
  {
    boiler_temp_fault_clear_all();
    if ((g_b.out_retry_pending[0] != 0u) ||
        (g_b.out_retry_pending[1] != 0u) ||
        (g_b.out_retry_pending[2] != 0u) ||
        (g_b.vfd_auto_owned != 0u))
    {
      boiler_apply_outputs(now_ms);
    }
    return;
  }

  /* Source tag for feeder output is recomputed every AUTO tick. */
  g_b.out_podajnik_ab = 0u;

  /* Read inputs (with short degraded fallback for main temperature). */
  uint8_t temp_ok = g_mod.temp_valid;
  int16_t temp10  = g_mod.temp10;
  if (temp_ok != 0u)
  {
    g_b.temp_last_ok_ms = now_ms;
    g_b.temp_last_ok10 = temp10;
    g_b.temp_startup_grace_until_ms = 0u;
    if (g_b.temp_fault_active != 0u)
    {
      if (g_b.temp_fault_valid_since_ms == 0u)
      {
        g_b.temp_fault_valid_since_ms = now_ms;
      }
      else if ((uint32_t)(now_ms - g_b.temp_fault_valid_since_ms) >= (uint32_t)APP_TEMP_RECOVER_CLEAR_MS)
      {
        boiler_temp_fault_clear_all();
      }
    }
    else
    {
      g_b.temp_fault_valid_since_ms = 0u;
    }
    if (g_b.temp_degraded != 0u)
    {
      g_b.temp_degraded = 0u;
      g_b.temp_degraded_event_sent = 0u;
      event_push(MOD_EV_LINK_RECOVER, (int16_t)MODULES_LINK_MAIN_TEMP, 0);
    }
    if ((g_b.alarm == BOILER_ALARM_TEMP_DEGRADED_LONG) ||
        (g_b.alarm == BOILER_ALARM_TEMP_INVALID))
    {
      if (g_b.temp_recover_since_ms == 0u)
      {
        g_b.temp_recover_since_ms = now_ms;
      }
      else if ((uint32_t)(now_ms - g_b.temp_recover_since_ms) >= (uint32_t)APP_TEMP_RECOVER_CLEAR_MS)
      {
        const boiler_alarm_t prev_alarm = g_b.alarm;
        g_b.alarm = BOILER_ALARM_NONE;
        g_b.alarm_latched = 0u;
        g_b.st_deadline_ms = 0u;
        g_b.temp_degraded = 0u;
        g_b.temp_degraded_event_sent = 0u;
        if (g_b.st == BOILER_ST_ALARM)
        {
          boiler_set_state(BOILER_ST_OFF, now_ms, BOILER_TR_ALARM_RESET);
        }
        else
        {
          g_b.last_state_from = (uint8_t)g_b.st;
          g_b.last_state_to = (uint8_t)g_b.st;
          g_b.last_transition_reason = (uint8_t)BOILER_TR_ALARM_RESET;
          g_b.last_transition_ms = now_ms;
        }
        event_push(MOD_EV_ALARM_RESET, (int16_t)prev_alarm, (int16_t)BOILER_TR_ALARM_RESET);
        boiler_persist_mark_dirty_urgent(now_ms);
      }
    }
    else
    {
      g_b.temp_recover_since_ms = 0u;
    }
  }
  else if ((g_b.temp_last_ok_ms != 0u) &&
           (g_b.temp_fault_reset_pulse_active != 0u))
  {
    temp_ok = 1u;
    temp10 = g_b.temp_last_ok10;
    g_b.temp_degraded = 1u;
    g_b.temp_recover_since_ms = 0u;
    g_b.temp_fault_valid_since_ms = 0u;
    if (g_b.temp_degraded_event_sent == 0u)
    {
      g_b.temp_degraded_event_sent = 1u;
      event_push(MOD_EV_LINK_DOWN, (int16_t)MODULES_LINK_MAIN_TEMP, 0);
    }
  }
  else if ((g_b.temp_last_ok_ms != 0u) &&
           (g_b.temp_fault_active != 0u) &&
           g_b.temp_fault_since_ms &&
           ((uint32_t)(now_ms - g_b.temp_fault_since_ms) <= (uint32_t)APP_TEMP_SENSOR_RECOVERY_WAIT_MS))
  {
    temp_ok = 1u;
    temp10 = g_b.temp_last_ok10;
    g_b.temp_degraded = 1u;
    g_b.temp_recover_since_ms = 0u;
    g_b.temp_fault_valid_since_ms = 0u;
    if (g_b.temp_degraded_event_sent == 0u)
    {
      g_b.temp_degraded_event_sent = 1u;
      event_push(MOD_EV_LINK_DOWN, (int16_t)MODULES_LINK_MAIN_TEMP, 0);
    }
  }
  else if ((g_b.temp_last_ok_ms != 0u) &&
           (g_b.temp_fault_active == 0u))
  {
    g_b.temp_fault_active = 1u;
    g_b.temp_fault_reset_used = 0u;
    g_b.temp_fault_reset_pulse_active = 0u;
    g_b.temp_fault_since_ms = now_ms;
    g_b.temp_fault_valid_since_ms = 0u;
    temp_ok = 1u;
    temp10 = g_b.temp_last_ok10;
    g_b.temp_degraded = 1u;
    g_b.temp_recover_since_ms = 0u;
    if (g_b.temp_degraded_event_sent == 0u)
    {
      g_b.temp_degraded_event_sent = 1u;
      event_push(MOD_EV_LINK_DOWN, (int16_t)MODULES_LINK_MAIN_TEMP, 0);
    }
  }
  else if ((g_b.temp_last_ok_ms != 0u) &&
           (g_b.temp_fault_active != 0u) &&
           (g_b.temp_fault_reset_used == 0u))
  {
    if (boiler_temp_fault_start_ds_reset(now_ms) != 0u)
    {
      temp_ok = 1u;
      temp10 = g_b.temp_last_ok10;
      g_b.temp_degraded = 1u;
      g_b.temp_recover_since_ms = 0u;
      g_b.temp_fault_valid_since_ms = 0u;
      if (g_b.temp_degraded_event_sent == 0u)
      {
        g_b.temp_degraded_event_sent = 1u;
        event_push(MOD_EV_LINK_DOWN, (int16_t)MODULES_LINK_MAIN_TEMP, 0);
      }
    }
  }
  else if ((g_b.temp_last_ok_ms != 0u) &&
           (g_b.temp_fault_active != 0u) &&
           (g_b.temp_fault_reset_used != 0u))
  {
    boiler_alarm(BOILER_ALARM_TEMP_INVALID, now_ms);
    boiler_outputs_off();
    boiler_apply_outputs(now_ms);
    boiler_set_state(BOILER_ST_OFF, now_ms, BOILER_TR_TEMP_INVALID);
    g_b.mode = BOILER_MODE_OFF;
    boiler_temp_fault_restore_relay_if_needed();
    return;
  }
  else if ((g_b.temp_last_ok_ms != 0u) &&
           ((uint32_t)(now_ms - g_b.temp_last_ok_ms) <= (uint32_t)APP_TEMP_DEGRADED_GRACE_MS))
  {
    temp_ok = 1u;
    temp10 = g_b.temp_last_ok10;
    g_b.temp_degraded = 1u;
    g_b.temp_recover_since_ms = 0u;
    if (g_b.temp_degraded_event_sent == 0u)
    {
      g_b.temp_degraded_event_sent = 1u;
      event_push(MOD_EV_LINK_DOWN, (int16_t)MODULES_LINK_MAIN_TEMP, 0);
    }
  }
  else
  {
    g_b.temp_degraded = 0u;
    g_b.temp_recover_since_ms = 0u;
  }

  /* spaliny from T3#1 */
#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
  uint8_t spal_ok = g_mod.t3_valid[0];
  int16_t spal10  = g_mod.t3_temp10[0];
#else
  uint8_t spal_ok = 0u;
  int16_t spal10 = 0;
#endif

  /* NadrzÄ™dne awarie */
  if (!temp_ok)
  {
    if ((g_b.temp_last_ok_ms == 0u) &&
        (g_b.temp_startup_grace_until_ms != 0u) &&
        ((int32_t)(now_ms - g_b.temp_startup_grace_until_ms) < 0))
    {
      boiler_outputs_off();
      boiler_apply_outputs(now_ms);
      return;
    }

    if ((g_b.alarm != BOILER_ALARM_NONE) &&
        (g_b.alarm != BOILER_ALARM_TEMP_DEGRADED_LONG) &&
        (g_b.alarm != BOILER_ALARM_TEMP_INVALID))
    {
      boiler_outputs_off();
      boiler_apply_outputs(now_ms);
      return;
    }

    /* sensor degraded too long -> transitional alarm before TEMP_INVALID */
    g_b.out_podajnik = 0u;
    g_b.out_zapalarka = 0u;
    g_b.out_fan_pct = 80u;
    boiler_apply_outputs(now_ms);

    if ((g_b.alarm == BOILER_ALARM_NONE) || (g_b.alarm != BOILER_ALARM_TEMP_DEGRADED_LONG && g_b.alarm != BOILER_ALARM_TEMP_INVALID))
    {
      boiler_alarm(BOILER_ALARM_TEMP_DEGRADED_LONG, now_ms);
      g_b.st_deadline_ms = now_ms + (uint32_t)APP_TEMP_DEGRADED_LONG_ALARM_MS;
    }
    else if (g_b.alarm == BOILER_ALARM_TEMP_DEGRADED_LONG)
    {
      if (g_b.st_deadline_ms && (int32_t)(now_ms - g_b.st_deadline_ms) >= 0)
      {
        boiler_alarm(BOILER_ALARM_TEMP_INVALID, now_ms);
        g_b.st_deadline_ms = now_ms + 20000u; /* 20s purge */
      }
    }
    else if (g_b.alarm == BOILER_ALARM_TEMP_INVALID)
    {
      if (g_b.st_deadline_ms && (int32_t)(now_ms - g_b.st_deadline_ms) >= 0)
      {
        boiler_outputs_off();
        boiler_apply_outputs(now_ms);
        boiler_set_state(BOILER_ST_OFF, now_ms, BOILER_TR_TEMP_INVALID);
        g_b.mode = BOILER_MODE_OFF;
      }
    }
    return;
  }

  /* Overheat handling (temp >= SP_MAX):
     For this installation FAN is combustion air, so on overheat we must NOT add air.
     Therefore: podajnik=0, zapalarka=0, fan=0 while (temp>=max) or during the cooldown window. */
  if (temp10 >= g_bcfg.sp_max10)
  {
    if (g_b.overheat_since_ms == 0u)
    {
      g_b.overheat_since_ms = now_ms;
    }
    if ((uint32_t)(now_ms - g_b.overheat_since_ms) >= (uint32_t)APP_OVERHEAT_CONFIRM_MS)
    {
      if (g_b.alarm != BOILER_ALARM_OVERHEAT)
      {
        g_b.alarm = BOILER_ALARM_OVERHEAT;
        g_b.alarm_latched = 0u;
        boiler_overheat_resume_set(g_b.st);
        boiler_set_state(BOILER_ST_BURNOUT, now_ms, BOILER_TR_OVERHEAT);
        g_b.st_deadline_ms = 0u;
        event_push(MOD_EV_ALARM_SET, (int16_t)BOILER_ALARM_OVERHEAT, (int16_t)BOILER_TR_OVERHEAT);
        boiler_persist_mark_dirty_urgent(now_ms);
      }
    }
  }
  else
  {
    g_b.overheat_since_ms = 0u;
  }

  if (g_b.alarm == BOILER_ALARM_OVERHEAT)
  {
    if (temp10 >= g_bcfg.sp_max10)
    {
      g_b.out_podajnik = 0u;
      g_b.out_zapalarka = 0u;
      g_b.out_fan_pct = 0u;
      boiler_apply_outputs(now_ms);
      return;
    }

    boiler_overheat_release(now_ms);
  }


  /* Afterburner valid in WARMUP and, optionally, in HOLD when a separate HOLD threshold is configured. */
  if (boiler_state_allows_afterburner(g_b.st, NULL) == 0u) { g_b.ab_until_ms = 0u; g_b.ab_active = 0u; }

  if ((g_b.st == BOILER_ST_WARMUP) || (g_b.st == BOILER_ST_HOLD))
  {
    if (spal_ok && (spal10 < g_bcfg.burnout_spaliny10))
    {
      if (g_b.low_spaliny_since_ms == 0u)
      {
        g_b.low_spaliny_since_ms = now_ms;
      }
      else if ((uint32_t)(now_ms - g_b.low_spaliny_since_ms) >= (uint32_t)APP_AUTO_BURNOUT_LOW_SPALINY_MS)
      {
        g_b.autostart_en = 0u;
        g_b.resume_pending = 0u;
        boiler_set_state(BOILER_ST_BURNOUT, now_ms, BOILER_TR_LOW_SPALINY_TIMEOUT);
        boiler_persist_mark_dirty_urgent(now_ms);
        (void)modules_settings_save_now();
      }
    }
    else
    {
      g_b.low_spaliny_since_ms = 0u;
    }
  }
  else
  {
    g_b.low_spaliny_since_ms = 0u;
  }

  switch (g_b.st)
  {
    case BOILER_ST_OFF:
    {
      boiler_outputs_off();
      break;
    }

    case BOILER_ST_IGN_PURGE:
    {
      g_b.out_podajnik = 0u;
      g_b.out_zapalarka = 0u;
      g_b.out_fan_pct = g_bcfg.purge_fan_pct;

      if ((now_ms - g_b.st_t0_ms) >= g_bcfg.purge_ms)
      {
        /* enter ignition */
        g_b.spaliny_valid0 = spal_ok;
        g_b.spaliny0_10 = spal10;

        boiler_set_state(BOILER_ST_IGNITION, now_ms, BOILER_TR_PURGE_DONE);
        boiler_pulser_cfg(now_ms, g_bcfg.ign_feed_on_ms, g_bcfg.ign_feed_off_ms);
      }
      break;
    }

    case BOILER_ST_IGNITION:
    {
      g_b.out_zapalarka = 1u;
      g_b.out_fan_pct = g_bcfg.ign_fan_pct;

      /* pulsed feeding */
      g_b.out_podajnik = boiler_pulser_run(now_ms);

      uint8_t flame = 0u;
      if (spal_ok)
      {
        /* T3 may come back valid a moment after IGNITION starts. Allow the
           absolute exhaust threshold immediately; keep the rise-based check
           only when we have a valid baseline sample. */
        if (g_b.spaliny_valid0 == 0u)
        {
          g_b.spaliny_valid0 = 1u;
          g_b.spaliny0_10 = spal10;
        }

        if (spal10 >= g_bcfg.flame_abs10) flame = 1u;
        else if ((int16_t)(spal10 - g_b.spaliny0_10) >= g_bcfg.flame_rise10) flame = 1u;
      }
      else
      {
        /* fallback by time if no spaliny sensor */
        if ((now_ms - g_b.st_t0_ms) >= g_bcfg.ign_fallback_ms) flame = 1u;
      }

      if (flame)
      {
        /* Do not leak the tail of an IGNITION feeder pulse into the
           IGNITION->WARMUP transition. WARMUP will arm its own cycle on the
           next tick, starting from a safe OFF phase. */
        g_b.out_podajnik = 0u;
        g_b.out_zapalarka = 0u;
        boiler_set_state(BOILER_ST_WARMUP, now_ms, BOILER_TR_FLAME_DETECTED);
        /* configure pulser after we compute power level */
      }
      else if ((now_ms - g_b.st_t0_ms) >= g_bcfg.ign_max_ms)
      {
        /* ignition failed -> retry purge */
        g_b.retry_count++;
        g_b.out_podajnik = 0u;
        g_b.out_zapalarka = 0u;
        g_b.out_fan_pct = 70u;

        if (g_b.retry_count > g_bcfg.ign_retry_max)
        {
          boiler_alarm(BOILER_ALARM_IGNITION_FAIL, now_ms);
          g_b.mode = BOILER_MODE_OFF;
          boiler_outputs_off();
        }
        else
        {
          boiler_set_state(BOILER_ST_RETRY_PURGE, now_ms, BOILER_TR_IGN_RETRY);
          g_b.st_deadline_ms = now_ms + g_bcfg.retry_purge_ms;
        }
      }
      break;
    }

    case BOILER_ST_RETRY_PURGE:
    {
      g_b.out_podajnik = 0u;
      g_b.out_zapalarka = 0u;
      g_b.out_fan_pct = 70u;
      if (g_b.st_deadline_ms && (int32_t)(now_ms - g_b.st_deadline_ms) >= 0)
      {
        /* restart ignition directly */
        g_b.spaliny_valid0 = spal_ok;
        g_b.spaliny0_10 = spal10;
        boiler_set_state(BOILER_ST_IGNITION, now_ms, BOILER_TR_RETRY_PURGE_DONE);
        boiler_pulser_cfg(now_ms, g_bcfg.ign_feed_on_ms, g_bcfg.ign_feed_off_ms);
      }
      break;
    }

    case BOILER_ST_WARMUP:
    {
      /* power step by error */
      const int16_t e10 = (int16_t)(g_bcfg.sp_target10 - temp10);
      const int16_t hold_enter10 = boiler_hold_enter_delta10();

      uint32_t on_ms = 0, off_ms = 0;
      uint8_t fan = 0;

      /* HOLD entry must not sit above the HOLD->WARMUP hysteresis threshold,
         otherwise the state machine can flap between the two states. */
      if (e10 < hold_enter10)
      {
        /* Do not leak the tail of a WARMUP feeder pulse into HOLD. HOLD will
           arm its own cycle on the next tick from a safe OFF phase. */
        g_b.out_podajnik = 0u;
        boiler_set_state(BOILER_ST_HOLD, now_ms, BOILER_TR_TARGET_REACHED);
        boiler_pulser_cfg_preserve_phase(now_ms, g_bcfg.hold_on_ms, g_bcfg.hold_off_ms);
        break;
      }
      if (e10 >= g_bcfg.hi_delta10)      { on_ms = g_bcfg.hi_on_ms;  off_ms = g_bcfg.hi_off_ms; }
      else if (e10 >= g_bcfg.mid_delta10){ on_ms = g_bcfg.mid_on_ms; off_ms = g_bcfg.mid_off_ms; }
      else                               { on_ms = g_bcfg.lo_on_ms;  off_ms = g_bcfg.lo_off_ms; }

      fan = boiler_warmup_fan_pct_for_error10(e10);

      /* (re)configure pulser if different */
      if (g_b.pulse_on_ms != on_ms || g_b.pulse_off_ms != off_ms)
        boiler_pulser_cfg_preserve_phase(now_ms, on_ms, off_ms);

      g_b.out_fan_pct = fan;
      g_b.out_zapalarka = 0u;
      g_b.out_podajnik = boiler_pulser_run(now_ms);
      g_b.out_podajnik = boiler_afterburner_apply(g_b.out_podajnik, now_ms);
      g_b.out_podajnik = boiler_flame_shift_apply(g_b.out_podajnik, now_ms);
      break;
    }

    case BOILER_ST_HOLD:
    {
      /* hysteresis */
      const int16_t low10  = (int16_t)(g_bcfg.sp_target10 - g_bcfg.hyst_low10);
      const int16_t high10 = (int16_t)(g_bcfg.sp_target10 + g_bcfg.hyst_high10);

      if (temp10 <= low10)
      {
        /* Do not leak the tail of a HOLD feeder pulse into WARMUP. WARMUP will
           arm its own cycle on the next tick from a safe OFF phase. */
        g_b.out_podajnik = 0u;
        boiler_set_state(BOILER_ST_WARMUP, now_ms, BOILER_TR_HYST_LOW_REHEAT);
        break;
      }

      g_b.out_zapalarka = 0u;
      /* In this installation HOLD feeder should follow configured cycle values
         continuously (subject to global safety guards like SP_MAX/alarms). */
      if (g_b.pulse_on_ms != g_bcfg.hold_on_ms || g_b.pulse_off_ms != g_bcfg.hold_off_ms)
        boiler_pulser_cfg_preserve_phase(now_ms, g_bcfg.hold_on_ms, g_bcfg.hold_off_ms);

      g_b.out_podajnik = boiler_pulser_run(now_ms);
      g_b.out_podajnik = boiler_afterburner_apply(g_b.out_podajnik, now_ms);
      g_b.out_podajnik = boiler_flame_shift_apply(g_b.out_podajnik, now_ms);

      if (g_bcfg.hold_fan_pct == 0u)
      {
        g_b.out_fan_pct = 0u;
      }
      else if (temp10 >= high10)
      {
        g_b.out_fan_pct = (g_bcfg.hold_fan_pct > 10u) ? g_bcfg.hold_fan_pct : 10u;
      }
      else
      {
        g_b.out_fan_pct = g_bcfg.hold_fan_pct;
      }
      break;
    }

    case BOILER_ST_BURNOUT:
    {
      g_b.out_podajnik = 0u;
      g_b.out_zapalarka = 0u;
      g_b.out_fan_pct = (g_b.alarm == BOILER_ALARM_OVERHEAT) ? 0u : g_bcfg.burnout_fan_pct;

      const uint32_t dt = (now_ms - g_b.st_t0_ms);

      uint8_t done = 0u;
      if (dt >= g_bcfg.burnout_min_ms)
      {
        if (spal_ok && (spal10 < g_bcfg.burnout_spaliny10))
        {
          /* spaliny low -> likely no flame */
          done = 1u;
        }
        else if (dt >= g_bcfg.burnout_max_ms)
        {
          done = 1u;
        }
      }

      /* If this burnout was triggered by overheat, respect forced deadline */
      if (g_b.st_deadline_ms)
      {
        if ((int32_t)(now_ms - g_b.st_deadline_ms) < 0)
          done = 0u;
      }

      if (done)
      {
        boiler_outputs_off();
        boiler_apply_outputs(now_ms);
        boiler_set_state(BOILER_ST_OFF, now_ms, BOILER_TR_BURNOUT_DONE);

        if (g_b.alarm_latched)
        {
          g_b.mode = BOILER_MODE_OFF;
        }
      }
      break;
    }

    case BOILER_ST_ALARM:
    default:
    {
      /* stay safe */
      g_b.out_podajnik = 0u;
      g_b.out_zapalarka = 0u;
      g_b.out_fan_pct = 0u;
      break;
    }
  }
  boiler_pod_enforce_min_pause(now_ms);

  if (boiler_fan_inhibit_active(now_ms) != 0u)
  {
    g_b.out_fan_pct = 0u;
  }

  boiler_apply_outputs(now_ms);
}
