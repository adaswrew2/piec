#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void modules_init(void);
void modules_task(uint32_t now_ms);

int  modules_request_temp_now(void);
int  modules_set_relay16(uint8_t relay_1to16, uint8_t on);

uint16_t modules_get_relays16(void);
uint16_t modules_get_inputs16(void);

void modules_get_states(int16_t *out_temp10, uint8_t *out_temp_valid,
                        uint16_t *out_rel16, uint16_t *out_di16);

/* DS18B20 module temperatures: channel 1..8 in 0.1°C. Returns 0 on success. */
int  modules_get_ds18_temp10(uint8_t ch_1to8, int16_t *out_temp10);
int  modules_get_ds18_raw_u16(uint8_t ch_1to8, uint16_t *out_raw);
int  modules_get_ds18_signal_diag(uint8_t ch_1to8,
                                  uint32_t *out_low_reject_count,
                                  uint8_t *out_low_pending,
                                  uint8_t *out_low_pending_count);
int  modules_get_ds18_diag(int *out_last_rc, uint8_t *out_fail_streak, uint32_t *out_last_ok_ms, uint8_t *out_last_fc, uint8_t *out_last_valid_count, uint32_t *out_recover_count);
uint8_t modules_ds18_valid(void);
int  modules_get_ds18_mbdiag_last_tx(uint8_t *out_buf, uint8_t max_len, uint8_t *out_len);
int  modules_get_ds18_mbdiag_last_rx(uint8_t *out_buf, uint8_t max_len, uint8_t *out_len);
int  modules_get_ds18_mbdiag_last_isr(uint32_t *out_isr);
int  modules_get_ds18_mbdiag_last_rc(int32_t *out_rc);
int  modules_get_ds18_mbdiag_counts(uint32_t *out_tx, uint32_t *out_rx, uint32_t *out_ok,
                                    uint32_t *out_short, uint32_t *out_crc, uint32_t *out_exc,
                                    uint32_t *out_last_tx_ms, uint32_t *out_last_rx_ms);
int  modules_ds18_probe_frame(uint8_t fc, uint16_t start_reg, uint16_t *out_regs, uint16_t out_cap);

/* RS485 Modbus temperature modules (T3): get temperature for idx 1..3 in 0.1°C.
 * Returns 0 if available and valid.
 */
int  modules_get_t3_temp10(uint8_t idx_1to3, int16_t *out_temp10);
int  modules_get_t3_last_rc(uint8_t idx_1to3, int *out_rc);
int  modules_get_t3_last_ok_ms(uint8_t idx_1to3, uint32_t *out_ms);
int  modules_get_t3_signal_diag(uint8_t idx_1to3,
                                uint16_t *out_last_raw,
                                uint8_t *out_read_mode,
                                uint32_t *out_jump_reject_count,
                                uint32_t *out_low_reject_count,
                                uint8_t *out_low_pending);
int  modules_get_t3_mbdiag(uint8_t idx_1to3,
                           uint32_t *out_last_tx_ms,
                           uint32_t *out_last_rx_ms,
                           uint32_t *out_last_isr,
                           int32_t *out_last_rc,
                           uint32_t *out_tx_cnt,
                           uint32_t *out_rx_cnt,
                           uint32_t *out_ok_cnt,
                           uint32_t *out_short_cnt,
                           uint32_t *out_crc_cnt,
                           uint32_t *out_exc_cnt);

/* RS485 Modbus temperature+humidity sensors (TH): idx 1..2.
 * Temperature is 0.1°C (signed). Humidity is 0.1 %RH (0..1000).
 * Returns 0 if available and valid.
 */
int  modules_get_th_temp10(uint8_t idx_1to2, int16_t *out_temp10);
int  modules_get_th_hum10(uint8_t idx_1to2, uint16_t *out_hum10);
int  modules_get_th_last_rc(uint8_t idx_1to2, int *out_rc);
int  modules_get_th_valid(uint8_t idx_1to2, uint8_t *out_valid);
int  modules_get_th_last_raw(uint8_t idx_1to2, uint16_t *out_reg0, uint16_t *out_reg1);
int  modules_get_th_last_fmt(uint8_t idx_1to2, uint8_t *out_fmt);
int  modules_get_th_last_ok_ms(uint8_t idx_1to2, uint32_t *out_ms);


/* TH Modbus diagnostics (for debugging comms issues). */
int  modules_get_th_mbdiag_last_tx(uint8_t idx_1to2, uint8_t *out_buf, uint8_t max_len, uint8_t *out_len);
int  modules_get_th_mbdiag_last_rx(uint8_t idx_1to2, uint8_t *out_buf, uint8_t max_len, uint8_t *out_len);
int  modules_get_th_mbdiag_last_isr(uint8_t idx_1to2, uint32_t *out_isr);
int  modules_get_th_mbdiag_last_rc(uint8_t idx_1to2, int32_t *out_rc);
int  modules_get_th_mbdiag_counts( uint8_t idx_1to2,
                                  uint32_t *out_tx, uint32_t *out_rx, uint32_t *out_ok,
                                  uint32_t *out_short, uint32_t *out_crc, uint32_t *out_exc,
                                  uint32_t *out_last_tx_ms, uint32_t *out_last_rx_ms);

/* External Modbus flame sensor (Arduino Nano + LM393). */
int  modules_get_flame_mb(uint8_t *out_valid,
                          uint8_t *out_state,
                          uint8_t *out_raw,
                          uint16_t *out_analog,
                          uint16_t *out_uptime_s,
                          int *out_rc,
                          uint32_t *out_last_ok_ms);



/* Diagnostic: reset flags captured at boot (RCC CSR). */
uint32_t modules_get_reset_flags(void);
int  modules_get_rs485_recover_diag(uint32_t *out_count,
                                    uint32_t *out_last_ms,
                                    uint8_t *out_blackout_active);


/* Debug: direct Modbus u16 read via shared RS485 bus.
 * fc: 3 (holding) or 4 (input)
 * reg: Modbus register address (0-based).
 * Returns 0 on success, negative on error.
 */
int  modules_modbus_read_u16(uint8_t addr, uint8_t fc, uint16_t reg, uint16_t *out_u16);
int  modules_modbus_read_buf(uint8_t addr, uint8_t fc, uint16_t start_reg, uint16_t qty,
                             uint16_t *out_regs, uint16_t out_cap);
int  modules_modbus_read_bits(uint8_t addr, uint8_t fc, uint16_t start_bit, uint16_t qty,
                              uint8_t *out_bits, uint16_t out_cap);
int  modules_modbus_probe_u16(uint8_t addr,
                              uint8_t fc,
                              uint16_t reg,
                              uint16_t *out_u16,
                              uint32_t *out_baud,
                              uint8_t *out_parity,
                              uint8_t *out_modes_tried,
                              int32_t *out_last_rc);
void modules_rs485_diag_quiet_for(uint32_t now_ms, uint32_t duration_ms);
uint32_t modules_rs485_diag_quiet_remaining_ms(uint32_t now_ms);

/* Direct VFD control over shared RS485 (Modbus RTU write-single-register, FC06).
 * hz10: target frequency in 0.1 Hz units (0 => stop).
 * scale10: raw-per-1Hz multiplied by 10.
 *   Example:
 *     register uses 0.01 Hz units  => scale10=1000
 *     register uses 0.1  Hz units  => scale10=100
 *     register uses 1.0  Hz units  => scale10=10
 */
int  modules_vfd_set_modbus(uint8_t addr,
                            uint16_t run_reg,
                            uint16_t freq_reg,
                            uint16_t run_on_val,
                            uint16_t run_off_val,
                            uint16_t hz10,
                            uint16_t scale10);
void modules_vfd_get_status(uint8_t *out_run,
                            uint16_t *out_hz10,
                            int32_t *out_last_rc,
                            uint32_t *out_last_ms);

/* --------------------------------------------------------------------------
 * Boiler (furnace) control API
 * --------------------------------------------------------------------------
 * NOTE: do not use names like BOILER_MODE_OFF here, because modules.c defines
 *       enum members with those identifiers. Using macros with the same names
 *       would break compilation.
 */

#define MODULES_BOILER_MODE_OFF    0u
#define MODULES_BOILER_MODE_AUTO   1u
#define MODULES_BOILER_MODE_MANUAL 2u

#define MODULES_BOILER_ST_OFF          0u
#define MODULES_BOILER_ST_IGN_PURGE    1u
#define MODULES_BOILER_ST_IGNITION     2u
#define MODULES_BOILER_ST_RETRY_PURGE  3u
#define MODULES_BOILER_ST_WARMUP       4u
#define MODULES_BOILER_ST_HOLD         5u
#define MODULES_BOILER_ST_BURNOUT      6u
#define MODULES_BOILER_ST_ALARM        7u

#define MODULES_BOILER_ALARM_NONE          0u
#define MODULES_BOILER_ALARM_TEMP_INVALID  1u
#define MODULES_BOILER_ALARM_OVERHEAT      2u
#define MODULES_BOILER_ALARM_IGNITION_FAIL 3u
#define MODULES_BOILER_ALARM_OUTPUT_MISMATCH 4u
#define MODULES_BOILER_ALARM_HW_FAILSAFE   5u
#define MODULES_BOILER_ALARM_TEMP_DEGRADED_LONG 6u

#define MODULES_PROFILE_ECO      0u
#define MODULES_PROFILE_KOMFORT  1u
#define MODULES_PROFILE_MOC      2u

#define MODULES_PROFILE_SOURCE_MANUAL   0u
#define MODULES_PROFILE_SOURCE_SCHEDULE 1u

/* Keys used by STM-side intent/actual/reason API (mostly pumps plus selected actuators). */
typedef enum {
  MODULES_PUMP_CWU = 0u,
  MODULES_PUMP_CYR = 1u,
  MODULES_PUMP_DOM_CO = 2u,
  MODULES_PUMP_DOM_PODL = 3u,
  MODULES_PUMP_WARSZTAT_CO = 4u,
  MODULES_PUMP_WARSZTAT_HTR = 5u,
  MODULES_PUMP_WARSZTAT_HTR2 = 6u,
  MODULES_PUMP_ZRASZACZ_TUNELU = 7u,
  MODULES_PUMP_PSIARNIA_CO = 8u,
  MODULES_PUMP_PSIARNIA_PODL = 9u,
  MODULES_PUMP_COUNT = 10u
} modules_pump_key_t;

typedef struct {
  uint16_t minute_of_day;
  uint8_t profile;
} modules_schedule_slot_t;

uint8_t  modules_boiler_get_mode(void);
uint8_t  modules_boiler_get_state(void);
uint8_t  modules_boiler_get_alarm(void);
uint8_t  modules_boiler_get_alarm_latched(void);
uint8_t  modules_boiler_get_autostart(void);
int16_t  modules_boiler_get_target10(void);  /* 0.1°C */
int16_t  modules_boiler_get_max10(void);     /* 0.1°C */
uint8_t  modules_boiler_get_fan_pct(void);   /* 0..100 */
uint16_t modules_boiler_get_fan_hz10(void);  /* 0.1 Hz, mapped from FAN% for VFD auto */
uint32_t modules_boiler_get_fan_inhibit_rem_ms(void);
uint8_t  modules_boiler_get_last_state_from(void);
uint8_t  modules_boiler_get_last_state_to(void);
uint8_t  modules_boiler_get_last_transition_reason(void);
uint32_t modules_boiler_get_last_transition_ms(void);
const char *modules_boiler_transition_reason_name(uint8_t reason);
uint8_t  modules_boiler_get_temp_degraded(void);
uint8_t  modules_boiler_get_start_interlock_ok(void);
const char *modules_boiler_get_last_start_block_reason(void);
const char *modules_boiler_get_current_start_block_reason(void);

/* Setpoints are stored in STM and used by AUTO cycle.
 * Returns 0 on success, negative on range/validation error.
 */
int      modules_boiler_set_target10(int16_t target10);
int      modules_boiler_set_max10(int16_t max10);
int      modules_boiler_set_fan_enable(uint8_t en);
int      modules_boiler_set_fan_max_hz10(uint16_t max_hz10);
int      modules_boiler_set_fan_thresholds10(int16_t hi_delta10, int16_t mid_delta10, int16_t lo_delta10);
int      modules_boiler_set_fan_profile_pct(uint8_t purge_pct,
                                            uint8_t ign_pct,
                                            uint8_t hi_pct,
                                            uint8_t mid_pct,
                                            uint8_t lo_pct,
                                            uint8_t hold_pct,
                                            uint8_t burnout_pct);
int      modules_boiler_set_burnout_spaliny10(int16_t temp10);
int16_t  modules_boiler_get_burnout_spaliny10(void);
void     modules_boiler_get_fan_cfg(uint8_t *out_en,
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
                                    uint8_t *out_burnout_pct);
void     modules_boiler_set_autostart(uint8_t en);
int      modules_settings_save_now(void);
int      modules_boiler_ab_set(uint8_t en, int16_t diff10, uint32_t min_pause_ms, uint32_t on_ms);
void     modules_boiler_ab_get(uint8_t *out_en, int16_t *out_diff10, uint32_t *out_min_pause_ms, uint32_t *out_on_ms);
int      modules_boiler_ab_set_hold_diff10(int16_t hold_diff10);
void     modules_boiler_ab_get_hold_diff10(int16_t *out_hold_diff10);
uint8_t  modules_boiler_ab_get_active(void);
int      modules_boiler_cycle_set_ms(uint32_t work_on_ms, uint32_t work_off_ms,
                                     uint32_t hold_on_ms, uint32_t hold_off_ms);
void     modules_boiler_cycle_get_ms(uint32_t *out_work_on_ms, uint32_t *out_work_off_ms,
                                     uint32_t *out_hold_on_ms, uint32_t *out_hold_off_ms);

/* Alarm reset (clears latched flag). Does not auto-start. */
void     modules_boiler_alarm_reset(uint32_t now_ms);

/* Mode control. Switching into MANUAL forces all boiler outputs OFF first.
 * Switching into OFF also forces outputs OFF.
 */
void     modules_boiler_set_mode(uint8_t mode_u8, uint32_t now_ms);

/* START/STOP for AUTO mode.
 * START transitions to ignition purge.
 * STOP transitions to burnout (fan run-out) then OFF.
 */
void     modules_boiler_start(uint32_t now_ms);
void     modules_boiler_stop(uint32_t now_ms);

/* CWU priority (priorytet CWU) status */
uint8_t  modules_cwu_prio_get_active(void);
int      modules_cwu_prio_set_enabled(uint8_t en);
int      modules_cwu_prio_set_temp10(int16_t temp10);
void     modules_cwu_prio_get_cfg(uint8_t *out_en, int16_t *out_temp10);

/* Pump unlock temperature (0.1C) for non-CWU/non-CYR circuits. */
int      modules_pump_unlock_temp_set10(int16_t temp10);
int16_t  modules_pump_unlock_temp_get10(void);

/* Pump intent/actual/reason API (autorytatywne po stronie STM). */
int      modules_pump_intent_set(uint8_t pump_key, uint8_t on);
int      modules_pump_intent_get(uint8_t pump_key, uint8_t *out_on);
int      modules_pump_actual_get(uint8_t pump_key, uint8_t *out_on);
const char *modules_pump_reason_get(uint8_t pump_key);

/* Tunnel sprinkler automation (sensor source: TUNEL_SRODEK / T3#3). */
int      modules_tspr_set_temp10(int16_t temp10);
int      modules_tspr_set_on_ms(uint32_t on_ms);
int      modules_feeder_shift_set_ms(uint32_t on_ms);
int      modules_feeder_shift_set_flame_trigger(uint8_t en);
void     modules_tspr_get_cfg(int16_t *out_temp10, uint32_t *out_on_ms);
uint32_t modules_feeder_shift_get_ms(void);
void     modules_feeder_shift_get_flame_trigger(uint8_t *out_en);
const char *modules_tspr_get_state_name(void);
void     modules_tspr_get_status(uint8_t *out_auto_active,
                                 uint8_t *out_sensor_ok,
                                 uint32_t *out_remain_ms,
                                 uint32_t *out_last_trigger_ms);

/* Profile/schedule runtime (authoritative in STM). */
uint8_t  modules_profile_get_active(void);
uint8_t  modules_profile_get_source(void);
int      modules_profile_set_active(uint8_t profile, uint8_t source);
uint8_t  modules_schedule_get_enabled(void);
void     modules_schedule_set_enabled(uint8_t en);
int      modules_schedule_slot_set(uint8_t idx_1to3, uint16_t minute_of_day, uint8_t profile);
int      modules_schedule_slot_get(uint8_t idx_1to3, modules_schedule_slot_t *out_slot);
int      modules_schedule_next_get(uint32_t now_ms, uint32_t *out_epoch_s, uint8_t *out_profile);

/* Speed-CWU settings (persisted on STM). */
void     modules_speed_cwu_get(uint8_t *out_en, uint16_t *out_fan_hz10,
                               uint8_t *out_ab_force, uint8_t *out_auto_off_lt_cwu);
int      modules_speed_cwu_set(uint8_t en, uint16_t fan_hz10, uint8_t ab_force, uint8_t auto_off_lt_cwu);

/* Soft RTC: sync from gateway, then STM advances local epoch autonomously. */
int      modules_time_sync_epoch(uint32_t epoch_s, uint32_t now_ms);
uint8_t  modules_time_is_synced(void);
uint32_t modules_time_epoch_now(uint32_t now_ms);
void     modules_time_set_tz_min(int16_t tz_min);
int16_t  modules_time_get_tz_min(void);

/* Communication quality counters for rolling 15-minute window. */
void     modules_quality_get_15m(uint32_t *out_total_samples, uint32_t *out_lost_samples);

/* Link-quality channels (per-device drop/recovery stats). */
#define MODULES_LINK_MAIN_TEMP 1u
#define MODULES_LINK_T3_1      2u
#define MODULES_LINK_T3_2      3u
#define MODULES_LINK_T3_3      4u
#define MODULES_LINK_TH_1      5u
#define MODULES_LINK_TH_2      6u

int      modules_link_quality_get(uint8_t link_id,
                                  uint8_t *out_valid,
                                  uint32_t *out_down_count,
                                  uint32_t *out_recover_count,
                                  uint32_t *out_last_recover_ms,
                                  uint32_t *out_worst_recover_ms);

/* Event ring buffer (STM-side diagnostics). */
typedef struct {
  uint32_t ts_ms;
  uint16_t code;
  int16_t  v1;
  int16_t  v2;
} modules_event_t;

uint16_t modules_events_count(void);
uint16_t modules_events_snapshot(modules_event_t *out, uint16_t max_events);
const char *modules_event_code_name(uint16_t code);
uint32_t modules_events_dropped_count(void);

#ifdef __cplusplus
}
#endif
