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

/* RS485 Modbus temperature modules (T3): get temperature for idx 1..3 in 0.1°C.
 * Returns 0 if available and valid.
 */
int  modules_get_t3_temp10(uint8_t idx_1to3, int16_t *out_temp10);
int  modules_get_t3_last_rc(uint8_t idx_1to3, int *out_rc);
int  modules_get_t3_last_ok_ms(uint8_t idx_1to3, uint32_t *out_ms);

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



/* Diagnostic: reset flags captured at boot (RCC CSR). */
uint32_t modules_get_reset_flags(void);


/* Debug: direct Modbus u16 read via shared RS485 bus.
 * fc: 3 (holding) or 4 (input)
 * reg: Modbus register address (0-based).
 * Returns 0 on success, negative on error.
 */
int  modules_modbus_read_u16(uint8_t addr, uint8_t fc, uint16_t reg, uint16_t *out_u16);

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

uint8_t  modules_boiler_get_mode(void);
uint8_t  modules_boiler_get_state(void);
uint8_t  modules_boiler_get_alarm(void);
uint8_t  modules_boiler_get_alarm_latched(void);
int16_t  modules_boiler_get_target10(void);  /* 0.1°C */
int16_t  modules_boiler_get_max10(void);     /* 0.1°C */
uint8_t  modules_boiler_get_fan_pct(void);   /* 0..100 */

/* Setpoints are stored in STM and used by AUTO cycle.
 * Returns 0 on success, negative on range/validation error.
 */
int      modules_boiler_set_target10(int16_t target10);
int      modules_boiler_set_max10(int16_t max10);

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

#ifdef __cplusplus
}
#endif
