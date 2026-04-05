#pragma once
#include <stdint.h>
#include "modbus_rtu.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  modbus_rtu_t *mb;
  uint8_t addr;

  uint16_t coil_base;
  uint16_t di_base;

  uint32_t poll_ms;
  uint32_t next_ms;

  uint8_t relays; /* bit0=ch1 ... bit7=ch8 */
  uint8_t inputs; /* bit0=DI1 ... bit7=DI8 */

  uint8_t valid;
  uint8_t fail_streak;
} relay8_di8_modbus_t;

void relay8_di8_init(relay8_di8_modbus_t *dev, modbus_rtu_t *mb, uint8_t slave_addr,
                     uint16_t coil_base, uint16_t di_base, uint32_t poll_ms);

void relay8_di8_task(relay8_di8_modbus_t *dev, uint32_t now_ms);

/* Set relay channel (1..8) */
int  relay8_di8_set_relay(relay8_di8_modbus_t *dev, uint8_t ch_1to8, uint8_t on);

/* Cached getters */
uint8_t relay8_di8_get_relays(const relay8_di8_modbus_t *dev);
uint8_t relay8_di8_get_inputs(const relay8_di8_modbus_t *dev);
uint8_t relay8_di8_valid(const relay8_di8_modbus_t *dev);

#ifdef __cplusplus
}
#endif
