#pragma once
#include <stdint.h>
#include "stm32h7xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  UART_HandleTypeDef *huart;
  uint32_t tx_timeout_ms;
  uint32_t rx_timeout_ms;
  uint32_t gap_ms;
} modbus_rtu_t;

void modbus_rtu_init(modbus_rtu_t *mb, UART_HandleTypeDef *huart,
                     uint32_t tx_timeout_ms, uint32_t rx_timeout_ms, uint32_t gap_ms);

/* Low-level transaction (RTU frame with CRC). Returns 0 on success; negative on error. */
int  modbus_rtu_txrx(modbus_rtu_t *mb,
                     const uint8_t *tx, uint16_t tx_len,
                     uint8_t *rx, uint16_t rx_cap, uint16_t *out_len);

/* Helpers */
int  modbus_rtu_read_bits(modbus_rtu_t *mb, uint8_t addr, uint8_t fc_01_or_02,
                          uint16_t start, uint16_t qty, uint8_t *out_bits, uint16_t out_bits_cap);

int  modbus_rtu_write_single_coil(modbus_rtu_t *mb, uint8_t addr, uint16_t coil, uint8_t on);

int  modbus_rtu_read_holding_u16(modbus_rtu_t *mb, uint8_t addr, uint16_t reg, uint16_t *out_val);

/* Read one input register (function 0x04). */
int modbus_rtu_read_input_u16(modbus_rtu_t *m, uint8_t slave, uint16_t reg0, uint16_t *out_u16);

int  modbus_rtu_read_holding_buf(modbus_rtu_t *mb, uint8_t addr, uint16_t start_reg, uint16_t qty,
                                 uint16_t *out_regs, uint16_t out_cap);

/* Read multiple input registers (function 0x04). */
int  modbus_rtu_read_input_buf(modbus_rtu_t *mb, uint8_t addr, uint16_t start_reg, uint16_t qty,
                               uint16_t *out_regs, uint16_t out_cap);

int  modbus_rtu_write_single_reg_u16(modbus_rtu_t *mb, uint8_t addr, uint16_t reg, uint16_t val);

/* 1 while a Modbus RTU transaction is in progress (lock held + TX/RX active). */
uint8_t modbus_rtu_is_busy(void);

#ifdef __cplusplus
}
#endif
