#include "modbus_rtu.h"
#include "app_config.h"
#include <string.h>

/* Optional watchdog hook used inside potentially long Modbus operations.
 * If your main code provides a real implementation, it will override this weak stub.
 */
__attribute__((weak)) void app_watchdog_kick(void) {}
__attribute__((weak)) void modbus_diag_tx(const uint8_t *buf, uint16_t len, uint32_t isr)
{
  (void)buf; (void)len; (void)isr;
}
__attribute__((weak)) void modbus_diag_rx(const uint8_t *buf, uint16_t len, uint32_t isr)
{
  (void)buf; (void)len; (void)isr;
}
__attribute__((weak)) void modbus_diag_done(int rc, uint16_t got, uint32_t isr)
{
  (void)rc; (void)got; (void)isr;
}



/* Global lock to serialize Modbus RTU access.
 * The stack is not re-entrant (shared UART + shared buffers), and callers may come
 * from different contexts (main loop + network thread). This lock prevents frame
 * interleaving and memory corruption.
 */
static volatile uint8_t g_mb_lock = 0;
static volatile uint8_t g_mb_busy = 0;

static int mb_lock_wait(uint32_t timeout_ms)
{
  uint32_t t0 = HAL_GetTick();
  while (__atomic_exchange_n(&g_mb_lock, 1u, __ATOMIC_ACQ_REL) != 0u)
  {
    app_watchdog_kick();
    if ((HAL_GetTick() - t0) >= timeout_ms) return -11;
  }
  return 0;
}

static void mb_unlock(void)
{
  __atomic_store_n(&g_mb_lock, 0u, __ATOMIC_RELEASE);
}

uint8_t modbus_rtu_is_busy(void)
{
  return __atomic_load_n(&g_mb_busy, __ATOMIC_ACQUIRE);
}

static uint16_t mb_crc16(const uint8_t *buf, uint16_t len)
{
  uint16_t crc = 0xFFFFu;
  for (uint16_t pos = 0; pos < len; pos++)
  {
    crc ^= (uint16_t)buf[pos];
    for (uint8_t i = 0; i < 8u; i++)
    {
      if (crc & 0x0001u) crc = (uint16_t)((crc >> 1) ^ 0xA001u);
      else              crc >>= 1;
    }
  }
  return crc;
}

/*
 * DWT-based timing: robust timeouts without relying on SysTick/HAL_GetTick.
 * This avoids a class of rare stalls where HAL UART timeouts never expire.
 */
static uint8_t  g_dwt_ready  = 0u;
static uint32_t g_cyc_per_us = 1u;

#if defined(USART_ISR_RXNE_RXFNE)
#define MB_RXNE_FLAG USART_ISR_RXNE_RXFNE
#else
#define MB_RXNE_FLAG USART_ISR_RXNE
#endif

#if defined(USART_ISR_TXE_TXFNF)
#define MB_TXE_FLAG USART_ISR_TXE_TXFNF
#else
#define MB_TXE_FLAG USART_ISR_TXE
#endif

static void mb_dwt_init_if_needed(void)
{
  if (g_dwt_ready) return;

  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0u;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  uint32_t hz = SystemCoreClock;
  if (hz == 0u) hz = 400000000u; /* safe fallback for H755 */
  g_cyc_per_us = hz / 1000000u;
  if (g_cyc_per_us == 0u) g_cyc_per_us = 1u;
  g_dwt_ready = 1u;
}

static inline uint32_t mb_dwt_now(void)
{
  return DWT->CYCCNT;
}

static void mb_delay_us(uint32_t us)
{
  if (!g_dwt_ready)
  {
    /* Crude fallback (should not normally happen). */
    for (volatile uint32_t i = 0; i < (us * 16u); i++) { __NOP(); }
    return;
  }

  const uint32_t start = mb_dwt_now();
  const uint32_t lim = us * g_cyc_per_us;
  while ((uint32_t)(mb_dwt_now() - start) < lim)
  {
    app_watchdog_kick();
  }
}

static void mb_delay_ms(uint32_t ms)
{
  while (ms--) mb_delay_us(1000u);
}

static void mb_uart_clear_errors(USART_TypeDef *U)
{
  uint32_t icr = 0u;
#ifdef USART_ICR_ORECF
  icr |= USART_ICR_ORECF;
#endif
#ifdef USART_ICR_FECF
  icr |= USART_ICR_FECF;
#endif
#ifdef USART_ICR_NECF
  icr |= USART_ICR_NECF;
#endif
#ifdef USART_ICR_PECF
  icr |= USART_ICR_PECF;
#endif
#ifdef USART_ICR_IDLECF
  icr |= USART_ICR_IDLECF;
#endif
  if (icr) U->ICR = icr;
}

static inline void mb_rs485_set_tx(uint8_t tx)
{
  /* STM-side RS485 transceivers frequently need DIR/DE GPIO control.
     USB-RS485 dongles are often auto-direction, so this compiles to a no-op if no pin macros exist.
     Optional: define RS485_DIR_ACTIVE_LOW or RS485_DE_ACTIVE_LOW to invert polarity if your HW uses it. */
#if defined(RS485_DIR_GPIO_Port) && defined(RS485_DIR_Pin)
  HAL_GPIO_WritePin(RS485_DIR_GPIO_Port, RS485_DIR_Pin,
#if defined(RS485_DIR_ACTIVE_LOW)
                    tx ? GPIO_PIN_RESET : GPIO_PIN_SET
#else
                    tx ? GPIO_PIN_SET : GPIO_PIN_RESET
#endif
  );
#elif defined(RS485_DE_GPIO_Port) && defined(RS485_DE_Pin)
  HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin,
#if defined(RS485_DE_ACTIVE_LOW)
                    tx ? GPIO_PIN_RESET : GPIO_PIN_SET
#else
                    tx ? GPIO_PIN_SET : GPIO_PIN_RESET
#endif
  );
#else
  (void)tx;
#endif
}



static void mb_flush_rx(UART_HandleTypeDef *huart)
{
  /* Bounded, register-level RX drain (no HAL state-machine, no SysTick dependency). */
  if (!huart || !huart->Instance) return;
  mb_dwt_init_if_needed();

  USART_TypeDef *U = huart->Instance;
  mb_uart_clear_errors(U);

  uint32_t n = 0u;
  const uint32_t start = mb_dwt_now();
  const uint32_t lim = 2000u * g_cyc_per_us; /* 2 ms */
  while ((U->ISR & MB_RXNE_FLAG) != 0u)
  {
    (void)U->RDR;
    app_watchdog_kick();
    n++;
    if (n >= 256u) break;
    if ((uint32_t)(mb_dwt_now() - start) > lim) break;
  }
}

void modbus_rtu_init(modbus_rtu_t *mb, UART_HandleTypeDef *huart,
                     uint32_t tx_timeout_ms, uint32_t rx_timeout_ms, uint32_t gap_ms)
{
  if (!mb) return;
  mb_dwt_init_if_needed();
  mb->huart = huart;
  mb->tx_timeout_ms = tx_timeout_ms;
  mb->rx_timeout_ms = rx_timeout_ms;
  mb->gap_ms = gap_ms;
}

int modbus_rtu_txrx(modbus_rtu_t *mb,
                    const uint8_t *tx, uint16_t tx_len,
                    uint8_t *rx, uint16_t rx_cap, uint16_t *out_len)
{
  int rc = -1;
  uint16_t got = 0u;
  uint16_t expected = 0u;
  uint8_t lock_held = 0u;
  uint8_t tx_started = 0u;
  uint32_t isr_last = 0u;

  if (out_len) *out_len = 0u;
  if (!mb || !mb->huart || !mb->huart->Instance || !tx || tx_len < 4u || !rx || rx_cap < 5u || !out_len)
  {
    rc = -1;
    goto out;
  }

  mb_dwt_init_if_needed();
  USART_TypeDef *U = mb->huart->Instance;
  isr_last = U->ISR;

  uint32_t lock_timeout_ms = mb->tx_timeout_ms + mb->rx_timeout_ms + 50u;
  if (lock_timeout_ms < 50u) lock_timeout_ms = 50u;
  rc = mb_lock_wait(lock_timeout_ms);
  if (rc != 0) goto out;
  lock_held = 1u;
  __atomic_store_n(&g_mb_busy, 1u, __ATOMIC_RELEASE);

  /* RTU silent interval before TX (inter-frame gap). */
  if (mb->gap_ms) mb_delay_ms(mb->gap_ms);

  /* Drain stale bytes, clear UART error flags. */
  mb_flush_rx(mb->huart);
  mb_uart_clear_errors(U);

  /* --- TX (register-level) --- */
  const uint32_t tx_start = mb_dwt_now();
  const uint32_t tx_lim = (mb->tx_timeout_ms * 1000u) * g_cyc_per_us;
  mb_rs485_set_tx(1u);
  modbus_diag_tx(tx, tx_len, U->ISR);
  tx_started = 1u;

  for (uint16_t i = 0; i < tx_len; i++)
  {
    while ((U->ISR & MB_TXE_FLAG) == 0u)
    {
      app_watchdog_kick();
      if ((uint32_t)(mb_dwt_now() - tx_start) > tx_lim)
      {
        rc = -2;
        goto out;
      }
    }
    U->TDR = (uint8_t)tx[i];
  }

  while ((U->ISR & USART_ISR_TC) == 0u)
  {
    app_watchdog_kick();
    if ((uint32_t)(mb_dwt_now() - tx_start) > tx_lim)
    {
      rc = -2;
      goto out;
    }
  }

  mb_rs485_set_tx(0u);

#if defined(APP_MB_TURNAROUND_US) && (APP_MB_TURNAROUND_US)
  /* Allow auto-direction RS485 transceivers to switch back to RX before slave response. */
  mb_delay_us((uint32_t)APP_MB_TURNAROUND_US);
#endif

  /* --- RX (register-level) --- */
  const uint32_t rx_start = mb_dwt_now();
  const uint32_t rx_lim = (mb->rx_timeout_ms * 1000u) * g_cyc_per_us;

  while (got < rx_cap)
  {
    app_watchdog_kick();
    if ((uint32_t)(mb_dwt_now() - rx_start) > rx_lim) break;

    isr_last = U->ISR;

    /* Clear and ignore UART errors (noise on RS485). */
#if defined(USART_ISR_ORE) || defined(USART_ISR_FE) || defined(USART_ISR_NE) || defined(USART_ISR_PE)
    if (isr_last & (
#ifdef USART_ISR_ORE
                    USART_ISR_ORE |
#endif
#ifdef USART_ISR_FE
                    USART_ISR_FE |
#endif
#ifdef USART_ISR_NE
                    USART_ISR_NE |
#endif
#ifdef USART_ISR_PE
                    USART_ISR_PE |
#endif
                    0u))
    {
      mb_uart_clear_errors(U);
      if (isr_last & MB_RXNE_FLAG) (void)U->RDR;
      continue;
    }
#endif

    if (isr_last & MB_RXNE_FLAG)
    {
      const uint8_t b = (uint8_t)(U->RDR & 0xFFu);
      rx[got++] = b;

      if (expected == 0u && got >= 2u)
      {
        const uint8_t fc = rx[1];
        if (fc & 0x80u)
        {
          expected = 5u; /* exception frame */
        }
        else if (fc == 0x05u || fc == 0x06u)
        {
          expected = 8u; /* echo */
        }
        else if (fc == 0x0Fu || fc == 0x10u)
        {
          expected = 8u; /* write multiple: fixed length reply */
        }
        else if (fc == 0x01u || fc == 0x02u || fc == 0x03u || fc == 0x04u)
        {
          if (got >= 3u)
          {
            const uint8_t bc = rx[2];
            expected = (uint16_t)(3u + (uint16_t)bc + 2u);
          }
        }
      }

      if (expected > 0u && got >= expected)
        break;
    }
  }

  if (got > 0u) modbus_diag_rx(rx, got, isr_last);

  *out_len = got;
  if (got < 5u) { rc = -3; goto out; }

  const uint16_t crc_calc = mb_crc16(rx, (uint16_t)(got - 2u));
  const uint16_t crc_rx   = (uint16_t)rx[got - 2u] | ((uint16_t)rx[got - 1u] << 8);
  if (crc_calc != crc_rx) { rc = -4; goto out; }

  rc = 0;

out:
  if (lock_held)
  {
    __atomic_store_n(&g_mb_busy, 0u, __ATOMIC_RELEASE);
    mb_unlock();
  }
  if (tx_started) modbus_diag_done(rc, got, isr_last);
  return rc;
}


int modbus_rtu_read_bits(modbus_rtu_t *mb, uint8_t addr, uint8_t fc_01_or_02,
                         uint16_t start, uint16_t qty, uint8_t *out_bits, uint16_t out_bits_cap)
{
  if (!mb || !out_bits || out_bits_cap < qty || qty == 0u || qty > 2000u) return -1;
  if (!(fc_01_or_02 == 0x01u || fc_01_or_02 == 0x02u)) return -1;

  uint8_t tx[8];
  tx[0] = addr;
  tx[1] = fc_01_or_02;
  tx[2] = (uint8_t)(start >> 8);
  tx[3] = (uint8_t)(start & 0xFFu);
  tx[4] = (uint8_t)(qty >> 8);
  tx[5] = (uint8_t)(qty & 0xFFu);
  const uint16_t crc = mb_crc16(tx, 6);
  tx[6] = (uint8_t)(crc & 0xFFu);
  tx[7] = (uint8_t)(crc >> 8);

  uint8_t rxbuf[260];
  uint16_t rx_len = 0;
  int rc = modbus_rtu_txrx(mb, tx, (uint16_t)sizeof(tx), rxbuf, (uint16_t)sizeof(rxbuf), &rx_len);
  if (rc != 0) return rc;

  if (rxbuf[0] != addr) return -10;
  if (rxbuf[1] & 0x80u) return -20 - (int)rxbuf[2];

  const uint8_t bc = rxbuf[2];
  const uint16_t need_bytes = (uint16_t)((qty + 7u) / 8u);
  if (bc != need_bytes) return -11;
  if (rx_len != (uint16_t)(3u + (uint16_t)bc + 2u)) return -12;

  memset(out_bits, 0, out_bits_cap);
  for (uint16_t i = 0; i < qty; i++)
  {
    const uint16_t byte_i = (uint16_t)(i / 8u);
    const uint8_t  bit_i  = (uint8_t)(i % 8u);
    const uint8_t  v      = (uint8_t)((rxbuf[3u + byte_i] >> bit_i) & 0x01u);
    out_bits[i] = v;
  }
  return 0;
}

int modbus_rtu_write_single_coil(modbus_rtu_t *mb, uint8_t addr, uint16_t coil, uint8_t on)
{
  if (!mb) return -1;
  uint8_t tx[8];
  tx[0] = addr;
  tx[1] = 0x05u;
  tx[2] = (uint8_t)(coil >> 8);
  tx[3] = (uint8_t)(coil & 0xFFu);
  tx[4] = on ? 0xFFu : 0x00u;
  tx[5] = 0x00u;
  const uint16_t crc = mb_crc16(tx, 6);
  tx[6] = (uint8_t)(crc & 0xFFu);
  tx[7] = (uint8_t)(crc >> 8);

  uint8_t rxbuf[16];
  uint16_t rx_len = 0;
  int rc = modbus_rtu_txrx(mb, tx, (uint16_t)sizeof(tx), rxbuf, (uint16_t)sizeof(rxbuf), &rx_len);
  if (rc != 0) return rc;
  if (rx_len < 8u) return -3;
  if (memcmp(rxbuf, tx, 8) != 0) return -4;
  return 0;
}

int modbus_rtu_read_holding_u16(modbus_rtu_t *mb, uint8_t addr, uint16_t reg, uint16_t *out_val)
{
  if (!mb || !out_val) return -1;

  uint8_t tx[8];
  tx[0] = addr;
  tx[1] = 0x03u;
  tx[2] = (uint8_t)(reg >> 8);
  tx[3] = (uint8_t)(reg & 0xFFu);
  tx[4] = 0x00u;
  tx[5] = 0x01u;
  const uint16_t crc = mb_crc16(tx, 6);
  tx[6] = (uint8_t)(crc & 0xFFu);
  tx[7] = (uint8_t)(crc >> 8);

  uint8_t rxbuf[16];
  uint16_t rx_len = 0;
  int rc = modbus_rtu_txrx(mb, tx, (uint16_t)sizeof(tx), rxbuf, (uint16_t)sizeof(rxbuf), &rx_len);
  if (rc != 0) return rc;

  if (rxbuf[0] != addr) return -10;
  if (rxbuf[1] & 0x80u) return -20 - (int)rxbuf[2];
  if (rxbuf[1] != 0x03u) return -11;
  if (rxbuf[2] != 2u) return -12;
  if (rx_len != (uint16_t)(3u + 2u + 2u)) return -13;

  *out_val = (uint16_t)(((uint16_t)rxbuf[3] << 8) | rxbuf[4]);
  return 0;
}

int modbus_rtu_read_input_u16(modbus_rtu_t *mb, uint8_t addr, uint16_t reg, uint16_t *out_val)
{
  if (!mb || !out_val) return -1;

  uint8_t tx[8];
  tx[0] = addr;
  tx[1] = 0x04u;
  tx[2] = (uint8_t)(reg >> 8);
  tx[3] = (uint8_t)(reg & 0xFFu);
  tx[4] = 0x00u;
  tx[5] = 0x01u;
  const uint16_t crc = mb_crc16(tx, 6);
  tx[6] = (uint8_t)(crc & 0xFFu);
  tx[7] = (uint8_t)(crc >> 8);

  uint8_t rxbuf[16];
  uint16_t rx_len = 0;
  int rc = modbus_rtu_txrx(mb, tx, (uint16_t)sizeof(tx), rxbuf, (uint16_t)sizeof(rxbuf), &rx_len);
  if (rc != 0) return rc;

  if (rxbuf[0] != addr) return -10;
  if (rxbuf[1] & 0x80u) return -20 - (int)rxbuf[2];
  if (rxbuf[1] != 0x04u) return -11;
  if (rxbuf[2] != 2u) return -12;
  if (rx_len != (uint16_t)(3u + 2u + 2u)) return -13;

  *out_val = (uint16_t)(((uint16_t)rxbuf[3] << 8) | rxbuf[4]);
  return 0;
}

int modbus_rtu_read_holding_buf(modbus_rtu_t *mb, uint8_t addr, uint16_t start_reg, uint16_t qty,
                                uint16_t *out_regs, uint16_t out_cap)
{
  if (!mb || !out_regs || out_cap < qty || qty == 0u || qty > 120u) return -1;

  uint8_t tx[8];
  tx[0] = addr;
  tx[1] = 0x03u;
  tx[2] = (uint8_t)(start_reg >> 8);
  tx[3] = (uint8_t)(start_reg & 0xFFu);
  tx[4] = (uint8_t)(qty >> 8);
  tx[5] = (uint8_t)(qty & 0xFFu);
  const uint16_t crc = mb_crc16(tx, 6);
  tx[6] = (uint8_t)(crc & 0xFFu);
  tx[7] = (uint8_t)(crc >> 8);

  uint8_t rxbuf[260];
  uint16_t rx_len = 0;
  int rc = modbus_rtu_txrx(mb, tx, (uint16_t)sizeof(tx), rxbuf, (uint16_t)sizeof(rxbuf), &rx_len);
  if (rc != 0) return rc;

  if (rxbuf[0] != addr) return -10;
  if (rxbuf[1] & 0x80u) return -20 - (int)rxbuf[2];
  if (rxbuf[1] != 0x03u) return -11;

  const uint8_t bc = rxbuf[2];
  if (bc != (uint8_t)(qty * 2u)) return -12;
  if (rx_len != (uint16_t)(3u + (uint16_t)bc + 2u)) return -13;

  for (uint16_t i = 0; i < qty; i++)
  {
    out_regs[i] = (uint16_t)(((uint16_t)rxbuf[3u + 2u*i] << 8) | rxbuf[3u + 2u*i + 1u]);
  }
  return 0;
}

int modbus_rtu_read_input_buf(modbus_rtu_t *mb, uint8_t addr, uint16_t start_reg, uint16_t qty,
                              uint16_t *out_regs, uint16_t out_cap)
{
  if (!mb || !out_regs || out_cap < qty || qty == 0u || qty > 120u) return -1;

  uint8_t tx[8];
  tx[0] = addr;
  tx[1] = 0x04u;
  tx[2] = (uint8_t)(start_reg >> 8);
  tx[3] = (uint8_t)(start_reg & 0xFFu);
  tx[4] = (uint8_t)(qty >> 8);
  tx[5] = (uint8_t)(qty & 0xFFu);
  const uint16_t crc = mb_crc16(tx, 6);
  tx[6] = (uint8_t)(crc & 0xFFu);
  tx[7] = (uint8_t)(crc >> 8);

  uint8_t rxbuf[260];
  uint16_t rx_len = 0;
  int rc = modbus_rtu_txrx(mb, tx, (uint16_t)sizeof(tx), rxbuf, (uint16_t)sizeof(rxbuf), &rx_len);
  if (rc != 0) return rc;

  if (rxbuf[0] != addr) return -10;
  if (rxbuf[1] & 0x80u) return -20 - (int)rxbuf[2];
  if (rxbuf[1] != 0x04u) return -11;

  const uint8_t bc = rxbuf[2];
  if (bc != (uint8_t)(qty * 2u)) return -12;
  if (rx_len != (uint16_t)(3u + (uint16_t)bc + 2u)) return -13;

  for (uint16_t i = 0; i < qty; i++)
  {
    out_regs[i] = (uint16_t)(((uint16_t)rxbuf[3u + 2u*i] << 8) | rxbuf[3u + 2u*i + 1u]);
  }
  return 0;
}

int modbus_rtu_write_single_reg_u16(modbus_rtu_t *mb, uint8_t addr, uint16_t reg, uint16_t val)
{
  if (!mb) return -1;

  uint8_t tx[8];
  tx[0] = addr;
  tx[1] = 0x06u;
  tx[2] = (uint8_t)(reg >> 8);
  tx[3] = (uint8_t)(reg & 0xFFu);
  tx[4] = (uint8_t)(val >> 8);
  tx[5] = (uint8_t)(val & 0xFFu);
  const uint16_t crc = mb_crc16(tx, 6);
  tx[6] = (uint8_t)(crc & 0xFFu);
  tx[7] = (uint8_t)(crc >> 8);

  uint8_t rxbuf[16];
  uint16_t rx_len = 0;
  int rc = modbus_rtu_txrx(mb, tx, (uint16_t)sizeof(tx), rxbuf, (uint16_t)sizeof(rxbuf), &rx_len);
  if (rc != 0) return rc;
  if (rx_len < 8u) return -3;
  if (memcmp(rxbuf, tx, 8) != 0) return -4;
  return 0;
}
