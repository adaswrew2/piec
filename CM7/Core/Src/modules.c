#include "modules.h"
#include "app_config.h"
#include "main.h"               /* HAL + global handles */
#include "lwip.h"               /* MX_LWIP_Process() */
#include <string.h>             /* memset */

#include "modbus_rtu.h"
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
#define APP_IWDG_ENABLE 0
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

  relay8_di8_modbus_t io1;
  relay8_di8_modbus_t io2;

#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
  int16_t  t3_temp10[3];
  uint8_t  t3_valid[3];
  int      t3_last_rc[3];
  uint32_t t3_last_ok_ms[3];
  uint32_t t3_next_poll_ms;
#endif

  

#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
  int16_t  th_temp10[2];
  uint16_t th_hum10[2];
  uint8_t  th_valid[2];
  int      th_last_rc[2];
  uint32_t th_next_poll_ms;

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
int16_t  temp10;
  uint8_t  temp_valid;

  uint16_t rel16; /* bit0=R1 ... bit15=R16 */
  uint16_t di16;  /* bit0=DI1 ... bit15=DI16 */
} modules_ctx_t;

static modules_ctx_t g_mod;

// Last Modbus addr seen in TX (only for TH diag)
static volatile uint8_t g_th_mb_last_addr = 0;

static uint8_t th_addr_is_match(uint8_t cfg, uint8_t addr)
{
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

void modbus_diag_tx(const uint8_t *buf, uint16_t len, uint32_t isr)
{
  if (!buf || len == 0)
  {
    g_th_mb_last_addr = 0u;
    return;
  }
  const int idx = th_addr_to_idx(buf[0]);
  if (idx < 0)
  {
    g_th_mb_last_addr = 0u;
    return;
  }
  g_th_mb_last_addr = buf[0];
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
} cwu_prio_ctrl_t;

static cwu_prio_ctrl_t g_cwu = {0};

static inline uint16_t relay_bit_u16(uint8_t relay_1to16)
{
  if (relay_1to16 < 1u || relay_1to16 > 16u) return 0u;
  return (uint16_t)(1u << (relay_1to16 - 1u));
}

static uint16_t cwu_pump_bit(void)
{
  return relay_bit_u16((uint8_t)APP_RELAY_POMPA_CWU);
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
  m |= relay_bit_u16((uint8_t)APP_RELAY_POMPA_PSIARNIA_CO);
  m |= relay_bit_u16((uint8_t)APP_RELAY_POMPA_PSIARNIA_PODL);
  return m;
}

static void cwu_shadow_set(uint8_t relay_1to16, uint8_t on)
{
  const uint16_t b = relay_bit_u16(relay_1to16);
  if (b == 0u) return;
  if ((cwu_pumps_mask() & b) == 0u) return;

  if (on) g_cwu.shadow_pumps |= b;
  else    g_cwu.shadow_pumps &= (uint16_t)~b;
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
  const uint16_t b_cwu = cwu_pump_bit();
  if (mask == 0u || b_cwu == 0u) return;

  /* Do not interfere with explicit MANUAL mode. */
  if (modules_boiler_get_mode() == MODULES_BOILER_MODE_MANUAL)
  {
    if (g_cwu.active)
    {
      g_cwu.active = 0u;
      g_cwu.last_change_ms = now_ms;
    }
    return;
  }

  /* If boiler is in alarm (esp. OVERHEAT), do not restrict pumps. */
  if (modules_boiler_get_alarm() != MODULES_BOILER_ALARM_NONE)
  {
    if (g_cwu.active)
    {
      g_cwu.active = 0u;
      g_cwu.last_change_ms = now_ms;
    }
    return;
  }

  /* Keep shadow in sync with current states when not overriding. */
  if (!g_cwu.active)
  {
    g_cwu.shadow_pumps = (uint16_t)((g_cwu.shadow_pumps & (uint16_t)~mask) | (g_mod.rel16 & mask));
  }

  /* Read temperatures (0.1Â°C) */
  const uint8_t tb_ok = g_mod.temp_valid;
  const int16_t tb10 = g_mod.temp10;

  int16_t tcwu10 = 0;
  const uint8_t tcwu_ok = (modules_get_ds18_temp10((uint8_t)APP_DS18_CH_CWU, &tcwu10) == 0) ? 1u : 0u;

  if (!tb_ok || !tcwu_ok)
  {
    /* Missing sensors -> disable priority */
    if (g_cwu.active)
    {
      g_cwu.active = 0u;
      g_cwu.last_change_ms = now_ms;
    }
  }
  else
  {
    const int16_t diff10 = (int16_t)(tb10 - tcwu10);

    if (!g_cwu.active)
    {
      if (diff10 > (int16_t)APP_CWU_PRIO_DELTA_ON10)
      {
        if ((uint32_t)(now_ms - g_cwu.last_change_ms) >= (uint32_t)APP_CWU_PRIO_MIN_OFF_MS)
        {
          g_cwu.active = 1u;
          g_cwu.last_change_ms = now_ms;
        }
      }
    }
    else
    {
      /* Requirement: off when T_piec falls below/equal T_CWU (DELTA_OFF default 0) */
      if (diff10 <= (int16_t)APP_CWU_PRIO_DELTA_OFF10)
      {
        if ((uint32_t)(now_ms - g_cwu.last_change_ms) >= (uint32_t)APP_CWU_PRIO_MIN_ON_MS)
        {
          g_cwu.active = 0u;
          g_cwu.last_change_ms = now_ms;
        }
      }
    }
  }

  /* Desired pump states */
  uint16_t desired = (uint16_t)(g_cwu.shadow_pumps & mask);
  if (g_cwu.active)
  {
    desired = b_cwu; /* only CWU pump */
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
static void boiler_apply_outputs(void);
static void boiler_task(uint32_t now_ms);

#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
static int read_temp10_try(uint8_t addr, uint16_t reg, uint16_t *out_raw)
{
  int rc = modbus_rtu_read_holding_u16(&g_mod.mb, addr, reg, out_raw);
  if (rc == 0) return 0;

  if (reg > 0u)
  {
    rc = modbus_rtu_read_holding_u16(&g_mod.mb, addr, (uint16_t)(reg - 1u), out_raw);
    if (rc == 0) return 0;
  }

  rc = modbus_rtu_read_input_u16(&g_mod.mb, addr, reg, out_raw);
  if (rc == 0) return 0;

  if (reg > 0u)
  {
    rc = modbus_rtu_read_input_u16(&g_mod.mb, addr, (uint16_t)(reg - 1u), out_raw);
    if (rc == 0) return 0;
  }

  return rc;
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
  uint32_t parity;
} th_uart_profile_t;

static const th_uart_profile_t g_th_uart_profiles[] = {
  {  9600u, UART_WORDLENGTH_8B, UART_PARITY_NONE },
#if !defined(APP_TH_STRICT_9600N81) || !(APP_TH_STRICT_9600N81)
  {  9600u, UART_WORDLENGTH_9B, UART_PARITY_EVEN },
  {  9600u, UART_WORDLENGTH_9B, UART_PARITY_ODD  },
#if defined(APP_TH_TRY_ALT_BAUDS) && (APP_TH_TRY_ALT_BAUDS)
  {  4800u, UART_WORDLENGTH_8B, UART_PARITY_NONE },
  {  4800u, UART_WORDLENGTH_9B, UART_PARITY_EVEN },
  {  4800u, UART_WORDLENGTH_9B, UART_PARITY_ODD  },
  { 19200u, UART_WORDLENGTH_8B, UART_PARITY_NONE },
  { 19200u, UART_WORDLENGTH_9B, UART_PARITY_EVEN },
  { 19200u, UART_WORDLENGTH_9B, UART_PARITY_ODD  },
  {  2400u, UART_WORDLENGTH_8B, UART_PARITY_NONE },
  {  2400u, UART_WORDLENGTH_9B, UART_PARITY_EVEN },
  {  2400u, UART_WORDLENGTH_9B, UART_PARITY_ODD  },
  { 38400u, UART_WORDLENGTH_8B, UART_PARITY_NONE },
  { 38400u, UART_WORDLENGTH_9B, UART_PARITY_EVEN },
  { 38400u, UART_WORDLENGTH_9B, UART_PARITY_ODD  },
#endif
#endif
};

enum
{
  TH_UART_MODE_DEFAULT = 0u,
  TH_UART_MODE_CNT = (uint8_t)(sizeof(g_th_uart_profiles) / sizeof(g_th_uart_profiles[0]))
};

/* Per-sensor learned UART profile for TH devices. 0xFF = unknown (probe modes). */
static uint8_t g_th_uart_mode[2] = { 0xFFu, 0xFFu };

static int th_uart_apply_mode(uint8_t mode)
{
  if (mode >= TH_UART_MODE_CNT) return -1;

  const th_uart_profile_t *p = &g_th_uart_profiles[mode];

  if ((huart4.Init.BaudRate == p->baud) &&
      (huart4.Init.WordLength == p->word_len) &&
      (huart4.Init.StopBits == UART_STOPBITS_1) &&
      (huart4.Init.Parity == p->parity))
  {
    return 0;
  }

  huart4.Init.BaudRate = p->baud;
  huart4.Init.WordLength = p->word_len;
  huart4.Init.StopBits = UART_STOPBITS_1;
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

static int th_read_buf_fc(uint8_t addr, uint8_t fc, uint16_t start_reg, uint16_t qty, uint16_t *out_regs)
{
  if (fc == 4u) return modbus_rtu_read_input_buf(&g_mod.mb, addr, start_reg, qty, out_regs, qty);
  return modbus_rtu_read_holding_buf(&g_mod.mb, addr, start_reg, qty, out_regs, qty);
}

static int th_read_pair_fc_shift(uint8_t addr, uint8_t fc, int32_t reg_hum, int32_t reg_temp,
                                 uint16_t *out_hum, uint16_t *out_temp)
{
  if (!out_hum || !out_temp) return -1;
  if (reg_hum < 0 || reg_hum > 0xFFFF) return -1;
  if (reg_temp < 0 || reg_temp > 0xFFFF) return -1;

  const uint16_t r_h = (uint16_t)reg_hum;
  const uint16_t r_t = (uint16_t)reg_temp;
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

static int th_read_pair_try_mode(uint8_t addr, uint16_t *out_reg0, uint16_t *out_reg1)
{
  const uint16_t reg_hum  = (uint16_t)APP_TH_REG_HUM;
  const uint16_t reg_temp = (uint16_t)APP_TH_REG_TEMP;
  const uint8_t primary = th_primary_fc();

  int rc = th_read_pair_fc_try(addr, primary, reg_hum, reg_temp, out_reg0, out_reg1);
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
  int rc = -1;
  uint8_t first = TH_UART_MODE_DEFAULT;
  uint8_t learned = 0xFFu;
  if (idx_0to1 < 2u) learned = g_th_uart_mode[idx_0to1];
  if (learned < TH_UART_MODE_CNT) first = learned;

  if ((uint32_t)APP_TH_MB_RX_TIMEOUT_MS > 0u)
  {
    g_mod.mb.rx_timeout_ms = (uint32_t)APP_TH_MB_RX_TIMEOUT_MS;
  }

  for (uint8_t pass = 0u; pass < TH_UART_MODE_CNT; pass++)
  {
    const uint8_t mode = (uint8_t)((first + pass) % TH_UART_MODE_CNT);
    if (th_uart_apply_mode(mode) != 0) continue;

    rc = th_read_pair_try_mode(addr, &r0, &r1);
    if (rc == 0)
    {
      *out_reg0 = r0;
      *out_reg1 = r1;
      if (idx_0to1 < 2u) g_th_uart_mode[idx_0to1] = mode;
      g_mod.mb.rx_timeout_ms = saved_rx_to;
      (void)th_uart_apply_mode(TH_UART_MODE_DEFAULT);
      return 0;
    }
  }

  g_mod.mb.rx_timeout_ms = saved_rx_to;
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
  memset(&g_mod, 0, sizeof(g_mod));

  g_reset_flags = read_reset_flags_once();
  __HAL_RCC_CLEAR_RESET_FLAGS();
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
  }
#endif

#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
  for (uint32_t i = 0; i < 2u; i++)
  {
    g_mod.th_last_rc[i] = -3;
    g_mod.th_valid[i] = 0u;
    g_mod.th_last_fmt[i] = 0xFFu;
  }
#endif

#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
  ds18b20_rs485_init(&g_mod.ds18, &g_mod.mb, (uint8_t)APP_DS18_ADDR,
                     (uint8_t)APP_DS18_MAIN_CH, (uint32_t)APP_DS18_POLL_MS);
  ds18b20_rs485_request(&g_mod.ds18); /* make first value appear sooner */
#endif

#if defined(APP_IO2_ENABLE) && (APP_IO2_ENABLE)
  relay8_di8_init(&g_mod.io1, &g_mod.mb, (uint8_t)APP_IO1_ADDR,
                  (uint16_t)APP_IO_COIL_BASE, (uint16_t)APP_IO_DI_BASE, (uint32_t)APP_IO_POLL_MS);
  relay8_di8_init(&g_mod.io2, &g_mod.mb, (uint8_t)APP_IO2_ADDR,
                  (uint16_t)APP_IO_COIL_BASE, (uint16_t)APP_IO_DI_BASE, (uint32_t)APP_IO_POLL_MS);
#endif

  /* Boiler control: defaults + safe OFF outputs on boot */
  modules_boiler_init(0u);

  /* Start watchdog after init (will reset if main loop stalls) */
  iwdg1_start_once();
  iwdg1_kick();

}

void modules_task(uint32_t now_ms)
{
  /* Watchdog: if we ever stall, IWDG will reset the MCU */
  iwdg1_kick();
#if defined(APP_IO2_ENABLE) && (APP_IO2_ENABLE)
  /* IO modules (relay + DI) */
  relay8_di8_task(&g_mod.io1, now_ms);
  relay8_di8_task(&g_mod.io2, now_ms);

  const uint16_t r1 = (uint16_t)relay8_di8_get_relays(&g_mod.io1) & 0x00FFu;
  const uint16_t r2 = (uint16_t)relay8_di8_get_relays(&g_mod.io2) & 0x00FFu;
  const uint16_t d1 = (uint16_t)relay8_di8_get_inputs(&g_mod.io1) & 0x00FFu;
  const uint16_t d2 = (uint16_t)relay8_di8_get_inputs(&g_mod.io2) & 0x00FFu;

  g_mod.rel16 = (uint16_t)(r1 | (uint16_t)(r2 << 8));
  g_mod.di16  = (uint16_t)(d1 | (uint16_t)(d2 << 8));
#endif

#if defined(APP_T3_ENABLE) && (APP_T3_ENABLE)
  /* Temperature modules (Modbus) */
  if ((int32_t)(now_ms - g_mod.t3_next_poll_ms) >= 0)
  {
    g_mod.t3_next_poll_ms = now_ms + (uint32_t)APP_T3_POLL_MS;

    const uint8_t addrs[3] = { (uint8_t)APP_T3_ADDR1, (uint8_t)APP_T3_ADDR2, (uint8_t)APP_T3_ADDR3 };
    const uint32_t tries = (uint32_t)APP_T3_RETRY_COUNT + 1u;

    for (uint8_t i = 0; i < 3u; i++)
    {
      uint16_t raw = 0;
      int rc = -3;
      for (uint32_t t = 0u; t < tries; t++)
      {
        rc = read_temp10_try(addrs[i], (uint16_t)APP_T_TEMP10_REG, &raw);
        if (rc == 0) break;
        app_watchdog_kick();
      }

      if (rc == 0)
      {
        const int16_t t10 = (int16_t)raw; /* temperature * 10 */
        /* sanity window: -50.0..200.0Â°C */
        if (t10 >= -500 && t10 <= 2000)
        {
          g_mod.t3_temp10[i] = t10;
          g_mod.t3_valid[i]  = 1u;
          g_mod.t3_last_rc[i] = 0;
          g_mod.t3_last_ok_ms[i] = now_ms;
        }
        else
        {
          g_mod.t3_last_rc[i] = -30;
        }
      }
      else
      {
        g_mod.t3_last_rc[i] = rc;
      }

      if (g_mod.t3_last_rc[i] != 0)
      {
        const uint32_t stale_ms = (uint32_t)APP_T3_STALE_MS;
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
    }
  }
#endif

#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
  /* Temperature+Humidity (TH) sensors:
     - two Modbus RTU devices configured in app_config.h
     - configurable register/function fallback + robust decode */
  if ((int32_t)(now_ms - g_mod.th_next_poll_ms) >= 0)
  {
    const uint8_t addrs[2] = { (uint8_t)APP_TH_ADDR1, (uint8_t)APP_TH_ADDR2 };

    for (uint8_t i = 0u; i < 2u; i++)
    {
      uint16_t raw0 = 0u;
      uint16_t raw1 = 0u;
      int rc = -3;
      const uint32_t tries = (uint32_t)APP_TH_RETRY_COUNT + 1u;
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
          if (rc == 0) break;
          app_watchdog_kick();
        }
        if (rc == 0) break;
      }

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

      if (g_mod.th_last_rc[i] != 0)
      {
        const uint32_t stale_ms = (uint32_t)APP_TH_STALE_MS;
        if ((stale_ms > 0u) &&
            (g_mod.th_last_ok_ms[i] != 0u) &&
            ((uint32_t)(now_ms - g_mod.th_last_ok_ms[i]) <= stale_ms))
        {
          g_mod.th_valid[i] = 1u;
        }
        else
        {
          g_mod.th_valid[i] = 0u;
        }
      }
    }

    g_mod.th_next_poll_ms = now_ms + (uint32_t)APP_TH_POLL_MS;
  }
#endif

#if defined(APP_DS18_ENABLE) && (APP_DS18_ENABLE)
  /* Optional DS18B20 RS485 module (if enabled) */
  ds18b20_rs485_task(&g_mod.ds18, now_ms);

  int16_t t10 = 0;
  if (ds18b20_rs485_get_temp10(&g_mod.ds18, (uint8_t)APP_DS18_MAIN_CH, &t10) == 0)
  {
    g_mod.temp10 = t10;
    g_mod.temp_valid = 1u;
  }
  else
  {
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
  /* Boiler control (runs independent of RPi) */
  boiler_task(now_ms);

  /* CWU priority (pump-only override) */
  cwu_prio_task(now_ms);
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

  relay8_di8_modbus_t *dev = (relay_1to16 <= 8u) ? &g_mod.io1 : &g_mod.io2;
  const uint8_t ch = (relay_1to16 <= 8u) ? relay_1to16 : (uint8_t)(relay_1to16 - 8u);

  const int rc = set_relay_one(dev, ch, (uint8_t)(on ? 1u : 0u));
  if (rc == 0)
  {
    const uint16_t bit = (uint16_t)(1u << (relay_1to16 - 1u));
    if (on) g_mod.rel16 |= bit;
    else    g_mod.rel16 &= (uint16_t)~bit;

#if APP_CWU_PRIO_ENABLE
    /* Track desired pump states from external commands (RPi/UI).
       Internal override (CWU priority) must not overwrite this shadow. */
    if (!g_cwu_internal_write)
    {
      cwu_shadow_set(relay_1to16, (uint8_t)(on ? 1u : 0u));
    }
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


int modules_modbus_read_u16(uint8_t addr, uint8_t fc, uint16_t reg, uint16_t *out_u16)
{
  if (!out_u16) return -1;
  if (!(fc == 3u || fc == 4u)) return -1;

  if (fc == 3u)
    return modbus_rtu_read_holding_u16(&g_mod.mb, addr, reg, out_u16);
  else
    return modbus_rtu_read_input_u16(&g_mod.mb, addr, reg, out_u16);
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
} boiler_alarm_t;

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
  int16_t  flame_abs10;      /* spaliny >= 60.0Â°C */
  int16_t  flame_rise10;     /* rise >= 15.0Â°C */
  int16_t  burnout_spaliny10;/* spaliny < 50.0Â°C */

  /* AFTERBURNER (korekta spalania w HOLD) */
  uint8_t  ab_enable;            /* 0/1 */
  int16_t  ab_diff10;       /* (TUNEL_PRZOD - TUNEL_SRODEK) >= ab_diff10 -> impuls */
  uint32_t ab_min_pause_ms;  /* minimalny odstÄ™p miÄ™dzy STARTAMI podajnika */
  uint32_t ab_on_ms;         /* dĹ‚ugoĹ›Ä‡ impulsu podajnika */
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
  uint8_t out_zapalarka;
  uint8_t out_fan_pct;

  /* Afterburner runtime */
  uint32_t ab_until_ms;
  uint32_t last_pod_start_ms;
  uint8_t  out_pod_prev;

  uint8_t  ab_active;
  /* Last applied outputs (avoid redundant Modbus writes) */
  uint8_t last_podajnik;
  uint8_t last_zapalarka;
  uint8_t last_fan_on;
} boiler_ctrl_t;

static boiler_cfg_t  g_bcfg;
static boiler_ctrl_t g_b;

static void boiler_cfg_defaults(void)
{
  g_bcfg.sp_target10 = 600; /* 60.0Â°C */
  g_bcfg.sp_max10    = 900; /* 90.0Â°C */

  g_bcfg.hyst_low10  = 20;  /* -2.0Â°C */
  g_bcfg.hyst_high10 = 10;  /* +1.0Â°C */

  g_bcfg.purge_fan_pct   = 40;
  g_bcfg.ign_fan_pct     = 55;
  g_bcfg.burnout_fan_pct = 60;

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
  g_bcfg.flame_abs10       = 600; /* 60.0Â°C */
  g_bcfg.flame_rise10      = 150; /* 15.0Â°C */
  g_bcfg.burnout_spaliny10 = 500; /* 50.0Â°C */

  /* Afterburner defaults (bezpieczne, ale moĹĽesz zmieniÄ‡ w runtime przez komendy) */
  g_bcfg.ab_enable = 1;
  g_bcfg.ab_diff10 = 100;        /* 10.0Â°C */
  g_bcfg.ab_min_pause_ms = 20000; /* 20 s */
  g_bcfg.ab_on_ms = 5000;         /* 5 s */
}


static void boiler_outputs_off(void)
{
  g_b.out_podajnik  = 0u;
  g_b.out_zapalarka = 0u;
  g_b.out_fan_pct   = 0u;
  g_b.ab_until_ms   = 0u;
}

static void boiler_set_state(boiler_state_t st, uint32_t now_ms)
{
  g_b.st = st;
  g_b.st_t0_ms = now_ms;
  g_b.st_deadline_ms = 0u;

  /* reset afterburner */
  g_b.ab_until_ms = 0u;

  /* reset pulser */
  g_b.pulse_on = 0u;
  g_b.pulse_next_ms = 0u;
  g_b.pulse_on_ms = 0u;
  g_b.pulse_off_ms = 0u;

  /* reset trend */
  g_b.trend_t0_ms = now_ms;
  g_b.trend_t0_temp10 = 0;
}

void modules_boiler_init(uint32_t now_ms)
{
  /* Defaults + safe OFF on boot */
  boiler_cfg_defaults();
  memset(&g_b, 0, sizeof(g_b));

  g_b.mode = BOILER_MODE_OFF;
  g_b.alarm = BOILER_ALARM_NONE;
  g_b.alarm_latched = 0u;

  /* Force a first Modbus write to switch outputs OFF */
  g_b.last_podajnik  = 0xFFu;
  g_b.last_zapalarka = 0xFFu;
  g_b.last_fan_on    = 0xFFu;

  boiler_outputs_off();
  boiler_set_state(BOILER_ST_OFF, now_ms);

  boiler_apply_outputs();
}


static void boiler_pulser_cfg(uint32_t now_ms, uint32_t on_ms, uint32_t off_ms)
{
  g_b.pulse_on_ms  = on_ms;
  g_b.pulse_off_ms = off_ms;

  if (on_ms == 0u)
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

static void boiler_apply_outputs(void)
{
  /* Podajnik */
  if (g_b.out_podajnik != g_b.last_podajnik)
  {
    (void)modules_set_relay16((uint8_t)APP_RELAY_PODAJNIK, g_b.out_podajnik);
    g_b.last_podajnik = g_b.out_podajnik;
  }

  /* Zapalarka */
  if (g_b.out_zapalarka != g_b.last_zapalarka)
  {
    (void)modules_set_relay16((uint8_t)APP_RELAY_ZAPALARKA, g_b.out_zapalarka);
    g_b.last_zapalarka = g_b.out_zapalarka;
  }

  /* Wentylator: domyĹ›lnie jako ON/OFF (brak prawdziwego PWM w tym projekcie). */
  const uint8_t fan_on = (g_b.out_fan_pct > 0u) ? 1u : 0u;
  if (fan_on != g_b.last_fan_on)
  {
    (void)modules_set_relay16((uint8_t)APP_RELAY_WENTYLATOR, fan_on);
    g_b.last_fan_on = fan_on;
  }
}

static void boiler_alarm(boiler_alarm_t a, uint32_t now_ms)
{
  g_b.alarm = a;
  g_b.alarm_latched = 1u;
  boiler_outputs_off();
  boiler_set_state(BOILER_ST_ALARM, now_ms);
}

/* Public (RPi/UI) API â€“ declared here (we will wire protocol in netcmd.c next). */
uint8_t  modules_boiler_get_mode(void)      { return (uint8_t)g_b.mode; }
uint8_t  modules_boiler_get_state(void)     { return (uint8_t)g_b.st; }
uint8_t  modules_boiler_get_alarm(void)     { return (uint8_t)g_b.alarm; }
uint8_t  modules_boiler_get_alarm_latched(void) { return (uint8_t)g_b.alarm_latched; }
int16_t  modules_boiler_get_target10(void)  { return g_bcfg.sp_target10; }
int16_t  modules_boiler_get_max10(void)     { return g_bcfg.sp_max10; }
uint8_t  modules_boiler_get_fan_pct(void)   { return g_b.out_fan_pct; }

uint8_t  modules_cwu_prio_get_active(void)
{
#if APP_CWU_PRIO_ENABLE
  return (uint8_t)(g_cwu.active ? 1u : 0u);
#else
  return 0u;
#endif
}

int modules_boiler_set_target10(int16_t target10)
{
  /* sanity: 0..95Â°C */
  if (target10 < 0 || target10 > 950) return -1;
  g_bcfg.sp_target10 = target10;
  return 0;
}

int modules_boiler_set_max10(int16_t max10)
{
  /* sanity: 30..110Â°C */
  if (max10 < 300 || max10 > 1100) return -1;
  g_bcfg.sp_max10 = max10;
  return 0;
}

int modules_boiler_ab_set(uint8_t en, int16_t diff10, uint32_t min_pause_ms, uint32_t on_ms)
{
  /* diff10: 0..80.0Â°C (0..800) */
  if (diff10 < 0 || diff10 > 800) return -1;
  /* min_pause_ms: 0..10 min */
  if (min_pause_ms > 600000u) return -1;
  /* on_ms: 0..60 s */
  if (on_ms > 60000u) return -1;

  g_bcfg.ab_enable = (en ? 1u : 0u);
  g_bcfg.ab_diff10 = diff10;
  g_bcfg.ab_min_pause_ms = min_pause_ms;
  g_bcfg.ab_on_ms = on_ms;
  return 0;
}

void modules_boiler_ab_get(uint8_t* en, int16_t* diff10, uint32_t* min_pause_ms, uint32_t* on_ms)
{
  if (en) *en = g_bcfg.ab_enable;
  if (diff10) *diff10 = g_bcfg.ab_diff10;
  if (min_pause_ms) *min_pause_ms = g_bcfg.ab_min_pause_ms;
  if (on_ms) *on_ms = g_bcfg.ab_on_ms;
}

uint8_t modules_boiler_ab_get_active(void)
{
  return (uint8_t)(g_b.ab_active ? 1u : 0u);
}

void modules_boiler_alarm_reset(uint32_t now_ms)
{
  (void)now_ms;
  g_b.alarm = BOILER_ALARM_NONE;
  g_b.alarm_latched = 0u;
  if (g_b.mode == BOILER_MODE_OFF)
  {
    boiler_outputs_off();
  }
}

void modules_boiler_set_mode(uint8_t mode_u8, uint32_t now_ms)
{
  boiler_mode_t mode = (boiler_mode_t)mode_u8;
  if (!(mode == BOILER_MODE_OFF || mode == BOILER_MODE_AUTO || mode == BOILER_MODE_MANUAL))
    return;

  /* On any mode switch â€“ hard-stop critical outputs first (requirement). */
  boiler_outputs_off();
  boiler_apply_outputs();

  g_b.mode = mode;

  if (mode == BOILER_MODE_OFF)
  {
    boiler_set_state(BOILER_ST_OFF, now_ms);
  }
  else if (mode == BOILER_MODE_MANUAL)
  {
    /* user controls relays directly; controller stays idle */
    boiler_set_state(BOILER_ST_OFF, now_ms);
  }
  else /* AUTO */
  {
    /* do not auto-start; require explicit START */
    boiler_set_state(BOILER_ST_OFF, now_ms);
  }
}

void modules_boiler_start(uint32_t now_ms)
{
  g_b.mode = BOILER_MODE_AUTO;
  g_b.alarm = BOILER_ALARM_NONE;
  g_b.alarm_latched = 0u;
  g_b.retry_count = 0u;

  boiler_set_state(BOILER_ST_IGN_PURGE, now_ms);
}

void modules_boiler_stop(uint32_t now_ms)
{
  if (g_b.mode != BOILER_MODE_AUTO) return;
  boiler_set_state(BOILER_ST_BURNOUT, now_ms);
}

static void boiler_init_once(void)
{
  static uint8_t inited = 0u;
  if (inited) return;
  inited = 1u;
  boiler_cfg_defaults();
  memset(&g_b, 0, sizeof(g_b));
  g_b.mode = BOILER_MODE_OFF;
  g_b.st = BOILER_ST_OFF;
  g_b.alarm = BOILER_ALARM_NONE;
  boiler_outputs_off();
}

static void boiler_task(uint32_t now_ms)
{
  boiler_init_once();

  /* In MANUAL or OFF: controller does not drive outputs. */
  if (g_b.mode != BOILER_MODE_AUTO)
  {
    return;
  }

  /* Read inputs */
  const uint8_t temp_ok = g_mod.temp_valid;
  const int16_t temp10  = g_mod.temp10;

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
    /* temp invalid -> stop fuel + ign, short purge, then alarm */
    g_b.out_podajnik = 0u;
    g_b.out_zapalarka = 0u;
    g_b.out_fan_pct = 80u;
    boiler_apply_outputs();

    if (g_b.st != BOILER_ST_ALARM)
    {
      boiler_alarm(BOILER_ALARM_TEMP_INVALID, now_ms);
      g_b.st_deadline_ms = now_ms + 20000u; /* 20s purge */
    }
    else
    {
      if (g_b.st_deadline_ms && (int32_t)(now_ms - g_b.st_deadline_ms) >= 0)
      {
        boiler_outputs_off();
        boiler_apply_outputs();
        boiler_set_state(BOILER_ST_OFF, now_ms);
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
    if (g_b.alarm != BOILER_ALARM_OVERHEAT)
    {
      g_b.alarm = BOILER_ALARM_OVERHEAT;
      g_b.alarm_latched = 1u;
      boiler_set_state(BOILER_ST_BURNOUT, now_ms);
      g_b.st_deadline_ms = now_ms + g_bcfg.overheat_burn_ms;
    }
    else
    {
      /* Extend deadline while still overheating. */
      const uint32_t until2 = now_ms + g_bcfg.overheat_burn_ms;
      if ((int32_t)(until2 - g_b.st_deadline_ms) > 0)
        g_b.st_deadline_ms = until2;
    }
  }

  if (g_b.alarm == BOILER_ALARM_OVERHEAT)
  {
    const uint8_t in_window = (g_b.st_deadline_ms != 0u) && ((int32_t)(now_ms - g_b.st_deadline_ms) < 0);
    if ((temp10 >= g_bcfg.sp_max10) || in_window)
    {
      g_b.out_podajnik = 0u;
      g_b.out_zapalarka = 0u;
      g_b.out_fan_pct = 0u;
      boiler_apply_outputs();
      return;
    }
  }


  /* Afterburner is only valid in HOLD; cancel it in other states */
  if (g_b.st != BOILER_ST_HOLD) { g_b.ab_until_ms = 0u; g_b.ab_active = 0u; }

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

        boiler_set_state(BOILER_ST_IGNITION, now_ms);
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
      if (spal_ok && g_b.spaliny_valid0)
      {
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
        g_b.out_zapalarka = 0u;
        boiler_set_state(BOILER_ST_WARMUP, now_ms);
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
          boiler_set_state(BOILER_ST_RETRY_PURGE, now_ms);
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
        boiler_set_state(BOILER_ST_IGNITION, now_ms);
        boiler_pulser_cfg(now_ms, g_bcfg.ign_feed_on_ms, g_bcfg.ign_feed_off_ms);
      }
      break;
    }

    case BOILER_ST_WARMUP:
    {
      /* power step by error */
      const int16_t e10 = (int16_t)(g_bcfg.sp_target10 - temp10);

      uint32_t on_ms = 0, off_ms = 0;
      uint8_t fan = 0;

      if (e10 >= 100)      { on_ms = g_bcfg.hi_on_ms;  off_ms = g_bcfg.hi_off_ms;  fan = g_bcfg.hi_fan_pct; }
      else if (e10 >= 40)  { on_ms = g_bcfg.mid_on_ms; off_ms = g_bcfg.mid_off_ms; fan = g_bcfg.mid_fan_pct; }
      else if (e10 >= 10)  { on_ms = g_bcfg.lo_on_ms;  off_ms = g_bcfg.lo_off_ms;  fan = g_bcfg.lo_fan_pct; }
      else
      {
        /* reached target band -> hold */
        boiler_set_state(BOILER_ST_HOLD, now_ms);
        boiler_pulser_cfg(now_ms, g_bcfg.hold_on_ms, g_bcfg.hold_off_ms);
        break;
      }

      /* (re)configure pulser if different */
      if (g_b.pulse_on_ms != on_ms || g_b.pulse_off_ms != off_ms)
        boiler_pulser_cfg(now_ms, on_ms, off_ms);

      g_b.out_fan_pct = fan;
      g_b.out_zapalarka = 0u;
      g_b.out_podajnik = boiler_pulser_run(now_ms);
      break;
    }

    case BOILER_ST_HOLD:
    {
      /* hysteresis */
      const int16_t low10  = (int16_t)(g_bcfg.sp_target10 - g_bcfg.hyst_low10);
      const int16_t high10 = (int16_t)(g_bcfg.sp_target10 + g_bcfg.hyst_high10);

      if (temp10 <= low10)
      {
        boiler_set_state(BOILER_ST_WARMUP, now_ms);
        break;
      }

      g_b.out_zapalarka = 0u;

      if (temp10 >= high10)
      {
        /* above band: stop feeding, keep low fan */
        g_b.out_podajnik = 0u;
        g_b.out_fan_pct = (g_bcfg.hold_fan_pct > 10u) ? g_bcfg.hold_fan_pct : 10u;
      }
      else
      {
        /* within band: small cyclic feed */
        if (g_b.pulse_on_ms != g_bcfg.hold_on_ms || g_b.pulse_off_ms != g_bcfg.hold_off_ms)
          boiler_pulser_cfg(now_ms, g_bcfg.hold_on_ms, g_bcfg.hold_off_ms);

        uint8_t pod = boiler_pulser_run(now_ms);

        if (g_bcfg.ab_enable == 0u) { g_b.ab_until_ms = 0u; g_b.ab_active = 0u; }

        if (g_bcfg.ab_enable != 0u)
        {
          /* Continue current afterburner pulse */
          if (g_b.ab_until_ms != 0u && (int32_t)(now_ms - g_b.ab_until_ms) < 0)
          {
            pod = 1u;
            g_b.ab_active = 1u;
          }
          else
          {
            g_b.ab_until_ms = 0u;
            g_b.ab_active = 0u;

            /* Start only when pulser is OFF */
            if (pod == 0u)
            {
              int16_t t_przod10 = 0, t_srodek10 = 0;
              const uint8_t ok_przod = modules_get_t3_temp10(2, &t_przod10);
              const uint8_t ok_srodek = modules_get_t3_temp10(3, &t_srodek10);

              if (ok_przod && ok_srodek)
              {
                const int16_t dt10 = (int16_t)(t_przod10 - t_srodek10);
                if (dt10 >= g_bcfg.ab_diff10)
                {
                  const uint32_t since_ms = (uint32_t)(now_ms - g_b.last_pod_start_ms);
                  if (since_ms >= g_bcfg.ab_min_pause_ms)
                  {
                    g_b.ab_until_ms = now_ms + g_bcfg.ab_on_ms;
                        g_b.ab_active = 1u;
                    pod = 1u;
                  }
                }
              }
            }
          }
        }

        g_b.out_podajnik = pod;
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
        boiler_apply_outputs();
        boiler_set_state(BOILER_ST_OFF, now_ms);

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


  /* Track podajnik START times (for afterburner min-pause) */
  if (g_b.out_podajnik != 0u && g_b.out_pod_prev == 0u)
  {
    g_b.last_pod_start_ms = now_ms;
  }
  g_b.out_pod_prev = g_b.out_podajnik;

  boiler_apply_outputs();
}
