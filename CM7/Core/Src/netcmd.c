#include "netcmd.h"

#include <string.h>
#include <strings.h>  /* strncasecmp */
#include <stdio.h>
#include <stdarg.h>

#include "lwip/tcp.h"
#include "lwip/pbuf.h"
#include "lwip/err.h"
#include "lwip/sys.h"   /* sys_now() */

#include "app_config.h"
#include "modules.h"
#include "app_diag.h"
#include "main.h"


/* -------------------------------------------------------------------------
 * AFTERBURNER (user-defined feature)
 *
 * TCP commands (port 5000):
 *   AB <en> [diff_C] [min_pause_s] [on_s]
 *     en: 0/1
 *     diff_C: required (tunel_przod - tunel_srodek) in °C
 *     min_pause_s: minimum time between feeder activations [s]
 *     on_s: feeder ON time [s]
 *
 * Convenience keys (work with "KEY=VALUE" or "KEY VALUE"):
 *   ABEN       0/1
 *   ABDIFF10   diff in 0.1°C (e.g. 100 = 10.0°C)
 *   ABMIN_MS   minimum pause in ms
 *   ABON_MS    feeder ON time in ms
 *
 * Status (GET/GETS):
 *   ABEN, ABDIFF10, ABMIN_MS, ABON_MS, ABACT
 *
 * Note:
 * - We keep prototypes here so netcmd.c compiles even if modules.h is not updated.
 */
void modules_boiler_ab_set(uint8_t en, int16_t diff10, uint32_t min_pause_ms, uint32_t on_ms);
void modules_boiler_ab_get(uint8_t *en, int16_t *diff10, uint32_t *min_pause_ms, uint32_t *on_ms);
uint8_t modules_boiler_ab_get_active(void);

/*
 * Line-based TCP protocol (one request line -> one response -> close).
 *
 * Requests (send with trailing \n):
 *   GET
 *   SET R3 1
 *   R3=1
 *
 * Response (plain text, multi-line):
 *   TEMP=24.6
 *   TEMPV=1
 *   D1=24.6
 *   D2=...
 *   R1=0
 *   ...
 *   DI16=1
 */

#ifndef NETCMD_OUT_MAX
/* IMPORTANT: raw lwIP callbacks typically run on the tcpip thread.
 * Avoid allocating large buffers on that thread's stack.
 */
#define NETCMD_OUT_MAX  2048u
#endif
#ifndef NETCMD_CONN_MAX
#define NETCMD_CONN_MAX 8u
#endif

#define NETCMD_RX_MAX          128u
#define NETCMD_IDLE_TIMEOUT_MS 800u

typedef struct {
  struct tcp_pcb *pcb;
  uint8_t in_use;
  uint8_t close_pending;
  uint8_t rx_done;
  uint32_t last_ms;
  size_t rx_len;
  char rx[NETCMD_RX_MAX];
	char tx[NETCMD_OUT_MAX];

	/* TX retry state (na ERR_MEM nie zamykamy połączenia bez odpowiedzi) */
	size_t tx_len;
	size_t tx_off;
	uint8_t tx_pending;
} netcmd_conn_t;

static struct tcp_pcb *g_listen = NULL;
static netcmd_conn_t g_conns[NETCMD_CONN_MAX];



static unsigned netcmd_conn_active_count(void)
{
  unsigned n = 0u;
  for (unsigned i = 0u; i < (unsigned)NETCMD_CONN_MAX; i++)
  {
    if (g_conns[i].in_use) n++;
  }
  return n;
}

static void reset_flags_to_str(uint32_t f, char *buf, size_t cap)
{
  if (!buf || cap == 0u) return;
  buf[0] = 0;

  #define APPEND_NAME(_s) do {     const char *s = (_s);     if (!s) break;     size_t used = strlen(buf);     if (used >= (cap - 1u)) break;     if (used > 0u) {       buf[used++] = ',';       if (used < cap) buf[used] = 0;       else { buf[cap - 1u] = 0; break; }     }     strncat(buf, s, cap - 1u - used);   } while (0)

  if (f & (1u<<0)) APPEND_NAME("BOR");
  if (f & (1u<<1)) APPEND_NAME("PIN");
  if (f & (1u<<2)) APPEND_NAME("POR");
  if (f & (1u<<3)) APPEND_NAME("SFT");
  if (f & (1u<<4)) APPEND_NAME("IWDG1");
  if (f & (1u<<5)) APPEND_NAME("WWDG1");
  if (f & (1u<<6)) APPEND_NAME("LPWR1");
  if (f & (1u<<7)) APPEND_NAME("LPWR2");
  if (f & (1u<<8)) APPEND_NAME("IWDG2");
  if (f & (1u<<9)) APPEND_NAME("WWDG2");

  #undef APPEND_NAME
}

static netcmd_conn_t *conn_alloc(void);
static void conn_try_close(netcmd_conn_t *c);
static void conn_release(netcmd_conn_t *c);

static netcmd_conn_t *conn_alloc(void)
{
  for (unsigned i = 0; i < NETCMD_CONN_MAX; i++)
  {
    if (!g_conns[i].in_use)
    {
      memset(&g_conns[i], 0, sizeof(g_conns[i]));
      g_conns[i].in_use = 1u;
      g_conns[i].last_ms = sys_now();
      return &g_conns[i];
    }
  }
  return NULL;
}

static void conn_release(netcmd_conn_t *c)
{
  if (!c) return;
  memset(c, 0, sizeof(*c));
}

static void conn_mark_close(netcmd_conn_t *c)
{
  if (!c) return;
  if (!c->close_pending)
  {
    c->close_pending = 1u;
    c->last_ms = sys_now(); /* mark time of close request */
  }
}

static void conn_try_close(netcmd_conn_t *c)
{
  if (!c || !c->pcb) { conn_release(c); return; }

  /* Jeśli TX jeszcze nie został w pełni zbuforowany/wysłany, nie zamykaj. */
  if (c->tx_pending)
    return;

  /* If there is still data queued for sending, wait for tcp_sent(). */
  if (tcp_sndqueuelen(c->pcb) != 0)
    return;

  err_t e = tcp_close(c->pcb);
  if (e == ERR_OK)
  {
    c->pcb = NULL;
    conn_release(c);
    return;
  }
  if (e == ERR_MEM)
  {
    /* Not enough memory to close right now; retry from poll(). */
    return;
  }

  /* Fallback: abort to avoid leaking the pcb. This will send RST. */
  tcp_abort(c->pcb);
  c->pcb = NULL;
  conn_release(c);
}

static err_t netcmd_send(netcmd_conn_t *c, const void *data, u16_t len)
{
  if (!c || !c->pcb || !data) return ERR_ARG;
  err_t e = tcp_write(c->pcb, data, len, TCP_WRITE_FLAG_COPY);
  if (e != ERR_OK) return e;
  return tcp_output(c->pcb);
}

static void netcmd_tx_queue(netcmd_conn_t *c, size_t len)
{
  if (!c) return;
  c->tx_len = len;
  c->tx_off = 0u;
  c->tx_pending = (len > 0u) ? 1u : 0u;
}

/*
 * Flush queued TX data with retry on ERR_MEM.
 * Returns ERR_OK if fully queued; ERR_MEM if still pending; or other lwIP error.
 */
static err_t netcmd_tx_flush(netcmd_conn_t *c)
{
  if (!c || !c->pcb) return ERR_CONN;
  if (!c->tx_pending) return ERR_OK;

  struct tcp_pcb *pcb = c->pcb;
  err_t last_e = ERR_OK;

  while (c->tx_off < c->tx_len)
  {
    u16_t snd = tcp_sndbuf(pcb);
    if (snd == 0u) { last_e = ERR_MEM; break; }

    size_t rem = c->tx_len - c->tx_off;
    u16_t chunk = (rem > (size_t)0xFFFFu) ? 0xFFFFu : (u16_t)rem;
    if (chunk > snd) chunk = snd;

    /* dodatkowo ogranicz rozmiar do MSS, żeby zmniejszyć ryzyko ERR_MEM */
    u16_t mss = tcp_mss(pcb);
    if (mss > 0u && chunk > mss) chunk = mss;

    err_t e = tcp_write(pcb, (const void *)(c->tx + c->tx_off), chunk, TCP_WRITE_FLAG_COPY);
    if (e == ERR_OK)
    {
      c->tx_off += (size_t)chunk;
      last_e = ERR_OK;
      continue;
    }

    if (e == ERR_MEM)
    {
      last_e = ERR_MEM;
      break;
    }

    /* błąd inny niż ERR_MEM - traktujemy jako fatalny */
    last_e = e;
    break;
  }

  (void)tcp_output(pcb);

  if (c->tx_off >= c->tx_len)
  {
    c->tx_pending = 0u;
    return ERR_OK;
  }

  return last_e;
}

static void append_line(char *buf, size_t cap, size_t *io_off, const char *fmt, ...)
{
  if (!buf || !io_off || cap == 0u) return;
  if (*io_off >= cap) return;

  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf + *io_off, cap - *io_off, fmt, ap);
  va_end(ap);

  if (n <= 0) return;

  size_t remaining = cap - *io_off;
  /* vsnprintf returns the number of chars that *would* have been written (excluding NUL).
     If truncated, actual written chars are (remaining - 1). */
  size_t written = (size_t)n;
  if (written >= remaining)
  {
    if (remaining > 0u) written = remaining - 1u;
    else written = 0u;
  }
  *io_off += written;
}

static int parse_uint(const char *s, unsigned *out)
{
  if (!s || !out) return -1;
  while (*s == ' ' || *s == '\t') s++;
  unsigned v = 0;
  int any = 0;
  while (*s >= '0' && *s <= '9')
  {
    any = 1;
    v = v * 10u + (unsigned)(*s - '0');
    s++;
  }
  if (!any) return -1;
  *out = v;
  return 0;
}

static int parse_temp10(const char *s, int16_t *out_temp10)
{
  if (!s || !out_temp10) return -1;
  while (*s == ' ' || *s == '\t') s++;

  int sign = 1;
  if (*s == '-') { sign = -1; s++; }
  else if (*s == '+') { s++; }

  int any = 0;
  int32_t int_part = 0;
  while (*s >= '0' && *s <= '9')
  {
    any = 1;
    int_part = int_part * 10 + (int32_t)(*s - '0');
    if (int_part > 10000) break; /* avoid overflow */
    s++;
  }
  int32_t dec = 0;
  if (*s == '.')
  {
    s++;
    if (*s >= '0' && *s <= '9')
    {
      dec = (int32_t)(*s - '0'); /* only one decimal place */
      any = 1;
      s++;
      /* skip remaining decimals if present */
      while (*s >= '0' && *s <= '9') s++;
    }
  }
  if (!any) return -1;

  int32_t v10 = (int_part * 10 + dec) * sign;
  if (v10 < -32768) v10 = -32768;
  if (v10 >  32767) v10 =  32767;
  *out_temp10 = (int16_t)v10;
  return 0;
}

static const char *boiler_mode_name(uint8_t m)
{
  switch (m)
  {
    case MODULES_BOILER_MODE_OFF:    return "OFF";
    case MODULES_BOILER_MODE_AUTO:   return "AUTO";
    case MODULES_BOILER_MODE_MANUAL: return "MANUAL";
    default: return "UNK";
  }
}

static const char *boiler_state_name(uint8_t s)
{
  switch (s)
  {
    case MODULES_BOILER_ST_OFF:          return "OFF";
    case MODULES_BOILER_ST_IGN_PURGE:    return "IGN_PURGE";
    case MODULES_BOILER_ST_IGNITION:     return "IGNITION";
    case MODULES_BOILER_ST_RETRY_PURGE:  return "RETRY_PURGE";
    case MODULES_BOILER_ST_WARMUP:       return "WARMUP";
    case MODULES_BOILER_ST_HOLD:         return "HOLD";
    case MODULES_BOILER_ST_BURNOUT:      return "BURNOUT";
    case MODULES_BOILER_ST_ALARM:        return "ALARM";
    default: return "UNK";
  }
}

static const char *boiler_alarm_name(uint8_t a)
{
  switch (a)
  {
    case MODULES_BOILER_ALARM_NONE:          return "NONE";
    case MODULES_BOILER_ALARM_TEMP_INVALID:  return "TEMP_INVALID";
    case MODULES_BOILER_ALARM_OVERHEAT:      return "OVERHEAT";
    case MODULES_BOILER_ALARM_IGNITION_FAIL: return "IGN_FAIL";
    default: return "UNK";
  }
}



static void bytes_to_hex(char *dst, size_t dstcap, const uint8_t *buf, uint8_t len)
{
  static const char h[] = "0123456789ABCDEF";
  size_t o = 0;
  if (!dst || dstcap == 0) return;
  dst[0] = '\0';
  if (!buf) return;
  for (uint8_t i = 0; i < len; i++)
  {
    if (o + 2 >= dstcap) break;
    uint8_t b = buf[i];
    dst[o++] = h[(b >> 4) & 0x0F];
    dst[o++] = h[b & 0x0F];
  }
  dst[o] = '\0';
}

static void append_th_mbdiag(char *out, size_t cap, size_t *off, const char *prefix, uint8_t idx_1to2)
{
  uint8_t tx[8], rx[64];
  uint8_t txl = 0, rxl = 0;
  uint32_t isr = 0;
  int32_t lrc = 0;
  uint32_t txc = 0, rxc = 0, okc = 0, shortc = 0, crcc = 0, excc = 0;
    uint32_t txms = 0, rxms = 0;
  char hex[129];

  if (!prefix) return;

  if (modules_get_th_mbdiag_last_tx(idx_1to2, tx, sizeof(tx), &txl) == 0 && txl > 0)
  {
    bytes_to_hex(hex, sizeof(hex), tx, txl);
    append_line(out, cap, off, "%s_MBTX=%s\n", prefix, hex);
  }

  if (modules_get_th_mbdiag_last_rx(idx_1to2, rx, sizeof(rx), &rxl) == 0)
  {
    append_line(out, cap, off, "%s_MBRXN=%u\n", prefix, (unsigned)rxl);
    if (rxl > 0)
    {
      uint8_t shown = rxl > 16 ? 16 : rxl;
      bytes_to_hex(hex, sizeof(hex), rx, shown);
      append_line(out, cap, off, "%s_MBRX=%s\n", prefix, hex);
    }
  }

  if (modules_get_th_mbdiag_last_isr(idx_1to2, &isr) == 0)
    append_line(out, cap, off, "%s_MBISR=0x%08lX\n", prefix, (unsigned long)isr);

  if (modules_get_th_mbdiag_last_rc(idx_1to2, &lrc) == 0)
    append_line(out, cap, off, "%s_MBLRC=%ld\n", prefix, (long)lrc);

  if (modules_get_th_mbdiag_counts(idx_1to2, &txc, &rxc, &okc, &shortc, &crcc, &excc, &txms, &rxms) == 0)
  {
    append_line(out, cap, off, "%s_MB_TXC=%lu\n", prefix, (unsigned long)txc);
    append_line(out, cap, off, "%s_MB_RXC=%lu\n", prefix, (unsigned long)rxc);
    append_line(out, cap, off, "%s_MB_OK=%lu\n", prefix, (unsigned long)okc);
    append_line(out, cap, off, "%s_MB_SHORT=%lu\n", prefix, (unsigned long)shortc);
    append_line(out, cap, off, "%s_MB_CRC=%lu\n", prefix, (unsigned long)crcc);
    append_line(out, cap, off, "%s_MB_EX=%lu\n", prefix, (unsigned long)excc);
    append_line(out, cap, off, "%s_MB_TXMS=%lu\n", prefix, (unsigned long)txms);
    append_line(out, cap, off, "%s_MB_RXMS=%lu\n", prefix, (unsigned long)rxms);
  }
}

static void netcmd_send_status_ex(netcmd_conn_t *c, uint8_t short_mode)
{
  /* Output buffer is stored per-connection to keep tcpip_thread stack usage low. */
  char *out = c->tx;
  const size_t cap = sizeof(c->tx);
  size_t off = 0u;
  const volatile app_diag_t *d = app_diag_get();
  out[0] = 0;

  int16_t temp10 = 0;
  uint8_t temp_valid = 0;
  uint16_t rel16 = 0;
  uint16_t di16 = 0;
  modules_get_states(&temp10, &temp_valid, &rel16, &di16);

  if (temp_valid)
  {
    int t_abs = (temp10 < 0) ? -temp10 : temp10;
    int t_int = t_abs / 10;
    int t_dec = t_abs % 10;
    append_line(out, cap, &off, "TEMP=%s%d.%d\n", (temp10 < 0) ? "-" : "", t_int, t_dec);
  }
  else
  {
    append_line(out, cap, &off, "TEMP=NA\n");
  }
  append_line(out, cap, &off, "TEMPV=%u\n", (unsigned)temp_valid);


  append_line(out, cap, &off, "UP_MS=%lu\n", (unsigned long)sys_now());
  append_line(out, cap, &off, "TCPA=%u\n", (unsigned)netcmd_conn_active_count());
  append_line(out, cap, &off, "TCPC=%u\n", (unsigned)NETCMD_CONN_MAX);
  {
    /*
     * RSTF/RSTN: "decoded" reset reason captured by modules_init() (and then cleared).
     * DIAG_RSR: raw RCC->RSR snapshot captured early in the boot sequence.
     */
    uint32_t rf = modules_get_reset_flags();
    char rstn[64];
    reset_flags_to_str(rf, rstn, sizeof(rstn));
    append_line(out, cap, &off, "RSTF=0x%08lX\n", (unsigned long)rf);
    append_line(out, cap, &off, "RSTN=%s\n", (rstn[0] != 0) ? rstn : "NONE");
  }

  {
    append_line(out, cap, &off, "DIAG_MAGIC=0x%08lX\n", (unsigned long)d->magic);
    append_line(out, cap, &off, "DIAG_BOOT=%lu\n", (unsigned long)d->boot_count);
    append_line(out, cap, &off, "DIAG_RSR=0x%08lX\n", (unsigned long)d->reset_flags_rcc);
    append_line(out, cap, &off, "DIAG_MARK=0x%08lX\n", (unsigned long)d->last_mark);
    append_line(out, cap, &off, "DIAG_MARKMS=%lu\n", (unsigned long)d->last_mark_ms);
    append_line(out, cap, &off, "DIAG_HF_CNT=%lu\n", (unsigned long)d->hardfault_count);
    append_line(out, cap, &off, "DIAG_HF_TAG=0x%08lX\n", (unsigned long)d->last_fault_tag);
    append_line(out, cap, &off, "DIAG_HF_R0=0x%08lX\n", (unsigned long)d->hf_r0);
    append_line(out, cap, &off, "DIAG_HF_R1=0x%08lX\n", (unsigned long)d->hf_r1);
    append_line(out, cap, &off, "DIAG_HF_R2=0x%08lX\n", (unsigned long)d->hf_r2);
    append_line(out, cap, &off, "DIAG_HF_R3=0x%08lX\n", (unsigned long)d->hf_r3);
    append_line(out, cap, &off, "DIAG_HF_R12=0x%08lX\n", (unsigned long)d->hf_r12);
    append_line(out, cap, &off, "DIAG_HF_PC=0x%08lX\n", (unsigned long)d->hf_pc);
    append_line(out, cap, &off, "DIAG_HF_LR=0x%08lX\n", (unsigned long)d->hf_lr);
    append_line(out, cap, &off, "DIAG_HF_CFSR=0x%08lX\n", (unsigned long)d->hf_cfsr);
    append_line(out, cap, &off, "DIAG_HF_HFSR=0x%08lX\n", (unsigned long)d->hf_hfsr);
    append_line(out, cap, &off, "DIAG_HF_BFAR=0x%08lX\n", (unsigned long)d->hf_bfar);
    append_line(out, cap, &off, "DIAG_HF_MMFAR=0x%08lX\n", (unsigned long)d->hf_mmfar);
  }

  /* Boiler control status (STM internal automation) */
  {
    uint8_t mode = modules_boiler_get_mode();
    uint8_t st   = modules_boiler_get_state();
    uint8_t al   = modules_boiler_get_alarm();
    uint8_t lat  = modules_boiler_get_alarm_latched();
    int16_t tgt10 = modules_boiler_get_target10();
    int16_t max10 = modules_boiler_get_max10();
    uint8_t fan = modules_boiler_get_fan_pct();

    int at = (tgt10 < 0) ? -tgt10 : tgt10;
    int bt = (max10 < 0) ? -max10 : max10;

    append_line(out, cap, &off, "MODE=%s\n", boiler_mode_name(mode));
    append_line(out, cap, &off, "MODEV=%u\n", (unsigned)mode);

    append_line(out, cap, &off, "STATE=%s\n", boiler_state_name(st));
    append_line(out, cap, &off, "STATEV=%u\n", (unsigned)st);

    append_line(out, cap, &off, "ALARM=%s\n", boiler_alarm_name(al));
    append_line(out, cap, &off, "ALARMV=%u\n", (unsigned)al);
    append_line(out, cap, &off, "ALARML=%u\n", (unsigned)(lat ? 1u : 0u));

    append_line(out, cap, &off, "SP_TARGET=%s%d.%d\n", (tgt10 < 0) ? "-" : "", at / 10, at % 10);
    append_line(out, cap, &off, "SP_MAX=%s%d.%d\n", (max10 < 0) ? "-" : "", bt / 10, bt % 10);

    append_line(out, cap, &off, "FAN=%u\n", (unsigned)fan);

    /* CWU priority (priorytet CWU): CWUP=active flag, PCWU=current CWU pump relay state */
    append_line(out, cap, &off, "CWUP=%u\n", (unsigned)modules_cwu_prio_get_active());
    {
      unsigned pcwu = 0u;
      if ((APP_RELAY_POMPA_CWU >= 1u) && (APP_RELAY_POMPA_CWU <= 16u))
      {
        pcwu = (unsigned)((rel16 >> (APP_RELAY_POMPA_CWU - 1u)) & 1u);
      }
      append_line(out, cap, &off, "PCWU=%u\n", pcwu);
      /* Afterburner (config + active flag) */
      {
        uint8_t ab_en = 0;
        int16_t ab_diff10 = 0;
        uint32_t ab_min_ms = 0;
        uint32_t ab_on_ms = 0;
        modules_boiler_ab_get(&ab_en, &ab_diff10, &ab_min_ms, &ab_on_ms);
        append_line(out, cap, &off, "ABEN=%u\n", (unsigned)ab_en);
        append_line(out, cap, &off, "ABDIFF10=%d\n", (int)ab_diff10);
        append_line(out, cap, &off, "ABMIN_MS=%lu\n", (unsigned long)ab_min_ms);
        append_line(out, cap, &off, "ABON_MS=%lu\n", (unsigned long)ab_on_ms);
        append_line(out, cap, &off, "ABACT=%u\n", (unsigned)modules_boiler_ab_get_active());
      }

    }

    if (short_mode == 1u)
      goto send_only_relays; /* do not append the full temperature/DI blocks */
  }




/* Temperatures:
 * D1 = Spaliny
 * D2 = Tunel przód
 * D3 = Tunel środek
 * Values are formatted as x.y (0.1°C). Additionally, aliases are provided.
 */
static const char *kName[3] = { "SPALINY", "TUNEL_PRZOD", "TUNEL_SRODEK" };

for (unsigned idx = 1; idx <= 3; idx++)
{
  int16_t t10 = 0;
  int t3_rc = -1;
  uint32_t t3_okms = 0;
  (void)modules_get_t3_last_rc((uint8_t)idx, &t3_rc);
  (void)modules_get_t3_last_ok_ms((uint8_t)idx, &t3_okms);

  if (modules_get_t3_temp10((uint8_t)idx, &t10) == 0)
  {
    int t_abs = (t10 < 0) ? -t10 : t10;
    int t_int = t_abs / 10;
    int t_dec = t_abs % 10;
    append_line(out, cap, &off, "D%u=%s%d.%d\n", idx, (t10 < 0) ? "-" : "", t_int, t_dec);
    append_line(out, cap, &off, "%s=%s%d.%d\n", kName[idx - 1u], (t10 < 0) ? "-" : "", t_int, t_dec);
  }
  else
  {
    append_line(out, cap, &off, "D%u=NA\n", idx);
    append_line(out, cap, &off, "%s=NA\n", kName[idx - 1u]);
  }
  if (short_mode == 2u)
  {
    append_line(out, cap, &off, "%s_RC=%d\n", kName[idx - 1u], t3_rc);
    append_line(out, cap, &off, "%s_OKMS=%lu\n", kName[idx - 1u], (unsigned long)t3_okms);
  }
}


  /* DS18: CH2..CH8 -> D4..D10 (bez kolizji z T3: D1..D3) */
#if APP_DS18_ENABLE
  for (uint8_t ch = 2u; ch <= 8u; ch++)
  {
    int16_t t10 = 0;
    const unsigned didx = (unsigned)(ch + 2u); /* CH2->D4 ... CH8->D10 */
    if (modules_get_ds18_temp10(ch, &t10) == 0)
    {
      int t_abs = (t10 < 0) ? -t10 : t10;
      int t_int = t_abs / 10;
      int t_dec = t_abs % 10;
      append_line(out, cap, &off, "D%u=%s%d.%d\n", didx, (t10 < 0) ? "-" : "", t_int, t_dec);
    }
    else
    {
      append_line(out, cap, &off, "D%u=NA\n", didx);
    }

  }
#else
  /* DS18 wyłączone -> publikuj NA, żeby UI miało stałe klucze */
  for (unsigned didx = 4u; didx <= 10u; didx++)
  {
    append_line(out, cap, &off, "D%u=NA\n", didx);
  }
#endif





  /* TH sensors: D11/D12 temperatures + humidity aliases */
#if defined(APP_TH_ENABLE) && (APP_TH_ENABLE)
  {
    /* idx 1: PODAJNIK */
    int16_t t10 = 0;
    uint16_t h10 = 0;
    int th_rc = 0;
    (void)modules_get_th_last_rc(1u, &th_rc);
    if (modules_get_th_temp10(1u, &t10) == 0 && modules_get_th_hum10(1u, &h10) == 0)
    {
      int t_abs = (t10 < 0) ? -t10 : t10;
      append_line(out, cap, &off, "D11=%s%d.%d\n", (t10 < 0) ? "-" : "", t_abs / 10, t_abs % 10);
      append_line(out, cap, &off, "PODAJNIK_T=%s%d.%d\n", (t10 < 0) ? "-" : "", t_abs / 10, t_abs % 10);
      append_line(out, cap, &off, "PODAJNIK_H=%u.%u\n", (unsigned)(h10 / 10u), (unsigned)(h10 % 10u));
      append_line(out, cap, &off, "PODAJNIK_RC=%d\n", th_rc);
    
      /* TH debug (raw regs + decode selection) */
      {
        uint8_t v = 0, fmt = 0;
        uint16_t r0 = 0, r1 = 0;
        uint32_t okms = 0;
        (void)modules_get_th_valid(1u, &v);
        (void)modules_get_th_last_raw(1u, &r0, &r1);
        (void)modules_get_th_last_fmt(1u, &fmt);
        (void)modules_get_th_last_ok_ms(1u, &okms);
        append_line(out, cap, &off, "PODAJNIK_V=%u\n", (unsigned)v);
        append_line(out, cap, &off, "PODAJNIK_R0=%u\n", (unsigned)r0);
        append_line(out, cap, &off, "PODAJNIK_R1=%u\n", (unsigned)r1);
        append_line(out, cap, &off, "PODAJNIK_FMT=%u\n", (unsigned)fmt);
        append_line(out, cap, &off, "PODAJNIK_OKMS=%lu\n", (unsigned long)okms);
      }
    }
    else
    {
      append_line(out, cap, &off, "D11=NA\n");
      append_line(out, cap, &off, "PODAJNIK_T=NA\n");
      append_line(out, cap, &off, "PODAJNIK_H=NA\n");
      append_line(out, cap, &off, "PODAJNIK_RC=%d\n", th_rc);
    }

    if (short_mode == 2u)
    {
    append_th_mbdiag(out, cap, &off, "PODAJNIK", 1u);
    }

    /* idx 2: ZEW */
    t10 = 0;
    h10 = 0;
    int th_rc2 = 0;
    (void)modules_get_th_last_rc(2u, &th_rc2);
    if (modules_get_th_temp10(2u, &t10) == 0 && modules_get_th_hum10(2u, &h10) == 0)
    {
      int t_abs = (t10 < 0) ? -t10 : t10;
      append_line(out, cap, &off, "D12=%s%d.%d\n", (t10 < 0) ? "-" : "", t_abs / 10, t_abs % 10);
      append_line(out, cap, &off, "ZEW_T=%s%d.%d\n", (t10 < 0) ? "-" : "", t_abs / 10, t_abs % 10);
      append_line(out, cap, &off, "ZEW_H=%u.%u\n", (unsigned)(h10 / 10u), (unsigned)(h10 % 10u));
      append_line(out, cap, &off, "ZEW_RC=%d\n", th_rc2);
    
      /* TH debug (raw regs + decode selection) */
      {
        uint8_t v = 0, fmt = 0;
        uint16_t r0 = 0, r1 = 0;
        uint32_t okms = 0;
        (void)modules_get_th_valid(2u, &v);
        (void)modules_get_th_last_raw(2u, &r0, &r1);
        (void)modules_get_th_last_fmt(2u, &fmt);
        (void)modules_get_th_last_ok_ms(2u, &okms);
        append_line(out, cap, &off, "ZEW_V=%u\n", (unsigned)v);
        append_line(out, cap, &off, "ZEW_R0=%u\n", (unsigned)r0);
        append_line(out, cap, &off, "ZEW_R1=%u\n", (unsigned)r1);
        append_line(out, cap, &off, "ZEW_FMT=%u\n", (unsigned)fmt);
        append_line(out, cap, &off, "ZEW_OKMS=%lu\n", (unsigned long)okms);
      }
    }
    else
    {
      append_line(out, cap, &off, "D12=NA\n");
      append_line(out, cap, &off, "ZEW_T=NA\n");
      append_line(out, cap, &off, "ZEW_H=NA\n");
      append_line(out, cap, &off, "ZEW_RC=%d\n", th_rc2);

    }


    if (short_mode == 2u)
    {
    append_th_mbdiag(out, cap, &off, "ZEW", 2u);
    }
  }
#else
  append_line(out, cap, &off,
              "D11=NA\n"
              "PODAJNIK_T=NA\n"
              "PODAJNIK_H=NA\n");
  append_line(out, cap, &off,
              "D12=NA\n"
              "ZEW_T=NA\n"
              "ZEW_H=NA\n");
#endif

send_only_relays:

for (unsigned i = 1; i <= 16; i++)
  {
    unsigned v = (rel16 >> (i - 1u)) & 1u;
    append_line(out, cap, &off, "R%u=%u\n", i, v);
  }
  if (!short_mode)
  for (unsigned i = 1; i <= 16; i++)
  {
    unsigned v = (di16 >> (i - 1u)) & 1u;
    append_line(out, cap, &off, "DI%u=%u\n", i, v);
  }

  if (off >= cap) off = cap - 1u;
  out[off] = 0;
  /* Queue + flush with retry.
   * tcp_write() może zwrócić ERR_MEM (brak pbuf/sndbuf) -> nie zamykamy bez odpowiedzi,
   * tylko dosyłamy w callbackach on_sent/on_poll.
   */
  netcmd_tx_queue(c, off);
  err_t e = netcmd_tx_flush(c);
  if (e != ERR_OK && e != ERR_MEM)
  {
    /* Błąd inny niż pamięć => zamknij, żeby nie blokować slotów */
    conn_mark_close(c);
    conn_try_close(c);
  }
}

static void netcmd_send_status(netcmd_conn_t *c)
{
  netcmd_send_status_ex(c, 0u);
}

static void netcmd_send_status_short(netcmd_conn_t *c)
{
  netcmd_send_status_ex(c, 1u);
}

/* Debug status: full status + Modbus RTU diagnostics for TH sensors */
static void netcmd_send_status_debug(netcmd_conn_t *c)
{
  netcmd_send_status_ex(c, 2u);
}

static void handle_cmd(netcmd_conn_t *c, const char *line)
{
  if (!c) return;
  if (!line) { netcmd_send_status(c); conn_mark_close(c); return; }

  while (*line == ' ' || *line == '\t' || *line == '\r' || *line == '\n') line++;

  /* GET: full status (default). GETS/GET SHORT: compact status. GETD/GET DBG: full status + TH Modbus diagnostics. */
  if (line[0] == 0 || strncasecmp(line, "GET\r", 4) == 0 || strncasecmp(line, "GET\n", 4) == 0 || strncasecmp(line, "GET", 3) == 0)
  {
    if (strncasecmp(line, "GETD", 4) == 0)
      netcmd_send_status_debug(c);
    else     if (strncasecmp(line, "GETS", 4) == 0)
      netcmd_send_status_short(c);
    else if (strncasecmp(line, "GET ", 4) == 0 || strncasecmp(line, "GET\t", 4) == 0)
    {
      const char *p = line + 3;
      while (*p == ' ' || *p == '\t') p++;
      if (strncasecmp(p, "SHORT", 5) == 0 || strncasecmp(p, "MIN", 3) == 0)
        netcmd_send_status_short(c);
      else if (strncasecmp(p, "DBG", 3) == 0 || strncasecmp(p, "DEBUG", 5) == 0)
        netcmd_send_status_debug(c);
      else
        netcmd_send_status(c);
    }
    else
      netcmd_send_status(c);
    conn_mark_close(c);
    return;
  }


  /* Boiler control commands */
  if (strncasecmp(line, "START", 5) == 0)
  {
    modules_boiler_start(sys_now());
    netcmd_send_status(c);
    conn_mark_close(c);
    return;
  }
  if (strncasecmp(line, "STOP", 4) == 0)
  {
    modules_boiler_stop(sys_now());
    netcmd_send_status(c);
    conn_mark_close(c);
    return;
  }
  if (strncasecmp(line, "MODE", 4) == 0)
  {
    const char *p = line + 4;
    while (*p == ' ' || *p == '\t') p++;
    if (*p)
    {
      if (strncasecmp(p, "OFF", 3) == 0)      modules_boiler_set_mode(MODULES_BOILER_MODE_OFF, sys_now());
      else if (strncasecmp(p, "AUTO", 4) == 0) modules_boiler_set_mode(MODULES_BOILER_MODE_AUTO, sys_now());
      else if (strncasecmp(p, "MANUAL", 6) == 0) modules_boiler_set_mode(MODULES_BOILER_MODE_MANUAL, sys_now());
      else
      {
        unsigned mv = 0;
        if (parse_uint(p, &mv) == 0)
        {
          if (mv > MODULES_BOILER_MODE_MANUAL) mv = MODULES_BOILER_MODE_OFF;
          modules_boiler_set_mode((uint8_t)mv, sys_now());
        }
      }
    }
    netcmd_send_status(c);
    conn_mark_close(c);
    return;
  }
  if (strncasecmp(line, "ALARM", 5) == 0)
  {
    const char *p = line + 5;
    while (*p == ' ' || *p == '\t') p++;
    if (strncasecmp(p, "RESET", 5) == 0 || strncasecmp(p, "CLR", 3) == 0 || strncasecmp(p, "CLEAR", 5) == 0)
    {
      modules_boiler_alarm_reset(sys_now());
      netcmd_send_status(c);
      conn_mark_close(c);
      return;
    }
  }

  /* Afterburner (TCP):
   * - AB <en> [diff_C] [min_pause_s] [on_s]
   * - AB? / AB GET -> returns short status
   * - ABEN/ABDIFF10/ABMIN_MS/ABON_MS with either "=" or whitespace
   */
  {
    /* Convenience: ABEN/ABDIFF10/ABMIN_MS/ABON_MS */
    if (strncasecmp(line, "ABMIN_MS", 8) == 0 || strncasecmp(line, "ABON_MS", 7) == 0 ||
        strncasecmp(line, "ABDIFF10", 8) == 0 || strncasecmp(line, "ABEN", 4) == 0)
    {
      uint8_t cur_en = 0;
      int16_t cur_diff10 = 0;
      uint32_t cur_min_ms = 0;
      uint32_t cur_on_ms = 0;
      modules_boiler_ab_get(&cur_en, &cur_diff10, &cur_min_ms, &cur_on_ms);

      const char *p = line;
      unsigned v = 0;
      if (strncasecmp(line, "ABMIN_MS", 8) == 0)
      {
        p = line + 8;
        while (*p == ' ' || *p == '\t') p++;
        if (*p == '=') { p++; while (*p == ' ' || *p == '\t') p++; }
        if (parse_uint(p, &v) == 0)
        {
          uint32_t min_ms = (uint32_t)v;
          if (min_ms > 600000u) min_ms = 600000u; /* 10 min */
          modules_boiler_ab_set(cur_en, cur_diff10, min_ms, cur_on_ms);
        }
        netcmd_send_status_short(c);
        conn_mark_close(c);
        return;
      }
      if (strncasecmp(line, "ABON_MS", 7) == 0)
      {
        p = line + 7;
        while (*p == ' ' || *p == '\t') p++;
        if (*p == '=') { p++; while (*p == ' ' || *p == '\t') p++; }
        if (parse_uint(p, &v) == 0)
        {
          uint32_t on_ms = (uint32_t)v;
          if (on_ms > 60000u) on_ms = 60000u; /* 60 s */
          modules_boiler_ab_set(cur_en, cur_diff10, cur_min_ms, on_ms);
        }
        netcmd_send_status_short(c);
        conn_mark_close(c);
        return;
      }
      if (strncasecmp(line, "ABDIFF10", 8) == 0)
      {
        p = line + 8;
        while (*p == ' ' || *p == '\t') p++;
        if (*p == '=') { p++; while (*p == ' ' || *p == '\t') p++; }
        if (parse_uint(p, &v) == 0)
        {
          int16_t diff10 = (int16_t)v;
          if (diff10 < 0) diff10 = 0;
          if (diff10 > 800) diff10 = 800; /* 80.0°C */
          modules_boiler_ab_set(cur_en, diff10, cur_min_ms, cur_on_ms);
        }
        netcmd_send_status_short(c);
        conn_mark_close(c);
        return;
      }
      if (strncasecmp(line, "ABEN", 4) == 0)
      {
        p = line + 4;
        while (*p == ' ' || *p == '\t') p++;
        if (*p == '=') { p++; while (*p == ' ' || *p == '\t') p++; }
        if (parse_uint(p, &v) == 0)
        {
          uint8_t en = (uint8_t)(v ? 1u : 0u);
          modules_boiler_ab_set(en, cur_diff10, cur_min_ms, cur_on_ms);
        }
        netcmd_send_status_short(c);
        conn_mark_close(c);
        return;
      }
    }

    /* AB command (all-in-one) */
    if (strncasecmp(line, "AB", 2) == 0)
    {
      const char *p = line + 2;
      while (*p == ' ' || *p == '\t') p++;

      /* AB? / AB GET -> show short status */
      if (*p == 0 || *p == '?' || strncasecmp(p, "GET", 3) == 0)
      {
        netcmd_send_status_short(c);
        conn_mark_close(c);
        return;
      }

      int en_i = 0, diffC_i = 0, minS_i = 0, onS_i = 0;
      int n = sscanf(p, "%d %d %d %d", &en_i, &diffC_i, &minS_i, &onS_i);
      if (n >= 1)
      {
        uint8_t cur_en = 0;
        int16_t cur_diff10 = 0;
        uint32_t cur_min_ms = 0;
        uint32_t cur_on_ms = 0;
        modules_boiler_ab_get(&cur_en, &cur_diff10, &cur_min_ms, &cur_on_ms);

        uint8_t en = (uint8_t)(en_i ? 1u : 0u);
        int16_t diff10 = (n >= 2) ? (int16_t)(diffC_i * 10) : cur_diff10;
        uint32_t min_ms = (n >= 3) ? (uint32_t)((minS_i < 0 ? 0 : minS_i) * 1000u) : cur_min_ms;
        uint32_t on_ms  = (n >= 4) ? (uint32_t)((onS_i < 0 ? 0 : onS_i) * 1000u) : cur_on_ms;

        if (diff10 < 0) diff10 = 0;
        if (diff10 > 800) diff10 = 800;
        if (min_ms > 600000u) min_ms = 600000u;
        if (on_ms  > 60000u)  on_ms  = 60000u;

        modules_boiler_ab_set(en, diff10, min_ms, on_ms);
        netcmd_send_status_short(c);
        conn_mark_close(c);
        return;
      }

      netcmd_send_status_short(c);
      conn_mark_close(c);
      return;
    }
  }

  /* Accept: KEY=VALUE for boiler setpoints */
  {
    const char *eq = strchr(line, '=');
    if (eq)
    {
      size_t klen = (size_t)(eq - line);
      while (klen && (line[klen - 1u] == ' ' || line[klen - 1u] == '\t')) klen--;
      const char *v = eq + 1;
      int16_t t10 = 0;
      if (klen)
      {
        if ((klen == 9 && strncasecmp(line, "SP_TARGET", 9) == 0) ||
            (klen == 6 && strncasecmp(line, "TARGET", 6) == 0))
        {
          if (parse_temp10(v, &t10) == 0) (void)modules_boiler_set_target10(t10);
          netcmd_send_status(c);
          conn_mark_close(c);
          return;
        }
        if ((klen == 6 && strncasecmp(line, "SP_MAX", 6) == 0) ||
            (klen == 3 && strncasecmp(line, "MAX", 3) == 0))
        {
          if (parse_temp10(v, &t10) == 0) (void)modules_boiler_set_max10(t10);
          netcmd_send_status(c);
          conn_mark_close(c);
          return;
        }
      }
    }
  }


  /* Accept: Rn=0/1 */
  if (line[0] == 'R' || line[0] == 'r')
  {
    unsigned idx = 0;
    if (parse_uint(line + 1, &idx) == 0 && idx >= 1u && idx <= 16u)
    {
      const char *eq = strchr(line, '=');
      if (eq)
      {
        unsigned v = 0;
        if (parse_uint(eq + 1, &v) == 0)
        {
          (void)modules_set_relay16((uint8_t)idx, (uint8_t)(v ? 1u : 0u));
          netcmd_send_status(c);
          conn_mark_close(c);
          return;
        }
      }
    }
  }

  /* Accept: SET Rn 0/1 */
  if (strncasecmp(line, "SET", 3) == 0)
  {
    const char *p = line + 3;
    while (*p == ' ' || *p == '\t') p++;

    /* SET TARGET <temp> / SET SP_TARGET <temp> */
    if (strncasecmp(p, "TARGET", 6) == 0 || strncasecmp(p, "SP_TARGET", 9) == 0)
    {
      const char *q = p;
      while (*q && *q != ' ' && *q != '\t') q++;
      int16_t t10 = 0;
      if (parse_temp10(q, &t10) == 0) (void)modules_boiler_set_target10(t10);
      netcmd_send_status(c);
      conn_mark_close(c);
      return;
    }
    /* SET MAX <temp> / SET SP_MAX <temp> */
    if (strncasecmp(p, "MAX", 3) == 0 || strncasecmp(p, "SP_MAX", 6) == 0)
    {
      const char *q = p;
      while (*q && *q != ' ' && *q != '\t') q++;
      int16_t t10 = 0;
      if (parse_temp10(q, &t10) == 0) (void)modules_boiler_set_max10(t10);
      netcmd_send_status(c);
      conn_mark_close(c);
      return;
    }
    /* SET MODE <OFF|AUTO|MANUAL> */
    if (strncasecmp(p, "MODE", 4) == 0)
    {
      const char *q = p + 4;
      while (*q == ' ' || *q == '\t') q++;
      if (strncasecmp(q, "OFF", 3) == 0)      modules_boiler_set_mode(MODULES_BOILER_MODE_OFF, sys_now());
      else if (strncasecmp(q, "AUTO", 4) == 0) modules_boiler_set_mode(MODULES_BOILER_MODE_AUTO, sys_now());
      else if (strncasecmp(q, "MANUAL", 6) == 0) modules_boiler_set_mode(MODULES_BOILER_MODE_MANUAL, sys_now());
      netcmd_send_status(c);
      conn_mark_close(c);
      return;
    }
    /* SET START / SET STOP */
    if (strncasecmp(p, "START", 5) == 0)
    {
      modules_boiler_start(sys_now());
      netcmd_send_status(c);
      conn_mark_close(c);
      return;
    }
    if (strncasecmp(p, "STOP", 4) == 0)
    {
      modules_boiler_stop(sys_now());
      netcmd_send_status(c);
      conn_mark_close(c);
      return;
    }
    /* SET ALARM RESET */
    if (strncasecmp(p, "ALARM", 5) == 0)
    {
      const char *q = p + 5;
      while (*q == ' ' || *q == '\t') q++;
      if (strncasecmp(q, "RESET", 5) == 0 || strncasecmp(q, "CLR", 3) == 0 || strncasecmp(q, "CLEAR", 5) == 0)
      {
        modules_boiler_alarm_reset(sys_now());
        netcmd_send_status(c);
        conn_mark_close(c);
        return;
      }
    }


    if (*p == 'R' || *p == 'r')
    {
      unsigned idx = 0;
      if (parse_uint(p + 1, &idx) == 0 && idx >= 1u && idx <= 16u)
      {
        const char *q = p;
        while (*q && *q != ' ' && *q != '\t') q++;
        unsigned v = 0;
        if (parse_uint(q, &v) == 0)
        {
          (void)modules_set_relay16((uint8_t)idx, (uint8_t)(v ? 1u : 0u));
          netcmd_send_status(c);
          conn_mark_close(c);
          return;
        }
      }
    }
  }

  /* Unknown: return status to simplify debugging */
  netcmd_send_status(c);
  conn_mark_close(c);
}

static err_t on_sent(void *arg, struct tcp_pcb *tpcb, u16_t len)
{
  (void)tpcb;
  (void)len;
  netcmd_conn_t *c = (netcmd_conn_t *)arg;
  if (!c) return ERR_OK;
  c->last_ms = sys_now();

  /* Jeżeli TX jest pending (np. po ERR_MEM), spróbuj dosłać kolejne fragmenty */
  if (c->tx_pending)
    (void)netcmd_tx_flush(c);

  conn_try_close(c);
  return ERR_OK;
}

static err_t on_poll(void *arg, struct tcp_pcb *tpcb)
{
  (void)tpcb;
  netcmd_conn_t *c = (netcmd_conn_t *)arg;
  if (!c) return ERR_OK;

  uint32_t now = sys_now();

	/* Jeśli TX jest pending, próbuj go przepchnąć w każdym pollu */
	if (c->tx_pending)
	  (void)netcmd_tx_flush(c);
  if (!c->close_pending && (now - c->last_ms) > NETCMD_IDLE_TIMEOUT_MS)
  {
    conn_mark_close(c);
  }

  /* If we are trying to close but peer is not ACKing, don't block all slots forever. */
	if (c->close_pending && c->pcb && !c->tx_pending && (now - c->last_ms) > 1500u)
  {
    tcp_abort(c->pcb);
    c->pcb = NULL;
    conn_release(c);
    return ERR_ABRT;
  }

  conn_try_close(c);
  return ERR_OK;
}

static err_t on_recv(void *arg, struct tcp_pcb *tpcb, struct pbuf *p, err_t err)
{
  (void)err;
  netcmd_conn_t *c = (netcmd_conn_t *)arg;
  if (!c)
  {
    if (p) pbuf_free(p);
    return ERR_OK;
  }

  if (!p)
  {
    /* peer closed */
    conn_mark_close(c);
    return ERR_OK;
  }

  c->last_ms = sys_now();

  if (c->close_pending || c->rx_done)
  {
    tcp_recved(tpcb, (u16_t)p->tot_len);
    pbuf_free(p);
    return ERR_OK;
  }

  /* Tell lwIP we have taken this data */
  tcp_recved(tpcb, (u16_t)p->tot_len);

  /* Copy only up to first line */
  size_t room = (NETCMD_RX_MAX - 1u) - c->rx_len;
  size_t take = (p->tot_len < room) ? (size_t)p->tot_len : room;
  if (take > 0)
  {
    pbuf_copy_partial(p, (void *)(c->rx + c->rx_len), (u16_t)take, 0);
    c->rx_len += take;
    c->rx[c->rx_len] = 0;
  }
  pbuf_free(p);

  /* If line too long, respond and close */
  if (c->rx_len >= (NETCMD_RX_MAX - 1u))
  {
    netcmd_send_status(c);
    conn_mark_close(c);
    return ERR_OK;
  }

  /* Look for EOL */
  char *eol = strpbrk(c->rx, "\r\n");
  if (!eol)
  {
    return ERR_OK; /* wait for full line */
  }
  *eol = 0;

  c->rx_done = 1u;
  handle_cmd(c, c->rx);
  conn_mark_close(c);
  conn_try_close(c);
  return ERR_OK;
}

static void on_err(void *arg, err_t err)
{
  (void)err;
  netcmd_conn_t *c = (netcmd_conn_t *)arg;
  if (!c) return;
  c->pcb = NULL;
  conn_release(c);
}

static err_t on_accept(void *arg, struct tcp_pcb *newpcb, err_t err)
{
  (void)arg;
  (void)err;

  netcmd_conn_t *c = conn_alloc();
  if (!c)
  {
    tcp_abort(newpcb);
    return ERR_ABRT;
  }

  c->pcb = newpcb;

  tcp_arg(newpcb, c);
  tcp_recv(newpcb, on_recv);
  tcp_sent(newpcb, on_sent);
  tcp_poll(newpcb, on_poll, 2); /* ~1s (poll interval is in TCP slow tmr units) */
  tcp_err(newpcb, on_err);

  tcp_nagle_disable(newpcb);

  return ERR_OK;
}

void netcmd_init(void)
{
  if (g_listen) return;

  g_listen = tcp_new_ip_type(IPADDR_TYPE_ANY);
  if (!g_listen) return;

  if (tcp_bind(g_listen, IP_ANY_TYPE, (u16_t)APP_NETCMD_PORT) != ERR_OK)
  {
    tcp_close(g_listen);
    g_listen = NULL;
    return;
  }

  g_listen = tcp_listen(g_listen);
  tcp_accept(g_listen, on_accept);
}
