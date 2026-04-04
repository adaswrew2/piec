#include "netcmd.h"

#include <string.h>
#include <strings.h>  /* strncasecmp */
#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>   /* qsort */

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
 *     diff_C: required (tunel_przod - tunel_srodek) in Â°C
 *     min_pause_s: minimum time between feeder activations [s]
 *     on_s: feeder ON time [s]
 *
 * Convenience keys (work with "KEY=VALUE" or "KEY VALUE"):
 *   ABEN       0/1
 *   ABDIFF10   diff in 0.1Â°C (e.g. 100 = 10.0Â°C)
 *   ABHOLDDIFF10 hold diff in 0.1Â°C
 *   ABMIN_MS   minimum pause in ms
 *   ABON_MS    feeder ON time in ms
 *   FLAME_SHIFT_EN  flame detection may trigger feeder shift
 *
 * Status (GET/GETS):
 *   ABEN, ABDIFF10, ABHOLDDIFF10, ABMIN_MS, ABON_MS, FLAME_SHIFT_EN, ABACT
 *
 * Note:
 * - We keep prototypes here so netcmd.c compiles even if modules.h is not updated.
 */
int modules_boiler_ab_set(uint8_t en, int16_t diff10, uint32_t min_pause_ms, uint32_t on_ms);
void modules_boiler_ab_get(uint8_t *en, int16_t *diff10, uint32_t *min_pause_ms, uint32_t *on_ms);
int modules_boiler_ab_set_hold_diff10(int16_t hold_diff10);
void modules_boiler_ab_get_hold_diff10(int16_t *hold_diff10);
int modules_feeder_shift_set_flame_trigger(uint8_t en);
void modules_feeder_shift_get_flame_trigger(uint8_t *en);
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
#define NETCMD_OUT_MAX  4096u
#endif
#ifndef NETCMD_EVENT_SNAP_MAX
#define NETCMD_EVENT_SNAP_MAX 256u
#endif
#ifndef NETCMD_GETEV_DEFAULT_MAX
#define NETCMD_GETEV_DEFAULT_MAX 24u
#endif
#ifndef NETCMD_GETEVF_DEFAULT_MAX
#define NETCMD_GETEVF_DEFAULT_MAX 96u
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

	/* TX retry state (na ERR_MEM nie zamykamy poĹ‚Ä…czenia bez odpowiedzi) */
	size_t tx_len;
	size_t tx_off;
	uint8_t tx_pending;
} netcmd_conn_t;

static struct tcp_pcb *g_listen = NULL;
static netcmd_conn_t g_conns[NETCMD_CONN_MAX];
static modules_event_t g_ev_snap[NETCMD_EVENT_SNAP_MAX];

#define NETCMD_LAT_RING 128u
static uint16_t g_lat_ring[NETCMD_LAT_RING];
static uint16_t g_lat_count = 0u;
static uint16_t g_lat_head = 0u;

typedef struct {
  uint32_t cfg_rev;
  uint32_t status_seq;
} netcmd_cfg_t;

static netcmd_cfg_t g_cfg = {
  1u, /* cfg_rev */
  0u    /* status_seq */
};

enum {
  NETCMD_PROFILE_ECO = 0u,
  NETCMD_PROFILE_KOMFORT = 1u,
  NETCMD_PROFILE_MOC = 2u
};



static unsigned netcmd_conn_active_count(void)
{
  unsigned n = 0u;
  for (unsigned i = 0u; i < (unsigned)NETCMD_CONN_MAX; i++)
  {
    if (g_conns[i].in_use) n++;
  }
  return n;
}

static void netcmd_latency_push(uint32_t ms)
{
  if (ms > 65535u) ms = 65535u;
  g_lat_ring[g_lat_head] = (uint16_t)ms;
  g_lat_head = (uint16_t)((g_lat_head + 1u) % NETCMD_LAT_RING);
  if (g_lat_count < NETCMD_LAT_RING) g_lat_count++;
}

static int u16_cmp_asc(const void *a, const void *b)
{
  const uint16_t va = *(const uint16_t *)a;
  const uint16_t vb = *(const uint16_t *)b;
  if (va < vb) return -1;
  if (va > vb) return 1;
  return 0;
}

static void netcmd_latency_quantiles(uint32_t *out_p50, uint32_t *out_p95)
{
  uint16_t tmp[NETCMD_LAT_RING];
  uint16_t n = g_lat_count;
  uint16_t i = 0u;
  uint16_t p50i = 0u;
  uint16_t p95i = 0u;
  if (out_p50) *out_p50 = 0u;
  if (out_p95) *out_p95 = 0u;
  if (n == 0u) return;

  {
    const uint16_t start = (g_lat_count < NETCMD_LAT_RING) ? 0u : g_lat_head;
    for (i = 0u; i < n; i++)
    {
      const uint16_t src = (uint16_t)((start + i) % NETCMD_LAT_RING);
      tmp[i] = g_lat_ring[src];
    }
  }
  qsort(tmp, n, sizeof(tmp[0]), u16_cmp_asc);

  p50i = (uint16_t)((n - 1u) * 50u / 100u);
  p95i = (uint16_t)((n - 1u) * 95u / 100u);
  if (out_p50) *out_p50 = (uint32_t)tmp[p50i];
  if (out_p95) *out_p95 = (uint32_t)tmp[p95i];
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

  /* JeĹ›li TX jeszcze nie zostaĹ‚ w peĹ‚ni zbuforowany/wysĹ‚any, nie zamykaj. */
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

    /* dodatkowo ogranicz rozmiar do MSS, ĹĽeby zmniejszyÄ‡ ryzyko ERR_MEM */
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

    /* bĹ‚Ä…d inny niĹĽ ERR_MEM - traktujemy jako fatalny */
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

static void append_th_mbdiag(char *out, size_t cap, size_t *off, const char *prefix, uint8_t idx_1to2);

static void netcmd_send_mbread(netcmd_conn_t *c, uint8_t addr, uint8_t fc, uint16_t reg)
{
  char *out = c->tx;
  const size_t cap = sizeof(c->tx);
  size_t off = 0u;
  uint16_t val = 0u;
  int rc = modules_modbus_read_u16(addr, fc, reg, &val);

  out[0] = 0;
  append_line(out, cap, &off, "MBREAD_ADDR=%u\n", (unsigned)addr);
  append_line(out, cap, &off, "MBREAD_FC=%u\n", (unsigned)fc);
  append_line(out, cap, &off, "MBREAD_REG=%u\n", (unsigned)reg);
  append_line(out, cap, &off, "MBREAD_RC=%d\n", rc);
  if (rc == 0)
  {
    append_line(out, cap, &off, "MBREAD_U16=%u\n", (unsigned)val);
    append_line(out, cap, &off, "MBREAD_HEX=%04X\n", (unsigned)val);
  }
  else
  {
    append_line(out, cap, &off, "MBREAD_U16=NA\n");
    append_line(out, cap, &off, "MBREAD_HEX=NA\n");
  }

  netcmd_tx_queue(c, off);
  (void)netcmd_tx_flush(c);
}

static void netcmd_send_mbprobe(netcmd_conn_t *c, uint8_t addr, uint8_t fc, uint16_t reg)
{
  char *out = c->tx;
  const size_t cap = sizeof(c->tx);
  size_t off = 0u;
  uint16_t val = 0u;
  uint32_t baud = 0u;
  uint8_t parity = 0u;
  uint8_t modes_tried = 0u;
  int32_t last_rc = -1;
  modules_rs485_diag_quiet_for(sys_now(), 1500u);
  const int rc = modules_modbus_probe_u16(addr, fc, reg, &val, &baud, &parity, &modes_tried, &last_rc);

  out[0] = 0;
  append_line(out, cap, &off, "MBPROBE_ADDR=%u\n", (unsigned)addr);
  append_line(out, cap, &off, "MBPROBE_FC=%u\n", (unsigned)fc);
  append_line(out, cap, &off, "MBPROBE_REG=%u\n", (unsigned)reg);
  append_line(out, cap, &off, "MBPROBE_RC=%d\n", rc);
  append_line(out, cap, &off, "MBPROBE_TRIED=%u\n", (unsigned)modes_tried);
  append_line(out, cap, &off, "MBPROBE_LAST_RC=%ld\n", (long)last_rc);
  if (rc == 0)
  {
    append_line(out, cap, &off, "MBPROBE_U16=%u\n", (unsigned)val);
    append_line(out, cap, &off, "MBPROBE_HEX=%04X\n", (unsigned)val);
    append_line(out, cap, &off, "MBPROBE_BAUD=%lu\n", (unsigned long)baud);
    append_line(out, cap, &off, "MBPROBE_PARITY=%c\n", (char)parity);
  }
  else
  {
    append_line(out, cap, &off, "MBPROBE_U16=NA\n");
    append_line(out, cap, &off, "MBPROBE_HEX=NA\n");
    append_line(out, cap, &off, "MBPROBE_BAUD=NA\n");
    append_line(out, cap, &off, "MBPROBE_PARITY=NA\n");
  }

  netcmd_tx_queue(c, off);
  (void)netcmd_tx_flush(c);
}

static void netcmd_send_mbbuf(netcmd_conn_t *c, uint8_t addr, uint8_t fc, uint16_t start_reg, uint16_t qty)
{
  char *out = c->tx;
  const size_t cap = sizeof(c->tx);
  size_t off = 0u;
  uint16_t vals[16] = { 0u };
  if (qty > 16u) qty = 16u;
  modules_rs485_diag_quiet_for(sys_now(), 1500u);
  const int rc = modules_modbus_read_buf(addr, fc, start_reg, qty, vals, qty);

  out[0] = 0;
  append_line(out, cap, &off, "MBBUF_ADDR=%u\n", (unsigned)addr);
  append_line(out, cap, &off, "MBBUF_FC=%u\n", (unsigned)fc);
  append_line(out, cap, &off, "MBBUF_REG=%u\n", (unsigned)start_reg);
  append_line(out, cap, &off, "MBBUF_QTY=%u\n", (unsigned)qty);
  append_line(out, cap, &off, "MBBUF_RC=%d\n", rc);
  if (rc == 0)
  {
    for (uint16_t i = 0u; i < qty; i++)
    {
      append_line(out, cap, &off, "MBBUF_R%u=%u\n", (unsigned)(start_reg + i), (unsigned)vals[i]);
      append_line(out, cap, &off, "MBBUF_H%u=%04X\n", (unsigned)(start_reg + i), (unsigned)vals[i]);
    }
  }

  netcmd_tx_queue(c, off);
  (void)netcmd_tx_flush(c);
}

static void netcmd_send_thdbg(netcmd_conn_t *c, uint8_t idx_1to2)
{
  char *out = c->tx;
  const size_t cap = sizeof(c->tx);
  size_t off = 0u;
  out[0] = 0;

  append_line(out, cap, &off, "THDBG_IDX=%u\n", (unsigned)idx_1to2);
  if (idx_1to2 == 1u)
  {
    append_line(out, cap, &off, "THDBG_ADDR=%u\n", (unsigned)APP_TH_ADDR1);
  }
  else if (idx_1to2 == 2u)
  {
    append_line(out, cap, &off, "THDBG_ADDR=%u\n", (unsigned)APP_TH_ADDR2);
  }
  append_th_mbdiag(out, cap, &off, "THDBG", idx_1to2);
  netcmd_tx_queue(c, off);
  (void)netcmd_tx_flush(c);
}

static void netcmd_send_mbbits(netcmd_conn_t *c, uint8_t addr, uint8_t fc, uint16_t start_bit, uint16_t qty)
{
  char *out = c->tx;
  const size_t cap = sizeof(c->tx);
  size_t off = 0u;
  uint8_t vals[32] = { 0u };
  if (qty > 32u) qty = 32u;
  const int rc = modules_modbus_read_bits(addr, fc, start_bit, qty, vals, qty);

  out[0] = 0;
  append_line(out, cap, &off, "MBBITS_ADDR=%u\n", (unsigned)addr);
  append_line(out, cap, &off, "MBBITS_FC=%u\n", (unsigned)fc);
  append_line(out, cap, &off, "MBBITS_BIT=%u\n", (unsigned)start_bit);
  append_line(out, cap, &off, "MBBITS_QTY=%u\n", (unsigned)qty);
  append_line(out, cap, &off, "MBBITS_RC=%d\n", rc);
  if (rc == 0)
  {
    for (uint16_t i = 0u; i < qty; i++)
    {
      append_line(out, cap, &off, "MBBITS_B%u=%u\n", (unsigned)(start_bit + i), (unsigned)vals[i]);
    }
  }

  netcmd_tx_queue(c, off);
  (void)netcmd_tx_flush(c);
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

static int parse_int(const char *s, int *out)
{
  if (!s || !out) return -1;
  while (*s == ' ' || *s == '\t') s++;

  int sign = 1;
  if (*s == '-') { sign = -1; s++; }
  else if (*s == '+') { s++; }

  int any = 0;
  int v = 0;
  while (*s >= '0' && *s <= '9')
  {
    any = 1;
    if (v > 100000) break;
    v = (v * 10) + (int)(*s - '0');
    s++;
  }
  if (!any) return -1;
  *out = (sign > 0) ? v : -v;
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

static int parse_seconds_to_ms(const char *s, uint32_t max_ms, uint32_t *out_ms)
{
  int16_t v10 = 0;
  uint32_t ms = 0u;
  if (!out_ms) return -1;
  if (parse_temp10(s, &v10) != 0) return -1;
  if (v10 < 0) return -1;
  ms = (uint32_t)v10 * 100u; /* 0.1 s -> ms */
  if (ms > max_ms) ms = max_ms;
  *out_ms = ms;
  return 0;
}

static void cfg_touch(void)
{
  if (g_cfg.cfg_rev == 0u) g_cfg.cfg_rev = 1u;
  else g_cfg.cfg_rev++;
}

static const char *cfg_profile_name(uint8_t p)
{
  switch (p)
  {
    case NETCMD_PROFILE_ECO: return "ECO";
    case NETCMD_PROFILE_KOMFORT: return "KOMFORT";
    case NETCMD_PROFILE_MOC: return "MOC";
    default: return "ECO";
  }
}

static int cfg_parse_profile(const char *s, uint8_t *out_profile)
{
  if (!s || !out_profile) return -1;
  while (*s == ' ' || *s == '\t') s++;
  if (*s == 0) return -1;

  if (strncasecmp(s, "ECO", 3) == 0 || strncasecmp(s, "EKO", 3) == 0)
  {
    *out_profile = NETCMD_PROFILE_ECO;
    return 0;
  }
  if (strncasecmp(s, "KOMFORT", 7) == 0)
  {
    *out_profile = NETCMD_PROFILE_KOMFORT;
    return 0;
  }
  if (strncasecmp(s, "MOC", 3) == 0)
  {
    *out_profile = NETCMD_PROFILE_MOC;
    return 0;
  }

  {
    unsigned v = 0u;
    if (parse_uint(s, &v) == 0 && v <= NETCMD_PROFILE_MOC)
    {
      *out_profile = (uint8_t)v;
      return 0;
    }
  }
  return -1;
}

static int parse_hhmm(const char *s, uint16_t *out_minute_of_day)
{
  int hh = -1, mm = -1;
  if (!s || !out_minute_of_day) return -1;
  while (*s == ' ' || *s == '\t') s++;
  if (sscanf(s, "%d:%d", &hh, &mm) != 2) return -1;
  if (hh < 0 || hh > 23 || mm < 0 || mm > 59) return -1;
  *out_minute_of_day = (uint16_t)(hh * 60 + mm);
  return 0;
}

static const char *pump_key_name(uint8_t key)
{
  switch (key)
  {
    case MODULES_PUMP_CWU: return "CWU";
    case MODULES_PUMP_CYR: return "CYR";
    case MODULES_PUMP_DOM_CO: return "DOM_CO";
    case MODULES_PUMP_DOM_PODL: return "DOM_PODL";
    case MODULES_PUMP_WARSZTAT_CO: return "WARSZTAT_CO";
    case MODULES_PUMP_WARSZTAT_HTR: return "WARSZTAT_HTR";
    case MODULES_PUMP_WARSZTAT_HTR2: return "WARSZTAT_HTR2";
    case MODULES_PUMP_ZRASZACZ_TUNELU: return "ZRASZACZ_TUNELU";
    case MODULES_PUMP_PSIARNIA_CO: return "PSIARNIA_CO";
    case MODULES_PUMP_PSIARNIA_PODL: return "PSIARNIA_PODL";
    default: return NULL;
  }
}

static int parse_pump_key(const char *s, uint8_t *out_key)
{
  if (!s || !out_key) return -1;
  while (*s == ' ' || *s == '\t') s++;

  if (strncasecmp(s, "CWU", 3) == 0) { *out_key = MODULES_PUMP_CWU; return 0; }
  if (strncasecmp(s, "CYR", 3) == 0 || strncasecmp(s, "CYRKULACJA", 10) == 0) { *out_key = MODULES_PUMP_CYR; return 0; }
  if (strncasecmp(s, "DOM_CO", 6) == 0) { *out_key = MODULES_PUMP_DOM_CO; return 0; }
  if (strncasecmp(s, "DOM_PODL", 8) == 0 || strncasecmp(s, "DOM_PODLOG", 10) == 0) { *out_key = MODULES_PUMP_DOM_PODL; return 0; }
  if (strncasecmp(s, "WARSZTAT_CO", 11) == 0) { *out_key = MODULES_PUMP_WARSZTAT_CO; return 0; }
  if (strncasecmp(s, "WARSZTAT_HTR", 12) == 0 || strncasecmp(s, "WARSZTAT_NAGRZEWNICA", 20) == 0) { *out_key = MODULES_PUMP_WARSZTAT_HTR; return 0; }
  if (strncasecmp(s, "WARSZTAT_HTR2", 13) == 0 || strncasecmp(s, "WARSZTAT_NAGRZEWNICA2", 21) == 0) { *out_key = MODULES_PUMP_WARSZTAT_HTR2; return 0; }
  if (strncasecmp(s, "ZRASZACZ_TUNELU", 16) == 0) { *out_key = MODULES_PUMP_ZRASZACZ_TUNELU; return 0; }
  if (strncasecmp(s, "PSIARNIA_CO", 11) == 0) { *out_key = MODULES_PUMP_PSIARNIA_CO; return 0; }
  if (strncasecmp(s, "PSIARNIA_PODL", 13) == 0 || strncasecmp(s, "PSIARNIA_PODLOG", 15) == 0) { *out_key = MODULES_PUMP_PSIARNIA_PODL; return 0; }

  {
    unsigned idx = 0u;
    if (parse_uint(s, &idx) == 0 && idx < MODULES_PUMP_COUNT)
    {
      *out_key = (uint8_t)idx;
      return 0;
    }
  }
  return -1;
}

static int netcmd_boiler_set_fan_cfg_field(uint8_t field_id,
                                           int32_t i32_value,
                                           uint32_t u32_value)
{
  uint8_t fan_en = 0u;
  uint16_t fan_max_hz10 = 0u;
  int16_t fan_delta_hi10 = 0;
  int16_t fan_delta_mid10 = 0;
  int16_t fan_delta_lo10 = 0;
  uint8_t fan_purge_pct = 0u, fan_ign_pct = 0u, fan_hi_pct = 0u;
  uint8_t fan_mid_pct = 0u, fan_lo_pct = 0u, fan_hold_pct = 0u, fan_burnout_pct = 0u;

  modules_boiler_get_fan_cfg(&fan_en, &fan_max_hz10,
                             &fan_delta_hi10, &fan_delta_mid10, &fan_delta_lo10,
                             &fan_purge_pct, &fan_ign_pct, &fan_hi_pct,
                             &fan_mid_pct, &fan_lo_pct, &fan_hold_pct, &fan_burnout_pct);

  switch (field_id)
  {
    case 0u: fan_en = (uint8_t)(u32_value ? 1u : 0u); break;
    case 1u: fan_max_hz10 = (uint16_t)u32_value; break;
    case 2u: fan_delta_hi10 = (int16_t)i32_value; break;
    case 3u: fan_delta_mid10 = (int16_t)i32_value; break;
    case 4u: fan_delta_lo10 = (int16_t)i32_value; break;
    case 5u: fan_purge_pct = (uint8_t)u32_value; break;
    case 6u: fan_ign_pct = (uint8_t)u32_value; break;
    case 7u: fan_hi_pct = (uint8_t)u32_value; break;
    case 8u: fan_mid_pct = (uint8_t)u32_value; break;
    case 9u: fan_lo_pct = (uint8_t)u32_value; break;
    case 10u: fan_hold_pct = (uint8_t)u32_value; break;
    case 11u: fan_burnout_pct = (uint8_t)u32_value; break;
    default: return -1;
  }

  if (modules_boiler_set_fan_enable(fan_en) != 0) return -2;
  if (modules_boiler_set_fan_max_hz10(fan_max_hz10) != 0) return -3;
  if (modules_boiler_set_fan_thresholds10(fan_delta_hi10, fan_delta_mid10, fan_delta_lo10) != 0) return -4;
  if (modules_boiler_set_fan_profile_pct(fan_purge_pct, fan_ign_pct, fan_hi_pct,
                                         fan_mid_pct, fan_lo_pct, fan_hold_pct,
                                         fan_burnout_pct) != 0) return -5;
  return 0;
}

static void append_cfg_lines(char *out, size_t cap, size_t *off)
{
  int t_unlock = (int)modules_pump_unlock_temp_get10();
  int t_unlock_abs = (t_unlock < 0) ? -t_unlock : t_unlock;
  uint8_t prof_active = modules_profile_get_active();
  uint8_t prof_source = modules_profile_get_source();
  uint8_t sch_en = modules_schedule_get_enabled();
  uint8_t speed_en = 0u, speed_ab_force = 0u, speed_auto_off_lt_cwu = 0u;
  uint8_t vfd_run = 0u;
  uint8_t fan_en = 0u;
  uint8_t fan_purge_pct = 0u, fan_ign_pct = 0u, fan_hi_pct = 0u, fan_mid_pct = 0u, fan_lo_pct = 0u, fan_hold_pct = 0u, fan_burnout_pct = 0u;
  uint16_t speed_hz10 = 0u;
  uint16_t vfd_hz10 = 0u;
  uint16_t fan_max_hz10 = 0u;
  uint16_t fan_hz10 = 0u;
  int32_t vfd_rc = -999;
  uint32_t vfd_ms = 0u;
  uint8_t cwu_prio_en = 0u;
  int16_t cwu_prio_temp10 = 0;
  int16_t burnout_spaliny10 = 0;
  int16_t tspr_temp10 = 0;
  int16_t fan_delta_hi10 = 0, fan_delta_mid10 = 0, fan_delta_lo10 = 0;
  uint32_t tspr_on_ms = 0u;
  uint32_t feeder_shift_ms = 0u;
  uint8_t flame_shift_en = 0u;
  uint32_t next_ts = 0u;
  uint8_t next_prof = prof_active;
  uint32_t feed_work_on_ms = 0u, feed_work_off_ms = 0u, feed_hold_on_ms = 0u, feed_hold_off_ms = 0u;
  modules_speed_cwu_get(&speed_en, &speed_hz10, &speed_ab_force, &speed_auto_off_lt_cwu);
  modules_vfd_get_status(&vfd_run, &vfd_hz10, &vfd_rc, &vfd_ms);
  modules_boiler_get_fan_cfg(&fan_en, &fan_max_hz10, &fan_delta_hi10, &fan_delta_mid10, &fan_delta_lo10,
                             &fan_purge_pct, &fan_ign_pct, &fan_hi_pct, &fan_mid_pct,
                             &fan_lo_pct, &fan_hold_pct, &fan_burnout_pct);
  fan_hz10 = modules_boiler_get_fan_hz10();
  modules_cwu_prio_get_cfg(&cwu_prio_en, &cwu_prio_temp10);
  burnout_spaliny10 = modules_boiler_get_burnout_spaliny10();
  modules_tspr_get_cfg(&tspr_temp10, &tspr_on_ms);
  feeder_shift_ms = modules_feeder_shift_get_ms();
  modules_feeder_shift_get_flame_trigger(&flame_shift_en);
  modules_boiler_cycle_get_ms(&feed_work_on_ms, &feed_work_off_ms, &feed_hold_on_ms, &feed_hold_off_ms);
  (void)modules_schedule_next_get(sys_now(), &next_ts, &next_prof);

  append_line(out, cap, off, "CFG_REV=%lu\n", (unsigned long)g_cfg.cfg_rev);
  append_line(out, cap, off, "PROF_ACTIVE=%s\n", cfg_profile_name(prof_active));
  append_line(out, cap, off, "PROF_SOURCE=%s\n", (prof_source == MODULES_PROFILE_SOURCE_SCHEDULE) ? "schedule" : "manual");
  append_line(out, cap, off, "SCH_EN=%u\n", (unsigned)sch_en);
  append_line(out, cap, off, "SCH_NEXT_TS=%lu\n", (unsigned long)next_ts);
  append_line(out, cap, off, "SCH_NEXT_PROF=%s\n", cfg_profile_name(next_prof));
  for (unsigned i = 0u; i < 3u; i++)
  {
    modules_schedule_slot_t s = {0u, MODULES_PROFILE_KOMFORT};
    (void)modules_schedule_slot_get((uint8_t)(i + 1u), &s);
    const unsigned m = (unsigned)s.minute_of_day;
    append_line(out, cap, off, "SCH%u_TIME=%02u:%02u\n", (unsigned)(i + 1u), m / 60u, m % 60u);
    append_line(out, cap, off, "SCH%u_PROF=%s\n", (unsigned)(i + 1u), cfg_profile_name(s.profile));
  }
  append_line(out, cap, off, "SPEED_CWU_EN=%u\n", (unsigned)speed_en);
  append_line(out, cap, off, "SPEED_CWU_FAN_HZ=%u.%u\n",
              (unsigned)(speed_hz10 / 10u),
              (unsigned)(speed_hz10 % 10u));
  append_line(out, cap, off, "SPEED_CWU_AB_FORCE=%u\n", (unsigned)speed_ab_force);
  append_line(out, cap, off, "SPEED_CWU_AUTO_OFF_LT_CWU=%u\n", (unsigned)speed_auto_off_lt_cwu);
  append_line(out, cap, off, "FAN_EN=%u\n", (unsigned)fan_en);
  append_line(out, cap, off, "FAN_MAX_HZ=%u.%u\n",
              (unsigned)(fan_max_hz10 / 10u),
              (unsigned)(fan_max_hz10 % 10u));
  append_line(out, cap, off, "FAN_HZ=%u.%u\n",
              (unsigned)(fan_hz10 / 10u),
              (unsigned)(fan_hz10 % 10u));
  append_line(out, cap, off, "FAN_DELTA_HI=%d.%d\n",
              (int)(fan_delta_hi10 / 10), (int)abs(fan_delta_hi10 % 10));
  append_line(out, cap, off, "FAN_DELTA_MID=%d.%d\n",
              (int)(fan_delta_mid10 / 10), (int)abs(fan_delta_mid10 % 10));
  append_line(out, cap, off, "FAN_DELTA_LO=%d.%d\n",
              (int)(fan_delta_lo10 / 10), (int)abs(fan_delta_lo10 % 10));
  append_line(out, cap, off, "FAN_PURGE_PCT=%u\n", (unsigned)fan_purge_pct);
  append_line(out, cap, off, "FAN_IGN_PCT=%u\n", (unsigned)fan_ign_pct);
  append_line(out, cap, off, "FAN_HI_PCT=%u\n", (unsigned)fan_hi_pct);
  append_line(out, cap, off, "FAN_MID_PCT=%u\n", (unsigned)fan_mid_pct);
  append_line(out, cap, off, "FAN_LO_PCT=%u\n", (unsigned)fan_lo_pct);
  append_line(out, cap, off, "FAN_HOLD_PCT=%u\n", (unsigned)fan_hold_pct);
  append_line(out, cap, off, "FAN_BURNOUT_PCT=%u\n", (unsigned)fan_burnout_pct);
  append_line(out, cap, off, "CWU_PRIO_EN=%u\n", (unsigned)cwu_prio_en);
  append_line(out, cap, off, "CWU_PRIO_TEMP=%s%d.%d\n",
              (cwu_prio_temp10 < 0) ? "-" : "",
              ((cwu_prio_temp10 < 0) ? -cwu_prio_temp10 : cwu_prio_temp10) / 10,
              ((cwu_prio_temp10 < 0) ? -cwu_prio_temp10 : cwu_prio_temp10) % 10);
  append_line(out, cap, off, "BURNOUT_SPALINY=%s%d.%d\n",
              (burnout_spaliny10 < 0) ? "-" : "",
              ((burnout_spaliny10 < 0) ? -burnout_spaliny10 : burnout_spaliny10) / 10,
              ((burnout_spaliny10 < 0) ? -burnout_spaliny10 : burnout_spaliny10) % 10);
  append_line(out, cap, off, "FEED_ON_WORK_S=%u.%u\n",
              (unsigned)(feed_work_on_ms / 1000u),
              (unsigned)((feed_work_on_ms % 1000u) / 100u));
  append_line(out, cap, off, "FEED_OFF_WORK_S=%u.%u\n",
              (unsigned)(feed_work_off_ms / 1000u),
              (unsigned)((feed_work_off_ms % 1000u) / 100u));
  append_line(out, cap, off, "FEED_ON_HOLD_S=%u.%u\n",
              (unsigned)(feed_hold_on_ms / 1000u),
              (unsigned)((feed_hold_on_ms % 1000u) / 100u));
  append_line(out, cap, off, "FEED_OFF_HOLD_S=%u.%u\n",
              (unsigned)(feed_hold_off_ms / 1000u),
              (unsigned)((feed_hold_off_ms % 1000u) / 100u));
  append_line(out, cap, off, "VFD_RUN=%u\n", (unsigned)vfd_run);
  append_line(out, cap, off, "VFD_FREQ=%u.%u\n",
              (unsigned)(vfd_hz10 / 10u),
              (unsigned)(vfd_hz10 % 10u));
  append_line(out, cap, off, "VFD_RC=%ld\n", (long)vfd_rc);
  append_line(out, cap, off, "VFD_TS_MS=%lu\n", (unsigned long)vfd_ms);
  append_line(out, cap, off, "AUTOSTART=%u\n", (unsigned)modules_boiler_get_autostart());
  append_line(out, cap, off, "PUMP_UNLOCK_T=%s%d.%d\n",
              (t_unlock < 0) ? "-" : "",
              t_unlock_abs / 10,
              t_unlock_abs % 10);
  append_line(out, cap, off, "TSPR_TEMP=%s%d.%d\n",
              (tspr_temp10 < 0) ? "-" : "",
              ((tspr_temp10 < 0) ? -tspr_temp10 : tspr_temp10) / 10,
              ((tspr_temp10 < 0) ? -tspr_temp10 : tspr_temp10) % 10);
  append_line(out, cap, off, "TSPR_ON_S=%lu\n",
              (unsigned long)((tspr_on_ms + 500u) / 1000u));
  append_line(out, cap, off, "FEED_SHIFT_S=%lu\n",
              (unsigned long)((feeder_shift_ms + 500u) / 1000u));
  append_line(out, cap, off, "FLAME_SHIFT_EN=%u\n", (unsigned)flame_shift_en);
  append_line(out, cap, off, "TIME_SYNC=%u\n", (unsigned)modules_time_is_synced());
  append_line(out, cap, off, "EPOCH_S=%lu\n", (unsigned long)modules_time_epoch_now(sys_now()));
  append_line(out, cap, off, "TZ_MIN=%d\n", (int)modules_time_get_tz_min());
}

static void append_pump_lines(char *out, size_t cap, size_t *off)
{
  for (uint8_t k = 0u; k < MODULES_PUMP_COUNT; k++)
  {
    const char *nm = pump_key_name(k);
    const char *rs = modules_pump_reason_get(k);
    uint8_t pi = 0u, pa = 0u;
    if (!nm) continue;
    (void)modules_pump_intent_get(k, &pi);
    (void)modules_pump_actual_get(k, &pa);
    append_line(out, cap, off, "PI_%s=%u\n", nm, (unsigned)pi);
    append_line(out, cap, off, "PA_%s=%u\n", nm, (unsigned)pa);
    append_line(out, cap, off, "PR_%s=%s\n", nm, (rs ? rs : "unknown"));
  }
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
    case MODULES_BOILER_ALARM_OUTPUT_MISMATCH: return "OUTPUT_MISMATCH";
    case MODULES_BOILER_ALARM_HW_FAILSAFE:   return "HW_FAILSAFE";
    case MODULES_BOILER_ALARM_TEMP_DEGRADED_LONG: return "TEMP_DEGRADED_LONG";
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

static void append_ds18_mbdiag(char *out, size_t cap, size_t *off)
{
  uint8_t tx[8], rx[64];
  uint8_t txl = 0u, rxl = 0u;
  uint32_t isr = 0u;
  int32_t lrc = 0;
  uint32_t txc = 0u, rxc = 0u, okc = 0u, shortc = 0u, crcc = 0u, excc = 0u;
  uint32_t txms = 0u, rxms = 0u;
  char hex[129];

  if (modules_get_ds18_mbdiag_last_tx(tx, sizeof(tx), &txl) == 0 && txl > 0u)
  {
    bytes_to_hex(hex, sizeof(hex), tx, txl);
    append_line(out, cap, off, "DS18_MBTX=%s\n", hex);
  }

  if (modules_get_ds18_mbdiag_last_rx(rx, sizeof(rx), &rxl) == 0)
  {
    append_line(out, cap, off, "DS18_MBRXN=%u\n", (unsigned)rxl);
    if (rxl > 0u)
    {
      uint8_t shown = (rxl > 16u) ? 16u : rxl;
      bytes_to_hex(hex, sizeof(hex), rx, shown);
      append_line(out, cap, off, "DS18_MBRX=%s\n", hex);
    }
  }

  if (modules_get_ds18_mbdiag_last_isr(&isr) == 0)
    append_line(out, cap, off, "DS18_MBISR=0x%08lX\n", (unsigned long)isr);

  if (modules_get_ds18_mbdiag_last_rc(&lrc) == 0)
    append_line(out, cap, off, "DS18_MBLRC=%ld\n", (long)lrc);

  if (modules_get_ds18_mbdiag_counts(&txc, &rxc, &okc, &shortc, &crcc, &excc, &txms, &rxms) == 0)
  {
    append_line(out, cap, off, "DS18_MB_TXC=%lu\n", (unsigned long)txc);
    append_line(out, cap, off, "DS18_MB_RXC=%lu\n", (unsigned long)rxc);
    append_line(out, cap, off, "DS18_MB_OK=%lu\n", (unsigned long)okc);
    append_line(out, cap, off, "DS18_MB_SHORT=%lu\n", (unsigned long)shortc);
    append_line(out, cap, off, "DS18_MB_CRC=%lu\n", (unsigned long)crcc);
    append_line(out, cap, off, "DS18_MB_EX=%lu\n", (unsigned long)excc);
    append_line(out, cap, off, "DS18_MB_TXMS=%lu\n", (unsigned long)txms);
    append_line(out, cap, off, "DS18_MB_RXMS=%lu\n", (unsigned long)rxms);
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
  append_line(out, cap, &off, "PROTO=2\n");
  append_line(out, cap, &off, "TS_MS=%lu\n", (unsigned long)sys_now());
  append_line(out, cap, &off, "SEQ=%lu\n", (unsigned long)(++g_cfg.status_seq));
  {
    uint32_t q_p50 = 0u, q_p95 = 0u, q_total = 0u, q_lost = 0u, q_lost_pct = 0u;
    netcmd_latency_quantiles(&q_p50, &q_p95);
    modules_quality_get_15m(&q_total, &q_lost);
    if (q_total > 0u) q_lost_pct = (q_lost * 100u + (q_total / 2u)) / q_total;
    append_line(out, cap, &off, "Q_P50_MS=%lu\n", (unsigned long)q_p50);
    append_line(out, cap, &off, "Q_P95_MS=%lu\n", (unsigned long)q_p95);
    append_line(out, cap, &off, "Q_LOST_15M=%lu\n", (unsigned long)q_lost_pct);
    {
      static const char *kLName[6] = { "MAIN", "T3_1", "T3_2", "T3_3", "TH_1", "TH_2" };
      for (uint8_t li = MODULES_LINK_MAIN_TEMP; li <= MODULES_LINK_TH_2; li++)
      {
        uint8_t valid = 0u;
        uint32_t down = 0u, rec = 0u, last_rec = 0u, worst_rec = 0u;
        if (modules_link_quality_get(li, &valid, &down, &rec, &last_rec, &worst_rec) == 0)
        {
          const char *nm = kLName[(uint8_t)(li - 1u)];
          append_line(out, cap, &off, "Q_%s_V=%u\n", nm, (unsigned)valid);
          append_line(out, cap, &off, "Q_%s_DN=%lu\n", nm, (unsigned long)down);
          append_line(out, cap, &off, "Q_%s_REC=%lu\n", nm, (unsigned long)rec);
          append_line(out, cap, &off, "Q_%s_LASTREC_MS=%lu\n", nm, (unsigned long)last_rec);
          append_line(out, cap, &off, "Q_%s_WORSTREC_MS=%lu\n", nm, (unsigned long)worst_rec);
        }
      }
    }
  }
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
    if (short_mode == 2u)
    {
      uint32_t rs485_recover_count = 0u;
      uint32_t rs485_last_ms = 0u;
      uint8_t rs485_blackout = 0u;
      (void)modules_get_rs485_recover_diag(&rs485_recover_count, &rs485_last_ms, &rs485_blackout);
      append_line(out, cap, &off, "RS485_RECOV=%lu\n", (unsigned long)rs485_recover_count);
      append_line(out, cap, &off, "RS485_RECOV_MS=%lu\n", (unsigned long)rs485_last_ms);
      append_line(out, cap, &off, "RS485_BLACKOUT=%u\n", (unsigned)rs485_blackout);
    }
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
    uint8_t tr_from = modules_boiler_get_last_state_from();
    uint8_t tr_to = modules_boiler_get_last_state_to();
    uint8_t tr_reason = modules_boiler_get_last_transition_reason();
    uint32_t tr_ms = modules_boiler_get_last_transition_ms();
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
    append_line(out, cap, &off, "ST_LAST_MS=%lu\n", (unsigned long)tr_ms);
    append_line(out, cap, &off, "ST_LAST_FROM=%u\n", (unsigned)tr_from);
    append_line(out, cap, &off, "ST_LAST_TO=%u\n", (unsigned)tr_to);
    append_line(out, cap, &off, "ST_LAST_REASON=%s\n", modules_boiler_transition_reason_name(tr_reason));
    append_line(out, cap, &off, "ST_LAST_REASONV=%u\n", (unsigned)tr_reason);

    append_line(out, cap, &off, "SP_TARGET=%s%d.%d\n", (tgt10 < 0) ? "-" : "", at / 10, at % 10);
    append_line(out, cap, &off, "SP_MAX=%s%d.%d\n", (max10 < 0) ? "-" : "", bt / 10, bt % 10);

    append_line(out, cap, &off, "FAN=%u\n", (unsigned)fan);
    append_line(out, cap, &off, "FAN_INHIBIT_MS=%lu\n", (unsigned long)modules_boiler_get_fan_inhibit_rem_ms());
    append_line(out, cap, &off, "TEMP_DEG=%u\n", (unsigned)modules_boiler_get_temp_degraded());
    append_line(out, cap, &off, "START_OK=%u\n", (unsigned)modules_boiler_get_start_interlock_ok());
    append_line(out, cap, &off, "START_BLOCK_REASON=%s\n", modules_boiler_get_current_start_block_reason());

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
        uint8_t flame_shift_en = 0;
        int16_t ab_diff10 = 0;
        int16_t ab_hold_diff10 = 0;
        uint32_t ab_min_ms = 0;
        uint32_t ab_on_ms = 0;
        modules_boiler_ab_get(&ab_en, &ab_diff10, &ab_min_ms, &ab_on_ms);
        modules_boiler_ab_get_hold_diff10(&ab_hold_diff10);
        modules_feeder_shift_get_flame_trigger(&flame_shift_en);
        append_line(out, cap, &off, "ABEN=%u\n", (unsigned)ab_en);
        append_line(out, cap, &off, "ABDIFF10=%d\n", (int)ab_diff10);
        append_line(out, cap, &off, "ABHOLDDIFF10=%d\n", (int)ab_hold_diff10);
        append_line(out, cap, &off, "ABMIN_MS=%lu\n", (unsigned long)ab_min_ms);
        append_line(out, cap, &off, "ABON_MS=%lu\n", (unsigned long)ab_on_ms);
        append_line(out, cap, &off, "FLAME_SHIFT_EN=%u\n", (unsigned)flame_shift_en);
        append_line(out, cap, &off, "ABACT=%u\n", (unsigned)modules_boiler_ab_get_active());
      }
      {
        uint8_t tspr_act = 0u;
        uint8_t tspr_sensor_ok = 0u;
        uint32_t tspr_remain_ms = 0u;
        uint32_t tspr_last_trig_ms = 0u;
        modules_tspr_get_status(&tspr_act, &tspr_sensor_ok, &tspr_remain_ms, &tspr_last_trig_ms);
        append_line(out, cap, &off, "TSPR_STATE=%s\n", modules_tspr_get_state_name());
        append_line(out, cap, &off, "TSPR_ACT=%u\n", (unsigned)tspr_act);
        append_line(out, cap, &off, "TSPR_SENSOR_OK=%u\n", (unsigned)tspr_sensor_ok);
        append_line(out, cap, &off, "TSPR_REMAIN_MS=%lu\n", (unsigned long)tspr_remain_ms);
        append_line(out, cap, &off, "TSPR_LAST_TRIG_MS=%lu\n", (unsigned long)tspr_last_trig_ms);
      }
      {
        uint8_t flame_v = 0u;
        uint8_t flame = 0u;
        uint8_t flame_raw = 0u;
        uint16_t flame_ao = 0u;
        uint16_t flame_up_s = 0u;
        int flame_rc = -1;
        uint32_t flame_okms = 0u;
        (void)modules_get_flame_mb(&flame_v, &flame, &flame_raw, &flame_ao, &flame_up_s, &flame_rc, &flame_okms);
        append_line(out, cap, &off, "FLAME_MB_V=%u\n", (unsigned)flame_v);
        append_line(out, cap, &off, "FLAME_MB=%u\n", (unsigned)flame);
        append_line(out, cap, &off, "FLAME_MB_RAW=%u\n", (unsigned)flame_raw);
        append_line(out, cap, &off, "FLAME_MB_AO=%u\n", (unsigned)flame_ao);
        append_line(out, cap, &off, "FLAME_MB_UP=%u\n", (unsigned)flame_up_s);
        append_line(out, cap, &off, "FLAME_MB_RC=%d\n", flame_rc);
        if (short_mode == 2u)
        {
          append_line(out, cap, &off, "FLAME_MB_OKMS=%lu\n", (unsigned long)flame_okms);
        }
      }

    }

    append_cfg_lines(out, cap, &off);
    append_pump_lines(out, cap, &off);

    if (short_mode == 1u)
      goto send_only_relays; /* do not append the full temperature/DI blocks */
  }




/* Temperatures:
 * D1 = Spaliny
 * D2 = Tunel przĂłd
 * D3 = Tunel Ĺ›rodek
 * Values are formatted as x.y (0.1Â°C). Additionally, aliases are provided.
 */
static const char *kName[3] = { "SPALINY", "TUNEL_PRZOD", "TUNEL_SRODEK" };
static const uint8_t kAddr[3] = { (uint8_t)APP_T3_ADDR1, (uint8_t)APP_T3_ADDR2, (uint8_t)APP_T3_ADDR3 };

for (unsigned idx = 1; idx <= 3; idx++)
{
  int16_t t10 = 0;
  int t3_rc = -1;
  uint32_t t3_okms = 0;
  uint16_t t3_raw = 0u;
  uint8_t t3_mode = 0xFFu;
  uint32_t t3_jrej = 0u;
  uint32_t t3_lrej = 0u;
  uint8_t t3_lp = 0u;
  uint32_t t3_txms = 0u;
  uint32_t t3_rxms = 0u;
  uint32_t t3_isr = 0u;
  int32_t t3_mbrc = -1;
  uint32_t t3_txc = 0u;
  uint32_t t3_rxc = 0u;
  uint32_t t3_okc = 0u;
  uint32_t t3_shortc = 0u;
  uint32_t t3_crcc = 0u;
  uint32_t t3_excc = 0u;
  (void)modules_get_t3_last_rc((uint8_t)idx, &t3_rc);
  (void)modules_get_t3_last_ok_ms((uint8_t)idx, &t3_okms);
  (void)modules_get_t3_signal_diag((uint8_t)idx, &t3_raw, &t3_mode, &t3_jrej, &t3_lrej, &t3_lp);
  (void)modules_get_t3_mbdiag((uint8_t)idx, &t3_txms, &t3_rxms, &t3_isr, &t3_mbrc,
                              &t3_txc, &t3_rxc, &t3_okc, &t3_shortc, &t3_crcc, &t3_excc);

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
    append_line(out, cap, &off, "%s_ADDR=%u\n", kName[idx - 1u], (unsigned)kAddr[idx - 1u]);
    append_line(out, cap, &off, "%s_RC=%d\n", kName[idx - 1u], t3_rc);
    append_line(out, cap, &off, "%s_OKMS=%lu\n", kName[idx - 1u], (unsigned long)t3_okms);
    append_line(out, cap, &off, "%s_RAW=0x%04X\n", kName[idx - 1u], (unsigned)t3_raw);
    append_line(out, cap, &off, "%s_MODE=%u\n", kName[idx - 1u], (unsigned)t3_mode);
    append_line(out, cap, &off, "%s_JREJ=%lu\n", kName[idx - 1u], (unsigned long)t3_jrej);
    append_line(out, cap, &off, "%s_LREJ=%lu\n", kName[idx - 1u], (unsigned long)t3_lrej);
    append_line(out, cap, &off, "%s_LP=%u\n", kName[idx - 1u], (unsigned)t3_lp);
    append_line(out, cap, &off, "%s_MBTXMS=%lu\n", kName[idx - 1u], (unsigned long)t3_txms);
    append_line(out, cap, &off, "%s_MBRXMS=%lu\n", kName[idx - 1u], (unsigned long)t3_rxms);
    append_line(out, cap, &off, "%s_MBISR=0x%08lX\n", kName[idx - 1u], (unsigned long)t3_isr);
    append_line(out, cap, &off, "%s_MBRC=%ld\n", kName[idx - 1u], (long)t3_mbrc);
    append_line(out, cap, &off, "%s_MBTX=%lu\n", kName[idx - 1u], (unsigned long)t3_txc);
    append_line(out, cap, &off, "%s_MBRX=%lu\n", kName[idx - 1u], (unsigned long)t3_rxc);
    append_line(out, cap, &off, "%s_MBOK=%lu\n", kName[idx - 1u], (unsigned long)t3_okc);
    append_line(out, cap, &off, "%s_MBSHORT=%lu\n", kName[idx - 1u], (unsigned long)t3_shortc);
    append_line(out, cap, &off, "%s_MBCRC=%lu\n", kName[idx - 1u], (unsigned long)t3_crcc);
    append_line(out, cap, &off, "%s_MBEXC=%lu\n", kName[idx - 1u], (unsigned long)t3_excc);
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

#if ((APP_DS18_CH_CWU >= 2u) && (APP_DS18_CH_CWU <= 8u))
  {
    int16_t tcwu10 = 0;
    if (modules_get_ds18_temp10((uint8_t)APP_DS18_CH_CWU, &tcwu10) == 0)
    {
      int t_abs = (tcwu10 < 0) ? -tcwu10 : tcwu10;
      append_line(out, cap, &off, "CWU=%s%d.%d\n",
                  (tcwu10 < 0) ? "-" : "",
                  t_abs / 10,
                  t_abs % 10);
    }
    else
    {
      append_line(out, cap, &off, "CWU=NA\n");
    }
  }
#else
  append_line(out, cap, &off, "CWU=NA\n");
#endif

#if ((APP_DS18_CH_ZCWU >= 2u) && (APP_DS18_CH_ZCWU <= 8u))
  {
    int16_t tzcwu10 = 0;
    if (modules_get_ds18_temp10((uint8_t)APP_DS18_CH_ZCWU, &tzcwu10) == 0)
    {
      int t_abs = (tzcwu10 < 0) ? -tzcwu10 : tzcwu10;
      append_line(out, cap, &off, "ZCWU=%s%d.%d\n",
                  (tzcwu10 < 0) ? "-" : "",
                  t_abs / 10,
                  t_abs % 10);
    }
    else
    {
      append_line(out, cap, &off, "ZCWU=NA\n");
    }
  }
#else
  append_line(out, cap, &off, "ZCWU=NA\n");
#endif

  if (short_mode == 2u)
  {
    int ds18_rc = 0;
    uint8_t ds18_fail = 0;
    uint32_t ds18_okms = 0;
    uint8_t ds18_fc = 0u;
    uint8_t ds18_vn = 0u;
    uint32_t ds18_recover = 0u;
    append_line(out, cap, &off, "DS18_V=%u\n", (unsigned)modules_ds18_valid());
    if (modules_get_ds18_diag(&ds18_rc, &ds18_fail, &ds18_okms, &ds18_fc, &ds18_vn, &ds18_recover) == 0)
    {
      append_line(out, cap, &off, "DS18_RC=%d\n", ds18_rc);
      append_line(out, cap, &off, "DS18_FAIL=%u\n", (unsigned)ds18_fail);
      append_line(out, cap, &off, "DS18_OKMS=%lu\n", (unsigned long)ds18_okms);
      append_line(out, cap, &off, "DS18_FC=%u\n", (unsigned)ds18_fc);
      append_line(out, cap, &off, "DS18_VN=%u\n", (unsigned)ds18_vn);
      append_line(out, cap, &off, "DS18_RECOV=%lu\n", (unsigned long)ds18_recover);
    }
    for (uint8_t ch = 1u; ch <= 8u; ch++)
    {
      uint16_t raw = 0u;
      uint32_t lrej = 0u;
      uint8_t lp = 0u;
      uint8_t lpc = 0u;
      if (modules_get_ds18_raw_u16(ch, &raw) == 0)
      {
        append_line(out, cap, &off, "DS18_CH%u_RAW=0x%04X\n", (unsigned)ch, (unsigned)raw);
      }
      else
      {
        append_line(out, cap, &off, "DS18_CH%u_RAW=NA\n", (unsigned)ch);
      }
      if (modules_get_ds18_signal_diag(ch, &lrej, &lp, &lpc) == 0)
      {
        append_line(out, cap, &off, "DS18_CH%u_LREJ=%lu\n", (unsigned)ch, (unsigned long)lrej);
        append_line(out, cap, &off, "DS18_CH%u_LP=%u\n", (unsigned)ch, (unsigned)lp);
        append_line(out, cap, &off, "DS18_CH%u_LPC=%u\n", (unsigned)ch, (unsigned)lpc);
      }
    }
    append_ds18_mbdiag(out, cap, &off);
  }
#else
  /* DS18 wyĹ‚Ä…czone -> publikuj NA, ĹĽeby UI miaĹ‚o staĹ‚e klucze */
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
   * tcp_write() moĹĽe zwrĂłciÄ‡ ERR_MEM (brak pbuf/sndbuf) -> nie zamykamy bez odpowiedzi,
   * tylko dosyĹ‚amy w callbackach on_sent/on_poll.
   */
  netcmd_tx_queue(c, off);
  err_t e = netcmd_tx_flush(c);
  if (e != ERR_OK && e != ERR_MEM)
  {
    /* BĹ‚Ä…d inny niĹĽ pamiÄ™Ä‡ => zamknij, ĹĽeby nie blokowaÄ‡ slotĂłw */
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

static void netcmd_send_cfg(netcmd_conn_t *c)
{
  char *out;
  size_t cap;
  size_t off = 0u;
  if (!c) return;
  out = c->tx;
  cap = sizeof(c->tx);
  out[0] = 0;

  append_line(out, cap, &off, "PROTO=2\n");
  append_line(out, cap, &off, "TS_MS=%lu\n", (unsigned long)sys_now());
  append_cfg_lines(out, cap, &off);
  append_pump_lines(out, cap, &off);

  if (off >= cap) off = cap - 1u;
  out[off] = 0;
  netcmd_tx_queue(c, off);
  {
    err_t e = netcmd_tx_flush(c);
    if (e != ERR_OK && e != ERR_MEM)
    {
      conn_mark_close(c);
      conn_try_close(c);
    }
  }
}

static void netcmd_send_ack(netcmd_conn_t *c, uint8_t ok, const char *cmd, int code, const char *msg)
{
  char *out;
  size_t cap;
  size_t off = 0u;
  if (!c) return;
  out = c->tx;
  cap = sizeof(c->tx);
  out[0] = 0;

  if (ok != 0u)
  {
    append_line(out, cap, &off, "OK CMD=%s CFG_REV=%lu TS_MS=%lu\n",
                (cmd ? cmd : "UNKNOWN"),
                (unsigned long)g_cfg.cfg_rev,
                (unsigned long)sys_now());
  }
  else
  {
    append_line(out, cap, &off, "ERR CODE=%d MSG=%s CMD=%s TS_MS=%lu\n",
                code,
                (msg ? msg : "error"),
                (cmd ? cmd : "UNKNOWN"),
                (unsigned long)sys_now());
  }

  if (off >= cap) off = cap - 1u;
  out[off] = 0;
  netcmd_tx_queue(c, off);
  {
    err_t e = netcmd_tx_flush(c);
    if (e != ERR_OK && e != ERR_MEM)
    {
      conn_mark_close(c);
      conn_try_close(c);
    }
  }
}

static uint8_t netcmd_event_is_feeder(const modules_event_t *e)
{
  const char *name = NULL;
  if (!e) return 0u;
  name = modules_event_code_name(e->code);
  if (!name) return 0u;
  return (uint8_t)((strcmp(name, "feeder_on") == 0) || (strcmp(name, "feeder_off") == 0));
}

static void netcmd_send_events(netcmd_conn_t *c, uint8_t feeder_only, uint16_t req_max)
{
  char *out;
  size_t cap;
  size_t off = 0u;
  uint16_t n = 0u;
  uint16_t picked[NETCMD_GETEVF_DEFAULT_MAX];
  uint16_t picked_n = 0u;
  if (!c) return;
  out = c->tx;
  cap = sizeof(c->tx);
  out[0] = 0;
  n = modules_events_snapshot(g_ev_snap, (uint16_t)(sizeof(g_ev_snap) / sizeof(g_ev_snap[0])));
  if (feeder_only)
  {
    uint16_t limit = req_max;
    if (limit == 0u || limit > NETCMD_GETEVF_DEFAULT_MAX) limit = NETCMD_GETEVF_DEFAULT_MAX;
    for (int32_t i = (int32_t)n - 1; i >= 0 && picked_n < limit; i--)
    {
      if (netcmd_event_is_feeder(&g_ev_snap[i]) != 0u)
      {
        picked[picked_n++] = (uint16_t)i;
      }
    }
  }
  else
  {
    uint16_t limit = req_max;
    if (limit == 0u || limit > NETCMD_GETEV_DEFAULT_MAX) limit = NETCMD_GETEV_DEFAULT_MAX;
    if (n > limit) n = limit;
  }
  append_line(out, cap, &off, "EV_COUNT=%u\n", (unsigned)(feeder_only ? picked_n : n));
  append_line(out, cap, &off, "EV_EMPTY=%u\n", (unsigned)(((feeder_only ? picked_n : n) == 0u) ? 1u : 0u));
  append_line(out, cap, &off, "EV_DROPPED=%lu\n", (unsigned long)modules_events_dropped_count());
  if (feeder_only)
  {
    for (uint16_t i = 0u; i < picked_n; i++)
    {
      const modules_event_t *e = &g_ev_snap[picked[picked_n - 1u - i]];
      append_line(out, cap, &off, "EV%u=%lu,%s,%d,%d\n",
                  (unsigned)i,
                  (unsigned long)e->ts_ms,
                  modules_event_code_name(e->code),
                  (int)e->v1,
                  (int)e->v2);
    }
  }
  else
  {
    const uint16_t start = modules_events_count() > n ? (uint16_t)(modules_events_count() - n) : 0u;
    for (uint16_t i = 0u; i < n; i++)
    {
      const modules_event_t *e = &g_ev_snap[start + i];
      append_line(out, cap, &off, "EV%u=%lu,%s,%d,%d\n",
                  (unsigned)i,
                  (unsigned long)e->ts_ms,
                  modules_event_code_name(e->code),
                  (int)e->v1,
                  (int)e->v2);
    }
  }
  append_line(out, cap, &off, "TS_MS=%lu\n", (unsigned long)sys_now());
  if (off >= cap) off = cap - 1u;
  out[off] = 0;
  netcmd_tx_queue(c, off);
  {
    err_t e = netcmd_tx_flush(c);
    if (e != ERR_OK && e != ERR_MEM)
    {
      conn_mark_close(c);
      conn_try_close(c);
    }
  }
}

static void netcmd_send_ds18_scan(netcmd_conn_t *c)
{
  char *out;
  size_t cap;
  size_t off = 0u;
  uint16_t regs[8];
  const uint8_t fcs[2] = { 3u, 4u };
  const uint16_t starts[2] = { 0u, 1u };

  if (!c) return;
  out = c->tx;
  cap = sizeof(c->tx);
  out[0] = 0;

  for (uint8_t fi = 0u; fi < 2u; fi++)
  {
    for (uint8_t si = 0u; si < 2u; si++)
    {
      const int rc = modules_ds18_probe_frame(fcs[fi], starts[si], regs, 8u);
      append_line(out, cap, &off, "DS18SCAN_FC%u_R%u_RC=%d\n",
                  (unsigned)fcs[fi], (unsigned)starts[si], rc);
      if (rc == 0)
      {
        append_line(out, cap, &off,
                    "DS18SCAN_FC%u_R%u=%04X,%04X,%04X,%04X,%04X,%04X,%04X,%04X\n",
                    (unsigned)fcs[fi], (unsigned)starts[si],
                    (unsigned)regs[0], (unsigned)regs[1], (unsigned)regs[2], (unsigned)regs[3],
                    (unsigned)regs[4], (unsigned)regs[5], (unsigned)regs[6], (unsigned)regs[7]);
      }
    }
  }

  append_line(out, cap, &off, "TS_MS=%lu\n", (unsigned long)sys_now());
  if (off >= cap) off = cap - 1u;
  out[off] = 0;
  netcmd_tx_queue(c, off);
  {
    err_t e = netcmd_tx_flush(c);
    if (e != ERR_OK && e != ERR_MEM)
    {
      conn_mark_close(c);
      conn_try_close(c);
    }
  }
}

static void handle_cmd(netcmd_conn_t *c, const char *line)
{
  if (!c) return;
  if (!line) { netcmd_send_status(c); conn_mark_close(c); return; }

  while (*line == ' ' || *line == '\t' || *line == '\r' || *line == '\n') line++;

  if (strncasecmp(line, "GETCFG", 6) == 0)
  {
    netcmd_send_cfg(c);
    conn_mark_close(c);
    return;
  }
  if (strncasecmp(line, "GETSCH", 6) == 0)
  {
    netcmd_send_cfg(c);
    conn_mark_close(c);
    return;
  }
  if (strncasecmp(line, "GETEVF", 6) == 0)
  {
    const char *p = line + 6;
    unsigned lim = NETCMD_GETEVF_DEFAULT_MAX;
    while (*p == ' ' || *p == '\t') p++;
    if (*p) (void)sscanf(p, "%u", &lim);
    netcmd_send_events(c, 1u, (uint16_t)lim);
    conn_mark_close(c);
    return;
  }
  if (strncasecmp(line, "GETEV", 5) == 0)
  {
    const char *p = line + 5;
    unsigned lim = NETCMD_GETEV_DEFAULT_MAX;
    while (*p == ' ' || *p == '\t') p++;
    if (*p) (void)sscanf(p, "%u", &lim);
    netcmd_send_events(c, 0u, (uint16_t)lim);
    conn_mark_close(c);
    return;
  }
  if (strncasecmp(line, "DS18SCAN", 8) == 0)
  {
    netcmd_send_ds18_scan(c);
    conn_mark_close(c);
    return;
  }
  if (strncasecmp(line, "MBREAD", 6) == 0)
  {
    const char *p = line + 6;
    unsigned addr = 0u, fc = 0u, reg = 0u;
    while (*p == ' ' || *p == '\t') p++;
    if (sscanf(p, "%u %u %u", &addr, &fc, &reg) == 3 &&
        addr >= 1u && addr <= 247u &&
        (fc == 3u || fc == 4u) &&
        reg <= 65535u)
    {
      netcmd_send_mbread(c, (uint8_t)addr, (uint8_t)fc, (uint16_t)reg);
    }
    else
    {
      netcmd_send_ack(c, 0u, "MBREAD", 226, "invalid_mbread_args");
    }
    conn_mark_close(c);
    return;
  }
  if (strncasecmp(line, "MBPROBE", 7) == 0)
  {
    const char *p = line + 7;
    unsigned addr = 0u, fc = 0u, reg = 0u;
    while (*p == ' ' || *p == '\t') p++;
    if (sscanf(p, "%u %u %u", &addr, &fc, &reg) == 3 &&
        addr >= 1u && addr <= 247u &&
        (fc == 3u || fc == 4u) &&
        reg <= 65535u)
    {
      netcmd_send_mbprobe(c, (uint8_t)addr, (uint8_t)fc, (uint16_t)reg);
    }
    else
    {
      netcmd_send_ack(c, 0u, "MBPROBE", 227, "invalid_mbprobe_args");
    }
    conn_mark_close(c);
    return;
  }
  if (strncasecmp(line, "MBBUF", 5) == 0)
  {
    const char *p = line + 5;
    unsigned addr = 0u, fc = 0u, reg = 0u, qty = 0u;
    while (*p == ' ' || *p == '\t') p++;
    if (sscanf(p, "%u %u %u %u", &addr, &fc, &reg, &qty) == 4 &&
        addr >= 1u && addr <= 247u &&
        (fc == 3u || fc == 4u) &&
        reg <= 65535u &&
        qty >= 1u && qty <= 16u)
    {
      netcmd_send_mbbuf(c, (uint8_t)addr, (uint8_t)fc, (uint16_t)reg, (uint16_t)qty);
    }
    else
    {
      netcmd_send_ack(c, 0u, "MBBUF", 228, "invalid_mbbuf_args");
    }
    conn_mark_close(c);
    return;
  }
  if (strncasecmp(line, "MBBITS", 6) == 0)
  {
    const char *p = line + 6;
    unsigned addr = 0u, fc = 0u, bit = 0u, qty = 0u;
    while (*p == ' ' || *p == '\t') p++;
    if (sscanf(p, "%u %u %u %u", &addr, &fc, &bit, &qty) == 4 &&
        addr >= 1u && addr <= 247u &&
        (fc == 1u || fc == 2u) &&
        bit <= 65535u &&
        qty >= 1u && qty <= 32u)
    {
      netcmd_send_mbbits(c, (uint8_t)addr, (uint8_t)fc, (uint16_t)bit, (uint16_t)qty);
    }
    else
    {
      netcmd_send_ack(c, 0u, "MBBITS", 229, "invalid_mbbits_args");
    }
    conn_mark_close(c);
    return;
  }
  if (strncasecmp(line, "THDBG", 5) == 0)
  {
    const char *p = line + 5;
    unsigned idx = 0u;
    while (*p == ' ' || *p == '\t') p++;
    if (sscanf(p, "%u", &idx) == 1 && (idx == 1u || idx == 2u))
    {
      netcmd_send_thdbg(c, (uint8_t)idx);
    }
    else
    {
      netcmd_send_ack(c, 0u, "THDBG", 230, "invalid_thdbg_args");
    }
    conn_mark_close(c);
    return;
  }
  if (strncasecmp(line, "SAVE", 4) == 0)
  {
    if (modules_settings_save_now() == 0)
    {
      cfg_touch();
      netcmd_send_ack(c, 1u, "SAVE", 0, "ok");
    }
    else
    {
      netcmd_send_ack(c, 0u, "SAVE", 231, "persist_failed");
    }
    conn_mark_close(c);
    return;
  }
  if (strncasecmp(line, "LOAD", 4) == 0)
  {
    netcmd_send_cfg(c);
    conn_mark_close(c);
    return;
  }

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
    if (strcmp(modules_boiler_get_last_start_block_reason(), "none") != 0)
      netcmd_send_ack(c, 0u, "START", 101, modules_boiler_get_last_start_block_reason());
    else
      netcmd_send_ack(c, 1u, "START", 0, "ok");
    conn_mark_close(c);
    return;
  }
  if (strncasecmp(line, "STOP", 4) == 0)
  {
    modules_boiler_stop(sys_now());
    cfg_touch();
    netcmd_send_ack(c, 1u, "STOP", 0, "ok");
    conn_mark_close(c);
    return;
  }
  if (strncasecmp(line, "MODE", 4) == 0)
  {
    int ok = 0;
    const char *p = line + 4;
    while (*p == ' ' || *p == '\t') p++;
    if (*p)
    {
      if (strncasecmp(p, "OFF", 3) == 0)      { modules_boiler_set_mode(MODULES_BOILER_MODE_OFF, sys_now()); ok = 1; }
      else if (strncasecmp(p, "AUTO", 4) == 0) { modules_boiler_set_mode(MODULES_BOILER_MODE_AUTO, sys_now()); ok = 1; }
      else if (strncasecmp(p, "MANUAL", 6) == 0) { modules_boiler_set_mode(MODULES_BOILER_MODE_MANUAL, sys_now()); ok = 1; }
      else
      {
        unsigned mv = 0;
        if (parse_uint(p, &mv) == 0)
        {
          if (mv > MODULES_BOILER_MODE_MANUAL) mv = MODULES_BOILER_MODE_OFF;
          modules_boiler_set_mode((uint8_t)mv, sys_now());
          ok = 1;
        }
      }
    }
    if (ok)
    {
      cfg_touch();
      netcmd_send_ack(c, 1u, "MODE", 0, "ok");
    }
    else
    {
      netcmd_send_ack(c, 0u, "MODE", 102, "invalid_mode");
    }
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
      cfg_touch();
      netcmd_send_ack(c, 1u, "ALARM RESET", 0, "ok");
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
        strncasecmp(line, "ABHOLDDIFF10", 12) == 0 || strncasecmp(line, "ABDIFF10", 8) == 0 || strncasecmp(line, "ABEN", 4) == 0)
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
          if (min_ms < 30000u) min_ms = 30000u; /* 30 s */
          if (min_ms > 120000u) min_ms = 120000u; /* 2 min */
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
      if (strncasecmp(line, "ABHOLDDIFF10", 12) == 0)
      {
        p = line + 12;
        while (*p == ' ' || *p == '\t') p++;
        if (*p == '=') { p++; while (*p == ' ' || *p == '\t') p++; }
        if (parse_uint(p, &v) == 0)
        {
          int16_t hold_diff10 = (int16_t)v;
          if (hold_diff10 < 0) hold_diff10 = 0;
          if (hold_diff10 > 1000) hold_diff10 = 1000; /* 100.0°C */
          (void)modules_boiler_ab_set_hold_diff10(hold_diff10);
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
          if (diff10 > 800) diff10 = 800; /* 80.0Â°C */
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
        if (min_ms < 30000u) min_ms = 30000u;
        if (min_ms > 120000u) min_ms = 120000u;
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

  /* Accept: KEY=VALUE for boiler setpoints/config */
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
          if (parse_temp10(v, &t10) == 0 && modules_boiler_set_target10(t10) == 0)
          {
            cfg_touch();
            netcmd_send_ack(c, 1u, "SET TARGET", 0, "ok");
          }
          else
          {
            netcmd_send_ack(c, 0u, "SET TARGET", 201, "invalid_target");
          }
          conn_mark_close(c);
          return;
        }
        if ((klen == 6 && strncasecmp(line, "SP_MAX", 6) == 0) ||
            (klen == 3 && strncasecmp(line, "MAX", 3) == 0))
        {
          if (parse_temp10(v, &t10) == 0 && modules_boiler_set_max10(t10) == 0)
          {
            cfg_touch();
            netcmd_send_ack(c, 1u, "SET MAX", 0, "ok");
          }
          else
          {
            netcmd_send_ack(c, 0u, "SET MAX", 202, "invalid_max");
          }
          conn_mark_close(c);
          return;
        }
        if ((klen == 13 && strncasecmp(line, "PUMP_UNLOCK_T", 13) == 0) ||
            (klen == 16 && strncasecmp(line, "PUMP_UNLOCK_TEMP", 16) == 0))
        {
          if (parse_temp10(v, &t10) == 0 && modules_pump_unlock_temp_set10(t10) == 0)
          {
            cfg_touch();
            netcmd_send_ack(c, 1u, "SET PUMP_UNLOCK_T", 0, "ok");
          }
          else
          {
            netcmd_send_ack(c, 0u, "SET PUMP_UNLOCK_T", 203, "invalid_unlock_temp");
          }
          conn_mark_close(c);
          return;
        }
        if ((klen == 11 && strncasecmp(line, "CWU_PRIO_EN", 11) == 0))
        {
          unsigned vv = 0u;
          if (parse_uint(v, &vv) == 0 && modules_cwu_prio_set_enabled((uint8_t)(vv ? 1u : 0u)) == 0)
          {
            cfg_touch();
            netcmd_send_ack(c, 1u, "SET CWU_PRIO_EN", 0, "ok");
          }
          else
          {
            netcmd_send_ack(c, 0u, "SET CWU_PRIO_EN", 211, "invalid_cwu_prio_en");
          }
          conn_mark_close(c);
          return;
        }
        if ((klen == 13 && strncasecmp(line, "CWU_PRIO_TEMP", 13) == 0))
        {
          if (parse_temp10(v, &t10) == 0 && modules_cwu_prio_set_temp10(t10) == 0)
          {
            cfg_touch();
            netcmd_send_ack(c, 1u, "SET CWU_PRIO_TEMP", 0, "ok");
          }
          else
          {
            netcmd_send_ack(c, 0u, "SET CWU_PRIO_TEMP", 212, "invalid_cwu_prio_temp");
          }
          conn_mark_close(c);
          return;
        }
        if ((klen == 16 && strncasecmp(line, "BURNOUT_SPALINY", 16) == 0))
        {
          if (parse_temp10(v, &t10) == 0 && modules_boiler_set_burnout_spaliny10(t10) == 0)
          {
            cfg_touch();
            netcmd_send_ack(c, 1u, "SET BURNOUT_SPALINY", 0, "ok");
          }
          else
          {
            netcmd_send_ack(c, 0u, "SET BURNOUT_SPALINY", 234, "invalid_burnout_spaliny");
          }
          conn_mark_close(c);
          return;
        }
        if ((klen == 9 && strncasecmp(line, "TSPR_TEMP", 9) == 0))
        {
          if (parse_temp10(v, &t10) == 0 && modules_tspr_set_temp10(t10) == 0)
          {
            cfg_touch();
            netcmd_send_ack(c, 1u, "SET TSPR_TEMP", 0, "ok");
          }
          else
          {
            netcmd_send_ack(c, 0u, "SET TSPR_TEMP", 209, "invalid_tspr_temp");
          }
          conn_mark_close(c);
          return;
        }
        if ((klen == 9 && strncasecmp(line, "TSPR_ON_S", 9) == 0))
        {
          uint32_t on_ms = 0u;
          if (parse_seconds_to_ms(v, 600000u, &on_ms) == 0 && modules_tspr_set_on_ms(on_ms) == 0)
          {
            cfg_touch();
            netcmd_send_ack(c, 1u, "SET TSPR_ON_S", 0, "ok");
          }
          else
          {
            netcmd_send_ack(c, 0u, "SET TSPR_ON_S", 210, "invalid_tspr_on");
          }
          conn_mark_close(c);
          return;
        }
        if ((klen == 12 && strncasecmp(line, "FEED_SHIFT_S", 12) == 0))
        {
          uint32_t on_ms = 0u;
          if (parse_seconds_to_ms(v, 300000u, &on_ms) == 0 && modules_feeder_shift_set_ms(on_ms) == 0)
          {
            cfg_touch();
            netcmd_send_ack(c, 1u, "SET FEED_SHIFT_S", 0, "ok");
          }
          else
          {
            netcmd_send_ack(c, 0u, "SET FEED_SHIFT_S", 211, "invalid_feed_shift");
          }
          conn_mark_close(c);
          return;
        }
        if ((klen == 14 && strncasecmp(line, "FLAME_SHIFT_EN", 14) == 0))
        {
          unsigned u = 0u;
          if (parse_uint(v, &u) == 0 && modules_feeder_shift_set_flame_trigger((uint8_t)(u ? 1u : 0u)) == 0)
          {
            cfg_touch();
            netcmd_send_ack(c, 1u, "SET FLAME_SHIFT_EN", 0, "ok");
          }
          else
          {
            netcmd_send_ack(c, 0u, "SET FLAME_SHIFT_EN", 235, "invalid_flame_shift");
          }
          conn_mark_close(c);
          return;
        }
        if ((klen == 14 && strncasecmp(line, "FEED_ON_WORK_S", 14) == 0) ||
            (klen == 15 && strncasecmp(line, "FEED_OFF_WORK_S", 15) == 0) ||
            (klen == 14 && strncasecmp(line, "FEED_ON_HOLD_S", 14) == 0) ||
            (klen == 15 && strncasecmp(line, "FEED_OFF_HOLD_S", 15) == 0))
        {
          uint32_t won = 0u, woff = 0u, hon = 0u, hoff = 0u, ms = 0u;
          modules_boiler_cycle_get_ms(&won, &woff, &hon, &hoff);
          if (parse_seconds_to_ms(v, (klen == 14 ? 120000u : 600000u), &ms) == 0)
          {
            if (klen == 14 && strncasecmp(line, "FEED_ON_WORK_S", 14) == 0) won = ms;
            else if (klen == 15 && strncasecmp(line, "FEED_OFF_WORK_S", 15) == 0) woff = ms;
            else if (klen == 14 && strncasecmp(line, "FEED_ON_HOLD_S", 14) == 0) hon = ms;
            else hoff = ms;

            if (modules_boiler_cycle_set_ms(won, woff, hon, hoff) == 0)
            {
              cfg_touch();
              netcmd_send_ack(c, 1u, "SET CYCLE", 0, "ok");
            }
            else
            {
              netcmd_send_ack(c, 0u, "SET CYCLE", 226, "invalid_cycle");
            }
          }
          else
          {
            netcmd_send_ack(c, 0u, "SET CYCLE", 226, "invalid_cycle");
          }
          conn_mark_close(c);
          return;
        }
        if ((klen == 9 && strncasecmp(line, "AUTOSTART", 9) == 0) ||
            (klen == 10 && strncasecmp(line, "AUTO_START", 10) == 0))
        {
          unsigned vv = 0u;
          if (parse_uint(v, &vv) == 0)
          {
            modules_boiler_set_autostart((uint8_t)(vv ? 1u : 0u));
            cfg_touch();
            netcmd_send_ack(c, 1u, "SET AUTOSTART", 0, "ok");
          }
          else
          {
            netcmd_send_ack(c, 0u, "SET AUTOSTART", 204, "invalid_autostart");
          }
          conn_mark_close(c);
          return;
        }
        if ((klen == 10 && strncasecmp(line, "TIME_EPOCH", 10) == 0) ||
            (klen == 7 && strncasecmp(line, "EPOCH_S", 7) == 0))
        {
          unsigned vv = 0u;
          if (parse_uint(v, &vv) == 0 && modules_time_sync_epoch((uint32_t)vv, sys_now()) == 0)
          {
            cfg_touch();
            netcmd_send_ack(c, 1u, "SET TIME_EPOCH", 0, "ok");
          }
          else
          {
            netcmd_send_ack(c, 0u, "SET TIME_EPOCH", 205, "invalid_epoch");
          }
          conn_mark_close(c);
          return;
        }
        if ((klen == 6 && strncasecmp(line, "TZ_MIN", 6) == 0) ||
            (klen == 2 && strncasecmp(line, "TZ", 2) == 0))
        {
          int tz = 0;
          if (parse_int(v, &tz) == 0)
          {
            if (tz < -840) tz = -840;
            if (tz > 840) tz = 840;
            modules_time_set_tz_min((int16_t)tz);
            cfg_touch();
            netcmd_send_ack(c, 1u, "SET TZ_MIN", 0, "ok");
          }
          else
          {
            netcmd_send_ack(c, 0u, "SET TZ_MIN", 206, "invalid_tz");
          }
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
          if (modules_set_relay16((uint8_t)idx, (uint8_t)(v ? 1u : 0u)) == 0)
          {
            cfg_touch();
            netcmd_send_ack(c, 1u, "SET RELAY", 0, "ok");
          }
          else
          {
            netcmd_send_ack(c, 0u, "SET RELAY", 207, "relay_write_failed");
          }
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
      if (parse_temp10(q, &t10) == 0 && modules_boiler_set_target10(t10) == 0)
      {
        cfg_touch();
        netcmd_send_ack(c, 1u, "SET TARGET", 0, "ok");
      }
      else
      {
        netcmd_send_ack(c, 0u, "SET TARGET", 201, "invalid_target");
      }
      conn_mark_close(c);
      return;
    }
    /* SET MAX <temp> / SET SP_MAX <temp> */
    if (strncasecmp(p, "MAX", 3) == 0 || strncasecmp(p, "SP_MAX", 6) == 0)
    {
      const char *q = p;
      while (*q && *q != ' ' && *q != '\t') q++;
      int16_t t10 = 0;
      if (parse_temp10(q, &t10) == 0 && modules_boiler_set_max10(t10) == 0)
      {
        cfg_touch();
        netcmd_send_ack(c, 1u, "SET MAX", 0, "ok");
      }
      else
      {
        netcmd_send_ack(c, 0u, "SET MAX", 202, "invalid_max");
      }
      conn_mark_close(c);
      return;
    }
    /* SET FEED_*_S <seconds> (0.1s resolution) */
    if (strncasecmp(p, "FEED_ON_WORK_S", 14) == 0 ||
        strncasecmp(p, "FEED_OFF_WORK_S", 15) == 0 ||
        strncasecmp(p, "FEED_ON_HOLD_S", 14) == 0 ||
        strncasecmp(p, "FEED_OFF_HOLD_S", 15) == 0)
    {
      const char *q = p;
      uint32_t won = 0u, woff = 0u, hon = 0u, hoff = 0u, ms = 0u;
      uint8_t is_on_key = 0u;

      modules_boiler_cycle_get_ms(&won, &woff, &hon, &hoff);

      while (*q && *q != ' ' && *q != '\t') q++;
      while (*q == ' ' || *q == '\t') q++;
      if (*q == '=') { q++; while (*q == ' ' || *q == '\t') q++; }

      is_on_key = (uint8_t)((strncasecmp(p, "FEED_ON_WORK_S", 14) == 0 ||
                             strncasecmp(p, "FEED_ON_HOLD_S", 14) == 0) ? 1u : 0u);
      if (parse_seconds_to_ms(q, is_on_key ? 120000u : 600000u, &ms) == 0)
      {
        if (strncasecmp(p, "FEED_ON_WORK_S", 14) == 0) won = ms;
        else if (strncasecmp(p, "FEED_OFF_WORK_S", 15) == 0) woff = ms;
        else if (strncasecmp(p, "FEED_ON_HOLD_S", 14) == 0) hon = ms;
        else hoff = ms;

        if (modules_boiler_cycle_set_ms(won, woff, hon, hoff) == 0)
        {
          cfg_touch();
          netcmd_send_ack(c, 1u, "SET CYCLE", 0, "ok");
        }
        else
        {
          netcmd_send_ack(c, 0u, "SET CYCLE", 226, "invalid_cycle");
        }
      }
      else
      {
        netcmd_send_ack(c, 0u, "SET CYCLE", 226, "invalid_cycle");
      }
      conn_mark_close(c);
      return;
    }
    /* SET MODE <OFF|AUTO|MANUAL> */
    if (strncasecmp(p, "MODE", 4) == 0)
    {
      const char *q = p + 4;
      while (*q == ' ' || *q == '\t') q++;
      if (strncasecmp(q, "OFF", 3) == 0)      { modules_boiler_set_mode(MODULES_BOILER_MODE_OFF, sys_now()); cfg_touch(); netcmd_send_ack(c, 1u, "MODE", 0, "ok"); }
      else if (strncasecmp(q, "AUTO", 4) == 0) { modules_boiler_set_mode(MODULES_BOILER_MODE_AUTO, sys_now()); cfg_touch(); netcmd_send_ack(c, 1u, "MODE", 0, "ok"); }
      else if (strncasecmp(q, "MANUAL", 6) == 0) { modules_boiler_set_mode(MODULES_BOILER_MODE_MANUAL, sys_now()); cfg_touch(); netcmd_send_ack(c, 1u, "MODE", 0, "ok"); }
      else { netcmd_send_ack(c, 0u, "MODE", 102, "invalid_mode"); }
      conn_mark_close(c);
      return;
    }
    /* SET AUTOSTART 0/1 */
    if (strncasecmp(p, "AUTOSTART", 9) == 0 || strncasecmp(p, "AUTO_START", 10) == 0)
    {
      const char *q = p;
      unsigned vv = 0u;
      while (*q && *q != ' ' && *q != '\t') q++;
      while (*q == ' ' || *q == '\t') q++;
      if (*q == '=') { q++; while (*q == ' ' || *q == '\t') q++; }
      if (parse_uint(q, &vv) == 0)
      {
        modules_boiler_set_autostart((uint8_t)(vv ? 1u : 0u));
        cfg_touch();
        netcmd_send_ack(c, 1u, "SET AUTOSTART", 0, "ok");
      }
      else
      {
        netcmd_send_ack(c, 0u, "SET AUTOSTART", 204, "invalid_autostart");
      }
      conn_mark_close(c);
      return;
    }
    if (strncasecmp(p, "ABEN", 4) == 0 || strncasecmp(p, "ABHOLDDIFF10", 12) == 0 || strncasecmp(p, "ABDIFF10", 8) == 0 ||
        strncasecmp(p, "ABMIN_MS", 8) == 0 || strncasecmp(p, "ABON_MS", 7) == 0)
    {
      uint8_t cur_en = 0u;
      int16_t cur_diff10 = 0;
      uint32_t cur_min_ms = 0u;
      uint32_t cur_on_ms = 0u;
      unsigned v = 0u;
      const char *q = p;
      modules_boiler_ab_get(&cur_en, &cur_diff10, &cur_min_ms, &cur_on_ms);
      while (*q && *q != ' ' && *q != '\t') q++;
      while (*q == ' ' || *q == '\t') q++;
      if (*q == '=') { q++; while (*q == ' ' || *q == '\t') q++; }
      if (parse_uint(q, &v) != 0)
      {
        netcmd_send_ack(c, 0u, "SET AB", 208, "invalid_ab_value");
        conn_mark_close(c);
        return;
      }

      if (strncasecmp(p, "ABEN", 4) == 0)
      {
        modules_boiler_ab_set((uint8_t)(v ? 1u : 0u), cur_diff10, cur_min_ms, cur_on_ms);
      }
      else if (strncasecmp(p, "ABHOLDDIFF10", 12) == 0)
      {
        int16_t hold_diff10 = (int16_t)v;
        if (hold_diff10 < 0) hold_diff10 = 0;
        if (hold_diff10 > 1000) hold_diff10 = 1000;
        modules_boiler_ab_set_hold_diff10(hold_diff10);
      }
      else if (strncasecmp(p, "ABDIFF10", 8) == 0)
      {
        int16_t diff10 = (int16_t)v;
        if (diff10 < 0) diff10 = 0;
        if (diff10 > 800) diff10 = 800;
        modules_boiler_ab_set(cur_en, diff10, cur_min_ms, cur_on_ms);
      }
      else if (strncasecmp(p, "ABMIN_MS", 8) == 0)
      {
        uint32_t min_ms = (uint32_t)v;
        if (min_ms > 600000u) min_ms = 600000u;
        modules_boiler_ab_set(cur_en, cur_diff10, min_ms, cur_on_ms);
      }
      else
      {
        uint32_t on_ms = (uint32_t)v;
        if (on_ms > 60000u) on_ms = 60000u;
        modules_boiler_ab_set(cur_en, cur_diff10, cur_min_ms, on_ms);
      }
      cfg_touch();
      netcmd_send_ack(c, 1u, "SET AB", 0, "ok");
      conn_mark_close(c);
      return;
    }
    if (strncasecmp(p, "CWU_PRIO_EN", 11) == 0 ||
        strncasecmp(p, "CWU_PRIO_TEMP", 13) == 0 ||
        strncasecmp(p, "BURNOUT_SPALINY", 16) == 0)
    {
      const char *q = p;
      int16_t cwu_prio_temp10 = 0;
      int16_t burnout_spaliny10 = 0;
      unsigned vv = 0u;
      while (*q && *q != ' ' && *q != '\t') q++;
      while (*q == ' ' || *q == '\t') q++;
      if (*q == '=') { q++; while (*q == ' ' || *q == '\t') q++; }
      if (strncasecmp(p, "CWU_PRIO_EN", 11) == 0)
      {
        if (parse_uint(q, &vv) == 0 && modules_cwu_prio_set_enabled((uint8_t)(vv ? 1u : 0u)) == 0)
        {
          cfg_touch();
          netcmd_send_ack(c, 1u, "SET CWU_PRIO_EN", 0, "ok");
        }
        else
        {
          netcmd_send_ack(c, 0u, "SET CWU_PRIO_EN", 211, "invalid_cwu_prio_en");
        }
      }
      else if (strncasecmp(p, "CWU_PRIO_TEMP", 13) == 0)
      {
        if (parse_temp10(q, &cwu_prio_temp10) == 0 && modules_cwu_prio_set_temp10(cwu_prio_temp10) == 0)
        {
          cfg_touch();
          netcmd_send_ack(c, 1u, "SET CWU_PRIO_TEMP", 0, "ok");
        }
        else
        {
          netcmd_send_ack(c, 0u, "SET CWU_PRIO_TEMP", 212, "invalid_cwu_prio_temp");
        }
      }
      else
      {
        if (parse_temp10(q, &burnout_spaliny10) == 0 && modules_boiler_set_burnout_spaliny10(burnout_spaliny10) == 0)
        {
          cfg_touch();
          netcmd_send_ack(c, 1u, "SET BURNOUT_SPALINY", 0, "ok");
        }
        else
        {
          netcmd_send_ack(c, 0u, "SET BURNOUT_SPALINY", 234, "invalid_burnout_spaliny");
        }
      }
      conn_mark_close(c);
      return;
    }
    if (strncasecmp(p, "TSPR_TEMP", 9) == 0 ||
        strncasecmp(p, "TSPR_ON_S", 9) == 0 ||
        strncasecmp(p, "FEED_SHIFT_S", 12) == 0 ||
        strncasecmp(p, "FLAME_SHIFT_EN", 14) == 0)
    {
      const char *q = p;
      int16_t tspr_temp10 = 0;
      uint32_t tspr_on_ms = 0u;
      uint32_t feeder_shift_ms = 0u;
      unsigned flame_shift_en = 0u;
      while (*q && *q != ' ' && *q != '\t') q++;
      while (*q == ' ' || *q == '\t') q++;
      if (*q == '=') { q++; while (*q == ' ' || *q == '\t') q++; }
      if (strncasecmp(p, "TSPR_TEMP", 9) == 0)
      {
        if (parse_temp10(q, &tspr_temp10) == 0 && modules_tspr_set_temp10(tspr_temp10) == 0)
        {
          cfg_touch();
          netcmd_send_ack(c, 1u, "SET TSPR_TEMP", 0, "ok");
        }
        else
        {
          netcmd_send_ack(c, 0u, "SET TSPR_TEMP", 209, "invalid_tspr_temp");
        }
      }
      else if (strncasecmp(p, "TSPR_ON_S", 9) == 0)
      {
        if (parse_seconds_to_ms(q, 600000u, &tspr_on_ms) == 0 && modules_tspr_set_on_ms(tspr_on_ms) == 0)
        {
          cfg_touch();
          netcmd_send_ack(c, 1u, "SET TSPR_ON_S", 0, "ok");
        }
        else
        {
          netcmd_send_ack(c, 0u, "SET TSPR_ON_S", 210, "invalid_tspr_on");
        }
      }
      else if (strncasecmp(p, "FLAME_SHIFT_EN", 14) == 0)
      {
        if (parse_uint(q, &flame_shift_en) == 0 && modules_feeder_shift_set_flame_trigger((uint8_t)(flame_shift_en ? 1u : 0u)) == 0)
        {
          cfg_touch();
          netcmd_send_ack(c, 1u, "SET FLAME_SHIFT_EN", 0, "ok");
        }
        else
        {
          netcmd_send_ack(c, 0u, "SET FLAME_SHIFT_EN", 235, "invalid_flame_shift");
        }
      }
      else
      {
        if (parse_seconds_to_ms(q, 300000u, &feeder_shift_ms) == 0 && modules_feeder_shift_set_ms(feeder_shift_ms) == 0)
        {
          cfg_touch();
          netcmd_send_ack(c, 1u, "SET FEED_SHIFT_S", 0, "ok");
        }
        else
        {
          netcmd_send_ack(c, 0u, "SET FEED_SHIFT_S", 211, "invalid_feed_shift");
        }
      }
      conn_mark_close(c);
      return;
    }
    /* SET START / SET STOP */
    if (strncasecmp(p, "START", 5) == 0)
    {
      modules_boiler_start(sys_now());
      if (strcmp(modules_boiler_get_last_start_block_reason(), "none") != 0)
        netcmd_send_ack(c, 0u, "START", 101, modules_boiler_get_last_start_block_reason());
      else
      {
        cfg_touch();
        netcmd_send_ack(c, 1u, "START", 0, "ok");
      }
      conn_mark_close(c);
      return;
    }
    if (strncasecmp(p, "STOP", 4) == 0)
    {
      modules_boiler_stop(sys_now());
      cfg_touch();
      netcmd_send_ack(c, 1u, "STOP", 0, "ok");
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
        cfg_touch();
        netcmd_send_ack(c, 1u, "ALARM RESET", 0, "ok");
        conn_mark_close(c);
        return;
      }
    }

    if (strncasecmp(p, "PUMP_INTENT", 11) == 0)
    {
      const char *q = p + 11;
      char key[24];
      size_t ki = 0u;
      unsigned v = 0u;
      uint8_t pump_key = 0u;
      memset(key, 0, sizeof(key));

      while (*q == ' ' || *q == '\t') q++;
      while (*q && *q != ' ' && *q != '\t' && *q != '=' && ki < (sizeof(key) - 1u))
      {
        key[ki++] = *q++;
      }
      while (*q == ' ' || *q == '\t') q++;
      if (*q == '=') { q++; while (*q == ' ' || *q == '\t') q++; }

      if (parse_pump_key(key, &pump_key) == 0 && parse_uint(q, &v) == 0)
      {
        if (modules_pump_intent_set(pump_key, (uint8_t)(v ? 1u : 0u)) == 0)
        {
          cfg_touch();
          netcmd_send_ack(c, 1u, "SET PUMP_INTENT", 0, "ok");
        }
        else
        {
          netcmd_send_ack(c, 0u, "SET PUMP_INTENT", 209, "pump_intent_rejected");
        }
      }
      else
      {
        netcmd_send_ack(c, 0u, "SET PUMP_INTENT", 210, "invalid_pump_intent");
      }
      conn_mark_close(c);
      return;
    }

    if (strncasecmp(p, "PROFILE", 7) == 0)
    {
      const char *q = p + 7;
      uint8_t prof = modules_profile_get_active();
      while (*q == ' ' || *q == '\t') q++;
      if (cfg_parse_profile(q, &prof) == 0 && modules_profile_set_active(prof, MODULES_PROFILE_SOURCE_MANUAL) == 0)
      {
        cfg_touch();
        netcmd_send_ack(c, 1u, "SET PROFILE", 0, "ok");
      }
      else
      {
        netcmd_send_ack(c, 0u, "SET PROFILE", 211, "invalid_profile");
      }
      conn_mark_close(c);
      return;
    }

    if (strncasecmp(p, "SCH_EN", 6) == 0)
    {
      const char *q = p + 6;
      unsigned v = 0u;
      while (*q == ' ' || *q == '\t') q++;
      if (*q == '=') { q++; while (*q == ' ' || *q == '\t') q++; }
      if (parse_uint(q, &v) == 0)
      {
        modules_schedule_set_enabled((uint8_t)(v ? 1u : 0u));
        cfg_touch();
        netcmd_send_ack(c, 1u, "SET SCH_EN", 0, "ok");
      }
      else
      {
        netcmd_send_ack(c, 0u, "SET SCH_EN", 212, "invalid_schedule_enable");
      }
      conn_mark_close(c);
      return;
    }

    if (strncasecmp(p, "SCH_SLOT", 8) == 0)
    {
      const char *q = p + 8;
      unsigned idx = 0u;
      uint16_t minute_of_day = 0u;
      char hm_s[16];
      char prof_s[16];
      uint8_t prof = 0u;
      memset(hm_s, 0, sizeof(hm_s));
      memset(prof_s, 0, sizeof(prof_s));
      while (*q == ' ' || *q == '\t') q++;

      if (sscanf(q, "%u %15s %15s", &idx, hm_s, prof_s) >= 3)
      {
        if (idx >= 1u && idx <= 3u &&
            parse_hhmm(hm_s, &minute_of_day) == 0 &&
            cfg_parse_profile(prof_s, &prof) == 0)
        {
          if (modules_schedule_slot_set((uint8_t)idx, minute_of_day, prof) == 0)
          {
            cfg_touch();
            netcmd_send_ack(c, 1u, "SET SCH_SLOT", 0, "ok");
          }
          else
          {
            netcmd_send_ack(c, 0u, "SET SCH_SLOT", 213, "schedule_slot_rejected");
          }
          conn_mark_close(c);
          return;
        }
      }
      netcmd_send_ack(c, 0u, "SET SCH_SLOT", 214, "invalid_schedule_slot");
      conn_mark_close(c);
      return;
    }

    if (strncasecmp(p, "VFD_RS485", 9) == 0 || strncasecmp(p, "VFD_MB", 6) == 0)
    {
      const char *q = p;
      unsigned addr = 0u;
      unsigned run_reg = 0u;
      unsigned freq_reg = 0u;
      unsigned run_on = 0u;
      unsigned run_off = 0u;
      unsigned hz10 = 0u;
      unsigned scale10 = 1000u; /* default: 0.01 Hz register units */
      int n = 0;

      while (*q && *q != ' ' && *q != '\t') q++;
      while (*q == ' ' || *q == '\t') q++;
      if (*q == '=') { q++; while (*q == ' ' || *q == '\t') q++; }

      n = sscanf(q, "%u %u %u %u %u %u %u",
                 &addr, &run_reg, &freq_reg, &run_on, &run_off, &hz10, &scale10);
      if (n >= 6)
      {
        if (n < 7) scale10 = 1000u;
        if (addr >= 1u && addr <= 247u &&
            run_reg <= 65535u && freq_reg <= 65535u &&
            run_on <= 65535u && run_off <= 65535u &&
            hz10 <= 1000u &&
            scale10 >= 1u && scale10 <= 10000u)
        {
          const int rc = modules_vfd_set_modbus((uint8_t)addr,
                                                (uint16_t)run_reg,
                                                (uint16_t)freq_reg,
                                                (uint16_t)run_on,
                                                (uint16_t)run_off,
                                                (uint16_t)hz10,
                                                (uint16_t)scale10);
          if (rc == 0)
          {
            netcmd_send_ack(c, 1u, "SET VFD_RS485", 0, "ok");
          }
          else
          {
            netcmd_send_ack(c, 0u, "SET VFD_RS485", 223, "vfd_write_failed");
          }
        }
        else
        {
          netcmd_send_ack(c, 0u, "SET VFD_RS485", 224, "invalid_vfd_args");
        }
      }
      else
      {
        netcmd_send_ack(c, 0u, "SET VFD_RS485", 225, "invalid_vfd_format");
      }
      conn_mark_close(c);
      return;
    }

    if (strncasecmp(p, "SPEED_CWU_EN", 12) == 0)
    {
      const char *q = p + 12;
      unsigned v = 0u;
      uint8_t en = 0u, ab_force = 0u, auto_off_lt_cwu = 0u;
      uint16_t hz10 = 0u;
      while (*q == ' ' || *q == '\t') q++;
      if (*q == '=') { q++; while (*q == ' ' || *q == '\t') q++; }
      if (parse_uint(q, &v) == 0)
      {
        modules_speed_cwu_get(&en, &hz10, &ab_force, &auto_off_lt_cwu);
        if (modules_speed_cwu_set((uint8_t)(v ? 1u : 0u), hz10, ab_force, auto_off_lt_cwu) == 0)
        {
          cfg_touch();
          netcmd_send_ack(c, 1u, "SET SPEED_CWU_EN", 0, "ok");
        }
        else
        {
          netcmd_send_ack(c, 0u, "SET SPEED_CWU_EN", 215, "speed_cwu_rejected");
        }
      }
      else
      {
        netcmd_send_ack(c, 0u, "SET SPEED_CWU_EN", 216, "invalid_speed_cwu_en");
      }
      conn_mark_close(c);
      return;
    }

    if (strncasecmp(p, "SPEED_CWU_FAN_HZ", 16) == 0)
    {
      const char *q = p + 16;
      int16_t hz10 = 0;
      uint8_t en = 0u, ab_force = 0u, auto_off_lt_cwu = 0u;
      uint16_t old_hz10 = 0u;
      while (*q == ' ' || *q == '\t') q++;
      if (*q == '=') { q++; while (*q == ' ' || *q == '\t') q++; }
      if (parse_temp10(q, &hz10) == 0)
      {
        if (hz10 < 0) hz10 = 0;
        if (hz10 > 1000) hz10 = 1000;
        modules_speed_cwu_get(&en, &old_hz10, &ab_force, &auto_off_lt_cwu);
        if (modules_speed_cwu_set(en, (uint16_t)hz10, ab_force, auto_off_lt_cwu) == 0)
        {
          cfg_touch();
          netcmd_send_ack(c, 1u, "SET SPEED_CWU_FAN_HZ", 0, "ok");
        }
        else
        {
          netcmd_send_ack(c, 0u, "SET SPEED_CWU_FAN_HZ", 217, "speed_cwu_rejected");
        }
      }
      else
      {
        netcmd_send_ack(c, 0u, "SET SPEED_CWU_FAN_HZ", 218, "invalid_speed_cwu_fan_hz");
      }
      conn_mark_close(c);
      return;
    }

    if (strncasecmp(p, "SPEED_CWU_AB_FORCE", 18) == 0)
    {
      const char *q = p + 18;
      unsigned v = 0u;
      uint8_t en = 0u, ab_force = 0u, auto_off_lt_cwu = 0u;
      uint16_t hz10 = 0u;
      while (*q == ' ' || *q == '\t') q++;
      if (*q == '=') { q++; while (*q == ' ' || *q == '\t') q++; }
      if (parse_uint(q, &v) == 0)
      {
        modules_speed_cwu_get(&en, &hz10, &ab_force, &auto_off_lt_cwu);
        if (modules_speed_cwu_set(en, hz10, (uint8_t)(v ? 1u : 0u), auto_off_lt_cwu) == 0)
        {
          cfg_touch();
          netcmd_send_ack(c, 1u, "SET SPEED_CWU_AB_FORCE", 0, "ok");
        }
        else
        {
          netcmd_send_ack(c, 0u, "SET SPEED_CWU_AB_FORCE", 219, "speed_cwu_rejected");
        }
      }
      else
      {
        netcmd_send_ack(c, 0u, "SET SPEED_CWU_AB_FORCE", 220, "invalid_speed_cwu_ab_force");
      }
      conn_mark_close(c);
      return;
    }

    if (strncasecmp(p, "SPEED_CWU_AUTO_OFF_LT_CWU", 25) == 0)
    {
      const char *q = p + 25;
      unsigned v = 0u;
      uint8_t en = 0u, ab_force = 0u, auto_off_lt_cwu = 0u;
      uint16_t hz10 = 0u;
      while (*q == ' ' || *q == '\t') q++;
      if (*q == '=') { q++; while (*q == ' ' || *q == '\t') q++; }
      if (parse_uint(q, &v) == 0)
      {
        modules_speed_cwu_get(&en, &hz10, &ab_force, &auto_off_lt_cwu);
        if (modules_speed_cwu_set(en, hz10, ab_force, (uint8_t)(v ? 1u : 0u)) == 0)
        {
          cfg_touch();
          netcmd_send_ack(c, 1u, "SET SPEED_CWU_AUTO_OFF_LT_CWU", 0, "ok");
        }
        else
        {
          netcmd_send_ack(c, 0u, "SET SPEED_CWU_AUTO_OFF_LT_CWU", 221, "speed_cwu_rejected");
        }
      }
      else
      {
        netcmd_send_ack(c, 0u, "SET SPEED_CWU_AUTO_OFF_LT_CWU", 222, "invalid_speed_cwu_auto_off");
      }
      conn_mark_close(c);
      return;
    }

    if (strncasecmp(p, "FAN_EN", 6) == 0)
    {
      const char *q = p + 6;
      unsigned v = 0u;
      while (*q == ' ' || *q == '\t') q++;
      if (*q == '=') { q++; while (*q == ' ' || *q == '\t') q++; }
      if (parse_uint(q, &v) == 0 && netcmd_boiler_set_fan_cfg_field(0u, 0, v) == 0)
      {
        cfg_touch();
        netcmd_send_ack(c, 1u, "SET FAN_EN", 0, "ok");
      }
      else
      {
        netcmd_send_ack(c, 0u, "SET FAN_EN", 230, "invalid_fan_en");
      }
      conn_mark_close(c);
      return;
    }

    if (strncasecmp(p, "FAN_MAX_HZ", 10) == 0)
    {
      const char *q = p + 10;
      int16_t hz10 = 0;
      while (*q == ' ' || *q == '\t') q++;
      if (*q == '=') { q++; while (*q == ' ' || *q == '\t') q++; }
      if (parse_temp10(q, &hz10) == 0 && hz10 >= 0 &&
          netcmd_boiler_set_fan_cfg_field(1u, hz10, (uint32_t)hz10) == 0)
      {
        cfg_touch();
        netcmd_send_ack(c, 1u, "SET FAN_MAX_HZ", 0, "ok");
      }
      else
      {
        netcmd_send_ack(c, 0u, "SET FAN_MAX_HZ", 231, "invalid_fan_max_hz");
      }
      conn_mark_close(c);
      return;
    }

    if (strncasecmp(p, "FAN_DELTAS", 10) == 0)
    {
      const char *q = p + 10;
      int16_t hi10 = 0, mid10 = 0, lo10 = 0;
      while (*q == ' ' || *q == '\t') q++;
      if (*q == '=') { q++; while (*q == ' ' || *q == '\t') q++; }
      {
        char hi_s[16] = {0}, mid_s[16] = {0}, lo_s[16] = {0};
        if (sscanf(q, "%15s %15s %15s", hi_s, mid_s, lo_s) == 3 &&
            parse_temp10(hi_s, &hi10) == 0 &&
            parse_temp10(mid_s, &mid10) == 0 &&
            parse_temp10(lo_s, &lo10) == 0 &&
            hi10 >= 0 && mid10 >= 0 && lo10 >= 0 &&
            modules_boiler_set_fan_thresholds10(hi10, mid10, lo10) == 0)
        {
          cfg_touch();
          netcmd_send_ack(c, 1u, "SET FAN_DELTAS", 0, "ok");
        }
        else
        {
          netcmd_send_ack(c, 0u, "SET FAN_DELTAS", 232, "invalid_fan_deltas");
        }
      }
      conn_mark_close(c);
      return;
    }

    if (strncasecmp(p, "FAN_DELTA_HI", 12) == 0 ||
        strncasecmp(p, "FAN_DELTA_MID", 13) == 0 ||
        strncasecmp(p, "FAN_DELTA_LO", 12) == 0)
    {
      const char *q = p + ((strncasecmp(p, "FAN_DELTA_MID", 13) == 0) ? 13 : 12);
      int16_t delta10 = 0;
      uint8_t field_id = (uint8_t)(strncasecmp(p, "FAN_DELTA_HI", 12) == 0 ? 2u :
                                   (strncasecmp(p, "FAN_DELTA_MID", 13) == 0 ? 3u : 4u));
      const char *cmd_name = (field_id == 2u) ? "SET FAN_DELTA_HI" :
                             (field_id == 3u) ? "SET FAN_DELTA_MID" : "SET FAN_DELTA_LO";
      while (*q == ' ' || *q == '\t') q++;
      if (*q == '=') { q++; while (*q == ' ' || *q == '\t') q++; }
      if (parse_temp10(q, &delta10) == 0 && delta10 >= 0 &&
          netcmd_boiler_set_fan_cfg_field(field_id, delta10, (uint32_t)delta10) == 0)
      {
        cfg_touch();
        netcmd_send_ack(c, 1u, cmd_name, 0, "ok");
      }
      else
      {
        netcmd_send_ack(c, 0u, cmd_name, 232, "invalid_fan_delta");
      }
      conn_mark_close(c);
      return;
    }

    if (strncasecmp(p, "FAN_PURGE_PCT", 13) == 0 ||
        strncasecmp(p, "FAN_IGN_PCT", 11) == 0 ||
        strncasecmp(p, "FAN_HI_PCT", 10) == 0 ||
        strncasecmp(p, "FAN_MID_PCT", 11) == 0 ||
        strncasecmp(p, "FAN_LO_PCT", 10) == 0 ||
        strncasecmp(p, "FAN_HOLD_PCT", 12) == 0 ||
        strncasecmp(p, "FAN_BURNOUT_PCT", 15) == 0)
    {
      const char *q = p;
      unsigned pct = 0u;
      uint8_t field_id = 0u;
      const char *cmd_name = "SET FAN_PCT";
      if (strncasecmp(p, "FAN_PURGE_PCT", 13) == 0) { q = p + 13; field_id = 5u; cmd_name = "SET FAN_PURGE_PCT"; }
      else if (strncasecmp(p, "FAN_IGN_PCT", 11) == 0) { q = p + 11; field_id = 6u; cmd_name = "SET FAN_IGN_PCT"; }
      else if (strncasecmp(p, "FAN_HI_PCT", 10) == 0) { q = p + 10; field_id = 7u; cmd_name = "SET FAN_HI_PCT"; }
      else if (strncasecmp(p, "FAN_MID_PCT", 11) == 0) { q = p + 11; field_id = 8u; cmd_name = "SET FAN_MID_PCT"; }
      else if (strncasecmp(p, "FAN_LO_PCT", 10) == 0) { q = p + 10; field_id = 9u; cmd_name = "SET FAN_LO_PCT"; }
      else if (strncasecmp(p, "FAN_HOLD_PCT", 12) == 0) { q = p + 12; field_id = 10u; cmd_name = "SET FAN_HOLD_PCT"; }
      else if (strncasecmp(p, "FAN_BURNOUT_PCT", 15) == 0) { q = p + 15; field_id = 11u; cmd_name = "SET FAN_BURNOUT_PCT"; }
      while (*q == ' ' || *q == '\t') q++;
      if (*q == '=') { q++; while (*q == ' ' || *q == '\t') q++; }
      if (parse_uint(q, &pct) == 0 && netcmd_boiler_set_fan_cfg_field(field_id, (int32_t)pct, pct) == 0)
      {
        cfg_touch();
        netcmd_send_ack(c, 1u, cmd_name, 0, "ok");
      }
      else
      {
        netcmd_send_ack(c, 0u, cmd_name, 233, "invalid_fan_pct");
      }
      conn_mark_close(c);
      return;
    }

    if (strncasecmp(p, "PUMP_UNLOCK_T", 13) == 0 || strncasecmp(p, "PUMP_UNLOCK_TEMP", 16) == 0)
    {
      const char *q = p;
      int16_t t10 = 0;
      while (*q && *q != ' ' && *q != '\t') q++;
      while (*q == ' ' || *q == '\t') q++;
      if (*q == '=') { q++; while (*q == ' ' || *q == '\t') q++; }
      if (parse_temp10(q, &t10) == 0)
      {
        if (modules_pump_unlock_temp_set10(t10) == 0)
        {
          cfg_touch();
          netcmd_send_ack(c, 1u, "SET PUMP_UNLOCK_T", 0, "ok");
        }
        else
        {
          netcmd_send_ack(c, 0u, "SET PUMP_UNLOCK_T", 203, "invalid_unlock_temp");
        }
      }
      else
      {
        netcmd_send_ack(c, 0u, "SET PUMP_UNLOCK_T", 203, "invalid_unlock_temp");
      }
      conn_mark_close(c);
      return;
    }

    if (strncasecmp(p, "TIME_EPOCH", 10) == 0 || strncasecmp(p, "EPOCH_S", 7) == 0)
    {
      const char *q = p;
      unsigned vv = 0u;
      while (*q && *q != ' ' && *q != '\t') q++;
      while (*q == ' ' || *q == '\t') q++;
      if (*q == '=') { q++; while (*q == ' ' || *q == '\t') q++; }
      if (parse_uint(q, &vv) == 0 && modules_time_sync_epoch((uint32_t)vv, sys_now()) == 0)
      {
        cfg_touch();
        netcmd_send_ack(c, 1u, "SET TIME_EPOCH", 0, "ok");
      }
      else
      {
        netcmd_send_ack(c, 0u, "SET TIME_EPOCH", 205, "invalid_epoch");
      }
      conn_mark_close(c);
      return;
    }

    if (strncasecmp(p, "TZ_MIN", 6) == 0 || strncasecmp(p, "TZ", 2) == 0)
    {
      const char *q = p;
      int tz = 0;
      while (*q && *q != ' ' && *q != '\t') q++;
      while (*q == ' ' || *q == '\t') q++;
      if (*q == '=') { q++; while (*q == ' ' || *q == '\t') q++; }
      if (parse_int(q, &tz) == 0)
      {
        if (tz < -840) tz = -840;
        if (tz > 840) tz = 840;
        modules_time_set_tz_min((int16_t)tz);
        cfg_touch();
        netcmd_send_ack(c, 1u, "SET TZ_MIN", 0, "ok");
      }
      else
      {
        netcmd_send_ack(c, 0u, "SET TZ_MIN", 206, "invalid_tz");
      }
      conn_mark_close(c);
      return;
    }

    if (strncasecmp(p, "SAVE", 4) == 0)
    {
      if (modules_settings_save_now() == 0)
      {
        cfg_touch();
        netcmd_send_ack(c, 1u, "SAVE", 0, "ok");
      }
      else
      {
        netcmd_send_ack(c, 0u, "SAVE", 231, "persist_failed");
      }
      conn_mark_close(c);
      return;
    }

    if (strncasecmp(p, "LOAD", 4) == 0)
    {
      netcmd_send_cfg(c);
      conn_mark_close(c);
      return;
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
          if (modules_set_relay16((uint8_t)idx, (uint8_t)(v ? 1u : 0u)) == 0)
          {
            cfg_touch();
            netcmd_send_ack(c, 1u, "SET RELAY", 0, "ok");
          }
          else
          {
            netcmd_send_ack(c, 0u, "SET RELAY", 207, "relay_write_failed");
          }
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

  /* JeĹĽeli TX jest pending (np. po ERR_MEM), sprĂłbuj dosĹ‚aÄ‡ kolejne fragmenty */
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

	/* JeĹ›li TX jest pending, prĂłbuj go przepchnÄ…Ä‡ w kaĹĽdym pollu */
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
  {
    const uint32_t t0 = sys_now();
    handle_cmd(c, c->rx);
    netcmd_latency_push((uint32_t)(sys_now() - t0));
  }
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
