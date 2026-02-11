#pragma once
/*
 * Application configuration for external Modbus modules.
 *
 * Adjust addresses and polling intervals here; keep the rest of the code generic.
 */

/* TCP port for the simple text protocol used by the Raspberry Pi (default 5000). */
#define APP_NETCMD_PORT            (5000u)

/* Dual-core startup policy.
 * APP_CM4_REQUIRED=0: CM7 starts even when CM4 does not sync in time.
 * APP_CM4_REQUIRED=1: CM7 treats CM4 sync timeout as fatal.
 */
#ifndef APP_CM4_REQUIRED
#define APP_CM4_REQUIRED           (0u)
#endif
#ifndef APP_CM4_SYNC_TIMEOUT_MS
#define APP_CM4_SYNC_TIMEOUT_MS    (1200u)
#endif

/* Ethernet startup policy.
 * Keep boot non-blocking by default:
 * - do not force PHY autoneg restart,
 * - do not block startup waiting for link-up.
 * Link bootstrap still runs in main loop.
 */
#ifndef APP_ETH_FORCE_AUTONEG_RESTART
#define APP_ETH_FORCE_AUTONEG_RESTART (0u)
#endif
#ifndef APP_ETH_BOOT_LINK_SETTLE_MS
#define APP_ETH_BOOT_LINK_SETTLE_MS   (0u)
#endif

/* Enable/disable devices */
#define APP_DS18_ENABLE            (1u)
#define APP_IO2_ENABLE             (1u)   /* two relay/DI modules */

/* DS18B20 RS485 module (8-channel) */
#define APP_DS18_ADDR              (150u)
/* Channel used as "main temperature" for TEMP=... (1..8). CH1 = temp pieca. */
#define APP_DS18_MAIN_CH           (1u)


/* RS485 Modbus temperature modules (AliExpress) - 1 channel each.
 * Reading: Holding/Input register containing temperature * 10 (e.g., 340 = 34.0°C).
 */
#define APP_T3_ENABLE              (1u)
#define APP_T3_ADDR1               (110u) /* SPALINY */
#define APP_T3_ADDR2               (109u) /* TUNEL_PRZOD */
#define APP_T3_ADDR3               (108u) /* TUNEL_SRODEK */

/* Register index for temperature*10.
 * Some tools use 1-based addressing; firmware will also try (REG-1) and function 0x04 as fallback.
 */
#define APP_T_TEMP10_REG           (160u)
#define APP_T3_POLL_MS             (1000u)
#ifndef APP_T3_RETRY_COUNT
#define APP_T3_RETRY_COUNT         (1u)
#endif
#ifndef APP_T3_STALE_MS
#define APP_T3_STALE_MS            (8000u)
#endif

/* RS485 Modbus temperature+humidity sensors (AliExpress)
 * Holding registers (0x03):
 *   0x0000 = Humidity * 10 (e.g., 295 => 29.5 %RH)
 *   0x0001 = Temperature * 10 (signed int16, e.g., 287 => 28.7 °C)
 */
#define APP_TH_ENABLE              (1u)
#define APP_TH_ADDR1               (140u) /* PODAJNIK: temp+wilg */
#define APP_TH_ADDR2               (141u) /* ZEW: temp+wilg */
#define APP_TH_POLL_MS             (1000u)
/* TH register map + decode strategy.
 * Force format values:
 *   0 = reg0/reg1
 *   1 = byteswap16(reg0/reg1)
 *   2 = wordswap
 *   3 = wordswap + byteswap16
 * 255 = auto
 */
#ifndef APP_TH_REG_HUM
#define APP_TH_REG_HUM             (0u)
#endif
#ifndef APP_TH_REG_TEMP
#define APP_TH_REG_TEMP            (1u)
#endif
#ifndef APP_TH_PRIMARY_FC
#define APP_TH_PRIMARY_FC          (3u)
#endif
#ifndef APP_TH_TRY_FC04_FALLBACK
#define APP_TH_TRY_FC04_FALLBACK   (0u)
#endif
#ifndef APP_TH_TRY_REG_MINUS1_FALLBACK
#define APP_TH_TRY_REG_MINUS1_FALLBACK (0u)
#endif
#ifndef APP_TH_TRY_REG_PLUS1_FALLBACK
#define APP_TH_TRY_REG_PLUS1_FALLBACK (0u)
#endif
#ifndef APP_TH_TRY_ALT_BAUDS
#define APP_TH_TRY_ALT_BAUDS      (0u)
#endif
#ifndef APP_TH_STRICT_9600N81
#define APP_TH_STRICT_9600N81     (1u)
#endif
#ifndef APP_TH_TRY_ADDR_OFFSET128
#define APP_TH_TRY_ADDR_OFFSET128 (0u)
#endif
#ifndef APP_TH_MB_RX_TIMEOUT_MS
#define APP_TH_MB_RX_TIMEOUT_MS   (120u)
#endif
#ifndef APP_TH_RETRY_COUNT
#define APP_TH_RETRY_COUNT         (0u)
#endif
#ifndef APP_TH_STALE_MS
#define APP_TH_STALE_MS            (8000u)
#endif
#ifndef APP_TH_FORCE_FMT1
#define APP_TH_FORCE_FMT1          (255u)
#endif
#ifndef APP_TH_FORCE_FMT2
#define APP_TH_FORCE_FMT2          (255u)
#endif

/* Two Modbus RTU relay/DI modules (8 relays + 8 digital inputs each) */
#define APP_IO1_ADDR               (200u)
#define APP_IO2_ADDR               (199u)

/* Address bases (most boards use 0) */
#define APP_IO_COIL_BASE           (0u)   /* coils: relays */
#define APP_IO_DI_BASE             (0u)   /* discrete inputs */

/* Polling periods (ms) */
#define APP_DS18_POLL_MS           (1000u)
#define APP_IO_POLL_MS             (1000u)

/* Modbus RTU timeouts (ms) */
#define APP_MB_RX_TIMEOUT_MS       (500u)
#define APP_MB_TX_TIMEOUT_MS       (80u)
#define APP_MB_GAP_MS              (8u)
#define APP_MB_TURNAROUND_US      (2500u) /* post-TX to RX turn-around delay */

/* --------------------------------------------------------------------------
 * CWU priority (priorytet CWU) – pump-only override handled by STM32
 * --------------------------------------------------------------------------
 * Idea:
 *   If T_piec > T_CWU + DELTA_ON -> enable priority: only pump CWU is ON.
 *   Priority ends when T_piec <= T_CWU + DELTA_OFF.
 *   While priority is active, any external (RPi/UI) changes to pump relays are
 *   remembered and restored when priority ends.
 *
 * Assumptions (default mapping matches UI DEFAULT_CH_MAP in index.html):
 *   - DS18 channel 2 = CWU temperature
 *   - Relay 15 = pump CWU
 *   - Other pumps/obwody are on relays 4,5,7..12
 * You can override any relay number here. Set relay to 0 to exclude it.
 */
#ifndef APP_CWU_PRIO_ENABLE
#define APP_CWU_PRIO_ENABLE         (1u)
#endif

/* DS18 channel (1..8) used as CWU temperature for priority logic. */
#ifndef APP_DS18_CH_CWU
#define APP_DS18_CH_CWU             (2u)
#endif

/* Relay mapping (1..16). Set to 0 to exclude from priority mask. */
#ifndef APP_RELAY_POMPA_CWU
#define APP_RELAY_POMPA_CWU         (15u)
#endif
#ifndef APP_RELAY_POMPA_CYR
#define APP_RELAY_POMPA_CYR         (4u)
#endif
#ifndef APP_RELAY_POMPA_BUFOR
#define APP_RELAY_POMPA_BUFOR       (5u)
#endif
#ifndef APP_RELAY_POMPA_DOM_CO
#define APP_RELAY_POMPA_DOM_CO      (7u)
#endif
#ifndef APP_RELAY_POMPA_DOM_PODL
#define APP_RELAY_POMPA_DOM_PODL    (8u)
#endif
#ifndef APP_RELAY_POMPA_WARSZTAT_CO
#define APP_RELAY_POMPA_WARSZTAT_CO (9u)
#endif
#ifndef APP_RELAY_POMPA_WARSZTAT_HTR
#define APP_RELAY_POMPA_WARSZTAT_HTR (10u)
#endif
#ifndef APP_RELAY_POMPA_PSIARNIA_CO
#define APP_RELAY_POMPA_PSIARNIA_CO (11u)
#endif
#ifndef APP_RELAY_POMPA_PSIARNIA_PODL
#define APP_RELAY_POMPA_PSIARNIA_PODL (12u)
#endif

/* Hysteresis (0.1°C). */
#ifndef APP_CWU_PRIO_DELTA_ON10
#define APP_CWU_PRIO_DELTA_ON10     (20)  /* 2.0°C */
#endif
#ifndef APP_CWU_PRIO_DELTA_OFF10
#define APP_CWU_PRIO_DELTA_OFF10    (0)   /* 0.0°C (as requested) */
#endif

/* Optional anti-chatter delays. Keep 0 if you want immediate switching. */
#ifndef APP_CWU_PRIO_MIN_ON_MS
#define APP_CWU_PRIO_MIN_ON_MS      (0u)
#endif
#ifndef APP_CWU_PRIO_MIN_OFF_MS
#define APP_CWU_PRIO_MIN_OFF_MS     (0u)
#endif
