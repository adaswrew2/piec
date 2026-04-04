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
/* Optional startup write that disables module auto-report frames.
 * Unsolicited frames from these modules can collide with the shared RS485 bus.
 * The driver performs this write once, after a boot quiet window.
 * 0 = do not write
 * 1 = write register 0x00FD <- 0 after boot settle / recovery settle
 */
#ifndef APP_DS18_DISABLE_AUTOREPORT_WRITE
#define APP_DS18_DISABLE_AUTOREPORT_WRITE (0u)
#endif

/* Let the module finish probe enumeration before the first Modbus transaction. */
#ifndef APP_DS18_BOOT_QUIET_MS
#define APP_DS18_BOOT_QUIET_MS     (5000u)
#endif

/* After a config write, give the module time to settle before reading temperatures. */
#ifndef APP_DS18_CFG_SETTLE_MS
#define APP_DS18_CFG_SETTLE_MS     (0u)
#endif

/* DS18 startup config retry budget (to avoid endless write attempts on unsupported variants). */
#ifndef APP_DS18_CFG_RETRY_MAX
#define APP_DS18_CFG_RETRY_MAX      (5u)
#endif

/* DS18 sensor probe mode / long-cable compensation (register 0x00F3 on N4DSC08 variants). */
#ifndef APP_DS18_LONG_CABLE_MODE_WRITE
#define APP_DS18_LONG_CABLE_MODE_WRITE (0u)
#endif
#ifndef APP_DS18_LONG_CABLE_MODE
#define APP_DS18_LONG_CABLE_MODE    (1u)
#endif

/* Some modules expose fresher channels via FC04 than FC03; try FC04 and pick better frame. */
#ifndef APP_DS18_TRY_FC04_FALLBACK
#define APP_DS18_TRY_FC04_FALLBACK  (0u)
#endif

/* Some DS18 RS485 variants use register base 1 instead of 0 for CH1..CH8. */
#ifndef APP_DS18_ADDR_BIAS_DEFAULT
#define APP_DS18_ADDR_BIAS_DEFAULT   (0u)
#endif
#ifndef APP_DS18_ADDR_BIAS_AUTODETECT
#define APP_DS18_ADDR_BIAS_AUTODETECT (0u)
#endif
#ifndef APP_DS18_ALT_PROBE_MS
#define APP_DS18_ALT_PROBE_MS       (30000u)
#endif

/* When a specifically required DS18 channel (for example CWU) disappears while
 * other channels are still present, probe/recovery must react much faster than
 * the generic "min valid count" path. */
#ifndef APP_DS18_REQUIRED_PROBE_MS
#define APP_DS18_REQUIRED_PROBE_MS   (0u)
#endif

/* Raw mode: do not hold last good DS18 values when a read fails. */
#ifndef APP_DS18_STALE_MS
#define APP_DS18_STALE_MS            (0u)
#endif

/* Short bootstrap learning window for FC/address variant detection. */
#ifndef APP_DS18_PROBE_SUCCESS_BUDGET
#define APP_DS18_PROBE_SUCCESS_BUDGET (6u)
#endif

/* Auto-recovery when DS18 module reports too few active channels for too long. */
#ifndef APP_DS18_EXPECT_MIN_VALID
#define APP_DS18_EXPECT_MIN_VALID    (2u)
#endif
#ifndef APP_DS18_RECOVERY_HOLD_MS
#define APP_DS18_RECOVERY_HOLD_MS    (15000u)
#endif
#ifndef APP_DS18_REQUIRED_RECOVERY_HOLD_MS
#define APP_DS18_REQUIRED_RECOVERY_HOLD_MS (5000u)
#endif
#ifndef APP_DS18_RECOVERY_RETRY_MS
#define APP_DS18_RECOVERY_RETRY_MS   (5000u)
#endif
#ifndef APP_DS18_RECOVERY_QUIET_MS
#define APP_DS18_RECOVERY_QUIET_MS   (4000u)
#endif
#ifndef APP_DS18_BOOT_CONFIRM_COUNT
#define APP_DS18_BOOT_CONFIRM_COUNT  (1u)
#endif
#ifndef APP_DS18_BOOT_CONFIRM_MATCH10
#define APP_DS18_BOOT_CONFIRM_MATCH10 (15)  /* 1.5C: cold-boot frame must repeat before becoming valid */
#endif
#ifndef APP_DS18_BOOT_PENDING_MAX_MS
#define APP_DS18_BOOT_PENDING_MAX_MS (6000u)
#endif
#ifndef APP_DS18_RECOVERY_TOGGLE_AUTOREPORT
#define APP_DS18_RECOVERY_TOGGLE_AUTOREPORT (0u)
#endif
#ifndef APP_DS18_REQUIRED_RECOVERY_ENABLE
#define APP_DS18_REQUIRED_RECOVERY_ENABLE (0u)
#endif
#ifndef APP_DS18_RECOVERY_AUTOREPORT_SEC
#define APP_DS18_RECOVERY_AUTOREPORT_SEC (1u)
#endif
#ifndef APP_DS18_RECOVERY_WRITE_LONG_MODE
#define APP_DS18_RECOVERY_WRITE_LONG_MODE (0u)
#endif
#ifndef APP_DS18_LOW_SUSPECT10
#define APP_DS18_LOW_SUSPECT10      (20)    /* 2.0°C: near-zero sample after a warm reading is suspicious */
#endif
#ifndef APP_DS18_LOW_DROP10
#define APP_DS18_LOW_DROP10         (80)    /* 8.0°C sudden drop to low zone => suspect glitch */
#endif
#ifndef APP_DS18_LOW_CONFIRM10
#define APP_DS18_LOW_CONFIRM10      (10)    /* repeated low samples must match within 1.0°C */
#endif
#ifndef APP_DS18_LOW_PENDING_MAX_MS
#define APP_DS18_LOW_PENDING_MAX_MS (6000u)
#endif
#ifndef APP_DS18_LOW_CONFIRM_COUNT
#define APP_DS18_LOW_CONFIRM_COUNT  (1u)
#endif
#ifndef APP_DS18_ZERO_SUSPECT10
#define APP_DS18_ZERO_SUSPECT10     (5)     /* 0.5°C: exact/near-zero glitches are the most suspicious */
#endif
#ifndef APP_DS18_ZERO_CONFIRM_COUNT
#define APP_DS18_ZERO_CONFIRM_COUNT (1u)
#endif


/* RS485 Modbus temperature modules (AliExpress) - 1 channel each.
 * Reading: Holding/Input register containing temperature * 10 (e.g., 340 = 34.0Â°C).
 */
#define APP_T3_ENABLE              (1u)
#define APP_T3_ADDR1               (110u) /* SPALINY */
#define APP_T3_ADDR2               (109u) /* TUNEL_PRZOD */
#define APP_T3_ADDR3               (108u) /* TUNEL_SRODEK */
#ifndef APP_T3_BOOT_QUIET_MS
#define APP_T3_BOOT_QUIET_MS       (30000u)
#endif

/* Register index for temperature*10.
 * Some tools use 1-based addressing; firmware will also try (REG-1) and function 0x04 as fallback.
 */
#define APP_T_TEMP10_REG           (160u)
#define APP_T3_POLL_MS             (1000u)
#ifndef APP_T3_RETRY_COUNT
#define APP_T3_RETRY_COUNT         (1u)
#endif
#ifndef APP_T3_STALE_MS
#define APP_T3_STALE_MS            (0u)
#endif
#ifndef APP_T3_RANGE_GLITCH_STALE_MS
#define APP_T3_RANGE_GLITCH_STALE_MS (0u)
#endif
#ifndef APP_T3_OFFLINE_BACKOFF_MAX_MS
#define APP_T3_OFFLINE_BACKOFF_MAX_MS (4000u)
#endif
#ifndef APP_T3_FAILSHIFT_MAX
#define APP_T3_FAILSHIFT_MAX       (3u)
#endif
#ifndef APP_T3_RECENT_OK_GRACE_MS
#define APP_T3_RECENT_OK_GRACE_MS  (15000u)
#endif
#ifndef APP_T3_REPROBE_FAILS
#define APP_T3_REPROBE_FAILS       (3u)
#endif
#ifndef APP_T3_JUMP_RECHECK10_SPALINY
#define APP_T3_JUMP_RECHECK10_SPALINY (80)   /* 8.0C: require same-register recheck before commit */
#endif
#ifndef APP_T3_JUMP_RECHECK10_TUNEL
#define APP_T3_JUMP_RECHECK10_TUNEL   (20)   /* 2.0C */
#endif
#ifndef APP_T3_JUMP_CONFIRM10
#define APP_T3_JUMP_CONFIRM10         (10)   /* 1.0C difference between two immediate reads */
#endif
#ifndef APP_T3_CENTER_STEP_CONFIRM10
#define APP_T3_CENTER_STEP_CONFIRM10  (10)   /* 1.0C: tunnel channels must repeat larger steps across time */
#endif
#ifndef APP_T3_FRONT_STEP_CONFIRM10
#define APP_T3_FRONT_STEP_CONFIRM10   (8)    /* 0.8C: accept normal small thermal motion immediately; confirm only larger front-tunnel steps */
#endif
#ifndef APP_T3_CENTER_STEP_MATCH10
#define APP_T3_CENTER_STEP_MATCH10    (10)   /* 1.0C: D3 may drift slightly between polls; accept a slightly wider stable cluster */
#endif
#ifndef APP_T3_FRONT_STEP_MATCH10
#define APP_T3_FRONT_STEP_MATCH10     (8)    /* 0.8C: repeated front tunnel samples may drift slightly while still being the same thermal plateau */
#endif
#ifndef APP_T3_FRONT_STEP_CONFIRM_COUNT
#define APP_T3_FRONT_STEP_CONFIRM_COUNT  (3u)
#endif
#ifndef APP_T3_FRONT_BURST_EXTRA_READS
#define APP_T3_FRONT_BURST_EXTRA_READS (2u)  /* D2: read same register 3x total and accept only a tight cluster */
#endif
#ifndef APP_T3_FRONT_BURST_MATCH10
#define APP_T3_FRONT_BURST_MATCH10     (8)   /* 0.8C: at least 2 front-tunnel reads must agree within this band */
#endif
#ifndef APP_T3_FRONT_BURST_VALID_MIN
#define APP_T3_FRONT_BURST_VALID_MIN   (2u)  /* require 2 valid clustered reads before committing a new D2 sample */
#endif
#ifndef APP_T3_CENTER_BURST_EXTRA_READS
#define APP_T3_CENTER_BURST_EXTRA_READS (2u)
#endif
#ifndef APP_T3_CENTER_BURST_MATCH10
#define APP_T3_CENTER_BURST_MATCH10     (8)   /* 0.8C */
#endif
#ifndef APP_T3_CENTER_BURST_VALID_MIN
#define APP_T3_CENTER_BURST_VALID_MIN   (2u)
#endif
#ifndef APP_T3_CENTER_STEP_CONFIRM_COUNT
#define APP_T3_CENTER_STEP_CONFIRM_COUNT (2u)
#endif
#ifndef APP_T3_CENTER_STEP_PENDING_MAX_MS
#define APP_T3_CENTER_STEP_PENDING_MAX_MS (2200u)
#endif
#ifndef APP_T3_LOW_SUSPECT10_SPALINY
#define APP_T3_LOW_SUSPECT10_SPALINY  (50)   /* 5.0C: low sample requires repeat if previous value was much higher */
#endif
#ifndef APP_T3_LOW_SUSPECT10_TUNEL
#define APP_T3_LOW_SUSPECT10_TUNEL    (20)   /* 2.0C */
#endif
#ifndef APP_T3_LOW_DROP10_SPALINY
#define APP_T3_LOW_DROP10_SPALINY     (150)  /* 15.0C sudden drop to low zone => suspect glitch */
#endif
#ifndef APP_T3_LOW_DROP10_TUNEL
#define APP_T3_LOW_DROP10_TUNEL       (80)   /* 8.0C */
#endif
#ifndef APP_T3_LOW_CONFIRM10
#define APP_T3_LOW_CONFIRM10          (10)   /* repeated low samples must match within 1.0C */
#endif
#ifndef APP_T3_LOW_PENDING_MAX_MS
#define APP_T3_LOW_PENDING_MAX_MS     (2500u)
#endif
#ifndef APP_T3_LOW_CONFIRM_COUNT
#define APP_T3_LOW_CONFIRM_COUNT      (2u)   /* require 2 consecutive low samples before accepting */
#endif
#ifndef APP_T3_ZERO_SUSPECT10
#define APP_T3_ZERO_SUSPECT10         (5)    /* 0.5°C: exact/near-zero glitches are the most suspicious */
#endif
#ifndef APP_T3_ZERO_CONFIRM_COUNT
#define APP_T3_ZERO_CONFIRM_COUNT     (3u)   /* require 3 consecutive near-zero samples before accepting */
#endif
/* Raw T3 value limits (0.1Â°C units) used for sanity-check.
 * Spaliny (T3_1) can be significantly hotter than tunnel channels.
 */
#ifndef APP_T3_MIN10
#define APP_T3_MIN10               (-500)   /* -50.0Â°C */
#endif
#ifndef APP_T3_MAX10_SPALINY
#define APP_T3_MAX10_SPALINY       (9000)   /* 900.0Â°C */
#endif
#ifndef APP_T3_MAX10_TUNEL
#define APP_T3_MAX10_TUNEL         (2000)   /* 200.0Â°C */
#endif

/* RS485 Modbus temperature+humidity sensors (AliExpress)
 * Holding registers (0x03):
 *   0x0000 = Humidity * 10 (e.g., 295 => 29.5 %RH)
 *   0x0001 = Temperature * 10 (signed int16, e.g., 287 => 28.7 Â°C)
 */
#define APP_TH_ENABLE              (1u)
#define APP_TH_ADDR1               (0u) /* disabled */
#define APP_TH_ADDR2               (0u) /* disabled */
#define APP_TH_POLL_MS             (10000u)
#ifndef APP_TH_POLL_MS1
#define APP_TH_POLL_MS1            ((uint32_t)APP_TH_POLL_MS)
#endif
#ifndef APP_TH_POLL_MS2
#define APP_TH_POLL_MS2            (2000u) /* TH2/141 poll every 2s; interleaved reg0/reg1 still keeps one-register-per-cycle reads. */
#endif
#ifndef APP_TH_BOOT_QUIET_MS
#define APP_TH_BOOT_QUIET_MS       (10000u)
#endif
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
#define APP_TH_MB_RX_TIMEOUT_MS   (1000u)
#endif
#ifndef APP_TH_RETRY_COUNT
#define APP_TH_RETRY_COUNT         (0u)
#endif
#ifndef APP_TH_STALE_MS
#define APP_TH_STALE_MS            (600000u) /* Keep last good reading for 10 min across brief dropouts. */
#endif
#ifndef APP_TH_INVALIDATE_FAILS
#define APP_TH_INVALIDATE_FAILS    (5u)
#endif
#ifndef APP_TH_FORCE_FMT1
#define APP_TH_FORCE_FMT1          (0u) /* PODAJNIK uses standard Modbus register order: hum=reg0, temp=reg1. */
#endif
#ifndef APP_TH_FORCE_FMT2
#define APP_TH_FORCE_FMT2          (0u) /* Manual confirms standard Modbus register order: hum=reg0, temp=reg1. */
#endif
#ifndef APP_TH_SPLIT_REG_READS
#define APP_TH_SPLIT_REG_READS     (1u) /* Fragile TH modules behave better when humidity/temp are read separately. */
#endif
#ifndef APP_TH_INTERLEAVE_REGS1
#define APP_TH_INTERLEAVE_REGS1    (1u) /* TH1/140: separate reg0/reg1 into alternating cycles to avoid back-to-back queries. */
#endif
#ifndef APP_TH_INTERLEAVE_REGS2
#define APP_TH_INTERLEAVE_REGS2    (1u) /* TH2/141 is extra fragile; read reg0/reg1 in alternating cycles. */
#endif
#ifndef APP_TH_INTERLEAVE_MAX_AGE_EXTRA_MS
#define APP_TH_INTERLEAVE_MAX_AGE_EXTRA_MS (5000u) /* Allow a small timing margin on top of 2x poll period. */
#endif
#ifndef APP_TH_UART_SETTLE_MS
#define APP_TH_UART_SETTLE_MS      (25u) /* Let UART/transceiver settle before talking to fragile TH modules. */
#endif
#ifndef APP_TH_PRE_TX_QUIET_MS
#define APP_TH_PRE_TX_QUIET_MS     (120u) /* Reserve a calm bus window before TH query. */
#endif
#ifndef APP_TH_MB_GAP_MS
#define APP_TH_MB_GAP_MS           (40u)  /* Extra inter-frame silence just for TH traffic. */
#endif
#ifndef APP_TH_OFFLINE_BACKOFF_MAX_MS
#define APP_TH_OFFLINE_BACKOFF_MAX_MS (180000u) /* Failures should back off harder, not faster. */
#endif

/* Two Modbus RTU relay/DI modules (8 relays + 8 digital inputs each) */
#define APP_IO1_ADDR               (200u)
#define APP_IO2_ADDR               (199u)

/* Address bases (most boards use 0) */
#define APP_IO_COIL_BASE           (0u)   /* coils: relays */
#define APP_IO_DI_BASE             (0u)   /* discrete inputs */

/* Polling periods (ms) */
#define APP_DS18_POLL_MS           (1000u)
#define APP_IO_POLL_MS             (200u)

/* External Modbus flame sensor (Arduino Nano + LM393) */
#ifndef APP_FLAME_MB_ENABLE
#define APP_FLAME_MB_ENABLE        (1u)
#endif
#ifndef APP_FLAME_MB_ADDR
#define APP_FLAME_MB_ADDR          (21u)
#endif
#ifndef APP_FLAME_MB_POLL_MS
#define APP_FLAME_MB_POLL_MS       (1000u)
#endif
#ifndef APP_FLAME_MB_STALE_MS
#define APP_FLAME_MB_STALE_MS      (3000u)
#endif
#ifndef APP_FLAME_MB_HOLD_MS
#define APP_FLAME_MB_HOLD_MS       (2500u)
#endif

/* Modbus RTU timeouts (ms) */
#define APP_MB_RX_TIMEOUT_MS       (180u)
#define APP_MB_TX_TIMEOUT_MS       (80u)
#define APP_MB_GAP_MS              (8u)
#define APP_MB_TURNAROUND_US       (200u) /* post-TX to RX turn-around delay */

/* VFD write robustness on shared RS485 bus (lock/contention + retries). */
#ifndef APP_VFD_WRITE_RETRY_COUNT
#define APP_VFD_WRITE_RETRY_COUNT   (4u)
#endif
#ifndef APP_VFD_WRITE_RETRY_DELAY_MS
#define APP_VFD_WRITE_RETRY_DELAY_MS (35u)
#endif

/* Automatic VFD control for combustion fan.
 * The boiler state machine computes FAN in percent; STM maps that to Hz and
 * drives the VFD directly over Modbus RTU.
 */
#ifndef APP_VFD_AUTO_ENABLE
#define APP_VFD_AUTO_ENABLE          (1u)
#endif
#ifndef APP_VFD_AUTO_ADDR
#define APP_VFD_AUTO_ADDR            (8u)
#endif
#ifndef APP_VFD_AUTO_RUN_REG
#define APP_VFD_AUTO_RUN_REG         (40103u)
#endif
#ifndef APP_VFD_AUTO_FREQ_REG
#define APP_VFD_AUTO_FREQ_REG        (40102u)
#endif
#ifndef APP_VFD_AUTO_RUN_ON_VAL
#define APP_VFD_AUTO_RUN_ON_VAL      (1u)
#endif
#ifndef APP_VFD_AUTO_RUN_OFF_VAL
#define APP_VFD_AUTO_RUN_OFF_VAL     (0u)
#endif
#ifndef APP_VFD_AUTO_SCALE10
#define APP_VFD_AUTO_SCALE10         (100u)   /* raw = Hz * 100 */
#endif
#ifndef APP_VFD_AUTO_MAX_HZ10_DEFAULT
#define APP_VFD_AUTO_MAX_HZ10_DEFAULT (800u)  /* 80.0 Hz at 100% fan */
#endif
#ifndef APP_VFD_AUTO_MIN_CMD_INTERVAL_MS
#define APP_VFD_AUTO_MIN_CMD_INTERVAL_MS (500u)
#endif

/* Backoff caps for polling sensors/modules that are physically disconnected. */
#ifndef APP_MB_OFFLINE_BACKOFF_MAX_MS
#define APP_MB_OFFLINE_BACKOFF_MAX_MS (20000u)
#endif

/* Global RS485 sensor-bus blackout recovery.
 * Trigger only when the whole temperature bus stops receiving replies
 * (shared UART4/Modbus path for DS18 + T3).
 */
#ifndef APP_RS485_BLACKOUT_HOLD_MS
#define APP_RS485_BLACKOUT_HOLD_MS       (3000u)
#endif
#ifndef APP_RS485_RECOVERY_COOLDOWN_MS
#define APP_RS485_RECOVERY_COOLDOWN_MS   (15000u)
#endif
#ifndef APP_RS485_RECOVERY_SENSOR_QUIET_MS
#define APP_RS485_RECOVERY_SENSOR_QUIET_MS (500u)
#endif

/* --------------------------------------------------------------------------
 * CWU priority (priorytet CWU) â€“ pump-only override handled by STM32
 * --------------------------------------------------------------------------
 * Idea:
 *   If T_piec > T_CWU + DELTA_ON -> enable priority: only pump CWU is ON.
 *   Priority ends when T_piec <= T_CWU + DELTA_OFF.
 *   While priority is active, any external (RPi/UI) changes to pump relays are
 *   remembered and restored when priority ends.
 *
 * Assumptions (default mapping matches UI DEFAULT_CH_MAP in index.html):
 *   - DS18 channel for CWU can be disabled (APP_DS18_CH_CWU=0) when no dedicated CWU sensor exists
 *   - Relay 4 = pump CWU
 *   - Other pumps/obwody are mapped per defines below
 * You can override any relay number here. Set relay to 0 to exclude it.
 */
#ifndef APP_CWU_PRIO_ENABLE
#define APP_CWU_PRIO_ENABLE         (1u)
#endif
#ifndef APP_CWU_PRIO_DEFAULT_EN
#define APP_CWU_PRIO_DEFAULT_EN     (1u)
#endif
#ifndef APP_CWU_PRIO_DEFAULT_TEMP10
#define APP_CWU_PRIO_DEFAULT_TEMP10 (600) /* 60.0C */
#endif

/* DS18 channel used as CWU temperature for priority logic.
 * Set to 0 to disable CWU-temperature based priority/protection.
 */
#ifndef APP_DS18_CH_CWU
#define APP_DS18_CH_CWU             (4u)
#endif

/* Additional DS18 channel exposed as ZCWU in GET/GETS.
 * This does not affect CWU priority logic.
 */
#ifndef APP_DS18_CH_ZCWU
#define APP_DS18_CH_ZCWU            (3u) /* physical D3 on the DS18 module */
#endif

/* Relay mapping (1..16). Set to 0 to exclude from priority mask. */
#ifndef APP_RELAY_WENTYLATOR
#define APP_RELAY_WENTYLATOR         (0u)
#endif
#ifndef APP_RELAY_POMPA_CWU
#define APP_RELAY_POMPA_CWU         (2u)
#endif
#ifndef APP_RELAY_POMPA_CYR
#define APP_RELAY_POMPA_CYR         (3u)
#endif
#ifndef APP_RELAY_POMPA_BUFOR
#define APP_RELAY_POMPA_BUFOR       (15u)
#endif
#ifndef APP_RELAY_POMPA_DOM_CO
#define APP_RELAY_POMPA_DOM_CO      (4u)
#endif
#ifndef APP_RELAY_POMPA_DOM_PODL
#define APP_RELAY_POMPA_DOM_PODL    (5u)
#endif
#ifndef APP_RELAY_POMPA_WARSZTAT_CO
#define APP_RELAY_POMPA_WARSZTAT_CO (6u)
#endif
#ifndef APP_RELAY_POMPA_WARSZTAT_HTR
#define APP_RELAY_POMPA_WARSZTAT_HTR (10u)
#endif
#ifndef APP_RELAY_POMPA_WARSZTAT_HTR2
#define APP_RELAY_POMPA_WARSZTAT_HTR2 (12u)
#endif
/* Zraszacz tunelu: osobny obwod (nie jest uwzgledniany przez maske priorytetu CWU). */
#ifndef APP_RELAY_ZRASZACZ_TUNELU
#define APP_RELAY_ZRASZACZ_TUNELU    (8u)
#endif
#ifndef APP_RELAY_POMPA_PSIARNIA_CO
#define APP_RELAY_POMPA_PSIARNIA_CO (7u)
#endif
#ifndef APP_RELAY_POMPA_PSIARNIA_PODL
#define APP_RELAY_POMPA_PSIARNIA_PODL (9u)
#endif

/* Relays physically not connected. They stay hard-forced to OFF even if
 * something still tries to address them from UI/backend/manual commands. */
#ifndef APP_RELAY_FORCE_OFF_MASK
#define APP_RELAY_FORCE_OFF_MASK (((1u << (10u - 1u)) | (1u << (12u - 1u))))
#endif

/* Optional relay used to power-cycle the DS18 RS485 module after a prolonged
 * main boiler temperature sensor outage. 0 disables automatic relay reset.
 */
#ifndef APP_RELAY_DS18_RESET
#define APP_RELAY_DS18_RESET       (16u)
#endif
#ifndef APP_RELAY_DS18_RESET_PULSE_MS
#define APP_RELAY_DS18_RESET_PULSE_MS (2000u)
#endif

#ifndef APP_PUMP_UNLOCK_TEMP10
#define APP_PUMP_UNLOCK_TEMP10      (350) /* 35.0C */
#endif
#ifndef APP_PUMP_UNLOCK_HYST10
#define APP_PUMP_UNLOCK_HYST10      (20)  /* 2.0C */
#endif

/* Tunnel sprinkler automatic trigger / rearm behavior. */
#ifndef APP_TSPR_HYST10_DEFAULT
#define APP_TSPR_HYST10_DEFAULT     (50)   /* 5.0C */
#endif
#ifndef APP_TSPR_REARM_CONFIRM_MS
#define APP_TSPR_REARM_CONFIRM_MS   (3000u)
#endif
#ifndef APP_TSPR_REARM_DROP10
#define APP_TSPR_REARM_DROP10       (60)   /* 6.0C */
#endif
#ifndef APP_TSPR_RETRIGGER_RISE10
#define APP_TSPR_RETRIGGER_RISE10   (30)   /* 3.0C */
#endif

/* Hysteresis (0.1Â°C). */
#ifndef APP_CWU_PRIO_DELTA_ON10
#define APP_CWU_PRIO_DELTA_ON10     (40)  /* 4.0Â°C */
#endif
#ifndef APP_CWU_PRIO_DELTA_OFF10
#define APP_CWU_PRIO_DELTA_OFF10    (0)   /* 0.0Â°C (as requested) */
#endif
#ifndef APP_CWU_PRIO_TARGET_OFF_MARGIN10
#define APP_CWU_PRIO_TARGET_OFF_MARGIN10 (0) /* disable priority when CWU >= configured CWU priority temperature */
#endif

/* Afterburner:
 * - AB_DIFF10 applies in WARMUP
 * - AB_HOLD_DIFF10 applies in HOLD; 0 disables afterburner in HOLD
 * - APP_FLAME_SHIFT_TRIGGER_DEFAULT enables flame-detect-triggered feeder shift
 */
#ifndef APP_AB_HOLD_DIFF10_DEFAULT
#define APP_AB_HOLD_DIFF10_DEFAULT   (0)   /* 0.0Â°C => HOLD disabled by default */
#endif
#ifndef APP_FLAME_SHIFT_TRIGGER_DEFAULT
#define APP_FLAME_SHIFT_TRIGGER_DEFAULT (0u)  /* 0 = OFF by default */
#endif

/* Optional anti-chatter delays. Keep 0 if you want immediate switching. */
#ifndef APP_CWU_PRIO_MIN_ON_MS
#define APP_CWU_PRIO_MIN_ON_MS      (5000u)
#endif
#ifndef APP_CWU_PRIO_MIN_OFF_MS
#define APP_CWU_PRIO_MIN_OFF_MS     (5000u)
#endif
#ifndef APP_CWU_PRIO_SENSOR_STABLE_MS
#define APP_CWU_PRIO_SENSOR_STABLE_MS (3000u) /* require stable TEMP+CWU before enabling priority */
#endif
#ifndef APP_CWU_PRIO_SENSOR_LOSS_MS
#define APP_CWU_PRIO_SENSOR_LOSS_MS (3000u)   /* brief CWU sensor drop must not flap pumps */
#endif
#ifndef APP_CWU_PRIO_ENTER_CONFIRM_MS
#define APP_CWU_PRIO_ENTER_CONFIRM_MS (3000u) /* require the entry condition to hold continuously before enabling priority */
#endif
#ifndef APP_CWU_PRIO_OTHER_PUMPS_DELAY_MS
#define APP_CWU_PRIO_OTHER_PUMPS_DELAY_MS (2000u) /* after entering priority, keep other pumps briefly before cutting them off */
#endif
#ifndef APP_CWU_ZCWU_GUARD_MS
#define APP_CWU_ZCWU_GUARD_MS       (120000u) /* 2 min grace: allow CWU flow to warm ZCWU before shutdown logic uses it */
#endif
#ifndef APP_CWU_TEMP_MIN10
#define APP_CWU_TEMP_MIN10         (-550) /* -55.0 degC: physical DS18 lower bound */
#endif
#ifndef APP_CWU_TEMP_MAX10
#define APP_CWU_TEMP_MAX10         (1250) /* 125.0 degC: physical DS18 upper bound */
#endif

/* --------------------------------------------------------------------------
 * Runtime robustness / persistence
 * -------------------------------------------------------------------------- */
#ifndef APP_IWDG_ENABLE
#define APP_IWDG_ENABLE             (1u)
#endif
#ifndef APP_IWDG_TIMEOUT_MS
#define APP_IWDG_TIMEOUT_MS         (15000u)
#endif

/* Resume AUTO cycle after reboot when AUTOSTART=1 (safe delayed restart). */
#ifndef APP_AUTOSTART_DELAY_MS
#define APP_AUTOSTART_DELAY_MS      (10000u)
#endif

/* Debounce writes to persistent flash settings. */
#ifndef APP_SETTINGS_SAVE_DEBOUNCE_MS
#define APP_SETTINGS_SAVE_DEBOUNCE_MS (2000u)
#endif
#ifndef APP_SETTINGS_SAVE_MIN_INTERVAL_MS
#define APP_SETTINGS_SAVE_MIN_INTERVAL_MS (15000u)
#endif

/* Profile setpoints (0.1C) used by STM-side scheduler/profile logic. */
#ifndef APP_PROFILE_ECO_TARGET10
#define APP_PROFILE_ECO_TARGET10 (550)
#endif
#ifndef APP_PROFILE_KOMFORT_TARGET10
#define APP_PROFILE_KOMFORT_TARGET10 (600)
#endif
#ifndef APP_PROFILE_MOC_TARGET10
#define APP_PROFILE_MOC_TARGET10 (680)
#endif

/* Modbus work budget per modules_task() iteration to reduce long stalls. */
#ifndef APP_MODBUS_TASK_BUDGET_MS
#define APP_MODBUS_TASK_BUDGET_MS   (120u)
#endif

/* Boiler output reliability / interlock */
#ifndef APP_BOILER_OUTPUT_RETRY_BACKOFF_MS
#define APP_BOILER_OUTPUT_RETRY_BACKOFF_MS (120u)
#endif
#ifndef APP_BOILER_OUTPUT_RETRY_MAX_BACKOFF_MS
#define APP_BOILER_OUTPUT_RETRY_MAX_BACKOFF_MS (2000u)
#endif
#ifndef APP_BOILER_OUTPUT_RETRY_MAX_ATTEMPTS
#define APP_BOILER_OUTPUT_RETRY_MAX_ATTEMPTS (10u)
#endif
#ifndef APP_BOILER_OUTPUT_MISMATCH_ALARM_MS
#define APP_BOILER_OUTPUT_MISMATCH_ALARM_MS (8000u)
#endif

#ifndef APP_BOILER_MODE_SWITCH_MISMATCH_GRACE_MS
#define APP_BOILER_MODE_SWITCH_MISMATCH_GRACE_MS (2500u)
#endif
#ifndef APP_BOILER_START_INTERLOCK_ERR_HOLD_MS
#define APP_BOILER_START_INTERLOCK_ERR_HOLD_MS (5000u)
#endif

/* Degraded mode: allow short main-temp sensor gaps using last known-good value. */
#ifndef APP_TEMP_DEGRADED_GRACE_MS
#define APP_TEMP_DEGRADED_GRACE_MS (0u)
#endif
#ifndef APP_TEMP_SENSOR_RECOVERY_WAIT_MS
#define APP_TEMP_SENSOR_RECOVERY_WAIT_MS (10000u)
#endif
#ifndef APP_TEMP_DEGRADED_LONG_ALARM_MS
#define APP_TEMP_DEGRADED_LONG_ALARM_MS (8000u)
#endif
#ifndef APP_TEMP_STARTUP_GRACE_MS
#define APP_TEMP_STARTUP_GRACE_MS (30000u)
#endif
#ifndef APP_TEMP_RECOVER_CLEAR_MS
#define APP_TEMP_RECOVER_CLEAR_MS (3000u)
#endif

#ifndef APP_OVERHEAT_CONFIRM_MS
#define APP_OVERHEAT_CONFIRM_MS (1500u)
#endif

/* Auto-extinguish when exhaust temperature stays too low for too long. */
#ifndef APP_AUTO_BURNOUT_LOW_SPALINY_MS
#define APP_AUTO_BURNOUT_LOW_SPALINY_MS (300000u) /* 5 min */
#endif

/* Optional hardware failsafe input (digital input 1..16, 0 = disabled). */
#ifndef APP_HW_FAILSAFE_DI
#define APP_HW_FAILSAFE_DI (0u)
#endif
#ifndef APP_HW_FAILSAFE_ACTIVE_LOW
#define APP_HW_FAILSAFE_ACTIVE_LOW (1u)
#endif

/* Momentary button on the second IO module DI1 (global DI9) that inhibits the
 * combustion fan for a short time without touching the rest of the boiler cycle.
 * The button is wired to DGND, so active-low is expected.
 */
#ifndef APP_FAN_INHIBIT_DI
#define APP_FAN_INHIBIT_DI (9u)
#endif
#ifndef APP_FAN_INHIBIT_ACTIVE_LOW
#define APP_FAN_INHIBIT_ACTIVE_LOW (1u)
#endif
#ifndef APP_FAN_INHIBIT_HOLD_MS
#define APP_FAN_INHIBIT_HOLD_MS (60000u)
#endif
#ifndef APP_FAN_INHIBIT_DEBOUNCE_MS
#define APP_FAN_INHIBIT_DEBOUNCE_MS (80u)
#endif

/* Soft RTC default timezone offset (minutes from UTC). */
#ifndef APP_RTC_TZ_MIN
#define APP_RTC_TZ_MIN (60)
#endif

/* Relay map self-test event at startup. */
#ifndef APP_RELAY_SELFTEST_ENABLE
#define APP_RELAY_SELFTEST_ENABLE (1u)
#endif

/* A/B persistent settings slots in reserved CM7 Flash sectors (bank1). */
#ifndef APP_SETTINGS_SLOT_A_ADDR
#define APP_SETTINGS_SLOT_A_ADDR    (0x080C0000u) /* sector 6 */
#endif
#ifndef APP_SETTINGS_SLOT_B_ADDR
#define APP_SETTINGS_SLOT_B_ADDR    (0x080E0000u) /* sector 7 */
#endif


