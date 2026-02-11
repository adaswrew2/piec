#pragma once
#include <stdint.h>

/* Pack 4 ASCII chars into a 32-bit marker so hex prints readably: 0x41424344 == 'ABCD'. */
#ifndef APP_DIAG_TAG4
#define APP_DIAG_TAG4(a,b,c,d) (((uint32_t)(uint8_t)(a) << 24) | ((uint32_t)(uint8_t)(b) << 16) | ((uint32_t)(uint8_t)(c) << 8) | ((uint32_t)(uint8_t)(d)))
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint32_t magic;
  uint32_t boot_count;
  uint32_t reset_flags_rcc;   /* raw RCC->RSR snapshot (includes RMVF bit too) */

  uint32_t last_mark;         /* last marker written by app_diag_mark() */
  uint32_t last_mark_ms;      /* HAL_GetTick() when last_mark was written */

  uint32_t hardfault_count;   /* incremented on any fault handler entry */
  uint32_t last_fault_tag;    /* 4CC tag (e.g. 'HARD', 'BUS ', ...) */

  uint32_t hf_r0;
  uint32_t hf_r1;
  uint32_t hf_r2;
  uint32_t hf_r3;
  uint32_t hf_r12;
  uint32_t hf_pc;
  uint32_t hf_lr;
  uint32_t hf_sp;
  uint32_t hf_cfsr;
  uint32_t hf_hfsr;
  uint32_t hf_mmfar;
  uint32_t hf_bfar;
  uint32_t hf_afsr;
} app_diag_t;

void app_diag_boot(void);
void app_diag_mark(uint32_t code);
void app_diag_save_fault(const char *tag, uint32_t *stacked_regs, uint32_t exc_return);
const app_diag_t* app_diag_get(void);

#ifdef __cplusplus
}
#endif
