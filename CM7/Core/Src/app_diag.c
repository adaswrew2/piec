#include "app_diag.h"
#include "stm32h7xx_hal.h"
#include <string.h>

#define APP_DIAG_MAGIC (0xD1A6C0DEu)

__attribute__((section(".noinit"))) volatile app_diag_t g_app_diag;

static inline uint32_t tag4(char a, char b, char c, char d)
{
  return ((uint32_t)(uint8_t)a) |
         ((uint32_t)(uint8_t)b << 8) |
         ((uint32_t)(uint8_t)c << 16) |
         ((uint32_t)(uint8_t)d << 24);
}

static uint32_t tag_from_str(const char *s)
{
  if (!s) return 0u;
  char a = s[0] ? s[0] : ' ';
  char b = s[1] ? s[1] : ' ';
  char c = s[2] ? s[2] : ' ';
  char d = s[3] ? s[3] : ' ';
  return tag4(a, b, c, d);
}

void app_diag_boot(void)
{
  /* Note: this must be called after HAL_Init() so HAL_GetTick() works. */
  /*
   * .noinit survives watchdog/software resets. On first power-up SRAM may contain
   * non-deterministic data and could (rarely) match the magic by coincidence.
   * Add a basic sanity check so we don't keep garbage state forever.
   */
  if ((g_app_diag.magic != APP_DIAG_MAGIC) || (g_app_diag.boot_count > 1000000u)) {
    memset((void*)&g_app_diag, 0, sizeof(g_app_diag));
    g_app_diag.magic = APP_DIAG_MAGIC;
  }

  g_app_diag.boot_count++;
  g_app_diag.reset_flags_rcc = RCC->RSR;

  /* NOTE: do not clear RCC reset flags here.
   * The project captures and clears them later (modules_init), and clearing
   * them here makes RSTF/RSTN reporting unusable.
   */

  /* Mark boot (ASCII tag is easier to search in logs). */
  g_app_diag.last_mark = tag4('B','O','O','T');
  g_app_diag.last_mark_ms = HAL_GetTick();
}

void app_diag_mark(uint32_t code)
{
  g_app_diag.last_mark = code;
  g_app_diag.last_mark_ms = HAL_GetTick();
}

const app_diag_t* app_diag_get(void)
{
  return (const app_diag_t*)&g_app_diag;
}

void app_diag_save_fault(const char *tag, uint32_t *stacked_regs, uint32_t exc_return)
{
  (void)exc_return;
  g_app_diag.hardfault_count++;
  g_app_diag.last_fault_tag = tag_from_str(tag);

  /* stacked_regs points to: r0,r1,r2,r3,r12,lr,pc,xpsr */
  if (stacked_regs) {
    g_app_diag.hf_r0 = stacked_regs[0];
    g_app_diag.hf_r1 = stacked_regs[1];
    g_app_diag.hf_r2 = stacked_regs[2];
    g_app_diag.hf_r3 = stacked_regs[3];
    g_app_diag.hf_r12 = stacked_regs[4];
    g_app_diag.hf_lr = stacked_regs[5];
    g_app_diag.hf_pc = stacked_regs[6];
    g_app_diag.hf_sp = (uint32_t)stacked_regs;
  }

  g_app_diag.hf_cfsr = SCB->CFSR;
  g_app_diag.hf_hfsr = SCB->HFSR;
  g_app_diag.hf_mmfar = SCB->MMFAR;
  g_app_diag.hf_bfar = SCB->BFAR;
  g_app_diag.hf_afsr = SCB->AFSR;

  /* Mark "fault captured". */
  g_app_diag.last_mark = 0xFAu; /* generic fault marker */
  g_app_diag.last_mark_ms = HAL_GetTick();
}
