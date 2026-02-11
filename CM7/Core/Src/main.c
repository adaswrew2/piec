/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stm32h7xx_hal_hsem.h"
#include "lwip.h"
#include "core_cm7.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "netcmd.h"
#include "modules.h"
#include "app_diag.h"
#include "app_config.h"
#include "ethernetif.h"
#include "lwip/netif.h"
#include "lwip/ip4_addr.h"
#include "lwip/etharp.h"
/* USER CODE END Includes */
/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */
/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* DUAL_CORE_BOOT_SYNC_SEQUENCE: Define for dual core boot synchronization    */
/*                             demonstration code based on hardware semaphore */
/* This define is present in both CM7/CM4 projects                            */
/* To comment when developping/debugging on a single core                     */
#define DUAL_CORE_BOOT_SYNC_SEQUENCE

#ifndef HSEM_ID_0
#define HSEM_ID_0 (0U)
#endif
/* USER CODE END PD */
/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */
/* Private variables ---------------------------------------------------------*/
COM_InitTypeDef BspCOMInit;
__IO uint32_t BspButtonState = BUTTON_RELEASED;
UART_HandleTypeDef huart4;
/* USER CODE BEGIN PV */
extern ETH_HandleTypeDef heth;
extern struct netif gnetif;
#if defined(SURE_LINK_CHECK_ENABLE) && (SURE_LINK_CHECK_ENABLE != 0)
static uint32_t t_link = 0;
#endif
static uint32_t t_link_bootstrap = 0;
#if defined(DEBUG) && defined(SURE_NET_DIAG)
static uint32_t t_stat = 0;
#endif
#if defined(SURE_LINK_CHECK_ENABLE) && (SURE_LINK_CHECK_ENABLE != 0)
static uint8_t last_link = 0;
static uint8_t last_up = 0;
#endif
/* USER CODE END PV */
/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_UART4_Init(void);
/* USER CODE BEGIN PFP */static void PrintNetInfo(const char *tag);void MX_LWIP_Process(void);
/* USER CODE END PFP */
/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


static volatile uint32_t g_swv_cpu_hz   = 0U;
static volatile uint32_t g_swv_swo_hz   = 2000000U; /* must match CubeIDE SWO Clock (kHz*1000) */
static volatile uint32_t g_swv_tpi_acpr = 0U;
static volatile uint32_t g_swv_itm_tcr  = 0U;
static volatile uint32_t g_swv_itm_ter  = 0U;
/*
 * SWV/ITM init for STM32H7 (Cortex-M7).
 * Call AFTER SystemClock_Config() so SystemCoreClock is correct.
 */
extern ETH_HandleTypeDef heth;

#ifndef PHY_ADDR
/* Prefer existing project macro if present */
#if defined(LAN8742A_PHY_ADDRESS)
  #define PHY_ADDR  LAN8742A_PHY_ADDRESS
#elif defined(LAN8742_PHY_ADDRESS)
  #define PHY_ADDR  LAN8742_PHY_ADDRESS
#elif defined(PHY_ADDRESS)
  #define PHY_ADDR  PHY_ADDRESS
#else
  /* Fallback (common on Nucleo-LAN8742): PHY addr = 0 */
  #define PHY_ADDR  0u
#endif
#endif

#if defined(APP_ETH_FORCE_AUTONEG_RESTART) && (APP_ETH_FORCE_AUTONEG_RESTART != 0)
static void ETH_PHY_Wakeup_Autoneg(void)
{
  uint32_t bmcr = 0;

  /* BMCR (Basic Control Register) = reg 0x00
     bit11: Power Down
     bit12: Auto-Negotiation Enable
     bit9 : Restart Auto-Negotiation
  */
  if (HAL_ETH_ReadPHYRegister(&heth, PHY_ADDR, 0x00u, &bmcr) != HAL_OK)
    return;

  bmcr &= ~(1u << 11);              /* clear PowerDown */
  bmcr |=  (1u << 12);              /* enable autoneg */
  bmcr |=  (1u << 9);               /* restart autoneg */

  (void)HAL_ETH_WritePHYRegister(&heth, PHY_ADDR, 0x00u, bmcr);

  HAL_Delay(300);
}
#endif

static void SWV_ITM_Init(void)
{
  /* Freeze watchdogs while the core is halted by the debugger (avoids unexpected resets). */
#if defined(DBGMCU) && defined(DBGMCU_APB4FZ1_DBG_IWDG1_STOP)
  DBGMCU->APB4FZ1 |= DBGMCU_APB4FZ1_DBG_IWDG1_STOP;
#endif
#if defined(DBGMCU) && defined(DBGMCU_APB4FZ1_DBG_IWDG2_STOP)
  DBGMCU->APB4FZ1 |= DBGMCU_APB4FZ1_DBG_IWDG2_STOP;
#endif
#if defined(DBGMCU) && defined(DBGMCU_APB4FZ1_DBG_WWDG1_STOP)
  DBGMCU->APB4FZ1 |= DBGMCU_APB4FZ1_DBG_WWDG1_STOP;
#endif
  SystemCoreClockUpdate();
  const uint32_t cpu_hz = SystemCoreClock;
  const uint32_t swo_hz = g_swv_swo_hz;
  g_swv_cpu_hz = cpu_hz;
  /* Enable trace in core debug */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  /* Configure TPIU for async SWO (NRZ) */
  TPI->SPPR = 2U; /* 2 = NRZ/USART style */
  TPI->FFCR = 0U;
  /* Configure SWO prescaler: SWO = cpu_hz / (ACPR+1) */
  if ((swo_hz > 0U) && (cpu_hz >= swo_hz))
  {
    TPI->ACPR = (cpu_hz / swo_hz) - 1U;
  }
  else
  {
    TPI->ACPR = 0U;
  }
  /* Unlock ITM (if present) */
  ITM->LAR = 0xC5ACCE55U;
  /* Enable stimulus port 0 */
  ITM->TER = 1UL << 0;
  /*
   * ITM->TCR bits (ARMv7-M):
   * [0] ITMENA, [1] TSENA, [2] SYNCENA, [3] TXENA, [4] SWOENA, [23:16] TraceBusID.
   * Some CMSIS versions miss named masks for TXENA, so we set bits explicitly.
   */
  ITM->TCR =
      (1UL << 0)  |  /* ITMENA */
      (1UL << 1)  |  /* TSENA */
      (1UL << 2)  |  /* SYNCENA */
      (1UL << 3)  |  /* TXENA */
      (1UL << 4)  |  /* SWOENA */
      (1UL << 16);   /* TraceBusID = 1 */
  g_swv_tpi_acpr = TPI->ACPR;
  g_swv_itm_tcr  = ITM->TCR;
  g_swv_itm_ter  = ITM->TER;
}
/* Redirect printf() to SWV ITM stimulus port 0 (CubeIDE: SWV ITM Data Console / Port 0). */
int _write(int file, char *ptr, int len)
{
  (void)file;

  /* If core is not in debug mode – do not use ITM (avoid blocking). */
  if ((CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) == 0U)
    return len;

  /* Trace must be enabled. */
  if ((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) == 0U)
    return len;

  /* ITM must be enabled and port 0 enabled. */
  if ((ITM->TCR & ITM_TCR_ITMENA_Msk) == 0U)
    return len;
  if ((ITM->TER & 1UL) == 0U)
    return len;

  for (int i = 0; i < len; i++)
  {
    uint8_t ch = (uint8_t)ptr[i];

    /* CRLF: emit '\r' before '\n' when possible (non-blocking). */
    if (ch == '\n')
    {
      if (ITM->PORT[0].u32 != 0U)
        ITM->PORT[0].u8 = (uint8_t)'\r';
    }

    /* Send only when port ready, otherwise drop the character. */
    if (ITM->PORT[0].u32 != 0U)
      ITM->PORT[0].u8 = ch;
  }

  return len;
}

/* Modbus/RS485 code moved to separate module files (see modules.c). */

/* USER CODE END 0 */
/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */
/* USER CODE BEGIN Boot_Mode_Sequence_0 */
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
  int32_t timeout;
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */
/* USER CODE END Boot_Mode_Sequence_0 */
/* USER CODE BEGIN Boot_Mode_Sequence_1 */
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
  /* Best-effort pre-sync: final decision is done later with ms timeout. */
  timeout = 0xFFFF;
  while((__HAL_RCC_GET_FLAG(RCC_FLAG_D2CKRDY) != RESET) && (timeout-- > 0));
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */
/* USER CODE END Boot_Mode_Sequence_1 */
  /* MCU Configuration--------------------------------------------------------*/
  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();


  /* USER CODE BEGIN Init */
  /* USER CODE END Init */
  /* Configure the system clock */
  SystemClock_Config();
  app_diag_boot();
  app_diag_mark(0x4D583031);// "MX01"
/* USER CODE BEGIN Boot_Mode_Sequence_2 */
/* SWV/ITM must be initialized after SystemClock_Config() */
  if ((CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) != 0U)
  {
    SWV_ITM_Init();
    setvbuf(stdout, NULL, _IONBF, 0);
    printf("[SWV] cpu=%lu Hz, swo=%lu Hz, acpr=%lu, TCR=0x%08lX, TER=0x%08lX\r\n",
           (unsigned long)g_swv_cpu_hz,
           (unsigned long)g_swv_swo_hz,
           (unsigned long)g_swv_tpi_acpr,
           (unsigned long)g_swv_itm_tcr,
           (unsigned long)g_swv_itm_ter);
  }
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
/* When system initialization is finished, Cortex-M7 will release Cortex-M4 by means of
HSEM notification */
/*HW semaphore Clock enable*/
  app_diag_mark(APP_DIAG_TAG4('C', '4', 'R', 'L'));
  __HAL_RCC_HSEM_CLK_ENABLE();
  HAL_HSEM_FastTake(HSEM_ID_0);
  HAL_HSEM_Release(HSEM_ID_0, 0);

  /* Poczekaj aż D2 wróci (ETH jest w domenie D2) */
  const uint32_t cm4_sync_t0 = HAL_GetTick();
  while ((__HAL_RCC_GET_FLAG(RCC_FLAG_D2CKRDY) == RESET) &&
         ((HAL_GetTick() - cm4_sync_t0) < (uint32_t)APP_CM4_SYNC_TIMEOUT_MS))
  {
    /* wait */
  }
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_D2CKRDY) == RESET)
  {
#if APP_CM4_REQUIRED
    app_diag_mark(APP_DIAG_TAG4('C', '4', 'T', 'O'));
    Error_Handler();
#else
    app_diag_mark(APP_DIAG_TAG4('C', '4', 'S', 'K'));
#endif
  }
  else
  {
    app_diag_mark(APP_DIAG_TAG4('C', '4', 'O', 'K'));
  }

#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */
/* USER CODE END Boot_Mode_Sequence_2 */
  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */
  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  HAL_Delay(50);
  MX_LWIP_Init();
#if defined(APP_ETH_FORCE_AUTONEG_RESTART) && (APP_ETH_FORCE_AUTONEG_RESTART != 0)
  ETH_PHY_Wakeup_Autoneg();
#endif
#if defined(APP_ETH_BOOT_LINK_SETTLE_MS) && (APP_ETH_BOOT_LINK_SETTLE_MS > 0)
  /* Optional one-shot link settle during boot. Disabled by default to keep startup non-blocking. */
  {
    const uint32_t t0 = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - t0) < (uint32_t)APP_ETH_BOOT_LINK_SETTLE_MS)
    {
      ethernet_link_check_state(&gnetif);
      if (netif_is_link_up(&gnetif) && netif_is_up(&gnetif))
      {
        break;
      }
      HAL_Delay(100);
    }
  }
#else
  /* Non-blocking boot path: single kick, then periodic bootstrap in main loop. */
  ethernet_link_check_state(&gnetif);
#endif
  if (netif_is_link_up(&gnetif) && netif_is_up(&gnetif))
  {
    etharp_gratuitous(&gnetif);
  }
  MX_UART4_Init();
  netcmd_init();
  modules_init();
  /* USER CODE BEGIN 2 */
  /*
   * Production note:
   * - Do not block here with HAL_Delay() / long UART receive timeouts.
   * - Any one-time UART self-test should be explicitly enabled when needed.
   */
#if defined(SURE_UART4_SELFTEST)
  /* Optional UART4 self-test (enable by adding -DSURE_UART4_SELFTEST in build flags) */
  const uint8_t tx[] = "UART4 SELFTEST\r\n";
  uint8_t rx[32] = {0};
  (void)HAL_UART_Transmit(&huart4, (uint8_t*)tx, sizeof(tx) - 1U, 20U);
  (void)HAL_UART_Receive(&huart4, rx, sizeof(rx) - 1U, 50U);
#endif
  /* LwIP application init */

#if defined(DEBUG)
  PrintNetInfo("boot");
  printf("\r\n[CM7] netcmd ready\r\n");
#endif
/* USER CODE END 2 */
  /* Initialize leds */
  BSP_LED_Init(LED_GREEN);
  BSP_LED_Init(LED_YELLOW);
  BSP_LED_Init(LED_RED);
  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);
  /* Initialize COM1 port (115200, 8 bits (7-bit data + 1 stop bit), no parity */
  BspCOMInit.BaudRate   = 115200;
  BspCOMInit.WordLength = COM_WORDLENGTH_8B;
  BspCOMInit.StopBits   = COM_STOPBITS_1;
  BspCOMInit.Parity     = COM_PARITY_NONE;
  BspCOMInit.HwFlowCtl  = COM_HWCONTROL_NONE;
  if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN BSP */
#if defined(DEBUG)
  printf("[BSP] ready\r\n");
#endif
  /* Keep only a simple heartbeat LED. */
  BSP_LED_On(LED_GREEN);
/* USER CODE END BSP */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  /* Non-blocking main loop:
   * - keep MX_LWIP_Process() running as often as possible
   * - avoid HAL_Delay() (it starves LwIP and makes the UI feel "laggy")
   */
  while (1)
  {
    app_diag_mark(0x4C573031);// "LW01"
    MX_LWIP_Process();
    app_diag_mark(0x4C573032);// "LW02"
    const uint32_t now = HAL_GetTick();

    /* Bootstrap Ethernet link if PHY autoneg finished after startup path. */
    if (!(netif_is_link_up(&gnetif) && netif_is_up(&gnetif)))
    {
      if ((int32_t)(now - t_link_bootstrap) >= 200)
      {
        t_link_bootstrap = now;
        ethernet_link_check_state(&gnetif);
        if (netif_is_link_up(&gnetif) && netif_is_up(&gnetif))
        {
          etharp_gratuitous(&gnetif);
        }
      }
    }

    modules_task(now);
/* USER button: keep it lightweight (toggle just one LED) */
    if (BspButtonState == BUTTON_PRESSED)
    {
      BspButtonState = BUTTON_RELEASED;
      BSP_LED_Toggle(LED_GREEN);
    }
    /*
     * PHY link check (LAN8742 over MDIO).
     *
     * On some builds/boards the MDIO read can occasionally stall long enough
     * to starve the watchdog and cause a reset. For a fixed wired installation
     * (static IP), link polling is not required for normal operation.
     *
     * Enable only if you really need automatic cable-unplug handling:
     *   add -DSURE_LINK_CHECK_ENABLE=1
     */
#if defined(SURE_LINK_CHECK_ENABLE) && (SURE_LINK_CHECK_ENABLE != 0)
    if ((int32_t)(now - t_link) >= 200)
    {
      t_link = now;
      ethernet_link_check_state(&gnetif);
      const uint8_t link = (uint8_t)netif_is_link_up(&gnetif);
      const uint8_t up   = (uint8_t)netif_is_up(&gnetif);
      if ((link && up) && !(last_link && last_up))
      {
        /* Link came up: announce and refresh ARP */
        etharp_gratuitous(&gnetif);
#if defined(DEBUG)
        PrintNetInfo("LINK UP");
#endif
      }
      else if (!(link && up) && (last_link && last_up))
      {
#if defined(DEBUG)
        printf("[NET] LINK DOWN\r\n");
#endif
      }
      last_link = link;
      last_up   = up;
    }
#endif
#if defined(DEBUG) && defined(SURE_NET_DIAG)
    /* Optional periodic diagnostics (disabled by default): -DSURE_NET_DIAG */
    if ((int32_t)(now - t_stat) >= 60000)
    {
      t_stat = now;
      PrintNetInfo("tick");
    }
#endif
/* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}
/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_DIRECT_SMPS_SUPPLY);
  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);
  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}
  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}
/**
  * @brief UART4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART4_Init(void)
{
  /* USER CODE BEGIN UART4_Init 0 */
  /* USER CODE END UART4_Init 0 */
  /* USER CODE BEGIN UART4_Init 1 */
  /* USER CODE END UART4_Init 1 */
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 9600;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  huart4.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart4.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart4.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart4, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart4, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART4_Init 2 */
  /* USER CODE END UART4_Init 2 */
}
/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* USER CODE END MX_GPIO_Init_1 */
  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  /*Configure GPIO pins : PA11 PA12 */
  GPIO_InitStruct.Pin = GPIO_PIN_11|GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF10_OTG1_FS;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}
/* USER CODE BEGIN 4 */
static void PrintNetInfo(const char *tag)
{
  if (tag == NULL) { tag = ""; }
  printf("\r\n=== Net Info [%s] ===\r\n", tag);
  printf("MAC  : %02X:%02X:%02X:%02X:%02X:%02X\r\n",
         gnetif.hwaddr[0], gnetif.hwaddr[1], gnetif.hwaddr[2],
         gnetif.hwaddr[3], gnetif.hwaddr[4], gnetif.hwaddr[5]);
  printf("IP   : %s\r\n", ip4addr_ntoa(netif_ip4_addr(&gnetif)));
  printf("MASK : %s\r\n", ip4addr_ntoa(netif_ip4_netmask(&gnetif)));
  printf("GW   : %s\r\n", ip4addr_ntoa(netif_ip4_gw(&gnetif)));
  printf("LINK : %s\r\n", netif_is_link_up(&gnetif) ? "UP" : "DOWN");
  printf("UP   : %s\r\n", netif_is_up(&gnetif) ? "UP" : "DOWN");
}
/* USER CODE END 4 */
/**
  * @brief  BSP Push Button callback
  * @param  Button Specifies the pressed button
  * @retval None
  */
void BSP_PB_Callback(Button_TypeDef Button)
{
  if (Button == BUTTON_USER)
  {
    BspButtonState = BUTTON_PRESSED;
    modules_request_temp_now();
  }
}
/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
