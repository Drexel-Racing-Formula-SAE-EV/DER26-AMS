/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f7xx_it.c
  * @brief   Interrupt Service Routines.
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
#include "app/update/can_dfu_app.h"
#include "stm32f7xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app/app.h"
#include "app/diagnostics/ams_perf.h"
#include "drivers/cell_monitor/ams_spi6_transport.h"
#include "logic/faults/ams_safety.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern CAN_HandleTypeDef hcan1;
extern TIM_HandleTypeDef htim2;
extern UART_HandleTypeDef huart3;
extern TIM_HandleTypeDef htim7;

/* USER CODE BEGIN EV */
extern app_data_t app;
/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M7 Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */
  const bool clock = __HAL_RCC_GET_IT(RCC_IT_CSS) != 0;
  __HAL_RCC_CLEAR_IT(RCC_IT_CSS);
  ams_safety_panic(clock ? AMS_PANIC_CLOCK : AMS_PANIC_NMI);
  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
  while (1)
  {
  }
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/* Preserve the pre-entry frame address and EXC_RETURN before any C
 * prologue. Panic handling uses a separate aligned MSP in case the
 * original stack was involved in the fault. The C path never returns. */
#define AMS_EXCEPTION_STACK_BYTES 1024
#define AMS_ASM_STRING_(x) #x
#define AMS_ASM_STRING(x) AMS_ASM_STRING_(x)
static uint8_t ams_exception_stack[AMS_EXCEPTION_STACK_BYTES]
    __attribute__((used, aligned(8)));

#define AMS_EXCEPTION_HANDLER(handler, reason)                            \
    __attribute__((naked)) void handler(void)                              \
    {                                                                     \
        __asm volatile ("cpsid i\n"                                       \
                        "mov r2, lr\n"                                    \
                        "tst r2, #4\n"                                    \
                        "ite eq\n"                                        \
                        "mrseq r1, msp\n"                                 \
                        "mrsne r1, psp\n"                                 \
                        "ldr r3, =ams_exception_stack + "                 \
                            AMS_ASM_STRING(AMS_EXCEPTION_STACK_BYTES) "\n"\
                        "msr msp, r3\n"                                   \
                        "movs r0, %0\n"                                   \
                        "b ams_safety_exception_panic\n"                  \
                        : : "I" (reason) : "memory");                     \
    }

AMS_EXCEPTION_HANDLER(HardFault_Handler, AMS_PANIC_HARDFAULT)
AMS_EXCEPTION_HANDLER(MemManage_Handler, AMS_PANIC_MEMMANAGE)
AMS_EXCEPTION_HANDLER(BusFault_Handler, AMS_PANIC_BUSFAULT)
AMS_EXCEPTION_HANDLER(UsageFault_Handler, AMS_PANIC_USAGEFAULT)

#undef AMS_EXCEPTION_HANDLER
#undef AMS_ASM_STRING
#undef AMS_ASM_STRING_
#undef AMS_EXCEPTION_STACK_BYTES

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/******************************************************************************/
/* STM32F7xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32f7xx.s).                    */
/******************************************************************************/

/**
  * @brief This function handles CAN1 TX interrupts.
  */
void CAN1_TX_IRQHandler(void)
{
  ams_perf_irq_enter();
  /* TX-mailbox-empty notifications are enabled by canbus.c so the
   * asynchronous scheduler can retire mailbox tokens and pump the next
   * protected/detail frame without polling. */
  canbus_irq_handler(&hcan1);

  ams_perf_irq_exit();
}

/**
  * @brief This function handles CAN1 RX0 interrupts.
  */
void CAN1_RX0_IRQHandler(void)
{
  ams_perf_irq_enter();
  /* USER CODE BEGIN CAN1_RX0_IRQn 0 */

  /* USER CODE END CAN1_RX0_IRQn 0 */
  canbus_irq_handler(&hcan1);
  /* USER CODE BEGIN CAN1_RX0_IRQn 1 */

  /* USER CODE END CAN1_RX0_IRQn 1 */

  ams_perf_irq_exit();
}

/**
  * @brief This function handles CAN1 status/error interrupts.
  */
void CAN1_SCE_IRQHandler(void)
{
  ams_perf_irq_enter();
  canbus_irq_handler(&hcan1);

  ams_perf_irq_exit();
}

/**
  * @brief This function handles TIM2 global interrupt.
  */
void TIM2_IRQHandler(void)
{
  ams_perf_irq_enter();
  /* USER CODE BEGIN TIM2_IRQn 0 */

  /* USER CODE END TIM2_IRQn 0 */
  HAL_TIM_IRQHandler(&htim2);
  /* USER CODE BEGIN TIM2_IRQn 1 */

  /* USER CODE END TIM2_IRQn 1 */

  ams_perf_irq_exit();
}

/**
  * @brief This function handles USART3 global interrupt.
  */
void USART3_IRQHandler(void)
{
  ams_perf_irq_enter();
  /* USER CODE BEGIN USART3_IRQn 0 */

  /* USER CODE END USART3_IRQn 0 */
#if AMS_ENABLE_CLI
  HAL_UART_IRQHandler(&huart3);
#elif AMS_DFU_SERIAL
  can_dfu_serial_irq();
#endif
  /* USER CODE BEGIN USART3_IRQn 1 */

  /* USER CODE END USART3_IRQn 1 */

  ams_perf_irq_exit();
}

/**
  * @brief This function handles TIM7 global interrupt.
  */
void TIM7_IRQHandler(void)
{
  ams_perf_irq_enter();
  /* USER CODE BEGIN TIM7_IRQn 0 */

  /* USER CODE END TIM7_IRQn 0 */
  HAL_TIM_IRQHandler(&htim7);
  /* USER CODE BEGIN TIM7_IRQn 1 */

  /* USER CODE END TIM7_IRQn 1 */

  ams_perf_irq_exit();
}

/* USER CODE BEGIN 1 */
#if AMS_ENABLE_CLI
static void wake_cli(const cli_device_t *cli)
{
    if(cli->msg_pending) task_wake_isr(app.cli_task);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    cli_device_t *cli = &app.board.cli;

    if((huart == NULL) || (cli->huart == NULL) || (huart->Instance != cli->huart->Instance))
    {
        return;
    }

#if AMS_CLI_UART_DMA
    cli_uart_dma_rx_event(cli);
    wake_cli(cli);
    return;
#endif
    /* RX ISR only receives bytes and re-arms RX. All CLI output happens from
     * the CLI task through cli_printline(). */
    cli_uart_rx_complete(cli);
    wake_cli(cli);
}

#if AMS_CLI_UART_DMA
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart,uint16_t size)
{
    (void)size;
    cli_device_t *cli=&app.board.cli;
    if(huart && cli->huart && huart==cli->huart)
    {
        cli_uart_dma_rx_event(cli);
        wake_cli(cli);
    }
}
void DMA1_Stream1_IRQHandler(void)
{
    ams_perf_irq_enter();cli_uart_dma_irq(&app.board.cli);ams_perf_irq_exit();
}
void DMA1_Stream3_IRQHandler(void)
{
    ams_perf_irq_enter();cli_uart_dma_tx_irq(&app.board.cli);ams_perf_irq_exit();
}
#endif

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    cli_device_t *cli=&app.board.cli;
    if(huart && cli->huart && huart->Instance==cli->huart->Instance)
        cli_uart_tx_complete(cli);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    cli_device_t *cli = &app.board.cli;
    uint32_t error_code;
    HAL_StatusTypeDef status;

    if((huart == NULL) || (cli->huart == NULL) || (huart->Instance != cli->huart->Instance))
    {
        return;
    }

#if AMS_CLI_UART_DMA
    /* HAL may already be aborting RX DMA asynchronously. Task service owns
     * reinitialization; never start another DMA inside that error callback. */
    cli->rx_dma_recover_pending=true;
    cli->index=0;cli->rx_discard_line=true;
    cli_uart_note_error(cli,HAL_UART_GetError(huart));
    task_wake_isr(app.cli_task);
    return;
#endif
    error_code = HAL_UART_GetError(huart);
    cli_uart_note_error(cli, error_code);

    /* Preserve a completed pending command, but discard a partial command
     * because a framing/noise/overrun event may have corrupted it. */
    cli->index = 0u;
    cli->line[0] = '\0';
    cli->rx_discard_line = true;

    __HAL_UART_CLEAR_FLAG(huart,
                          UART_CLEAR_OREF | UART_CLEAR_NEF |
                          UART_CLEAR_PEF | UART_CLEAR_FEF);
    __HAL_UART_SEND_REQ(huart, UART_RXDATA_FLUSH_REQUEST);
    huart->ErrorCode = HAL_UART_ERROR_NONE;

    /* ORE/RTO are blocking HAL errors, so RxState is normally READY here and
     * must be re-armed. For non-blocking PE/FE/NE errors reception can still be
     * BUSY_RX; the periodic task-side health service will recover any
     * inconsistent state that remains. */
    if(huart->RxState == HAL_UART_STATE_READY)
    {
        status = cli_uart_start_rx(cli);
        if(status == HAL_OK)
        {
            cli->rx_recovery_count++;
        }
    }
}
#endif /* AMS_ENABLE_CLI */

#if AMS_ADBMS_SPI_DMA
void DMA2_Stream5_IRQHandler(void) {
  ams_perf_irq_enter();
  ams_spi6_dma_irq(); /* its portYIELD_FROM_ISR() calls ams_perf_irq_exit() */
}
void DMA2_Stream6_IRQHandler(void) {
  ams_perf_irq_enter();
  ams_spi6_dma_irq(); /* its portYIELD_FROM_ISR() calls ams_perf_irq_exit() */
}
#endif

/* USER CODE END 1 */
