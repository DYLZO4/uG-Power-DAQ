#include "ptp_scope.h"
#include "eth_ptp.h"
#include "ptp_servo.h"
#include "ptp_slave.h"
#include "stm32_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>

static hal_uart_handle_t scope_uart;

static void scope_timestamp_task(void *arg)
{
  (void)arg;
  bool have_second = false;
  uint32_t previous_second = 0u;
  uint32_t previous_epoch = 0u;

  for (;;)
  {
    vTaskDelay(pdMS_TO_TICKS(1));

    ptp_clock_snapshot_t clock;
    int16_t utc_offset = PTP_DEFAULT_UTC_OFFSET_S;
    taskENTER_CRITICAL();
    bool valid = ptp_clock_snapshot(&clock) && ptp_servo_is_locked();
    (void)ptp_slave_utc_offset(&utc_offset);
    taskEXIT_CRITICAL();

    if (!valid)
    {
      have_second = false;
      continue;
    }

    uint32_t second = (uint32_t)(clock.time_ns / 1000000000ULL);
    if (!have_second || clock.epoch != previous_epoch)
    {
      /* Start with the next rollover, and discard the baseline after a clock step. */
      previous_second = second;
      previous_epoch = clock.epoch;
      have_second = true;
      continue;
    }
    if (second == previous_second)
    {
      continue;
    }
    previous_second = second;

    /* Labels the PPS rising edge at second. The UART start edge has software latency
     * and is deliberately not used for precise alignment. Match the DAQ's UTC offset. */
    char message[40];
    int length = snprintf(message, sizeof(message), "PPS,%lu,%d\r\n",
                          (unsigned long)second, (int)utc_offset);
    if (length > 0 && (size_t)length < sizeof(message))
    {
      /* Low-priority, bounded polling: acquisition and network tasks can preempt this. */
      (void)HAL_UART_Transmit(&scope_uart, message, (uint32_t)length, 5u);
    }
  }
}

bool ptp_scope_start(void)
{
  HAL_RCC_USART1_EnableClock();
  if (HAL_RCC_USART1_SetKernelClkSource(HAL_RCC_USART1_CLK_SRC_PCLK2) != HAL_OK ||
      HAL_UART_Init(&scope_uart, HAL_UART1) != HAL_OK)
  {
    return false;
  }

  const hal_uart_config_t uart_config = {
    .baud_rate = 1000000u,
    .clock_prescaler = HAL_UART_PRESCALER_DIV1,
    .word_length = HAL_UART_WORD_LENGTH_8_BIT,
    .stop_bits = HAL_UART_STOP_BIT_1,
    .parity = HAL_UART_PARITY_NONE,
    .direction = HAL_UART_DIRECTION_TX,
    .hw_flow_ctl = HAL_UART_HW_CONTROL_NONE,
    .oversampling = HAL_UART_OVERSAMPLING_16,
    .one_bit_sampling = HAL_UART_ONE_BIT_SAMPLE_DISABLE,
  };
  if (HAL_UART_SetConfig(&scope_uart, &uart_config) != HAL_OK)
  {
    return false;
  }

  HAL_RCC_GPIOA_EnableClock();
  const hal_gpio_config_t gpio_config = {
    .mode = HAL_GPIO_MODE_ALTERNATE,
    .output_type = HAL_GPIO_OUTPUT_PUSHPULL,
    .pull = HAL_GPIO_PULL_NO,
    .speed = HAL_GPIO_SPEED_FREQ_HIGH,
    .alternate = HAL_GPIO_AF_7,
  };
  HAL_GPIO_Init(HAL_GPIOA, HAL_GPIO_PIN_9, &gpio_config);

  return xTaskCreate(scope_timestamp_task, "PTPScope", 512u, NULL, 2u, NULL) == pdPASS;
}
