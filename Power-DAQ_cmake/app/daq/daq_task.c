#include "daq_task.h"
#include "FreeRTOS.h"
#include "task.h"

void daq_task_run(void *pvParameters)
{
  (void) pvParameters;

  for (;;)
  {
    /* Infinite loop executing DAQTask functionality. */
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}
