/* FreeRTOS fault hooks (configCHECK_FOR_STACK_OVERFLOW = 2, configUSE_MALLOC_FAILED_HOOK = 1).
 * Both halt rather than limp on with a corrupted stack or a NULL the caller didn't check.
 * Nothing here prints or allocates: the stack may already be damaged. Read g_rtos_fault and
 * g_rtos_fault_task in the debugger to see what happened. */
#include "FreeRTOS.h"
#include "task.h"
#include "stm32c5xx.h"

typedef enum {
  RTOS_FAULT_NONE = 0,
  RTOS_FAULT_MALLOC_FAILED,
  RTOS_FAULT_STACK_OVERFLOW,
} rtos_fault_t;

volatile rtos_fault_t g_rtos_fault;
/* Points into the offending task's TCB (not its stack), so it survives the overflow */
volatile const char *g_rtos_fault_task;

static void rtos_halt(rtos_fault_t fault, const char *task_name)
{
  taskDISABLE_INTERRUPTS();
  g_rtos_fault = fault;
  g_rtos_fault_task = task_name;
  /* Stop in the debugger if one is attached; otherwise spin (BKPT with no debugger would HardFault) */
  if ((DCB->DHCSR & DCB_DHCSR_C_DEBUGEN_Msk) != 0u)
  {
    __BKPT(0);
  }
  for (;;)
  {
  }
}

void vApplicationMallocFailedHook(void)
{
  rtos_halt(RTOS_FAULT_MALLOC_FAILED, pcTaskGetName(NULL));
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
  (void)task;
  rtos_halt(RTOS_FAULT_STACK_OVERFLOW, name);
}
