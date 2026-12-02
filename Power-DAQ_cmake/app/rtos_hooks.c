/**
 * @file rtos_hooks.c
 * @brief FreeRTOS stack-overflow and malloc-failed hooks.
 *
 * Both halt rather than run on with a corrupted stack or an unchecked NULL. No printing or
 * allocation, since the stack may be damaged; read g_rtos_fault and g_rtos_fault_task in the debugger.
 */
#include "FreeRTOS.h"
#include "task.h"
#include "stm32c5xx.h"

/** @brief Which hook halted the system. */
typedef enum {
  RTOS_FAULT_NONE = 0,         /**< No fault */
  RTOS_FAULT_MALLOC_FAILED,    /**< pvPortMalloc() returned NULL */
  RTOS_FAULT_STACK_OVERFLOW,   /**< A task overflowed its stack */
} rtos_fault_t;

/** @brief Fault that halted the system; read in the debugger. */
volatile rtos_fault_t g_rtos_fault;
/** @brief Name of the faulting task. Points into its TCB (not its stack), so it survives the overflow. */
volatile const char *g_rtos_fault_task;

/**
 * @brief Records the fault and halts: breakpoint if a debugger is attached, otherwise spins forever.
 *
 * BKPT with no debugger would HardFault, hence the DHCSR check.
 *
 * @param fault     Fault to record.
 * @param task_name Name of the task that was running.
 */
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

/** @brief FreeRTOS hook called when pvPortMalloc() fails; halts via rtos_halt(). */
void vApplicationMallocFailedHook(void)
{
  rtos_halt(RTOS_FAULT_MALLOC_FAILED, pcTaskGetName(NULL));
}

/**
 * @brief FreeRTOS hook called when a task overflows its stack; halts via rtos_halt().
 * @param task Offending task (unused).
 * @param name Offending task's name.
 */
void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
  (void)task;
  rtos_halt(RTOS_FAULT_STACK_OVERFLOW, name);
}
