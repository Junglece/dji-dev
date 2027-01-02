/* 电机测试APP初始化与五个静态任务；未使用的Device保留编译但不启用。 */
#include "system_startup.h"
#include "task_control.h"
#include "task_system.h"
#include "system_state.h"
#include "host_parameters.h"
#include "host_link.h"
#include "host_debug_exports.h"
#include "motor_test.h"
#include "board/board_spi.h"
#include "board/board_can.h"
#include "board/board_uart.h"
#include "FreeRTOS.h"
#include "task.h"

#define SYSTEM_STACK_WORDS(stack) (sizeof(stack) / sizeof((stack)[0]))

static StaticTask_t s_can_tx_tcb, s_uart_tx_tcb, s_host_rx_tcb, s_control_tcb, s_system_tcb;
static StackType_t s_can_tx_stack[512], s_uart_tx_stack[512], s_host_rx_stack[768];
static StackType_t s_control_stack[1024], s_system_stack[512];
static const BoardUartId_e s_host_uart = BOARD_UART_1;

/* main调度器前调用；电机失败不阻断主机识别和升级。 */
int SystemStartup_InitAndCreateTasks(void)
{
    int can_ok;
    TaskHandle_t host_rx_task, uart_tx_task;
    if (!SystemState_Init() || !HostParameters_Init()) return 0;
    (void)BoardSpi_Init();
    (void)HostDebugExports_Init();
    can_ok = Can_Init();
    if (can_ok) (void)MotorTest_Init();
    if (!UartTx_Init(s_host_uart)) return 0;
    if (can_ok)
        (void)xTaskCreateStatic(CanTx_Task, "CanTx", SYSTEM_STACK_WORDS(s_can_tx_stack), 0,
            tskIDLE_PRIORITY + 4u, s_can_tx_stack, &s_can_tx_tcb);
    uart_tx_task = xTaskCreateStatic(UartTx_Task, "UartTx", SYSTEM_STACK_WORDS(s_uart_tx_stack), 0,
        tskIDLE_PRIORITY + 4u, s_uart_tx_stack, &s_uart_tx_tcb);
    host_rx_task = xTaskCreateStatic(HostLink_RxTask, "HostRx", SYSTEM_STACK_WORDS(s_host_rx_stack), (void *)&s_host_uart,
        tskIDLE_PRIORITY + 5u, s_host_rx_stack, &s_host_rx_tcb);
    if (can_ok)
        (void)xTaskCreateStatic(Control_Task, "Control", SYSTEM_STACK_WORDS(s_control_stack), 0,
            tskIDLE_PRIORITY + 6u, s_control_stack, &s_control_tcb);
    (void)xTaskCreateStatic(System_Task, "AppSystem", SYSTEM_STACK_WORDS(s_system_stack), 0,
        tskIDLE_PRIORITY + 2u, s_system_stack, &s_system_tcb);
    return host_rx_task != 0 && uart_tx_task != 0;
}
