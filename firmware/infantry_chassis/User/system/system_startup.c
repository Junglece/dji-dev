/* 本APP的初始化清单和全部静态任务资源，不执行控制循环。 */
#include "system_startup.h"
#include "task_control.h"
#include "task_system.h"
#include "system_state.h"
#include "host_parameters.h"
#include "host_link.h"
#include "host_debug_exports.h"
#include "chassis_control.h"
#include "board/board_spi.h"
#include "board/board_can.h"
#include "board/board_uart.h"
#include "FreeRTOS.h"
#include "task.h"

/* 全部自定义任务资源集中在这里；F407每个StackType_t word为4字节。 */
#define SYSTEM_CAN_TX_STACK_WORDS 512u
#define SYSTEM_UART_TX_STACK_WORDS 512u
#define SYSTEM_HOST_RX_STACK_WORDS 512u
#define SYSTEM_CONTROL_STACK_WORDS 1024u
#define SYSTEM_SYSTEM_STACK_WORDS 512u

static StaticTask_t s_can_tx_tcb;
static StackType_t s_can_tx_stack[SYSTEM_CAN_TX_STACK_WORDS];
static StaticTask_t s_uart_tx_tcb;
static StackType_t s_uart_tx_stack[SYSTEM_UART_TX_STACK_WORDS];
static StaticTask_t s_host_rx_tcb;
static StackType_t s_host_rx_stack[SYSTEM_HOST_RX_STACK_WORDS];
static StaticTask_t s_control_tcb;
static StackType_t s_control_stack[SYSTEM_CONTROL_STACK_WORDS];
static StaticTask_t s_system_tcb;
static StackType_t s_system_stack[SYSTEM_SYSTEM_STACK_WORDS];

/* 逻辑端点绑定；实际外设与DMA存储归Board。 */
static const BoardUartId_e s_host_uart = BOARD_UART_1;

/* main在调度器前调用一次：初始化私有对象，然后逐项创建五个任务。 */
int SystemStartup_InitAndCreateTasks(void)
{
    int can_ok;
    TaskHandle_t uart_tx_task, host_rx_task;

    /* 公共对象、应用实例和观测目录；不启动运行期外设。 */
    if (!SystemState_Init()) return 0;
    if (!HostParameters_Init()) return 0;
    (void)BoardSpi_Init();
    (void)HostDebugExports_Init();
    can_ok = Can_Init();
    /* 初始化电机和命令组；失败仅禁用底盘电机控制，不阻断主机任务与升级入口。 */
    if (can_ok)
    {
        (void)ChassisControl_Init();
    }
    if (!UartTx_Init(s_host_uart)) return 0;

    /* 名称、入口、参数、栈、优先级全部展开；模块内不再创建任务。 */
    if (can_ok)
        (void)xTaskCreateStatic(CanTx_Task, "CanTx", SYSTEM_CAN_TX_STACK_WORDS, 0,
                                    tskIDLE_PRIORITY + 4u, s_can_tx_stack, &s_can_tx_tcb);
    uart_tx_task = xTaskCreateStatic(UartTx_Task, "UartTx", SYSTEM_UART_TX_STACK_WORDS, 0,
                                    tskIDLE_PRIORITY + 4u, s_uart_tx_stack, &s_uart_tx_tcb);
    host_rx_task = xTaskCreateStatic(HostLink_RxTask, "HostRx", SYSTEM_HOST_RX_STACK_WORDS, (void *)&s_host_uart,
                                    tskIDLE_PRIORITY + 5u, s_host_rx_stack, &s_host_rx_tcb);
    /* 控制循环含CAN提交，不能使用未建完整的CAN队列。 */
    if (can_ok)
        (void)xTaskCreateStatic(Control_Task, "Control", SYSTEM_CONTROL_STACK_WORDS, 0,
                                    tskIDLE_PRIORITY + 6u, s_control_stack, &s_control_tcb);
    (void)xTaskCreateStatic(System_Task, "AppSystem", SYSTEM_SYSTEM_STACK_WORDS, 0,
                                    tskIDLE_PRIORITY + 2u, s_system_stack, &s_system_tcb);
    /* 只要求主机收发可用；其他任务创建失败不重试、不阻断调度器。 */
    return uart_tx_task != 0 && host_rx_task != 0;
}
