/* 本APP的初始化清单和全部静态任务资源，不执行控制循环。 */
#include "system_startup.h"
#include "task_control.h"
#include "task_system.h"
#include "system_state.h"
#include "host_parameters.h"
#include "host_link.h"
#include "host_debug_exports.h"
#include "device/bmi088/bmi088.h"
#include "device/referee/referee.h"
#include "device/dbus/dbus.h"
#include "board/board_spi.h"
#include "board/board_can.h"
#include "board/board_uart.h"
#include "FreeRTOS.h"
#include "task.h"

/* 全部自定义任务资源集中在这里；F407每个StackType_t word为4字节。 */
#define SYSTEM_CAN_TX_STACK_WORDS 512u
#define SYSTEM_UART_TX_STACK_WORDS 512u
#define SYSTEM_HOST_RX_STACK_WORDS 512u
#define SYSTEM_DBUS_STACK_WORDS 384u
#define SYSTEM_BMI088_STACK_WORDS 768u
#define SYSTEM_REFEREE_STACK_WORDS 512u
#define SYSTEM_CONTROL_STACK_WORDS 1024u
#define SYSTEM_SYSTEM_STACK_WORDS 512u

static StaticTask_t s_can_tx_tcb;
static StackType_t s_can_tx_stack[SYSTEM_CAN_TX_STACK_WORDS];
static StaticTask_t s_uart_tx_tcb;
static StackType_t s_uart_tx_stack[SYSTEM_UART_TX_STACK_WORDS];
static StaticTask_t s_host_rx_tcb;
static StackType_t s_host_rx_stack[SYSTEM_HOST_RX_STACK_WORDS];
static StaticTask_t s_dbus_tcb;
static StackType_t s_dbus_stack[SYSTEM_DBUS_STACK_WORDS];
static StaticTask_t s_bmi088_tcb;
static StackType_t s_bmi088_stack[SYSTEM_BMI088_STACK_WORDS];
static StaticTask_t s_referee_tcb;
static StackType_t s_referee_stack[SYSTEM_REFEREE_STACK_WORDS];
static StaticTask_t s_control_tcb;
static StackType_t s_control_stack[SYSTEM_CONTROL_STACK_WORDS];
static StaticTask_t s_system_tcb;
static StackType_t s_system_stack[SYSTEM_SYSTEM_STACK_WORDS];

/* 绑定设备逻辑端点；实际SPI和片选由Board持有。 */
static const Bmi088Connection_t s_bmi088_connection = {BOARD_SPI_IMU_GYRO, BOARD_SPI_IMU_ACCEL};

/* UART只绑定逻辑编号；实际HAL句柄及DMA存储归Board。 */
static const BoardUartId_e s_host_uart = BOARD_UART_1;
static const BoardUartId_e s_dbus_uart = BOARD_UART_3;
static const BoardUartId_e s_referee_uart = BOARD_UART_6;

/* main在调度器前调用一次：初始化私有对象，然后逐项创建八个任务。 */
int SystemStartup_InitAndCreateTasks(void)
{
    int spi_ok, can_ok, dbus_ok, bmi088_ok, referee_ok;
    TaskHandle_t uart_tx_task, host_rx_task;
    /* 公共对象、应用实例和观测目录；不启动运行期外设。 */
    if (!SystemState_Init()) return 0;
    if (!HostParameters_Init()) return 0;
    spi_ok = BoardSpi_Init();
    (void)HostDebugExports_Init();
    can_ok = Can_Init();
    if (!UartTx_Init(s_host_uart)) return 0;
    dbus_ok = Dbus_InitOutput();
    bmi088_ok = Bmi088_InitOutput();
    referee_ok = SYSTEM_USART6_REFEREE_ENABLED && Referee_InitOutput();

    /* 名称、入口、参数、栈、优先级全部展开；模块内不再创建任务。 */
    if (can_ok)
        (void)xTaskCreateStatic(CanTx_Task, "CanTx", SYSTEM_CAN_TX_STACK_WORDS, 0,
                                    tskIDLE_PRIORITY + 4u, s_can_tx_stack, &s_can_tx_tcb);
    uart_tx_task = xTaskCreateStatic(UartTx_Task, "UartTx", SYSTEM_UART_TX_STACK_WORDS, 0,
                                    tskIDLE_PRIORITY + 4u, s_uart_tx_stack, &s_uart_tx_tcb);
    host_rx_task = xTaskCreateStatic(HostLink_RxTask, "HostRx", SYSTEM_HOST_RX_STACK_WORDS, (void *)&s_host_uart,
                                    tskIDLE_PRIORITY + 5u, s_host_rx_stack, &s_host_rx_tcb);
    if (dbus_ok)
        (void)xTaskCreateStatic(Dbus_Task, "DbusRx", SYSTEM_DBUS_STACK_WORDS, (void *)&s_dbus_uart,
                                    tskIDLE_PRIORITY + 5u, s_dbus_stack, &s_dbus_tcb);
    if (spi_ok && bmi088_ok)
        (void)xTaskCreateStatic(Bmi088_Task, "Bmi088", SYSTEM_BMI088_STACK_WORDS, (void *)&s_bmi088_connection,
                                    tskIDLE_PRIORITY + 5u, s_bmi088_stack, &s_bmi088_tcb);
    if (referee_ok)
        (void)xTaskCreateStatic(Referee_Task, "RefereeRx", SYSTEM_REFEREE_STACK_WORDS, (void *)&s_referee_uart,
                                    tskIDLE_PRIORITY + 4u, s_referee_stack, &s_referee_tcb);
    /* 种子控制循环只负责节拍与遥测，不依赖CAN命令对象。 */
    (void)xTaskCreateStatic(Control_Task, "Control", SYSTEM_CONTROL_STACK_WORDS, 0,
                                    tskIDLE_PRIORITY + 6u, s_control_stack, &s_control_tcb);
    (void)xTaskCreateStatic(System_Task, "AppSystem", SYSTEM_SYSTEM_STACK_WORDS, 0,
                                    tskIDLE_PRIORITY + 2u, s_system_stack, &s_system_tcb);
    /* 只要求主机收发可用；其他任务创建失败不重试、不阻断调度器。 */
    return uart_tx_task != 0 && host_rx_task != 0;
}
