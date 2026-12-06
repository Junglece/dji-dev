/* 本APP的初始化清单和全部静态任务资源，不执行控制循环。 */
#include "system_startup.h"
#include "task_control.h"
#include "task_system.h"
#include "system_state.h"
#include "host_parameters.h"
#include "host_link.h"
#include "host_debug_exports.h"
#include "gimbal_control.h"
#include "shooter_control.h"
#include "operator_command.h"
#include "robot_kinematics.h"
#include "robot_link.h"
#include "device/bmi088/bmi088.h"
#include "device/dbus/dbus.h"
#include "board/board_spi.h"
#include "board/board_can.h"
#include "board/board_uart.h"
#include "FreeRTOS.h"
#include "task.h"

#define SYSTEM_STACK_WORDS(stack) (sizeof(stack) / sizeof((stack)[0]))

/* 全部自定义任务资源集中在这里；F407每个StackType_t word为4字节。 */

static StaticTask_t s_can_tx_tcb;
static StackType_t s_can_tx_stack[512u];
static StaticTask_t s_uart_tx_tcb;
static StackType_t s_uart_tx_stack[512u];
static StaticTask_t s_host_rx_tcb;
static StackType_t s_host_rx_stack[640u]; /* 为512字节主机帧保留中断和上下文切换余量。 */
static StaticTask_t s_dbus_tcb;
static StackType_t s_dbus_stack[384u];
static StaticTask_t s_bmi088_tcb;
static StackType_t s_bmi088_stack[768u];
static StaticTask_t s_control_tcb;
static StackType_t s_control_stack[1024u];
static StaticTask_t s_system_tcb;
static StackType_t s_system_stack[512u];

/* 逻辑端点绑定；实际外设与DMA存储归Board。 */
static const BoardUartId_e s_host_uart = BOARD_UART_1;
static const BoardUartId_e s_dbus_uart = BOARD_UART_3;
static const Bmi088Connection_t s_bmi088_connection = {BOARD_SPI_IMU_GYRO, BOARD_SPI_IMU_ACCEL};

/* main在调度器前调用一次：初始化私有对象，然后逐项创建七个任务。 */
int SystemStartup_InitAndCreateTasks(void)
{
    int spi_ok, can_ok, dbus_ok, bmi088_ok;
    TaskHandle_t uart_tx_task, host_rx_task;

    /* 公共对象、应用实例和观测目录；不启动运行期外设。 */
    if (!SystemState_Init() || !HostParameters_Init()) return 0;
    spi_ok = BoardSpi_Init();
    OperatorCommand_Init();
    (void)GimbalControl_Init();
    (void)ShooterControl_Init();
    if (RobotKinematics_Init()) (void)RobotLink_Init();
    (void)HostDebugExports_Init();
    can_ok = Can_Init();
    if (!UartTx_Init(s_host_uart)) return 0;
    dbus_ok = Dbus_InitOutput();
    bmi088_ok = Bmi088_InitOutput();

    /* 名称、入口、参数、栈、优先级全部展开；模块内不再创建任务。 */
    if (can_ok)
        (void)xTaskCreateStatic(CanTx_Task, "CanTx", SYSTEM_STACK_WORDS(s_can_tx_stack), 0,
                                    tskIDLE_PRIORITY + 4u, s_can_tx_stack, &s_can_tx_tcb);
    uart_tx_task = xTaskCreateStatic(UartTx_Task, "UartTx", SYSTEM_STACK_WORDS(s_uart_tx_stack), 0,
                                    tskIDLE_PRIORITY + 4u, s_uart_tx_stack, &s_uart_tx_tcb);
    host_rx_task = xTaskCreateStatic(HostLink_RxTask, "HostRx", SYSTEM_STACK_WORDS(s_host_rx_stack), (void *)&s_host_uart,
                                    tskIDLE_PRIORITY + 5u, s_host_rx_stack, &s_host_rx_tcb);
    if (dbus_ok)
        (void)xTaskCreateStatic(Dbus_Task, "DbusRx", SYSTEM_STACK_WORDS(s_dbus_stack), (void *)&s_dbus_uart,
                                    tskIDLE_PRIORITY + 5u, s_dbus_stack, &s_dbus_tcb);
    if (spi_ok && bmi088_ok)
        (void)xTaskCreateStatic(Bmi088_Task, "Bmi088", SYSTEM_STACK_WORDS(s_bmi088_stack), (void *)&s_bmi088_connection,
                                    tskIDLE_PRIORITY + 5u, s_bmi088_stack, &s_bmi088_tcb);
    /* 绑定冲突时不运行电机控制，主机和基础通信仍可用。 */
    if (can_ok)
        (void)xTaskCreateStatic(Control_Task, "Control", SYSTEM_STACK_WORDS(s_control_stack), 0,
                                    tskIDLE_PRIORITY + 6u, s_control_stack, &s_control_tcb);
    (void)xTaskCreateStatic(System_Task, "AppSystem", SYSTEM_STACK_WORDS(s_system_stack), 0,
                                    tskIDLE_PRIORITY + 2u, s_system_stack, &s_system_tcb);
    /* 只要求主机收发可用；其他任务创建失败不重试、不阻断调度器。 */
    return uart_tx_task != 0 && host_rx_task != 0;
}
