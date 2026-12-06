# APP控制模块开发入口

种子、云台与底盘的User目录统一为system/service/host/device/board；各自独立编译，实际设备、业务参数和协议由本工程维护。公共底座同步不包含裁判Device自动接入，也不继承种子的实物验收。

现行：2026-10-25。目标是在种子派生工程的service新增运动逻辑，不修改已有Device、Board和设备私有算法。

## 1. 启动、任务与运动模块

新兵种从firmware/app的中性种子复制，目标RM_F407_Seed_App；该工程没有电机实例。Generic Omni Infantry 的云台业务位于firmware/generic_omni_infantry_gimbal，底盘业务位于firmware/generic_omni_infantry_chassis。下表gimbal_control指云台实例，不是每个APP必需的框架模块。

| 文件 | 负责 | 不负责 |
|---|---|---|
| system_state.* | STARTING/ACTIVE/MAINTENANCE与全局输出开关 | 目标生成、PID、CAN编码、任务创建 |
| system_startup.* | 对象初始化、全部任务的直接静态创建/资源/优先级/参数 | 控制顺序、任务循环、运行期硬件启动 |
| task_control.* | Control_Task循环：启动TIM7、等节拍、调用运动模块/提交CAN组/采样遥测 | PID公式、设备协议、创建其他任务 |
| task_system.* | System_Task循环：LED/按键/时间轴维护 | 控制启动、任务创建、PID |
| gimbal_control.* / chassis_control.* | 本机构默认参数、私有状态与控制：云台惯性/机械双环；底盘逆解、四轮及功率组合 | 原始操作映射、板间协议、任务创建、直接操作HAL |
| operator_command.* | 原始输入→统一操作指令队列 | PID、底盘逆解、CAN编码 |
| chassis_command.* | 云台板的平移坐标转换、跟随PD、底盘命令生成 | 电机PID、CAN编码 |
| robot_link.* | 整机消息编码/解码和接收结果；底盘命令、姿态、自瞄目标及裁判转发 | 操作映射、运动计算、公共CAN存储、任务创建 |
| robot_kinematics.* | 云台真实关节角、仰角、航向换算及姿态交付 | PID与控制输出 |

system_state/system_startup/task_system属于System；service/task_control属于业务循环。gimbal_control是现有云台的具体业务示例，位于其service目录，不是种子的基础模块。
新业务初始化失败只跳过该功能，不让整个启动退出；未初始化对象不得进入控制。任务仍集中按清单创建，无失败记录或自动重试。主机基础对象与收发任务是必要项。
没有隐藏的第二条控制路径，也不把云台/底盘封装放入单电机库。

## 2. 输出许可到底是什么

就是一个布尔值，不是主机续期窗口、复杂授权系统或新控制模式。

- 启动对象尚未建齐：STARTING，开关0。
- APP启动控制阶段：ACTIVE，开关1。
- 进入OTA：MAINTENANCE，开关0，直到复位。
- 开关1允许业务更新目标并计算；反馈入口管理设备上线和超时清零。
- 开关0时，Service显式Stop清目标/历史/输出；最终Submit(0)将本板各组填零。

停止遥测不改变这个开关，也不停止电机；停某台用DjiMotor_Stop。
维护时其他采集/通信任务仍运行，以完成应答和升级交接。
APP组合点在计算前和组提交前分别取一次开关；电机库不include system_state或task_system。

## 3. 新建一个运动文件

以下是单模块、单电机、CAN1的接口示例，不是可直接用于机构的控制算法；正式种子不会执行它。实际型号、ID、能力和PID由本APP的同一motion.c/.h的Config区定义MOTION_MOTOR_CONFIG，地址固定bus=1，不在设备库写实车默认值。

motion.h只公开两个函数：

```c
#include "device/dji_motor/dji_motor.h"
int Motion_Init(const DjiMotorConfig_t *config);
void Motion_Step(uint32_t now_us, uint32_t dt_us, int output_enabled);
```

motion.c私有持有实例，通过已有设备接口取得输入、设置目标并计算；不暴露实例指针：

```c
#include "motion.h"
#include "device/bmi088/bmi088.h"
#include "system_timebase_1mhz.h"

static const DjiMotorAddress_t s_motor = {0u, DJI_MOTOR_M, 0u}; /* CAN1, ESC 1 */
static int s_ready;

/* 调度器前调用一次；失败只跳过本运动模块，不重试。 */
int Motion_Init(const DjiMotorConfig_t *config)
{
    s_ready = DjiMotor_Init(s_motor, DJI_MOTOR_M3508_C620,
                            DJI_MOTOR_DRIVE_CURRENT, config);
    return s_ready;
}

/* 用IMU芯片轴角速度举例说明读取/给目标；实际运动算法在这里替换。 */
void Motion_Step(uint32_t now_us, uint32_t dt_us, int output_enabled)
{
    ImuOutput_t imu;
    if (!s_ready) return;

    (void)DjiMotor_UpdateFeedback(s_motor);
    if (!output_enabled || !Bmi088_GetOutput(&imu) ||
        (uint32_t)(SystemTimebase_NowUs() - imu.timestamp_us) >= 10000u ||
        !DjiMotor_SetPidSpeed(s_motor, imu.gyro_sensor_rad_s[2], dt_us))
    {
        DjiMotor_Stop(s_motor);
    }
    (void)now_us; /* 判龄读取实际当前时间。 */
}
```

10ms仅是该示例消费者的要求，不是新增全车保护。读取后取当前时间计算年龄，不能把本拍开始时间误当作所有后到样本的读取时间；IMU原始量与机体轴量也不是同一坐标。

接入只改本APP的以下位置：

| 位置 | 接入内容 |
|---|---|
| service/motion.c/.h | 上述Init、Step与私有实例，实际运动逻辑 |
| service/motion.c/.h 的 Config 区 | MOTION_MOTOR_CONFIG及本机构参数，不修改Device校验默认 |
| system/system_startup.c | include新模块/配置，在创建任务前调用(void)Motion_Init(&MOTION_MOTOR_CONFIG)；不加新任务 |
| service/task_control.c | include新模块和电机公开头，在Wait之后调用Step，算完后统一提交两路CAN固定组 |
| 本工程uvprojx | 登记新增.c，并保持分组与真实目录同名 |
| host/host_debug_exports.c | 需要观测/修改时才增加条目和owner适配；不维护PC逐变量名单 |

Control_Task循环的接入片段为：

```c
ServiceTimebase1kHz_Wait(&now_us, &dt_us);
Motion_Step(now_us, dt_us, SystemState_OutputAllowed());
(void)DjiMotor_Submit(SystemState_OutputAllowed(), 0);
HostDebug_TelemetryStep(now_us);
ServiceTimebase1kHz_EndPeriod(now_us);
```

任务、TIM7、UART/CAN发送循环、BMI088任务无需因此修改。无StepAll，多个电机仍逐台显式计算，同一总线算完再提交完整组。

增加第二台时，所属Service直接Init另一个地址；不再维护电机指针汇总表或显式组注册。一个地址只有一个业务写入者，全部业务算完后由task_control调用一次DjiMotor_Submit。

当前云台GimbalControl拥有两台运行实例；换应用时替换业务/配置/组合调用，不让两个模块同时驱动同一台。主机只读GetControl/GetState/GetOutput等副本，PID修改通过owner setter；不能为了调参返回可写实例指针。

## 4. 什么需要改，什么不需要改

新增已支持设备上的运动逻辑，只涉及：

1. APP的motion.c/.h（控制目标与实际运动逻辑）；
2. system_startup初始化实例；task_control接入Step；独立任务则在system_startup直接登记静态创建、栈和唤醒；
3. 实际增加/改变装配时，修改本APP config里的总线/型号/ID/方向/减速比和所选增益；
4. Keil登记新.c；需要PC观测/修改新变量时，再更新host_debug_exports静态目录。

不修改已有设备驱动、公共通信、单电机PID实现、主机逐变量名单或FreeRTOS生成文件。
Device编码器环不接受惯性反馈。Service读取IMU副本并在自己的惯性环计算归一化effort，再交SetEffort立即生成输出；无许可时Stop。普通关节可用SetPidPosition。惯性角速度与编码器速度不是等价反馈，不依赖Device私有PID。
“一份新.c就自动执行”并不是C工程的机制；一次APP组合/构建登记是必要且可见的操作。
新增以前未支持的硬件、总线或协议，仍需要对应驱动/绑定及CubeMX配置，不包含在此承诺内。

## 5. 新任务与新控制模块怎么选

- 需要每个1kHz控制拍运行：先写Step，接入现有TIM7控制任务；实测dt自动传入。
- 只有真实阻塞工作或独立数据到达所有者才新建任务，在system_startup调用xTaskCreateStatic。
- 新任务不会天然得到TIM7节拍；不要用vTaskDelay(1)假装完全等价的精确控制周期。
- 单电机UpdateFeedback/ControlStep只有一个任务所有者；主机只更新请求，不抢跑PID。
- 多消费者可以GetOutput/Peek同一IMU队列；不会拿走别人要用的样本。
- 同一CAN命令组只由一个APP提交位置负责，禁止两个任务提交半新半旧的组合。

## 6. 调参和验收

默认值放对应Service的C/H，按参数、私有状态、内部计算和公开接口分区；电机运行请求/PID经DjiMotor API发布私有队列。
需主机修改时，导出RW并调用所有者setter；观测只读Get副本。
确认参数由开发者写回源码；不保存设备Flash，不暴露任意地址。

离线运行：

- app_extension_regression.py：新增独立APP文件调用公开传感器/电机API，链接实际电机库和APP状态/配置。
- app_startup_regression.py：真实初始化/创建清单的成功/逐项失败、静态任务的栈/优先级/参数；启动入口只允许调度器前调用一次；种子默认八个、云台七个、底盘六个，依赖为替身。
- yaw_init_regression.py：真实yaw与电机库，非法默认PID导致半初始化后不控制、不暴露实例或自动重试；测试配置不改生产参数。
- task_control_regression.py：真实控制任务的启动失败与业务/提交/遥测顺序，维护许可在提交前重读。
- control_tick_regression.py：真实时序接口的首拍/回绕/通知合并/漏拍、执行时间/栈与TIM7启动失败；硬件/内核为替身。
- architecture_boundary_check.py：检查真实include依赖、Keil分组与源文件登记，不让底层依赖APP/host。
- 相关设备、目录、UART回归和完整APP构建/P0检查。

tests/native/app_motion_example.c是离线验收夹具，不登记进正式固件。
它验证“新APP文件能扩展既有能力”，HAL/CAN/传感器输入为替身，不证明实物控制效果或RTOS并发时序。
真机经另行授权后检查OTA、最新目录、控制dt/漏拍/WCET/栈和设备动作。
