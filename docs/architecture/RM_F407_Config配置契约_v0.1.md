# RM F407 RAM 配置与调参契约

种子、云台与底盘的User目录统一为system/service/host/device/board；各自独立编译，实际设备、业务参数和协议由本工程维护。公共底座同步不包含裁判Device自动接入，也不继承种子的实物验收。

现行：2026-10-20。覆盖中性种子、独立云台和独立底盘的RAM配置；上位机按用户选择的项目连接，并以当前设备目录为准。

## 1. 数据与生效

源码默认值是复位后的唯一真源。主机通信参数由host/host_parameters管理；电机请求/PID由DjiMotor实例管理。云台绑定/增益在service/gimbal_control，底盘在service/chassis_control；种子不绑定电机。启动时复制到各自RAM，复位恢复源码值，不写设备Flash/NVM。上位机可以保存电脑端参数文件并导出待人工审查的C初始化片段。HostParameters的revision每次成功写入/重置加1，dirty只表示两项通信RAM值与固件默认不同，不是整个系统的参数版本。

CONFIG_WRITE只提交两项主机通信参数的完整候选，不提交全部业务变量。设备逐项校验后一次替换；任一项非法则整份拒绝，ERR_PARAM的value为首个非法槽位加1，原值不变。读取和重置沿用同一快照格式。HostParameters_Get复制整份，GetU32读取同一活动副本的一项；Host RX为运行期唯一写者，ReadDefaults读源码默认值。线格式由shared/protocol/tuning_messages.h定义。普通业务单变量调试采用0x48..0x4B目录协议，不能混成另一份HostParameters。

三份APP的HostParameters保留Init、Get、ReadDefaults、Apply、Reset、GetU32六个入口，写入只走Apply完整候选；不提供无生产消费者的ApplyOne。默认值生成只有一处，校验时同时计算dirty，RESET复用同一默认值入口并保留递增revision。参数表长度由初始化项推导，再与协议槽位数作编译期比较，避免漏项被自动补零掩盖。host_requests对默认/活动配置共用快照组装和发送；0x41..0x43的消息号、响应字段、错误码及原值保持规则不变。三个APP均使用私有RAM结构及短FreeRTOS临界区；公开参数语义与线格式一致，具体业务分派仍由各自host_requests负责。

种子配置读取先判定status与which，再从同一出口应答；非法长度或which仍返回对应错误及活动快照。快照字段全部显式赋值，保留字节由编码器写0，不发送结构体填充；固定局部缓冲足量时不再套不可能失败的编码长度分支。输入校验和发送失败的有界等待保持不变。

## 2. C 板当前参数

| 槽位 | 名称 | 单位 | 源码默认 | 允许范围 | 消费者 |
|---:|---|---|---:|---:|---|
| 0 | `host_frame_timeout_ms` | ms | 2000 | 100–60000 | 主机接收残帧处理 |
| 1 | `uart_tx_submit_wait_ms` | ms | 2 | 0–4 | UART TX 队列满时的提交等待 |

数值宏的唯一真源是 `shared/protocol/tuning_messages.h`；`HostParameters`使用这些宏校验，共用上位机的C项目配置按相同范围对账。这些限制属于当前C板配置，不能直接推广到其他板型。

USART1 为 921600 bit/s，RX 循环 DMA 为 512 B，连续满速输入约 5.6 ms 填满一圈。C 板将队满等待限制在 4 ms 以内，默认 2 ms。它是本板当前接收余量的约束，不应直接复制到速率或 DMA 缓冲不同的 APP。

## 3. 后续扩展规则

新增参数时，只把真实消费者需要、能给出上下限与测试办法的字段加入对应 APP，并提供所有者校验接口。普通调试变量加入 `User/host/host_debug_exports.c` 静态目录，上位机查询名称/类型/权限/范围自动建表；不再增加逐变量 Python 名单。详细线格式、单值与整组修改边界见[调试变量契约](RM_F407_调试变量目录与遥测契约_v0.1.md)。保留现有 0x41..0x43 的两个参数固定布局；若必须原子修改新的参数组，单独定义该组完整候选与测试。不要为未来兵种预建空配置组、通用反射或旧格式自动迁移。

目录项数及类型见调试变量契约。云台可写项如下，范围下限均为0，类型均为F32：

| 变量 | 源码默认值 | 上限 | owner写入口 |
|---|---:|---:|---|
| pitch.speed_kp | 0.0196608 | 50 | GimbalControl_SetPitchKp，速度环 |
| pitch.position_kp | 400 | 1000 | GimbalControl_SetPitchKp，位置环 |
| yaw.imu_speed_kp | 0.1 | 50 | GimbalControl_SetYawPidParameter |
| yaw.imu_speed_ki | 0.5 | 20 | GimbalControl_SetYawPidParameter |
| yaw.imu_speed_kd | 0 | 5 | GimbalControl_SetYawPidParameter |
| yaw.imu_position_kp | 100 | 1000 | GimbalControl_SetYawPidParameter |
| yaw.imu_position_ki | 30 | 1000 | GimbalControl_SetYawPidParameter |
| yaw.imu_position_kd | 5 | 100 | GimbalControl_SetYawPidParameter |
| follow.kp | 5 | 50 | ChassisCommand_SetFollowKp，中档底盘追随云台 |
| follow.kd | 0.2 | 5 | ChassisCommand_SetFollowKd，关节相对角速度阻尼 |

GM6020电压模式的输出以±25000为满量程。从±16384版本导入参数时，速度环Kp/Ki/Kd及直接加到速度环输出的前馈系数乘0.65536。位置环输出单位为rad/s，沿用原位置环参数。

gimbal_control.c集中本APP地址、设备Config和惯性PID参数；机械配置只在初始化复制。设备PID通过DjiMotor_SetPid(address,loop,kp,ki,kd)写入；范围在公开dji_motor.h和dji_motor.c入口。APP惯性PID保持自己的参数/滤波与校验；二者反馈来源不混用。调参不清目标或历史，Stop清目标与历史。

底盘follow.kp默认5/s、范围0..50；follow.kd无量纲、默认0.2、范围0..5，默认值/范围在service/chassis_command.h，活动值与计算在chassis_command.c。两者拒绝NaN/Inf/越界，只改ChassisCommand私有RAM，不经HostParameters或电机PID，复位恢复默认。中档波轮回中时Wz=direction*(Kp*e+Kd*关节相对角速度)，最终限±6rad/s；e为最短机械夹角，2度内仅P项为0，D仍抑制相对运动。角速度直接取yaw电机motor_speed_rad_s，与单圈角同向，不差分编码器/目标、不新增历史或滤波器。波轮出±20死区改人工旋转，不用跟随PD。Kd=0保持纯P行为；它不是yaw电机自身位置环Kd。

底盘ChassisControl拥有power.limit_w（F32，0..2000W，默认0）与power.enabled（F32仅0/1，默认0）的活动RAM。分别经SetPowerLimit/SetPowerLimitEnabled校验，控制拍复制一份完整配置；不经HostParameters，不写Flash、不授予运动权限。先设置预算再显式启用；2000W仅输入范围，不是额定功率或推荐值。默认观察模式不缩放电机命令。几何为轮半径0.06m/旋转力臂0.175m；控制上限与测功流程见[组功率说明](../development/底盘几何与组功率控制.md)。

三份APP的电机Control队列唯一保存活动请求，不带revision；Init直接初始化两环。Get复制Data，SetPid不自动清历史；STOP、离线、许可0、dt0清两环，Ki0清积分。云台惯性两环在APP中采用相同历史规则，但参数/状态与设备两环独立；新镜像尚未经本轮实物验收。

## 4. 验收

- 上位机选 C 板显示 0–4 ms、选 A 板显示各自 0–100 ms；项目自检能发现镜像与固件不一致。
- C 板 0 和 4 ms 可写入，5 ms 被整份拒绝且 revision/活动值不变；复位恢复 2 ms。
- 高负载串口场景检查 RX 丢字节、帧 CRC/长度错误、TX 丢弃与任务栈；未上板运行时只记 `NOT_RUN`。
