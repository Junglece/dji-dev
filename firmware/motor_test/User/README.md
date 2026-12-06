# 电机测试 User 入口

操作、接线、线格式和文件表见[工程说明](../README.md)。

System直接静态创建五个任务；Service在Control任务中独占电机配置与启停，Host复制请求并在下一控制拍应用。Device/Board保留完整种子能力，未启用设备不绑定端口或创建任务。

业务默认PID与限幅在`service/motor_test.c`的`DefaultConfig`；主机协议入口在`host/host_motor_test.c`；修改网页只需编辑`../web/index.html`。不要在生成区加入测试业务或让本工程引用其他APP的User源码。

## DJI fixed-slot API

DJI Device uses dji_motor.c, dji_motor.h and dji_motor_config.h. Each Service initializes fixed CAN/M-or-GM/1..4 addresses, updates feedback and calculates through SetPidSpeed, SetPidPosition or SetEffort. task_control submits both buses once. Power participation is configured per motor; a 0 W board budget bypasses scaling. Submit optionally returns the current power result to its Service; only motor_test retains Deinit. See [the API contract](../../../docs/architecture/RM_F407_大疆电机库与调用契约_v0.1.md).
