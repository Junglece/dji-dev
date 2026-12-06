/* APP向量表与进入Bootloader的交接入口。 */
#include "system_boot.h"

#include "board_spi.h"
#include "boot_request.h"
#include "system_state.h"
#include "FreeRTOS.h"
#include "task.h"
#include "board_system.h"

/* 将中断向量基址切换到APP起点，须在HAL_Init之前调用。 */
void SystemBoot_InitVtor(void)
{
    BoardSystem_SetVectorTable(APP_IMAGE_BASE_ADDR);
}

/* 任务上下文置安全/维护态，写Boot Request后软件复位，不返回。 */
void SystemBoot_RequestUpgrade(void)
{
    /* 顺序不能反：复位后 APP 不再运行，任何安全动作都必须在复位前完成；
     * 请求写完后由 Bootloader 消费并进入等待升级。 */
    BoardSpi_DeselectAll();
    SystemState_BeginMaintenance();
    /* 留出3ms让控制/TX提交零命令；不承诺总线故障时已物理发出。仅任务上下文调用。 */
    vTaskDelay(pdMS_TO_TICKS(3u));
    BootRequest_Write(BootRequest_Storage(), BOOT_REASON_APP_REQUEST);
    BoardSystem_Reset();
}
