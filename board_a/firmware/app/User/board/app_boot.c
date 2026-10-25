#include "app_boot.h"

#include "board_safe_state.h"
#include "boot_request.h"

#include "stm32f4xx_hal.h"

void AppBoot_InitVtor(void)
{
    SCB->VTOR = APP_IMAGE_BASE_ADDR;      /* APP 向量表位于 0x08020000 */
}

void AppBoot_RequestUpgrade(void)
{
    /* 顺序不能反：复位后 APP 不再运行，任何安全动作都必须在复位前完成；
     * 请求写完后由 Bootloader 消费并进入等待升级。 */
    Board_SafeState_Apply();
    BootRequest_Write(BootRequest_Storage(), BOOT_REASON_APP_REQUEST);
    NVIC_SystemReset();
}
