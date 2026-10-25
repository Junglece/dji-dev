/* Bootloader启动决定、灯效与升级主循环。 */
#include "boot_state.h"

#include "app_image_layout.h"
#include "app_verify.h"
#include "boot_button.h"
#include "boot_jump.h"
#include "boot_led.h"
#include "boot_request.h"
#include "upgrade_session.h"

#include "stm32f4xx_hal.h"

static BootState_e  s_state = BOOT_STATE_CHECKING;
static BootReason_e s_reason = BOOT_REASON_NONE;

/* 更新启动状态并切换对应LED灯型。 */
static void BootState_Enter(BootState_e state)
{
    BootLedPattern_e pattern;

    s_state = state;
    switch (state)
    {
        case BOOT_STATE_ERASING_APP:
        case BOOT_STATE_RECEIVING_IMAGE:
        case BOOT_STATE_VERIFYING_IMAGE:
            pattern = BOOT_LED_GREEN_FAST;
            break;
        case BOOT_STATE_ERROR:
            pattern = BOOT_LED_RED_FAST;
            break;
        case BOOT_STATE_WAITING_UPGRADE:
            pattern = BOOT_LED_YELLOW_SLOW;
            break;
        case BOOT_STATE_READY_TO_BOOT:
        case BOOT_STATE_CHECKING:
        default:
            pattern = BOOT_LED_OFF;     /* 正常启动不加灯效等待 */
            break;
    }
    BootLed_SetPattern(pattern);
}

/* 先消费软复位请求，再判断上电按键强制入口。 */
static void BootState_ReadEntryReason(void)
{
    BootReason_e request;

    request = BootRequest_Consume(BootRequest_Storage());   /* 先消费再判定，避免请求重复触发 */
    if (request == BOOT_REASON_APP_REQUEST)
    {
        s_reason = BOOT_REASON_APP_REQUEST;
        return;
    }
    if (BootButton_ForceEntryRequested() != 0)
    {
        s_reason = BOOT_REASON_BUTTON_FORCE;
    }
}

/* 上电仅检查两个向量字，拒绝明显无效的APP；未保存镜像长度，不能据此证明完整镜像CRC正确。 */
static int BootState_AreAppVectorsPlausible(void)
{
    const volatile uint32_t *vectors =
        (const volatile uint32_t *)APP_IMAGE_BASE_ADDR;

    return (AppVerify_IsValidMsp(vectors[0]) != 0) &&
           (AppVerify_IsValidResetHandler(vectors[1], APP_IMAGE_MAX_BYTES) != 0);
}

/* 升级会话阶段 -> Bootloader 状态，用于灯效与状态可读性 */
static BootState_e BootState_FromPhase(UpgradePhase_e phase)
{
    switch (phase)
    {
        case UPGRADE_PHASE_ERASING:   return BOOT_STATE_ERASING_APP;
        case UPGRADE_PHASE_RECEIVING: return BOOT_STATE_RECEIVING_IMAGE;
        case UPGRADE_PHASE_VERIFYING: return BOOT_STATE_VERIFYING_IMAGE;
        case UPGRADE_PHASE_FAILED:    return BOOT_STATE_ERROR;
        case UPGRADE_PHASE_DONE:      return BOOT_STATE_READY_TO_BOOT;
        case UPGRADE_PHASE_WAITING:
        default:                      return BOOT_STATE_WAITING_UPGRADE;
    }
}

/* 升级等待与升级过程中都停在这里：会话失败只回到等待，不复位、不跳 APP、不自动重试 */
static void BootState_ServiceUpgrade(void)
{
    UpgradePhase_e phase = UpgradeSession_Poll();
    BootState_e    target;

    if (phase == UPGRADE_PHASE_DONE)
    {
        BootState_Enter(BOOT_STATE_READY_TO_BOOT);   /* 成功提示已移到 APP 启动灯型 */
        return;
    }

    target = BootState_FromPhase(phase);
    if (target != s_state)
    {
        BootState_Enter(target);
    }
}

/* 初始化串口会话和指示，判定请求、按键及向量进入原因。 */
void BootState_Init(void)
{
    BootLed_Init();
    UpgradeSession_Init();
    s_reason = BOOT_REASON_NONE;
    BootState_Enter(BOOT_STATE_CHECKING);
    BootState_ReadEntryReason();
    if ((s_reason == BOOT_REASON_NONE) && (BootState_AreAppVectorsPlausible() == 0))
    {
        s_reason = BOOT_REASON_APP_INVALID;
    }
}

/* 执行Bootloader主循环；等待升级或清理并跳转APP，不返回。 */
void BootState_Run(void)
{
    for (;;)
    {
        BootLed_Tick(HAL_GetTick());

        if (s_state == BOOT_STATE_CHECKING)
        {
            if (s_reason != BOOT_REASON_NONE)
            {
                BootState_Enter(BOOT_STATE_WAITING_UPGRADE);
            }
            else
            {
                BootState_Enter(BOOT_STATE_READY_TO_BOOT);   /* 向量可信时上电默认放行 */
            }
            continue;
        }

        if (s_state == BOOT_STATE_READY_TO_BOOT)
        {
            BootJump_Cleanup();
            BootJump_ToApplication(APP_IMAGE_BASE_ADDR);
        }

        BootState_ServiceUpgrade();
    }
}
