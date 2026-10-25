/* 两项通信RAM参数的固定槽位读写线格式。 */
#ifndef SHARED_PROTOCOL_TUNING_MESSAGES_H
#define SHARED_PROTOCOL_TUNING_MESSAGES_H

#include <stdint.h>

/* 0x41/0x42/0x43只管理两项主机通信RAM参数，三者共用快照响应。
 * 完整候选全部合法才生效，RESET仅恢复RAM默认值；设备不写配置Flash。
 * 固定槽位变化须同步HostConfig和主机项目参数定义；普通业务变量使用目录协议。 */
typedef enum
{
    PROTO_PARAM_HOST_FRAME_TIMEOUT_MS  = 0,   /* 残帧超时（毫秒） */
    PROTO_PARAM_UART_TX_SUBMIT_WAIT_MS = 1,   /* 发送队列满时的提交等待（毫秒） */
    PROTO_PARAM_COUNT                  = 2
} ProtoParamId_e;

/* C 板 RAM 调参契约；固件校验和主机项目自检使用同一组边界。 */
#define PROTO_HOST_FRAME_TIMEOUT_DEFAULT_MS  2000u
#define PROTO_HOST_FRAME_TIMEOUT_MIN_MS       100u
#define PROTO_HOST_FRAME_TIMEOUT_MAX_MS     60000u
#define PROTO_UART_TX_WAIT_DEFAULT_MS            2u
#define PROTO_UART_TX_WAIT_MIN_MS                0u
#define PROTO_UART_TX_WAIT_MAX_MS                4u

#define PROTO_CONFIG_WHICH_ACTIVE   0u
#define PROTO_CONFIG_WHICH_DEFAULTS 1u

/* CONFIG_READ 请求：+0 u8 which、+1 保留 3B（固定写 0） */
#define PROTO_CONFIG_READ_BYTES 4u

typedef struct
{
    uint8_t which;   /* PROTO_CONFIG_WHICH_* */
} ProtoConfigRead_t;

/* CONFIG_WRITE 请求：+0 u8 count、+1 保留 3B、+4 u32 values[count]
 * count 必须等于 PROTO_PARAM_COUNT：这是"完整候选校验"，不接受只改其中一项。 */
#define PROTO_CONFIG_WRITE_BYTES (4u + 4u * (uint16_t)PROTO_PARAM_COUNT)

typedef struct
{
    uint8_t  count;
    uint32_t values[PROTO_PARAM_COUNT];
} ProtoConfigWrite_t;

/* 快照响应（READ / WRITE / RESET 共用）：
 *   +0 u32 revision（活动值的修改次数，复位后从 0 开始）
 *   +4 u8  dirty（活动值是否与源码默认值不同）
 *   +5 u8  which（本次回的是活动值还是默认值）
 *   +6 u8  count
 *   +7 u8  保留，固定 0
 *   +8 u32 values[count] */
#define PROTO_CONFIG_SNAPSHOT_BYTES (8u + 4u * (uint16_t)PROTO_PARAM_COUNT)

typedef struct
{
    uint32_t revision;
    uint8_t  dirty;
    uint8_t  which;
    uint8_t  count;
    uint32_t values[PROTO_PARAM_COUNT];
} ProtoConfigSnapshot_t;

/* 显式写成小端字节；参数为空或容量不足返回 0。 */
uint16_t ProtoConfig_EncodeReadRequest(uint8_t *payload, uint16_t capacity,
                                       const ProtoConfigRead_t *message);
uint16_t ProtoConfig_EncodeWriteRequest(uint8_t *payload, uint16_t capacity,
                                        const ProtoConfigWrite_t *message);
uint16_t ProtoConfig_EncodeSnapshot(uint8_t *payload, uint16_t capacity,
                                    const ProtoConfigSnapshot_t *message);

/* 解析写入请求。长度或 count 不符时返回 0，调用方据此回 ERR_LENGTH。 */
int ProtoConfig_DecodeWriteRequest(const uint8_t *payload, uint16_t length,
                                   ProtoConfigWrite_t *message);

#endif /* SHARED_PROTOCOL_TUNING_MESSAGES_H */
