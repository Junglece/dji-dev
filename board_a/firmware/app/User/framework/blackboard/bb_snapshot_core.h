#ifndef APP_USER_FRAMEWORK_BLACKBOARD_BB_SNAPSHOT_CORE_H
#define APP_USER_FRAMEWORK_BLACKBOARD_BB_SNAPSHOT_CORE_H

#include <stdbool.h>
#include <stdint.h>

/* Blackboard 通用内核。
 * 本头分两部分：上面是公开的 Blackboard_InitAll()，下面标了"仅供 bb_*.c"的槽位接口。
 * 业务模块一律调用各主题的 XxxBB_Publish / XxxBB_ReadLatest（数据字典 §1.2）。 */

/* 16B 公共元数据，必须是每个 XxxSnapshot_t 的首成员（数据字典 §1.3）。
 * 由包装层在 Publish 里自动填写；生产者不填公共 sequence 和发布时间。 */
typedef struct
{
    /* 发布时刻，来自 Timebase_NowUs64()：低 32 位是 TIM2 计数、高 32 位由
     * Timebase_Extend() 维护，因此这是一条**不回绕**的微秒时间轴，
     * 64 位相减可直接用于年龄计算（不必再受 71.6 分钟回绕的约束）。 */
    uint64_t publish_timestamp_us;
    uint32_t sequence;      /* 本主题发布序号，从 1 开始，允许 32 位自然回绕 */
    uint32_t valid_mask;    /* 本主题的 XxxValidMask_e */
} BlackboardMeta_t;

/* 高频快照的编译期上限（数据字典 §1.4）。读取时用它做暂存缓冲上界。 */
#define BB_MAX_SNAPSHOT_BYTES 256u

/* ARMCC5可用的文件作用域编译期检查。每个bb_*.c在声明槽位前必须调用一次，
 * 防止未来大型主题让ReadLatest的固定暂存缓冲越界。 */
#define BB_STATIC_ASSERT_FITS(type_name) \
    typedef char type_name##_must_fit_bb_staging[(sizeof(type_name) <= BB_MAX_SNAPSHOT_BYTES) ? 1 : -1]

/* 一个主题的静态槽位。存储由领域 .c 静态持有，本类型的地址不导出给业务。 */
typedef struct
{
    volatile uint32_t guard;        /* 奇数=正在复制；偶数=稳定 */
    volatile uint32_t initialized;  /* 0=从未成功发布，读取必须失败 */
    uint32_t          length;       /* 载荷字节数（数据字典 §1.4：高频快照不超过 256B） */
    uint8_t          *storage;      /* 指向主题 bb_*.c 内的静态快照缓冲 */
    volatile uint32_t read_retries; /* 诊断：读取撞上"正在发布"的次数 */
} BbSlot_t;

/* 编译期初始化器：storage/length 固定，guard 与 initialized 归零。
 * 用字节缓冲而不是结构体，避免对齐与别名问题；复制一律走 memcpy。 */
#define BB_SLOT_INIT(storage_object) \
    { 0u, 0u, (uint32_t)sizeof(storage_object), (uint8_t *)(storage_object), 0u }

/* 在 FreeRTOS 调度器启动前调用一次：显式初始化全部领域 Storage（数据字典 §1.4）。
 * 运行期不得再次调用。初始化后的主题仍是"未发布"，读取必须失败。 */
void Blackboard_InitAll(void);

/* —— 以下仅供 bb_*.c 使用 —— */

/* 把一个槽位清回"未发布"。 */
void BbSlot_Reset(BbSlot_t *slot);

/* 整份写入（长度必须等于槽位绑定的 length）。只有该主题唯一生产者可调用。
 *
 * 调用约定：**传入的缓冲必须每个字节都已初始化**。XxxSnapshot_t 带 8 字节对齐，
 * 尾部可能有填充字节；领域 Publish 必须先把本地快照整体置零再填字段，否则会把
 * 栈上未初始化内容复制进主题（P4 实测到过）。 */
void BbSlot_Write(BbSlot_t *slot, const void *data);

/* 诊断：该主题读取撞上"正在发布"的次数。大于 0 说明读写确实并发过，
 * 而读取仍然要么拿到完整快照、要么明确失败。 */
uint32_t BbSlot_GetReadRetries(const BbSlot_t *slot);

/* 一致读取整份载荷。成功返回 true；失败时 out 保持原样不变。 */
bool BbSlot_ReadLatest(BbSlot_t *slot, void *out);

#endif /* APP_USER_FRAMEWORK_BLACKBOARD_BB_SNAPSHOT_CORE_H */
