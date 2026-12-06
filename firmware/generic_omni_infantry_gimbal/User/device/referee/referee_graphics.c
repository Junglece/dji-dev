/* 显式编码15B图元，避免C位域/packed布局依赖；帧头和CRC统一归referee.c。 */
#include "referee_graphics.h"
#include "referee_link.h"
#include <string.h>

/* 小端写入一个位域字，不依赖主机字节序。 */
static void WriteU32(uint8_t *p, uint32_t value)
{
    for (unsigned i = 0u; i < 4u; ++i) p[i] = (uint8_t)(value >> (8u * i));
}

/* 一个图元只在这里校验/编码；每个字段均按协议实际位宽处理。 */
static int EncodeGraphic(uint8_t *p, const RefereeGraphic_t *g)
{
    if ((unsigned)g->operation > 3u || (unsigned)g->type > 7u || g->layer > 9u || g->color > 8u ||
        g->width > 1023u || g->start_x > 2047u || g->start_y > 2047u ||
        g->detail_a > 511u || g->detail_b > 511u || g->detail_c > 1023u ||
        g->detail_d > 2047u || g->detail_e > 2047u) return 0;
    memcpy(p, g->name, 3u);
    WriteU32(p + 3, (uint32_t)g->operation | ((uint32_t)g->type << 3) |
        ((uint32_t)g->layer << 6) | ((uint32_t)g->color << 10) |
        ((uint32_t)g->detail_a << 14) | ((uint32_t)g->detail_b << 23));
    WriteU32(p + 7, g->width | ((uint32_t)g->start_x << 10) | ((uint32_t)g->start_y << 21));
    WriteU32(p + 11, g->detail_c | ((uint32_t)g->detail_d << 10) | ((uint32_t)g->detail_e << 21));
    return 1;
}

/* 按实际图元数选择官方固定槽数，其余槽全零即NOP。 */
int RefereeGraphics_Send(uint16_t sender, uint16_t receiver,
                           const RefereeGraphic_t *graphics, uint8_t count)
{
    uint8_t content[105] = {0}, slots;
    uint16_t id;
    if (!graphics || !count || count > 7u) return 0;
    slots = count == 1u ? 1u : count == 2u ? 2u : count <= 5u ? 5u : 7u;
    id = slots == 1u ? 0x0101u : slots == 2u ? 0x0102u : slots == 5u ? 0x0103u : 0x0104u;
    for (uint8_t i = 0u; i < count; ++i)
        if (graphics[i].type == REFEREE_GRAPHICS_TEXT || !EncodeGraphic(content + 15u * i, &graphics[i])) return 0;
    return Referee_SendInteraction(sender, receiver, id, content, 15u * slots);
}

/* 文本固定30B，长度之外补零；传入图元不被修改。 */
int RefereeGraphics_SendText(uint16_t sender, uint16_t receiver, const RefereeGraphic_t *graphic,
                      const uint8_t *text, uint8_t length)
{
    uint8_t content[45] = {0};
    RefereeGraphic_t g;
    if (!graphic || graphic->type != REFEREE_GRAPHICS_TEXT || length > 30u || (length && !text)) return 0;
    g = *graphic; g.detail_b = length;
    if (!EncodeGraphic(content, &g)) return 0;
    if (length) memcpy(content + 15, text, length);
    return Referee_SendInteraction(sender, receiver, 0x0110u, content, sizeof(content));
}

/* 删除命令只有操作和图层两个字节。 */
int RefereeGraphics_Delete(uint16_t sender, uint16_t receiver, uint8_t operation, uint8_t layer)
{
    uint8_t content[2] = {operation, layer};
    if ((operation != 1u && operation != 2u) || layer > 9u) return 0;
    return Referee_SendInteraction(sender, receiver, 0x0100u, content, sizeof(content));
}
