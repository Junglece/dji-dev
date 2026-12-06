/* 裁判绘图命令：图元/文字/删除的编码与发送提交；不维护比赛画面。 */
#ifndef REFEREE_GRAPHICS_H
#define REFEREE_GRAPHICS_H
#include <stdint.h>

typedef enum { REFEREE_GRAPHICS_NOP, REFEREE_GRAPHICS_ADD, REFEREE_GRAPHICS_MODIFY, REFEREE_GRAPHICS_DELETE } RefereeGraphicOperation_e;
typedef enum
{
    REFEREE_GRAPHICS_LINE, REFEREE_GRAPHICS_RECTANGLE, REFEREE_GRAPHICS_CIRCLE, REFEREE_GRAPHICS_ELLIPSE,
    REFEREE_GRAPHICS_ARC, REFEREE_GRAPHICS_FLOAT, REFEREE_GRAPHICS_INTEGER, REFEREE_GRAPHICS_TEXT
} RefereeGraphicType_e;
typedef struct
{
    uint8_t name[3]; /* 客户端图元唯一名，不是C字符串。 */
    RefereeGraphicOperation_e operation;
    RefereeGraphicType_e type;
    uint8_t layer, color; /* layer=0..9；color=0..8，按官方颜色编码。 */
    uint16_t width, start_x, start_y;
    /* 官方复用字段：A/B各9bit，C10bit，D/E各11bit。
     * 线/矩形D/E为终点；圆C为半径；弧A/B为角度、D/E为半轴；
     * 数字A为字号、C/D/E拼32bit值；文本A为字号、B由SendText填写。 */
    uint16_t detail_a, detail_b, detail_c, detail_d, detail_e;
} RefereeGraphic_t;

/* 1..7个图元，自动选择1/2/5/7槽交互命令，空槽NOP；成功仅表示DMA接纳。 */
int RefereeGraphics_Send(uint16_t sender, uint16_t receiver,
                           const RefereeGraphic_t *graphics, uint8_t count);
/* 0..30B原始文本，不要求NUL结尾；type必须TEXT，长度写入图元B字段。 */
int RefereeGraphics_SendText(uint16_t sender, uint16_t receiver, const RefereeGraphic_t *graphic,
                      const uint8_t *text, uint8_t length);
/* operation=1删除指定layer，2删除全部；不在Device记录画面缓存。 */
int RefereeGraphics_Delete(uint16_t sender, uint16_t receiver, uint8_t operation, uint8_t layer);
#endif
