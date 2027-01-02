/* 步兵比赛画面：真实状态、固定布局、变化更新和非阻塞发送集中在本模块。 */
#include "infantry_ui.h"
#include "robot_link.h"
#include "system_timebase_1mhz.h"
#include "device/referee/referee_link.h"
#include "device/referee/referee_graphics.h"
#include <stdbool.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* 画面坐标/布局沿用RM_2027_UI_Integration；局部绘图辅助参考client_ui_plot（EHusky）。
 * 画布1920x1080；画布Y向下，协议Y向上，转换只在图元构造处完成。 */
#define UI_SEND_INTERVAL_MS   34u
#define UI_REFEREE_TIMEOUT_US 1000000u
#define UI_CAP_COLOR          1u
#define UI_HEAT_COLOR         5u
#define UI_ANGLE_COLOR        0u
#define UI_COINS_COLOR        3u
#define UI_AMMO_COLOR         6u
#define UI_TIMER_COLOR        2u
typedef struct
{
    float x, y;
} UiPoint;
typedef struct
{
    UiPoint start, end;
} UiLine;
typedef struct
{
    RefereeGraphic_t figure;
    uint8_t data[30];
} UiText_t;
#define UI_VALID_CAP      0x001u
#define UI_VALID_HEAT     0x002u
#define UI_VALID_COINS    0x004u
#define UI_VALID_AMMO     0x008u
#define UI_VALID_ARMOR    0x010u
#define UI_VALID_MODE     0x020u
#define UI_VALID_PITCH    0x040u
#define UI_VALID_ANGLE    0x080u
#define UI_VALID_FRICTION 0x100u
#define UI_VALID_TIMER    0x200u

typedef struct
{
    uint16_t valid;
    uint8_t cap_percent;
    bool friction_ready;
    float armor_deg;
    RobotUiMode_e chassis_mode;
    uint16_t heat, heat_limit, coins, ammo_count, timer_s;
    float joint_deg, pitch_deg;
} UiState_t;

enum
{
    F_CROSS_H,
    F_CROSS_V,
    F_DOT,
    F_FRIC,
    F_CAP_FRAME,
    F_CAP_FILL,
    F_HEAT_FRAME,
    F_HEAT_FILL,
    F_MODE_L,
    F_MODE_M,
    F_MODE_R,
    F_PITCH_BASE,
    F_PITCH_INDICATOR,
    F_BASE_PIVOT,
    F_CAP_LOW,
    F_CAP_MID,
    F_CAP_HIGH,
    F_HEAT_LOW,
    F_HEAT_MID,
    F_HEAT_HIGH,
    F_COINS_RAIL,
    F_AMMO_RAIL,
    F_MODE_RAIL,
    F_TIMER_L,
    F_TIMER_R,
    F_CAP_VALUE,
    F_HEAT_VALUE,
    F_COUNT
};
enum
{
    C_CAP_TITLE,
    C_CAP_MAX,
    C_CAP_UNIT,
    C_HEAT_TITLE,
    C_HEAT_MAX,
    C_COINS_TITLE,
    C_ANGLE_TITLE,
    C_ANGLE_VALUE,
    C_AMMO_TITLE,
    C_FREE,
    C_FOLLOW,
    C_ARMOR,
    C_TIMER,
    C_TIMER_TITLE,
    C_COINS_VALUE,
    C_AMMO_VALUE,
    C_COUNT
};

static UiState_t ui_state;
static UiLine pitch_geometry, armor_snapshot[4];
/* 一个控制任务拥有全部画面状态；Board持有DMA副本，不维护跨任务版本/FIFO。 */
static struct
{
    uint32_t dirty_figures, dirty_text, last_submit_us;
    uint16_t sender;
    uint8_t drawn[4 + F_COUNT + C_COUNT];
    uint8_t clear, sent, in_flight, initial, next_figure, next_text, last_was_text;
} s_ui_scene;

/* 构造普通图元；字段编码/CRC由现有RefereeGraphics负责。 */
static void Graphic(RefereeGraphic_t *g, const char name[3], RefereeGraphicOperation_e op,
                    RefereeGraphicType_e type, uint8_t layer, uint8_t color, uint16_t width, uint16_t x,
                    uint16_t y)
{
    memset(g, 0, sizeof(*g));
    memcpy(g->name, name, 3u);
    g->operation = op;
    g->type = type;
    g->layer = layer;
    g->color = color;
    g->width = width;
    g->start_x = x;
    g->start_y = y;
}
/* 线段端点使用协议坐标。 */
static void uiPlotLine(RefereeGraphic_t *g, char n[3], RefereeGraphicOperation_e op, uint8_t layer,
                       uint8_t color, uint16_t width, uint16_t x1, uint16_t x2, uint16_t y1, uint16_t y2)
{
    Graphic(g, n, op, REFEREE_GRAPHICS_LINE, layer, color, width, x1, y1);
    g->detail_d = x2;
    g->detail_e = y2;
}
/* 圆及弧保留参考布局半径与角度。 */
static void uiPlotCircle(RefereeGraphic_t *g, char n[3], RefereeGraphicOperation_e op, uint8_t layer,
                         uint8_t color, uint16_t width, uint16_t x, uint16_t y, uint16_t radius)
{
    Graphic(g, n, op, REFEREE_GRAPHICS_CIRCLE, layer, color, width, x, y);
    g->detail_c = radius;
}
/* 弧的零点朝上，顺时针，半轴字段与Device格式一致。 */
static void uiPlotArc(RefereeGraphic_t *g, char n[3], RefereeGraphicOperation_e op, uint8_t layer,
                      uint8_t color, uint16_t width, uint16_t x, uint16_t y, uint16_t a, uint16_t b,
                      uint16_t rx, uint16_t ry)
{
    Graphic(g, n, op, REFEREE_GRAPHICS_ARC, layer, color, width, x, y);
    g->detail_a = a;
    g->detail_b = b;
    g->detail_d = rx;
    g->detail_e = ry;
}
/* 有符号整数按协议32bit位模式拆入C/D/E，不发送C位域。 */
static void uiPlotIntNum(RefereeGraphic_t *g, char n[3], RefereeGraphicOperation_e op, uint8_t layer,
                         uint8_t color, uint16_t width, uint16_t x, uint16_t y, uint16_t size, int32_t value)
{
    uint32_t bits = (uint32_t)value;
    Graphic(g, n, op, REFEREE_GRAPHICS_INTEGER, layer, color, width, x, y);
    g->detail_a = size;
    g->detail_c = bits & 1023u;
    g->detail_d = (bits >> 10) & 2047u;
    g->detail_e = (bits >> 21) & 2047u;
}
/* ASCII文字最多30B；图元和文字在本次提交中使用同一状态。 */
static void uiPlotChar(UiText_t *t, char n[3], RefereeGraphicOperation_e op, uint8_t layer, uint8_t color,
                       uint16_t width, uint16_t x, uint16_t y, uint16_t size, char *text, uint16_t count)
{
    Graphic(&t->figure, n, op, REFEREE_GRAPHICS_TEXT, layer, color, width, x, y);
    memset(t->data, 0, sizeof(t->data));
    memcpy(t->data, text, count);
    t->figure.detail_a = size;
    t->figure.detail_b = count;
}

/* 协议Y向上，顺时针为正。 */
static UiPoint rotate(float x, float y, float c, float s, float cx, float cy)
{
    UiPoint point;
    point.x = cx + x * c + y * s;
    point.y = cy - x * s + y * c;
    return point;
}
/* 四条装甲由同一角度一次计算，避免一包中各自取不同状态。 */
static void UiGeometry_Armor(float clockwise_deg, UiLine lines[4])
{
    static const float local[4][4] = {
        {-43, 72, 43, 72}, {72, 43, 72, -43}, {43, -72, -43, -72}, {-72, -43, -72, 43}};
    float a = clockwise_deg * 0.01745329252f, c = cosf(a), s = sinf(a);
    unsigned i;
    for (i = 0u; i < 4u; ++i)
    {
        lines[i].start = rotate(local[i][0], local[i][1], c, s, 960.0f, 540.0f);
        lines[i].end = rotate(local[i][2], local[i][3], c, s, 960.0f, 540.0f);
    }
}
/* 固定支架沿用右上锚点；上端为唯一Pitch指示线的旋转中心。 */
static void UiGeometry_PitchBase(UiLine *line)
{
    line->start.x = 1695.0f;
    line->start.y = 760.0f;
    line->end.x = 1755.0f;
    line->end.y = 826.0f;
}

/* 枪口向左；机械仰角正向抬头时左端上移，右端始终连接固定支架。 */
static void UiGeometry_Pitch(float pitch_deg, UiLine *line)
{
    UiLine base;
    float angle = pitch_deg * 0.01745329252f;
    UiGeometry_PitchBase(&base);
    line->end = base.end;
    line->start = rotate(-82.0f, 0.0f, cosf(angle), sinf(angle), base.end.x, base.end.y);
}

/* ===== 固定画面与动态图元 ===== */
/* 把几何坐标四舍五入为协议像素。 */
static uint32_t pixel(float x)
{
    return (uint32_t)(x + 0.5f);
}
/* 把一条几何线段填入同层图元。 */
static void line(RefereeGraphic_t *f, char name[3], RefereeGraphicOperation_e op, const UiLine *l,
                 uint8_t color, uint32_t width)
{
    uiPlotLine(f, name, op, 5U, color, width, pixel(l->start.x), pixel(l->end.x), pixel(l->start.y),
               pixel(l->end.y));
}
/* 构造四条装甲之一，使用本次捕获的同一几何状态。 */
static void BuildArmorLine(RefereeGraphic_t *f, RefereeGraphicOperation_e op, unsigned index)
{
    char name[4];
    (void)snprintf(name, sizeof(name), "ar%u", index);
    line(f, name, op, &armor_snapshot[index], 6u, 5U);
}
/* 画布坐标转协议坐标，避免在业务中重复翻转Y轴。 */
static void screen_line(RefereeGraphic_t *f, char name[3], RefereeGraphicOperation_e op, uint8_t color,
                        uint32_t x1, uint32_t y1, uint32_t x2, uint32_t y2, uint32_t width)
{
    uiPlotLine(f, name, op, 5U, color, width, x1, x2, 1080U - y1, 1080U - y2);
}
#define FIXED_LINE(fn, name, color, x1, y1, x2, y2, width)                                                   \
    static void fn(RefereeGraphic_t *f, RefereeGraphicOperation_e op)                                        \
    {                                                                                                        \
        screen_line(f, name, op, color, x1, y1, x2, y2, width);                                              \
    }
FIXED_LINE(BuildCrossH, "crh", 1u, 939U, 540U, 981U, 540U, 3U)
FIXED_LINE(BuildCrossV, "crv", 1u, 960U, 519U, 960U, 561U, 3U)
FIXED_LINE(CapLow, "ctl", UI_CAP_COLOR, 829U, 696U, 821U, 705U, 2U)
FIXED_LINE(CapMid, "ctm", UI_CAP_COLOR, 756U, 540U, 744U, 540U, 2U)
FIXED_LINE(CapHigh, "cth", UI_CAP_COLOR, 829U, 384U, 821U, 375U, 2U)
FIXED_LINE(HeatLow, "htl", UI_HEAT_COLOR, 1091U, 696U, 1099U, 705U, 2U)
FIXED_LINE(HeatMid, "htk", UI_HEAT_COLOR, 1164U, 540U, 1176U, 540U, 2U)
FIXED_LINE(HeatHigh, "hth", UI_HEAT_COLOR, 1091U, 384U, 1099U, 375U, 2U)
FIXED_LINE(CoinsRail, "cor", UI_COINS_COLOR, 626U, 389U, 674U, 389U, 1U)
FIXED_LINE(AmmoRail, "amr", UI_AMMO_COLOR, 1246U, 389U, 1294U, 389U, 1U)
FIXED_LINE(ModeRail, "mrl", 6u, 808U, 267U, 1112U, 267U, 1U)
FIXED_LINE(TimerLeft, "tml", UI_TIMER_COLOR, 842U, 750U, 872U, 750U, 1U)
FIXED_LINE(TimerRight, "tmr", UI_TIMER_COLOR, 1048U, 750U, 1078U, 750U, 1U)
/* 构造准星中心点。 */
static void BuildDot(RefereeGraphic_t *f, RefereeGraphicOperation_e op)
{
    uiPlotCircle(f, "cpd", op, 6U, 1u, 3U, 960U, 540U, 3U);
}
/* 构造摩擦轮状态圈；真实来源未接入时由可见性规则隐藏。 */
static void BuildFriction(RefereeGraphic_t *f, RefereeGraphicOperation_e op)
{
    /* 关闭用阵营色；资源危险区用固定紫红，不能混为一谈。 */
    uiPlotCircle(f, "frs", op, 5U, ui_state.friction_ready ? 2u : 0u, 3U, 960U, 540U, 43U);
}
/* 构造超电静态边框。 */
static void BuildCapFrame(RefereeGraphic_t *f, RefereeGraphicOperation_e op)
{
    uiPlotArc(f, "cbx", op, 4U, UI_CAP_COLOR, 2U, 960U, 540U, 220U, 320U, 196U, 196U);
}
/* 构造热量静态边框。 */
static void BuildHeatFrame(RefereeGraphic_t *f, RefereeGraphicOperation_e op)
{
    uiPlotArc(f, "hbx", op, 4U, UI_HEAT_COLOR, 2U, 960U, 540U, 40U, 140U, 196U, 196U);
}
/* 按超电比例构造动态弧。 */
static void BuildCapFill(RefereeGraphic_t *f, RefereeGraphicOperation_e op)
{
    uint32_t p = ui_state.cap_percent;
    uint8_t color = p >= 50U ? 2u : p >= 20U ? 3u : 4u;
    /* 左弧上端320度固定，下端随比例增加向下延伸。协议顺时针，
     * 因此编码成“变化下端→固定上端”。0%零角差、零线宽，不留旧弧。 */
    uiPlotArc(f, "cfl", op, 5U, color, p ? 8U : 0U, 960U, 540U, 320U - p, 320U, 196U, 196U);
}
/* 按真实热量比例构造弧长和颜色。 */
static void BuildHeatFill(RefereeGraphic_t *f, RefereeGraphicOperation_e op)
{
    uint32_t scaled = (uint32_t)ui_state.heat * 100U;
    uint32_t limit = ui_state.heat_limit ? ui_state.heat_limit : 1U;
    uint32_t span = (scaled + limit / 2U) / limit;
    /* 原始比例决定颜色，不能先四舍五入成80%而提前告警。 */
    uint8_t color = scaled < limit * 50U ? 2u : scaled < limit * 80U ? 3u : 4u;
    if (span > 100U)
        span = 100U;
    /* 右弧下端140度固定，变化端点向上延伸。 */
    uiPlotArc(f, "hfl", op, 5U, color, span ? 8U : 0U, 960U, 540U, 140U - span, 140U, 196U, 196U);
}
/* 构造模式指示框的指定线段。 */
static void BuildModePart(RefereeGraphic_t *f, RefereeGraphicOperation_e op, unsigned part)
{
    uint32_t x = ui_state.chassis_mode == ROBOT_UI_FREE ? 809U : 984U;
    static const uint32_t dx1[] = {0U, 12U, 100U}, dx2[] = {12U, 100U, 112U};
    static const uint32_t y1[] = {248U, 256U, 256U}, y2[] = {256U, 256U, 248U};
    char name[4];
    (void)snprintf(name, sizeof(name), "md%u", part);
    uiPlotLine(f, name, op, 5U, 6u, part == 1U ? 3U : 2U, x + dx1[part], x + dx2[part], 1080U - y1[part],
               1080U - y2[part]);
}
/* 支架只在首绘/重绘发送，不随实际Pitch反馈旋转。 */
static void BuildPitchBase(RefereeGraphic_t *f, RefereeGraphicOperation_e op)
{
    UiLine base;
    UiGeometry_PitchBase(&base);
    line(f, "bp0", op, &base, 0u, 4U);
}
/* 唯一实际Pitch驱动上方青色线；末端坐标由同一支架几何确定。 */
static void BuildPitchIndicator(RefereeGraphic_t *f, RefereeGraphicOperation_e op)
{
    line(f, "sp0", op, &pitch_geometry, 6u, 4U);
}
/* 构造Pitch固定支架的圆形支点。 */
static void BuildBasePivot(RefereeGraphic_t *f, RefereeGraphicOperation_e op)
{
    UiLine base;
    UiGeometry_PitchBase(&base);
    uiPlotCircle(f, "bpc", op, 5U, 0u, 2U, pixel(base.start.x), pixel(base.start.y), 6U);
}

/* 以参考画布的中心和基线构造ASCII文字。 */
static void text(UiText_t *c, char name[3], RefereeGraphicOperation_e op, uint8_t color, uint32_t center,
                 uint32_t baseline, uint32_t size, const char *value)
{
    uint32_t width = (uint32_t)strlen(value) * size;
    /* 保留已测试的ASCII路径；DEG不用未经验证的UTF8度数符号。 */
    uiPlotChar(c, name, op, 5U, color, 2U, center - width / 2U, 1080U - baseline + size, size, (char *)value,
               (uint32_t)strlen(value));
}
#define LABEL(fn, name, color, x, y, size, value)                                                            \
    static void fn(UiText_t *c, RefereeGraphicOperation_e op)                                                \
    {                                                                                                        \
        text(c, name, op, color, x, y, size, value);                                                         \
    }
LABEL(CapTitle, "cpt", UI_CAP_COLOR, 650U, 493U, 18U, "CAP")
LABEL(CapMax, "cpm", UI_CAP_COLOR, 650U, 579U, 14U, "100%")
LABEL(HeatTitle, "htt", UI_HEAT_COLOR, 1270U, 493U, 18U, "HEAT")
LABEL(CoinsTitle, "mot", UI_COINS_COLOR, 650U, 330U, 18U, "COINS")
LABEL(AngleTitle, "gat", UI_ANGLE_COLOR, 405U, 411U, 18U, "GIMBAL")
LABEL(AmmoTitle, "amt", UI_AMMO_COLOR, 1270U, 330U, 18U, "AMMO")
LABEL(ArmorLabel, "art", 6u, 960U, 680U, 16U, "ARMOR")
LABEL(TimerTitle, "tmt", UI_TIMER_COLOR, 960U, 792U, 14U, "TIMER")
/* 计算十进制位数，用于数字和单位对齐。 */
static uint32_t decimal_digits(uint32_t value)
{
    uint32_t digits = 1U;
    while (value >= 10U)
    {
        value /= 10U;
        ++digits;
    }
    return digits;
}
/* 构造超电百分比数字。 */
static void BuildCapValue(RefereeGraphic_t *f, RefereeGraphicOperation_e op)
{
    uint32_t digits = decimal_digits(ui_state.cap_percent);
    /* 保留原“数字+%”整体居中的名义字框，数字改为15字节整数图形。
     * y=1080-548+28，与原字符坐标、字号、线宽完全相同。 */
    uiPlotIntNum(f, "cpn", op, 5U, UI_CAP_COLOR, 2U, 650U - (digits + 1U) * 14U, 560U, 28U,
                 (int32_t)ui_state.cap_percent);
}
/* 构造真实热量数字，超限数值不截断。 */
static void BuildHeatValue(RefereeGraphic_t *f, RefereeGraphicOperation_e op)
{
    uint32_t digits = decimal_digits(ui_state.heat);
    uiPlotIntNum(f, "hnc", op, 5U, UI_HEAT_COLOR, 2U, 1270U - digits * 14U, 560U, 28U,
                 (int32_t)ui_state.heat);
}
/* 构造百分号并按数字位数对齐。 */
static void CapUnit(UiText_t *c, RefereeGraphicOperation_e op)
{
    /* 整数图形不能自带“%”；单位仍走字符包，只在位数变化时移动。
     * 1/2/3位数时左边分别为650/664/678，不增加常态字符刷新。 */
    text(c, "cpu", op, UI_CAP_COLOR, 650U + decimal_digits(ui_state.cap_percent) * 14U, 548U, 28U, "%");
}
/* 构造热量上限文字。 */
static void HeatMax(UiText_t *c, RefereeGraphicOperation_e op)
{
    char v[16];
    (void)snprintf(v, sizeof(v), "/ %u", (unsigned)ui_state.heat_limit);
    text(c, "htm", op, UI_HEAT_COLOR, 1270U, 579U, 14U, v);
}
/* 构造金币数。 */
static void CoinsValue(UiText_t *c, RefereeGraphicOperation_e op)
{
    char v[16];
    (void)snprintf(v, sizeof(v), "%u", (unsigned)ui_state.coins);
    text(c, "mon", op, UI_COINS_COLOR, 650U, 371U, 30U, v);
}
/* 构造允许弹量。 */
static void AmmoValue(UiText_t *c, RefereeGraphicOperation_e op)
{
    char v[16];
    (void)snprintf(v, sizeof(v), "%u", (unsigned)ui_state.ammo_count);
    text(c, "amn", op, UI_AMMO_COLOR, 1270U, 371U, 30U, v);
}
/* 构造整度关节角文字，避免引入浮点printf。 */
static void AngleValue(UiText_t *c, RefereeGraphicOperation_e op)
{
    char v[20];
    (void)snprintf(v, sizeof(v), "%d DEG", (int)ui_state.joint_deg);
    text(c, "gan", op, UI_ANGLE_COLOR, 405U, 454U, 30U, v);
}
/* 构造自由模式文字及选择颜色。 */
static void FreeMode(UiText_t *c, RefereeGraphicOperation_e op)
{
    text(c, "mfr", op, (ui_state.valid & UI_VALID_MODE) && ui_state.chassis_mode == ROBOT_UI_FREE ? 6u : 5u,
         865U, 230U, 22U, "FREE");
}
/* 构造跟随模式文字及选择颜色。 */
static void FollowMode(UiText_t *c, RefereeGraphicOperation_e op)
{
    text(c, "mfo", op, (ui_state.valid & UI_VALID_MODE) && ui_state.chassis_mode == ROBOT_UI_FOLLOW ? 6u : 5u,
         1040U, 230U, 22U, "FOLLOW");
}
/* 构造比赛剩余时间。 */
static void TimerValue(UiText_t *c, RefereeGraphicOperation_e op)
{
    char v[16];
    (void)snprintf(v, sizeof(v), "%02u:%02u", (unsigned)(ui_state.timer_s / 60U),
                   (unsigned)(ui_state.timer_s % 60U));
    text(c, "tmv", op, UI_TIMER_COLOR, 960U, 758U, 32U, v);
}

/* 只标记元素发生变化，不复制图元缓存或增加版本。 */
static void dirty_figure(unsigned i)
{
    s_ui_scene.dirty_figures |= 1u << (i + 4u);
}
/* 字符变化采用同一脏位规则。 */
static void dirty_char(unsigned i)
{
    s_ui_scene.dirty_text |= 1u << i;
}

/* 一次只取真实来源；缺失的超电/摩擦轮不生成假状态。 */
static void CaptureState(const RefereeOutput_t *r, uint32_t now_us)
{
    RobotLinkUiState_t link;
    UiState_t next = {0};
    if ((r->received_mask & REFEREE_RECEIVED_HEAT) &&
        (uint32_t)(now_us - r->heat.timestamp_us) < UI_REFEREE_TIMEOUT_US && r->robot_status.heat_limit)
    {
        next.valid |= UI_VALID_HEAT;
        next.heat = r->heat.heat_17mm;
        next.heat_limit = r->robot_status.heat_limit;
    }
    if ((r->received_mask & REFEREE_RECEIVED_AMMO) &&
        (uint32_t)(now_us - r->ammo.timestamp_us) < UI_REFEREE_TIMEOUT_US)
    {
        next.valid |= UI_VALID_COINS | UI_VALID_AMMO;
        next.coins = r->ammo.gold;
        next.ammo_count = r->ammo.allowance_17mm;
    }
    if ((r->received_mask & REFEREE_RECEIVED_GAME) && (uint32_t)(now_us - r->game.timestamp_us) < 2000000u)
    {
        next.valid |= UI_VALID_TIMER;
        next.timer_s = r->game.stage_remaining_s;
    }
    if (RobotLink_GetUiState(&link) && (uint32_t)(now_us - link.rx_timestamp_us) < ROBOT_UI_TIMEOUT_US)
    {
        if (link.flags & ROBOT_UI_YAW_VALID)
        {
            float degrees = link.yaw_joint_rad * 57.2957795f;
            next.valid |= UI_VALID_ARMOR | UI_VALID_ANGLE;
            next.armor_deg = -degrees;
            next.joint_deg = roundf(degrees);
        }
        if (link.flags & ROBOT_UI_PITCH_VALID)
        {
            next.valid |= UI_VALID_PITCH;
            next.pitch_deg = link.pitch_rad * 57.2957795f;
        }
        if (link.flags & ROBOT_UI_MODE_VALID)
        {
            next.valid |= UI_VALID_MODE;
            next.chassis_mode = (RobotUiMode_e)link.mode;
        }
    }
    if (next.cap_percent != ui_state.cap_percent)
    {
        dirty_figure(F_CAP_FILL);
        dirty_figure(F_CAP_VALUE);
        if (decimal_digits(next.cap_percent) != decimal_digits(ui_state.cap_percent))
        {
            dirty_char(C_CAP_UNIT);
        }
    }
    if (next.heat != ui_state.heat || next.heat_limit != ui_state.heat_limit)
        dirty_figure(F_HEAT_FILL);
    if (next.heat != ui_state.heat)
        dirty_figure(F_HEAT_VALUE);
    if (next.heat_limit != ui_state.heat_limit)
        dirty_char(C_HEAT_MAX);
    if (next.coins != ui_state.coins)
        dirty_char(C_COINS_VALUE);
    if (next.ammo_count != ui_state.ammo_count)
        dirty_char(C_AMMO_VALUE);
    /* 关节角文字只在整度变化时更新。 */
    if (next.joint_deg != ui_state.joint_deg)
        dirty_char(C_ANGLE_VALUE);
    if (next.timer_s != ui_state.timer_s)
        dirty_char(C_TIMER);
    if (next.friction_ready != ui_state.friction_ready)
        dirty_figure(F_FRIC);
    if (next.chassis_mode != ui_state.chassis_mode || ((next.valid ^ ui_state.valid) & UI_VALID_MODE))
    {
        dirty_figure(F_MODE_L);
        dirty_figure(F_MODE_M);
        dirty_figure(F_MODE_R);
        dirty_char(C_FREE);
        dirty_char(C_FOLLOW);
    }
    if (next.pitch_deg != ui_state.pitch_deg)
        dirty_figure(F_PITCH_INDICATOR);

    if (next.armor_deg != ui_state.armor_deg)
        s_ui_scene.dirty_figures |= 15u;
    ui_state = next;
    UiGeometry_Armor(next.armor_deg, armor_snapshot);
    UiGeometry_Pitch(next.pitch_deg, &pitch_geometry);
}

/* 图元/文字可见性归本画面；失效只删除该动态项。 */
static int Visible(unsigned index)
{
    static const uint16_t figure_flags[F_COUNT] = {
        [F_FRIC] = UI_VALID_FRICTION, [F_CAP_FILL] = UI_VALID_CAP, [F_CAP_VALUE] = UI_VALID_CAP,
        [F_HEAT_FILL] = UI_VALID_HEAT, [F_HEAT_VALUE] = UI_VALID_HEAT,
        [F_PITCH_INDICATOR] = UI_VALID_PITCH, [F_TIMER_L] = UI_VALID_TIMER, [F_TIMER_R] = UI_VALID_TIMER,
        [F_MODE_L] = UI_VALID_MODE, [F_MODE_M] = UI_VALID_MODE, [F_MODE_R] = UI_VALID_MODE
    };
    static const uint16_t text_flags[C_COUNT] = {
        [C_CAP_UNIT] = UI_VALID_CAP, [C_HEAT_MAX] = UI_VALID_HEAT, [C_COINS_VALUE] = UI_VALID_COINS,
        [C_AMMO_VALUE] = UI_VALID_AMMO, [C_ANGLE_TITLE] = UI_VALID_ANGLE, [C_ANGLE_VALUE] = UI_VALID_ANGLE,
        [C_TIMER] = UI_VALID_TIMER, [C_TIMER_TITLE] = UI_VALID_TIMER
    };
    unsigned flag;
    if (index < 4u)
        flag = UI_VALID_ARMOR;
    else if (index < 4u + F_COUNT)
        flag = figure_flags[index - 4u];
    else
        flag = text_flags[index - 4u - F_COUNT];
    if (flag == UI_VALID_MODE && ui_state.chassis_mode != ROBOT_UI_FREE && ui_state.chassis_mode != ROBOT_UI_FOLLOW)
        return 0;
    return flag == 0u || (ui_state.valid & flag) != 0u;
}
/* 首次ADD、失效DELETE；已画且变化才MODIFY，实时装甲组单独安排。 */
static int Needs(unsigned index)
{
    if (!Visible(index))
        return s_ui_scene.drawn[index];
    if (!s_ui_scene.drawn[index])
        return 1;
    return index < 4u + F_COUNT ? (s_ui_scene.dirty_figures & (1u << index)) != 0u
                                : (s_ui_scene.dirty_text & (1u << (index - 4u - F_COUNT))) != 0u;
}
/* 发送成功后才改变本地画面记录；DMA异常会重新首绘。 */
static void Commit(unsigned index)
{
    s_ui_scene.drawn[index] = (uint8_t)Visible(index);
    if (index < 4u + F_COUNT)
        s_ui_scene.dirty_figures &= ~(1u << index);
    else
        s_ui_scene.dirty_text &= ~(1u << (index - 4u - F_COUNT));
}
/* 以固定编号构造图元，避免运行期登记和builder函数指针。 */
static void BuildFigure(unsigned index, RefereeGraphic_t *g)
{
    RefereeGraphicOperation_e op = !Visible(index)        ? REFEREE_GRAPHICS_DELETE
                                   : s_ui_scene.drawn[index] ? REFEREE_GRAPHICS_MODIFY
                                                          : REFEREE_GRAPHICS_ADD;
    if (index < 4u)
    {
        BuildArmorLine(g, op, index);
        return;
    }
    switch (index - 4u)
    {
    case F_CROSS_H:
        BuildCrossH(g, op);
        break;
    case F_CROSS_V:
        BuildCrossV(g, op);
        break;
    case F_DOT:
        BuildDot(g, op);
        break;
    case F_FRIC:
        BuildFriction(g, op);
        break;
    case F_CAP_FRAME:
        BuildCapFrame(g, op);
        break;
    case F_CAP_FILL:
        BuildCapFill(g, op);
        break;
    case F_HEAT_FRAME:
        BuildHeatFrame(g, op);
        break;
    case F_HEAT_FILL:
        BuildHeatFill(g, op);
        break;
    case F_MODE_L:
        BuildModePart(g, op, 0u);
        break;
    case F_MODE_M:
        BuildModePart(g, op, 1u);
        break;
    case F_MODE_R:
        BuildModePart(g, op, 2u);
        break;
    case F_PITCH_BASE:
        BuildPitchBase(g, op);
        break;
    case F_PITCH_INDICATOR:
        BuildPitchIndicator(g, op);
        break;
    case F_BASE_PIVOT:
        BuildBasePivot(g, op);
        break;
    case F_CAP_LOW:
        CapLow(g, op);
        break;
    case F_CAP_MID:
        CapMid(g, op);
        break;
    case F_CAP_HIGH:
        CapHigh(g, op);
        break;
    case F_HEAT_LOW:
        HeatLow(g, op);
        break;
    case F_HEAT_MID:
        HeatMid(g, op);
        break;
    case F_HEAT_HIGH:
        HeatHigh(g, op);
        break;
    case F_COINS_RAIL:
        CoinsRail(g, op);
        break;
    case F_AMMO_RAIL:
        AmmoRail(g, op);
        break;
    case F_MODE_RAIL:
        ModeRail(g, op);
        break;
    case F_TIMER_L:
        TimerLeft(g, op);
        break;
    case F_TIMER_R:
        TimerRight(g, op);
        break;
    case F_CAP_VALUE:
        BuildCapValue(g, op);
        break;
    case F_HEAT_VALUE:
        BuildHeatValue(g, op);
        break;

    default:
        memset(g, 0, sizeof(*g));
        break;
    }
}
/* 文字包一次一个，轮转避免持续变化的角度挤占其他字符。 */
static int SendText(unsigned index)
{
    UiText_t t;
    unsigned global = 4u + F_COUNT + index;
    RefereeGraphicOperation_e op = !Visible(global)        ? REFEREE_GRAPHICS_DELETE
                                   : s_ui_scene.drawn[global] ? REFEREE_GRAPHICS_MODIFY
                                                           : REFEREE_GRAPHICS_ADD;
    switch (index)
    {
    case C_CAP_TITLE:
        CapTitle(&t, op);
        break;
    case C_CAP_MAX:
        CapMax(&t, op);
        break;
    case C_CAP_UNIT:
        CapUnit(&t, op);
        break;
    case C_HEAT_TITLE:
        HeatTitle(&t, op);
        break;
    case C_HEAT_MAX:
        HeatMax(&t, op);
        break;
    case C_COINS_TITLE:
        CoinsTitle(&t, op);
        break;
    case C_ANGLE_TITLE:
        AngleTitle(&t, op);
        break;
    case C_ANGLE_VALUE:
        AngleValue(&t, op);
        break;
    case C_AMMO_TITLE:
        AmmoTitle(&t, op);
        break;
    case C_FREE:
        FreeMode(&t, op);
        break;
    case C_FOLLOW:
        FollowMode(&t, op);
        break;
    case C_ARMOR:
        ArmorLabel(&t, op);
        break;
    case C_TIMER:
        TimerValue(&t, op);
        break;
    case C_TIMER_TITLE:
        TimerTitle(&t, op);
        break;
    case C_COINS_VALUE:
        CoinsValue(&t, op);
        break;
    case C_AMMO_VALUE:
        AmmoValue(&t, op);
        break;

    default:
        return 0;
    }
    if (!RefereeGraphics_SendText(s_ui_scene.sender, s_ui_scene.sender + 0x100u, &t.figure, t.data,
                                  (uint8_t)t.figure.detail_b))
        return 0;
    Commit(global);
    s_ui_scene.next_text = (uint8_t)((index + 1u) % C_COUNT);
    s_ui_scene.last_was_text = 1u;
    return 1;
}
/* Find the next pending text in the scene's existing round-robin order. */
static unsigned NextPendingText(void)
{
    unsigned i;
    for (i = 0u; i < C_COUNT; ++i)
    {
        unsigned index = (s_ui_scene.next_text + i) % C_COUNT;
        if (Needs(4u + F_COUNT + index)) return index;
    }
    return C_COUNT;
}

/* 新客户端/串口异常清理后重画；不改变发送间隔或裁判序号。 */
static void ResetScene(void)
{
    memset(s_ui_scene.drawn, 0, sizeof(s_ui_scene.drawn));
    s_ui_scene.dirty_figures = 0x7fffffffu;
    s_ui_scene.dirty_text = (1u << C_COUNT) - 1u;
    s_ui_scene.clear = 1u;
    s_ui_scene.initial = 1u;
    s_ui_scene.next_figure = 4u;
    s_ui_scene.next_text = 0u;
}
/* 启动只初始化本业务私有状态，不创建任务、队列或启动串口。 */
void InfantryUi_Init(void)
{
    memset(&s_ui_scene, 0, sizeof(s_ui_scene));
    memset(&ui_state, 0, sizeof(ui_state));
    ResetScene();
}
/* Submit one figure packet and advance only the accepted scene state. */
static int SendFigures(const unsigned *indices, unsigned count)
{
    RefereeGraphic_t graphics[7];
    unsigned i, last = indices[count - 1u];
    for (i = 0u; i < count; ++i)
        BuildFigure(indices[i], &graphics[i]);
    if (!RefereeGraphics_Send(s_ui_scene.sender, s_ui_scene.sender + 0x100u, graphics, (uint8_t)count))
        return 0;
    for (i = 0u; i < count; ++i)
        Commit(indices[i]);
    if (last >= 4u)
        s_ui_scene.next_figure = (uint8_t)(4u + (last - 3u) % F_COUNT);
    s_ui_scene.last_was_text = 0u;
    return 1;
}

/* Clear, draw static elements, then alternate text and figure updates. */
static int SendScene(void)
{
    unsigned indices[7], count = 0u, i, text_index;
    if (s_ui_scene.clear)
    {
        if (!RefereeGraphics_Delete(s_ui_scene.sender, s_ui_scene.sender + 0x100u, 2u, 0u)) return 0;
        s_ui_scene.clear = 0u;
        return 1;
    }
    if (s_ui_scene.initial)
    {
        for (i = 4u; i < 4u + F_COUNT && count < 7u; ++i)
            if (Visible(i) && !s_ui_scene.drawn[i])
                indices[count++] = i;
        if (count) return SendFigures(indices, count);
        for (i = 0u; i < C_COUNT; ++i)
            if (Visible(4u + F_COUNT + i) && !s_ui_scene.drawn[4u + F_COUNT + i])
                return SendText(i);
        s_ui_scene.initial = 0u;
    }

    text_index = NextPendingText();
    if (!s_ui_scene.last_was_text && text_index < C_COUNT)
        return SendText(text_index);
    for (i = 0u; i < 4u; ++i)
        if (Visible(i) || s_ui_scene.drawn[i])
            indices[count++] = i;
    for (i = 0u; i < F_COUNT && count < 7u; ++i)
    {
        unsigned index = 4u + (s_ui_scene.next_figure - 4u + i) % F_COUNT;
        if (Needs(index)) indices[count++] = index;
    }
    if (count) return SendFigures(indices, count);
    return text_index < C_COUNT && SendText(text_index);
}

/* 控制拍末尾调用；34ms至多提交一包，无等待，身份及显示年龄不影响运动。 */
void InfantryUi_Step(uint32_t now_us)
{
    RefereeOutput_t referee;
    unsigned sender;
    UartFrameTxState_e tx = Referee_GetTxState();
    uint32_t read_us;
    if (tx == UART_FRAME_TX_BUSY)
        return;
    if (s_ui_scene.in_flight)
    {
        s_ui_scene.in_flight = 0u;
        if (tx == UART_FRAME_TX_ERROR)
            ResetScene();
    }
    if (s_ui_scene.sent && (uint32_t)(now_us - s_ui_scene.last_submit_us) < UI_SEND_INTERVAL_MS * 1000u)
        return;
    if (!Referee_GetOutput(&referee))
        return;
    read_us = SystemTimebase_NowUs(); /* 年龄按读取时刻，限频仍按控制拍时间。 */
    if (!(referee.received_mask & REFEREE_RECEIVED_STATUS) ||
        (uint32_t)(read_us - referee.robot_status.timestamp_us) >= UI_REFEREE_TIMEOUT_US)
        return;
    /* 本画面用于步兵选手端；ID由真实裁判状态给出，不使用默认机器人身份。 */
    sender = referee.robot_status.robot_id;
    if (!((sender >= 3u && sender <= 5u) || (sender >= 103u && sender <= 105u)))
        return;
    if (s_ui_scene.sender != sender)
    {
        s_ui_scene.sender = (uint16_t)sender;
        ResetScene();
    }
    CaptureState(&referee, read_us);
    if (!SendScene()) return;
    s_ui_scene.sent = 1u;
    s_ui_scene.in_flight = 1u;
    s_ui_scene.last_submit_us = now_us;
}
