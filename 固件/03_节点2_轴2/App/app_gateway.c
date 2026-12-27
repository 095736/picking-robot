#include "app_gateway.h"

#if COMM_GATEWAY

#include "usart.h"

extern UART_HandleTypeDef huart2;

/* ------------------------------ 帧定义 ----------------------------------
 * 主控板 = 纯网关: 树莓派 UART 下来一颗 20B 合帧指令, 主控按轴拆成三条
 * 单轴 CMD_n (0x101~0x103) 点名下发, 再发一条 SYNC 决定本轮放行哪几轴。
 * 主控不下发本地执行 (主控没有电机)。
 * ------------------------------------------------------------------------ */
#define GW_HDR1          0xAAU
#define GW_HDR2          0x55U
#define GW_TYPE_CMD      0x10U   /* 下行: 20B = mode/axis_en + 3x(pos+vel) */
#define GW_TYPE_CTRL     0x11U   /* 下行: 4B  = CAN CONTROL 载荷 */
#define GW_TYPE_ESTOP    0x12U   /* 下行: 2B  = CAN ESTOP 载荷 */
#define GW_TYPE_SYNC     0x13U   /* 下行: 2B  = sync_seq + cmd_seq_echo */
#define GW_TYPE_MODE     0x14U   /* 下行: 1B = bit0 逐轴放行使能 (0=三轴同拍) */
#define GW_TYPE_STATE    0x81U   /* 上行: mask/ackmask + 3x12B STATUS */

/* ---- 退安全位: 任一节点故障/离线 或 急停 -> 在线轴回这个姿态 ----
 * 单位 0.001 deg, 按机械结构把"不干涉、不撞限位"的姿态填进来 */
#ifndef GW_SAFE_POS_1
#define GW_SAFE_POS_1    0
#endif
#ifndef GW_SAFE_POS_2
#define GW_SAFE_POS_2    0
#endif
#ifndef GW_SAFE_POS_3
#define GW_SAFE_POS_3    0
#endif
#define GW_STEP_MS       20U     /* 逐轴放行时相邻两轴的间隔 (削峰用) */
#define GW_SAFE_SETTLE_MS 3000U  /* 安全位下发后等 3s 再允许复位 */
#define GW_RX_TIMEOUT_MS 100U    /* 字节流中断超时 -> 状态机复位 */
#define GW_UPLINK_MS     10U     /* 上行周期 100Hz */

#define GW_UPLINK_LEN    41U     /* AA 55 81 + mask/ackmask + 36B + XOR */

/* 上行 b[3] 位分配: b0~b2 = 状态新鲜掩码, b3~b5 = 到位应答掩码 (bit3 对应轴1) */
#define GW_MASK_ACK_SHIFT 3U

/* --------------------------- 下行指令队列 ------------------------------- */
/* UART ISR 单生产者, 主循环单消费者 (SPSC, 与 CAN 队列同一模式) */
typedef struct {
    uint8_t type;
    uint8_t payload[20];
} GwCmd_t;

#define GW_CMDQ_LEN 4U   /* 2 的幂 */

static GwCmd_t          s_cmdq[GW_CMDQ_LEN];
static volatile uint8_t s_cmdq_head;
static volatile uint8_t s_cmdq_tail;
static volatile uint32_t s_cmdq_drop;    /* 诊断: 主循环消费不过来 */

/* --------------------------- RX 字节状态机 ------------------------------ */
typedef enum {
    GW_ST_H1,      /* 等 AA */
    GW_ST_H2,      /* 等 55 */
    GW_ST_TYPE,    /* 收 type, 查长度 */
    GW_ST_PAY,     /* 收 payload */
    GW_ST_XOR      /* 收校验 */
} GwSt;

/* ISR 写、主循环读的状态必须 volatile */
static volatile GwSt  s_rx_st;
static uint8_t        s_rx_byte;      /* 单字节接收缓冲 */
static uint8_t        s_rx_type;
static uint8_t        s_rx_need;
static uint8_t        s_rx_idx;
static uint8_t        s_rx_xor;
static uint8_t        s_rx_pay[20];
static volatile uint32_t s_rx_last_ms;
static volatile uint32_t s_rx_csum_err; /* 诊断: 校验失败 */

/* ------------------------------ 上行 TX --------------------------------- */
static uint8_t          s_tx[2][GW_UPLINK_LEN];   /* 乒乓缓冲 */
static uint8_t          s_tx_sel;
static volatile uint8_t s_tx_active;
static uint32_t         s_last_uplink_ms;

/* ---------------------- 点名下发 / 到位握手状态 ------------------------- */
static uint8_t  s_last_axis_en;     /* 最近一次 CMD 的轴使能掩码 -> SYNC 轴掩码 */
static uint8_t  s_last_cmd_seq;     /* 最近一次点名的序号 */
static uint16_t s_named;            /* 诊断: 累计点名帧数 */

/* 运行模式: 1 = 逐轴放行(拆三条 SYNC 错开 GW_STEP_MS), 0 = 三轴同拍(联动插补) */
static uint8_t  s_step_mode;
static uint8_t  s_step_pending;
static uint8_t  s_step_idx;
static uint32_t s_step_ms;
static uint8_t  s_step_sync_seq;
static uint8_t  s_step_cmd_echo;

/* 安全位状态机 */
static uint8_t  s_safe_latched;
static uint32_t s_safe_ms;

/* ---------------------- RX 状态机 (UART ISR 上下文) -------------------- */

static uint8_t GwPayloadLen(uint8_t type)
{
    switch (type)
    {
    case GW_TYPE_CMD:   return 20U;                       /* mode/axis_en + 3x6B */
    case GW_TYPE_CTRL:  return (uint8_t)COMM_LEN_CONTROL;
    case GW_TYPE_ESTOP: return (uint8_t)COMM_LEN_ESTOP;
    case GW_TYPE_SYNC:  return 2U;                        /* sync_seq + cmd_seq_echo */
    case GW_TYPE_MODE:  return 1U;                        /* bit0=逐轴放行使能 */
    default:            return 0U;
    }
}

static void GwRxByte(uint8_t b)
{
    s_rx_last_ms = HAL_GetTick();

    switch (s_rx_st)
    {
    case GW_ST_H1:
        if (b == GW_HDR1) s_rx_st = GW_ST_H2;
        break;

    case GW_ST_H2:
        if (b == GW_HDR2) s_rx_st = GW_ST_TYPE;
        else if (b != GW_HDR1) s_rx_st = GW_ST_H1;
        break;

    case GW_ST_TYPE:
        s_rx_need = GwPayloadLen(b);
        if (s_rx_need == 0U)
        {
            s_rx_st = GW_ST_H1;          /* 未知类型, 重同步 */
            break;
        }
        s_rx_type = b;
        s_rx_xor = b;                    /* XOR 覆盖 type..payload */
        s_rx_idx = 0U;
        s_rx_st = GW_ST_PAY;
        break;

    case GW_ST_PAY:
        s_rx_pay[s_rx_idx++] = b;
        s_rx_xor ^= b;
        if (s_rx_idx >= s_rx_need) s_rx_st = GW_ST_XOR;
        break;

    case GW_ST_XOR:
        s_rx_st = GW_ST_H1;
        if (b != s_rx_xor)
        {
            s_rx_csum_err++;
            break;
        }
        {
            uint8_t next = (uint8_t)((s_cmdq_head + 1U) & (GW_CMDQ_LEN - 1U));
            if (next == s_cmdq_tail)
            {
                s_cmdq_drop++;
            }
            else
            {
                uint8_t i;
                s_cmdq[s_cmdq_head].type = s_rx_type;
                for (i = 0U; i < s_rx_need; i++)
                    s_cmdq[s_cmdq_head].payload[i] = s_rx_pay[i];
                s_cmdq_head = next;
            }
        }
        break;

    default:
        s_rx_st = GW_ST_H1;
        break;
    }
}

/* --------------------------- HAL / 中断回调 ----------------------------- */

void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        GwRxByte(s_rx_byte);
        (void)HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1U);
    }
}

/* 帧错误/溢出: 中止可能被打断的 TX 并清 s_tx_active, 否则 TxCplt 不再来,
 * 100Hz 上行会永久停摆; RX 状态机由超时机制自然重同步 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        (void)HAL_UART_AbortTransmit(huart);
        s_tx_active = 0U;
        (void)HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1U);
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        s_tx_active = 0U;
    }
}

/* ------------------------------ 内部实现 -------------------------------- */

static int16_t GwGetI16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static int32_t GwGetI32(const uint8_t *p)
{
    return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                     ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}

/* 20B 合帧 -> 三条单轴点名帧 (0x101/102/103), 每轴各自的 en 位一起下发 */
static void GwDispatchCmd(const uint8_t *d)
{
    uint8_t axis;
    uint8_t mode  = (uint8_t)(d[1] & 0x07U);
    uint8_t en    = (uint8_t)((d[1] >> 3) & 0x07U);

    /* 安全位锁存期间: 中止当前流程 —— 指令一律丢弃, 直到 RESET_FAULT
       (急停/控制帧不受影响, 复位通道保持畅通) */
    if (s_safe_latched != 0U) return;

    s_last_cmd_seq = d[0];
    s_last_axis_en = en;

    for (axis = 1U; axis <= COMM_NODE_MAX; axis++)
    {
        uint8_t  mode_en;
        int32_t  pos;
        int16_t  vel;

        /* 本轴未使能: 只更新序号, 不装载 (mode_en 的 bit3 = 0) */
        mode_en = (en & (uint8_t)(1U << (axis - 1U))) ? (uint8_t)(mode | 0x08U) : mode;

        pos = GwGetI32(&d[2U + 6U * (axis - 1U)]);
        vel = GwGetI16(&d[6U + 6U * (axis - 1U)]);

        Comm_SendMasterCmd(axis, d[0], mode_en, pos, vel);
        s_named++;
    }
}

/* SYNC: 用最近一次点名的轴使能掩码作为"本轮放行轴掩码"
 * 联动模式 : 一条 SYNC 放行全部使能轴 -> 三轴同拍 (插补精度前提)
 * 逐轴模式 : 拆成三条 SYNC, 每 GW_STEP_MS 放行一轴 -> 峰值电流不叠加 */
static void GwDispatchSync(const uint8_t *d)
{
    uint8_t mask = (uint8_t)(s_last_axis_en & COMM_SYNC_ALL_AXES);

    if (s_safe_latched != 0U) return;      /* 安全位锁存: 不让残留 SYNC 放行旧目标 */

    if ((s_step_mode != 0U) && (mask == COMM_SYNC_ALL_AXES))
    {
        s_step_sync_seq = d[0];
        s_step_cmd_echo = d[1];
        s_step_idx      = 0U;
        s_step_ms       = HAL_GetTick();
        s_step_pending  = 1U;          /* 真正的发送放到 Poll 里按 20ms 节拍走 */
        return;
    }

    Comm_SendMasterSync(d[0], d[1], mask);
}

/* 逐轴放行节拍器: 每 GW_STEP_MS 放行下一轴, 顺序 轴1 -> 轴2 -> 轴3 */
static void GwStepTicker(uint32_t now)
{
    if (s_step_pending == 0U) return;
    if ((uint32_t)(now - s_step_ms) < GW_STEP_MS) return;

    s_step_ms = now;
    if (s_step_idx < COMM_NODE_MAX)
    {
        Comm_SendMasterSync(s_step_sync_seq, s_step_cmd_echo,
                            (uint8_t)(1U << s_step_idx));
        s_step_idx++;
    }
    else
    {
        s_step_pending = 0U;
    }
}

/* ------------------------------ 接口 ------------------------------------ */

void Gateway_Init(void)
{
    s_safe_latched = 0U;
    s_step_mode    = 0U;
    s_step_pending = 0U;
    (void)HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1U);
}

/* ---- 安全位判定 ------------------------------------------------
 * 触发条件(任一):
 *   - 某节点心跳超时 (离线)
 *   - 某节点 STATUS[6] 进入保护态 (Sguan_MotorStatus.h: >= 0x0E)
 *   - 急停锁存
 * 动作(只做一次):
 *   - 故障/离线节点: CONTROL STOP (它自己会停机 + 抱闸)
 *   - 在线节点    : 下发 mode=0 绝对安全位 + SYNC 放行 -> 退到安全姿态
 *   - 置 s_safe_latched, 直到收到 CONTROL RESET_FAULT 才解除
 * ---------------------------------------------------------------- */
static void GwSafetyCheck(uint32_t now)
{
    uint8_t fault = 0U;
    uint8_t online_mask = 0U;
    uint8_t n;

    if (s_safe_latched != 0U) return;

    for (n = 1U; n <= COMM_NODE_MAX; n++)
    {
        uint8_t st[COMM_LEN_STATUS];

        if (Comm_GwIsOnline(n) == 0U)
        {
            fault = 1U;                                  /* 心跳超时 = 离线 */
            continue;
        }
        online_mask |= (uint8_t)(1U << (n - 1U));
        if (Comm_GwGetStatus(n, st))
        {
            if (st[6] >= 0x0E) fault = 1U;               /* 电机保护态 */
            if ((st[7] & COMM_FLAG_ESTOP) != 0U) fault = 1U;
        }
    }

    if (fault == 0U) return;

    /* 1. 故障轴停机抱闸 (点对点, 只打故障/离线掩码) */
    {
        uint8_t bad = (uint8_t)(COMM_SYNC_ALL_AXES & ~online_mask);
        if (bad != 0U)
        {
            Comm_SendMasterControl((uint8_t)(++s_named & 0xFFU),
                                   COMM_CTRL_STOP, bad);
        }
    }

    /* 2. 在线轴退安全位: 绝对位置 + SYNC */
    if (online_mask != 0U)
    {
        static const int32_t safe_pos[COMM_NODE_MAX] = {
            GW_SAFE_POS_1, GW_SAFE_POS_2, GW_SAFE_POS_3
        };
        uint8_t seq = (uint8_t)(++s_named & 0xFFU);

        for (n = 1U; n <= COMM_NODE_MAX; n++)
        {
            if ((online_mask & (uint8_t)(1U << (n - 1U))) == 0U) continue;
            Comm_SendMasterCmd(n, seq, 0x08U /* mode=0 绝对 + en */,
                               safe_pos[n - 1U], 0);
        }
        Comm_SendMasterSync(seq, seq, online_mask);
    }

    s_safe_latched = 1U;
    s_safe_ms = now;
}

void Gateway_Poll(void)
{
    uint32_t now = HAL_GetTick();

    /* 1. 下行帧流中断超时 -> RX 状态机复位 (下一帧 AA55 自然重同步) */
    if (s_rx_st != GW_ST_H1 && (now - s_rx_last_ms) > GW_RX_TIMEOUT_MS)
    {
        s_rx_st = GW_ST_H1;
    }

    /* 2. 排空指令队列: 喂狗 -> 按轴点名下发 (主控没有电机, 不做本地执行) */
    while (s_cmdq_tail != s_cmdq_head)
    {
        GwCmd_t c = s_cmdq[s_cmdq_tail];
        s_cmdq_tail = (uint8_t)((s_cmdq_tail + 1U) & (GW_CMDQ_LEN - 1U));

        switch (c.type)
        {
        case GW_TYPE_CMD:
            Comm_FeedWd();
            GwDispatchCmd(c.payload);
            break;
        case GW_TYPE_SYNC:
            Comm_FeedWd();
            GwDispatchSync(c.payload);
            break;
        case GW_TYPE_CTRL:
            Comm_FeedWd();
            Comm_SendMasterControl(c.payload[0], c.payload[1], c.payload[2]);
            /* 复位指令: 解除安全位锁存, 允许下一轮正常点名 */
            if (c.payload[1] == COMM_CTRL_RESET_FAULT)
            {
                s_safe_latched = 0U;
            }
            break;
        case GW_TYPE_ESTOP:
            Comm_FeedWd();
            Comm_TriggerEstop();
            Comm_SendMasterEstop(c.payload[0], c.payload[1]);
            break;
        case GW_TYPE_MODE:
            Comm_FeedWd();
            s_step_mode = (uint8_t)(c.payload[0] & 0x01U);   /* bit0 = 逐轴放行 */
            s_step_pending = 0U;
            break;
        default:
            break;
        }
    }

    /* 2.5 逐轴放行节拍器 + 安全位判定 */
    GwStepTicker(now);
    GwSafetyCheck(now);

    /* 3. 100Hz 状态汇总上行: 中断发送, 上一帧未发完则跳过本周期 */
    if ((now - s_last_uplink_ms) >= GW_UPLINK_MS)
    {
        s_last_uplink_ms = now;
        if (s_tx_active == 0U)
        {
            uint8_t *b = s_tx[s_tx_sel];
            uint8_t mask = 0U;
            uint8_t ackmask = 0U;
            uint8_t xorv = GW_TYPE_STATE;
            uint8_t n;

            b[0] = GW_HDR1;
            b[1] = GW_HDR2;
            b[2] = GW_TYPE_STATE;
            for (n = 1U; n <= COMM_NODE_MAX; n++)
            {
                uint8_t st[COMM_LEN_STATUS];
                uint8_t ack_code;
                uint8_t pos_err;
                uint8_t i;

                if (Comm_GwGetStatus(n, st) && Comm_GwIsOnline(n))
                    mask |= (uint8_t)(1U << (n - 1U));
                for (i = 0U; i < (uint8_t)COMM_LEN_STATUS; i++)
                {
                    b[4U + (uint32_t)(n - 1U) * COMM_LEN_STATUS + i] = st[i];
                    xorv ^= st[i];
                }
                /* 到位应答: 只有 ACK_INPOS 才算这一轴到位 */
                if (Comm_GwGetAck(n, &ack_code, &pos_err) && (ack_code == COMM_ACK_INPOS))
                {
                    ackmask |= (uint8_t)(1U << (n - 1U));
                }
            }
            b[3] = (uint8_t)(mask | (uint8_t)(ackmask << GW_MASK_ACK_SHIFT));
            if (s_safe_latched != 0U) b[3] |= 0x40U;   /* bit6: 安全位锁存中 */
            if (s_step_mode    != 0U) b[3] |= 0x80U;   /* bit7: 逐轴放行模式 */
            xorv ^= b[3];
            b[GW_UPLINK_LEN - 1U] = xorv;

            s_tx_active = 1U;
            s_tx_sel ^= 1U;
            if (HAL_UART_Transmit_IT(&huart2, b, GW_UPLINK_LEN) != HAL_OK)
            {
                s_tx_active = 0U;
            }
        }
    }
}

#endif /* COMM_GATEWAY */
