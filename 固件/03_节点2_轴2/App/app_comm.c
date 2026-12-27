#include "app_comm.h"
#include "fdcan.h"
#include "bsp_sys.h"
#if !COMM_MASTER_ONLY
#include "SguanFOC.h"
#include "UserData_Function.h"     /* User_Brake_Set 等用户接口 (抱闸/采样) */
#endif

extern FDCAN_HandleTypeDef hfdcan1;

/* DLC码 -> 字节数 (与 HAL DLCtoBytes 一致; CAN FD 无 10/14/18 字节档) */
static const uint8_t s_dlc2len[16] = {
    0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64
};

/* 字节数 -> DLC 码 (只覆盖本协议用到的档位) */
static uint32_t Len2Dlc(uint8_t len)
{
    if (len <= 8U) return (uint32_t)len;
    switch (len)
    {
    case 12U: return 9U;
    case 16U: return 10U;
    case 20U: return 11U;
    case 24U: return 12U;
    case 32U: return 13U;
    case 48U: return 14U;
    case 64U: return 15U;
    default:  return 8U;
    }
}

static void Comm_SendFrame(uint32_t id, const uint8_t *data, uint8_t len);

#if !COMM_MASTER_ONLY
void Comm_SendAck(uint8_t code, uint8_t pos_err);   /* 前置声明: 被 Comm_OnCmd 调用 */
#endif

/* ---------------------------------------------------------------------------
 * 接收环形队列: FDCAN ISR 单生产者, 主循环单消费者 (SPSC)
 * -------------------------------------------------------------------------*/
#define COMM_RXQ_DATA_LEN  16U   /* 容纳最长帧 12B (STATUS) */

typedef struct {
    uint32_t id;
    uint8_t  dlc;      /* FDCAN DLC 码 */
    uint8_t  data[COMM_RXQ_DATA_LEN];
} Comm_Frame_t;

#define COMM_RXQ_LEN  8U   /* 2 的幂 */

static Comm_Frame_t          s_rxq[COMM_RXQ_LEN];
static volatile uint8_t      s_rxq_head;
static volatile uint8_t      s_rxq_tail;
static volatile uint32_t     s_rxq_drop;   /* 诊断: 软件队列溢出丢帧 */
static volatile uint32_t     s_rx_lost;    /* 诊断: 硬件 RX FIFO 丢帧 */
static volatile uint32_t     s_rxfull;     /* 诊断: 硬件 RX FIFO 满次数 */
static volatile uint32_t     s_txbusy;     /* 诊断: TX FIFO 满被拒次数 */

/* 主控看门狗: TIM17 ISR 递增, 收到本节点的控制帧时 ISR 清零 */
static volatile uint32_t     s_tick_ms;    /* 自由运行毫秒节拍 (TDMA 用) */
static volatile uint32_t     s_wd_ms;
static uint8_t               s_autostop_done;   /* 主循环独占 */

/* 指令锁存: 全部主循环上下文 */
static uint8_t  s_have_cmd;
static uint8_t  s_last_cmd_seq;
static uint8_t  s_have_ctrl;
static uint8_t  s_last_ctrl_seq;
static uint8_t  s_pending_valid;
static uint8_t  s_pending_mode;
static uint8_t  s_pending_off;    /* 1 = mode 为位置偏移, 装载时累加而非覆盖 */
static uint8_t  s_pending_en;
static int32_t  s_pending_pos;
static int16_t  s_pending_vel;
static uint8_t  s_applied;
static uint8_t  s_last_sync_seq;
static uint8_t  s_ack_done;       /* 本轮到位应答已发 (装载后清零) */

/* 急停: FDCAN ISR 写, 主循环读 (u8 原子) */
static volatile uint8_t s_estop_latch;
static uint8_t          s_evt_sent;      /* 主循环独占 */

/* TDMA 状态发送 (主循环独占) */
static uint32_t s_last_status_tick;
static uint8_t  s_status_seq;

#if COMM_GATEWAY
/* 状态镜像 + 到位应答镜像 (仅主循环读写) */
static uint8_t  s_gw_data[3][COMM_LEN_STATUS];
static uint32_t s_gw_seen[3];
static uint8_t  s_gw_ack[3];
static uint8_t  s_gw_err[3];
static uint8_t  s_gw_ack_seq[3];
static uint32_t s_gw_ack_ms[3];
static uint32_t s_gw_hb_ms[3];       /* 心跳最后到达时刻 */
#endif

/* bus-off 诊断与恢复 (ISR 写, 主循环读) */
static volatile uint8_t  s_busoff_flag;
static volatile uint32_t s_busoff_cnt;
static volatile uint32_t s_busoff_ms;
static uint32_t          s_hb_tick;   /* 节点侧心跳节拍 */

/* ------------------------------ 小端 pack/unpack ------------------------- */

static uint16_t GetU16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static int32_t GetI32(const uint8_t *p)
{
    return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                     ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}

static void PutU16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)(v >> 8);
}

static void PutI32(uint8_t *p, int32_t v)
{
    uint32_t u = (uint32_t)v;
    p[0] = (uint8_t)(u & 0xFFU);
    p[1] = (uint8_t)((u >> 8) & 0xFFU);
    p[2] = (uint8_t)((u >> 16) & 0xFFU);
    p[3] = (uint8_t)(u >> 24);
}

/* float -> 定标整数, 先夹取再转换避免越界 UB */
static int32_t F2I(float v, int32_t lo, int32_t hi)
{
    if (v >= 2147483520.0f) return hi;
    if (v <= -2147483520.0f) return lo;
    v = (v >= 0.0f) ? (v + 0.5f) : (v - 0.5f);
    if (v < (float)lo) return lo;
    if (v > (float)hi) return hi;
    return (int32_t)v;
}

/* ============================== ISR 侧 ================================== */

/* FDCAN ISR 内处理一帧: 只做"是否我的帧"判定 + 喂狗 + 入队, 不做解析 */
static void Comm_IsrFrame(uint32_t id, uint32_t dlc, const uint8_t *data, uint8_t len)
{
    uint8_t next;
    uint8_t n;
    uint8_t i;
    Comm_Frame_t *f;
    uint8_t accept = 0U;

    switch (id)
    {
    case COMM_ID_SYNC:
    case COMM_ID_CONTROL:
    case COMM_ID_ESTOP:
        accept = 1U;                       /* 广播帧, 全网都收 */
        break;

    default:
        /* 单轴指令: 只认自己那条 (主控按 ID 点名的落点) */
        if ((id >= COMM_ID_CMD(1U)) && (id <= COMM_ID_CMD(COMM_NODE_MAX)))
        {
            accept = (id == COMM_ID_CMD(NODE_ID)) ? 1U : 0U;
        }
        /* 状态帧 / 应答帧: 节点侧不需要, 网关侧由 Dispatch 处理 */
        else if ((id >= COMM_ID_STATUS(1U)) && (id <= COMM_ID_STATUS(COMM_NODE_MAX)))
        {
            accept = 1U;
        }
        else if ((id >= COMM_ID_ACK(1U)) && (id <= COMM_ID_ACK(COMM_NODE_MAX)))
        {
            accept = 1U;
        }
        else if (id == COMM_ID_HEARTBEAT)
        {
            accept = 1U;
        }
        else if (id == COMM_ID_NODE_EVENT)
        {
            accept = 1U;
        }
        break;
    }

    if (accept == 0U) return;

    /* 喂狗: 只要主控还在点名/发同步/发控制, 就认为链路活着 */
    if ((id == COMM_ID_SYNC) || (id == COMM_ID_CONTROL) ||
        (id == COMM_ID_CMD(NODE_ID)))
    {
        s_wd_ms = 0U;
    }

    /* 急停直达: 不入队, 锁存并立即停机 (Func_Stop 仅写 u8, 原子安全) */
    if (id == COMM_ID_ESTOP)
    {
        s_estop_latch = 1U;
#if !COMM_MASTER_ONLY
        if (Sguan.Func_Stop != 0) Sguan.Func_Stop();
        User_Brake_Set(1U);          /* 故障节点抱闸: 输出轴机械锁死 */
#endif
        return;
    }

    next = (uint8_t)((s_rxq_head + 1U) & (COMM_RXQ_LEN - 1U));
    if (next == s_rxq_tail)
    {
        s_rxq_drop++;
        return;
    }

    f = &s_rxq[s_rxq_head];
    f->id = id;
    f->dlc = (uint8_t)dlc;
    n = (len > COMM_RXQ_DATA_LEN) ? (uint8_t)COMM_RXQ_DATA_LEN : len;
    for (i = 0U; i < n; i++)
    {
        f->data[i] = data[i];
    }
    s_rxq_head = next;
}

/* 本 HAL 版本的 RX FIFO0 组合回调 (新帧/满/丢失共用) */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef hdr;
    uint8_t buf[64];
    uint8_t len;

    (void)hfdcan;

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U) s_rx_lost++;
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_FULL) != 0U) s_rxfull++;

    while (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &hdr, buf) == HAL_OK)
    {
        if (hdr.IdType != FDCAN_STANDARD_ID) continue;
        len = (hdr.DataLength < 16U) ? s_dlc2len[hdr.DataLength] : 0U;
        Comm_IsrFrame(hdr.Identifier, hdr.DataLength, buf, len);
    }
}

/* ============================== 主循环侧 ================================ */

#if !COMM_MASTER_ONLY
/* 把锁存的目标装进 FOC (本节点专属) */
static void Comm_ApplyPending(void)
{
    if (s_pending_en == 0U)
        return;                       /* 本轴未使能 */

    if ((s_pending_mode & COMM_MODE_POS) != 0U)
    {
        float pos = (float)s_pending_pos * COMM_POS_TO_RAD;
        if (s_pending_off != 0U) Sguan.foc.Target_Pos += pos;   /* 偏移: 叠加在指令目标 */
        else                     Sguan.foc.Target_Pos = pos;    /* 绝对: 直接覆盖 */
    }
    if ((s_pending_mode & COMM_MODE_VEL) != 0U)
    {
        Sguan.foc.Target_Speed = (float)s_pending_vel * COMM_VEL_TO_RADS;
    }
    s_applied = 1U;
    s_ack_done = 0U;                  /* 新一轮装载 -> 允许发一次到位应答 */
}
#endif

/* SYNC: cmd_seq 回显配对成功 且 轴掩码放行 且 无急停锁存 -> 装载生效 */
static void Comm_OnSync(const uint8_t *d, uint8_t len)
{
    uint8_t axis_mask;

    if (len != COMM_LEN_SYNC) return;
    if (s_pending_valid == 0U) return;          /* 无可装载指令 */
    if (d[1] != s_last_cmd_seq) return;         /* 与最近锁存指令不配对 */
    if (s_estop_latch != 0U) return;            /* 急停锁存期间拒绝装载 */

    /* 轴掩码: 主控决定本轮放行哪几轴 (三轴同拍=0x07, 逐轴放行=只置本轴位) */
    axis_mask = COMM_SYNC_AXIS_GET(d[2]);
    if ((axis_mask & (uint8_t)(1U << (NODE_ID - 1U))) == 0U)
        return;                                  /* 本轮不放行本轴, 保留锁存 */

#if !COMM_MASTER_ONLY
    Comm_ApplyPending();
    s_pending_valid = 0U;
#endif
    s_last_sync_seq = d[0];
}

/* CMD_n: 单轴指令帧 (主控点名下发), 只锁存, 等 SYNC 生效 */
#if !COMM_MASTER_ONLY
static void Comm_OnCmd(const uint8_t *d, uint8_t len)
{
    if (len != COMM_LEN_CMD) return;
    if (s_have_cmd != 0U && (int8_t)(d[0] - s_last_cmd_seq) <= 0)
        return;                              /* 环绕判据拒收旧帧 */

    s_have_cmd = 1U;
    s_last_cmd_seq = d[0];
    switch (COMM_CMD_MODE(d[1]))
    {
    case 0U: s_pending_mode = COMM_MODE_POS; s_pending_off = 0U; break;   /* 仅位置 */
    case 1U: s_pending_mode = COMM_MODE_VEL; s_pending_off = 0U; break;   /* 仅速度 */
    case 2U: s_pending_mode = COMM_MODE_POS | COMM_MODE_VEL; s_pending_off = 0U; break;
    case COMM_MODE_POS_OFF:                                              /* 仅位置偏移 */
        s_pending_mode = COMM_MODE_POS; s_pending_off = 1U; break;
    default: s_pending_mode = 0U; s_pending_off = 0U; break;              /* 保留值 */
    }
    s_pending_en  = COMM_CMD_EN(d[1]);
    s_pending_pos = GetI32(&d[2]);
    s_pending_vel = (int16_t)GetU16(&d[6]);
    s_pending_valid = 1U;
    s_applied = 0U;

    /* 装载应答: 告诉主控"这条点名我收到了", 让他敢往下发 SYNC */
    Comm_SendAck(COMM_ACK_LOADED, 0U);
}
#endif /* !COMM_MASTER_ONLY */

/* CONTROL: 掩码过滤 + 序号判旧, 执行启动/停止/复位 */
static void Comm_OnControl(const uint8_t *d, uint8_t len)
{
    if (len != COMM_LEN_CONTROL) return;
    if ((d[2] & (1U << (NODE_ID - 1U))) == 0U) return;   /* 掩码不含本节点 */
    if (s_have_ctrl != 0U && (int8_t)(d[0] - s_last_ctrl_seq) <= 0)
        return;

    s_have_ctrl = 1U;
    s_last_ctrl_seq = d[0];

    switch (d[1])
    {
    case COMM_CTRL_ENABLE:
    case COMM_CTRL_RESET_FAULT:
        s_estop_latch = 0U;
#if !COMM_MASTER_ONLY
        User_Brake_Set(0U);          /* 先松闸再上使能 */
        if (Sguan.Func_Start != 0) Sguan.Func_Start();
#endif
        break;
    case COMM_CTRL_STOP:
#if !COMM_MASTER_ONLY
        if (Sguan.Func_Stop != 0) Sguan.Func_Stop();
        User_Brake_Set(1U);          /* 主动停止也抱闸, 防重力/外力带走 */
#endif
        break;
    default:
        break;
    }
}

static void Comm_Dispatch(const Comm_Frame_t *f)
{
    uint8_t len = (f->dlc < 16U) ? s_dlc2len[f->dlc] : 0U;

    switch (f->id)
    {
    case COMM_ID_SYNC:      Comm_OnSync(f->data, len);      break;
    case COMM_ID_CONTROL:   Comm_OnControl(f->data, len);   break;
    case COMM_ID_NODE_EVENT:
        /* 事件上报: 节点侧无需处理, 主控侧可做告警统计 (此处仅清除标志) */
        break;
    default:
        /* 单轴指令: 只有自己那条 ID 才进来 (ISR 已按 ID 过滤, 这里再确认一次) */
        if (f->id == COMM_ID_CMD(NODE_ID))
        {
#if !COMM_MASTER_ONLY
            Comm_OnCmd(f->data, len);
#endif
            break;
        }
#if COMM_GATEWAY
        if ((f->id >= COMM_ID_STATUS(1U)) && (f->id <= COMM_ID_STATUS(COMM_NODE_MAX))
            && (len == COMM_LEN_STATUS))
        {
            uint8_t idx = (uint8_t)(f->id - COMM_ID_STATUS(1U));
            uint8_t i;

            for (i = 0U; i < (uint8_t)COMM_LEN_STATUS; i++)
                s_gw_data[idx][i] = f->data[i];
            s_gw_seen[idx] = s_tick_ms;
        }
        else if ((f->id >= COMM_ID_ACK(1U)) && (f->id <= COMM_ID_ACK(COMM_NODE_MAX))
                 && (len == COMM_LEN_ACK))
        {
            uint8_t idx = (uint8_t)(f->id - COMM_ID_ACK(1U));

            s_gw_ack_seq[idx] = f->data[0];
            s_gw_ack[idx]     = f->data[1];
            s_gw_err[idx]     = f->data[2];
            s_gw_ack_ms[idx]  = s_tick_ms;
        }
        else if ((f->id == COMM_ID_HEARTBEAT) && (len == COMM_LEN_HEARTBEAT))
        {
            uint8_t n = f->data[0];
            if (n >= 1U && n <= COMM_NODE_MAX)
            {
                s_gw_hb_ms[n - 1U] = s_tick_ms;
            }
        }
#endif
        break;
    }
}

/* 组一帧发送: <=8 字节用经典 CAN(1Mbps), >8 字节用 CAN FD+BRS(数据段2Mbps) */
static void Comm_SendFrame(uint32_t id, const uint8_t *data, uint8_t len)
{
    FDCAN_TxHeaderTypeDef tx;
    HAL_StatusTypeDef st;
    uint32_t primask;

    tx.Identifier = id;
    tx.IdType = FDCAN_STANDARD_ID;
    tx.TxFrameType = FDCAN_DATA_FRAME;
    tx.DataLength = Len2Dlc(len);
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx.MessageMarker = 0U;
    if (len > 8U)
    {
        tx.FDFormat = FDCAN_FD_CAN;
        tx.BitRateSwitch = FDCAN_BRS_ON;
    }
    else
    {
        tx.FDFormat = FDCAN_CLASSIC_CAN;
        tx.BitRateSwitch = FDCAN_BRS_OFF;
    }

    /* HAL_FDCAN_AddMessageToTxFifoQ 非重入 (读PutIndex->写RAM->置TXBAR):
       主循环发帧被 FDCAN ISR 抢占时两方会拿到同一 PutIndex, 交叉写坏
       message RAM。关中断包住整段。 */
    primask = __get_PRIMASK();
    __disable_irq();
    st = HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx, (uint8_t *)data);
    __set_PRIMASK(primask);

    if (st != HAL_OK)
    {
        s_txbusy++;
    }
}

#if !COMM_MASTER_ONLY
/* 到位/装载应答: 3 字节载荷, 经典帧, 走 ACK_n 应答通道 */
void Comm_SendAck(uint8_t code, uint8_t pos_err)
{
    uint8_t data[COMM_LEN_ACK];

    data[0] = s_last_cmd_seq;
    data[1] = code;
    data[2] = pos_err;
    data[3] = 0U;
    Comm_SendFrame(COMM_ID_ACK(NODE_ID), data, (uint8_t)COMM_LEN_ACK);
}

/* 本节点到位的判定: 目标与实际误差进入 COMM_INPOS_RAD 且本轮尚未应答 */
static void Comm_InposCheck(void)
{
    float err;
    float err_deg;
    uint8_t err_u;

    if (s_applied == 0U || s_ack_done != 0U) return;

    err = Sguan.foc.Target_Pos - Sguan.encoder.Real_Pos;
    if (err < 0.0f) err = -err;
    if (err > COMM_INPOS_RAD) return;

    err_deg = err * COMM_RAD_TO_DEG * COMM_VEL_SCALE;   /* 0.1deg 单位 */
    err_u = (err_deg >= 255.0f) ? 255U : (uint8_t)err_deg;

    Comm_SendAck(COMM_ACK_INPOS, err_u);
    s_ack_done = 1U;
}

/* TDMA 状态帧: 本节点时隙内上报位置/速度/状态/同步证据 */
static void Comm_SendStatus(void)
{
    uint8_t data[COMM_LEN_STATUS];
    uint8_t fl = 0U;

    /* TX FIFO 深度仅 3 槽: 满载时状态帧让路, 至少留 1 槽给控制帧 */
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) < 2U) return;

    PutI32(&data[0],
           F2I(g_as5600.cont_angle * COMM_POS_SCALE, -2147483520, 2147483520));
    PutU16(&data[4],
           (uint16_t)(int16_t)F2I(g_as5600.speed_rad * COMM_RAD_TO_DEG * COMM_VEL_SCALE,
                                  -32767, 32767));
    data[6] = Sguan.status;
    if (s_wd_ms >= COMM_WD_HOLD_MS) fl |= COMM_FLAG_WD_DEGRADED;
    if (s_applied != 0U)            fl |= COMM_FLAG_APPLIED;
    if (s_estop_latch != 0U)        fl |= COMM_FLAG_ESTOP;
    data[7] = fl;
    data[8] = s_last_cmd_seq;
    data[9] = s_last_sync_seq;
    data[10] = s_status_seq++;
    data[11] = (uint8_t)(s_busoff_cnt & 0xFFU);   /* bus-off 累计次数 (诊断) */

    Comm_SendFrame(COMM_ID_STATUS(NODE_ID), data, COMM_LEN_STATUS);
}
#endif /* !COMM_MASTER_ONLY */

static void Comm_SendNodeEvent(uint8_t code)
{
    uint8_t data[COMM_LEN_NODE_EVENT];

    data[0] = code;
    data[1] = (uint8_t)NODE_ID;
    data[2] = 0U;
    data[3] = 0U;
    Comm_SendFrame(COMM_ID_NODE_EVENT, data, COMM_LEN_NODE_EVENT);
}

/* ================================ 接口 ================================== */

void Comm_Init(void)
{
    FDCAN_FilterTypeDef filter;

    /* 节点: 0x000~0x1FF (自己的 CMD 在 0x100 区; 他节点 STATUS 进 ISR 后被忽略)
       主控: 0x000~0x2FF (要听 STATUS 0x11x 与 ACK 0x20x) */
    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterIndex = 0;
    filter.FilterType = FDCAN_FILTER_RANGE;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = COMM_FILTER_ID1;
#if COMM_GATEWAY
    filter.FilterID2 = COMM_FILTER_ID2_GW;
#else
    filter.FilterID2 = COMM_FILTER_ID2;
#endif
    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) != HAL_OK)
    {
        Error_Handler();
    }
    /* 必须显式拒绝不匹配帧, 否则 RXGFC 复位值会把它们也放进 FIFO0 */
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                     FDCAN_REJECT, FDCAN_REJECT) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_FDCAN_ActivateNotification(&hfdcan1,
            FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_FULL |
            FDCAN_IT_RX_FIFO0_MESSAGE_LOST | FDCAN_IT_BUS_OFF, 0U) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
    {
        Error_Handler();
    }
}

/* CAN 错误状态回调: bus-off 时只做标记, 真正的重启放主循环 (ISR 里不重配外设) */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    (void)hfdcan;
    if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != 0U)
    {
        s_busoff_flag = 1U;
        s_busoff_ms   = HAL_GetTick();
        s_busoff_cnt++;
    }
}

uint32_t Comm_GetBusOffCount(void)
{
    return s_busoff_cnt;
}

/* TIM17 1kHz ISR 上下文 */
void Comm_OnTick(void)
{
    s_tick_ms++;
    if (s_wd_ms < 0xFFFFFFFFUL) s_wd_ms++;
}

/* 主循环上下文 */
void Comm_Poll(void)
{
#if !COMM_MASTER_ONLY
    uint32_t tick;
#endif
    uint32_t wd;

    /* 0. bus-off 自动恢复: 延时 COMM_BUSOFF_RESTART_MS 后整段重启 FDCAN
       (Stop -> 重配滤波/通知 -> Start; 硬件不会自己退出 bus-off) */
    if (s_busoff_flag != 0U &&
        (uint32_t)(HAL_GetTick() - s_busoff_ms) >= COMM_BUSOFF_RESTART_MS)
    {
        s_busoff_flag = 0U;
        (void)HAL_FDCAN_Stop(&hfdcan1);
        Comm_Init();
    }

    /* 1. 解析接收队列 (g_as5600 / Sguan 的读写都在主循环上下文, 无撕裂) */
    while (s_rxq_tail != s_rxq_head)
    {
        Comm_Frame_t f = s_rxq[s_rxq_tail];
        s_rxq_tail = (uint8_t)((s_rxq_tail + 1U) & (COMM_RXQ_LEN - 1U));
        Comm_Dispatch(&f);
    }

    /* 2. 主控看门狗: 超时先降级提示, 再执行一次性自动停 */
    wd = s_wd_ms;
    if (wd >= COMM_WD_HOLD_MS)
    {
#if COMM_WD_AUTOSTOP_ENABLE && !COMM_MASTER_ONLY
        /* status < IDLE = START 初始化的 5.2s 阻塞期, 主循环无人喂狗属正常,
           不允许看门狗打断初始化 */
        if (wd >= COMM_WD_STOP_MS && s_autostop_done == 0U
            && Sguan.status >= MOTOR_STATUS_IDLE)
        {
            if (Sguan.Func_Stop != 0) Sguan.Func_Stop();
            User_Brake_Set(1U);      /* 主控断流: 抱闸锁死, 不等人工干预 */
            s_autostop_done = 1U;
        }
#endif
    }
    else
    {
        s_autostop_done = 0U;
    }

    /* 3. 急停事件上报 (仅主站 EVENT ID, 他节点收到后忽略) */
    if (s_estop_latch == 0U)
    {
        s_evt_sent = 0U;
    }
    else if (s_evt_sent == 0U)
    {
        Comm_SendNodeEvent(COMM_EVT_ESTOP);
        s_evt_sent = 1U;
    }

#if !COMM_MASTER_ONLY
    /* 4. 到位应答判定 (1kHz 节拍, 与 TIM17 的 tick 变化对齐) */
    if (s_tick_ms != s_last_status_tick)
    {
        Comm_InposCheck();
    }

    /* 4.5 心跳: 每 COMM_HB_PERIOD_MS 一发, 让主控知道我还在线
       (主循环若被 START 标定阻塞, 上电宽限期会盖住这段空窗) */
    if ((s_tick_ms % COMM_HB_PERIOD_MS) == 0U && s_tick_ms != s_hb_tick)
    {
        uint8_t hb[COMM_LEN_HEARTBEAT];
        s_hb_tick = s_tick_ms;
        hb[0] = (uint8_t)NODE_ID;
        hb[1] = Sguan.status;
        Comm_SendFrame(COMM_ID_HEARTBEAT, hb, (uint8_t)COMM_LEN_HEARTBEAT);
    }

    /* 5. TDMA 状态时隙: 本节点 tick%3 == NODE_ID-1 时发送, 三节点结构性互斥 */
    tick = s_tick_ms;
    if (tick != s_last_status_tick && (tick % 3U) == ((uint32_t)NODE_ID - 1U))
    {
        s_last_status_tick = tick;
        Comm_SendStatus();
    }
#endif
}

/* ============================ 主控专用接口 ============================== */
#if COMM_GATEWAY

/* 点名下发单轴指令: 8 字节经典帧, 走 0x101~0x103 */
void Comm_SendMasterCmd(uint8_t node, uint8_t cmd_seq, uint8_t mode_en,
                        int32_t pos_mdeg, int16_t vel_ddeg)
{
    uint8_t buf[COMM_LEN_CMD];

    if (node < 1U || node > COMM_NODE_MAX) return;

    buf[0] = cmd_seq;
    buf[1] = mode_en;
    PutI32(&buf[2], pos_mdeg);
    PutU16(&buf[6], (uint16_t)vel_ddeg);
    Comm_SendFrame(COMM_ID_CMD(node), buf, (uint8_t)COMM_LEN_CMD);
}

/* 同步/放行帧: 轴掩码决定本轮放行哪几轴 */
void Comm_SendMasterSync(uint8_t sync_seq, uint8_t cmd_seq_echo, uint8_t axis_mask)
{
    uint8_t buf[COMM_LEN_SYNC];

    buf[0] = sync_seq;
    buf[1] = cmd_seq_echo;
    buf[2] = (uint8_t)(axis_mask & COMM_SYNC_ALL_AXES);
    buf[3] = 0U;
    Comm_SendFrame(COMM_ID_SYNC, buf, (uint8_t)COMM_LEN_SYNC);
}

void Comm_SendMasterControl(uint8_t seq, uint8_t cmd, uint8_t node_mask)
{
    uint8_t buf[COMM_LEN_CONTROL];

    buf[0] = seq;
    buf[1] = cmd;
    buf[2] = node_mask;
    buf[3] = 0U;
    Comm_SendFrame(COMM_ID_CONTROL, buf, (uint8_t)COMM_LEN_CONTROL);
}

void Comm_SendMasterEstop(uint8_t code, uint8_t seq)
{
    uint8_t buf[COMM_LEN_ESTOP];

    buf[0] = code;
    buf[1] = seq;
    Comm_SendFrame(COMM_ID_ESTOP, buf, (uint8_t)COMM_LEN_ESTOP);
}

/* UART 指令帧到达 = 主站活动, 主控板的喂狗源 */
void Comm_FeedWd(void)
{
    s_wd_ms = 0U;
}

/* 主循环安全版急停 (CAN 收到的急停走 ISR 路径, 语义相同) */
void Comm_TriggerEstop(void)
{
    s_estop_latch = 1U;
#if !COMM_MASTER_ONLY
    if (Sguan.Func_Stop != 0) Sguan.Func_Stop();
#endif
}

/* 读状态镜像; 返回 1=新鲜 */
uint8_t Comm_GwGetStatus(uint8_t node, uint8_t out[COMM_LEN_STATUS])
{
    uint8_t idx;
    uint8_t i;

    if (node < 1U || node > COMM_NODE_MAX) return 0U;
    idx = (uint8_t)(node - 1U);
    for (i = 0U; i < (uint8_t)COMM_LEN_STATUS; i++)
        out[i] = s_gw_data[idx][i];
    return ((s_tick_ms - s_gw_seen[idx]) <= COMM_STATUS_FRESH_MS) ? 1U : 0U;
}

/* 心跳在线判定 (主控): 上电宽限期内一律认为在线, 避免节点标定期间被误判 */
uint8_t Comm_GwIsOnline(uint8_t node)
{
    uint8_t idx;

    if (node < 1U || node > COMM_NODE_MAX) return 0U;
    if (s_tick_ms < COMM_HB_STARTUP_MS) return 1U;

    idx = (uint8_t)(node - 1U);
    if (s_gw_hb_ms[idx] == 0U) return 0U;
    return ((s_tick_ms - s_gw_hb_ms[idx]) <= COMM_HB_TIMEOUT_MS) ? 1U : 0U;
}

/* 读到位应答; 返回 1=有新鲜应答 (cmd_seq 与本轮点名匹配) */
uint8_t Comm_GwGetAck(uint8_t node, uint8_t *ack_code, uint8_t *pos_err)
{
    uint8_t idx;

    if (node < 1U || node > COMM_NODE_MAX) return 0U;
    idx = (uint8_t)(node - 1U);
    if ((s_tick_ms - s_gw_ack_ms[idx]) > COMM_ACK_FRESH_MS) return 0U;

    *ack_code = s_gw_ack[idx];
    *pos_err  = s_gw_err[idx];
    return 1U;
}

#endif /* COMM_GATEWAY */
