#ifndef __APP_COMM_H
#define __APP_COMM_H

#include <stdint.h>

/* ============================================================================
 * 四板架构: 主控板(独立) -UART-> 树莓派 , 主控板 -CAN-> 节点1/2/3
 *
 * 物理层: CAN FD + BRS, 仲裁段 1 Mbps / 数据段 2 Mbps (见 fdcan.c 位时序)
 *         控制类帧 <=8 字节, 按经典 CAN 帧发 (只有 1 Mbps 仲裁速率)
 *         状态帧 12 字节, 按 CAN FD 帧发 (数据段 2 Mbps)
 * 帧格式: 11 位标准 ID, ID 数值越小仲裁优先级越高; 一条总线并联四个板
 *
 * 拓扑语义 (主控点名, 星形并联):
 *   主控板  = 只做网关, 不驱动电机: 收树莓派 UART -> 按轴点名下发 -> 汇总上行
 *   节点1/2/3 = 纯执行器: 各自只认 COMM_ID_CMD(NODE_ID) 单轴指令帧
 *
 * 逐轴点名 + 到位应答 (简历口径):
 *   主控按 0x101/0x102/0x103 分别下发三条单轴指令 (各自带 cmd_seq),
 *   节点收下只锁存不执行; 随后主控发一条 SYNC, SYNC[2] 的轴掩码决定
 *   本轮放行哪几轴 —— 三轴同拍放行(联动插补) 或 逐轴放行(削峰) 都在主控一侧决定。
 *   节点到位后回 ACK_n 0x201~0x203, 主控收齐确认后才放行下一轮视觉指令。
 *
 * 削弱多轴定位耦合干扰的四层机制:
 *   1. 优先级分离: 全部控制帧 ID < 状态帧 ID, 状态风暴永远阻塞不了指令;
 *   2. TDMA 状态时隙: 三节点按各自 tick%3 分占 1ms/3 的固定时隙;
 *   3. SYNC 同拍装载: 目标先点名锁存, 由同一条 SYNC 统一生效, 三轴更新时刻
 *      = 同一总线事件 (联动插补的时序前提);
 *   4. 逐节点独立看门狗: 主控断流 -> 各自停机, 单节点故障不拖累其他节点。
 *
 * 线上字节序: 小端 (LE), 所有多字节字段显式 pack/unpack
 * ==========================================================================*/

/* ---------------------------------------------------------------------------
 * 节点配置: 每块板烧录前修改
 *   主控板 : COMM_GATEWAY=1, COMM_MASTER_ONLY=1   (不接电机, NODE_ID 无意义)
 *   节点1  : NODE_ID=1, COMM_GATEWAY=0
 *   节点2  : NODE_ID=2, COMM_GATEWAY=0
 *   节点3  : NODE_ID=3, COMM_GATEWAY=0
 * -------------------------------------------------------------------------*/
#ifndef NODE_ID
#define NODE_ID 2
#endif
#if (NODE_ID < 1) || (NODE_ID > 3)
#error "NODE_ID must be 1, 2 or 3"
#endif

#ifndef COMM_GATEWAY
#define COMM_GATEWAY 0
#endif

/* 主控板没有电机: 协议层里所有 Sguan / 编码器 / 状态机相关代码用本宏裁掉 */
#ifndef COMM_MASTER_ONLY
#define COMM_MASTER_ONLY 0
#endif

#if COMM_MASTER_ONLY && !COMM_GATEWAY
#error "COMM_MASTER_ONLY requires COMM_GATEWAY=1"
#endif

/* ---------------------------------------------------------------------------
 * CAN ID 表 (11 位标准帧)
 *
 *   ID        名称          方向         DLC   帧格式  用途
 *   0x001     SYNC         主->全部       4    经典    同步/放行帧(最高优先级)
 *   0x002     ESTOP        主->全部       2    经典    急停广播(全网无条件生效)
 *   0x010     CONTROL      主->掩码节点   4    经典    使能/停止/故障复位
 *   0x101     CMD_1        主->节点1      8    经典    轴1 单轴指令(点名)
 *   0x102     CMD_2        主->节点2      8    经典    轴2 单轴指令(点名)
 *   0x103     CMD_3        主->节点3      8    经典    轴3 单轴指令(点名)
 *   0x020     NODE_EVENT   节点->总线     4    经典    节点事件上报
 *   0x111     STATUS_1     节点1->总线   12    FD      周期状态(TDMA 时隙0)
 *   0x112     STATUS_2     节点2->总线   12    FD      周期状态(TDMA 时隙1)
 *   0x113     STATUS_3     节点3->总线   12    FD      周期状态(TDMA 时隙2)
 *   0x201     ACK_1        节点1->主控    4    经典    到位/装载应答
 *   0x202     ACK_2        节点2->主控    4    经典    到位/装载应答
 *   0x203     ACK_3        节点3->主控    4    经典    到位/装载应答
 *
 * 硬件滤波窗口:
 *   节点 : 0x000~0x1FF (要收自己的 CMD 在 0x100 区, 他节点 STATUS 进 ISR 后被忽略)
 *   主控 : 0x000~0x2FF (要听 STATUS 0x11x 与 ACK 0x20x)
 * -------------------------------------------------------------------------*/
#define COMM_NODE_MAX         3U      /* 驱动节点总数: 1..3 (主控板不在其中) */

#define COMM_ID_SYNC          0x001U
#define COMM_ID_ESTOP         0x002U
#define COMM_ID_CONTROL       0x010U
#define COMM_ID_NODE_EVENT    0x020U
#define COMM_ID_HEARTBEAT     0x030U   /* 节点->主控 心跳, 2B: [0]节点号 [1]状态码 */
#define COMM_ID_CMD_BASE      0x100U
#define COMM_ID_STATUS_BASE   0x110U
#define COMM_ID_ACK_BASE      0x200U

#define COMM_ID_CMD(n)        (COMM_ID_CMD_BASE    + (uint16_t)(n))
#define COMM_ID_STATUS(n)     (COMM_ID_STATUS_BASE + (uint16_t)(n))
#define COMM_ID_ACK(n)        (COMM_ID_ACK_BASE    + (uint16_t)(n))

/* 硬件滤波窗口 */
#define COMM_FILTER_ID1       0x000U
#define COMM_FILTER_ID2       0x1FFU    /* 节点 */
#define COMM_FILTER_ID2_GW    0x2FFU    /* 主控 */

/* ---------------------------------------------------------------------------
 * DLC (字节数) — 注意 CAN FD 跳过 10/14/18 字节档位
 * 帧格式规则: <=8 字节用经典 CAN 帧(1Mbps), >8 字节用 CAN FD+BRS(数据段2Mbps)
 * -------------------------------------------------------------------------*/
#define COMM_LEN_SYNC         4U
#define COMM_LEN_ESTOP        2U
#define COMM_LEN_CONTROL      4U
#define COMM_LEN_CMD          8U
#define COMM_LEN_NODE_EVENT   4U
#define COMM_LEN_STATUS       12U
#define COMM_LEN_ACK          4U
#define COMM_LEN_HEARTBEAT    2U

/* ---------------------------------------------------------------------------
 * 线上定标 (协议统一用角度制)
 *   pos: int32, 单位 0.001 deg,  量程 +/-2147483.647 deg (多圈足够)
 *   vel: int16, 单位 0.1 deg/s,  量程 +/-3276.7 deg/s
 * SguanFOC 库内部为弧度制 (Value_Rad_Loop), 装载/回传时按下面宏换算。
 * -------------------------------------------------------------------------*/
#define COMM_POS_SCALE        1000.0f
#define COMM_VEL_SCALE        10.0f
#define COMM_DEG_TO_RAD       0.017453292519943295f   /* pi/180    */
#define COMM_RAD_TO_DEG       57.295779513082321f     /* 180/pi    */
#define COMM_POS_TO_RAD       (COMM_DEG_TO_RAD / COMM_POS_SCALE)
#define COMM_VEL_TO_RADS      (COMM_DEG_TO_RAD / COMM_VEL_SCALE)

/* 到位判定阈值 (弧度): 0.3 deg, 到位应答 ACK 用它 */
#define COMM_INPOS_RAD        0.005236f

/* ---------------------------------------------------------------------------
 * 载荷布局 (显式小端, 禁止 struct 强转)
 *
 * CMD_n (8B) 三条独立, 主控按轴点名下发:
 *   [0]     cmd_seq      指令序号, 环绕判据拒旧 (三轴同拍用同一序号)
 *   [1]     bits0-2: mode 0=仅位置 1=仅速度 2=位置+速度 3=仅位置偏移
 *             mode=3 时 pos 字段为相对增量, 装载执行 Target_Pos += offset
 *             (叠加在 FOC 指令目标上, 不是编码器实测值; 非幂等)
 *           bit3   : 本轴使能 (0 = 只更新序号不装载, 便于安全停轴)
 *           bits4-7: 保留 = 0
 *   [2..5]  pos int32 (0.001deg)
 *   [6..7]  vel int16 (0.1deg/s)
 *
 * SYNC (4B):
 *   [0]     sync_seq      同步序号
 *   [1]     cmd_seq 回显  必须等于本节点已锁存 CMD 的 cmd_seq 才装载
 *   [2]     axis_mask     bit(n-1)=1 -> 本轮放行轴 n
 *                         =0x07 三轴同拍(联动插补) / =0x01 只放行轴1(逐轴放行)
 *   [3]     保留=0
 *
 * ACK_n (4B):
 *   [0]     cmd_seq 回显
 *   [1]     ack_code      1=已装载 2=已到位 3=拒绝(急停/未使能)
 *   [2]     pos_err       与目标的位置误差, 单位 0.1deg (饱和 255 = >=25.5deg)
 *   [3]     保留=0
 *
 * STATUS_n (12B):
 *   [0..3]  pos int32 (0.001deg)
 *   [4..5]  vel int16 (0.1deg/s)
 *   [6]     Sguan.status 电机状态机原码 (见 Sguan_MotorStatus.h)
 *   [7]     comm_flags   见下
 *   [8]     last_cmd_seq 最近锁存的指令序号
 *   [9]     last_sync_seq 最近生效的同步序号 (三帧相同 = 三轴同拍证据)
 *   [10]    状态帧序号 (本节点自增)
 *   [11]    保留=0
 *
 * ESTOP (2B): 全网无条件生效
 *   [0]     code  (1=常规急停)
 *   [1]     seq
 *
 * CONTROL (4B):
 *   [0]     seq           控制序号, 环绕判据拒旧
 *   [1]     cmd           COMM_CTRL_xxx
 *   [2]     node_mask     bit0=节点1, bit1=节点2, bit2=节点3
 *   [3]     保留=0
 *
 * NODE_EVENT (4B):
 *   [0]     code  (1=ESTOP 锁存)
 *   [1]     node_id
 *   [2..3]  保留=0
 * -------------------------------------------------------------------------*/

/* comm_flags (STATUS[7]) */
#define COMM_FLAG_WD_DEGRADED  0x01U  /* b0: 主控看门狗超时, 目标保持 */
#define COMM_FLAG_APPLIED      0x02U  /* b1: 最近一条 CMD 已经 SYNC 装载生效 */
#define COMM_FLAG_ESTOP        0x04U  /* b2: 急停锁存 (CONTROL 复位前拒绝装载) */

/* ACK 应答码 (ACK[1]) */
#define COMM_ACK_LOADED        1U     /* 已锁存, 等 SYNC */
#define COMM_ACK_INPOS         2U     /* 已装载且到位 */
#define COMM_ACK_REJECT        3U     /* 拒绝: 急停锁存 / 轴未使能 */

/* CONTROL 命令码 (CONTROL[1]) */
#define COMM_CTRL_ENABLE       1U     /* 启动 -> Func_Start(), 并解除急停锁存 */
#define COMM_CTRL_STOP         2U     /* 停止 -> Func_Stop() */
#define COMM_CTRL_RESET_FAULT  3U     /* 故障复位 -> Func_Stop() 并解除急停锁存 */

/* CMD mode 字段 (CMD[1] bits0-2): 线上为枚举, 解析时转换为内部装载掩码 */
#define COMM_MODE_POS          0x01U   /* 内部掩码: 位置有效 */
#define COMM_MODE_VEL          0x02U   /* 内部掩码: 速度有效 */
#define COMM_MODE_POS_OFF      3U      /* 线上枚举: 仅位置偏移 (Target += pos) */
#define COMM_CMD_MODE(v)       ((uint8_t)((v) & 0x07U))
#define COMM_CMD_EN(v)         ((uint8_t)(((v) >> 3) & 0x01U))
/* SYNC 轴掩码 */
#define COMM_SYNC_AXIS_GET(v)  ((uint8_t)((v) & 0x07U))
#define COMM_SYNC_ALL_AXES     0x07U

/* NODE_EVENT 事件码 (EVENT[0]) */
#define COMM_EVT_ESTOP         1U

/* ---------------------------------------------------------------------------
 * 主控看门狗 (节点侧): 被"本节点自己的 CMD 帧"与 SYNC/CONTROL 喂狗
 *   超过 HOLD  : 状态帧 b0 置位, 目标保持(不丢)
 *   超过 STOP  : 主循环执行一次 Func_Stop() (可用宏关闭)
 * -------------------------------------------------------------------------*/
/* 心跳: 节点每 50ms 一发, 主控 150ms 收不到判该节点离线.
   上电宽限期要盖住节点 START 标定 ~4~5s 的主循环阻塞, 否则一上电就被判离线 */
#define COMM_HB_PERIOD_MS      50U
#define COMM_HB_TIMEOUT_MS     150U
#define COMM_HB_STARTUP_MS     6000U

/* CAN bus-off 自动恢复: 检测到 bus-off 后延时重启 (硬件 128x11 隐性位不会自愈) */
#define COMM_BUSOFF_RESTART_MS 100U

#define COMM_WD_HOLD_MS        100U
#define COMM_WD_AUTOSTOP_ENABLE 1
#define COMM_WD_STOP_MS        500U

/* ---------------------------------------------------------------------------
 * 公开接口
 * -------------------------------------------------------------------------*/
void Comm_Init(void);    /* main 上下文: 滤波/通知/启动 FDCAN1, 必须在 MX_FDCAN1_Init 之后 */
void Comm_OnTick(void);  /* TIM17 1kHz ISR 上下文: 看门狗计时 */
void Comm_Poll(void);    /* 主循环: TDMA 状态发送 + 队列解析 + SYNC 装载 + 看门狗动作 */

#if COMM_GATEWAY
/* 主控专用 (节点不编译) */
void Comm_SendMasterCmd(uint8_t node, uint8_t cmd_seq, uint8_t mode_en,
                        int32_t pos_mdeg, int16_t vel_ddeg);
void Comm_SendMasterSync(uint8_t sync_seq, uint8_t cmd_seq_echo, uint8_t axis_mask);
void Comm_SendMasterControl(uint8_t seq, uint8_t cmd, uint8_t node_mask);
void Comm_SendMasterEstop(uint8_t code, uint8_t seq);
void Comm_FeedWd(void);                              /* UART 指令到达时喂狗 */
void Comm_TriggerEstop(void);                        /* 主循环安全版急停 */
/* 读取状态镜像: 返回 1 表示新鲜 (<=COMM_STATUS_FRESH_MS), out 拷贝 12B */
uint8_t Comm_GwGetStatus(uint8_t node /*1..3*/, uint8_t out[COMM_LEN_STATUS]);
/* 读取到位应答: 返回 1 表示有新鲜应答, 内容为 ack_code / pos_err */
uint8_t Comm_GwGetAck(uint8_t node /*1..3*/, uint8_t *ack_code, uint8_t *pos_err);
/* 心跳在线判定: 1=在线 (COMM_HB_TIMEOUT_MS 内收到过心跳) */
uint8_t Comm_GwIsOnline(uint8_t node /*1..3*/);
/* 读本节点 bus-off 累计次数 (诊断, 同时写进 STATUS[11]) */
uint32_t Comm_GetBusOffCount(void);
#define COMM_STATUS_FRESH_MS   30U
#define COMM_ACK_FRESH_MS      500U
#endif

#endif /* __APP_COMM_H */
