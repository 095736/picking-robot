#ifndef __USERDATA_FUNCTION_H
#define __USERDATA_FUNCTION_H
#include <stdint.h>
#include <usart.h>
#include "tim.h"
#include "adc.h"
#include "bsp_as5600.h"
/* 电机控制User用户设置·功能接口 */

/* 编码器外推基准 (test.c 定义, AS5600_Task 每次采样后发布) */
extern AS5600_Data_t        g_as5600;
extern volatile float Enc_Base_Rad;   /* 0~2π 基准角 (rad) */
extern volatile uint8_t Enc_Seq;      /* 发布序号, 每次自增 */
/* 用户自己的CODE BEGIN Includes */

// User profile is like:
// #include "main.h"
// #include "SguanFOC.h"
// extern TIM_HandleTypeDef htim1;
// extern TIM_HandleTypeDef htim2;
// extern TIM_HandleTypeDef htim3;
// extern UART_HandleTypeDef huart1;
// extern volatile uint32_t ADC_InjectedValues[4];

/* 用户自己的CODE END Includes */

/**
 * @description: 1.电机上电即初始化的函数接口
 * @reminder: (此方函数->填入一些最先初始化的代码)
 * @reminder: (比如定时器中断开启、串口接收开启)
 * @return {*}
 */
static inline void User_Initial_Init(void){
    /* Your code for Initializing immediately upon powering on here */

    // User profile is like:
    // // 初始化定时器中断
    // HAL_TIM_Base_Start_IT(&htim1);
    // HAL_TIM_Base_Start_IT(&htim2);
    // // 启用串口DMA接收
    // HAL_UARTEx_ReceiveToIdle_DMA(&huart1, Sguan_PrintfBuff, sizeof(Sguan_PrintfBuff));
    // __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
}

/**
 * @description: 2.有启动信号后才初始化的函数
 * @reminder: (此方函数->填入电机启动后才初始化的代码)
 * @reminder: (比如使能栅极驱动、开启PWM输出)
 * @return {*}
 */
static inline void User_StartMotor_Init(void){
    /* Your code for initing TIM and gate driver and encoder and ADC here */

    // User profile is like:
    // // 开启SD使能栅极驱动器
    // HAL_GPIO_WritePin(SD1_GPIO_Port,SD1_Pin,GPIO_PIN_SET);
    // HAL_GPIO_WritePin(SD2_GPIO_Port,SD2_Pin,GPIO_PIN_SET);
    // HAL_GPIO_WritePin(SD3_GPIO_Port,SD3_Pin,GPIO_PIN_SET);
    // // 开启PWM输出
    // HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
    // HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_2);
    // HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_3);
    // HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
    // // 设置TIM3计数器初始值
    // __HAL_TIM_SET_COUNTER(&htim3, 0);
}

/**
 * @description: 3.用户系统的Delay函数对接
 * @reminder: (此方函数->填入你自己单片机的延时函数)
 * @reminder: (用于某些初始化场景的时机等待)
 * @param {unsigned int} ms
 * @return {*}
 */
static inline void User_Delay(uint32_t ms){
    /* START初始化序列的强拖/释放延时依赖它, 必须真实延时 */
    HAL_Delay(ms);
}

/**
 * @description: 4.用户读取的ADC原始数据传入函数
 * @reminder: (此方函数->填入你电机采样的ADC原始数据)
 * @reminder: (比如12位数据就是0-4095)
 * @param {int32_t} Current_CH
 * @return {*}
 */
/* 相电流采样通道 (按实际引脚修改! 当前 CubeMX 只验证过 CH3 单通道,
   双通道 Clarke 需要第二路采样电阻 —— 确认后改这里) */
#define USER_ADC_CH0      ADC_CHANNEL_3    /* PA6  / ADC2_IN3  -> I_a */
#define USER_ADC_CH1      ADC_CHANNEL_13   /* PA5  / ADC2_IN13 -> I_b */
/* (两路采样硬件, 第三相由 I_c = -(I_a+I_b) 重构) */

/* ---- INA240A 两路增益一致性 -------------------------------------------------
 * 名义上两片 INA240 增益相同, 实际 ±0.2~1% 器件误差 + 采样电阻公差会留下
 * 静态增益差, 表现为 dq 电流里的二次谐波和零速转矩脉动。
 * 标定方法(一次性, 写死到宏):
 *   1. 堵转/锁轴, 用外部直流源给同一相注入 2~3 个已知电流点并记录钳表读数;
 *   2. 与 STATUS 回传的电流(或调试变量)比对, 算比值 k = I_钳表 / I_采样;
 *   3. 把两路 k 分别填进下面两个宏。
 * 1.0000f = 名义增益 (不改)。--------------------------------------------------- */
#ifndef USER_CUR_GAIN0
#define USER_CUR_GAIN0    1.0000f
#endif
#ifndef USER_CUR_GAIN1
#define USER_CUR_GAIN1    1.0000f
#endif

/* ---- 低速零电流区的在线零偏跟踪 --------------------------------------------
 * 原理: 电机静止/极低速且两相电流都接近 0 时, ADC 码值就等于零偏,
 *       用一阶低通把 Current_offset 慢慢拉向实测零电流码值 (不是拉向电流 0)。
 * 一旦有真实电流或转速升高, 立刻冻结, 所以不会把工作电流吃掉。
 * 时间常数 ≈ 1/K / 20kHz, 默认 2048 拍 ≈ 100ms。------------------------------ */
#ifndef USER_OFFSET_TRACK_ENABLE
#define USER_OFFSET_TRACK_ENABLE   1
#endif
#ifndef USER_OFFSET_TRACK_K
#define USER_OFFSET_TRACK_K        0.00048828125f   /* 1/2048 */
#endif
#ifndef USER_OFFSET_TRACK_IMAX
#define USER_OFFSET_TRACK_IMAX     0.25f            /* A: 两相都小于它才认为零电流 */
#endif
#ifndef USER_OFFSET_TRACK_WMAX
#define USER_OFFSET_TRACK_WMAX     5.0f             /* rad/s: 电角速度低于它才跟踪 */
#endif

static inline int32_t User_ReadADC_Raw(int32_t Current_CH){
    /* 注入组方案: TIM2 TRGO(更新事件 = 计数器归零 = 三下桥同时导通的零矢量中段)
       硬件触发 ADC2 双 rank 背靠背转换, 采样时刻由 PWM 硬件锁定, 不受 ISR 抖动影响。
       读到的是"上一拍已完成"的转换结果 (一拍延迟) —— 电流环需要的正是这个:
       用上一拍谷底采到的电流算这一拍的电压。 */
    if (Current_CH == 0)
        return (int32_t)(hadc2.Instance->JDR1 & 0x0FFFUL);
    return (int32_t)(hadc2.Instance->JDR2 & 0x0FFFUL);
}

/**
 * @description: 5.用户的高精度编码器函数接口
 * @reminder: (此方函数->填入你自己的编码器原始数据函数)
 * @reminder: (原始数据是略微处理后，输出0-2pi的数值)
 * @reminder: (如果你使用的霍尔模式或者无感，就无需填写)
 * @return {*}
 */
static inline float User_Encoder_ReadRad(void){
    /* I2C 读一次~100us进不了20kHz中断: 主循环 AS5600_Task 发布基准,
       这里用上次速度做逐拍线性外推, 库内 PLL 再平滑。
       静止时 speed=0 即纯读数; 初始化期间主循环上下文也调用, 同样无害。 */
    static float    base    = 0.0f;
    static uint32_t base_n  = 0;
    static uint8_t  last_seq = 0xFF;
    static uint32_t n = 0;
    float rad;

    n++;
    if (Enc_Seq != last_seq)
    {
        last_seq = Enc_Seq;
        base     = Enc_Base_Rad;
        base_n   = n;
    }
    rad = base + g_as5600.speed_rad * (float)(n - base_n) * 5.0e-5f;  /* 5e-5 = 1/20kHz */
    while (rad >= 6.28318530718f) rad -= 6.28318530718f;
    while (rad < 0.0f)            rad += 6.28318530718f;
    return rad;
}

/**
 * @description: 6.用户的三霍尔编码器接口
 * @reminder: (此方函数->填入你自己的霍尔信号读取函数)
 * @reminder: (数据是三个电平的高低)
 * @reminder: (如果你使用的高精度编码器或者无感，就无需填写)
 * @param {uint8_t} CH
 * @return {*}
 */
static inline uint8_t User_Encoder_ReadHall(uint8_t CH){
    uint8_t Signal = 0;
    /* Your code for encoder UVW Signal if you use Hall SensorFOC */
    switch (CH){
    case 0:
        /* Your code for Hall CH0 raw */
        // like：Signal = HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_0);
        break;
    case 1:
        /* Your code for Hall CH1 raw */
        // like：Signal = HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_1);
        break;
    case 2:
        /* Your code for Hall CH2 raw */
        // like：Signal = HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_2);
        break;
    
    default:
        break;
    }
    return Signal;
}

/**
 * @description: 7.用户的PWM驱动接口函数
 * @reminder: (此方函数->填写你自己的驱动器PWM占空比)
 * @return {*}
 */
static inline void User_PwmDuty_Set(uint32_t Duty_u,
                                uint32_t Duty_v,
                                uint32_t Duty_w){
    /* Duty 已含 PWM_Dir/Motor_Dir 极性与 Motor.Duty 归一化 (0~ARR=8499) */
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, Duty_u);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, Duty_v);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, Duty_w);
}


/**
 * @description: 10.用户的抱闸接口 (故障/急停时机械锁死输出轴)
 * @reminder: 板上现有 3 个 GPIO 输出: PA7 / PB6 / PB12, 按原理图把抱闸那一路填进来:
 *              #define USER_BRAKE_ENABLE 1
 *              #define USER_BRAKE_PORT   GPIOB
 *              #define USER_BRAKE_PIN    GPIO_PIN_12
 *              #define USER_BRAKE_ON     1        // 抱闸有效电平
 *            未填 (默认) = 不驱动任何引脚, 停机只靠 Func_Stop() 的电气制动。
 */
#ifndef USER_BRAKE_ENABLE
#define USER_BRAKE_ENABLE   0
#endif
#ifndef USER_BRAKE_PORT
#define USER_BRAKE_PORT     GPIOA
#endif
#ifndef USER_BRAKE_PIN
#define USER_BRAKE_PIN      GPIO_PIN_7
#endif
#ifndef USER_BRAKE_ON
#define USER_BRAKE_ON       1U
#endif

static inline void User_Brake_Set(uint8_t on){
#if USER_BRAKE_ENABLE
    GPIO_PinState lv = ((on != 0U) ? (uint8_t)USER_BRAKE_ON : (uint8_t)!USER_BRAKE_ON)
                       ? GPIO_PIN_SET : GPIO_PIN_RESET;
    HAL_GPIO_WritePin(USER_BRAKE_PORT, USER_BRAKE_PIN, lv);
#else
    (void)on;
#endif
}

/**
 * @description: 8.用户的驱动器母线电压读取接口
 * @reminder: (此方函数->填写驱动器母线电压滤波后的数值)
 * @return {*}
 */
static inline float User_VBUS_DataGet(void){
    // float VBUS_num = 0.0f;
    /* Your code for motor VBUS_Voltage Data return if you use it */
    
    // 如果不使用电压功能，返回0xFF800000（正常数值不会是负无穷）
    return 0xFF800000;
}

/**
 * @description: 9.用户的驱动器温度读取接口
 * @reminder: (此方函数->填写驱动器温度滤波后的数值)
 * @return {*}
 */
static inline float User_Temperature_DataGet(void){
    // float Temp_num = 0.0f;
    /* Your code for motor Temperature Data return if you use it */
    
    // 如果不使用温度功能，返回0xFF800000（正常数值不会是负无穷）
    return 0xFF800000;
}

/**
 * @description: 10.用户的通信接口设计
 * @reminder: (此方函数->填写串口或者CAN的对应接口函数)
 * @param {unsigned char} *ch
 * @param {unsigned short int} size
 * @return {*}
 */
static inline void User_CorrespondSet(uint8_t *ch, uint16_t size){
    /* Your code for UART or CAN Signal Transmit Driver */

    // User profile is like:
     HAL_UART_Transmit(&huart1, ch, size, 0xFFFF);
	
	

}


#endif // USERDATA_FUNCTION_H
