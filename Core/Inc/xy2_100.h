/*
 * 文件名: xy2_100.h
 * 功能: XY2-100振镜控制协议驱动接口（仅发送功能）
 * 作者: mkx
 * 日期: 2026-03-11
 * 说明: 从laserMotorController/xy2_comm模块移植，剥离反馈读取和测试功能
 */

#ifndef XY2_100_H
#define XY2_100_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

/* 修改记录:
 * - 2026-03-11 mkx: 从xy2_comm.h/xy2_comm_cfg.h合并移植，仅保留发送驱动
 * - 2026-03-12 mkx: 重构为TIM4双DMA + DBM驱动，移除逐位中断发送
 * - 2026-03-12 mkx: 修复DMA1无法访问GPIO的总线矩阵限制，改用TIM8从定时器+DMA2
 * - 2026-03-12 mkx: 修复F429外部时钟模式+ARR=0不产生UPDATE，TIM8改用内部时钟+触发模式
 */

/*======================== 协议常量定义 ========================*/
#define XY2_COORD_BITS   (16U)     /* 实际位置数据16位 */
#define XY2_COORD_MAX    (16384)   /* 坐标最大值 +16384 */
#define XY2_COORD_MIN    (-16384)  /* 坐标最小值 -16384 */
#define XY2_COORD_MASK   (0xFFFFU) /* 16位数据掩码 */
#define XY2_FRAME_BITS   (20U)     /* 完整帧20位 */
#define XY2_CONTROL_BITS (3U)      /* 控制字3位 */
#define XY2_PARITY_BITS  (1U)      /* 校验位1位 */

/* XY2-100协议控制字定义 */
#define XY2_CONTROL_MOTOR_SETPOINT (0x01U) /* C2C1C0=001: 电机设定值 */

/*======================== 数据结构 ========================*/
/*
 * 结构体: XY2_Frame
 * 说明: 表示单帧XY坐标数据（16位有符号整数）
 * 数值范围: -16384 到 +16384（包含边界值）
 * 作者: mkx, 2026-03-11
 */
typedef struct
{
    int16_t x; /* X轴坐标，范围：-16384 到 +16384 */
    int16_t y; /* Y轴坐标，范围：-16384 到 +16384 */
} XY2_Frame;

/*======================== 时钟输出配置 ========================*/
#ifndef XY2_CLK_TIMER_INSTANCE
#define XY2_CLK_TIMER_INSTANCE           TIM4
#endif

#ifndef XY2_CLK_TIMER_CHANNEL
#define XY2_CLK_TIMER_CHANNEL            TIM_CHANNEL_4
#endif

#ifndef XY2_CLK_FREQUENCY_HZ
#define XY2_CLK_FREQUENCY_HZ             2000000UL
#endif

#ifndef XY2_CLK_GPIO_PORT
#define XY2_CLK_GPIO_PORT                GPIOD
#endif

#ifndef XY2_CLK_GPIO_PIN
#define XY2_CLK_GPIO_PIN                 GPIO_PIN_15
#endif

#ifndef XY2_CLK_GPIO_AF
#define XY2_CLK_GPIO_AF                  GPIO_AF2_TIM4
#endif

#ifndef XY2_CLK_GPIO_CLK_ENABLE
#define XY2_CLK_GPIO_CLK_ENABLE()        __HAL_RCC_GPIOD_CLK_ENABLE()
#endif

/*======================== DMA触发定时器（TIM8从定时器） ========================*/
/*
 * mkx 2026-03-12: STM32F4总线矩阵限制——DMA1外设端口未接入bus matrix，
 * 无法访问AHB1外设(GPIO)。必须使用DMA2，而DMA2仅由APB2定时器(TIM1/TIM8)触发。
 * 方案: TIM4产生CLK PWM + TRGO=UPDATE，TIM8以触发模式(SMS=TRIGGER)从ITR2同步启动，
 * TIM8使用APB2内部时钟独立运行在2MHz，TIM8_UP和TIM8_CC1分别触发DMA2两路通道。
 */
#ifndef XY2_DMA_TIMER_INSTANCE
#define XY2_DMA_TIMER_INSTANCE           TIM8
#endif

/*======================== DMA配置（DMA2） ========================*/
/* DMA配置: SYNC通道 — TIM8_UP → DMA2_Stream1_Channel7 */
#ifndef XY2_DMA_SYNC_STREAM
#define XY2_DMA_SYNC_STREAM              DMA2_Stream1
#endif

#ifndef XY2_DMA_SYNC_CHANNEL
#define XY2_DMA_SYNC_CHANNEL             DMA_CHANNEL_7
#endif

#ifndef XY2_DMA_SYNC_IRQn
#define XY2_DMA_SYNC_IRQn                DMA2_Stream1_IRQn
#endif

/* DMA配置: XY通道 — TIM8_CH1 → DMA2_Stream2_Channel0 */
#ifndef XY2_DMA_XY_STREAM
#define XY2_DMA_XY_STREAM                DMA2_Stream2
#endif

#ifndef XY2_DMA_XY_CHANNEL
#define XY2_DMA_XY_CHANNEL               DMA_CHANNEL_0
#endif

#ifndef XY2_DMA_XY_IRQn
#define XY2_DMA_XY_IRQn                  DMA2_Stream2_IRQn
#endif

/*======================== 数据输出配置 ========================*/
/* SYNC信号配置（PD14） */
#ifndef XY2_SYNC_GPIO_PORT
#define XY2_SYNC_GPIO_PORT               GPIOD
#endif

#ifndef XY2_SYNC_GPIO_CLK_ENABLE
#define XY2_SYNC_GPIO_CLK_ENABLE()       __HAL_RCC_GPIOD_CLK_ENABLE()
#endif

#ifndef XY2_SYNC_PIN
#define XY2_SYNC_PIN                     GPIO_PIN_14
#endif

/* X轴数据配置（PB15） */
#ifndef XY2_X_GPIO_PORT
#define XY2_X_GPIO_PORT                  GPIOB
#endif

#ifndef XY2_X_GPIO_CLK_ENABLE
#define XY2_X_GPIO_CLK_ENABLE()          __HAL_RCC_GPIOB_CLK_ENABLE()
#endif

#ifndef XY2_X_PIN
#define XY2_X_PIN                        GPIO_PIN_15
#endif

/* Y轴数据配置（PB14） */
#ifndef XY2_Y_GPIO_PORT
#define XY2_Y_GPIO_PORT                  GPIOB
#endif

#ifndef XY2_Y_GPIO_CLK_ENABLE
#define XY2_Y_GPIO_CLK_ENABLE()          __HAL_RCC_GPIOB_CLK_ENABLE()
#endif

#ifndef XY2_Y_PIN
#define XY2_Y_PIN                        GPIO_PIN_14
#endif

/*======================== AM26LV31/32 使能脚 ========================*/
/* AM26LV32 接收器使能 */
#ifndef XY2_EN_32G_GPIO_PORT
#define XY2_EN_32G_GPIO_PORT             GPIOD
#endif

#ifndef XY2_EN_32G_GPIO_CLK_ENABLE
#define XY2_EN_32G_GPIO_CLK_ENABLE()     __HAL_RCC_GPIOD_CLK_ENABLE()
#endif

#ifndef XY2_EN_32G_GPIO_PIN
#define XY2_EN_32G_GPIO_PIN              GPIO_PIN_8   /* G: 高电平使能 */
#endif

#ifndef XY2_EN_32GN_GPIO_PORT
#define XY2_EN_32GN_GPIO_PORT            GPIOD
#endif

#ifndef XY2_EN_32GN_GPIO_CLK_ENABLE
#define XY2_EN_32GN_GPIO_CLK_ENABLE()    __HAL_RCC_GPIOD_CLK_ENABLE()
#endif

#ifndef XY2_EN_32GN_GPIO_PIN
#define XY2_EN_32GN_GPIO_PIN             GPIO_PIN_10  /* G̅: 低电平使能 */
#endif

/* AM26LV31 驱动器使能 */
#ifndef XY2_EN_31N_GPIO_PORT
#define XY2_EN_31N_GPIO_PORT             GPIOD
#endif

#ifndef XY2_EN_31N_GPIO_CLK_ENABLE
#define XY2_EN_31N_GPIO_CLK_ENABLE()     __HAL_RCC_GPIOD_CLK_ENABLE()
#endif

#ifndef XY2_EN_31N_GPIO_PIN
#define XY2_EN_31N_GPIO_PIN              GPIO_PIN_12  /* 1,2G: 高电平使能 */
#endif

#ifndef XY2_EN_31GN_GPIO_PORT
#define XY2_EN_31GN_GPIO_PORT            GPIOD
#endif

#ifndef XY2_EN_31GN_GPIO_CLK_ENABLE
#define XY2_EN_31GN_GPIO_CLK_ENABLE()    __HAL_RCC_GPIOD_CLK_ENABLE()
#endif

#ifndef XY2_EN_31GN_GPIO_PIN
#define XY2_EN_31GN_GPIO_PIN             GPIO_PIN_13  /* 3,4G̅: 低电平使能 */
#endif

/*======================== API函数声明 ========================*/

/*
 * 函数: XY2_Init
 * 说明: 完成XY2-100驱动模块的外设初始化与资源配置
 * 作者: mkx, 2026-03-11
 */
HAL_StatusTypeDef XY2_Init(void);

/*
 * 函数: XY2_Start
 * 说明: 启动XY2-100数据发送（启动时钟与双DMA数据流）
 * 作者: mkx, 2026-03-11
 */
HAL_StatusTypeDef XY2_Start(void);

/*
 * 函数: XY2_Stop
 * 说明: 停止XY2-100数据发送
 * 作者: mkx, 2026-03-11
 */
HAL_StatusTypeDef XY2_Stop(void);

/*
 * 函数: XY2_UpdatePosition
 * 说明: 更新XY坐标数据（16位有符号整数，范围±16384），同步更新DMA缓冲区
 * 作者: mkx, 2026-03-11
 */
HAL_StatusTypeDef XY2_UpdatePosition(int16_t x, int16_t y);

/*
 * 函数: XY2_UpdateFrame
 * 说明: 使用给定帧结构更新XY坐标数据
 * 作者: mkx, 2026-03-11
 */
HAL_StatusTypeDef XY2_UpdateFrame(const XY2_Frame* frame);

/*
 * 函数: XY2_GetActiveFrame
 * 说明: 获取当前正在发送的坐标帧
 * 作者: mkx, 2026-03-11
 */
const XY2_Frame* XY2_GetActiveFrame(void);

/*
 * 函数: XY2_IsRunning
 * 说明: 查询驱动是否处于运行状态
 * 作者: mkx, 2026-03-11
 */
uint8_t XY2_IsRunning(void);

/*
 * 函数: XY2_ClampCoordinate
 * 说明: 限制坐标值在有效范围内（-16384到+16384）
 * 作者: mkx, 2026-03-11
 */
int16_t XY2_ClampCoordinate(int16_t coord);

#ifdef __cplusplus
}
#endif

#endif /* XY2_100_H */
