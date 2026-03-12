/*
 * 文件名: xy2_100.c
 * 功能: XY2-100振镜通信驱动实现（仅发送功能，TIM4 PWM输出CLK + TIM4更新中断驱动SYNC/XY）
 * 作者: mkx
 * 日期: 2026-03-11
 * 说明: 从laserMotorController/xy2_comm.c移植，剥离反馈读取和测试功能
 */

#include "xy2_100.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_tim.h"

/* 修改记录:
 * - 2026-03-11 mkx: 从xy2_comm.c移植，仅保留发送驱动（Init/Start/Stop/Update）
 * - 2026-03-11 mkx: 重构为TIM4更新中断驱动方式，移除TIM1+DMA2方案，消除相位同步问题
 * - 2026-03-12 mkx: ISR改为查表输出，所有位运算移至main上下文，确保-O0下ISR在90周期内完成
 * - 2026-03-12 mkx: 修复CLK极性错误(HIGH→LOW)使数据在下降沿变化、上升沿稳定采样
 * - 2026-03-12 mkx: 移除多余的HAL_TIM_Base_Init，避免PWM_Init跳过MspInit回调
 * - 2026-03-12 mkx: 修复双缓冲竞态条件，等待shadow消费后再构建新帧
 */

#define XY2_TIMER_MAX (0xFFFFU)

/*
 * 结构体: XY2_DriverContext
 * 说明: ISR驱动上下文，使用预构建BSRR查找表+双缓冲交换
 *       ISR仅做数组索引读取和BSRR写入，零运算，-O0安全
 * 作者: mkx, 2026-03-12
 */
typedef struct
{
    uint8_t   initialized;
    uint8_t   running;
    volatile uint8_t  bit_idx;           /* 0-19循环计数器 */
    volatile uint8_t  active_offset;     /* 0或XY2_FRAME_BITS，指示活跃缓冲半区 */
    uint32_t  sync_bsrr[XY2_FRAME_BITS * 2]; /* SYNC的BSRR值双缓冲：[0..19]和[20..39] */
    uint32_t  xy_bsrr[XY2_FRAME_BITS * 2];   /* X+Y的BSRR值双缓冲 */
    volatile uint8_t  shadow_ready;      /* 标志：待切换缓冲已就绪 */
    XY2_Frame active_frame;
} XY2_DriverContext;

static TIM_HandleTypeDef s_tim_clk = {0};
static XY2_DriverContext s_ctx = {0};

static HAL_StatusTypeDef XY2_ConfigClockGPIO(void);
static void XY2_ConfigDataGPIO(void);
static void XY2_ConfigChipEnableGPIO(void);
static HAL_StatusTypeDef XY2_ConfigTimer(void);
static void XY2_InitOutputGPIO(GPIO_TypeDef* port, uint16_t pin, uint32_t speed, GPIO_PinState state);
static uint32_t XY2_GetTimerClockHz(uint8_t use_apb2);
static uint8_t XY2_CalculateEvenParity(uint32_t data);
static uint16_t XY2_ConvertToOffsetBinary(int16_t coord);
static uint32_t XY2_BuildFrame(int16_t coord);
static void XY2_BuildBuffer(uint8_t offset, const XY2_Frame* frame);
static HAL_StatusTypeDef XY2_StartClock(void);
static HAL_StatusTypeDef XY2_StopClock(void);
static void XY2_SetDataIdle(void);
static XY2_Frame XY2_NormalizeFrame(const XY2_Frame* frame);


/*
 * 函数: XY2_ConfigClockGPIO
 * 说明: 配置TIM4_CH4时钟输出GPIO（PD15）
 * 作者: mkx, 2026-03-11
 */
static HAL_StatusTypeDef XY2_ConfigClockGPIO(void)
{
    GPIO_InitTypeDef gpio = {0};

    XY2_CLK_GPIO_CLK_ENABLE();

    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Pin = XY2_CLK_GPIO_PIN;
    gpio.Alternate = XY2_CLK_GPIO_AF;
    HAL_GPIO_Init(XY2_CLK_GPIO_PORT, &gpio);

    return HAL_OK;
}

/*
 * 函数: XY2_InitOutputGPIO
 * 说明: 初始化单个推挽输出GPIO，并先写入目标空闲电平
 * 作者: mkx, 2026-03-11
 */
static void XY2_InitOutputGPIO(GPIO_TypeDef* port, uint16_t pin, uint32_t speed, GPIO_PinState state)
{
    GPIO_InitTypeDef gpio = {0};

    HAL_GPIO_WritePin(port, pin, state);

    gpio.Pin = pin;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = speed;
    HAL_GPIO_Init(port, &gpio);
}

/*
 * 函数: XY2_ConfigDataGPIO
 * 说明: 配置SYNC/X/Y单端输出GPIO
 * 作者: mkx, 2026-03-11
 */
static void XY2_ConfigDataGPIO(void)
{
    /* SYNC: PD14 */
    XY2_SYNC_GPIO_CLK_ENABLE();
    XY2_InitOutputGPIO(XY2_SYNC_GPIO_PORT, XY2_SYNC_PIN, GPIO_SPEED_FREQ_VERY_HIGH, GPIO_PIN_RESET);

    /* X/Y: PB15/PB14 */
    XY2_X_GPIO_CLK_ENABLE();
    XY2_InitOutputGPIO(XY2_X_GPIO_PORT, XY2_X_PIN, GPIO_SPEED_FREQ_VERY_HIGH, GPIO_PIN_RESET);

    XY2_Y_GPIO_CLK_ENABLE();
    XY2_InitOutputGPIO(XY2_Y_GPIO_PORT, XY2_Y_PIN, GPIO_SPEED_FREQ_VERY_HIGH, GPIO_PIN_RESET);

    XY2_SetDataIdle();
}

/*
 * 函数: XY2_ConfigChipEnableGPIO
 * 说明: 配置AM26LV31/32使能脚，固定为使能状态
 * 作者: mkx, 2026-03-11
 */
static void XY2_ConfigChipEnableGPIO(void)
{
    /* 先设置目标电平，再初始化为推挽输出 */
    XY2_EN_32G_GPIO_CLK_ENABLE();
    XY2_InitOutputGPIO(XY2_EN_32G_GPIO_PORT, XY2_EN_32G_GPIO_PIN, GPIO_SPEED_FREQ_LOW, GPIO_PIN_SET);

    XY2_EN_32GN_GPIO_CLK_ENABLE();
    XY2_InitOutputGPIO(XY2_EN_32GN_GPIO_PORT, XY2_EN_32GN_GPIO_PIN, GPIO_SPEED_FREQ_LOW, GPIO_PIN_RESET);

    XY2_EN_31N_GPIO_CLK_ENABLE();
    XY2_InitOutputGPIO(XY2_EN_31N_GPIO_PORT, XY2_EN_31N_GPIO_PIN, GPIO_SPEED_FREQ_LOW, GPIO_PIN_SET);

    XY2_EN_31GN_GPIO_CLK_ENABLE();
    XY2_InitOutputGPIO(XY2_EN_31GN_GPIO_PORT, XY2_EN_31GN_GPIO_PIN, GPIO_SPEED_FREQ_LOW, GPIO_PIN_RESET);
}

/*
 * 函数: XY2_SetDataIdle
 * 说明: 设置SYNC/X/Y至空闲低电平
 * 作者: mkx, 2026-03-11
 */
static void XY2_SetDataIdle(void)
{
    HAL_GPIO_WritePin(XY2_SYNC_GPIO_PORT, XY2_SYNC_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(XY2_X_GPIO_PORT, XY2_X_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(XY2_Y_GPIO_PORT, XY2_Y_PIN, GPIO_PIN_RESET);
}

/*
 * 函数: XY2_GetTimerClockHz
 * 说明: 获取指定APB域上的定时器输入时钟
 * 作者: mkx, 2026-03-11
 */
static uint32_t XY2_GetTimerClockHz(uint8_t use_apb2)
{
    RCC_ClkInitTypeDef clk_init = {0};
    uint32_t flash_latency = 0U;
    uint32_t tim_clk;

    HAL_RCC_GetClockConfig(&clk_init, &flash_latency);

    if (use_apb2 != 0U)
    {
        tim_clk = HAL_RCC_GetPCLK2Freq();
        if (clk_init.APB2CLKDivider != RCC_HCLK_DIV1)
        {
            tim_clk *= 2U;
        }
    }
    else
    {
        tim_clk = HAL_RCC_GetPCLK1Freq();
        if (clk_init.APB1CLKDivider != RCC_HCLK_DIV1)
        {
            tim_clk *= 2U;
        }
    }

    return tim_clk;
}

/*
 * 函数: XY2_CalculateEvenParity
 * 说明: 计算19位数据的偶校验位
 * 作者: mkx, 2026-03-11
 */
static uint8_t XY2_CalculateEvenParity(uint32_t data)
{
    uint8_t parity = 0U;
    for (uint32_t i = 0U; i < 19U; ++i)
    {
        parity ^= (uint8_t)((data >> i) & 0x1U);
    }
    return parity;
}

/*
 * 函数: XY2_ConvertToOffsetBinary
 * 说明: 将16位有符号坐标转换为offset binary格式
 * 作者: mkx, 2026-03-11
 */
static uint16_t XY2_ConvertToOffsetBinary(int16_t coord)
{
    return (uint16_t)((int32_t)coord + 32768);
}

/*
 * 函数: XY2_BuildFrame
 * 说明: 构建20位数据帧：3位控制字(001) + 16位offset binary数据 + 1位偶校验
 * 作者: mkx, 2026-03-11
 */
static uint32_t XY2_BuildFrame(int16_t coord)
{
    uint16_t data = XY2_ConvertToOffsetBinary(coord);
    uint32_t frame = ((uint32_t)XY2_CONTROL_MOTOR_SETPOINT << 16) | data;
    uint8_t parity = XY2_CalculateEvenParity(frame);
    frame = (frame << 1) | parity;
    return frame;
}

/*
 * 函数: XY2_BuildBuffer
 * 说明: 在指定偏移处构建20个BSRR查找值（SYNC和X+Y），供ISR直接索引输出
 *       所有位运算在main上下文完成，ISR零运算
 * 作者: mkx, 2026-03-12
 */
static void XY2_BuildBuffer(uint8_t offset, const XY2_Frame* frame)
{
    uint32_t x_frame = XY2_BuildFrame(frame->x);
    uint32_t y_frame = XY2_BuildFrame(frame->y);

    for (uint32_t bit = 0U; bit < XY2_FRAME_BITS; ++bit)
    {
        uint32_t bit_pos = 19U - bit;
        uint32_t i = (uint32_t)offset + bit;

        /* SYNC: 前19位高，第20位低 */
        s_ctx.sync_bsrr[i] = (bit < 19U)
            ? (uint32_t)XY2_SYNC_PIN
            : ((uint32_t)XY2_SYNC_PIN << 16U);

        /* X+Y合并到单个BSRR值 */
        uint32_t xy = 0U;
        xy |= ((x_frame >> bit_pos) & 1U)
            ? (uint32_t)XY2_X_PIN
            : ((uint32_t)XY2_X_PIN << 16U);
        xy |= ((y_frame >> bit_pos) & 1U)
            ? (uint32_t)XY2_Y_PIN
            : ((uint32_t)XY2_Y_PIN << 16U);
        s_ctx.xy_bsrr[i] = xy;
    }
}

/*
 * 函数: XY2_NormalizeFrame
 * 说明: 对外部传入坐标做协议范围收敛，避免直接调用 XY2_UpdateFrame 时越界
 * 作者: mkx, 2026-03-11
 */
static XY2_Frame XY2_NormalizeFrame(const XY2_Frame* frame)
{
    XY2_Frame normalized = *frame;

    normalized.x = XY2_ClampCoordinate(normalized.x);
    normalized.y = XY2_ClampCoordinate(normalized.y);

    return normalized;
}

/*
 * 函数: XY2_ConfigTimer
 * 说明: 初始化TIM4用于产生2MHz时钟PWM输出，并配置TIM4更新中断用于逐位驱动数据
 * 作者: mkx, 2026-03-11
 */
static HAL_StatusTypeDef XY2_ConfigTimer(void)
{
    uint32_t clk_tim_clk;
    uint32_t clk_prescaler = 0U;
    uint32_t clk_period = 0U;
    uint32_t target = XY2_CLK_FREQUENCY_HZ;

    if (target == 0U)
    {
        return HAL_ERROR;
    }

    /* TIM4挂在APB1上 */
    clk_tim_clk = XY2_GetTimerClockHz(0U);

    clk_prescaler = 0U;
    clk_period = clk_tim_clk / target;
    if ((clk_period == 0U) || (clk_period > (XY2_TIMER_MAX + 1U)))
    {
        clk_prescaler = clk_tim_clk / (target * (XY2_TIMER_MAX + 1U));
        if (clk_prescaler > XY2_TIMER_MAX)
        {
            return HAL_ERROR;
        }

        clk_period = clk_tim_clk / ((clk_prescaler + 1U) * target);
        if ((clk_period == 0U) || (clk_period > (XY2_TIMER_MAX + 1U)))
        {
            return HAL_ERROR;
        }
    }

    clk_period -= 1U;

    s_tim_clk.Instance = XY2_CLK_TIMER_INSTANCE;
    s_tim_clk.Init.Prescaler = (uint16_t)clk_prescaler;
    s_tim_clk.Init.CounterMode = TIM_COUNTERMODE_UP;
    s_tim_clk.Init.Period = (uint16_t)clk_period;
    s_tim_clk.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    s_tim_clk.Init.RepetitionCounter = 0U;
    s_tim_clk.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    /* mkx 2026-03-12: 仅用HAL_TIM_PWM_Init初始化，移除多余的HAL_TIM_Base_Init，
     * 避免handle.State被提前置为READY导致PWM_Init跳过MspInit回调 */
    if (HAL_TIM_PWM_Init(&s_tim_clk) != HAL_OK)
    {
        return HAL_ERROR;
    }

    TIM_OC_InitTypeDef oc_pwm = {0};
    oc_pwm.OCMode = TIM_OCMODE_PWM1;
    oc_pwm.Pulse = ((uint16_t)clk_period + 1U) / 2U;
    /* mkx 2026-03-12: 使用LOW极性使Update中断（计数器溢出）对齐CLK下降沿，
     * ISR在下降沿写入数据，上升沿采样时数据已稳定，符合XY2-100时序要求 */
    oc_pwm.OCPolarity = TIM_OCPOLARITY_LOW;
    oc_pwm.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&s_tim_clk, &oc_pwm, XY2_CLK_TIMER_CHANNEL) != HAL_OK)
    {
        return HAL_ERROR;
    }

    TIM_MasterConfigTypeDef master = {0};
    master.MasterOutputTrigger = TIM_TRGO_RESET;
    master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&s_tim_clk, &master) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* 配置TIM4更新中断，最高优先级防止SysTick等抢占 */
    HAL_NVIC_SetPriority(TIM4_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM4_IRQn);

    return HAL_OK;
}

/*
 * 函数: XY2_StartClock
 * 说明: 启动TIM4_CH4 PWM输出
 * 作者: mkx, 2026-03-11
 */
static HAL_StatusTypeDef XY2_StartClock(void)
{
    return HAL_TIM_PWM_Start(&s_tim_clk, XY2_CLK_TIMER_CHANNEL);
}

/*
 * 函数: XY2_StopClock
 * 说明: 停止TIM4_CH4 PWM输出
 * 作者: mkx, 2026-03-11
 */
static HAL_StatusTypeDef XY2_StopClock(void)
{
    return HAL_TIM_PWM_Stop(&s_tim_clk, XY2_CLK_TIMER_CHANNEL);
}

/*
 * 函数: XY2_TIM4_IRQHandler
 * 说明: TIM4更新中断处理，从预构建查找表中索引读取BSRR值并输出
 *       零运算、零分支（帧边界除外），确保-O0下~50周期内完成
 * 作者: mkx, 2026-03-12
 */
void XY2_TIM4_IRQHandler(void)
{
    /* 无条件清除UIF */
    XY2_CLK_TIMER_INSTANCE->SR = ~TIM_SR_UIF;

    /* 计算缓冲索引：active_offset + bit_idx */
    uint32_t n = (uint32_t)s_ctx.active_offset + (uint32_t)s_ctx.bit_idx;

    /* 查表输出SYNC和X+Y，无任何位运算 */
    XY2_SYNC_GPIO_PORT->BSRR = s_ctx.sync_bsrr[n];
    XY2_X_GPIO_PORT->BSRR = s_ctx.xy_bsrr[n];

    /* 推进位计数器 */
    uint8_t idx = s_ctx.bit_idx + 1U;
    if (idx >= XY2_FRAME_BITS)
    {
        idx = 0U;
        /* 帧边界：若有新数据则切换活跃缓冲半区 */
        if (s_ctx.shadow_ready != 0U)
        {
            s_ctx.active_offset = (uint8_t)(XY2_FRAME_BITS - s_ctx.active_offset);
            s_ctx.shadow_ready = 0U;
        }
    }
    s_ctx.bit_idx = idx;
}

/*
 * 函数: XY2_Init
 * 说明: 完成TIM与GPIO初始化，构建初始BSRR查找表，准备XY2-100数据流
 * 作者: mkx, 2026-03-11
 */
HAL_StatusTypeDef XY2_Init(void)
{
    if (s_ctx.initialized != 0U)
    {
        return HAL_OK;
    }

    s_ctx.initialized = 0U;
    s_ctx.running = 0U;
    s_ctx.bit_idx = 0U;
    s_ctx.active_offset = 0U;
    s_ctx.shadow_ready = 0U;
    s_ctx.active_frame.x = 0;
    s_ctx.active_frame.y = 0;

    /* 先让输出脚进入确定空闲态，再打开差分驱动使能，避免上电毛刺送到振镜。 */
    XY2_ConfigDataGPIO();

    if (XY2_ConfigClockGPIO() != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (XY2_ConfigTimer() != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* 在活跃半区(offset 0)构建初始帧（坐标原点）*/
    XY2_Frame init_frame = {0, 0};
    XY2_BuildBuffer(0U, &init_frame);

    /* 输出与缓冲准备完成后再使能外部差分驱动。 */
    XY2_ConfigChipEnableGPIO();

    s_ctx.initialized = 1U;

    return HAL_OK;
}

/*
 * 函数: XY2_Start
 * 说明: 启动XY2-100数据发送，复位位计数器后启动TIM4 PWM与更新中断
 * 作者: mkx, 2026-03-11
 */
HAL_StatusTypeDef XY2_Start(void)
{
    if (s_ctx.initialized == 0U)
    {
        return HAL_ERROR;
    }

    if (s_ctx.running != 0U)
    {
        return HAL_OK;
    }

    /* 复位位计数器与定时器，从帧首开始发送 */
    s_ctx.bit_idx = 0U;
    __HAL_TIM_SET_COUNTER(&s_tim_clk, 0U);

    if (XY2_StartClock() != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* 清除Init阶段残留的UIF，再使能更新中断，避免误触发 */
    __HAL_TIM_CLEAR_FLAG(&s_tim_clk, TIM_FLAG_UPDATE);
    __HAL_TIM_ENABLE_IT(&s_tim_clk, TIM_IT_UPDATE);

    s_ctx.running = 1U;
    return HAL_OK;
}

/*
 * 函数: XY2_Stop
 * 说明: 停止XY2-100数据发送，禁用中断并恢复空闲态
 * 作者: mkx, 2026-03-11
 */
HAL_StatusTypeDef XY2_Stop(void)
{
    if (s_ctx.running == 0U)
    {
        return HAL_OK;
    }

    /* 先禁用更新中断，再停时钟 */
    __HAL_TIM_DISABLE_IT(&s_tim_clk, TIM_IT_UPDATE);

    if (XY2_StopClock() != HAL_OK)
    {
        XY2_SetDataIdle();
        s_ctx.running = 0U;
        return HAL_ERROR;
    }

    XY2_SetDataIdle();
    s_ctx.running = 0U;

    return HAL_OK;
}

/*
 * 函数: XY2_UpdatePosition
 * 说明: 更新XY坐标（范围±16384），在非活跃半区构建BSRR查找表
 * 作者: mkx, 2026-03-11
 */
HAL_StatusTypeDef XY2_UpdatePosition(int16_t x, int16_t y)
{
    XY2_Frame frame = {0};
    frame.x = XY2_ClampCoordinate(x);
    frame.y = XY2_ClampCoordinate(y);
    return XY2_UpdateFrame(&frame);
}

/*
 * 函数: XY2_UpdateFrame
 * 说明: 在非活跃缓冲半区构建新帧的BSRR查找表，置位就绪标志，ISR在帧边界自动切换
 * 作者: mkx, 2026-03-12
 */
HAL_StatusTypeDef XY2_UpdateFrame(const XY2_Frame* frame)
{
    XY2_Frame normalized = {0};

    if ((frame == NULL) || (s_ctx.initialized == 0U))
    {
        return HAL_ERROR;
    }

    normalized = XY2_NormalizeFrame(frame);

    /* mkx 2026-03-12: 等待ISR消费上一次shadow缓冲后再构建新帧。
     * shadow_ready为0时ISR不会切换active_offset，确保BuildBuffer
     * 始终写入非活跃半区，消除竞态条件。最长等待一个帧周期(10µs)。 */
    while ((s_ctx.shadow_ready != 0U) && (s_ctx.running != 0U))
    {
        /* 自旋等待ISR在帧边界消费shadow */
    }

    uint8_t inactive = (uint8_t)(XY2_FRAME_BITS - s_ctx.active_offset);
    XY2_BuildBuffer(inactive, &normalized);
    s_ctx.active_frame = normalized;
    s_ctx.shadow_ready = 1U;

    return HAL_OK;
}

/*
 * 函数: XY2_GetActiveFrame
 * 说明: 返回当前正在发送的帧指针
 * 作者: mkx, 2026-03-11
 */
const XY2_Frame* XY2_GetActiveFrame(void)
{
    return &s_ctx.active_frame;
}

/*
 * 函数: XY2_IsRunning
 * 说明: 查询驱动运行状态（1:运行中，0:停止）
 * 作者: mkx, 2026-03-11
 */
uint8_t XY2_IsRunning(void)
{
    return s_ctx.running;
}

/*
 * 函数: XY2_ClampCoordinate
 * 说明: 限制坐标值在有效范围内（-16384到+16384）
 * 作者: mkx, 2026-03-11
 */
int16_t XY2_ClampCoordinate(int16_t coord)
{
    if (coord > XY2_COORD_MAX)
    {
        return XY2_COORD_MAX;
    }
    else if (coord < XY2_COORD_MIN)
    {
        return XY2_COORD_MIN;
    }
    return coord;
}
