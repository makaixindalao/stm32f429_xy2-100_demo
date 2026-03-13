/*
 * 文件名: xy2_100.c
 * 功能: XY2-100振镜通信驱动实现（仅发送功能，TIM4 PWM输出CLK + TIM4双DMA驱动SYNC/XY）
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
 * - 2026-03-12 mkx: 重构为TIM4_UP + TIM4_CC1双DMA + DBM，移除2MHz逐位ISR
 * - 2026-03-12 mkx: 审查修复: CCR1对齐ARR消除SYNC/XY相位偏移、DMA标志清除改用HAL宏、
 *   所有busy-wait添加超时保护、TIM4_IRQHandler清除pending标志
 * - 2026-03-12 mkx: 修复DMA1无法写GPIO的总线矩阵限制——改用TIM8从定时器+DMA2;
 *   TIM4仅保留CLK PWM输出+TRGO=UPDATE，TIM8_UP→DMA2_S1_Ch7→SYNC, TIM8_CC1→DMA2_S2_Ch0→XY
 * - 2026-03-12 mkx: 修复F429外部时钟模式+ARR=0不产生UPDATE事件——TIM8改用APB2内部时钟+
 *   触发模式(SMS=TRIGGER)与TIM4同步启动，消除对ARR=0的依赖
 */

#define XY2_TIMER_MAX (0xFFFFU)
/* mkx 2026-03-12: 从5增大到10，为-O0构建和高中断负载场景预留充足的缓冲区改写时间 */
#define XY2_DMA_SAFETY_MARGIN (10U)
/* mkx 2026-03-12: 超时保护上限，防止DMA异常时无限自旋卡死主循环 */
#define XY2_DMA_TIMEOUT_LOOPS (100000U)

/*
 * 结构体: XY2_DriverContext
 * 说明: DMA驱动上下文，使用DBM双缓冲承载SYNC/X/Y的BSRR查表数据
 * 作者: mkx, 2026-03-12
 */
typedef struct
{
    uint8_t initialized;
    uint8_t running;
    uint32_t sync_bsrr_a[XY2_FRAME_BITS]; /* SYNC缓冲A，对应DMA M0 */
    uint32_t sync_bsrr_b[XY2_FRAME_BITS]; /* SYNC缓冲B，对应DMA M1 */
    uint32_t xy_bsrr_a[XY2_FRAME_BITS];   /* X+Y缓冲A，对应DMA M0 */
    uint32_t xy_bsrr_b[XY2_FRAME_BITS];   /* X+Y缓冲B，对应DMA M1 */
    XY2_Frame active_frame;
} XY2_DriverContext;

static TIM_HandleTypeDef s_tim_clk = {0};
static TIM_HandleTypeDef s_tim_dma = {0}; /* mkx 2026-03-12: TIM8从定时器，产生DMA2触发 */
static DMA_HandleTypeDef s_dma_sync = {0};
static DMA_HandleTypeDef s_dma_xy = {0};
static XY2_DriverContext s_ctx = {0};

static HAL_StatusTypeDef XY2_ConfigClockGPIO(void);
static void XY2_ConfigDataGPIO(void);
static void XY2_ConfigChipEnableGPIO(void);
static HAL_StatusTypeDef XY2_ConfigTimer(void);
static HAL_StatusTypeDef XY2_ConfigDMATimer(void);
static HAL_StatusTypeDef XY2_ConfigDMA(void);
static HAL_StatusTypeDef XY2_CalculateTimerDividers(uint32_t timer_clk, uint32_t target, uint16_t* prescaler, uint16_t* period);
static void XY2_InitOutputGPIO(GPIO_TypeDef* port, uint16_t pin, uint32_t speed, GPIO_PinState state);
static uint32_t XY2_GetTimerClockHz(uint8_t use_apb2);
static uint8_t XY2_CalculateEvenParity(uint32_t data);
static uint16_t XY2_ConvertToOffsetBinary(int16_t coord);
static uint32_t XY2_BuildFrame(int16_t coord);
static void XY2_BuildSyncBsrr(uint32_t* buf);
static void XY2_BuildXYBsrr(uint32_t* buf, const XY2_Frame* frame);
static void XY2_ClearDMAFlags(void);
static HAL_StatusTypeDef XY2_DisableDMAStream(DMA_Stream_TypeDef* stream);
static HAL_StatusTypeDef XY2_WaitForDMACTFlip(DMA_Stream_TypeDef* stream, uint32_t active_ct);
static HAL_StatusTypeDef XY2_WaitForDMASafeWindow(DMA_Stream_TypeDef* stream);
static void XY2_BuildInactiveXYBuffer(uint32_t active_ct, const XY2_Frame* frame);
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
 * 函数: XY2_BuildSyncBsrr
 * 说明: 构建SYNC的20个BSRR值到指定缓冲区
 * 作者: mkx, 2026-03-12
 */
static void XY2_BuildSyncBsrr(uint32_t* buf)
{
    for (uint32_t bit = 0U; bit < XY2_FRAME_BITS; ++bit)
    {
        buf[bit] = (bit < 19U)
            ? (uint32_t)XY2_SYNC_PIN
            : ((uint32_t)XY2_SYNC_PIN << 16U);
    }
}

/*
 * 函数: XY2_BuildXYBsrr
 * 说明: 构建X+Y的20个BSRR值到指定缓冲区
 *        注意: X/Y合并到单个BSRR值，要求XY2_X_GPIO_PORT与XY2_Y_GPIO_PORT为同一端口
 * 作者: mkx, 2026-03-12
 */
static void XY2_BuildXYBsrr(uint32_t* buf, const XY2_Frame* frame)
{
    uint32_t x_frame = XY2_BuildFrame(frame->x);
    uint32_t y_frame = XY2_BuildFrame(frame->y);

    for (uint32_t bit = 0U; bit < XY2_FRAME_BITS; ++bit)
    {
        uint32_t bit_pos = 19U - bit;
        uint32_t xy = 0U;

        xy |= ((x_frame >> bit_pos) & 1U)
            ? (uint32_t)XY2_X_PIN
            : ((uint32_t)XY2_X_PIN << 16U);
        xy |= ((y_frame >> bit_pos) & 1U)
            ? (uint32_t)XY2_Y_PIN
            : ((uint32_t)XY2_Y_PIN << 16U);
        buf[bit] = xy;
    }
}

/*
 * 函数: XY2_ClearDMAFlags
 * 说明: 清除XY2发送链路使用的DMA状态标志
 * 作者: mkx, 2026-03-12
 */
static void XY2_ClearDMAFlags(void)
{
    /* mkx 2026-03-12: 通过HAL宏自动适配Stream编号，不再硬编码Stream6/0标志 */
    uint32_t sync_flags = __HAL_DMA_GET_TC_FLAG_INDEX(&s_dma_sync)
        | __HAL_DMA_GET_HT_FLAG_INDEX(&s_dma_sync)
        | __HAL_DMA_GET_TE_FLAG_INDEX(&s_dma_sync)
        | __HAL_DMA_GET_DME_FLAG_INDEX(&s_dma_sync)
        | __HAL_DMA_GET_FE_FLAG_INDEX(&s_dma_sync);
    __HAL_DMA_CLEAR_FLAG(&s_dma_sync, sync_flags);

    uint32_t xy_flags = __HAL_DMA_GET_TC_FLAG_INDEX(&s_dma_xy)
        | __HAL_DMA_GET_HT_FLAG_INDEX(&s_dma_xy)
        | __HAL_DMA_GET_TE_FLAG_INDEX(&s_dma_xy)
        | __HAL_DMA_GET_DME_FLAG_INDEX(&s_dma_xy)
        | __HAL_DMA_GET_FE_FLAG_INDEX(&s_dma_xy);
    __HAL_DMA_CLEAR_FLAG(&s_dma_xy, xy_flags);
}

/*
 * 函数: XY2_DisableDMAStream
 * 说明: 关闭指定DMA Stream并等待硬件确认失能
 * 作者: mkx, 2026-03-12
 */
static HAL_StatusTypeDef XY2_DisableDMAStream(DMA_Stream_TypeDef* stream)
{
    uint32_t timeout = XY2_DMA_TIMEOUT_LOOPS;
    stream->CR &= ~DMA_SxCR_EN;
    while ((stream->CR & DMA_SxCR_EN) != 0U)
    {
        if (--timeout == 0U)
        {
            return HAL_TIMEOUT;
        }
    }
    return HAL_OK;
}

/*
 * 函数: XY2_WaitForDMACTFlip
 * 说明: 等待DBM DMA切换到另一半缓冲区，超时返回HAL_TIMEOUT
 * 作者: mkx, 2026-03-12
 */
static HAL_StatusTypeDef XY2_WaitForDMACTFlip(DMA_Stream_TypeDef* stream, uint32_t active_ct)
{
    uint32_t timeout = XY2_DMA_TIMEOUT_LOOPS;

    while ((stream->CR & DMA_SxCR_CT) == active_ct)
    {
        if (--timeout == 0U)
        {
            return HAL_TIMEOUT;
        }
    }

    return HAL_OK;
}

/*
 * 函数: XY2_WaitForDMASafeWindow
 * 说明: 等待DMA远离帧边界，确保有完整帧时间可改写inactive buffer
 * 作者: mkx, 2026-03-12
 */
static HAL_StatusTypeDef XY2_WaitForDMASafeWindow(DMA_Stream_TypeDef* stream)
{
    uint32_t timeout = XY2_DMA_TIMEOUT_LOOPS;

    while (stream->NDTR <= XY2_DMA_SAFETY_MARGIN)
    {
        if (--timeout == 0U)
        {
            return HAL_TIMEOUT;
        }
    }

    return HAL_OK;
}

/*
 * 函数: XY2_BuildInactiveXYBuffer
 * 说明: 根据DMA当前CT位，更新非活跃半区的XY查表缓冲
 * 作者: mkx, 2026-03-12
 */
static void XY2_BuildInactiveXYBuffer(uint32_t active_ct, const XY2_Frame* frame)
{
    if (active_ct != 0U)
    {
        /* 当前M1处于活跃态，写入M0(Buffer A)。 */
        XY2_BuildXYBsrr(s_ctx.xy_bsrr_a, frame);
    }
    else
    {
        /* 当前M0处于活跃态，写入M1(Buffer B)。 */
        XY2_BuildXYBsrr(s_ctx.xy_bsrr_b, frame);
    }
}

/*
 * 函数: XY2_ConfigDMA
 * 说明: 初始化TIM8_UP和TIM8_CC1对应的DMA2双通道
 * 作者: mkx, 2026-03-12
 */
static HAL_StatusTypeDef XY2_ConfigDMA(void)
{
    /* mkx 2026-03-12: 根据配置的Stream地址自动使能对应DMA控制器时钟，
     * 支持SYNC/XY分布在DMA1/DMA2任意合法映射 */
    if ((uint32_t)XY2_DMA_SYNC_STREAM < (uint32_t)DMA2_Stream0)
    {
        __HAL_RCC_DMA1_CLK_ENABLE();
    }
    else
    {
        __HAL_RCC_DMA2_CLK_ENABLE();
    }

    if ((uint32_t)XY2_DMA_XY_STREAM < (uint32_t)DMA2_Stream0)
    {
        __HAL_RCC_DMA1_CLK_ENABLE();
    }
    else
    {
        __HAL_RCC_DMA2_CLK_ENABLE();
    }

    s_dma_sync.Instance = XY2_DMA_SYNC_STREAM;
    s_dma_sync.Init.Channel = XY2_DMA_SYNC_CHANNEL;
    s_dma_sync.Init.Direction = DMA_MEMORY_TO_PERIPH;
    s_dma_sync.Init.PeriphInc = DMA_PINC_DISABLE;
    s_dma_sync.Init.MemInc = DMA_MINC_ENABLE;
    s_dma_sync.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    s_dma_sync.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
    s_dma_sync.Init.Mode = DMA_CIRCULAR;
    s_dma_sync.Init.Priority = DMA_PRIORITY_VERY_HIGH;
    s_dma_sync.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&s_dma_sync) != HAL_OK)
    {
        return HAL_ERROR;
    }

    s_dma_xy.Instance = XY2_DMA_XY_STREAM;
    s_dma_xy.Init.Channel = XY2_DMA_XY_CHANNEL;
    s_dma_xy.Init.Direction = DMA_MEMORY_TO_PERIPH;
    s_dma_xy.Init.PeriphInc = DMA_PINC_DISABLE;
    s_dma_xy.Init.MemInc = DMA_MINC_ENABLE;
    s_dma_xy.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    s_dma_xy.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
    s_dma_xy.Init.Mode = DMA_CIRCULAR;
    s_dma_xy.Init.Priority = DMA_PRIORITY_VERY_HIGH;
    s_dma_xy.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&s_dma_xy) != HAL_OK)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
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
 * 函数: XY2_CalculateTimerDividers
 * 说明: 根据目标频率计算16位定时器PSC/ARR，必要时自动引入预分频
 * 作者: mkx, 2026-03-13
 */
static HAL_StatusTypeDef XY2_CalculateTimerDividers(uint32_t timer_clk, uint32_t target, uint16_t* prescaler, uint16_t* period)
{
    uint32_t calc_prescaler = 0U;
    uint32_t calc_period = 0U;

    if ((target == 0U) || (prescaler == NULL) || (period == NULL))
    {
        return HAL_ERROR;
    }

    calc_period = timer_clk / target;
    if ((calc_period == 0U) || (calc_period > (XY2_TIMER_MAX + 1U)))
    {
        calc_prescaler = timer_clk / (target * (XY2_TIMER_MAX + 1U));
        if (calc_prescaler > XY2_TIMER_MAX)
        {
            return HAL_ERROR;
        }

        calc_period = timer_clk / ((calc_prescaler + 1U) * target);
        if ((calc_period == 0U) || (calc_period > (XY2_TIMER_MAX + 1U)))
        {
            return HAL_ERROR;
        }
    }

    *prescaler = (uint16_t)calc_prescaler;
    *period = (uint16_t)(calc_period - 1U);
    return HAL_OK;
}

/*
 * 函数: XY2_ConfigTimer
 * 说明: 初始化TIM4用于产生2MHz时钟PWM输出，TRGO=UPDATE驱动TIM8从定时器
 * 作者: mkx, 2026-03-11
 * 修改: mkx, 2026-03-12: 移除TIM4 CC1配置（DMA触发已迁移到TIM8），TRGO改为UPDATE
 */
static HAL_StatusTypeDef XY2_ConfigTimer(void)
{
    uint32_t clk_tim_clk;
    uint16_t clk_prescaler = 0U;
    uint16_t clk_period = 0U;
    uint32_t target = XY2_CLK_FREQUENCY_HZ;

    /* TIM4挂在APB1上 */
    clk_tim_clk = XY2_GetTimerClockHz(0U);
    if (XY2_CalculateTimerDividers(clk_tim_clk, target, &clk_prescaler, &clk_period) != HAL_OK)
    {
        return HAL_ERROR;
    }

    s_tim_clk.Instance = XY2_CLK_TIMER_INSTANCE;
    s_tim_clk.Init.Prescaler = clk_prescaler;
    s_tim_clk.Init.CounterMode = TIM_COUNTERMODE_UP;
    s_tim_clk.Init.Period = clk_period;
    s_tim_clk.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    s_tim_clk.Init.RepetitionCounter = 0U;
    s_tim_clk.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_PWM_Init(&s_tim_clk) != HAL_OK)
    {
        return HAL_ERROR;
    }

    TIM_OC_InitTypeDef oc_pwm = {0};
    oc_pwm.OCMode = TIM_OCMODE_PWM1;
    oc_pwm.Pulse = ((uint16_t)clk_period + 1U) / 2U;
    /* mkx 2026-03-12: LOW极性使UPDATE对齐CLK下降沿，DMA在下降沿写数据，上升沿采样时已稳定 */
    oc_pwm.OCPolarity = TIM_OCPOLARITY_LOW;
    oc_pwm.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&s_tim_clk, &oc_pwm, XY2_CLK_TIMER_CHANNEL) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* mkx 2026-03-12: TRGO=UPDATE使每次TIM4溢出产生TRGO信号，驱动TIM8从定时器计数 */
    TIM_MasterConfigTypeDef master = {0};
    master.MasterOutputTrigger = TIM_TRGO_UPDATE;
    master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&s_tim_clk, &master) != HAL_OK)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}

/*
 * 函数: XY2_ConfigDMATimer
 * 说明: 初始化TIM8为DMA触发定时器，使用APB2内部时钟运行在与TIM4相同的2MHz频率，
 *        通过触发模式(SMS=TRIGGER)与TIM4同步启动，TIM8_UP和TIM8_CC1分别触发DMA2
 * 作者: mkx, 2026-03-12
 * 修改: mkx, 2026-03-12: 放弃外部时钟模式(ARR=0在F429上不产生UPDATE事件)，
 *        改用内部时钟+触发模式同步，TIM8以APB2时钟独立计数
 */
static HAL_StatusTypeDef XY2_ConfigDMATimer(void)
{
    /* mkx 2026-03-12: TIM8使用APB2内部时钟，ARR按2MHz目标频率计算 */
    uint32_t dma_tim_clk = XY2_GetTimerClockHz(1U);
    uint16_t dma_prescaler = 0U;
    uint16_t dma_period = 0U;

    if (XY2_CalculateTimerDividers(dma_tim_clk, XY2_CLK_FREQUENCY_HZ, &dma_prescaler, &dma_period) != HAL_OK)
    {
        return HAL_ERROR;
    }

    s_tim_dma.Instance = XY2_DMA_TIMER_INSTANCE;
    s_tim_dma.Init.Prescaler = dma_prescaler;
    s_tim_dma.Init.CounterMode = TIM_COUNTERMODE_UP;
    s_tim_dma.Init.Period = dma_period;
    s_tim_dma.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    s_tim_dma.Init.RepetitionCounter = 0U;
    s_tim_dma.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_Base_Init(&s_tim_dma) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* mkx 2026-03-12: 从模式=触发(SMS=110)，触发源=ITR2(TIM4_TRGO)
     * TIM4首次溢出产生TRGO脉冲，硬件自动置位TIM8 CEN启动计数，
     * 之后TIM8以APB2内部时钟独立运行，频率与TIM4完全一致(均为2MHz) */
    TIM_SlaveConfigTypeDef slave_config = {0};
    slave_config.SlaveMode = TIM_SLAVEMODE_TRIGGER;
    slave_config.InputTrigger = TIM_TS_ITR2;
    if (HAL_TIM_SlaveConfigSynchro(&s_tim_dma, &slave_config) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* CC1通道产生第二路DMA请求(XY数据)
     * DMA2按Stream编号仲裁——Stream1(SYNC)优先于Stream2(XY)，SYNC先于XY到达GPIO */
    TIM_OC_InitTypeDef oc_ch1 = {0};
    oc_ch1.OCMode = TIM_OCMODE_TIMING;
    oc_ch1.Pulse = 0U;
    oc_ch1.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc_ch1.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_OC_ConfigChannel(&s_tim_dma, &oc_ch1, TIM_CHANNEL_1) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* mkx 2026-03-12: CCDS=1使CC1 DMA请求在UPDATE时刻发出，
     * 保证SYNC(UDE)和XY(CC1DE)在同一UPDATE事件触发，由DMA2 Stream优先级仲裁顺序 */
    XY2_DMA_TIMER_INSTANCE->CR2 |= TIM_CR2_CCDS;

    return HAL_OK;
}

/*
 * 函数: XY2_Init
 * 说明: 完成TIM、DMA与GPIO初始化，构建初始DBM缓冲区，准备XY2-100数据流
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
    s_ctx.active_frame.x = 0;
    s_ctx.active_frame.y = 0;

    /* mkx 2026-03-13: DMA通过单次BSRR写入同时输出X/Y数据，X和Y必须在同一GPIO端口 */
    if (XY2_X_GPIO_PORT != XY2_Y_GPIO_PORT)
    {
        return HAL_ERROR;
    }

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

    if (XY2_ConfigDMATimer() != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (XY2_ConfigDMA() != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* 构建初始帧到全部DMA双缓冲。 */
    XY2_Frame init_frame = {0, 0};
    XY2_BuildSyncBsrr(s_ctx.sync_bsrr_a);
    XY2_BuildSyncBsrr(s_ctx.sync_bsrr_b);
    XY2_BuildXYBsrr(s_ctx.xy_bsrr_a, &init_frame);
    XY2_BuildXYBsrr(s_ctx.xy_bsrr_b, &init_frame);
    s_ctx.active_frame = init_frame;

    /* 输出与缓冲准备完成后再使能外部差分驱动。 */
    XY2_ConfigChipEnableGPIO();

    s_ctx.initialized = 1U;

    return HAL_OK;
}

/*
 * 函数: XY2_Start
 * 说明: 按固定相位顺序启动TIM4(CLK)+TIM8(DMA触发)+DMA2发送链路
 * 作者: mkx, 2026-03-12
 */
HAL_StatusTypeDef XY2_Start(void)
{
    DMA_Stream_TypeDef* sync_stream;
    DMA_Stream_TypeDef* xy_stream;
    TIM_TypeDef* tim_clk;
    TIM_TypeDef* tim_dma;

    if (s_ctx.initialized == 0U)
    {
        return HAL_ERROR;
    }

    if (s_ctx.running != 0U)
    {
        return HAL_OK;
    }

    sync_stream = (DMA_Stream_TypeDef*)s_dma_sync.Instance;
    xy_stream = (DMA_Stream_TypeDef*)s_dma_xy.Instance;
    tim_clk = XY2_CLK_TIMER_INSTANCE;
    tim_dma = XY2_DMA_TIMER_INSTANCE;

    /* mkx 2026-03-12: 先关闭TIM8 DMA请求和计数器，再关闭TIM4(停止时钟源) */
    tim_dma->DIER &= ~(TIM_DIER_UDE | TIM_DIER_CC1DE);
    tim_dma->CR1 &= ~TIM_CR1_CEN;
    tim_clk->CR1 &= ~TIM_CR1_CEN;
    TIM_CCxChannelCmd(tim_clk, XY2_CLK_TIMER_CHANNEL, TIM_CCx_DISABLE);

    if (XY2_DisableDMAStream(sync_stream) != HAL_OK)
    {
        return HAL_TIMEOUT;
    }
    if (XY2_DisableDMAStream(xy_stream) != HAL_OK)
    {
        return HAL_TIMEOUT;
    }

    sync_stream->CR &= ~(DMA_SxCR_DBM | DMA_SxCR_CT);
    xy_stream->CR &= ~(DMA_SxCR_DBM | DMA_SxCR_CT);

    sync_stream->PAR = (uint32_t)&XY2_SYNC_GPIO_PORT->BSRR;
    sync_stream->M0AR = (uint32_t)s_ctx.sync_bsrr_a;
    sync_stream->M1AR = (uint32_t)s_ctx.sync_bsrr_b;
    sync_stream->NDTR = XY2_FRAME_BITS;
    sync_stream->CR |= DMA_SxCR_DBM;

    xy_stream->PAR = (uint32_t)&XY2_X_GPIO_PORT->BSRR;
    xy_stream->M0AR = (uint32_t)s_ctx.xy_bsrr_a;
    xy_stream->M1AR = (uint32_t)s_ctx.xy_bsrr_b;
    xy_stream->NDTR = XY2_FRAME_BITS;
    xy_stream->CR |= DMA_SxCR_DBM;

    XY2_ClearDMAFlags();

    /* mkx 2026-03-13: 复位阶段临时关闭TIM8从模式，防止TIM4 EGR=UG产生的TRGO
     * 提前触发TIM8的SMS=TRIGGER置位CEN，破坏启动相位同步 */
    uint32_t smcr_save = tim_dma->SMCR;
    tim_dma->SMCR &= ~TIM_SMCR_SMS;

    /* mkx 2026-03-12: 复位TIM4——UG装载影子寄存器，CNT预置到ARR使首tick立即溢出 */
    tim_clk->EGR = TIM_EGR_UG;
    tim_clk->CNT = tim_clk->ARR;
    tim_clk->SR = 0U;

    /* mkx 2026-03-13: 复位TIM8——UG装载影子寄存器，CNT预置到ARR，
     * 使TIM4首个TRGO到来后首个TIM8计数tick立即产生UPDATE/CC1 DMA请求 */
    tim_dma->EGR = TIM_EGR_UG;
    tim_dma->CNT = tim_dma->ARR;
    tim_dma->SR = 0U;

    /* mkx 2026-03-13: 恢复TIM8从模式，重新等待TIM4 TRGO触发启动 */
    tim_dma->SMCR = smcr_save;

    /* mkx 2026-03-12: 启动顺序严格按依赖链：
     * 1. 使能DMA2 Stream（等待触发）
     * 2. 使能TIM8 DMA请求（不设CEN，触发模式由TIM4 TRGO自动启动）
     * 3. 使能TIM4 PWM输出+计数器（首次溢出产生TRGO，硬件自动置位TIM8 CEN） */
    sync_stream->CR |= DMA_SxCR_EN;
    xy_stream->CR |= DMA_SxCR_EN;

    tim_dma->DIER |= (TIM_DIER_UDE | TIM_DIER_CC1DE);

    TIM_CCxChannelCmd(tim_clk, XY2_CLK_TIMER_CHANNEL, TIM_CCx_ENABLE);
    tim_clk->CR1 |= TIM_CR1_CEN;

    s_ctx.running = 1U;
    return HAL_OK;
}

/*
 * 函数: XY2_Stop
 * 说明: 停止XY2-100数据发送，关闭TIM4+TIM8+DMA2链路并恢复空闲态
 * 作者: mkx, 2026-03-12
 */
HAL_StatusTypeDef XY2_Stop(void)
{
    TIM_TypeDef* tim_clk;
    TIM_TypeDef* tim_dma;
    DMA_Stream_TypeDef* sync_stream;
    DMA_Stream_TypeDef* xy_stream;

    if (s_ctx.running == 0U)
    {
        return HAL_OK;
    }

    tim_clk = XY2_CLK_TIMER_INSTANCE;
    tim_dma = XY2_DMA_TIMER_INSTANCE;
    sync_stream = (DMA_Stream_TypeDef*)s_dma_sync.Instance;
    xy_stream = (DMA_Stream_TypeDef*)s_dma_xy.Instance;

    /* mkx 2026-03-12: 先切断DMA请求源(TIM8)，再停止时钟源(TIM4) */
    tim_dma->DIER &= ~(TIM_DIER_UDE | TIM_DIER_CC1DE);
    tim_clk->CR1 &= ~TIM_CR1_CEN;
    TIM_CCxChannelCmd(tim_clk, XY2_CLK_TIMER_CHANNEL, TIM_CCx_DISABLE);
    tim_dma->CR1 &= ~TIM_CR1_CEN;

    HAL_StatusTypeDef sync_result = XY2_DisableDMAStream(sync_stream);
    HAL_StatusTypeDef xy_result = XY2_DisableDMAStream(xy_stream);
    XY2_ClearDMAFlags();
    tim_clk->SR = 0U;
    tim_dma->SR = 0U;

    XY2_SetDataIdle();
    s_ctx.running = 0U;

    if ((sync_result != HAL_OK) || (xy_result != HAL_OK))
    {
        return HAL_TIMEOUT;
    }
    return HAL_OK;
}

/*
 * 函数: XY2_UpdatePosition
 * 说明: 更新XY坐标（范围±16384），同步更新DMA双缓冲查找表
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
 * 说明: 基于DMA CT位识别非活跃半区，在安全窗口内更新DBM双缓冲
 * 作者: mkx, 2026-03-12
 */
HAL_StatusTypeDef XY2_UpdateFrame(const XY2_Frame* frame)
{
    XY2_Frame normalized = {0};
    DMA_Stream_TypeDef* xy_stream;
    uint32_t ct;

    if ((frame == NULL) || (s_ctx.initialized == 0U))
    {
        return HAL_ERROR;
    }

    normalized = XY2_NormalizeFrame(frame);
    xy_stream = (DMA_Stream_TypeDef*)s_dma_xy.Instance;

    if (s_ctx.running == 0U)
    {
        /* mkx 2026-03-12: SYNC buffer在Init阶段已构建，仅更新XY数据 */
        XY2_BuildXYBsrr(s_ctx.xy_bsrr_a, &normalized);
        XY2_BuildXYBsrr(s_ctx.xy_bsrr_b, &normalized);
        s_ctx.active_frame = normalized;
        return HAL_OK;
    }

    /* mkx 2026-03-12: XY与SYNC是两条独立DMA链路，更新XY双缓冲时只能依据xy_stream自己的CT/NDTR判定inactive buffer。 */
    /* Phase 1: 等待XY流进入下一次帧边界，确保随后可用完整帧时间改写非活跃半区。 */
    ct = xy_stream->CR & DMA_SxCR_CT;
    if (XY2_WaitForDMACTFlip(xy_stream, ct) != HAL_OK)
    {
        return HAL_TIMEOUT;
    }

    /* Phase 2: 等待XY流离开帧边界附近，再改写其inactive buffer。 */
    if (XY2_WaitForDMASafeWindow(xy_stream) != HAL_OK)
    {
        return HAL_TIMEOUT;
    }

    /* Phase 3: 重新采样XY当前活跃半区，并写入对应的非活跃半区。 */
    ct = xy_stream->CR & DMA_SxCR_CT;
    XY2_BuildInactiveXYBuffer(ct, &normalized);

    /* Phase 4: 等待XY流切换到刚写入的缓冲区，确认新帧已开始发送。 */
    if (XY2_WaitForDMACTFlip(xy_stream, ct) != HAL_OK)
    {
        return HAL_TIMEOUT;
    }

    /* Phase 5: 再等待一个XY安全窗口，为更新另一半缓冲区留出完整帧时间。 */
    if (XY2_WaitForDMASafeWindow(xy_stream) != HAL_OK)
    {
        return HAL_TIMEOUT;
    }

    /* Phase 6: 重新采样当前活跃半区，更新另一半非活跃缓冲区。 */
    ct = xy_stream->CR & DMA_SxCR_CT;
    XY2_BuildInactiveXYBuffer(ct, &normalized);

    s_ctx.active_frame = normalized;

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
