# XY2-100 振镜驱动 Demo

基于 STM32F429IGTx 的 XY2-100 振镜控制协议驱动演示程序。

## 硬件平台

- MCU: STM32F429IGTx (Cortex-M4, 180MHz)
- 调试器: ST-Link V2 (SWD)
- 差分线驱动: AM26LV31 (发送) / AM26LV32 (接收)

## 引脚分配

| 信号 | 引脚 | 说明 |
|------|------|------|
| CLK  | PD15 | TIM4_CH4 输出 2MHz 时钟 |
| SYNC | PD14 | 帧同步信号 |
| X    | PB15 | X轴数据 |
| Y    | PB14 | Y轴数据 |
| EN_32G  | PD8  | AM26LV32 接收器使能 (高有效) |
| EN_32G̅ | PD10 | AM26LV32 接收器使能 (低有效) |
| EN_31   | PD12 | AM26LV31 驱动器使能 (高有效) |
| EN_31G̅ | PD13 | AM26LV31 驱动器使能 (低有效) |

## 构建

### GCC + Makefile

```bash
# 编译（需要 arm-none-eabi-gcc 工具链）
make

# 烧录（需要 OpenOCD + ST-Link）
make flash

# 清理
make clean
```

默认工具链路径 `/Users/kaixin/arm-gnu-toolchain/bin`，可通过 `GCC_PATH` 覆盖：

```bash
make GCC_PATH=/path/to/toolchain/bin
```

### Keil MDK-ARM

打开 `MDK-ARM/xy2_test.uvprojx` 工程文件。

## 调试

```bash
# 启动 OpenOCD GDB server
make debug

# 另开终端，连接 GDB
make gdb
```

## 项目结构

```
Core/
├── Inc/          # 头文件 (main.h, xy2_100.h)
└── Src/          # 源文件 (main.c, xy2_100.c)
Drivers/          # STM32 HAL 驱动库
MDK-ARM/          # Keil 工程文件
Makefile          # GCC 构建脚本
openocd.cfg       # OpenOCD 调试配置
xy2_test.ioc      # STM32CubeMX 工程文件
```

## XY2-100 协议

- 帧格式: 3位控制字 + 16位坐标数据 + 1位奇偶校验 = 20位
- 时钟频率: 2MHz
- 坐标范围: -16384 ~ +16384
- TIM4 中断逐位输出 SYNC / X / Y 数据
