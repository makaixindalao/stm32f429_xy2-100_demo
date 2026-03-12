# mkx 2026-03-11：OpenOCD TCL 脚本 - 验证 STM32F429 时钟配置及 HAL_Delay 精度
# 用法：openocd -f openocd.cfg -f test_clock.tcl

# STM32F4 RCC 寄存器地址
set RCC_CR       0x40023800
set RCC_PLLCFGR  0x40023804
set RCC_CFGR     0x40023808

# SysTick 寄存器地址
set SYST_CSR     0xE000E010
set SYST_RVR     0xE000E014
set SYST_CVR     0xE000E018

# uwTick 变量地址（从 ELF 符号表获取）
set UWTICK_ADDR  0x20000078

# HSI 频率
set HSI_HZ       16000000

puts "============================================"
puts "  STM32F429 时钟配置验证"
puts "============================================"

# --- 1. 读取 RCC 寄存器 ---
set cr_val   [read_memory $RCC_CR 32 1]
set pll_val  [read_memory $RCC_PLLCFGR 32 1]
set cfgr_val [read_memory $RCC_CFGR 32 1]

puts ""
puts "【RCC 寄存器原始值】"
puts [format "  RCC_CR      = 0x%08X" $cr_val]
puts [format "  RCC_PLLCFGR = 0x%08X" $pll_val]
puts [format "  RCC_CFGR    = 0x%08X" $cfgr_val]

# --- 2. 解析 PLL 配置 ---
set pllm [expr {$pll_val & 0x3F}]
set plln [expr {($pll_val >> 6) & 0x1FF}]
set pllp_bits [expr {($pll_val >> 16) & 0x3}]
set pllp [expr {($pllp_bits + 1) * 2}]
set pllq [expr {($pll_val >> 24) & 0xF}]
set pllsrc [expr {($pll_val >> 22) & 0x1}]

puts ""
puts "【PLL 配置解析】"
puts "  PLL 输入源 = [expr {$pllsrc ? \"HSE\" : \"HSI\"}]"
puts "  PLLM = $pllm"
puts "  PLLN = $plln"
puts "  PLLP = $pllp"
puts "  PLLQ = $pllq"

# --- 3. 计算时钟频率 ---
if {$pllsrc == 0} {
    set pll_input $HSI_HZ
} else {
    set pll_input 8000000
}

set vco_input [expr {$pll_input / $pllm}]
set vco_output [expr {$vco_input * $plln}]
set pll_clk [expr {$vco_output / $pllp}]

# 解析 SWS（系统时钟切换状态）
set sws [expr {($cfgr_val >> 2) & 0x3}]
switch $sws {
    0 { set sysclk_src "HSI"; set sysclk_hz $HSI_HZ }
    1 { set sysclk_src "HSE"; set sysclk_hz 8000000 }
    2 { set sysclk_src "PLL"; set sysclk_hz $pll_clk }
    3 { set sysclk_src "未知"; set sysclk_hz 0 }
}

# 解析 AHB/APB 分频
set hpre [expr {($cfgr_val >> 4) & 0xF}]
set ppre1 [expr {($cfgr_val >> 10) & 0x7}]
set ppre2 [expr {($cfgr_val >> 13) & 0x7}]

# AHB 分频系数
if {$hpre < 8} {
    set ahb_div 1
} else {
    set ahb_div [expr {1 << ($hpre - 7)}]
}

# APB1 分频系数
if {$ppre1 < 4} {
    set apb1_div 1
} else {
    set apb1_div [expr {1 << ($ppre1 - 3)}]
}

# APB2 分频系数
if {$ppre2 < 4} {
    set apb2_div 1
} else {
    set apb2_div [expr {1 << ($ppre2 - 3)}]
}

set hclk [expr {$sysclk_hz / $ahb_div}]
set apb1_clk [expr {$hclk / $apb1_div}]
set apb2_clk [expr {$hclk / $apb2_div}]

# APB Timer 时钟：如果 APB 分频 > 1，Timer 时钟 = APBx * 2
if {$apb1_div > 1} {
    set apb1_tim_clk [expr {$apb1_clk * 2}]
} else {
    set apb1_tim_clk $apb1_clk
}

puts ""
puts "【时钟频率计算结果】"
puts "  VCO 输入  = [expr {$vco_input / 1000000}] MHz"
puts "  VCO 输出  = [expr {$vco_output / 1000000}] MHz"
puts "  PLL 输出  = [expr {$pll_clk / 1000000}] MHz"
puts ""
puts "  系统时钟源 = $sysclk_src"
puts "  SYSCLK    = [expr {$sysclk_hz / 1000000}] MHz"
puts "  HCLK(AHB) = [expr {$hclk / 1000000}] MHz (DIV$ahb_div)"
puts "  APB1      = [expr {$apb1_clk / 1000000}] MHz (DIV$apb1_div)"
puts "  APB1 Timer= [expr {$apb1_tim_clk / 1000000}] MHz"
puts "  APB2      = [expr {$apb2_clk / 1000000}] MHz (DIV$apb2_div)"

# --- 4. 验证 PLL 锁定状态 ---
set pll_rdy [expr {($cr_val >> 25) & 0x1}]
set pll_on  [expr {($cr_val >> 24) & 0x1}]

puts ""
puts "【PLL 状态】"
puts "  PLL ON  = $pll_on"
puts "  PLL RDY = $pll_rdy"
if {$pll_rdy == 1} {
    puts "  ✓ PLL 已锁定，时钟稳定"
} else {
    puts "  ✗ PLL 未锁定！时钟可能不稳定"
}

# --- 5. 验证 SysTick 配置 ---
set syst_csr [read_memory $SYST_CSR 32 1]
set syst_rvr [read_memory $SYST_RVR 32 1]

puts ""
puts "【SysTick 配置】"
puts [format "  CSR = 0x%08X" $syst_csr]
puts [format "  RVR(RELOAD) = %d" $syst_rvr]
set expected_reload [expr {$hclk / 1000 - 1}]
puts "  期望 RELOAD = $expected_reload (HCLK/1000-1 for 1ms tick)"
if {$syst_rvr == $expected_reload} {
    puts "  ✓ SysTick 重载值正确，1ms 中断间隔"
} else {
    puts "  ✗ SysTick 重载值不匹配！HAL_Delay 定时可能不准"
    puts "    实际 tick 周期 = [format "%.3f" [expr {($syst_rvr + 1.0) / $hclk * 1000}]] ms"
}

# --- 6. 验证 HAL_Delay(1000) 精度 ---
puts ""
puts "【HAL_Delay 精度测试】"
puts "  读取 uwTick 变量 (地址 0x20000078)..."

# 第一次采样
set tick1 [read_memory $UWTICK_ADDR 32 1]
puts "  第 1 次采样: uwTick = $tick1"

# 等待约 2 秒（主机侧）
puts "  等待 2 秒（主机侧计时）..."
after 2000

# 第二次采样
set tick2 [read_memory $UWTICK_ADDR 32 1]
puts "  第 2 次采样: uwTick = $tick2"

set tick_diff [expr {$tick2 - $tick1}]
set error_pct [format "%.2f" [expr {abs($tick_diff - 2000.0) / 2000.0 * 100}]]

puts ""
puts "  uwTick 差值  = $tick_diff (期望 ~2000)"
puts "  偏差百分比   = ${error_pct}%"

if {$tick_diff >= 1950 && $tick_diff <= 2050} {
    puts "  ✓ HAL_Delay 定时精度正常（误差 < 2.5%）"
} elseif {$tick_diff == 0} {
    puts "  ✗ uwTick 未递增！SysTick 中断可能未启用"
} else {
    puts "  ✗ HAL_Delay 定时偏差较大，请检查时钟配置"
}

puts ""
puts "============================================"
puts "  测试完成"
puts "============================================"

shutdown
