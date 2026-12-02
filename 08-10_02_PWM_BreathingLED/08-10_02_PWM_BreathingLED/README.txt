# 实验3 PWM调光与按键控制呼吸灯

工程名称：`08-10_02_PWM_BreathingLED`（按实验要求命名）

## 编译与下载
- Keil 打开 `MDK-ARM\BreathingLED.uvprojx`，F7 编译（已验证 0 Error, 0 Warning）
- Debug：CMSIS-DAP / SWD；Flash 算法 STM32F4 512 KB @0x08000000

## 接线
- LED：PF6 = TIM10_CH1（AF3，低有效）
- K1：PE0，P8 的 2、3 脚短接（单键接地，1 脚不接）

## 功能
- K1 循环切换：常亮 → 闪烁 → 呼吸（上电默认常亮）
- EXTI 回调只置候选标志；主循环 1 ms 采样、20 ms 消抖、按住只切换一次
- TIM6 提供 1 ms 应用节拍；灯效在主循环非阻塞更新

## 呼吸周期 2 s / 4 s
- 基础版（默认）：`BREATH_PERIOD_MS = 2000`（Core/Src/main.c）
- 4 s 验证版：把 `BREATH_PERIOD_MS` 改成 `4000`，重新编译下载。只改呼吸速度，不影响 10 kHz PWM。

## 固定占空比测试
把 `FIXED_DUTY_TEST` 改为 1，`FIXED_CCR` 设为 0 / 200 / 400 / 800 分别观察熄灭/较暗/中等/常亮；测完改回 0。

## 计算速查
- TIM6：84 MHz / 84 / 1000 = 1 kHz（1 ms）
- TIM10 PWM：168 MHz / 21 / 800 = 10 kHz（100 μs）
- 有效低电平占空比 = CCR1 / 800（200→25%，400→50%，800→100%）
- 仪器高电平占空比 = 1 − CCR1/800（互补）

详细计算、测试记录、思考题见 `实验报告.md`。
