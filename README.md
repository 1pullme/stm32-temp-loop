# STM32 温度闭环控制系统（寄存器级 · PID · Modbus RTU）

基于 **STM32F103C8（Cortex-M3）** 的恒温闭环演示：ADC 采集"温度"，增量式 PID 计算输出，PWM 驱动加热负载，串口实时回传。

**不依赖 HAL / CMSIS / CubeMX**，全部寄存器级配置，用一份启动文件 + 链接脚本 + 两个 C 文件，可直接用 `arm-none-eabi-gcc` 编译。

除了本地闭环，固件还实现了 **Modbus RTU 从机**（0x03 / 0x06 / 0x10），上位机可以远程读温度、改设定值、在线整定 PID 参数。

```
电位器(模拟温度) ──ADC──> STM32F103C8 ──PWM──> LED(模拟加热)
                            │
                       增量式 PID
                            │
                       USART1 115200 ──> 每 200ms 输出一行
```

## 硬件与接线

| STM32 引脚 | 接到哪里 | 说明 |
|---|---|---|
| PA0 | 电位器中间滑片 | ADC1_IN0，0~3.3V 映射为 0~100℃ |
| PA5 | 220Ω 电阻 → LED 正极，LED 负极 → GND | PWM 输出（占空比 = 加热功率） |
| PA9 | 虚拟终端 / USB-TTL 的 RXD | USART1_TX |
| PA10 | 虚拟终端 / USB-TTL 的 TXD | USART1_RX |
| BOOT0 | GND | 从 Flash 启动 |
| VDDA / VSSA | 3.3V / GND | 模拟电源 |

> 电位器两端分别接 VCC 与 GND，滑片接 PA0。

## 软件结构

| 模块 | 内容 |
|---|---|
| `clock_init()` | HSE 8MHz × PLL9 = 72MHz；带超时回退 HSI 8MHz，两种主频都能跑 |
| `gpio_init()` | PA0 模拟输入，PA5 PWM 输出，PA9/PA10 复用串口 |
| `adc_init()` / `adc_read()` | ADC1 通道 0，单次转换，软件触发 |
| `pwm_init()` / `pwm_set_duty()` | TIM2_CH1 输出 1kHz PWM（PSC=71，ARR=999） |
| `uart_init()` / `uart_send_*()` | USART1 115200 8N1，自写格式化函数，不依赖 printf |
| `pid_calc()` | 增量式 PID（Kp=6 / Ki=0.4 / Kd=0.2，输出限幅 0~100%） |

## 关键实现点

- **时钟树手算**：72MHz → APB1 36MHz → TIM2 时钟 72MHz，`PSC=71` 得 1MHz，`ARR=999` 得 1kHz PWM；USART1 的 `BRR = 72MHz / 115200 = 625`。所有分频都按实际主频动态计算，因此切到 HSI 8MHz 时串口与 PWM 频率依然正确。
- **不用 printf**：newlib 的格式化会带来十几 KB 体积和重定向配置，这里自己实现了 `uart_send_int` / `uart_send_f1`，整包固件只有 **3.4KB**，无动态内存分配。
- **增量式 PID**：输出是"增量"叠加，天然带积分作用，切换设定值时无冲击；输出限幅在 0~100%。

## Modbus RTU 从机

从机地址 `1`，115200 8N1，功能码：

| 功能码 | 说明 |
|---|---|
| 0x03 | 读保持寄存器（1~125 个） |
| 0x06 | 写单个寄存器 |
| 0x10 | 写多个寄存器 |

寄存器映射（地址即数组下标）：

| 地址 | 名称 | 权限 | 说明 |
|---|---|---|---|
| 0x0000 | `TEMP_x10` | R | 当前温度 ×10（500 = 50.0℃） |
| 0x0001 | `SET_x10` | R/W | 设定温度 ×10 |
| 0x0002 | `PWM_pct` | R | 当前 PWM 占空比（%） |
| 0x0003 | `KP_x10` | R/W | Kp ×10 |
| 0x0004 | `KI_x10` | R/W | Ki ×10 |
| 0x0005 | `KD_x10` | R/W | Kd ×10 |
| 0x0006 | `ENABLE` | R/W | 0 = 停止加热，1 = 运行 |
| 0x0007 | `VERSION` | R | 固件版本 0x0101 |

异常响应遵循标准：非法功能码 `01`、非法地址 `02`、非法数据值 `03`；CRC 错误的帧直接丢弃、不回包。

实现要点：

- 协议层与硬件解耦（`modbus_rtu.c` 只做收发字节 + 计时），可以在 PC 上单元测试；
- 接收走 **USART1 接收中断**，主循环用"帧间隔 5ms"判定一帧结束（3.5 字符时间在 115200 下约 0.3ms，留足余量）；
- 主循环处理期间临时关闭 `RXNEIE`，避免与中断抢缓冲区。

### 怎么测（不需要硬件）

1. 用虚拟串口（VSPD）把 Proteus 的 `COMPIM` 和电脑串口配对，或直接用 USB-TTL；
2. 跑自带的主站脚本：

```bash
python tools/modbus_master.py --port COM5 --read 0 8
python tools/modbus_master.py --port COM5 --write 1 650    # 设定 65.0℃
python tools/modbus_master.py --port COM5 --monitor        # 持续轮询
```

### 协议层单元测试（PC 上跑）

```bash
gcc -std=c99 -O2 -Wall -Wextra -I firmware firmware/modbus_rtu.c tests/test_modbus.c -o test_modbus
./test_modbus        # all modbus tests passed
```

覆盖：CRC 标准向量、读/写单寄存器、写多寄存器、非法地址/功能码异常、错误 CRC 丢弃、帧间隔判定，以及与 Python 主站生成的帧逐字节一致。

## 调试记录（真实踩坑）

### 1. 上电后串口一行都不输出

现象：烧录后终端全黑，连启动横幅都没有。

定位思路：串口一行都没有，说明程序没跑到 `main()` 的主循环，用"分段加打印 + 屏蔽外设"逐段排除，最终定位到 **3 个独立缺陷**：

| # | 问题 | 原因 | 修复 |
|---|---|---|---|
| 1 | ADC 校准永久卡死 | ADON 置位后未等 tSTAB（≥14 个 ADC 时钟）就启动校准，CAL 位一直不结束 | 上电后先延时，再启动校准，且对 CAL 轮询加超时 |
| 2 | 第一次读数永久卡死 | 软件触发只置了 SWSTART，漏配 **EXTTRIG** 与 **EXTSEL=SWSTART**（STM32F1 必须），EOC 永不置位 | 补 `ADC1_CR2 \|= (7<<17) \| (1<<20)` |
| 3 | HSE 起振死等 | `while(!(RCC_CR & HSERDY))` 无超时 | 改为带超时，失败回退 HSI 并重算分频 |

### 2. PWM 占空比 100%，但 LED 不亮

现象：串口打印 `PWM=100%`，但 LED 完全不亮，引脚电平指示恒为低。

排查过程：

1. 对比 `CCR1` 寄存器值与引脚电平 → 寄存器正确、引脚为低，说明 PWM 没送到引脚；
2. 打开 AFIO 时钟重试 → 无改善；
3. **对照实验**：把 PA5 改成普通 GPIO 直接输出高电平 → 引脚立刻变高、LED 点亮。

结论：**仿真模型不驱动 TIM2 的复用输出**，不是电路或代码问题。解决方案是把 PWM 改为 `SysTick` 驱动的 10 档软件 PWM（100Hz），并通过编译开关 `USE_SOFT_PWM` 保留硬件 PWM 路径——上真实板子时改回 0 即可。

```
#define USE_SOFT_PWM  1   /* 1=软件 PWM（仿真用） 0=TIM2 硬件 PWM（实物用） */
```

## 构建

需要一套裸机 ARM GCC 工具链（如 `gcc-arm-none-eabi`），无需 HAL / CubeMX：

```powershell
cd firmware
pwsh -File build.ps1 -Gcc "C:\path\to\arm-none-eabi-gcc.exe"
```

产物：`temp_loop.elf`、`temp_loop.hex`、`temp_loop.map`。

## 运行结果

```
=== Temp Loop Control Ready ===
T=34.0C  SET=60.0C  PWM=100%
T=34.0C  SET=60.0C  PWM=100%
...
T=60.0C  SET=60.0C  PWM=8%
```

- 温度远低于设定值时，PID 输出顶到 100%，LED 最亮；
- 温度接近/达到设定值时，占空比降到 8% 左右维持，LED 明显变暗。

> 本演示中温度由电位器手动给定，加热不会反过来影响"温度"，因此温度不会自动爬升到设定值——这是闭环演示的简化，不是控制逻辑问题。

## 目录结构

```
firmware/
  main.c                 应用逻辑（时钟/GPIO/ADC/PWM/USART/PID）
  modbus_rtu.c/.h        Modbus RTU 从机协议层（硬件无关）
  startup_stm32f103c8.s  最小启动文件（向量表 + 复位入口 + USART1 中断）
  stm32f103c8.ld         链接脚本（64K Flash / 20K RAM）
  build.ps1              编译脚本（gcc → elf → hex）
tests/
  test_modbus.c          Modbus 协议层单元测试（PC 上运行）
tools/
  modbus_master.py       极简 Modbus 主站（读/写/轮询/自检）
```

## 后续计划

- [ ] 加 FreeRTOS，把采样、控制、通信拆成三个任务
- [x] 加 Modbus RTU 从机，支持上位机读温度/写设定值
- [ ] 换成 NTC 热敏电阻 + 加热片做实物闭环，测超调与稳态误差

## License

MIT
