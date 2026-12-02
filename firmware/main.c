/**
 * @file    main_proteus.c
 * @brief   温度闭环控制（STM32F103C8）—— Proteus 仿真专用版本
 *
 * 相对 main_no_cmsis.c 的改动：
 *   1) 时钟：HSE 起振带超时，超时自动退回 HSI 8MHz（Proteus 里 HSE 未必起振）
 *   2) ADC：上电后等 tSTAB，复位/启动校准都带超时，不会死等 CAL 位
 *   3) ADC：软件触发补上 EXTTRIG + EXTSEL=SWSTART（STM32F1 必须，否则 EOC 永不置位）
 *   4) 串口/定时器/SysTick 全部按实际主频计算，8MHz 和 72MHz 都能跑
 *
 * 引脚：PA0 = ADC 输入（电位器滑片），PA5 = PWM 输出，PA9/PA10 = USART1
 *
 * 关于 PWM：Proteus 的 STM32F103 模型不会把 TIM2_CH1 的复用输出送到 PA5
 * 引脚（实测引脚一直是低电平，LED 不亮），所以默认用 USE_SOFT_PWM=1，
 * 由 SysTick 在 GPIO 上做 10 档软件 PWM（100Hz）。实物板子把
 * USE_SOFT_PWM 改回 0，即恢复 TIM2 硬件 PWM。
 */

#include <stdint.h>

#include "modbus_rtu.h"

#define REG32(addr)   (*(volatile uint32_t *)(addr))

/* RCC */
#define RCC_BASE        0x40021000UL
#define RCC_CR          REG32(RCC_BASE + 0x00)
#define RCC_CFGR        REG32(RCC_BASE + 0x04)
#define RCC_APB2ENR     REG32(RCC_BASE + 0x18)
#define RCC_APB1ENR     REG32(RCC_BASE + 0x1C)

/* FLASH */
#define FLASH_ACR       REG32(0x40022000UL)

/* GPIOA */
#define GPIOA_BASE      0x40010800UL
#define GPIOA_CRL       REG32(GPIOA_BASE + 0x00)
#define GPIOA_CRH       REG32(GPIOA_BASE + 0x04)
#define GPIOA_ODR       REG32(GPIOA_BASE + 0x0C)
#define GPIOA_BSRR      REG32(GPIOA_BASE + 0x10)

/* USART1 */
#define USART1_BASE     0x40013800UL
#define USART1_SR       REG32(USART1_BASE + 0x00)
#define USART1_DR       REG32(USART1_BASE + 0x04)
#define USART1_BRR      REG32(USART1_BASE + 0x08)
#define USART1_CR1      REG32(USART1_BASE + 0x0C)

/* ADC1 */
#define ADC1_BASE       0x40012400UL
#define ADC1_SR         REG32(ADC1_BASE + 0x00)
#define ADC1_CR1        REG32(ADC1_BASE + 0x04)
#define ADC1_CR2        REG32(ADC1_BASE + 0x08)
#define ADC1_SMPR2      REG32(ADC1_BASE + 0x10)
#define ADC1_SQR1       REG32(ADC1_BASE + 0x2C)
#define ADC1_SQR3       REG32(ADC1_BASE + 0x34)
#define ADC1_DR         REG32(ADC1_BASE + 0x4C)

/* TIM2 */
#define TIM2_BASE       0x40000000UL
#define TIM2_CR1        REG32(TIM2_BASE + 0x00)
#define TIM2_EGR        REG32(TIM2_BASE + 0x14)
#define TIM2_CCMR1      REG32(TIM2_BASE + 0x18)
#define TIM2_CCER       REG32(TIM2_BASE + 0x20)
#define TIM2_PSC        REG32(TIM2_BASE + 0x28)
#define TIM2_ARR        REG32(TIM2_BASE + 0x2C)
#define TIM2_CCR1       REG32(TIM2_BASE + 0x34)

/* SysTick */
#define SYSTICK_CTRL    REG32(0xE000E010UL)

/* NVIC（Cortex-M3 内核外设） */
#define NVIC_ISER1      REG32(0xE000E104UL)
#define USART1_IRQn     37UL
#define SYSTICK_LOAD    REG32(0xE000E014UL)
#define SYSTICK_VAL     REG32(0xE000E018UL)

#define TEMP_SET_POINT   60.0f
#define ADC_MAX          4095.0f
#define TEMP_MAX         100.0f
#define PWM_PERIOD       1000

/* 1 = 用外部 8MHz 晶振 ×9 跑到 72MHz；0 = 只用内部 HSI 8MHz
 * Proteus 仿真建议保持 0：不依赖 HSE 是否起振，串口/定时器全部按 8MHz 算 */
#define USE_HSE          0

/* 1 = 软件 PWM（PA5 当普通 GPIO，SysTick 里翻转，10 档 100Hz）
 * 0 = 硬件 PWM（TIM2_CH1 → PA5，实物板子用这个）
 * Proteus 的 STM32 模型不驱动 TIM2 的复用输出，所以仿真用 1 */
#define USE_SOFT_PWM     1

/* ---- Modbus 保持寄存器映射（地址 = 数组下标） ---- */
enum {
    MB_REG_TEMP_X10 = 0,   /* RO  当前温度 ×10      */
    MB_REG_SET_X10  = 1,   /* RW  设定温度 ×10      */
    MB_REG_PWM_PCT  = 2,   /* RO  PWM 占空比 %      */
    MB_REG_KP_X10   = 3,   /* RW  Kp ×10            */
    MB_REG_KI_X10   = 4,   /* RW  Ki ×10            */
    MB_REG_KD_X10   = 5,   /* RW  Kd ×10            */
    MB_REG_ENABLE   = 6,   /* RW  0=停止 1=运行     */
    MB_REG_VERSION  = 7    /* RO  固件版本 0x0101   */
};

#define MB_SLAVE_ADDR   1
#define FW_VERSION      0x0101

static mb_t g_mb;

volatile uint32_t g_tick_ms = 0;
static   uint32_t g_sysclk  = 8000000UL;

#if USE_SOFT_PWM
static volatile uint32_t g_pwm_duty10 = 0;   /* 占空比档位 0~10 */
static volatile uint32_t g_pwm_phase  = 0;   /* 当前相位   0~9  */
#endif

void SysTick_Handler(void)
{
    g_tick_ms++;

#if USE_SOFT_PWM
    /* 软件 PWM：每 1ms 走一格，10 格 = 10ms = 100Hz，分辨率 10% */
    if (++g_pwm_phase >= 10UL) { g_pwm_phase = 0; }
    if (g_pwm_phase < g_pwm_duty10) { GPIOA_BSRR = (1UL << 5);  }   /* PA5 = 1 */
    else                            { GPIOA_BSRR = (1UL << 21); }   /* PA5 = 0 */
#endif
}

/* ============================================================
 *  时钟：先试 HSE×9=72MHz，起振失败就留在 HSI 8MHz
 * ============================================================ */
static uint32_t clock_init(void)
{
#if USE_HSE
    uint32_t guard;
    int      pll_ok = 0;

    /* ---- 尝试 HSE（8MHz 晶振）→ PLL ×9 = 72MHz ---- */
    RCC_CR |= (1UL << 16);
    for (guard = 0; !(RCC_CR & (1UL << 17)) && guard < 300000UL; guard++) { }

    if (RCC_CR & (1UL << 17))
    {
        FLASH_ACR = (1UL << 4) | 0x2UL;

        RCC_CFGR &= ~((3UL << 0)  | (0xFUL << 4) | (7UL << 8)
                    | (3UL << 14) | (1UL << 16) | (1UL << 17) | (0xFUL << 18));

        RCC_CFGR |= (1UL << 16)   /* PLLSRC = HSE        */
                  | (7UL << 18)   /* PLLMUL = ×9 → 72MHz */
                  | (4UL << 8)    /* APB1   = /2 → 36MHz */
                  | (2UL << 14);  /* ADCPRE = /6 → 12MHz */

        RCC_CR |= (1UL << 24);
        for (guard = 0; !(RCC_CR & (1UL << 25)) && guard < 300000UL; guard++) { }

        if (RCC_CR & (1UL << 25))
        {
            RCC_CFGR |= (2UL << 0);
            for (guard = 0; ((RCC_CFGR & (3UL << 2)) != (2UL << 2)) && guard < 300000UL; guard++) { }
            if ((RCC_CFGR & (3UL << 2)) == (2UL << 2)) { pll_ok = 1; }
        }
    }

    if (pll_ok)
    {
        g_sysclk = 72000000UL;
        return g_sysclk;
    }

    RCC_CFGR &= ~(3UL << 0);                       /* 切回 HSI */
    for (guard = 0; (RCC_CFGR & (3UL << 2)) && guard < 300000UL; guard++) { }
#endif

    /* ---- 默认：HSI 8MHz，无 PLL（仿真最稳） ---- */
    RCC_CFGR &= ~((3UL << 0) | (0xFUL << 4) | (7UL << 8) | (7UL << 11) | (3UL << 14));
    RCC_CFGR |=  (1UL << 14);                      /* ADCPRE = /2 → 4MHz */
    RCC_CR   &= ~(1UL << 24);                      /* PLL 关闭 */
    FLASH_ACR = 0;

    g_sysclk = 8000000UL;
    return g_sysclk;
}

/* ============================================================
 *  GPIO
 * ============================================================ */
static void gpio_init(void)
{
    RCC_APB2ENR |= (1UL << 2);                /* IOPAEN */

    GPIOA_CRL &= ~(0xFUL << 0);                                   /* PA0 模拟输入  */
#if USE_SOFT_PWM
    GPIOA_CRL = (GPIOA_CRL & ~(0xFUL << 20)) | (0x3UL << 20);     /* PA5 普通推挽输出 */
    GPIOA_BSRR = (1UL << 21);                                     /* 先输出低 */
#else
    GPIOA_CRL = (GPIOA_CRL & ~(0xFUL << 20)) | (0xBUL << 20);     /* PA5 复用推挽  */
#endif
    GPIOA_CRH = (GPIOA_CRH & ~(0xFUL << 4))  | (0xBUL << 4);      /* PA9 复用推挽  */
    GPIOA_CRH = (GPIOA_CRH & ~(0xFUL << 8))  | (0x4UL << 8);      /* PA10 浮空输入 */
}

/* ============================================================
 *  串口 USART1
 * ============================================================ */
static void uart_init(void)
{
    RCC_APB2ENR |= (1UL << 14);
    USART1_BRR = g_sysclk / 115200UL;         /* 72MHz→625, 8MHz→69 */
    USART1_CR1 = (1UL << 13)   /* UE  */
               | (1UL << 5)    /* RXNEIE：接收中断 */
               | (1UL << 3)    /* TE  */
               | (1UL << 2);   /* RE  */
    NVIC_ISER1 = (1UL << (USART1_IRQn - 32UL));
}

static void uart_send_char(char c)
{
    /* 等 TXE，但带兜底：个别仿真模型不置位也不至于卡死 */
    for (uint32_t g = 0; !(USART1_SR & (1UL << 7)) && (g < 1000000UL); g++) { }
    USART1_DR = (uint8_t)c;
}

static void uart_send_bytes(const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0; i < len; ++i) { uart_send_char((char)data[i]); }
}

/* USART1 接收中断：每个字节喂给 Modbus 从机 */
void USART1_Handler(void)
{
    if (USART1_SR & (1UL << 5)) {             /* RXNE */
        uint8_t b = (uint8_t)(USART1_DR & 0xFFUL);
        mb_feed(&g_mb, b, g_tick_ms);
    }
}

static void uart_send_str(const char *s)
{
    while (*s) { uart_send_char(*s++); }
}

static void uart_send_int(int32_t v)
{
    char buf[12];
    int i = 0;

    if (v < 0) { uart_send_char('-'); v = -v; }
    if (v == 0) { uart_send_char('0'); return; }

    while (v > 0 && i < 12) { buf[i++] = (char)('0' + (v % 10)); v /= 10; }
    while (i > 0) { uart_send_char(buf[--i]); }
}

static void uart_send_f1(float f)
{
    int32_t t = (int32_t)(f * 10.0f + (f >= 0.0f ? 0.5f : -0.5f));
    if (t < 0) { uart_send_char('-'); t = -t; }
    uart_send_int(t / 10);
    uart_send_char('.');
    uart_send_char((char)('0' + (t % 10)));
}

/* ============================================================
 *  ADC1（PA0 / 通道 0）
 * ============================================================ */
static void adc_init(void)
{
    RCC_APB2ENR |= (1UL << 9);                /* ADC1EN */

    ADC1_SQR1  = 0;                           /* 1 次转换 */
    ADC1_SQR3  = 0;                           /* 通道 0   */
    ADC1_SMPR2 = (ADC1_SMPR2 & ~(7UL << 0)) | (6UL << 0);  /* 71.5 周期 */

    ADC1_CR2 |= (1UL << 0);                   /* ADON */

    /* 上电稳定时间 tSTAB（≥14 个 ADC 时钟） */
    for (volatile uint32_t d = 0; d < 2000UL; d++) { }

    /* 复位校准：带超时，Proteus 模型不清该位也照样往下走 */
    ADC1_CR2 |= (1UL << 3);
    for (uint32_t g = 0; (ADC1_CR2 & (1UL << 3)) && (g < 100000UL); g++) { }

    /* 启动校准：带超时 */
    ADC1_CR2 |= (1UL << 2);
    for (uint32_t g = 0; (ADC1_CR2 & (1UL << 2)) && (g < 100000UL); g++) { }

    /* 软件触发规则通道：EXTSEL=111(SWSTART)，EXTTRIG=1 */
    ADC1_CR2 |= (7UL << 17);
    ADC1_CR2 |= (1UL << 20);
}

static uint16_t adc_read(void)
{
    ADC1_CR2 |= (1UL << 22);                  /* SWSTART */

    for (uint32_t g = 0; !(ADC1_SR & (1UL << 1)) && (g < 200000UL); g++) { }  /* 等 EOC */

    return (uint16_t)(ADC1_DR & 0x0FFFUL);
}

/* ============================================================
 *  TIM2 CH1 PWM（PA5，1kHz）
 * ============================================================ */
static void pwm_init(void)
{
#if USE_SOFT_PWM
    /* 软件 PWM：GPIO 已在 gpio_init 里配好，这里只需要把占空比清零 */
    g_pwm_duty10 = 0;
    g_pwm_phase  = 0;
    GPIOA_BSRR = (1UL << 21);
#else
    RCC_APB1ENR |= (1UL << 0);

    TIM2_PSC = (g_sysclk / 1000000UL) - 1UL;  /* 72MHz→71, 8MHz→7 → 1MHz */
    TIM2_ARR = PWM_PERIOD - 1;

    TIM2_CCMR1 = (TIM2_CCMR1 & ~(7UL << 4)) | (6UL << 4) | (1UL << 3);
    TIM2_CCER |= (1UL << 0);
    TIM2_CCR1  = 0;

    TIM2_EGR |= (1UL << 0);
    TIM2_CR1 |= (1UL << 0);
#endif
}

static void pwm_set_duty(float percent)
{
    if (percent < 0.0f)   { percent = 0.0f; }
    if (percent > 100.0f) { percent = 100.0f; }

#if USE_SOFT_PWM
    g_pwm_duty10 = (uint32_t)((percent + 5.0f) / 10.0f);   /* 0~10 档，四舍五入 */
#else
    TIM2_CCR1 = (uint32_t)(percent / 100.0f * (float)PWM_PERIOD);
#endif
}

/* ============================================================
 *  增量式 PID
 * ============================================================ */
typedef struct {
    float kp, ki, kd;
    float target;
    float err, err_last, err_prev;
    float output;
    float out_min, out_max;
} PID_t;

static PID_t g_pid;

static void pid_init(PID_t *p, float kp, float ki, float kd,
                     float target, float out_min, float out_max)
{
    p->kp = kp; p->ki = ki; p->kd = kd;
    p->target = target;
    p->err = p->err_last = p->err_prev = 0.0f;
    p->output = 0.0f;
    p->out_min = out_min;
    p->out_max = out_max;
}

static float pid_calc(PID_t *p, float measure)
{
    float delta;

    p->err = p->target - measure;

    delta = p->kp * (p->err - p->err_last)
          + p->ki * p->err
          + p->kd * (p->err - 2.0f * p->err_last + p->err_prev);

    p->output += delta;

    if (p->output > p->out_max)      { p->output = p->out_max; }
    else if (p->output < p->out_min) { p->output = p->out_min; }

    p->err_prev = p->err_last;
    p->err_last = p->err;

    return p->output;
}

/* ============================================================
 *  主函数
 * ============================================================ */
int main(void)
{
    clock_init();
    gpio_init();
    uart_init();
    adc_init();
    pwm_init();

    SYSTICK_LOAD = (g_sysclk / 1000UL) - 1UL;
    SYSTICK_VAL  = 0;
    SYSTICK_CTRL = (1UL << 2) | (1UL << 1) | (1UL << 0);

    pid_init(&g_pid, 6.0f, 0.4f, 0.2f, TEMP_SET_POINT, 0.0f, 100.0f);

    /* Modbus 从机：地址 1，默认寄存器值 */
    mb_init(&g_mb, MB_SLAVE_ADDR);
    g_mb.regs[MB_REG_SET_X10] = (uint16_t)(TEMP_SET_POINT * 10.0f);
    g_mb.regs[MB_REG_KP_X10]  = 60;    /* Kp = 6.0  */
    g_mb.regs[MB_REG_KI_X10]  = 4;     /* Ki = 0.4  */
    g_mb.regs[MB_REG_KD_X10]  = 2;     /* Kd = 0.2  */
    g_mb.regs[MB_REG_ENABLE]  = 1;
    g_mb.regs[MB_REG_VERSION] = FW_VERSION;

    uart_send_str("\r\n=== Temp Loop Control Ready ===\r\n");

    uint32_t last = 0;

    while (1)
    {
        /* ---- Modbus：随时响应主站，最坏延迟 = 帧间隔 5ms ---- */
        uint16_t rx;
        USART1_CR1 &= ~(1UL << 5);            /* 处理期间关 RXNE，避免与 ISR 抢缓冲 */
        rx = mb_poll(&g_mb, g_tick_ms);
        USART1_CR1 |=  (1UL << 5);
        if (rx > 0) { uart_send_bytes(g_mb.tx, rx); }

        if ((g_tick_ms - last) >= 200UL)
        {
            last = g_tick_ms;

            /* 主站可以随时改设定值和 PID 参数 */
            g_pid.target = (float)g_mb.regs[MB_REG_SET_X10] / 10.0f;
            g_pid.kp     = (float)g_mb.regs[MB_REG_KP_X10]  / 10.0f;
            g_pid.ki     = (float)g_mb.regs[MB_REG_KI_X10]  / 10.0f;
            g_pid.kd     = (float)g_mb.regs[MB_REG_KD_X10]  / 10.0f;
            uint8_t enabled = (g_mb.regs[MB_REG_ENABLE] != 0);

            uint16_t adc  = adc_read();
            float    temp = (float)adc / ADC_MAX * TEMP_MAX;
            float    out  = enabled ? pid_calc(&g_pid, temp) : 0.0f;

            pwm_set_duty(out);

            g_mb.regs[MB_REG_TEMP_X10] = (uint16_t)(temp * 10.0f + 0.5f);
            g_mb.regs[MB_REG_PWM_PCT]  = (uint16_t)(out + 0.5f);

            uart_send_str("T=");
            uart_send_f1(temp);
            uart_send_str("C  SET=");
            uart_send_f1(g_pid.target);
            uart_send_str("C  PWM=");
            uart_send_int((int32_t)(out + 0.5f));
            uart_send_str("%\r\n");
        }
    }
}

/* ============================================================
 *  CubeIDE 工程的启动文件会调用 SystemInit()，这里给个空实现。
 *  （本文件的时钟全部在 clock_init() 里用寄存器配置）
 * ============================================================ */
void SystemInit(void)
{
}