/* ============================================================================
 * 工具：ADC 电压表（STM32F103C8T6 寄存器版）
 * ----------------------------------------------------------------------------
 * 用途：没有万用表时，用它给 MT3608 升压模块把输出调到 5V。
 *
 * 用法：和 main_blink_test.c 一样，在 Keil 工程里【临时替换 main.c】：
 *        右键 main.c  -> Remove File
 *        右键 Source Group 1 -> Add Existing Files -> 选本文件
 *        （测完记得换回来）
 *
 * 接线（分压 + 共地，务必看清）：
 *
 *     被测电压 ──[R1]──┬──> PA1 (STM32)
 *                      │
 *                    [R2]
 *                      │
 *                     GND  ← 被测电源负极、STM32 GND、电池负极 全部接这里
 *
 *   默认 R1 = 10kΩ（色环 棕黑橙）、R2 = 3.3kΩ（色环 橙橙红）
 *   分压比 = (10+3.3)/3.3 = 4.03，所以 5V 到 PA1 上只有 1.24V，安全。
 *   用别的阻值也行，改下面 R1_OHM / R2_OHM 两个数即可。
 *
 * 三种读数方式（任选）：
 *   ① 板载 LED 按「整数伏特」闪烁：闪 5 下 = 约 5V，闪 3 下 = 约 3.3V
 *   ② Keil 调试（ST-Link）：View -> Watch 1，添加变量 g_mv（单位 mV）
 *   ③ 串口：PA9 接 USB-TTL 的 RX，115200，每 200ms 打印一次
 *
 * 自检建议（先做这一步再碰 MT3608）：
 *   把 R1 的输入端接到【蓝药丸自己的 3.3V 脚】，应该闪 3 下（串口约 3300mV）。
 *   这一步顺便校准了电阻误差：若显示 3150mV，说明偏小 5%，
 *   把 R1_OHM 按 3300/3150 的比例改大一点重新下载即可。
 *
 * ⚠️ 安全红线：PA1 是 3.3V 的 ADC 输入，分压比 4.03 时，
 *    被测电压超过约 13.3V 就会打坏 PA1。
 *    MT3608 出厂默认电位器位置常常在 12V 以上，
 *    【必须先把电位器逆时针拧到底，再上电】，然后慢慢往上调。
 * ==========================================================================*/

#include "stm32f10x.h"
#include <stdint.h>

/* ------------------- 只需要改这两个数：你实际用的分压电阻 ------------------- */
#define R1_OHM      10000u    /* 上电阻：被测电压 -> PA1 */
#define R2_OHM       3300u    /* 下电阻：PA1 -> GND     */

#define RATIO_X1000 (((R1_OHM) + (R2_OHM)) * 1000u / (R2_OHM))   /* 10k+3.3k -> 4030 */

#define UART_DEBUG  1         /* 1=从 PA9 打印(需要 USB-TTL)，0=只用 LED 看 */

#define ADC_FULL    4095u
#define N_AVG       16u       /* 每次平均 16 次采样 */

/* STM32F103 出厂烧在系统区的 VREFINT 校准值（VDDA=3.3V 时读到多少） */
#define VREFINT_CAL (*(volatile uint16_t *)0x1FFFF7BA)

/* ------------------------- 给 Keil Watch 窗口看的变量 ---------------------- */
volatile uint32_t g_ms        = 0;     /* 系统毫秒计数 */
volatile uint32_t g_adc_vref  = 0;     /* 内部基准通道的原始读数 */
volatile uint32_t g_adc_meas  = 0;     /* PA1 分压点的原始读数 */
volatile uint32_t g_vdda_mv   = 3300;  /* 实测的 3.3V 轨（VDDA），毫伏 */
volatile uint32_t g_node_mv   = 0;     /* 分压点电压，毫伏 */
volatile uint32_t g_mv        = 0;     /* 【被测电压】，毫伏 —— 主要看这个 */
volatile uint32_t g_blinks    = 0;     /* LED 一次要闪几下 = 整数伏特 */

/* -------------------------------------------------------------------------- */
/* 基础                                                                        */
/* -------------------------------------------------------------------------- */

static void delay_init(void)
{
    SysTick->LOAD = 72000u - 1u;   /* 72MHz / 72000 = 1ms */
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk |
                    SysTick_CTRL_ENABLE_Msk;
}

void SysTick_Handler(void)
{
    g_ms++;
}

#define LED_ON()   (GPIOC->BRR  = (1u << 13))   /* 低电平亮 */
#define LED_OFF()  (GPIOC->BSRR = (1u << 13))

static void gpio_init(void)
{
    RCC->APB2ENR |= (1u << 2) | (1u << 4);      /* IOPAEN(bit2) | IOPCEN(bit4) */

    GPIOA->CRL &= ~(0xFu << 4);                 /* PA1 -> 模拟输入(MODE=00,CNF=00) */

    GPIOC->CRH &= ~(0xFu << 20);                /* PC13 -> 推挽输出 2MHz */
    GPIOC->CRH |=  (0x2u << 20);
    LED_OFF();
}

/* -------------------------------------------------------------------------- */
/* ADC                                                                         */
/* -------------------------------------------------------------------------- */

static void adc_init(void)
{
    uint32_t i;

    RCC->APB2ENR |= (1u << 9);                              /* ADC1EN */
    RCC->CFGR = (RCC->CFGR & ~(3u << 14)) | (2u << 14);     /* ADCPRE = PCLK2/6 = 12MHz */

    ADC1->SMPR2 |= (7u << 3);     /* 通道 1 (PA1)：239.5 周期，源阻抗大也没问题 */
    ADC1->SMPR1 |= (7u << 21);    /* 通道 17 (VREFINT)：同上 */
    ADC1->SQR1   = 0u;            /* 规则序列长度 = 1 */

    ADC1->CR2 = (1u << 0);        /* ADON = 1，给 ADC 上电 */
    for (i = 0; i < 72000u; i++) { __NOP(); }   /* 等约 1ms 稳定 */

    ADC1->CR2 |= (1u << 3);                     /* RSTCAL：复位校准 */
    while (ADC1->CR2 & (1u << 3)) { }
    ADC1->CR2 |= (1u << 2);                     /* CAL：开始校准 */
    while (ADC1->CR2 & (1u << 2)) { }

    /* bit20 EXTTRIG=1，bit19:17 EXTSEL=111(软件触发)，bit23 TSVREFE=1(允许读 VREFINT) */
    ADC1->CR2 |= (1u << 20) | (7u << 17) | (1u << 23);
}

static uint16_t adc_read(uint8_t ch)
{
    ADC1->SQR3 = (uint32_t)ch;              /* 第一个转换的通道 */
    ADC1->CR2 |= (1u << 22);                /* SWSTART：启动一次转换 */
    while (!(ADC1->SR & (1u << 1))) { }     /* 等 EOC */
    return (uint16_t)(ADC1->DR & 0xFFFFu);  /* 读 DR 会清 EOC */
}

static uint32_t adc_avg(uint8_t ch)
{
    uint32_t i, sum = 0;
    for (i = 0; i < N_AVG; i++) { sum += adc_read(ch); }
    return sum / N_AVG;
}

/* -------------------------------------------------------------------------- */
/* 串口（可关）                                                                */
/* -------------------------------------------------------------------------- */

#if UART_DEBUG
static void uart_init(void)
{
    RCC->APB2ENR |= (1u << 14);             /* USART1EN */
    GPIOA->CRH &= ~(0xFu << 4);             /* PA9 -> 复用推挽 50MHz */
    GPIOA->CRH |=  (0xBu << 4);
    USART1->BRR = 0x271;                    /* 72MHz / 115200 */
    USART1->CR1 = (1u << 13) | (1u << 3);   /* UE | TE */
}

static void uart_putc(char c)
{
    while (!(USART1->SR & (1u << 7))) { }   /* 等 TXE */
    USART1->DR = (uint16_t)(uint8_t)c;
}

static void uart_puts(const char *s)
{
    while (*s) { uart_putc(*s++); }
}

static void uart_print_i(uint32_t v)
{
    char b[12];
    int i = 0;
    do { b[i++] = (char)('0' + (v % 10u)); v /= 10u; } while (v);
    while (i) { uart_putc(b[--i]); }
}
#endif

/* -------------------------------------------------------------------------- */
/* 主程序                                                                      */
/* -------------------------------------------------------------------------- */

int main(void)
{
    uint32_t last = 0;
    uint32_t t0   = 0;
    uint32_t idx  = 0;
    uint32_t phase = 0;      /* 0=间隔  1=亮  2=灭 */
    uint32_t n_blink;
    uint32_t vref, meas, node;

    gpio_init();
    delay_init();
    adc_init();
#if UART_DEBUG
    uart_init();
#endif

    while (1)
    {
        /* ---------------- 每 200ms 测一次 ---------------- */
        if ((g_ms - last) >= 200u)
        {
            last = g_ms;

            /* 1) 用内部基准反推真实的 3.3V 轨电压（VDDA），这样读数是绝对电压 */
            vref = adc_avg(17);
            g_adc_vref = vref;
            if (vref == 0u) { vref = 1u; }

            if (VREFINT_CAL != 0u && VREFINT_CAL != 0xFFFFu)
            {
                g_vdda_mv = (3300u * (uint32_t)VREFINT_CAL) / vref;
            }
            else
            {
                g_vdda_mv = (1200u * ADC_FULL) / vref;      /* 退化：按 1.20V 标称算 */
            }
            /* 结果离谱说明校准字有问题，回退到标称 3.3V */
            if (g_vdda_mv < 2000u || g_vdda_mv > 4000u) { g_vdda_mv = 3300u; }

            /* 2) 读 PA1 分压点，换算成被测电压 */
            meas = adc_avg(1);
            g_adc_meas = meas;
            g_node_mv  = (meas * g_vdda_mv) / ADC_FULL;
            g_mv       = (g_node_mv * RATIO_X1000) / 1000u;

            /* 3) 闪烁次数 = 四舍五入到整数伏特 */
            g_blinks = (g_mv + 500u) / 1000u;
            if (g_blinks > 15u) { g_blinks = 15u; }

#if UART_DEBUG
            uart_puts("Vout=");   uart_print_i(g_mv);      uart_puts("mV");
            uart_puts("  node="); uart_print_i(g_node_mv); uart_puts("mV");
            uart_puts("  vdda="); uart_print_i(g_vdda_mv); uart_puts("mV");
            uart_puts("  blinks="); uart_print_i(g_blinks);
            uart_puts("\r\n");
#endif
        }

        /* ---------------- LED：闪 n 下，停 1 秒，循环 ---------------- */
        n_blink = (g_blinks == 0u) ? 1u : g_blinks;   /* 读数≈0 也让灯闪一下，表示程序活着 */

        switch (phase)
        {
        case 0:                                        /* 间隔 */
            if ((g_ms - t0) >= 1000u)
            {
                idx = 0u; phase = 1u; t0 = g_ms; LED_ON();
            }
            break;

        case 1:                                        /* 亮 150ms */
            if ((g_ms - t0) >= 150u)
            {
                LED_OFF(); phase = 2u; t0 = g_ms;
            }
            break;

        default:                                       /* 灭 250ms */
            if ((g_ms - t0) >= 250u)
            {
                idx++;
                if (idx >= n_blink) { phase = 0u; t0 = g_ms; }
                else                { LED_ON(); phase = 1u; t0 = g_ms; }
            }
            break;
        }
    }
}
