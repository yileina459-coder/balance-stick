/* 闪灯测试 · STM32F103C8T6 寄存器版
 *
 * 目的：不碰 MPU6050 / TB6612 / 电机 / 电池，只验证
 *       「板子 + 烧录 + 时钟 + SysTick + PC13 灯」是否正常。
 *
 * 现象判断：
 *   - PC13 灯约 2Hz 闪烁  -> 板子/烧录/时钟全正常，
 *                            那原程序「灯常亮」100% 是 I2C 接线问题（SCL/SDA/AD0/共地）
 *   - PC13 灯不闪（灭或微亮）-> 是烧录或板子问题，与 MPU6050 无关
 *
 * 用法（详见说明）：在 Keil 工程里用本文件临时替换 main.c，编译烧录观察。
 */
#include "stm32f10x.h"
#include <stdint.h>

volatile uint32_t g_ms = 0;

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

int main(void)
{
    uint32_t last_toggle = 0;

    RCC->APB2ENR |= RCC_APB2ENR_IOPCEN;   /* 使能 GPIOC 时钟 */

    GPIOC->CRH &= ~(0xFu << 20);          /* PC13 推挽输出, 50MHz */
    GPIOC->CRH |=  (0x2u << 20);

    GPIOC->BSRR = (1u << 13);             /* PC13 高电平 -> LED 灭 */

    delay_init();

    while (1)
    {
        if ((g_ms - last_toggle) >= 500u) /* 每 500ms 翻转一次 = 约 2Hz 闪烁 */
        {
            last_toggle = g_ms;
            GPIOC->ODR ^= (1u << 13);     /* 翻转 PC13 */
        }
    }
}
