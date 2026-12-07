/* 单电机旋翼平衡杆(竖直倒立摆)  STM32F103C8T6 寄存器版
 * Keil MDK5, 系统时钟 72MHz(正点原子/野火模板默认)
 * 依赖: 只需 stm32f10x.h + startup_stm32f10x_md.s + system_stm32f10x.c
 *
 * 接线:
 *  PA0  -> TIM2_CH1 -> TB6612 PWMA
 *  PA2  -> TB6612 AIN1
 *  PA3  -> TB6612 AIN2
 *  PA6  -> TB6612 STBY (高电平使能)
 *  PB6  -> MPU6050 SCL
 *  PB7  -> MPU6050 SDA
 *  PC13 -> 板载LED(低电平亮)
 *  TB6612 只用 A 通道: AO1/AO2 接单个 8520 电机, VM 接电池3.7V, VCC 接3.3V
 */
#include "stm32f10x.h"
#include <stdint.h>

/* 可选串口调试: 1=开启(USART1, PA9=TX, 115200), 0=关闭(程序行为完全不变) */
#define UART_DEBUG  0

/* 手势开关: 1=开启(上电后绕Y轴快甩一下才启动电机), 0=关闭(上电自动开始) */
#define GESTURE_SWITCH  1
#define GESTURE_THRESH  130.0f  /* 手势触发阈值(度/秒), 太敏感调大/甩不出调小 */

volatile uint8_t g_mpu_addr = 0x68;   /* 当前I2C地址(自动识别0x68/0x69), Watch可看 */
#define PWM_MAX     999u
#define MAX_DUTY    999

/* ===== 控制频率: 改这一个数就能改整个环的频率, 下面所有系数自动跟着变 =====
 * 100 = 老版本(稳, 但 330ms 的杆只有 33 个采样点)
 * 200 = 推荐试一次(同样的滤波器时间常数, 采样点翻倍, 相位滞后减半)
 * 注意: 改完必须重新编译烧录, 而且 PID 手感会变, g_k2 可能要跟着调. */
#define LOOP_HZ     100
#define LOOP_DT     (1.0f / (float)LOOP_HZ)          /* 控制周期(秒) */

/* 互补滤波时间常数(秒): 加速度计修正陀螺的时间尺度, 越大越平滑但越慢 */
#define FILT_TAU    0.50f
#define FILT_ALPHA  (FILT_TAU / (FILT_TAU + LOOP_DT))   /* 100Hz约0.98, 200Hz约0.99 */

/* 陀螺低通时间常数(秒): 只压制高频噪声, 别太大否则D项变迟钝 */
#define GYRO_TAU    0.015f   /* v16: 28ms->15ms, 减小D项相位滞后 */
#define GYRO_LP_A   (GYRO_TAU / (GYRO_TAU + LOOP_DT))   /* 100Hz约0.60 */

#define FALL_ANGLE  35.0f      /* 倾倒保护角度(度), 测 g_fall_ms 用 */
#define OUT_ANGLE   35.0f      /* 出力门限(度): |角度|超过它就断电机 */

/* ===== 调参用参数: 全部是变量, 可以在线改, 不用重新编译/烧录 =====
 * 用法: Keil 点 Debug 运行起来后, 打开 View -> Watch 1,
 *       把 g_k1 / g_k2 / g_ki / g_deadzone / g_target / g_angle / g_u 加进去,
 *       勾上 View -> Periodic Window Update, 直接双击数值就能改, 电机立刻按新参数跑.
 * 注意: 复位后参数回到这里的初值; 调好之后把最终数值抄回下面几行, 重新编译一次即可.
 * 若越推越倒(发散), 把 g_k1/g_k2 同时取负, 或交换电机两根线. */
volatile float g_k1        = 40.0f;   /* 角度反馈(P)   v15: 45->40, 最后一档降增益 */
volatile float g_k2        = 65.0f;   /* 角速度反馈(D, 阻尼)  v14: 75->65 */
volatile float g_ki        = 0.0f;    /* 积分   v6: 50->0, 积分实测更差, 回退 */
volatile int32_t g_deadzone = 80;     /* 死区(0~999)  v15: 100->80, 再降零点增益 */
volatile float g_target    = 0.0f;    /* 机械平衡角(度)  v2: 先跟旧版一致, 站稳后再按实测填 */
volatile uint32_t g_softstart_ms = 0u;/* 软启动时长(ms)  v2: 调参关闭 */

volatile uint32_t g_ms = 0;
float g_angle = 0.0f;
float g_integ = 0.0f;
float g_gyro_bias = 0.0f;
float g_gyro_lp = 0.0f;
volatile float g_u = 0.0f;        /* 调试: 当前控制输出(PWM量), Watch可看 */
uint32_t g_start_ms = 0;
volatile uint32_t g_fall_ms = 0;  /* 调试: 3°->35° 的下落时间(ms) */
static uint8_t  s_fall_armed = 0;
static uint8_t  s_fall_done  = 0;
static uint32_t s_fall_t0    = 0;
#if GESTURE_SWITCH
volatile uint8_t g_gesture = 0;   /* 0=未启动, 1=已启动 */
volatile float g_gy_dps = 0.0f;   /* 调试: Y轴角速度(度/秒), Watch可看 */
volatile float g_gz_dps = 0.0f;   /* 调试: Z轴角速度(度/秒), Watch可看 */
#endif

static void delay_init(void)
{
    SysTick->LOAD = 72000u - 1u;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk |
                    SysTick_CTRL_ENABLE_Msk;
}

void SysTick_Handler(void)
{
    g_ms++;
}

static void i2c_delay(void)
{
    volatile uint32_t i;
    for (i = 0; i < 30; i++) { __NOP(); }
}

static void gpio_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN;

    GPIOA->CRL &= ~(0xFu << 0);          /* PA0: 复用推挽(TIM2 PWM) */
    GPIOA->CRL |=  (0xAu << 0);

    GPIOA->CRL &= ~((0xFu << 8) | (0xFu << 12) | (0xFu << 24));
    GPIOA->CRL |=  (0x2u << 8) | (0x2u << 12) | (0x2u << 24);   /* PA2/PA3/PA6 推挽 */

    GPIOB->CRL &= ~((0xFu << 24) | (0xFu << 28));
    GPIOB->CRL |=  (0x6u << 24) | (0x6u << 28);                  /* PB6/PB7 开漏 */

    GPIOC->CRH &= ~(0xFu << 20);
    GPIOC->CRH |=  (0x2u << 20);                                 /* PC13 LED */
}

static void tim2_pwm_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    TIM2->PSC  = 7;                 /* 72MHz/8 = 9MHz */
    TIM2->ARR  = PWM_MAX;           /* 9MHz/1000 = 9kHz */
    TIM2->CCR1 = 0;
    TIM2->CCMR1 = (TIM2->CCMR1 & ~TIM_CCMR1_OC1M) | (6u << 4) | TIM_CCMR1_OC1PE;
    TIM2->CCER = TIM_CCER_CC1E;
    TIM2->CR1  = TIM_CR1_ARPE | TIM_CR1_CEN;
}

#define SCL_H()   (GPIOB->BSRR = (1u << 6))
#define SCL_L()   (GPIOB->BRR  = (1u << 6))
#define SDA_H()   (GPIOB->BSRR = (1u << 7))
#define SDA_L()   (GPIOB->BRR  = (1u << 7))
#define SDA_IN()  ((GPIOB->IDR & (1u << 7)) ? 1u : 0u)

static void i2c_start(void)
{
    SDA_H(); i2c_delay();
    SCL_H(); i2c_delay();
    SDA_L(); i2c_delay();
    SCL_L(); i2c_delay();
}

static void i2c_stop(void)
{
    SDA_L(); i2c_delay();
    SCL_H(); i2c_delay();
    SDA_H(); i2c_delay();
}

static uint8_t i2c_write_byte(uint8_t d)
{
    uint8_t i, ack;
    for (i = 0; i < 8; i++)
    {
        if (d & 0x80) SDA_H(); else SDA_L();
        d <<= 1;
        i2c_delay();
        SCL_H(); i2c_delay(); SCL_L();
    }
    SDA_H(); i2c_delay();
    SCL_H(); i2c_delay();
    ack = (SDA_IN() == 0u) ? 1u : 0u;
    SCL_L(); i2c_delay();
    return ack;
}

static uint8_t i2c_read_byte(uint8_t ack)
{
    uint8_t i, d = 0;
    SDA_H();
    for (i = 0; i < 8; i++)
    {
        SCL_H(); i2c_delay();
        d = (uint8_t)((d << 1) | SDA_IN());
        SCL_L(); i2c_delay();
    }
    if (ack) SDA_L(); else SDA_H();
    i2c_delay();
    SCL_H(); i2c_delay(); SCL_L();
    SDA_H();
    return d;
}

static uint8_t mpu_write(uint8_t reg, uint8_t val)
{
    i2c_start();
    if (!i2c_write_byte((uint8_t)(g_mpu_addr << 1))) { i2c_stop(); return 0; }
    if (!i2c_write_byte(reg))                     { i2c_stop(); return 0; }
    if (!i2c_write_byte(val))                     { i2c_stop(); return 0; }
    i2c_stop();
    return 1;
}

static uint8_t mpu_read(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i;
    i2c_start();
    if (!i2c_write_byte((uint8_t)(g_mpu_addr << 1)))        { i2c_stop(); return 0; }
    if (!i2c_write_byte(reg))                                { i2c_stop(); return 0; }
    i2c_start();
    if (!i2c_write_byte((uint8_t)((g_mpu_addr << 1) | 1u)))  { i2c_stop(); return 0; }
    for (i = 0; i < len - 1u; i++) buf[i] = i2c_read_byte(1);
    buf[len - 1u] = i2c_read_byte(0);
    i2c_stop();
    return 1;
}

static uint8_t mpu_init(void)
{
    /* 自动识别 I2C 地址: 先试 0x68(AD0 低), 再试 0x69(AD0 高) */
    uint8_t addr;
    for (addr = 0x68; addr <= 0x69; addr++)
    {
        g_mpu_addr = addr;
        if (mpu_write(0x6B, 0x00) &&   /* 唤醒 */
            mpu_write(0x19, 0x00) &&   /* 采样率 */
            mpu_write(0x1A, 0x01) &&   /* DLPF */
            mpu_write(0x1B, 0x00) &&   /* 陀螺 ±250dps */
            mpu_write(0x1C, 0x00))     /* 加速度 ±2g */
        {
            return 1;
        }
    }
    return 0;
}

static float fast_atan2(float y, float x);

/* 静止校准: 陀螺仪 X 轴零偏 + 自动学习"竖直"到底是多少度.
 * 上电后把杆扶到竖直扶着别动, 程序会一直等到杆子静止(陀螺<8度/秒)再采样,
 * 采够 300 个静止样本才认数 —— 手抖、晃着扶过来都不会把噪声学进去.
 *   - 陀螺零偏 -> g_gyro_bias
 *   - 加速度计平均角 -> g_target(机械平衡角), 自动补偿 MPU6050 贴歪的角度
 *   - g_angle 直接从实测角起步, 不用慢慢追
 * LED 提示: 采集中 10Hz 快闪 = 别松手; 采完自动变 2Hz 心跳 = 可以松手了.
 * 若上电时杆太歪(|角度|>12度), 不学, g_target 保持原值 —— 防止把"斜的"当成"竖直". */
static void gyro_calibrate(void)
{
    int32_t gsum = 0;
    uint32_t n = 0, k, t0;
    float acc_sum = 0.0f, ang;
    uint8_t b[14];

    for (k = 0; k < 2000u && n < 300u; k++)     /* 最多等 2 秒 */
    {
        t0 = g_ms;
        if (mpu_read(0x3B, b, 14))              /* 一次读 加速度+陀螺 */
        {
            int16_t gx = (int16_t)((b[8] << 8) | b[9]);
            int16_t ay = (int16_t)((b[2] << 8) | b[3]);
            int16_t az = (int16_t)((b[4] << 8) | b[5]);
            float gd = (float)gx / 131.0f;
            if (gd < 8.0f && gd > -8.0f)        /* 杆子静止的样本才算数 */
            {
                gsum += gx;
                acc_sum += fast_atan2((float)ay / 16384.0f, (float)az / 16384.0f) * 57.29578f;
                n++;
            }
        }
        if ((k % 50u) == 0u) GPIOC->ODR ^= (1u << 13);   /* 采集中: LED 快闪 */
        while ((g_ms - t0) < 1u) { }
    }

    if (n == 0u) return;                        /* 极端情况: 全程在晃, 保持原值 */
    g_gyro_bias = (float)gsum / (float)n;

    ang = acc_sum / (float)n;
    g_angle = ang;                              /* 滤波器从真实角度起步 */
    if (ang <= 12.0f && ang >= -12.0f)          /* 只学"看起来接近竖直"的读数 */
    {
        g_target = ang;
    }
}

static float fast_atan2(float y, float x)
{
    float ay = (y < 0.0f) ? -y : y;
    float ax = (x < 0.0f) ? -x : x;
    float a, r, s;

    if (ax > ay) a = ay / ax;
    else         a = ax / ay;

    s = a * a;
    r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
    if (ay > ax) r = 1.57079637f - r;
    if (x < 0.0f) r = 3.14159265f - r;
    if (y < 0.0f) r = -r;
    return r;
}

static void motor_output(float u)
{
    float a = (u < 0.0f) ? -u : u;
    int32_t duty;
    if (a > (float)MAX_DUTY) a = (float)MAX_DUTY;
    duty = (int32_t)a;

    if (u >= 0.0f) { GPIOA->BSRR = (1u << 2); GPIOA->BRR = (1u << 3); }
    else           { GPIOA->BRR  = (1u << 2); GPIOA->BSRR = (1u << 3); }
    TIM2->CCR1 = (uint16_t)duty;
}

static void motor_stop(void)
{
    GPIOA->BRR = (1u << 2) | (1u << 3);
    TIM2->CCR1 = 0;
    g_u = 0.0f;                 /* 停机=无推力, 角度滤波应重新信任加速度计 */
}

static void control_step(void)
{
    uint8_t b[14];
    int16_t ay, az, gx;
    float ayg, azg, acc_angle, gyro_dps, bias, u;
    uint32_t elapsed;

    {
        uint8_t tries;
        for (tries = 0; tries < 3u; tries++)
        {
            if (mpu_read(0x3B, b, 14)) break;
        }
        if (tries >= 3u) { motor_stop(); return; }
    }

    ay = (int16_t)((b[2] << 8) | b[3]);
    az = (int16_t)((b[4] << 8) | b[5]);
    gx = (int16_t)((b[8] << 8) | b[9]);

    /* X轴沿转轴方向: 绕X轴倾角 = atan2(ay, az), 角速度 = gx */
    ayg = ay / 16384.0f;
    azg = az / 16384.0f;
    acc_angle = fast_atan2(ayg, azg) * 57.29578f;
    gyro_dps = (gx - g_gyro_bias) / 131.0f;

    /* 推力大时加速度计确实会被横向加速度带偏, 但直接门控会让角度只剩陀螺积分,
     * 陀螺漂移会让杆持续往一侧偏(实测站得更短). 先保留互补滤波,
     * 偏置改用机械配平 + 增益/积分处理. */
    g_angle = FILT_ALPHA * (g_angle + gyro_dps * LOOP_DT)
            + (1.0f - FILT_ALPHA) * acc_angle;

    /* 调试: 量"倒下有多快". 电机不转时把杆从竖直附近放开,
     * 从 |角度|>3° 开始计时, 到 |角度|>35° 停止, 结果读 g_fall_ms(ms).
     * 倒立摆时间常数 tau = (g_fall_ms/1000) / ln(35/3) = g_fall_ms/2457 秒 */
    if (g_angle > 3.0f || g_angle < -3.0f)
    {
        if (s_fall_armed == 0u) { s_fall_armed = 1u; s_fall_t0 = g_ms; }
        else if (s_fall_done == 0u && (g_angle > FALL_ANGLE || g_angle < -FALL_ANGLE))
        {
            g_fall_ms = g_ms - s_fall_t0;
            s_fall_done = 1u;
        }
    }
    else { s_fall_armed = 0u; s_fall_done = 0u; }

#if GESTURE_SWITCH
    {
        /* 手势: 沿Y轴从下往上快甩 >GESTURE_THRESH 启动, 反向甩停止.
         * 注意: 这一段必须放在下面 35度 倾倒保护之前.
         * 原来的顺序是"先判倾倒再读手势", 杆歪超过35度时直接 return,
         * 手势永远读不到 —— 表现就是"怎么甩电机都不启动". */
        int16_t gy = (int16_t)((b[10] << 8) | b[11]);
        int16_t gz = (int16_t)((b[12] << 8) | b[13]);
        g_gy_dps = (float)gy / 131.0f;
        g_gz_dps = (float)gz / 131.0f;   /* 仅观测用, 不参与手势判断 */
        if (g_gy_dps > GESTURE_THRESH)
        {
            if (g_gesture == 0u) g_start_ms = g_ms;   /* 刚启动: 软启动从此刻重新计时 */
            g_gesture = 1;
        }
        else if (g_gy_dps < -GESTURE_THRESH)  g_gesture = 0;
        if (g_gesture == 0u)      { motor_stop(); g_integ = 0.0f; return; }
    }
#endif

    if (g_angle > OUT_ANGLE || g_angle < -OUT_ANGLE)
    {
        motor_stop();
        g_integ = 0.0f;
        return;
    }

    bias = g_angle - g_target;      /* 目标角 = g_target 度(默认竖直=0度) */

    g_gyro_lp = GYRO_LP_A * g_gyro_lp + (1.0f - GYRO_LP_A) * gyro_dps;
    u = g_k1 * bias + g_ki * g_integ + g_k2 * g_gyro_lp;

    /* 抗积分饱和: 先算 u, 再决定这一拍要不要积分.
     * 原来是无脑累加, 杆歪到 35 度那几秒积分直接顶到 ±200,
     * 之后即使扶回竖直, 积分也退不回来 —— 表现就是"扶正了电机还在猛转". */
    if (g_ki != 0.0f)
    {
        float db = (bias < 0.0f) ? -bias : bias;
        if (db > 8.0f)                 g_integ = 0.0f;   /* 大角度: 清掉, 别堆 */
        else if (db > 0.5f && u < (float)MAX_DUTY && u > -(float)MAX_DUTY)
        {
            g_integ += bias * LOOP_DT;                   /* 没顶到限幅才积 */
            if (g_integ >  60.0f) g_integ =  60.0f;      /* ±60*KI(0.3) = ±18 油门 */
            if (g_integ < -60.0f) g_integ = -60.0f;
        }
    }

    /* 死区补偿(平滑版)
     * 原来是硬死区: |u|<dz 时直接拉满到 ±dz. 杆在零点附近时输出就在
     * +200/-200 之间高频来回打, 电机嗡嗡抖, 平均推力≈0, 杆被重力慢慢带倒.
     * 现在按 u 的大小平滑地补: u=0 时补 0, u 越大补得越接近 dz, 没有跳变. */
    {
        float a = (u < 0.0f) ? -u : u;
        float dz = (float)g_deadzone;
        u = u + dz * u / (a + 100.0f);
    }

    /* 软启动: 前 g_softstart_ms 毫秒内, 输出上限从 0 线性涨到 40% */
    elapsed = g_ms - g_start_ms;
    if (elapsed < g_softstart_ms)
    {
        float limit = (float)MAX_DUTY * 0.4f * ((float)elapsed / (float)g_softstart_ms);
        if (u >  limit) u =  limit;
        if (u < -limit) u = -limit;
    }

    g_u = u;
    motor_output(u);
}

#if UART_DEBUG
static void uart_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_USART1EN;
    GPIOA->CRH &= ~(0xFu << 4);          /* PA9 复用推挽输出(TX) */
    GPIOA->CRH |=  (0xBu << 4);
    USART1->BRR = 0x271;                 /* 72MHz/115200 = 625 */
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE;
}

static void uart_putc(char c)
{
    while (!(USART1->SR & USART_SR_TXE)) { }
    USART1->DR = (uint16_t)(uint8_t)c;
}

static void uart_puts(const char *s)
{
    while (*s) uart_putc(*s++);
}

static void uart_print_i(int32_t v)
{
    char b[12];
    int i = 0;
    uint32_t a = (v < 0) ? (uint32_t)(-v) : (uint32_t)v;
    if (v < 0) uart_putc('-');
    do { b[i++] = (char)('0' + (a % 10u)); a /= 10u; } while (a);
    while (i) uart_putc(b[--i]);
}

static void uart_print_f(float f, int dec)
{
    int32_t ip;
    if (f < 0.0f) { uart_putc('-'); f = -f; }
    ip = (int32_t)f;
    uart_print_i(ip);
    if (dec > 0) {
        uart_putc('.');
        while (dec-- > 0) { f = (f - (float)ip) * 10.0f; ip = (int32_t)f; uart_putc((char)('0' + ip)); }
    }
}
#endif

int main(void)
{
    uint32_t last_run = 0, step = 0;
#if UART_DEBUG
    uint32_t last_dbg = 0;
#endif

    gpio_init();
    delay_init();
    tim2_pwm_init();
    motor_stop();
#if UART_DEBUG
    uart_init();
#endif

    GPIOC->BSRR = (1u << 13);       /* LED 灭 */

    if (!mpu_init())
    {
        while (1) { GPIOC->BRR = (1u << 13); }   /* 失败: LED 常亮 */
    }

    gyro_calibrate();               /* 此时保持杆竖直静止 */

    GPIOA->BSRR = (1u << 6);        /* STBY=1, 使能驱动 */
    g_start_ms = g_ms;

    while (1)
    {
        if ((g_ms - last_run) < (1000u / LOOP_HZ)) continue;   /* LOOP_HZ 次/秒 */
        last_run = g_ms;

        control_step();

#if UART_DEBUG
        if ((g_ms - last_dbg) >= 50u)      /* 每50ms(20Hz)打印一次 */
        {
            last_dbg = g_ms;
            uart_puts("ang=");  uart_print_f(g_angle, 1);
            uart_puts("  gyro="); uart_print_f(g_gyro_lp, 1);
            uart_puts("  pwm=");  uart_print_i((int32_t)(TIM2->CCR1));
            uart_puts("\r\n");
        }
#endif

#if GESTURE_SWITCH
        if (g_gesture)              /* 已启动(甩杆成功): LED 常亮 */
        {
            step = 0;
            GPIOC->BRR = (1u << 13);
        }
        else
#endif
        if (++step >= 50)           /* 未启动: LED 心跳约2Hz */
        {
            step = 0;
            GPIOC->ODR ^= (1u << 13);
        }
    }
}
