# 固件说明（Keil MDK5 / STM32F103C8T6）

## 前提

- 系统时钟 **72 MHz**（8 MHz 晶振 × 9）。
- 工程自带 `startup_stm32f10x_md.s` 与 `system_stm32f10x.c`，**不需要标准外设库**，只依赖器件包里的 `stm32f10x.h` 和 `CMSIS/`。
- 编译器：ARMCC（AC5，`ToolsetNumber 0x4`）。用 AC6 打开也能编译，但需要接受新的告警设置。
- 目标器件：`STM32F103C8`，宏定义 `STM32F10X_MD`，包含路径 `.\CMSIS`，全部为相对路径，工程可直接换机器打开。

## 文件

| 文件 | 说明 |
|---|---|
| `main.c` | 全部逻辑：软件 I²C 读 MPU6050、互补滤波、PD+I、死区、保护、LED |
| `main_blink_test.c` | 最小点灯程序，用来确认自己能编译、能烧录（不参与工程） |
| `startup_stm32f10x_md.s` | 启动文件，向量表 + `Reset_Handler` |
| `system_stm32f10x.c` | `SystemInit()`，把主频配到 72 MHz |
| `CMSIS/` | `core_cm3.h`、`cmsis_*.h` |
| `build/PID旋翼自平衡杆.hex` | 已编译产物，可直接烧录验证硬件 |
| `history/` | 调试过程中保留的 main.c 版本（v1 / v5 / 11-19 / 11-20），记录整定演进 |

## 编译

1. 双击 `PID旋翼自平衡杆.uvprojx`。
2. `Project → Build Target`（F7），应 0 error。若提示缺 `stm32f10x.h`，装 `Keil.STM32F1xx_DFP` 器件包。
3. 产物在 `Objects/PID旋翼自平衡杆.hex`。

## 烧录

**ST-Link（推荐）**

- 接线：`ST-Link 3.3V → 板 3V3`、`GND → GND`、`SWDIO → PA13`、`SWCLK → PA14`。
- Keil：`Options → Debug` 选 ST-Link Debugger → `Settings` 里 Port 选 SW，能读到 IDCODE 即通；
  然后 `Flash → Download`（F8）。
- 或用 STM32CubeProgrammer 打开 `build/*.hex` 直接下载。

**串口 ISP**

- BOOT0 跳 1、BOOT1 跳 0，复位后进系统存储器 Bootloader；
- FlyMcu / STM32CubeProgrammer 选串口，`DTR 低电平复位 / RTS 高电平进 Bootloader`，下载完后 BOOT0 跳回 0 再复位。

## 上电顺序

1. 上电，**保持杆竖直静止约 1 秒**。LED 以 10 Hz 快闪＝正在采 300 个样本，学陀螺零偏与机械竖直角。
2. 校准完成 LED 转 2 Hz 心跳，电机仍停转（STBY 未拉高）。
3. 沿 Y 轴快甩一下（> 130 °/s）启动；反向甩一下停机。
4. 松手，杆体自行站立。

若 MPU6050 初始化失败，LED **常亮**且不进入控制。

## 在线调参

`main.c` 中控制参数是 `volatile` 全局变量，可在 Keil `Debug → Watch` 窗口直接改值，改完即生效，不用重新编译：

```
g_k1  g_k2  g_ki  g_deadzone  g_target  g_softstart_ms
```

调好后再把数值写回源码（`main.c` 顶部常量区）固化。

| 参数 | 当前值 | 作用 |
|---|---|---|
| `g_k1` | 40 | 角度反馈；不够会倒，太大易振荡 |
| `g_k2` | 75 | 角速度阻尼；抑制摇摆 |
| `g_ki` | 0 | 积分；实测反而变差，保持 0 |
| `g_deadzone` | 80 | 克服静摩擦；太小电机不转，太大抖 |
| `g_target` | 0 | 目标倾角，上电自动学 |
| `g_softstart_ms` | 0 | 软启动时间，0＝关闭 |

## 调试建议

1. **先确认方向**：手把杆往一边压，电机应往同侧"顶"回来。反了就交换电机两根线（或 K1、K2 同时取负）。
2. 摇晃频繁 → 降 K1/K2；一推就倒 → 升 K1/K2。
3. 缓慢往一侧漂 → 说明重心/MPU 贴装偏了，先调 `g_target`，不要急着加积分。
4. 电机不启动 → 加减 `g_deadzone`。
5. `UART_DEBUG` 置 1 可把波形打到串口（波特率 115200，`printf` 重定向已写好）。

## 安全

调试先不装桨，或装好防护罩；手和脸远离桨面；35° 保护只是兜底，不是安全保证。
