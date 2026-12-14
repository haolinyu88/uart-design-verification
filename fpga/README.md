# FPGA 实现与 ILA（Digilent Zybo）

依据：`UART_Testing_Final_2026.pdf`（板级测试流程）+ spec 各模块的 ILA 提交要求。
板子：Digilent Zybo（原版 Rev. B，不是 Zybo Z7），器件 `xc7z010clg400-1`，板载 `sysclk` = 125 MHz（L16）。

## 文件

| 文件 | 作用 |
|---|---|
| `uart_fpga_top.v` | 板级 wrapper（顶层）：按键/开关 → 寄存器总线，LED，loopback，错误注入，ILA 时间戳 |
| `btn_cond.v` | 按键调理：2 级同步 + 20 ms 消抖 + 上升沿检测 |
| `err_inject.v` | loopback 线上的错误注入器（翻转 parity 位或第 1 个 stop 位），由 VIO 控制 |
| `zybo_z7_uart.xdc` | 引脚、时钟、false path、ILA 用的 MARK_DEBUG |

UART 设计本体（`rtl/*.v`）**没有任何改动**。

## 与测试文档的对应 / 偏差

| 测试文档要求 | 实现 | 备注 |
|---|---|---|
| PB0 → reset | `btn_cond` 后取反 → `reset_n` | 另加上电复位 16 拍 |
| PB1 → system_valid，用边沿检测 | 同步 + **消抖** + 边沿检测，valid **保持到握手** | 偏差：多了消抖与 valid 保持，原因见 `uart_fpga_top.v` 头注释 |
| PB3:PB2 → system_address | 同 | 按 PB1 时锁存 |
| config/transmit 时 system_write = 1 | 同 | |
| system_read_ready = 1 | 同 | |
| LED0 = system_ready | 同 | LED1 = 访问等待中，LED2 = 注入已开，LED3 = 心跳 |
| SW[3:0] + JE Pmod SW[7:4] → "system_address" | → **system_write_data** | 文档笔误：address 只有 2 bit 且已接 PB3:PB2 |
| TX 连 RX | 内部 loopback，中间串 `err_inject` | 注入关闭时就是直连 |
| ILA 抓 controller / RX / TX 端口 | MARK_DEBUG + Set Up Debug | 外加 3 个 FSM 状态、两个 baud tick、时间戳 |

## Demo 用例（文档 3 个）

config 位定义：`[1:0]` baud，`[2]` data（1 = 8 bit），`[3]` stop（1 = 2 个），`[5:4]` parity（01 odd / 10 even）。

| 用例 | config 开关值 | 数据开关值 | 读回 receive | 读回 status | 线上校验位 | 一帧时长 |
|---|---|---|---|---|---|---|
| a. 9600 8O1 | `0x14` = 0001_0100 | `0x68` = 0110_1000 | `0x68` | `0x01`（空闲，无错） | 0 | 11 bit ≈ 1.146 ms |
| b. 57600 7E2 | `0x2A` = 0010_1010 | `0x40` = 0100_0000 | `0x40` | `0x01` | 1 | 11 bit ≈ 191 µs |
| c. 115200 8N2 | `0x0F` = 0000_1111 | `0x42` = 0100_0010 | `0x42` | `0x01` | 无 | 11 bit ≈ 95.5 µs |

status 位定义：`[0]` tx_ready（空闲 = 1），`[2:1]` 最近一次读 receive 时的 rx_error。
注意：status 的错误码在**读 receive 之后**才更新（设计决定 D6），所以想看到错误码，顺序是先读 receive 再读 status。

每个用例的按键顺序：

| 步 | PB3 PB2（地址） | 开关 | 按 PB1 | 结果 |
|---|---|---|---|---|
| 1 | 0 1（config） | config 值 | 写 config | |
| 2 | 1 0（transmit） | 数据 | 写 transmit | 帧发出，经 loopback 被 RX 收下 |
| 3 | 1 1（receive） | 任意 | 读 receive | `system_read_data` = 数据 |
| 4 | 0 0（status） | 任意 | 读 status | `system_read_data` = 0x01 |

> 不要在没有发帧的情况下读 receive：controller 会一直等 `rx_valid`（已知缺陷 B2），LED1 常亮、LED0 灭。
> 这时再发一帧（不行就按 PB0 复位）即可恢复。

## 错误帧演示（VIO）

在 Hardware Manager 的 VIO 面板里把 `inject_mode` 设为：

| 值 | 效果 | 期望 |
|---|---|---|
| 0 | 关闭（直连） | 正常 |
| 1 | 翻转 parity 位 | 读 receive 得到原数据；随后读 status = `0x03`（err = 01） |
| 2 | 翻转第 1 个 stop 位 | 读 receive 得到原数据；随后读 status = `0x05`（err = 10） |

parity = NONE 时 mode 1 无效果。用例 a（8O1）和 b（7E2）都可以演示两种错误。

## ILA 设置要点

- 深度 **8192**（xc7z010 只有 60 个 BRAM36，探针约 110 bit，16384 会太紧）。
- 勾选 **Capture Control** 和 **Advanced Trigger**。
  - 9600 一帧 ≈ 14.3 万个时钟，直接采样装不下；开 capture control 后只在信号变化时存样。
  - 存样不连续时，用 `ts`（时间戳）两点之差 × 8 ns 算真实时间。
- 推荐触发条件：
  - 总线访问：`bus_hs == 1`
  - TX 帧开始：`uart_tx_line` 下降沿（F）
  - RX 交数据：`u_uart/rx_valid == 1 && u_uart/rx_ready == 1`
  - baud_gen 截图：`pb1_press == 1`（spec p7 建议用 PB1 触发）
