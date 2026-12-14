# UART Spec 提炼与勘误

> 来源：`C:\Users\Lucas Yu\Downloads\UART_project_final_2026.pdf`
> （ECE4/530 Fall 2026 Final Project — UART Design，共 23 页）
>
> 本文档是 spec 的**可执行版本**：把 PDF 里分散的、口语化的、以及自相矛盾的描述
> 收敛成明确的设计约定。RTL 与 TB 以本文档为准；若与 PDF 冲突，冲突点在第 5 节列明。

---

## 0. 系统参数（Confirmed）

| 项 | 值 | 来源 |
|---|---|---|
| 系统时钟 | 125 MHz（周期 8 ns） | Table 1/2/3 |
| 复位 | `reset_n`，**同步**低有效 | Table 1/2/3 |
| 支持波特率 | 9600 / 19200 / 57600 / 115200 | p2 |
| 数据位 | 7 或 8（spec 提到协议支持 5~9，本设计只做 7/8） | p3 |
| 校验 | none / odd / even | p3 |
| 停止位 | 1 或 2 | p3 |
| TX 过采样 | 1×（正常速率） | p6 |
| RX 过采样 | 16× | p2, p6 |
| 数据位序 | **LSB first** | 由附录示例 `send_data[i]` from i=0 推定 + UART 标准 |

### 编码表（Confirmed，Table 1/2/5）

```
baud_rate[1:0]  00 = 9600   01 = 19200   10 = 57600   11 = 115200
data_bits       0  = 7 bit  1  = 8 bit
stop_bits       0  = 1 个   1  = 2 个
parity[1:0]     00 = none   01 = odd     10 = even    11 = reserved
rx_error[1:0]   00 = none   01 = parity  10 = stop    11 = reserved
address[1:0]    00 = status 01 = config  10 = transmit 11 = receive
```

⚠️ `parity` 的 **odd 在 even 之前**，与直觉相反，是本项目最高频的笔误来源。

---

## 1. 帧格式（Confirmed）

```
      idle        start   D0 … Dn-1   parity?   stop  stop?    idle
  ───────────┐   ┌───────────────────────────┬───────────────────────
   line = 1  │   │  n = 7 或 8，LSB first    │  always 1
             └───┘ 0
             ↑ 唯一的同步点：idle(1) → start(0) 的下降沿
```

- idle 电平 = 1；复位后 `tx` 必须立即为 1，否则对端看到假 start bit。
- 帧之间间隔任意（几个周期到数千个周期），接收端必须持续监视。

---

## 2. 奇偶校验的正确定义

按**总数**（data + parity）的奇偶性定义：

| 模式 | 定义 | Verilog |
|---|---|---|
| even | data+parity 中 1 的总数为偶数 | `parity = ^data_masked` |
| odd | data+parity 中 1 的总数为奇数 | `parity = ~^data_masked` |

`data_masked`：7 bit 模式下必须是 `{1'b0, data[6:0]}`，**不能把 data[7] 算进去**。

验证（spec 自己的例子）：`0x33 = 8'b0011_0011`，4 个 1（偶）
→ even: `^data = 0` ✅ odd: `~^data = 1` ✅ 与 spec p3 的例子一致。

---

## 3. 分频比推导（本项目最重要的量化结论）

`DIV = round(125e6 / (baud × OSR))`

### OSR = 16（RX 用）

| baud | 目标 tick 频率 | 理想分频 | 取整 | 实际 baud | 误差 |
|---|---|---|---|---|---|
| 9600 | 153.6 kHz | 813.80 | **814** | 9597.7 | −0.024% |
| 19200 | 307.2 kHz | 406.90 | **407** | 19195.3 | −0.024% |
| 57600 | 921.6 kHz | 135.63 | **136** | 57444.9 | −0.269% |
| 115200 | 1.8432 MHz | 67.82 | **68** | 114889.7 | −0.269% |

### OSR = 1（TX 用）

| baud | 理想分频 | 取整 | 实际 baud | 误差 |
|---|---|---|---|---|
| 9600 | 13020.83 | **13021** | 9599.9 | −0.0013% |
| 19200 | 6510.42 | **6510** | 19201.2 | +0.0064% |
| 57600 | 2170.14 | **2170** | 57603.7 | +0.0064% |
| 115200 | 1085.07 | **1085** | 115207.4 | +0.0064% |

### 误差预算

16× 中点采样意味着采样点左右各有 8 个 tick（±50% 位宽）的余量。
最长帧 = 1 start + 8 data + 1 parity + 2 stop = **12 bit**，要求最后一位的累积漂移小于半个位周期：

```
允许频差 < 0.5 bit / 12 bit ≈ 4.2%        （这是双方误差之和）
```

本设计最差 **−0.269%**，裕量约 15×。**结论：取整方案可行。**

> 更高精度的做法是分数分频（累加器式 baud generator，每周期加固定增量、溢出出 tick），
> 长期平均频率精确。本项目不需要，但值得作为面试话题。

---

## 4. Ready-Valid 协议约定（Confirmed，p4-p5）

1. 传输发生的唯一条件：**同一个时钟上升沿上 `ready && valid` 都为 1**。
2. `valid` 与 `ready` **必须独立**：各方只看自己的内部状态，不得互相等待（否则死锁）。
3. `ready` / `valid` 都是**寄存器输出**（spec p5 明确要求）。
4. 支持背靠背：双方保持高则每周期传一笔。

### 本设计追加的约定（spec 未强制）

5. **`valid` 一旦拉高，握手完成前不得撤销**（AXI 风格的稳定性要求）。
   `valid` 为高期间，payload 也必须保持稳定。
   → SVA：`valid && !ready |=> valid`

### 本设计的 5 个 ready-valid 接口

| 接口 | 主端 | 从端 | 特点 |
|---|---|---|---|
| System 命令 | 外部系统 | controller | addr/write/wdata |
| System 读返回 | controller | 外部系统 | rdata |
| TX 请求 | controller | uart_tx | **配置随每帧一起送** |
| RX 配置 | controller | uart_rx | **配置持久锁存，仅 idle 可改** |
| RX 数据 | uart_rx | controller | data + error |

⚠️ TX 与 RX 的配置模型不同，是本项目最容易混淆的概念：
- TX：spec p19 "The transmitter does not receive this configuration immediately.
  It is updated during a transmission request."
- RX：配置单独下发；RX 一检测到 start bit 就拉低 `config_ready`，防止帧中途改配置（p13）。

---

## 5. Spec 勘误表（照抄会出错）

| # | 位置 | spec 原文 / 问题 | 正确做法 |
|---|---|---|---|
| E1 | p3 | "Odd: Parity bit is 1 if the number of ones is odd" | 错。奇校验是 `~^data`。spec 同页的 `0x33` 例子本身是对的，只是文字描述反了 |
| E2 | p3 | start bit "driven low for **one clock cycle**" | 应为 one **baud period**（一个位周期） |
| E3 | p19 | "If the register is **read-only**, it outputs zeros" | 说反了。应为 **write-only**：`transmit` 寄存器读回 0（p18 的 "reads as zeros" 才是对的） |
| E4 | 附录 | 示例 task 的 stop bit 写成 `rx = 0;` | stop bit 必须是 **1**。照抄会让每帧都报 framing error |
| E5 | 附录 | `rx = send_data[I]` 大写 I | 笔误，应为小写 `i` |
| E6 | p5 | 示例在 `always @(*)` 里只写了 `if(ready & valid)` 分支，无 else | 会推断出组合 latch。只是示意代码，别照抄结构 |
| E7 | p6/p7 | 图 6 说"4 个频率源 + 各自的边沿检测 + mux"，但未给 baud_gen 端口表 | 端口由本设计自定，见 `rtl/baud_gen.v` |

---

## 6. 本设计做出的决定（spec 未定义，需记录）

| # | 议题 | 决定 | 理由 |
|---|---|---|---|
| D1 | baud_gen 是否需要相位对齐 | **增加 `clear` 输入**；RX 在 start bit 下降沿拉高一拍 | 不对齐时采样点有 ±1 tick（±6% 位宽）抖动。虽在容限内，但对齐后采样精确落在位中心，成本只有一个 mux |
| D2 | `rx` 输入的同步 | **加 2 级触发器同步链**，后续逻辑只用同步后的信号 | `rx` 是真异步输入，直接进 FSM 有亚稳态风险。spec 全文未提，属遗漏 |
| D3 | `parity = 2'b11`（reserved）怎么处理 | 按 **none** 处理（不发/不收校验位） | spec 标为 reserved 未定义行为；选最安全的退化行为，且 TB 要覆盖 |
| D4 | parity error 与 stop mismatch 同时发生 | **parity error 优先** | `rx_error` 只有一个槽位。校验错说明数据本身已不可信，优先级更高 |
| D5 | `status[0]`（tx_ready）是实时值还是锁存值 | **实时值**，直接反映 `tx_ready` 输入 | Table 4 描述为 "Is the TX module ready for data?"，是状态查询语义 |
| D6 | `status[2:1]`（rx_error）何时更新 | 仅在 **controller 从 RX 取数握手** 那一拍更新 | Table 4："The most recent error status from the receiver" |
| D7 | 复位默认配置 | 9600 / 8 bit / none / 1 stop | 最保守、最通用的组合 |
| D8 | `uart_tx` 的 `baud_gen.clear` 怎么接 | **接 `handshake`**，不是恒低 | 见下方详细说明 |

### D8 详细说明：`uart_tx` 必须驱动 `clear`

最初的判断是「发送端不需要相位对齐，`S_SYNC` 等下一个 tick 就够了，`clear` 恒低即可」。
**这个判断不完整**，漏掉了换波特率的那一帧。

失效机制：

1. `cfg_baud` 在握手那一拍（cycle H）用非阻塞赋值更新，因此 cycle H 时 `baud_gen`
   内部的 mux 仍选着**旧**计数器。
2. `baud_output` 是寄存器输出，它在 cycle H+1 的值取自 cycle H 的 `tick_sel`，
   也就是**旧计数器**的 tick。
3. 但 cycle H+1 时 FSM 已经进入 `S_SYNC`。若旧计数器恰好在 cycle H 回绕，
   `S_SYNC` 就被一个属于旧波特率的 tick 踢出去。
4. 随后 `S_START` 等的是**新**计数器的 tick。两个 tick 来自不同计数器，
   间隔不等于 `DIV` → **start bit 宽度错误**。

发生概率：换波特率的帧中约 `1/DIV_old`。

修正：`.clear(handshake)`。`handshake` 是组合信号（`tx_ready && tx_valid`），
在 cycle H 就为高 —— 正好比 `cfg_baud` 早一拍，压在旧计数器可能出 tick 的那一拍上，
由 `baud_div` 的 `&& !clear` 守卫吞掉。同时四个计数器归零，`S_SYNC` 的时长
从「1..DIV 拍随机」变成「确定的 DIV+1 拍」。

实测（QuestaSim 10.6c，`OSR=16`，`115200 -> 57600`，全扫 68 个握手相位，
量 `S_SYNC` 出口 tick 到 `S_START` 出口 tick 的间隔 = start bit 物理宽度）：

| 接法 | start bit = 136 拍 | 宽度错误 |
|---|---|---|
| `clear = 1'b0` | 67 / 68 相位 | **1 / 68 相位**（实测为 68 拍，半宽） |
| `clear = handshake` | 68 / 68 相位 | 0 |

> 注：错误宽度恰好是 68 是因为 `136 = 2 × 68`，两个计数器正好锁相。
> 换成非整数倍的两档，错误宽度会是别的值；结论不变。

与 spec 的关系：spec p9 step 4 要求 FSM「waits for the next baud_output pulse」，
加 `clear` 后仍然是在等 pulse，只是这个 pulse 的到来时刻变成确定的。不违反 spec。

TB 必须覆盖的场景：**连续两帧之间改变 `tx_baud_rate`**，并检查 start bit 宽度
（而不是只检查收到的数据对不对 —— 半宽的 start bit 在 loopback 里也可能侥幸收对）。

---

## 7. 已知缺陷（设计层面，非实现 bug）

> 这些是 spec 本身的设计限制。**不要悄悄"修好"** —— 先按 spec 实现，
> 在 TB 里造出场景并记录实际行为，作为 bug report / 设计反馈提出。

| # | 缺陷 | 后果 | 对应测试 |
|---|---|---|---|
| B1 | **RX 无 FIFO，且无 overrun 错误码** | 第二帧在 controller 读走第一帧前到达 → 数据被覆盖且无法上报（`rx_error` 的 `11` 是 reserved，没派给 overrun）。**实测（L2，`tb_uart_top::test_b1_overrun`）**：连发 `11`/`22`/`33` 期间不读，之后只读到 `33`，前两帧被覆盖，错误码为 00 | TC_RX_10、TC_TOP_07 |
| B2 | **读 `receive` 寄存器无超时** | 线上无 UART 流量时 controller 无限等 `rx_valid`，`system_ready` 一直为低 → 整个寄存器接口卡死。**实测（L1，`tb_uart_controller::test_b2`）**：`system_ready` 低 2000+ 周期；mock RX 送一帧后立即恢复 | TC_CTRL_09 |
| B3 | `rx_error` 只能报一种错 | 校验错 + framing 错同时发生时丢失信息（已按 D4 定优先级，但信息仍有损） | TC_RX_07 |
| B4 | 无 break condition 检测 | `rx` 长时间拉低（线断/对端故障）只会被当成一串 framing error，无法区分 | 记录，不实现 |
| B5 | TX 无法在发送中被中止 | 一旦握手，整帧必须发完；只能靠复位打断 | TC_TX_07 |
| B6 | **TX/RX 配置可能不一致**：写 `transmit` 后立刻再写 `config` | TX 在写 `transmit` 时就锁定了配置，但要等一个 tick（S_SYNC）才开始发 start bit。在此之前 RX 还是 idle、`config_ready=1`，会立刻接受新配置 → 这一帧按旧配置发、按新配置收。实测（L3）：TX 按 115200 8N1 发 `0x03`，RX 已切到 8E1，收到 `03` 且 `err=01`（数据其实是对的，却报了假的 parity error）；发 `0x01` 时 `err=00`，不一致完全看不出来。如果改的是 baud 或 data_bits，后果应该是数据错乱（推断，未实测）。符合 spec 语义（TX 发送时才取配置，RX 立即生效），属于协议缺陷。软件规避：改 `config` 之前先轮询 `status[0]`，等 TX 空闲（这时 start bit 早已发出，RX 收帧期间 `config_ready=0` 会让 config 写自己阻塞到帧结束）。**L2 自动化复现（`tb_uart_top::test_b6`）**：结果与上面 L3 一致；规避写法下 `03`、`01` 均收对且 `err=00` | TC_TOP_08 |

---

## 8. 模块与文件对照

| 模块 | 文件 | spec 页 | 说明 |
|---|---|---|---|
| `baud_gen` | `rtl/baud_gen.v` | p6-p7, Fig 6 | 参数化 `OVERSAMPLE` = 1 或 16 |
| `uart_tx` | `rtl/uart_tx.v` | p8-p10, Fig 7, Table 1 | 1× baud_gen + 发送 FSM |
| `uart_rx` | `rtl/uart_rx.v` | p11-p13, Fig 8, Table 2 | 同步器 + 16× baud_gen + 接收 FSM |
| `uart_controller` | `rtl/uart_controller.v` | p16-p20, Fig 9, Table 3/4/5 | 4 寄存器 + 访问 FSM |
| `uart_top` | `rtl/uart_top.v` | p22, Fig 1 | 纯互连 |

| TB | 文件 | DUT | 说明 |
|---|---|---|---|
| L0 | `tb/unit/tb_baud_gen.sv` | `baud_gen` | 1× / 16× 两份实例 |
| L1 | `tb/unit/tb_uart_tx.sv` | `uart_tx` | tx_agent + line monitor |
| L1 | `tb/unit/tb_uart_rx.sv` | `uart_rx` | rx_agent + line driver（含 skew） |
| L1 | `tb/unit/tb_uart_controller.sv` | `uart_controller` | sys_agent + mock TX/RX |
| L2 | `tb/unit/tb_uart_top.sv` | `uart_top` | loopback + 外部对端 |

TB 公共代码在 `tb/common/`（接口、`*_agent_pkg`、`uart_tb_env_pkg`），编译顺序见 `tb/sim/filelist_tb.f`。
验证状态、回归与变异测试结果见 `docs/testplan.md` 第 7 节。

FSM 气泡图见 `docs/fsm_bubble_diagrams.md`（spec 四个模块均要求提交）。
验证计划见 `docs/testplan.md`。
