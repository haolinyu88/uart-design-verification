# UART 验证计划 (Test Plan) — v0.2

> DUT：`uart_top`（含 `uart_controller` / `uart_tx` / `uart_rx` / `baud_gen`）
> Spec 来源：`UART_project_final_2026.pdf`，经 `docs/spec_notes.md` 收敛后的版本
> 状态：**v0.2 — Phase 1 五个 TB 全部实现并回归通过（L0~L2），见第 7 节**
>
> 变更记录：
> - v0.1：计划初稿（RTL/TB 为骨架）
> - v0.2：TB 实现完成；FT_TOP_02 扩为 64 组；新增 FT_TOP_09/10（外部对端）；
>   3.6 scoreboard 已在 Phase 1 落地；新增第 7 节（实现状态 + 变异测试结果）
>
> 分两层：
> - **Phase 1（spec 要求）**：模块级 directed TB + 可复用 task，覆盖 spec 的提交要求
> - **Phase 2（面试级）**：`uart_top` 上的 UVM env + 功能覆盖率收敛 + SVA
>
> 本文档只定义**验证什么、怎么查、怎么证明查过了**。实现进度另记。

---

## 0. 验证层次与策略

| 层次 | DUT | TB | 目的 |
|---|---|---|---|
| L0 | `baud_gen` | `tb_baud_gen.sv` | 分频比 + 单周期脉冲（一切时序的地基） |
| L1 | `uart_tx` | `tb_uart_tx.sv` | 帧生成正确性，对照参考模型 |
| L1 | `uart_rx` | `tb_uart_rx.sv` | 帧解析 + 错误检测 + 频差容限 |
| L1 | `uart_controller` | `tb_uart_controller.sv` | 寄存器语义 + 三种副作用访问 + mock TX/RX |
| L2 | `uart_top` | `tb_uart_top.sv` | **loopback 端到端自检**（性价比最高） |
| L3 | `uart_top` | `tb/uvm/`（Phase 2） | 随机化 + 覆盖率收敛 + scoreboard |
| L4 | FPGA | ILA | spec 要求的板级 check-off |

**策略要点**
- L0 必须先绿。分频比错了，上面所有层的失败都会指向错误的方向。
- L2 的 loopback 是最高效的集成检查：一个 test 同时走通 controller + tx + rx + 两个 baud_gen。
  但它**频差为 0**（共用 125 MHz 时钟），所以频差容限必须在 L1 的 `tb_uart_rx` 里单独测。
  另外 loopback 有两个**结构性盲区**（v0.2 用变异测试实证，见 7.3）：
  1. RX 错误码通路：自己发的帧永远是好帧，`rx_error` 永远是 00；
  2. 时钟/分频参数的小偏差：TX 和 RX 用同一时钟、同一套分频公式，偏 3% 两边一起偏，loopback 照样收对。
  所以 `tb_uart_top` 额外接了一个**外部对端**（`uart_line_driver` 直接驱动 `rx` 线），补 TC_TOP_09/10。
- 所有检查都要是**自动判定**（`check()` + 参考模型），不能只靠看波形。
  spec 只要求提交波形截图，但波形不可回归。

---

## 1. Feature Map & Traceability Matrix

### 1.1 Baud 生成

| Feature ID | 描述 | Testcase ID | 检查机制 | Coverage ID |
|---|---|---|---|---|
| FT_BG_01 | 4 档波特率，1× 分频比正确（13021/6510/2170/1085） | TC_BG_01 | TB 周期测量 vs `expected_div()` | COV_BG_BAUD |
| FT_BG_02 | 4 档波特率，16× 分频比正确（814/407/136/68） | TC_BG_01 | 同上 | COV_BG_BAUD × COV_BG_OSR |
| FT_BG_03 | `baud_output` 为严格单周期脉冲 | TC_BG_02 | SVA `tick \|=> !tick` | — |
| FT_BG_04 | `clear` 能把计数器相位清零对齐 | TC_BG_03 | TB 测 clear 到首个 tick 的间隔 | COV_BG_CLEAR |
| FT_BG_05 | 复位后 `baud_output` 为 0，不产生杂散脉冲 | TC_BG_04 | SVA + TB 检查 | — |
| FT_BG_06 | 运行中切换 `baud_select` 不产生毛刺/双脉冲 | TC_BG_05 | SVA + 周期测量 | COV_BG_SWITCH |

### 1.2 发送器

| Feature ID | 描述 | Testcase ID | 检查机制 | Coverage ID |
|---|---|---|---|---|
| FT_TX_01 | 复位后 `tx=1`（idle high）、`tx_ready=1` | TC_TX_01 | TB 检查 + SVA | — |
| FT_TX_02 | ready-valid 握手正确捕获 5 个配置输入 | TC_TX_02 | 对照线上帧反推配置 | COV_TX_CFG |
| FT_TX_03 | start bit = 1 个 baud 周期的低电平 | TC_TX_03 | 线上帧 vs 参考模型 | COV_TX_CFG |
| FT_TX_04 | 7/8 个 data bit，**LSB first** | TC_TX_03/04 | 逐位比对参考模型 | COV_TX_CFG × COV_TX_DATA |
| FT_TX_05 | 7 bit 模式忽略 `tx_data[7]` | TC_TX_04 | 线上只出现 7 位 | COV_TX_CFG |
| FT_TX_06 | even/odd 校验位取值正确 | TC_TX_05 | `calc_parity()` 比对 | COV_TX_CFG |
| FT_TX_07 | `parity=NONE` 时不发校验位（帧长少 1 位） | TC_TX_05 | 帧总长度检查 | COV_TX_CFG |
| FT_TX_08 | 1/2 个 stop bit，电平为 1 | TC_TX_03 | 帧总长度 + 电平检查 | COV_TX_CFG |
| FT_TX_09 | 每位宽度 = `expected_div(baud,1) × 8ns` | TC_TX_03 | 边沿时刻测量（±1 时钟容差） | COV_TX_CFG |
| FT_TX_10 | 发送期间 `tx_ready=0`，发完恢复 1 | TC_TX_02 | SVA | — |
| FT_TX_11 | 背靠背连续发帧不丢数据 | TC_TX_06 | 帧计数 + 逐帧比对 | COV_TX_BTB |
| FT_TX_12 | 帧中途复位 → `tx` 立刻回 1，`tx_ready` 恢复 | TC_TX_07 | TB 检查 | COV_TX_RST |
| FT_TX_13 | `parity=RSVD(11)` 按 NONE 处理（决定 D3） | TC_TX_08 | 帧长度检查 | COV_TX_CFG |

### 1.3 接收器

| Feature ID | 描述 | Testcase ID | 检查机制 | Coverage ID |
|---|---|---|---|---|
| FT_RX_01 | `rx` 输入经 2 级同步器（决定 D2） | TC_RX_01 | 代码审查 + CDC lint；功能上不可直接观测 | — |
| FT_RX_02 | 检测 `rx` 下降沿进入接收 | TC_RX_02 | 功能性（能收到帧） | COV_RX_CFG |
| FT_RX_03 | 检测到 start 后拉低 `config_ready`（锁死本帧配置） | TC_RX_11 | SVA + 帧中途改配置测试 | COV_RX_CFGLOCK |
| FT_RX_04 | start bit 中点（第 8 tick）校验，低电平才继续 | TC_RX_08 | 假 start 注入 | COV_RX_FALSESTART |
| FT_RX_05 | 假 start（毛刺）放弃本帧且**不产生** `rx_valid` | TC_RX_08 | SVA + TB 检查 | COV_RX_FALSESTART |
| FT_RX_06 | 每 16 tick 采样一个 data bit，LSB first | TC_RX_02/03 | scoreboard 数据比对 | COV_RX_CFG × COV_RX_DATA |
| FT_RX_07 | 7 bit 模式输出右对齐（`{1'b0, shift[7:1]}`） | TC_RX_04 | 数据比对 | COV_RX_CFG |
| FT_RX_08 | 校验错检出 → `rx_error = 01` | TC_RX_05 | scoreboard 错误码比对 | COV_RX_ERR |
| FT_RX_09 | stop bit 错检出 → `rx_error = 10` | TC_RX_06 | 同上 | COV_RX_ERR |
| FT_RX_10 | 2 stop bit 时任一位错都报错 | TC_RX_06 | 同上 | COV_RX_ERR × COV_RX_CFG |
| FT_RX_11 | 无错时 `rx_error = 00` | TC_RX_02 | 同上 | COV_RX_ERR |
| FT_RX_12 | 错误优先级：parity 高于 stop（决定 D4） | TC_RX_07 | 双错注入 | COV_RX_ERR_BOTH |
| FT_RX_13 | `rx_valid` 在握手时拉低（FSM 之外实现） | TC_RX_09 | SVA | — |
| FT_RX_14 | idle 时可接受配置更新 | TC_RX_10 | 配置生效后发帧验证 | COV_RX_CFG |
| FT_RX_15 | 频差容限 ≥ ±3%（理论 ±4.2%） | TC_RX_12 | skew 扫描找边界 | COV_RX_SKEW |
| FT_RX_16 | 背靠背帧（零间隔）不丢帧 | TC_RX_13 | 帧计数 | COV_RX_BTB |
| FT_RX_17 | 帧中途复位干净恢复，无虚假 `rx_valid` | TC_RX_14 | SVA + TB 检查 | COV_RX_RST |

### 1.4 控制器

| Feature ID | 描述 | Testcase ID | 检查机制 | Coverage ID |
|---|---|---|---|---|
| FT_CT_01 | 复位后 `system_ready=1`，所有 valid=0 | TC_CTRL_01 | TB 检查 | — |
| FT_CT_02 | 握手时捕获 `address`/`write`/`write_data` | TC_CTRL_02 | 读回验证 | COV_CT_ACCESS |
| FT_CT_03 | `config` 读写回环；写 8'hFF 读回 8'h3F（高 2 bit 丢弃） | TC_CTRL_03 | 读回比对 | COV_CT_ACCESS |
| FT_CT_04 | `status` 只读；高 5 bit 读回 0 | TC_CTRL_04 | 读回比对 + 写无副作用 | COV_CT_ACCESS |
| FT_CT_05 | `status[0]` 实时反映 `tx_ready`（决定 D5） | TC_CTRL_04 | 发送中/后分别读 | COV_CT_STATUS |
| FT_CT_06 | `status[2:1]` 仅在 RX 取数握手时更新（决定 D6） | TC_CTRL_08 | 多次 push 不同错误码 | COV_CT_STATUS |
| FT_CT_07 | `transmit` 只写，读回 8'h00 | TC_CTRL_05 | 读回比对 | COV_CT_ACCESS |
| FT_CT_08 | `receive` 只读，写入被忽略 | TC_CTRL_05 | 写后读回不变 | COV_CT_ACCESS |
| FT_CT_09 | 写 `config` → 下发到 RX，`config_valid` 握手一次 | TC_CTRL_06 | 接口监视 + SVA | COV_CT_SIDE |
| FT_CT_10 | 写 `transmit` → `tx_*` 等于**当前 config 寄存器**内容 | TC_CTRL_07 | 接口监视比对 | COV_CT_SIDE |
| FT_CT_11 | 读 `receive` → 拉 `rx_ready` 取数，数据/错误码入寄存器 | TC_CTRL_08 | mock RX + 读回 | COV_CT_SIDE |
| FT_CT_12 | 读返回通道 `system_read_valid` 等 ready 握手 | TC_CTRL_10 | back pressure 测试 + SVA | COV_CT_BP |
| FT_CT_13 | 背压下 valid 不提前撤销、payload 稳定 | TC_CTRL_10 | SVA | COV_CT_BP |
| FT_CT_14 | **已知缺陷 B2**：读 `receive` 无超时会挂死 | TC_CTRL_09 | 看门狗 → 记为 KNOWN_ISSUE | — |

### 1.5 集成

| Feature ID | 描述 | Testcase ID | 检查机制 | Coverage ID |
|---|---|---|---|---|
| FT_TOP_01 | loopback 单帧数据正确 | TC_TOP_01 | 写 transmit / 读 receive 比对 | COV_TOP_CFG |
| FT_TOP_02 | 64 组配置（48 合法 + 16 组 parity=RSVD）全部 loopback 通过 | TC_TOP_02 | 同上 + TX 线上帧逐位比对 | COV_TOP_CFG（交叉） |
| FT_TOP_03 | 256 个数据值全部 loopback 通过 | TC_TOP_03 | 同上 | COV_TOP_DATA |
| FT_TOP_04 | 连续多帧不丢失、不 overrun | TC_TOP_04 | 帧计数 | COV_TOP_BTB |
| FT_TOP_05 | 中途改配置立刻生效 | TC_TOP_05 | 改后发帧验证 | COV_TOP_CFG |
| FT_TOP_06 | 帧中途复位后系统可恢复 | TC_TOP_06 | 复位后再 loopback | COV_TOP_RST |
| FT_TOP_07 | **已知缺陷 B1**：overrun 丢数据且无错误码 | TC_TOP_07 | 行为记录 → KNOWN_ISSUE | — |
| FT_TOP_08 | **已知缺陷 B6**：写 `transmit` 后立刻写 `config`，TX/RX 配置不一致 | TC_TOP_08 | 行为记录 → KNOWN_ISSUE | — |
| FT_TOP_09 | 外部对端注入 parity / stop 错误，`status[2:1]` 经寄存器正确上报 | TC_TOP_09 | top_model 比对 data + 错误码 | CR_ERR（top） |
| FT_TOP_10 | 外部对端 ±3% 频偏下系统级接收正确 | TC_TOP_10 | top_model 比对 | — |

---

## 2. Testcase 场景（可执行细节）

> 只写非平凡的。TC_BG_01 这类纯扫描型在上面的矩阵里已经说清了。

### TC_BG_01 — 分频比全扫描

- **目标**：验证 8 组（4 baud × 2 OSR）分频比与理论值完全一致。
- **激励**：同一 TB 内实例化 `OVERSAMPLE=1` 与 `OVERSAMPLE=16` 两份 DUT（spec p7 要求）；
  依次设 `baud_select = 00/01/10/11`，每档稳定后连续测量 **10 个** tick 间隔。
- **期望检查**：10 次测量值必须**全部相等**（不是取平均——取平均会掩盖抖动），
  且等于 `expected_div(baud, osr)`。期望值：

  | baud | 1× | 16× |
  |---|---|---|
  | 9600 | 13021 | 814 |
  | 19200 | 6510 | 407 |
  | 57600 | 2170 | 136 |
  | 115200 | 1085 | 68 |

### TC_TX_04 — 7-bit 模式与 `data[7]` 屏蔽

- **目标**：验证 7 bit 模式下 `tx_data[7]` 被完全忽略。
- **激励**：`data_bits=0`，`tx_data = 8'hFF`，parity 分别取 NONE / ODD / EVEN。
- **期望检查**：
  1. 线上 data 段只有 **7 个** 1，帧总长 = 1+7+(0或1)+1；
  2. 校验位按 `data[6:0]`（7 个 1，奇数）计算：even → 1，odd → 0；
     若 RTL 误把 `data[7]` 算进去（8 个 1，偶数）会得到相反值 → 这个 case 能直接抓出来。
- **为什么重要**：这是 7/8 bit 可配置设计里最高频的 bug，且 8 bit 的测试完全覆盖不到。

### TC_RX_08 — 假 start bit（毛刺）抑制

- **目标**：`rx` 短暂拉低后恢复，接收器必须放弃本帧且不产生 `rx_valid`。
- **激励**：`rx` 拉低 `N` 个过采样 tick 后拉回 1，`N` 扫 1 / 4 / 7（均小于 8）。
- **期望检查**：
  1. FSM 在 start 中点采样时看到 1 → 回 `S_IDLE`；
  2. 整个过程 `rx_valid` 始终为 0；
  3. `config_ready` 先拉低（进 `S_START`）、放弃后重新拉高。
- **边界**：`N=8` 恰好在采样点，属于不确定区，单独记录实际行为，不作为 PASS/FAIL 判据。

### TC_RX_07 — 双错同时注入（优先级）

- **目标**：验证决定 D4（parity 优先于 stop）。
- **激励**：parity 使能，同时翻转校验位 **和** 把 stop bit 置 0。
- **期望检查**：`rx_error == 2'b01`（ERR_PARITY），不是 `2'b10`。
- **备注**：这是本设计自定的行为，spec 未定义。若评分方有不同要求，改这一条即可。

### TC_RX_12 — 频差容限扫描

- **目标**：量化接收器对收发频差的容忍度，与理论值 ±4.2% 比对。
- **激励**：`skew_ppm` 从 0 开始，按 ±5000 ppm（±0.5%）步进扫到 ±50000 ppm（±5%）；
  每个点在最长帧配置（8 data + parity + 2 stop = 12 bit）下发 20 帧。
- **期望检查**：
  - |skew| ≤ 3%：全部帧零错误；
  - |skew| ≥ 5%：开始出现 framing / parity error；
  - 记录首次出错的 skew 值，与 0.5/12 = 4.17% 的理论边界比对，偏差应在 ±1% 内。
- **备注**：spec 没要求这个 test。它是本项目最能体现"理解协议而非只会写 RTL"的一条。

### TC_CTRL_07 — 写 `transmit` 的配置复制语义

- **目标**：验证 TX 拿到的是**写 transmit 那一刻 config 寄存器的内容**（spec p19）。
- **激励**：
  1. 写 config = A（9600/7bit/odd/2stop）；
  2. 写 transmit = 8'h5A → 监视 `tx_*`，应为 A；
  3. 写 config = B（115200/8bit/even/1stop）；
  4. 写 transmit = 8'hA5 → 监视 `tx_*`，应为 B。
- **期望检查**：两次 `tx_*` 分别匹配 A 和 B；步骤 3 **不应**影响已经发出的第 1 笔请求。
- **陷阱**：若 RTL 在 `S_DECODE` 里读的是"下一拍的 `reg_config`"，步骤 2 会拿到旧值。

### TC_CTRL_09 — 读 `receive` 无数据（已知缺陷 B2）

- **目标**：记录"线上无 UART 流量时读 receive"的实际行为。
- **激励**：复位后不调 mock RX，直接 `reg_read(ADDR_RECEIVE)`。
- **期望检查**：controller 停在 `S_RX_WAIT`，`system_ready` 保持 0 超过 1000 个周期。
- **判定**：**记为 KNOWN_ISSUE，不记 FAIL**（这是按 spec 实现的必然结果）。
  TB 用看门狗跳出，并在 log 里打 `KNOWN_ISSUE: B2` 便于回归过滤。
- **输出**：这一条应该变成一份 bug report / 设计反馈（建议加超时位或 `rx_valid` 状态位，
  让软件可以先查 status 再读 receive）。
- **实测（v0.2）**：`tb_uart_controller::test_b2` —— `system_ready` 保持 0 超过 2000 周期；
  随后 mock RX 送一帧，controller 立即完成握手并恢复正常访问。

### TC_TOP_03 — 256 数据值全扫描 loopback

- **目标**：用最小代价抓出移位方向错、7-bit 对齐错、校验极性错。
- **激励**：115200 / 8bit / even / 1stop，`data` 从 8'h00 扫到 8'hFF，每个值一帧。
- **期望检查**：每帧 `read(receive) == 写入值`，且 `status[2:1] == 00`。
- **成本估算**：115200 baud、11-bit 帧 ≈ 95 µs/帧 × 256 ≈ **24 ms** 仿真时间，可接受。
- **为什么值钱**：这三类 bug 在 `0x55`/`0xAA` 这类对称数据上可能"碰巧"通过，全扫描跑不掉。

### TC_TOP_08 — 写 `transmit` 后立刻写 `config`（已知缺陷 B6）

- **目标**：记录 TX 已锁定配置、但 start bit 还没发出时改配置的系统行为。
- **激励**：`config=8'h07`（115200 8N1）→ 写 `transmit=8'h03` → **紧接着**写 `config=8'h27`（115200 8E1）→ 读 `receive` → 读 `status`。
  再换 `8'h01`（parity 碰巧对上），证明这种情况可能完全不报错。
- **期望（按 spec 实现的必然结果）**：TX 按 8N1 发，RX 按 8E1 收。实测：`8'h03` → 收到 `03`、`err=01`（假 parity error）；`8'h01` → 收到 `01`、`err=00`。
- **判定**：**记为 KNOWN_ISSUE: B6，不记 FAIL**。
- **对照**：先轮询 `status[0]==1` 再改 `config`，同样的序列必须收对、`err=00`（实测两个数据都通过）。
- **实现**：`tb_uart_top::test_b6`。B6 场景期间 `top_model.mute=1`（不计 FAIL，只打印 `KNOWN_ISSUE: B6`），
  结束后把模型的 `st_err` 同步成实际读到的错误码再解除 mute，后续检查不受污染。

### TC_TOP_09 — 外部对端错误注入（`seq_ext_errors`，v0.2 新增）

- **目标**：证明 `rx_error` 从 `uart_rx` → `uart_controller` → `status[2:1]` 的整条通路接线正确。
- **为什么 loopback 不够**：自己发的帧永远没有错，`rx_error` 恒为 00，两根错误码线**接反了也看不出来**
  （变异体 P2 = `rx_error` 两位互换，loopback 全绿，只有本条抓到）。
- **激励**：`uart_line_driver` 直接驱动 `rx` 线（loopback 关闭），115200 / 8bit，
  parity ∈ {NONE, ODD, EVEN} × stop ∈ {1, 2}，每组发：无错 / parity 错 / 第 1 个 stop 错 / 第 2 个 stop 错（2 stop 时）/
  parity + stop 双错（期望按 D4 报 parity）。每组结束 `drain()` 后再换配置。
- **期望检查**：top_model 按注入的错误算期望 data + err，读 `receive` 后读 `status` 比对 `status[2:1]`。
- **覆盖**：top 级 `CR_ERR`（none / parity / stop，`11` 为 illegal_bin）。

### TC_TOP_10 — 外部对端频偏（`seq_ext_skew`，v0.2 新增）

- **目标**：证明 `uart_top` 给 RX 的时钟频率 / 分频参数是对的。
- **为什么 loopback 不够**：TX、RX 共用 125 MHz、同一套分频公式。RX 的 `CLK_FREQ_HZ` 错 3%（变异体 P6），
  loopback 两边"一起错"，相对频差仍为 0，照样收对。只有和一个**独立的参考时钟**比才能发现。
- **激励**：8E2（12 位最长帧），115200 与 9600 两档，对端 skew = −3% / +3%，帧间 2 bit 空闲。
- **期望检查**：全部帧数据正确、`err=00`（RX 单元 TB 已证明 |skew| ≤ 3% 必须零错，理论边界 4.17%）。
- **实测**：正常 RTL 零错；P6 变异体在这里报 11 个错。

---

## 3. 检查与断言（SVA）计划

### 3.1 接口协议断言（可复用，建议 bind 到所有 5 个 ready-valid 接口）

写成一个参数化的 `ready_valid_sva` 检查器模块，bind 五次：

| 断言 | 属性 | 说明 |
|---|---|---|
| `AST_RV_VALID_STABLE` | `valid && !ready \|=> valid` | valid 拉高后握手前不得撤销（本设计追加的约定 D/第 4 节第 5 条） |
| `AST_RV_PAYLOAD_STABLE` | `valid && !ready \|=> $stable(payload)` | valid 期间 payload 必须稳定 |
| `AST_RV_NO_X` | `valid \|-> !$isunknown(payload)` | valid 时 payload 不得有 X |
| `AST_RV_RST` | `!reset_n \|=> !valid` | 复位时所有 valid 必须为 0 |

### 3.2 baud_gen

| 断言 | 属性 |
|---|---|
| `AST_BG_PULSE1` | `baud_output \|=> !baud_output`（严格单周期，对应 FT_BG_03） |
| `AST_BG_RST` | `!reset_n \|=> !baud_output` |

### 3.3 uart_tx

| 断言 | 属性 |
|---|---|
| `AST_TX_IDLE_HIGH` | `state == S_IDLE \|-> tx`（idle 必须高） |
| `AST_TX_RST_HIGH` | `!reset_n \|=> tx`（复位后必须高，否则对端看到假 start） |
| `AST_TX_BUSY_NOT_READY` | `state != S_IDLE \|-> !tx_ready`（发送中不接受新请求） |
| `AST_TX_STOP_HIGH` | `state == S_STOP \|-> tx` |
| `AST_TX_START_LOW` | `state == S_START \|-> !tx` |
| `AST_TX_FRAME_DONE` | `$fell(tx) \|-> ##[1:$] (state == S_IDLE)`（每帧最终结束，liveness） |

### 3.4 uart_rx

| 断言 | 属性 |
|---|---|
| `AST_RX_CFG_LOCK` | `state != S_IDLE \|-> !config_ready`（帧接收期间不接受配置，对应 FT_RX_03） |
| `AST_RX_VALID_CLR` | `rx_ready && rx_valid \|=> !rx_valid \|\| $past(state) == S_DONE` |
| `AST_RX_DONE_1CYC` | `state == S_DONE \|=> state == S_IDLE`（S_DONE 只停 1 拍） |
| `AST_RX_NO_FALSE_VALID` | 假 start 场景下不产生 `rx_valid`（用 cover + 定向 test 代替更简单） |
| `AST_RX_SYNC` | `rx_sync1/rx_sync2` 必须打上 `ASYNC_REG`（lint 规则，不是 SVA） |

### 3.5 uart_controller

| 断言 | 属性 |
|---|---|
| `AST_CT_RO_WRITE` | 写 status/receive 时 `reg_config`/`reg_transmit` 必须 `$stable` |
| `AST_CT_RD_PAD` | `system_read_valid && req_addr==STATUS \|-> system_read_data[7:3] == 0` |
| `AST_CT_RD_PAD2` | `system_read_valid && req_addr==CONFIG \|-> system_read_data[7:6] == 0` |
| `AST_CT_TX_WO` | `system_read_valid && req_addr==TRANSMIT \|-> system_read_data == 0` |
| `AST_CT_ONE_HOT_VALID` | `tx_valid`/`config_valid`/`rx_ready` 不得同时为 1（FSM 互斥，证明状态编码正确） |
| `AST_CT_NO_DEADLOCK` | `state == S_IDLE \|-> system_ready`（idle 必须可接受访问） |

### 3.6 Scoreboard（端到端）— v0.2 已在 Phase 1 落地

原计划放 Phase 2，实际在 Phase 1 的分层 TB 里已经实现（无 UVM，结构对齐 UVM）：

| 方向 | 实现 | 说明 |
|---|---|---|
| TX 线上 | `TX_LINE_SB`（`uart_scoreboard`） | 写 `transmit` 时 top_model 把**当时的 config 快照** + 数据推入期望，tx 线 monitor 按同一配置解帧，逐帧比对 |
| RX → 寄存器 | `top_model.rx_exp` | 期望来源：tx 线 monitor（loopback）或 line_driver（外部对端）；读 `receive` 时阻塞取期望（最长 30 ms）比对 data，同时更新 `st_err` |
| 寄存器 | `ctrl_model` / `top_model` 影子寄存器 | 每次写更新影子，每次读比对；`status[0]` 用实时 `tx_ready`（D5） |
| 单元级 | `uart_scoreboard`（tx/rx TB） | `compare_payload` / `compare` / `compare_exact` 三档严格度 |

- **延迟容忍**：UART 严格顺序，全部用 FIFO（mailbox）匹配，无 out-of-order。
- **静默窗口**：KNOWN_ISSUE 场景用 `mute` 关闭比对，结束后同步模型状态再打开。
- **防"假绿"**：所有 TB 的 scoreboard / 检查器都经过变异测试验证（见 7.3）。

---

## 4. 覆盖率计划

### 4.1 功能覆盖组

| Coverage ID | 采样点 | Bins |
|---|---|---|
| `COV_BG_BAUD` | `baud_select` | 4 个值全覆盖 |
| `COV_BG_OSR` | `OVERSAMPLE` 参数 | 1, 16（两份实例各自采样） |
| `COV_BG_CLEAR` | `clear` 脉冲 | 发生过 |
| `COV_BG_SWITCH` | `baud_select` 跳变 | 4×4 = 16 种转移（含自己到自己） |
| `COV_TX_CFG` | 握手时的 `{baud, data_bits, stop_bits, parity}` | 见 4.2 交叉 |
| `COV_TX_DATA` | `tx_data` | `0x00`, `0xFF`, `0x55`, `0xAA`, walking-1(8), walking-0(8), 其余随机 |
| `COV_TX_BTB` | 相邻两帧间隔 | 0 拍（背靠背）, 1~10 拍, >10 拍 |
| `COV_TX_RST` | 复位发生时的 `state` | 6 个状态各至少一次 |
| `COV_RX_CFG` | 帧接收时锁存的配置 | 见 4.2 交叉 |
| `COV_RX_DATA` | `rx_data` | 同 `COV_TX_DATA` |
| `COV_RX_ERR` | `rx_error` | `00`, `01`, `10`（`11` 不应出现 → 设为 illegal_bin） |
| `COV_RX_ERR_BOTH` | 双错注入场景 | 发生过 |
| `COV_RX_FALSESTART` | 假 start 的低电平 tick 数 | 1, 2~7, 8（边界） |
| `COV_RX_SKEW` | `skew_ppm` | 0, ±(0,1%], ±(1,3%], ±(3,5%] |
| `COV_RX_CFGLOCK` | 帧接收期间尝试改配置 | 发生过 |
| `COV_RX_BTB` | 帧间隔 | 0 位, <1 位, 1~10 位, >10 位 |
| `COV_RX_RST` | 复位发生时的 `state` | 6 个状态各至少一次 |
| `COV_CT_ACCESS` | `{address, write}` | 4×2 = 8 种组合全覆盖 |
| `COV_CT_STATUS` | 读 status 时的 `{tx_ready, rx_error}` | 2×3 = 6 种 |
| `COV_CT_SIDE` | 三种副作用访问 | 写 config / 写 transmit / 读 receive 各至少一次 |
| `COV_CT_BP` | 对端 ready 延迟拍数 | 0, 1, 2~5, >5 |
| `COV_TOP_CFG` | loopback 的配置 | 见 4.2 交叉 |
| `COV_TOP_DATA` | loopback 数据 | 256 个值全覆盖（auto bins） |
| `COV_TOP_BTB` | 连续帧数 | 1, 2~4, 5~16（帧间空闲 < 2 bit 算"连续"；每个 burst 前先 drain + 空 4 bit，避免与上一段合并） |
| `COV_TOP_RST` | 复位注入点 | TX 发送中 / RX 接收中 / 寄存器访问中 |

### 4.2 关键交叉覆盖

**CR_CFG_FULL（核心指标）** — `baud × data_bits × stop_bits × parity`

```
4 × 2 × 2 × 3 = 48 个合法组合, 要求 100%
```

这是本项目最重要的覆盖目标：spec 的全部可配置性都在这 48 格里。
`parity = RSVD(11)` 单独建一个 bin（4×2×2×1 = 16 格），不计入 48 的分母，
但要求至少命中 1 次（验证决定 D3）。

**CR_ERR_CFG** — `rx_error × data_bits × stop_bits × parity`

```
错误类型 × 帧格式。重点格子:
  ERR_PARITY × parity=ODD / parity=EVEN          (校验错在两种极性下都要测)
  ERR_STOP   × stop_bits=1 / stop_bits=0          (单/双停止位都要测)
  ERR_NONE   × 全部 48 组                          (无错是基线)
illegal: ERR_PARITY × parity=NONE  (没有校验位就不可能有校验错)
```

**CR_DATA_CFG** — `data_bits × data 的 bit7`

```
data_bits=0(7bit) × data[7]=1   <-- 必须命中: 验证 data[7] 被忽略 (FT_TX_05/FT_RX_07)
```
这一格是 7-bit 对齐 bug 的唯一捕捉点，单独列出来防止被遗漏。

**CR_RST_STATE** — `复位 × FSM 状态`（TX 6 态 / RX 6 态 / CTRL 6 态）

### 4.3 代码覆盖率目标与预期排除

| 指标 | 目标 |
|---|---|
| Statement / Branch | 100%（RTL 很小，没有借口） |
| Toggle | ≥ 98% |
| FSM state / transition | 100% state，≥ 95% transition |

**预期排除项（需在 exclusion 文件里写明理由）**
1. `parity = 2'b11` 相关分支：若按决定 D3 与 NONE 合并实现，则无独立分支，不需排除；
   若单独写了分支，则该分支为 defensive code。
2. `baud_gen` 中未被选中的 3 个计数器的 tick 输出路径——实际会被 4 档扫描全覆盖，**不应排除**。
3. FSM `default` 分支（不可达状态）：defensive code，排除。
4. `rx_error == 2'b11`：设为 illegal_bin，不是排除项。

---

## 5. 执行顺序与出口条件

| 阶段 | 内容 | 出口条件 |
|---|---|---|
| P0 | `tb_baud_gen` | TC_BG_01~05 全绿；8 组分频比精确匹配 |
| P1a | `tb_uart_tx` | TC_TX_01~08 全绿；`CR_CFG_FULL` 48/48 |
| P1b | `tb_uart_rx` | TC_RX_01~14 全绿；`CR_ERR_CFG` 关键格子全中；TC_RX_12 边界与理论值吻合 |
| P1c | `tb_uart_controller` | TC_CTRL_01~10 全绿（B2 记 KNOWN_ISSUE）；`COV_CT_ACCESS` 8/8 |
| P2 | `tb_uart_top` loopback + 外部对端 | TC_TOP_01~10 全绿（B1、B6 记 KNOWN_ISSUE）；`COV_TOP_DATA` 256/256 |
| P3 | UVM env（面试加分项） | 随机回归 ≥ 500 seed 零 fail；功能覆盖率 ≥ 99%；代码覆盖率达标 |
| P4 | FPGA + ILA | spec 要求的 4 组 ILA 截图 + check-off |

**全局出口条件**
- 所有断言零 fail（KNOWN_ISSUE 除外，且已登记在 `docs/bug_reports/`）
- `CR_CFG_FULL` = 48/48
- 每个已知缺陷（B1~B6）都有对应的测试记录和一份设计反馈

**当前状态（v0.2）**：P0 / P1a / P1b / P1c / P2 已达成（证据见第 7 节）；P3、P4 未开始。
全局出口条件中"`docs/bug_reports/` 登记"和"每个缺陷一份设计反馈"**尚未完成**（目前只记在 `spec_notes.md` §7）。

---

## 6. 待确认事项

| # | 问题 | 当前假设 | 影响 |
|---|---|---|---|
| Q1 | `parity=RSVD` 的期望行为 | 按 NONE 处理（D3） | TC_TX_08 的判据 |
| Q2 | parity + stop 双错的上报优先级 | parity 优先（D4） | TC_RX_07 的判据 |
| Q3 | `status[0]` 实时值 vs 锁存值 | 实时（D5） | TC_CTRL_04 的判据 |
| Q4 | 评分是否要求实现 overrun 检测 | 不要求，按 spec 保留缺陷 B1 | 是否要改 RTL 加 FIFO |
| Q5 | FPGA 板型与管脚约束 | 未知，等 spec p22 提到的"另一份文档" | `fpga/` 下的 XDC |

---

## 7. 实现状态与验证证据（v0.2）

### 7.1 TB 架构（Phase 1，分层、无 UVM、结构对齐 UVM）

| 层 | 文件 | 对应 UVM 概念 |
|---|---|---|
| 公共 | `tb/common/uart_tb_pkg.sv`（类型/常量/参考函数） | — |
| 接口 | `uart_if` / `tx_req_if` / `rx_host_if` / `sys_if` | virtual interface；wire + `*_o` 驱动变量，同一接口可做 master / slave / 被动监视 |
| env 公共类 | `uart_tb_env_pkg`：`tb_report`、`uart_txn`、`uart_mbox_fanout`、`uart_scoreboard`、`rdy_gen` | report server / seq_item / analysis_port / scoreboard |
| agent | `line_agent_pkg`（线上 driver/monitor）、`tx_agent_pkg`、`rx_agent_pkg`、`sys_agent_pkg` | agent（按 virtual interface 分包，避开 vsim-8451） |
| 顶层 | `tb/unit/tb_*.sv`：model + coverage + env + sequences + tests + SVA | env / test / sequence |

关键实现约定：
- `tb_report::max_errors`（相当于 UVM `max_quit_count`）：错误洪水时提前结束；top TB 设为 500。
- driver 的 `on_edge` 对齐：从阻塞 `get` 拿到的事务先 `@(cb)` 再驱动，避免 clocking block 非边沿驱动被吞。
- `sys_driver.idle()` 用 `n_rsp_pending` 计数而不是 `mailbox.num()`，避免 put/get 交接窗口误判空闲。
- 从设备 ready 策略统一用 `rdy_gen`（ALWAYS / RANDOM / MANUAL，延迟分桶 0 / 1 / 2~5 / 6~12）。

### 7.2 回归结果

编译：QuestaSim 10.6c，单 library，顺序见 `tb/sim/filelist_tb.f`。

| TB | Seeds | 结果 | 功能覆盖率 |
|---|---|---|---|
| `tb_baud_gen` | 3 | errors = 0 | 100% |
| `tb_uart_tx` | 3 | errors = 0 | 100% |
| `tb_uart_rx` | 3 | errors = 0 | 100% |
| `tb_uart_controller` | 3 | errors = 0（B2 = KNOWN_ISSUE） | COV_CT_ACCESS / SIDE / STATUS / BP、CR_RST_STATE 全 100% |
| `tb_uart_top` | 3 | errors = 0（B1、B6 = KNOWN_ISSUE） | COV_TOP_CFG / DATA / BTB、CR_ERR 全 100% |

全部 `Warnings: 0`。单次运行规模（约）：controller 写 741 / 读 642 次比对；
top 约 405 个 TX 帧、426 次 `receive` 读比对、外部对端 23 + 16 帧。

### 7.3 变异测试（mutation testing）—— 证明 TB 不是"瞎的"

方法：对 RTL 副本做单点人工注错，跑对应 TB，要求每个变异体都至少被一个检查抓到。
（变异体只存在于 scratchpad，**未改动 `rtl/`**。）

| DUT | 变异体 | 抓到 | 备注 |
|---|---|---|---|
| `baud_gen` | 7 | 7/7 | |
| `uart_tx` | T1~T8 | 8/8 | |
| `uart_rx` | M1~M5 | 5/5 | M3 靠 glitch 测试、M4 靠 done_vs_read、M5 只有 TC01 抓到 |
| `uart_controller` | C1~C12 | 12/12 | C9 bus 配置未锁存；C10 status err 在 rx_valid 时更新；C11 receive 返回旧值；C12 rx_ready 粘住 |
| `uart_top` | P1~P6 | 6/6 | 见下表 |

`uart_top` 变异体明细（集成级最有价值的一组）：

| # | 注入的错误 | 谁抓到 | 启示 |
|---|---|---|---|
| P1 | TX 的 data_bits / stop_bits 接反 | TX_LINE_SB | 线上逐帧比对是必要的，只看 loopback 数据不够 |
| P2 | `rx_error` 两位互换 | **只有** TC_TOP_09 | loopback 盲区 1：错误码通路 |
| P3 | RX parity 两位互换 | top_model | |
| P4 | RX 的 baud 取了 TX 的配置 | top_model | |
| P5 | `rx_ready` 恒为 1 | rx_host_mon + top_model | |
| P6 | RX `CLK_FREQ_HZ` × 1.03 | **只有** TC_TOP_10（11 个错） | loopback 盲区 2：共时钟下相对频差为 0 |

P4、P5 会一直跑到 2 s 仿真超时（墙钟约 6 分钟）才结束——抓到了，但说明 top TB 缺一个
"期望帧迟迟不来"的早停看门狗，属于可改进项。

### 7.4 已知缺陷的实测记录（详见 `spec_notes.md` §7）

| 缺陷 | Testcase | 实测现象 |
|---|---|---|
| B1 | TC_TOP_07 | 连发 11 / 22 / 33 不读，最后只读到 33，前两帧被覆盖，错误码 00 |
| B2 | TC_CTRL_09 | `system_ready` 低 2000+ 周期；来一帧后恢复 |
| B6 | TC_TOP_08 | `03` → 收 `03`、err=01（假 parity 错）；`01` → 收 `01`、err=00；轮询 `status[0]` 规避后均正确 |
