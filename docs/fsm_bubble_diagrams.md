# FSM 气泡图与状态说明

> spec 要求 `uart_tx` / `uart_rx` / `uart_controller` 三个模块各提交一份气泡图 +
> 每个状态的用途、动作、跳转条件说明（p10 / p14 / p21）。
> spec 允许手绘 —— 本文档是文字版母本，手绘时按这里的内容抄即可。
>
> `baud_gen` 没有 FSM（只是 4 个分频计数器 + mux），不需要气泡图。

通用约定：
- 所有状态机都是单时钟域（125 MHz），同步低有效复位。
- 复位态一律是 `S_IDLE`。
- 图中标 `[tick]` 的跳转条件表示**必须与 `baud_output` 脉冲同时成立**；
  未标的跳转在系统时钟域逐拍判断。

---

## 1. `uart_tx` 发送 FSM（6 态）

```
                         ┌──────────────────────────────────────────┐
                         │                                          │
                         ▼                                          │
                   ┌───────────┐                                    │
       reset ─────►│  S_IDLE   │  tx=1, tx_ready=1                  │
                   └─────┬─────┘                                    │
                         │ tx_ready && tx_valid                     │
                         │ (锁存 5 个配置, tx_ready<=0)              │
                         ▼                                          │
                   ┌───────────┐                                    │
                   │  S_SYNC   │  tx=1   等 baud 相位                │
                   └─────┬─────┘                                    │
                         │ [tick]                                   │
                         ▼                                          │
                   ┌───────────┐                                    │
                   │  S_START  │  tx=0   发 start bit               │
                   └─────┬─────┘                                    │
                         │ [tick]                                   │
                         ▼                                          │
                   ┌───────────┐                                    │
            ┌─────►│  S_DATA   │  tx=shift_reg[0]                   │
            │      └─────┬─────┘                                    │
            │ [tick] &&  │ [tick] && last_data_bit                  │
            │ !last      │                                          │
            └────────────┤                                          │
                         ├──── parity==NONE ────────┐               │
                         │                          │               │
                         ▼ parity!=NONE             │               │
                   ┌───────────┐                    │               │
                   │ S_PARITY  │ tx=parity_latched  │               │
                   └─────┬─────┘                    │               │
                         │ [tick]                   │               │
                         ▼                          ▼               │
                   ┌─────────────────────────────────────┐          │
            ┌─────►│             S_STOP                  │ tx=1     │
            │      └─────────────────┬───────────────────┘          │
            │ [tick] && !last_stop   │ [tick] && last_stop          │
            └────────────────────────┤  (tx_ready<=1)               │
                                     └──────────────────────────────┘
```

| 状态 | 用途 | 动作 | 跳出条件 |
|---|---|---|---|
| `S_IDLE` | 等 controller 的发送请求 | `tx=1`（idle high），`tx_ready=1` | 握手 `tx_ready && tx_valid` → `S_SYNC`，同时锁存 baud/data_bits/data/stop_bits/parity 并算好 parity，拉低 `tx_ready` |
| `S_SYNC` | 等 baud 相位对齐 | `tx=1` | `baud_tick` → `S_START` |
| `S_START` | 发 start bit，持续 1 个 baud 周期 | `tx=0` | `baud_tick` → `S_DATA` |
| `S_DATA` | 逐位发数据，LSB first | `tx=shift_reg[0]`；每个 tick 右移一位、`bit_cnt` 加一 | `baud_tick && last_data_bit` → 有校验则 `S_PARITY`，否则 `S_STOP` |
| `S_PARITY` | 发校验位 | `tx=parity_latched` | `baud_tick` → `S_STOP` |
| `S_STOP` | 发 1 或 2 个 stop bit | `tx=1`；每个 tick `stop_cnt` 加一 | `baud_tick && last_stop_bit` → `S_IDLE`，拉高 `tx_ready`，计数器清零 |

**要点**
- `S_IDLE` 的握手逻辑**不加** `baud_tick` 使能（spec p8），否则响应会被拖慢一个 baud 周期。
- `S_SYNC` 之后每个状态恰好停留一个 baud 周期，靠 `baud_tick` 保证。
- `parity_latched` 在握手那一拍算好并锁存；不能从 `shift_reg` 实时算（它会被移位）。

---

## 2. `uart_rx` 接收 FSM（6 态）

接收 FSM 要同时管两件事（spec p12）：实时监视 `rx` 线 + 响应配置更新。
配置更新**不占用状态**：它在 `S_IDLE` 由 `config_ready && config_valid` 握手完成，
是一条自环。

```
                      配置更新自环 (cfg_handshake)
                         ┌──────────┐
                         │          │
                         ▼          │
                   ┌───────────────────┐
       reset ─────►│      S_IDLE       │  config_ready=1
                   │ 监视 rx 线        │  (等 rx 下降沿)
                   └─────┬─────────────┘◄──────────────────┐
                         │ rx_fall                         │
                         │ (config_ready<=0 锁死本帧配置)   │
                         │ (baud_clear 对齐 tick 相位)      │
                         ▼                                 │
                   ┌───────────────────┐                   │
                   │     S_START       │                   │
                   │ 等 8 tick 到中点  │                   │
                   └──┬─────────────┬──┘                   │
       sample && rx==1│             │ sample && rx==0      │
       (假 start/毛刺)│             │ (确认真 start)        │
                      └─────────────┼──────────────────────┤
                                    ▼                      │
                   ┌───────────────────┐                   │
            ┌─────►│      S_DATA       │ 每 16 tick 采一位 │
            │      └─────┬─────────────┘                   │
            │ sample &&  │ sample && last_data_bit         │
            │ !last      │                                 │
            └────────────┤                                 │
                         ├──── parity 未使能 ──────┐        │
                         ▼ parity 使能             │        │
                   ┌───────────────────┐           │        │
                   │     S_PARITY      │           │        │
                   └─────┬─────────────┘           │        │
                         │ sample                  │        │
                         ▼                         ▼        │
                   ┌───────────────────────────────────┐    │
            ┌─────►│             S_STOP                │    │
            │      └─────────────┬─────────────────────┘    │
            │ sample &&          │ sample && last_stop_bit  │
            │ !last_stop         │                          │
            └────────────────────┤                          │
                                 ▼                          │
                   ┌───────────────────┐                    │
                   │      S_DONE       │ 输出 data/error    │
                   │ (只停 1 个时钟)   │ rx_valid<=1        │
                   └─────┬─────────────┘                    │
                         └──────────────────────────────────┘
```

| 状态 | 用途 | 动作 | 跳出条件 |
|---|---|---|---|
| `S_IDLE` | 监视 `rx`，并接受配置更新 | `config_ready=1`；`cfg_handshake` 时锁存 4 个配置（自环，不离开本状态） | `rx_fall` → `S_START`，同时拉低 `config_ready`、拉高 `baud_clear` 对齐相位 |
| `S_START` | 走到 start bit 中点并校验 | 数 8 个 tick | 采样点上 `rx_s==0` → `S_DATA`（真 start）；`rx_s==1` → `S_IDLE`（假 start / 毛刺，放弃本帧，**不产生 rx_valid**） |
| `S_DATA` | 每隔 16 个 tick 采一位 | 采样点上 `shift_reg <= {rx_s, shift_reg[7:1]}`，`bit_cnt` 加一 | 采样点 && `last_data_bit` → 有校验则 `S_PARITY`，否则 `S_STOP` |
| `S_PARITY` | 采校验位并判错 | 存 `par_sampled`，与期望值比较置 `err_parity` | 采样点 → `S_STOP` |
| `S_STOP` | 采 1 或 2 个 stop bit | 采样点上 `rx_s != 1` 则置 `err_stop`；`stop_cnt` 加一 | 采样点 && `last_stop_bit` → `S_DONE` |
| `S_DONE` | 把结果打到输出寄存器 | `rx_data`、`rx_error` 更新，`rx_valid <= 1` | 无条件 → `S_IDLE`（只停 1 个系统时钟周期） |

**要点**
- `S_DONE` **不等 `rx_ready`**。如果等，controller 不读的时候接收器就停止监视 `rx` 了。
  代价是没有背压 → overrun（已知缺陷 B1）。
- `rx_valid` 的拉低在 FSM 之外实现（spec p13 明确要求）：
  `rd_handshake` 那一拍拉低；与 `S_DONE` 冲突时 `S_DONE` 优先。
- 采样点定义：`S_START` 是第 8 个 tick（`OSR/2`），其余状态是第 16 个（`OSR`）。
- 7 bit 模式的移位对齐陷阱：移 7 次后数据在 `shift_reg[7:1]`，
  输出时必须写 `{1'b0, shift_reg[7:1]}`。

---

## 3. `uart_controller` 寄存器访问 FSM（6 态）

```
                   ┌───────────────────┐
       reset ─────►│      S_IDLE       │ system_ready=1
                   └─────┬─────────────┘◄──────────────────────┐
                         │ sys_handshake                       │
                         │ (锁存 addr/write/wdata,              │
                         │  system_ready<=0)                   │
                         ▼                                     │
                   ┌───────────────────┐                       │
                   │     S_DECODE      │ 只停 1 拍, 按           │
                   │                   │ addr/write 分发        │
                   └─┬────┬────┬────┬──┘                       │
          写 STATUS  │    │    │    │  写 RECEIVE               │
          (忽略)     │    │    │    └──────────────────────────►┤
                     │    │    │                               │
       写 CONFIG     │    │    │  写 TRANSMIT                   │
            ┌────────┘    │    └────────┐                      │
            ▼             │             ▼                      │
      ┌───────────┐       │       ┌───────────┐                │
      │S_CFG_WAIT │       │       │ S_TX_WAIT │                │
      │config_    │       │       │ tx_valid=1│                │
      │valid=1    │       │       └─────┬─────┘                │
      └─────┬─────┘       │             │ txr_handshake        │
            │ cfg_        │             └─────────────────────►┤
            │ handshake   │                                    │
            └─────────────┼───────────────────────────────────►┤
                          │                                    │
         读 STATUS/CONFIG │  读 RECEIVE                         │
         /TRANSMIT        │                                    │
            ┌─────────────┴──────┐                             │
            │                    ▼                             │
            │              ┌───────────┐                       │
            │              │ S_RX_WAIT │ rx_ready=1            │
            │              │ (可能无限 │ ← 已知缺陷 B2          │
            │              │  等待!)   │                       │
            │              └─────┬─────┘                       │
            │                    │ rxd_handshake               │
            │                    │ (存 reg_receive /            │
            │                    │  reg_status_err)            │
            ▼                    ▼                             │
      ┌─────────────────────────────────┐                      │
      │          S_RD_RESP              │ system_read_valid=1  │
      └───────────────┬─────────────────┘                      │
                      │ rd_handshake                           │
                      └────────────────────────────────────────┘
```

| 状态 | 用途 | 动作 | 跳出条件 |
|---|---|---|---|
| `S_IDLE` | 等寄存器访问 | `system_ready=1` | `sys_handshake` → `S_DECODE`，锁存 `addr`/`write`/`wdata`，拉低 `system_ready` |
| `S_DECODE` | 按地址与读写方向分发（只停 1 拍） | 见下表 | 见下表 |
| `S_CFG_WAIT` | 把新配置下发给 RX | `config_*` 已更新，`config_valid=1` | `cfg_handshake` → `S_IDLE`，拉低 `config_valid` |
| `S_TX_WAIT` | 把发送请求下发给 TX | `tx_*` 已填好（配置来自 config 寄存器），`tx_valid=1` | `txr_handshake` → `S_IDLE`，拉低 `tx_valid` |
| `S_RX_WAIT` | 向 RX 索取数据 | `rx_ready=1` | `rxd_handshake` → `S_RD_RESP`，把 `rx_data` 存进 `reg_receive`、`rx_error` 存进 `reg_status_err`，拉低 `rx_ready` |
| `S_RD_RESP` | 返回读数据 | `system_read_data` 已组好，`system_read_valid=1` | `rd_handshake` → `S_IDLE`，拉低 `system_read_valid` |

### `S_DECODE` 分发表

| `write` | `address` | 寄存器 | 动作 | 次态 |
|---|---|---|---|---|
| 1 | `00` | status | RO，写被忽略（无副作用） | `S_IDLE` |
| 1 | `01` | config | 更新 `reg_config`（高 2 bit 丢弃）+ 驱动 `config_*` + 拉 `config_valid` | `S_CFG_WAIT` |
| 1 | `10` | transmit | 存 `reg_transmit` + 把 config 复制到 `tx_*` + `tx_data` + 拉 `tx_valid` | `S_TX_WAIT` |
| 1 | `11` | receive | RO，写被忽略 | `S_IDLE` |
| 0 | `00` | status | `rdata = {5'b0, reg_status_err, tx_ready}` | `S_RD_RESP` |
| 0 | `01` | config | `rdata = {2'b0, reg_config}` | `S_RD_RESP` |
| 0 | `10` | transmit | WO → `rdata = 8'h00` | `S_RD_RESP` |
| 0 | `11` | receive | 拉 `rx_ready`，去取数 | `S_RX_WAIT` |

**要点**
- 四个 `*_WAIT` 状态都是在等对方的 `ready`/`valid`，期间 `system_ready` 保持低，
  天然形成对上层系统的背压。
- `S_RX_WAIT` 没有超时 → 已知缺陷 B2。这是**按 spec 实现的结果**，不是 bug，
  但必须在 TB 里造出来并记录。
- `S_DECODE` 拆成独立一拍（而不是在 `S_IDLE` 里直接组合译码）是为了让
  `system_ready` 保持为干净的寄存器输出，代价是每次访问多一个周期延迟。
