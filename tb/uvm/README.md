# UVM 环境 (Phase 2 -- 待开始)

spec 只要求模块级 directed TB (见 `../unit/`)。这一层是 **面试加分项**:
在 `uart_top` 上搭完整 UVM env, 做随机化 + 覆盖率收敛 + scoreboard。

先把 Phase 1 的 5 个 directed TB 跑绿再开这一层 -- 否则是在未验证的 RTL 上
调 TB 架构, 两头的 bug 混在一起没法定位。

## 计划架构

```
uart_tb_top
├── reg_if           (System 寄存器接口 virtual interface)
├── uart_if          (tx / rx 两根线)
├── uart_env
│   ├── reg_agent        driver 发寄存器读写, monitor 采握手
│   ├── uart_agent       active : 当"对端 UART 设备", 向 rx 发帧
│   │                    passive: 解析 tx 线上的帧
│   ├── uart_scoreboard  三个方向的比对 (见 ../../docs/testplan.md 第 3.6 节)
│   ├── uart_cov         ../../docs/testplan.md 第 4 节的所有 covergroup
│   └── uart_reg_block   RAL: status(RO) / config(RW) / transmit(WO) / receive(RO)
└── tests
    ├── uart_base_test
    ├── uart_sanity_test
    ├── uart_cfg_sweep_test     48 组配置
    ├── uart_data_sweep_test    256 个数据值
    ├── uart_err_inject_test    校验/framing 错注入
    ├── uart_skew_test          频差容限扫描
    ├── uart_reset_test         随机时刻复位
    └── uart_stress_test        随机配置 + 随机数据 + 随机背压
```

## 关键设计点

1. **`uart_agent` 要能同时做 active 和 passive**。active 模式驱动 `rx`（当对端设备），
   passive 模式只监听 `tx`。loopback 测试时两边都接到同一根线上。
2. **参考模型复用 `tb/common/uart_tb_pkg.sv`**，不要为 UVM 重写一套 ——
   两套参考模型会偷偷发散。
3. **RAL 值得搭**：4 个寄存器虽然少，但 `transmit` 是 WO、`receive` 是 RO 且读有副作用，
   正好是练 RAL 访问策略（frontdoor / backdoor / volatile 字段）的好例子。
   注意 `receive` 必须标成 volatile 且不能做默认的 read-check。
4. **时间成本**：9600 baud 一帧 1.25 ms 仿真时间。随机回归要把波特率权重偏向 115200，
   低波特率只抽样 —— 否则 500 个 seed 跑不完。

## 复用来源

`../../../Ax4_lite2Spi/tb/` 已有一套可工作的 UVM env（agent / env / scoreboard /
sva / Makefile 结构），架构可以直接照搬，省掉大量脚手架时间。
