# 断言 (SVA)

断言清单见 `../../docs/testplan.md` 第 3 节。

## 计划文件

| 文件 | 内容 |
|---|---|
| `ready_valid_sva.sv` | **参数化的 ready-valid 协议检查器**, bind 到全部 5 个接口 |
| `baud_gen_sva.sv` | 单周期脉冲 + 复位行为 |
| `uart_tx_sva.sv` | idle high / 发送中不 ready / start-stop 电平 |
| `uart_rx_sva.sv` | 帧接收期间 config 锁定 / rx_valid 清除 / S_DONE 单拍 |
| `uart_controller_sva.sv` | 只读寄存器无副作用 / 窄寄存器高位补 0 / valid 互斥 |
| `uart_sva_binds.sv` | 所有 bind 语句集中在这里 |

## 为什么用 bind 而不是写在 RTL 里

RTL 要上 Vivado 综合，断言写在 RTL 里需要 `ifndef SYNTHESIS` 包起来，容易出错。
用 `bind` 把断言模块挂到 DUT 实例上，RTL 保持纯净可综合，断言只在仿真时编译。
`Ax4_lite2Spi` 项目用的就是这个结构，可以照搬。

## `ready_valid_sva.sv` 的价值

本项目有 5 个 ready-valid 接口，协议规则完全相同。写一个参数化检查器 bind 五次，
比写五份重复断言省事，而且规则改一处全部生效。这也是面试里讲"可复用验证 IP"的好例子。

```systemverilog
module ready_valid_sva #(parameter int W = 8) (
  input logic clk, reset_n, ready, valid, input logic [W-1:0] payload
);
  // valid 拉高后握手前不得撤销
  AST_RV_VALID_STABLE: assert property (@(posedge clk) disable iff (!reset_n)
    valid && !ready |=> valid);
  // valid 期间 payload 稳定
  AST_RV_PAYLOAD_STABLE: assert property (@(posedge clk) disable iff (!reset_n)
    valid && !ready |=> $stable(payload));
  // ...
endmodule
```
