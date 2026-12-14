//=============================================================================
// uart_if.sv -- one UART serial line
//
// One instance per line (TX output, RX input, or the loopback line):
//   tb_uart_tx : assign line_if.line = dut.tx;   (monitor only, line_o stays z)
//   tb_uart_rx : assign dut.rx = line_if.line;   (line driver drives line_o)
//
// line is a wire and the TB drives a separate line_o (default z): a logic
// driven both by a DUT assign and a clocking block output is a multi-driver
// error.
//
// Classes access signals only through clocking blocks: inputs are sampled
// before the edge and outputs change after it, so TB and DUT never race.
//=============================================================================
`ifndef UART_IF_SV
`define UART_IF_SV

interface uart_if (input logic clk, input logic reset_n);

  wire  line;
  logic line_o = 1'bz;          // TB-side driver (RX TB only)
  assign line = line_o;

  // monitor: sample only
  clocking mon_cb @(posedge clk);
    input line;
    input reset_n;
  endclocking

  // line driver (RX TB): drive 1 ns after the edge
  clocking drv_cb @(posedge clk);
    default output #1;
    output line_o;
    input  line;
    input  reset_n;
  endclocking

endinterface

`endif // UART_IF_SV
