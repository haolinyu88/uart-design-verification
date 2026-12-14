//=============================================================================
// line_agent_pkg.sv -- agent for the UART serial line (uart_if): line monitor
//   (ideal receiver) + line driver (asynchronous far-end transmitter).
//   Imported only by TBs that instantiate uart_if (tx / rx / top);
//   see uart_tb_env_pkg.sv header (vsim-8451).
//=============================================================================
`ifndef LINE_AGENT_PKG_SV
`define LINE_AGENT_PKG_SV

package line_agent_pkg;

  import uart_tb_pkg::*;
  import uart_tb_env_pkg::*;

  `include "uart_line_monitor.svh"
  `include "uart_line_driver.svh"

endpackage

`endif // LINE_AGENT_PKG_SV
