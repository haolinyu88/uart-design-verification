//=============================================================================
// sys_agent_pkg.sv -- agent for the system register interface (sys_if):
//   txn + driver + monitor. Used by the controller and top TBs; imported only
//   by TBs that instantiate sys_if (see uart_tb_env_pkg.sv header, vsim-8451).
//=============================================================================
`ifndef SYS_AGENT_PKG_SV
`define SYS_AGENT_PKG_SV

package sys_agent_pkg;

  import uart_tb_pkg::*;
  import uart_tb_env_pkg::*;

  `include "reg_txn.svh"
  `include "sys_driver.svh"
  `include "sys_monitor.svh"

endpackage

`endif // SYS_AGENT_PKG_SV
