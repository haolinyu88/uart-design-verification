//=============================================================================
// tx_agent_pkg.sv -- agent for the uart_tx request interface (tx_req_if):
//   driver + monitor + responder (TB acts as uart_tx, for the controller TB)
//   Imported only by TBs that use tx_req_if (see uart_tb_env_pkg.sv).
//=============================================================================
`ifndef TX_AGENT_PKG_SV
`define TX_AGENT_PKG_SV

package tx_agent_pkg;

  import uart_tb_pkg::*;
  import uart_tb_env_pkg::*;

  `include "tx_req_driver.svh"
  `include "tx_req_monitor.svh"
  `include "tx_ready_responder.svh"

endpackage

`endif // TX_AGENT_PKG_SV
