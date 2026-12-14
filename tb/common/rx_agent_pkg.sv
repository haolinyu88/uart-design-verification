//=============================================================================
// rx_agent_pkg.sv -- agent for uart_rx's controller-side interface (rx_host_if):
//   config driver + read policy (rx_ready) + monitor
//   + mock receiver (TB acts as uart_rx, for the controller TB)
//   Imported only by TBs that use rx_host_if (see uart_tb_env_pkg.sv).
//=============================================================================
`ifndef RX_AGENT_PKG_SV
`define RX_AGENT_PKG_SV

package rx_agent_pkg;

  import uart_tb_pkg::*;
  import uart_tb_env_pkg::*;

  `include "rx_cfg_driver.svh"
  `include "rx_reader.svh"
  `include "rx_host_monitor.svh"
  `include "rx_mock_device.svh"

endpackage

`endif // RX_AGENT_PKG_SV
