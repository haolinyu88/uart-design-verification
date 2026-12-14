//=============================================================================
// uart_tb_env_pkg.sv -- shared class library for the layered TB (no UVM)
//
// Classes map to UVM (package in parentheses):
//
//   class                  UVM equivalent           role
//   ---------------------  -----------------------  ------------------------------
//   tb_report       (env)  uvm_report_server        error count / printing
//   uart_txn        (env)  uvm_sequence_item        frame config + data + error code
//   uart_mbox_fanout(env)  analysis port            1-to-N broadcast (copy per subscriber)
//   uart_scoreboard (env)  uvm_scoreboard           in-order expected vs actual
//   rdy_gen         (env)  (part of a driver)       ready policy when TB is a slave
//   uart_line_monitor(line) uvm_monitor             decodes frames from the line
//   uart_line_driver(line) uvm_driver               far-end device sending frames (async, error inject)
//   tx_req_driver   (tx)   uvm_driver               txn -> tx_req_if handshake
//   tx_req_monitor  (tx)   uvm_monitor              accepted requests from tx_req_if
//   tx_ready_responder(tx) uvm_driver (slave)       acts as uart_tx, drives tx_ready
//   rx_cfg_driver   (rx)   uvm_driver               sends config to uart_rx (ready-valid)
//   rx_reader       (rx)   uvm_driver (simplified)  rx_ready policy on the read interface
//   rx_host_monitor (rx)   uvm_monitor              uart_rx config / read handshakes
//   rx_mock_device  (rx)   uvm_driver (slave)       mock receiver, acts as uart_rx
//   reg_txn         (sys)  uvm_sequence_item        one register access
//   sys_driver      (sys)  uvm_driver               system bus master (reads/writes + read ready)
//   sys_monitor     (sys)  uvm_monitor              completed accesses from the system bus
//
// Components exchange txns only through mailboxes, never handles.
// The reference model (frame_to_bits / bits_to_frame / calc_parity) lives only
// in uart_tb_pkg; a second copy would drift.
//
// Package split: this package holds only components with no virtual
//   interface (txn / scoreboard / utilities). Each interface has its own agent
//   package:
//     uart_if    -> line_agent_pkg.sv   (uart_line_monitor / uart_line_driver)
//     tx_req_if  -> tx_agent_pkg.sv
//     rx_host_if -> rx_agent_pkg.sv
//     sys_if     -> sys_agent_pkg.sv
//   Reason: Questa requires every virtual interface type in a loaded package to
//   be instantiated, else vsim-8451. Each TB imports only the agent packages for
//   the interfaces it instantiates.
//
// Compile order: uart_tb_pkg.sv -> interfaces -> this file -> agent packages
//=============================================================================
`ifndef UART_TB_ENV_PKG_SV
`define UART_TB_ENV_PKG_SV

package uart_tb_env_pkg;

  import uart_tb_pkg::*;

  `include "tb_report.svh"
  `include "uart_txn.svh"
  `include "uart_mbox_fanout.svh"
  `include "uart_scoreboard.svh"
  `include "rdy_gen.svh"

endpackage

`endif // UART_TB_ENV_PKG_SV
