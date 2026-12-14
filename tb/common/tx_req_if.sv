//=============================================================================
// tx_req_if.sv -- uart_tx request interface (Table 1 "Controller Write Interface")
//
// ready-valid: tx_valid && tx_ready on a rising edge = handshake.
//
// Used in both directions:
//   tb_uart_tx         : TB is the controller (master), drives tx_valid/tx_*; DUT drives tx_ready
//   tb_uart_controller : TB is uart_tx (slave), drives tx_ready; DUT drives tx_valid/tx_*
//   tb_uart_top        : both sides are DUT, TB only monitors
// So all signals are wires and the TB drives separate *_o variables (default
// z = not driving), like uart_if line / line_o. A logic driven by a DUT port
// and a clocking block output gives Questa vopt-3838 (continuous + procedural).
//
// Clocking blocks by role:
//   drv_cb : TB is master (tx_req_driver)
//   rsp_cb : TB is slave  (tx_ready_responder)
//=============================================================================
`ifndef TX_REQ_IF_SV
`define TX_REQ_IF_SV

interface tx_req_if (input logic clk, input logic reset_n);

  wire        tx_ready;
  wire        tx_valid;
  wire  [1:0] tx_baud_rate;
  wire        tx_data_bits;
  wire  [7:0] tx_data;
  wire        tx_stop_bits;
  wire  [1:0] tx_parity;

  // TB-side drivers (default z)
  logic       tx_ready_o     = 1'bz;
  logic       tx_valid_o     = 1'bz;
  logic [1:0] tx_baud_rate_o = 2'bzz;
  logic       tx_data_bits_o = 1'bz;
  logic [7:0] tx_data_o      = 8'hzz;
  logic       tx_stop_bits_o = 1'bz;
  logic [1:0] tx_parity_o    = 2'bzz;

  assign tx_ready     = tx_ready_o;
  assign tx_valid     = tx_valid_o;
  assign tx_baud_rate = tx_baud_rate_o;
  assign tx_data_bits = tx_data_bits_o;
  assign tx_data      = tx_data_o;
  assign tx_stop_bits = tx_stop_bits_o;
  assign tx_parity    = tx_parity_o;

  // TB = master: drive 1 ns after the edge; tx_ready sampled before the edge = what the DUT sees
  clocking drv_cb @(posedge clk);
    default output #1;
    output tx_valid_o, tx_baud_rate_o, tx_data_bits_o, tx_data_o, tx_stop_bits_o, tx_parity_o;
    input  tx_ready, reset_n;
  endclocking

  // TB = slave (acts as uart_tx): drives tx_ready, samples valid and its own ready
  clocking rsp_cb @(posedge clk);
    default output #1;
    output tx_ready_o;
    input  tx_ready, tx_valid, reset_n;
  endclocking

  // monitor: sample only
  clocking mon_cb @(posedge clk);
    input tx_ready, tx_valid, tx_baud_rate, tx_data_bits, tx_data,
          tx_stop_bits, tx_parity, reset_n;
  endclocking

endinterface

`endif // TX_REQ_IF_SV
