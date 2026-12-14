//=============================================================================
// rx_host_if.sv -- uart_rx's two controller-side interfaces (Table 2)
//   Controller Configuration Interface : config_* + config_valid / config_ready
//   Controller Read Interface          : rx_ready / rx_valid / rx_data / rx_error
//
// Used in both directions (as tx_req_if):
//   tb_uart_rx         : TB is the controller -> drives config_valid/config_*, rx_ready
//   tb_uart_controller : TB is uart_rx        -> drives config_ready, rx_valid/rx_data/rx_error
//   tb_uart_top        : monitor only
// All signals are wires; the TB drives *_o (default z).
//
//   drv_cb : TB on the controller side (rx_cfg_driver / rx_reader)
//   dev_cb : TB on the uart_rx side   (rx_mock_device)
//=============================================================================
`ifndef RX_HOST_IF_SV
`define RX_HOST_IF_SV

interface rx_host_if (input logic clk, input logic reset_n);

  // config interface (controller -> rx)
  wire        config_ready;
  wire        config_valid;
  wire  [1:0] config_baud_rate;
  wire        config_data_bits;
  wire        config_stop_bits;
  wire  [1:0] config_parity;

  // read interface (rx -> controller)
  wire        rx_ready;
  wire        rx_valid;
  wire  [7:0] rx_data;
  wire  [1:0] rx_error;

  // TB-side drivers (default z)
  logic       config_ready_o     = 1'bz;
  logic       config_valid_o     = 1'bz;
  logic [1:0] config_baud_rate_o = 2'bzz;
  logic       config_data_bits_o = 1'bz;
  logic       config_stop_bits_o = 1'bz;
  logic [1:0] config_parity_o    = 2'bzz;
  logic       rx_ready_o         = 1'bz;
  logic       rx_valid_o         = 1'bz;
  logic [7:0] rx_data_o          = 8'hzz;
  logic [1:0] rx_error_o         = 2'bzz;

  assign config_ready     = config_ready_o;
  assign config_valid     = config_valid_o;
  assign config_baud_rate = config_baud_rate_o;
  assign config_data_bits = config_data_bits_o;
  assign config_stop_bits = config_stop_bits_o;
  assign config_parity    = config_parity_o;
  assign rx_ready         = rx_ready_o;
  assign rx_valid         = rx_valid_o;
  assign rx_data          = rx_data_o;
  assign rx_error         = rx_error_o;

  // TB = controller side
  clocking drv_cb @(posedge clk);
    default output #1;
    output config_valid_o, config_baud_rate_o, config_data_bits_o, config_stop_bits_o, config_parity_o;
    output rx_ready_o;
    input  config_ready, rx_valid, reset_n;
  endclocking

  // TB = uart_rx side (mock receiver)
  clocking dev_cb @(posedge clk);
    default output #1;
    output config_ready_o, rx_valid_o, rx_data_o, rx_error_o;
    input  config_ready, config_valid, config_baud_rate, config_data_bits,
           config_stop_bits, config_parity;
    input  rx_ready, rx_valid, reset_n;
  endclocking

  clocking mon_cb @(posedge clk);
    input config_ready, config_valid, config_baud_rate, config_data_bits,
          config_stop_bits, config_parity;
    input rx_ready, rx_valid, rx_data, rx_error, reset_n;
  endclocking

endinterface

`endif // RX_HOST_IF_SV
