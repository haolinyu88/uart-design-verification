//=============================================================================
// sys_if.sv -- uart_controller system register interface (Table 3)
//
//   request channel  (TB -> controller): system_valid / system_ready
//                                         system_address / system_write / system_write_data
//   response channel (controller -> TB): system_read_valid / system_read_ready / system_read_data
//
// The TB is always the system master here (controller and top TBs), so the
// direction is fixed and no wire + *_o scheme is needed: TB signals are driven
// only by the clocking block, DUT signals only by ports.
//=============================================================================
`ifndef SYS_IF_SV
`define SYS_IF_SV

interface sys_if (input logic clk, input logic reset_n);

  logic       system_ready;
  logic       system_valid;
  logic [1:0] system_address;
  logic       system_write;
  logic [7:0] system_write_data;

  logic       system_read_ready;
  logic       system_read_valid;
  logic [7:0] system_read_data;

  clocking drv_cb @(posedge clk);
    default output #1;
    output system_valid, system_address, system_write, system_write_data, system_read_ready;
    input  system_ready, system_read_valid, system_read_data, reset_n;
  endclocking

  clocking mon_cb @(posedge clk);
    input system_ready, system_valid, system_address, system_write, system_write_data;
    input system_read_ready, system_read_valid, system_read_data, reset_n;
  endclocking

endinterface

`endif // SYS_IF_SV
