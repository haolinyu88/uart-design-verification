`timescale 1ns/1ps
//=============================================================================
// uart_fpga_top.v -- board wrapper for Digilent Zybo Rev. B
//                    (per UART_Testing_Final_2026.pdf)
//
// Testing document -> this file:
//   PB0                  -> reset (sync + debounce, inverted to reset_n)
//   PB1                  -> system_valid (sync + debounce + edge detect)
//   PB3:PB2              -> system_address
//   system_write         =  1 for config (01) or transmit (10)
//   system_read_ready    =  1
//   LED0                 =  system_ready
//   board SW[3:0] + JE Pmod SW[7:4] -> 8-bit data
//        (the document says "LSB/MSB of system_address", but system_address
//         is 2 bits on PB3:PB2, so the switches drive system_write_data;
//         noted in the submission)
//   TX output -> RX input (on-chip loopback)
//   ILA on controller / RX / TX ports (MARK_DEBUG in XDC + Set Up Debug)
//
// Additions, wrapper only (UART RTL unchanged):
//   1. Power-on reset: after configuration registers hold INIT (0); without a
//      reset uart_tx.tx would sit at 0, i.e. a permanent start bit. POR holds
//      reset for 16 cycles.
//   2. Button debounce: one PB1 press = one access (no extra frames, no B2
//      hang on a second receive read).
//   3. valid held until handshake: PB1 gives a one-cycle pulse, but
//      ready-valid needs valid held until ready. Address / data / write are
//      latched on the press and system_valid holds until system_ready.
//   4. err_inject + VIO: flips the parity or stop bit on the RX side to make
//      error frames for the ILA captures.
//   5. Timestamp ts: free-running 32-bit counter for the ILA. With capture
//      control the sample index is not time; use differences of ts.
//
// LEDs:
//   LED0 = system_ready (required)
//   LED1 = access waiting for handshake (stays on if the controller waits,
//          e.g. receive read with no data = B2)
//   LED2 = error injection on (VIO mode != 0)
//   LED3 = heartbeat, ~1 Hz, bitstream is running
//=============================================================================
`include "uart_defs.vh"

module uart_fpga_top #(
    parameter integer CLK_FREQ_HZ     = 125_000_000,
    parameter integer DEBOUNCE_CYCLES = 2_500_000,   // 20 ms; smaller in simulation
    parameter integer USE_VIO         = 1            // 0: no VIO (simulation), injection off
)(
    input  wire       sysclk,     // L16, 125 MHz
    input  wire [3:0] btn,        // PB0..PB3, 1 = pressed
    input  wire [3:0] sw,         // board SW0..SW3 -> data[3:0]
    input  wire [3:0] je,         // JE Pmod switches -> data[7:4]
    output wire [3:0] led
);

    wire clk = sysclk;

    //=========================================================================
    // 1. Power-on reset + PB0 reset
    //=========================================================================
    reg  [3:0] por_cnt  = 4'd0;
    wire       por_done = &por_cnt;
    always @(posedge clk)
        if (!por_done) por_cnt <= por_cnt + 1'b1;

    wire pb0_level, pb0_press;
    btn_cond #(.DEBOUNCE_CYCLES(DEBOUNCE_CYCLES)) u_pb0 (
        .clk(clk), .btn_async(btn[0]), .level(pb0_level), .press(pb0_press));

    (* mark_debug = "true" *) reg reset_n = 1'b0;
    always @(posedge clk)
        reset_n <= por_done & ~pb0_level;

    //=========================================================================
    // 2. PB1 / PB2 / PB3 conditioning
    //=========================================================================
    wire pb1_level, pb1_press_w;
    wire pb2_level, pb2_press;
    wire pb3_level, pb3_press;

    btn_cond #(.DEBOUNCE_CYCLES(DEBOUNCE_CYCLES)) u_pb1 (
        .clk(clk), .btn_async(btn[1]), .level(pb1_level), .press(pb1_press_w));
    btn_cond #(.DEBOUNCE_CYCLES(DEBOUNCE_CYCLES)) u_pb2 (
        .clk(clk), .btn_async(btn[2]), .level(pb2_level), .press(pb2_press));
    btn_cond #(.DEBOUNCE_CYCLES(DEBOUNCE_CYCLES)) u_pb3 (
        .clk(clk), .btn_async(btn[3]), .level(pb3_level), .press(pb3_press));

    (* mark_debug = "true" *) wire pb1_press = pb1_press_w;   // ILA trigger (baud_gen capture)

    //=========================================================================
    // 3. Switches: 2-flop sync (latched on PB1 press, no debounce needed)
    //=========================================================================
    (* ASYNC_REG = "TRUE" *) reg [7:0] sw_s1 = 8'h00;
    (* ASYNC_REG = "TRUE" *) reg [7:0] sw_s2 = 8'h00;
    always @(posedge clk) begin
        sw_s1 <= {je, sw};
        sw_s2 <= sw_s1;
    end

    //=========================================================================
    // 4. Register bus: PB1 press -> one access, valid held until handshake
    //=========================================================================
    (* mark_debug = "true" *) wire       system_ready;
    (* mark_debug = "true" *) reg        system_valid      = 1'b0;
    (* mark_debug = "true" *) reg  [1:0] system_address    = 2'b00;
    (* mark_debug = "true" *) reg        system_write      = 1'b0;
    (* mark_debug = "true" *) reg  [7:0] system_write_data = 8'h00;
    (* mark_debug = "true" *) wire       system_read_valid;
    (* mark_debug = "true" *) wire [7:0] system_read_data;
    wire                                 system_read_ready = 1'b1;   // always 1 per testing document

    wire [1:0] addr_now = {pb3_level, pb2_level};
    (* mark_debug = "true" *) wire bus_hs = system_valid & system_ready;   // handshake, ILA trigger

    always @(posedge clk) begin
        if (!reset_n) begin
            system_valid      <= 1'b0;
            system_address    <= 2'b00;
            system_write      <= 1'b0;
            system_write_data <= 8'h00;
        end
        else if (bus_hs)
            system_valid <= 1'b0;
        else if (pb1_press && !system_valid) begin
            system_valid      <= 1'b1;
            system_address    <= addr_now;
            system_write      <= (addr_now == `UART_ADDR_CONFIG) ||
                                 (addr_now == `UART_ADDR_TRANSMIT);
            system_write_data <= sw_s2;
        end
    end

    //=========================================================================
    // 5. Error injection (VIO controlled)
    //=========================================================================
    (* mark_debug = "true" *) wire [1:0] inject_mode;
    generate
        if (USE_VIO) begin : g_vio
            // IP Catalog -> VIO, component name vio_inject:
            //   0 input probes, 1 output probe, PROBE_OUT0 width 2, init 0
            vio_inject u_vio (
                .clk        (clk),
                .probe_out0 (inject_mode)
            );
        end
        else begin : g_no_vio
            assign inject_mode = 2'b00;
        end
    endgenerate

    (* mark_debug = "true" *) wire uart_tx_line;   // uart_top.tx
    (* mark_debug = "true" *) wire uart_rx_line;   // uart_top.rx (after injection)
    (* mark_debug = "true" *) wire inject_flip;

    wire cfg_we = bus_hs && system_write && (system_address == `UART_ADDR_CONFIG);

    err_inject #(.CLK_FREQ_HZ(CLK_FREQ_HZ)) u_inject (
        .clk       (clk),
        .reset_n   (reset_n),
        .mode      (inject_mode),
        .cfg_we    (cfg_we),
        .cfg_wdata (system_write_data[5:0]),
        .tx_in     (uart_tx_line),
        .rx_out    (uart_rx_line),
        .flip      (inject_flip)
    );

    //=========================================================================
    // 6. UART design
    //    KEEP_HIERARCHY keeps the controller/TX/RX port nets in the netlist
    //    so the ILA can probe them (MARK_DEBUG in the XDC).
    //=========================================================================
    (* KEEP_HIERARCHY = "yes" *)
    uart_top #(.CLK_FREQ_HZ(CLK_FREQ_HZ)) u_uart (
        .clk               (clk),
        .reset_n           (reset_n),
        .system_ready      (system_ready),
        .system_valid      (system_valid),
        .system_address    (system_address),
        .system_write      (system_write),
        .system_write_data (system_write_data),
        .system_read_ready (system_read_ready),
        .system_read_valid (system_read_valid),
        .system_read_data  (system_read_data),
        .tx                (uart_tx_line),
        .rx                (uart_rx_line)
    );

    //=========================================================================
    // 7. ILA timestamp + LEDs
    //=========================================================================
    (* mark_debug = "true" *) reg [31:0] ts = 32'd0;
    always @(posedge clk) ts <= ts + 1'b1;

    // Heartbeat: bit 26 toggles every 2^26 / 125 MHz = 0.54 s (~0.9 Hz)
    assign led[0] = system_ready;
    assign led[1] = system_valid;
    assign led[2] = (inject_mode == 2'b01) || (inject_mode == 2'b10);
    assign led[3] = ts[26];

endmodule
