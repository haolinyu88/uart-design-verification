`timescale 1ns/1ps

`include "uart_defs.vh"

module baud_gen #(
    parameter integer CLK_FREQ_HZ = `UART_CLK_FREQ_HZ, // system clock frequency
    parameter integer OVERSAMPLE  = 1                  // 1 = TX, 16 = RX
)(
    //-------------------------------------------------------------------------
    // System
    //-------------------------------------------------------------------------
    input  wire       clk,          // 125 MHz
    input  wire       reset_n,      // synchronous, active low

    //-------------------------------------------------------------------------
    // Control
    //-------------------------------------------------------------------------
    input  wire [1:0] baud_select,  // see uart_defs.vh
    input  wire       clear,        // one-cycle pulse restarts all counters.
                                    //   RX: start-bit falling edge, so the 8th
                                    //   tick lands at the start-bit midpoint.
                                    //   TX: request handshake, to align the
                                    //   frame to the new baud rate (D8).
                                    //   Added port, not in spec
                                    //   (docs/spec_notes.md, decision #1).

    //-------------------------------------------------------------------------
    // Output
    //-------------------------------------------------------------------------
    output reg        baud_output   // single-cycle enable pulse
);

    //-------------------------------------------------------------------------
    // Divider ratios, rounded: (f + d/2) / d
    //-------------------------------------------------------------------------
    localparam integer DIV_9600   = (CLK_FREQ_HZ + (  9600*OVERSAMPLE)/2) / (  9600*OVERSAMPLE);
    localparam integer DIV_19200  = (CLK_FREQ_HZ + ( 19200*OVERSAMPLE)/2) / ( 19200*OVERSAMPLE);
    localparam integer DIV_57600  = (CLK_FREQ_HZ + ( 57600*OVERSAMPLE)/2) / ( 57600*OVERSAMPLE);
    localparam integer DIV_115200 = (CLK_FREQ_HZ + (115200*OVERSAMPLE)/2) / (115200*OVERSAMPLE);

    localparam integer W_9600   = $clog2(DIV_9600);
    localparam integer W_19200  = $clog2(DIV_19200);
    localparam integer W_57600  = $clog2(DIV_57600);
    localparam integer W_115200 = $clog2(DIV_115200);
    //-------------------------------------------------------------------------
    // Internal signals
    //-------------------------------------------------------------------------
    

    wire            tick_9600;      // per-rate single-cycle pulses
    wire            tick_19200;
    wire            tick_57600;
    wire            tick_115200;

    //=========================================================================
    // Four divider counters
    //
    // One baud_div submodule instead of four copies: off-by-one, reset/clear
    // priority and pulse width can only be wrong in one place. Same netlist.
    //
    // Each counter has its own width (14/13/12/11 bits). If DIV <= 2, $clog2
    // returns 0 and [W-1:0] breaks; the smallest DIV here is 68.
    //=========================================================================
    baud_div #(.DIV(DIV_9600),   .W(W_9600))   u_div_9600 (
        .clk(clk), .reset_n(reset_n), .clear(clear), .tick(tick_9600)
    );
    baud_div #(.DIV(DIV_19200),  .W(W_19200))  u_div_19200 (
        .clk(clk), .reset_n(reset_n), .clear(clear), .tick(tick_19200)
    );
    baud_div #(.DIV(DIV_57600),  .W(W_57600))  u_div_57600 (
        .clk(clk), .reset_n(reset_n), .clear(clear), .tick(tick_57600)
    );
    baud_div #(.DIV(DIV_115200), .W(W_115200)) u_div_115200 (
        .clk(clk), .reset_n(reset_n), .clear(clear), .tick(tick_115200)
    );

    //=========================================================================
    // Output mux
    //   Select the tick for baud_select and register it, so baud_output is a
    //   clean flop output exactly one cycle wide; 0 in reset.
    //
    //   TX/RX only change baud_select between frames; a mid-frame change would
    //   shift the output phase.
    //=========================================================================
    reg tick_sel;

    always @(*) begin
        case (baud_select)
            `UART_BAUD_9600  : tick_sel = tick_9600;
            `UART_BAUD_19200 : tick_sel = tick_19200;
            `UART_BAUD_57600 : tick_sel = tick_57600;
            default          : tick_sel = tick_115200;   // `UART_BAUD_115200
        endcase
    end

    always @(posedge clk) begin
        if (!reset_n) begin
            baud_output <= 1'b0;
        end
        else begin
            baud_output <= tick_sel;
        end
    end

endmodule

//=============================================================================
// baud_div -- single divider pulse generator
//=============================================================================
module baud_div #(
    parameter integer DIV = 2, // divider ratio
    parameter integer W = 1    // counter width, must be >= $clog2(DIV)
)(
    input wire clk,
    input wire reset_n,
    input wire clear,
    output wire tick
);
    reg [W-1 : 0] cnt;

    always@(posedge clk) begin
        if(!reset_n)                // reset first
            cnt <= {W{1'b0}};
        else if(clear)              // then alignment clear
            cnt <= {W{1'b0}};
        else if(cnt == DIV-1)       // wrap
            cnt <= {W{1'b0}};
        else
            cnt <= cnt + 1'b1;
    end

   
    assign tick = (cnt == DIV-1) && !clear;

endmodule
