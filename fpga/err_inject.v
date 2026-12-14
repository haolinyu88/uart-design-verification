`timescale 1ns/1ps
//=============================================================================
// err_inject.v -- error injector on the loopback path (board demo only, not
//                 part of the UART design)
//
// Why: the testing document loops TX back to RX, so every frame is good and
//   rx_error is always 00, yet the RX / controller ILA captures must show
//   errors in corrupted frames. This block sits between tx and rx and flips
//   one bit on demand.
//
// How:
//   - Snoops config writes (cfg_we / cfg_wdata from the wrapper's bus
//     handshake) to keep a shadow copy of baud / data_bits / parity / stop.
//   - After a tx falling edge (start bit) it counts bit periods P:
//       bit 0          start
//       bit 1..n       data (n = 7 or 8)
//       bit n+1        parity (if enabled)
//       bit n+1+pen    first stop bit
//   - mode 01: flip parity      -> RX reports 01 (no effect if parity NONE)
//     mode 10: flip first stop  -> RX reports 10
//     mode 00 / 11: no injection, rx_out = tx_in
//   - mode is latched at each start bit; a change mid-frame waits for the
//     next frame.
//
// Timing: each TX bit is exactly DIV cycles (tb_baud_gen TC_BG_01) and P uses
//   the same rounding as baud_gen, so the flip window matches TX bit edges.
//=============================================================================
`include "uart_defs.vh"

module err_inject #(
    parameter integer CLK_FREQ_HZ = `UART_CLK_FREQ_HZ
)(
    input  wire       clk,
    input  wire       reset_n,
    input  wire [1:0] mode,        // 00 off / 01 flip parity / 10 flip stop / 11 off
    input  wire       cfg_we,      // config write handshake (one cycle)
    input  wire [5:0] cfg_wdata,   // value written to config
    input  wire       tx_in,       // from uart_top.tx
    output wire       rx_out,      // to uart_top.rx
    output wire       flip         // flipping now (for ILA)
);

    // Same divider formula as baud_gen (1x)
    localparam integer P_9600   = (CLK_FREQ_HZ +   9600/2) /   9600;
    localparam integer P_19200  = (CLK_FREQ_HZ +  19200/2) /  19200;
    localparam integer P_57600  = (CLK_FREQ_HZ +  57600/2) /  57600;
    localparam integer P_115200 = (CLK_FREQ_HZ + 115200/2) / 115200;

    // Must match uart_controller CFG_RESET (9600 / 8 bits / 1 stop / none)
    localparam [5:0] CFG_RESET =
        {`UART_PAR_NONE, `UART_STOP_1, `UART_DATA_8BIT, `UART_BAUD_9600};

    reg  [5:0]  cfg;
    reg         tx_d;
    reg         busy;
    reg  [1:0]  mode_l;
    reg  [3:0]  bit_idx;
    reg  [13:0] cyc;          // max P_9600 - 1 = 13020 < 16384
    reg  [13:0] p_l;          // bit period for this frame
    reg  [3:0]  last_l;       // index of the last bit in this frame
    reg  [3:0]  tgt_l;        // index of the bit to flip
    reg         tgt_en_l;     // inject in this frame

    //-------------------------------------------------------------------------
    // Frame format from the shadow config
    //-------------------------------------------------------------------------
    wire [1:0] c_baud = cfg[`UART_CFG_BAUD_MSB:`UART_CFG_BAUD_LSB];
    wire       c_db   = cfg[`UART_CFG_DATA_BIT];
    wire       c_sb   = cfg[`UART_CFG_STOP_BIT];
    wire [1:0] c_par  = cfg[`UART_CFG_PAR_MSB:`UART_CFG_PAR_LSB];

    wire [3:0] n_data = c_db ? 4'd8 : 4'd7;
    wire       pen    = (c_par == `UART_PAR_ODD) || (c_par == `UART_PAR_EVEN);
    wire [3:0] last   = n_data + pen + (c_sb ? 4'd2 : 4'd1);   // 1+n+pen+ns-1
    wire [3:0] t_par  = 4'd1 + n_data;
    wire [3:0] t_stop = 4'd1 + n_data + pen;

    reg  [13:0] p;
    always @(*) begin
        case (c_baud)
            `UART_BAUD_9600  : p = P_9600;
            `UART_BAUD_19200 : p = P_19200;
            `UART_BAUD_57600 : p = P_57600;
            default          : p = P_115200;
        endcase
    end

    wire start_fall = tx_d & ~tx_in & ~busy;

    always @(posedge clk) begin
        if (!reset_n) begin
            cfg      <= CFG_RESET;
            tx_d     <= 1'b1;
            busy     <= 1'b0;
            mode_l   <= 2'b00;
            bit_idx  <= 4'd0;
            cyc      <= 14'd0;
            p_l      <= 14'd0;
            last_l   <= 4'd0;
            tgt_l    <= 4'd0;
            tgt_en_l <= 1'b0;
        end
        else begin
            tx_d <= tx_in;
            if (cfg_we) cfg <= cfg_wdata;

            if (start_fall) begin
                // this is cycle 1 of the start bit, so cyc starts at 1
                busy     <= 1'b1;
                bit_idx  <= 4'd0;
                cyc      <= 14'd1;
                p_l      <= p;
                last_l   <= last;
                mode_l   <= mode;
                tgt_l    <= (mode == 2'b01) ? t_par : t_stop;
                tgt_en_l <= (mode == 2'b01 && pen) || (mode == 2'b10);
            end
            else if (busy) begin
                if (cyc == p_l - 1'b1) begin
                    cyc <= 14'd0;
                    if (bit_idx == last_l) busy    <= 1'b0;
                    else                   bit_idx <= bit_idx + 1'b1;
                end
                else
                    cyc <= cyc + 1'b1;
            end
        end
    end

    assign flip   = busy && tgt_en_l && (bit_idx == tgt_l);
    assign rx_out = tx_in ^ flip;

endmodule
