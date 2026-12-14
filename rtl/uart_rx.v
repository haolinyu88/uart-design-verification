`timescale 1ns/1ps
//=============================================================================

`include "uart_defs.vh"

module uart_rx #(
    parameter integer CLK_FREQ_HZ = `UART_CLK_FREQ_HZ,
    parameter integer OSR         = `UART_OSR   // oversampling ratio, fixed 16
)(
    //-------------------------------------------------------------------------
    // System (Table 2)
    //-------------------------------------------------------------------------
    input  wire       clk,                // 125 MHz
    input  wire       reset_n,            // synchronous, active low

    //-------------------------------------------------------------------------
    // Controller config interface (ready-valid slave)
    //-------------------------------------------------------------------------
    output reg        config_ready,       // can accept new config (registered)
    input  wire       config_valid,       // config valid
    input  wire [1:0] config_baud_rate,   // baud select
    input  wire       config_data_bits,   // 0 = 7 bits, 1 = 8 bits
    input  wire       config_stop_bits,   // 0 = 1 stop, 1 = 2 stop
    input  wire [1:0] config_parity,      // 00 none / 01 odd / 10 even / 11 rsvd

    //-------------------------------------------------------------------------
    // Controller read interface (ready-valid master)
    //-------------------------------------------------------------------------
    input  wire       rx_ready,           // controller ready to take data
    output reg        rx_valid,           // data valid (registered)
    output reg  [7:0] rx_data,            // received data
    output reg  [1:0] rx_error,           // 00 none / 01 parity / 10 stop / 11 rsvd

    //-------------------------------------------------------------------------
    // UART line
    //-------------------------------------------------------------------------
    input  wire       rx                  // serial in (asynchronous)
);

    //-------------------------------------------------------------------------
    // FSM states
    //-------------------------------------------------------------------------
    localparam [2:0] S_IDLE     = 3'd0; // watch rx, accept config
    localparam [2:0] S_START    = 3'd1; // 8 ticks to start-bit midpoint, check
    localparam [2:0] S_DATA     = 3'd2; // one data bit every 16 ticks
    localparam [2:0] S_PARITY   = 3'd3; // 16 ticks, sample parity
    localparam [2:0] S_STOP     = 3'd4; // 16 ticks per stop bit (1 or 2)
    localparam [2:0] S_DONE     = 3'd5; // publish data/error, raise rx_valid

    reg [2:0] state, next_state;

    //-------------------------------------------------------------------------
    // Latched configuration (updated on config handshake, frozen in a frame)
    //-------------------------------------------------------------------------
    reg [1:0] cfg_baud;
    reg       cfg_data_bits;
    reg       cfg_stop_bits;
    reg [1:0] cfg_parity;

    //-------------------------------------------------------------------------
    // Input synchronizer + falling-edge detect
    //   ASYNC_REG keeps the two flops together and unoptimized in Vivado;
    //   the XDC adds set_false_path to rx_sync1.
    //-------------------------------------------------------------------------
    (* ASYNC_REG = "TRUE" *) reg rx_sync1;   // stage 1 (may be metastable)
    (* ASYNC_REG = "TRUE" *) reg rx_sync2;   // stage 2, safe to use
    reg       rx_sync2_d;      // one more delay for edge detect
    wire      rx_s;            // synchronized rx, the only one used below
    wire      rx_fall;         // rx falling edge (start bit)

    //-------------------------------------------------------------------------
    // Sampling counters and data
    //-------------------------------------------------------------------------
    reg [4:0] tick_cnt;        // ticks counted in the current bit (0..15)
    reg [3:0] bit_cnt;         // data bits received (0..7)
    reg       stop_cnt;        // stop bits received (0..1)
    reg [7:0] shift_reg;       // receive shift register, shifts right
    reg       err_parity;      // parity error in this frame
    reg       err_stop;        // stop-bit (framing) error in this frame

    //-------------------------------------------------------------------------
    // Handshakes and baud
    //-------------------------------------------------------------------------
    wire      cfg_handshake;   // config_ready && config_valid
    wire      rd_handshake;    // rx_ready && rx_valid
    wire      baud_tick;       // 16x oversampling tick
    wire      baud_clear;      // align tick phase on the falling edge
    wire      sample_now;      // this cycle is a sample point
    wire      last_data_bit;
    wire      last_stop_bit;
    wire      parity_en;       // frame carries a parity bit
    wire [7:0] rx_word;        // aligned data (7-bit mode fixed up)
    wire      par_expected;    // expected parity of received data

    assign rx_s           = rx_sync2;
    assign cfg_handshake  = config_ready && config_valid;
    assign rd_handshake   = rx_ready && rx_valid;

    //=========================================================================
    // Input synchronizer + falling-edge detect
    //
    // All three flops reset to 1 (line idle). If rx_sync2 reset to 0 while
    // rx_sync2_d reset to 1, rx_fall would fire right after reset.
    //=========================================================================
    always @(posedge clk) begin
        if (!reset_n) begin
            rx_sync1   <= 1'b1;
            rx_sync2   <= 1'b1;
            rx_sync2_d <= 1'b1;
        end
        else begin
            rx_sync1   <= rx;
            rx_sync2   <= rx_sync1;
            rx_sync2_d <= rx_sync2;
        end
    end

    assign rx_fall = rx_sync2_d && !rx_sync2;

    //=========================================================================
    // Baud generator (OVERSAMPLE = 16)
   
    //=========================================================================
    assign baud_clear = (state == S_IDLE) && rx_fall;

    baud_gen #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .OVERSAMPLE  (OSR)
    ) u_baud_gen (
        .clk         (clk),
        .reset_n     (reset_n),
        .baud_select (cfg_baud),
        .clear       (baud_clear),
        .baud_output (baud_tick)
    );

    //=========================================================================
    // Sample points and frame boundaries
    //=========================================================================
    assign sample_now = baud_tick &&
                        ((state == S_START) ? (tick_cnt == OSR/2 - 1)
                                            : (tick_cnt == OSR   - 1));

    // parity 2'b11 (reserved) treated as NONE -- docs/spec_notes.md decision #3
    assign parity_en     = (cfg_parity == `UART_PAR_ODD) ||
                           (cfg_parity == `UART_PAR_EVEN);
    assign last_data_bit = (bit_cnt == (cfg_data_bits ? 4'd7 : 4'd6));
    assign last_stop_bit = cfg_stop_bits ? (stop_cnt == 1'b1) : (stop_cnt == 1'b0);

    //=========================================================================
    // 7-bit alignment
   
    //=========================================================================
    assign rx_word      = cfg_data_bits ? shift_reg : {1'b0, shift_reg[7:1]};
    assign par_expected = (cfg_parity == `UART_PAR_ODD) ? ~^rx_word : ^rx_word;

    //=========================================================================
    // Config latch + config_ready (not gated by baud_tick)
    
    //=========================================================================
    always @(posedge clk) begin
        if (!reset_n) begin
            config_ready  <= 1'b1;
            cfg_baud      <= `UART_BAUD_9600;   // decision #7: reset default
            cfg_data_bits <= `UART_DATA_8BIT;
            cfg_stop_bits <= `UART_STOP_1;
            cfg_parity    <= `UART_PAR_NONE;
        end
        else begin
            if (cfg_handshake) begin
                cfg_baud      <= config_baud_rate;
                cfg_data_bits <= config_data_bits;
                cfg_stop_bits <= config_stop_bits;
                cfg_parity    <= config_parity;
            end

            if (state == S_IDLE && rx_fall)
                config_ready <= 1'b0;
            else if (state != S_IDLE && next_state == S_IDLE)
                config_ready <= 1'b1;
        end
    end

    //=========================================================================
    // Next-state logic
    //
    // S_DONE lasts one clock and does not wait for rx_ready; waiting there
    // would stop RX from watching the line and drop the next frame.
    // "Data available" is tracked by rx_valid outside the FSM.
    //=========================================================================
    always @(*) begin
        next_state = state;  // default: hold (no latch)
        case (state)
            S_IDLE   : if (rx_fall)                     next_state = S_START;
            S_START  : if (sample_now)                  next_state = rx_s ? S_IDLE    // false start / glitch
                                                                          : S_DATA;
            S_DATA   : if (sample_now && last_data_bit) next_state = parity_en ? S_PARITY
                                                                               : S_STOP;
            S_PARITY : if (sample_now)                  next_state = S_STOP;
            S_STOP   : if (sample_now && last_stop_bit) next_state = S_DONE;
            S_DONE   :                                  next_state = S_IDLE;
            default  :                                  next_state = S_IDLE;
        endcase
    end

    //=========================================================================
    // State register + tick counter + datapath + error flags
    //
    // Per-frame registers (bit_cnt / stop_cnt / err_*) clear in S_IDLE, not
    // on the exit transition, so they never race with an increment or set.
    //=========================================================================
    always @(posedge clk) begin
        if (!reset_n) begin
            state      <= S_IDLE;
            tick_cnt   <= 5'd0;
            bit_cnt    <= 4'd0;
            stop_cnt   <= 1'b0;
            shift_reg  <= 8'h00;
            err_parity <= 1'b0;
            err_stop   <= 1'b0;
        end
        else begin
            state <= next_state;

            //-----------------------------------------------------------------
            // Tick counter: 0 in IDLE / DONE, restart at each sample point,
            // otherwise +1 per tick
            //-----------------------------------------------------------------
            if (state == S_IDLE || state == S_DONE)
                tick_cnt <= 5'd0;
            else if (sample_now)
                tick_cnt <= 5'd0;
            else if (baud_tick)
                tick_cnt <= tick_cnt + 1'b1;

            //-----------------------------------------------------------------
            // Per-frame registers
            //-----------------------------------------------------------------
            if (state == S_IDLE) begin
                bit_cnt    <= 4'd0;
                stop_cnt   <= 1'b0;
                err_parity <= 1'b0;
                err_stop   <= 1'b0;
            end
            else if (sample_now) begin
                case (state)
                    S_DATA   : begin
                        shift_reg <= {rx_s, shift_reg[7:1]};     // LSB first
                        bit_cnt   <= bit_cnt + 1'b1;
                    end
                    S_PARITY : err_parity <= (rx_s != par_expected);
                    S_STOP   : begin
                        stop_cnt <= stop_cnt + 1'b1;
                        if (!rx_s) err_stop <= 1'b1;             // any 0 stop bit is an error
                    end
                    default  : ;
                endcase
            end
        end
    end

    //=========================================================================
    // rx_valid / rx_data / rx_error -- outside the FSM (spec p13)
    
    //=========================================================================
    always @(posedge clk) begin
        if (!reset_n) begin
            rx_valid <= 1'b0;
            rx_data  <= 8'h00;
            rx_error <= `UART_ERR_NONE;
        end
        else if (state == S_DONE) begin
            rx_valid <= 1'b1;
            rx_data  <= rx_word;
            rx_error <= err_parity ? `UART_ERR_PARITY :
                        err_stop   ? `UART_ERR_STOP   : `UART_ERR_NONE;
        end
        else if (rd_handshake) begin
            rx_valid <= 1'b0;
        end
    end

endmodule
