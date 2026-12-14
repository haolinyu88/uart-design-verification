`timescale 1ns/1ps
//=============================================================================
// uart_tx.v -- UART transmitter


module uart_tx #(
    parameter integer CLK_FREQ_HZ = `UART_CLK_FREQ_HZ
)(
    //-------------------------------------------------------------------------
    // System (Table 1)
    //-------------------------------------------------------------------------
    input  wire       clk,            // 125 MHz
    input  wire       reset_n,        // synchronous, active low

    //-------------------------------------------------------------------------
    // Controller interface (ready-valid slave)
    //-------------------------------------------------------------------------
    output reg        tx_ready,       // can accept a request (registered)
    input  wire       tx_valid,       // request valid
    input  wire [1:0] tx_baud_rate,   // baud select
    input  wire       tx_data_bits,   // 0 = 7 bits, 1 = 8 bits
    input  wire [7:0] tx_data,        // data to send
    input  wire       tx_stop_bits,   // 0 = 1 stop, 1 = 2 stop
    input  wire [1:0] tx_parity,      // 00 none / 01 odd / 10 even / 11 rsvd

    //-------------------------------------------------------------------------
    // UART line
    //-------------------------------------------------------------------------
    output reg        tx              // serial out, idle high
);

    //-------------------------------------------------------------------------
    // FSM states
    //-------------------------------------------------------------------------
    localparam [2:0] S_IDLE   = 3'd0; // tx_ready = 1, wait for handshake; tx high
    localparam [2:0] S_SYNC   = 3'd1; // config latched, wait for a baud tick
    localparam [2:0] S_START  = 3'd2; // start bit (tx low)
    localparam [2:0] S_DATA   = 3'd3; // data bits, LSB first
    localparam [2:0] S_PARITY = 3'd4; // parity bit (only if parity enabled)
    localparam [2:0] S_STOP   = 3'd5; // 1 or 2 stop bits (tx high)

    reg [2:0] state, next_state;

    //-------------------------------------------------------------------------
    // Latched configuration (updated on handshake)
    //-------------------------------------------------------------------------
    reg [1:0] cfg_baud;
    reg       cfg_data_bits;
    reg       cfg_stop_bits;
    reg [1:0] cfg_parity;
    reg [7:0] shift_reg;      // data shift register, shifts right (LSB first)
    reg       parity_latched; // parity bit computed at handshake

    //-------------------------------------------------------------------------
    // Counters
    //-------------------------------------------------------------------------
    reg [3:0] bit_cnt;        // data bits sent (0..7)
    reg       stop_cnt;       // stop bits sent (0..1)

    //-------------------------------------------------------------------------
    // Handshake and baud
    //-------------------------------------------------------------------------
    wire      handshake;      // tx_ready && tx_valid
    wire      baud_tick;      // single-cycle enable from baud_gen
    wire      last_data_bit;  // current bit is the last data bit
    wire      last_stop_bit;  // current bit is the last stop bit
    wire      parity_en;

    assign handshake = tx_ready && tx_valid;

    wire [7:0]  tx_data_masked = tx_data_bits ? tx_data : {1'b0, tx_data[6:0]};

    //=========================================================================
    // Baud generator (OVERSAMPLE = 1)
    
    //=========================================================================
    baud_gen #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .OVERSAMPLE  (1)
    ) u_baud_gen (
        .clk         (clk),
        .reset_n     (reset_n),
        .baud_select (cfg_baud),
        .clear       (handshake),
        .baud_output (baud_tick)
    );

    //=========================================================================
    // Frame boundaries
    //   last_data_bit : bit_cnt == (cfg_data_bits ? 7 : 6)
    //   last_stop_bit : cfg_stop_bits ? (stop_cnt == 1) : (stop_cnt == 0)
    //=========================================================================
    assign last_data_bit = (bit_cnt == (cfg_data_bits ? 4'd7 : 4'd6));
    assign last_stop_bit = cfg_stop_bits ? (stop_cnt == 1'b1) : (stop_cnt == 1'b0);

    assign parity_en = (cfg_parity == `UART_PAR_ODD) || (cfg_parity == `UART_PAR_EVEN);

    //=========================================================================
    // Handshake / config latch / shift register (not gated by baud_tick)
    
    always @(posedge clk) begin
        if(!reset_n) begin
            tx_ready <= 1'b1;
            cfg_baud <= `UART_BAUD_9600;
            cfg_data_bits <= `UART_DATA_8BIT;
            cfg_stop_bits <= `UART_STOP_1;
            cfg_parity <= `UART_PAR_NONE;
            shift_reg <= 8'h00;     // not strictly needed (loaded before
                                    // S_DATA), but avoids X in waves and lint
                                    // "register not reset" warnings
            parity_latched <= 1'b0;
        end
        else begin
            if(handshake)
                tx_ready <= 1'b0;
            else if (state != S_IDLE && next_state == S_IDLE)
                tx_ready <= 1'b1;
            if(handshake) begin
                cfg_baud <= tx_baud_rate;
                cfg_data_bits <= tx_data_bits;
                cfg_stop_bits <= tx_stop_bits;
                cfg_parity <= tx_parity;
            end
            if(handshake) begin
                parity_latched <= (tx_parity == `UART_PAR_ODD) ? ~^tx_data_masked : ^tx_data_masked;
            end
            if(handshake)
                shift_reg <= tx_data_masked;
            else if(state == S_DATA && baud_tick)
                shift_reg <= shift_reg >> 1;
        end
    end

    //=========================================================================
    // Next-state logic
    //     S_IDLE   : handshake                  -> S_SYNC
    //     S_SYNC   : baud_tick                  -> S_START
    //     S_START  : baud_tick                  -> S_DATA
    //     S_DATA   : baud_tick && last_data_bit -> parity_en ? S_PARITY : S_STOP
    //     S_PARITY : baud_tick                  -> S_STOP
    //     S_STOP   : baud_tick && last_stop_bit -> S_IDLE
    //   Otherwise stay. Every move after S_IDLE needs baud_tick, so each state
    //   lasts exactly one baud period.
    //
    //   Parity RSVD (2'b11) is undefined in the spec; treated as NONE
    //   (docs/spec_notes.md, decision #3).
    //=========================================================================
    always@(*) begin
        next_state = state;
        case(state)
            S_IDLE   : if(handshake) next_state = S_SYNC;
            S_SYNC   : if(baud_tick) next_state = S_START;
            S_START  : if(baud_tick) next_state = S_DATA;
            S_DATA   : if(baud_tick && last_data_bit)
                            next_state = parity_en ? S_PARITY : S_STOP;
            S_PARITY : if(baud_tick) next_state = S_STOP;
            S_STOP   : if(baud_tick && last_stop_bit) next_state = S_IDLE;
            default  : next_state = S_IDLE;
        endcase
    end


    //=========================================================================
    // State register + datapath
    
    always @(posedge clk) begin
        if (!reset_n) begin
            state    <= S_IDLE;
            tx       <= 1'b1;   // idle high after reset
            bit_cnt  <= 4'd0;
            stop_cnt <= 1'b0;
        end
        else begin
            state <= next_state;

            // tx follows the current state: tick -> state -> tx, a fixed
            // 2-cycle delay for every state, so each bit is still DIV cycles.
            case(state)
                S_START  : tx <= 1'b0;
                S_DATA   : tx <= shift_reg[0];
                S_PARITY : tx <= parity_latched;
                default  : tx <= 1'b1;          // S_IDLE / S_SYNC / S_STOP
            endcase

            if(state == S_IDLE) begin
                bit_cnt  <= 4'd0;
                stop_cnt <= 1'b0;
            end
            else begin
                if(state == S_DATA && baud_tick)
                    bit_cnt <= bit_cnt + 1'b1;
                if(state == S_STOP && baud_tick)
                    stop_cnt <= stop_cnt + 1'b1;
            end
        end
    end

endmodule
