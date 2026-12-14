`timescale 1ns/1ps
//=============================================================================
// btn_cond.v -- button/switch conditioning: 2-flop sync + debounce + rising edge
//
//   1. Synchronizer: buttons are asynchronous to the 125 MHz clock.
//   2. Debounce: contacts bounce for a few ms. Without it one PB1 press can
//      issue several system_valid requests (extra TX frames, or a second
//      receive read with no data that hangs the controller in S_RX_WAIT, B2).
//      The synchronized level must stay stable for DEBOUNCE_CYCLES clocks.
//   3. Edge detect: one-cycle pulse (press) on a stable 0 -> 1 change.
//
// DEBOUNCE_CYCLES: default 2_500_000 = 20 ms at 125 MHz; use a small value
// in simulation.
//=============================================================================
module btn_cond #(
    parameter integer DEBOUNCE_CYCLES = 2_500_000
)(
    input  wire clk,
    input  wire btn_async,     // from the pin, asynchronous
    output reg  level,         // debounced level
    output wire press          // rising edge of level, one cycle
);

    localparam integer CW = (DEBOUNCE_CYCLES > 1) ? $clog2(DEBOUNCE_CYCLES) : 1;

    (* ASYNC_REG = "TRUE" *) reg s1 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg s2 = 1'b0;
    reg [CW-1:0] cnt     = {CW{1'b0}};
    reg          level_d = 1'b0;

    initial level = 1'b0;

    always @(posedge clk) begin
        // 1. 2-flop synchronizer
        s1 <= btn_async;
        s2 <= s1;

        // 2. Debounce: count while the input differs from level, flip after
        //    DEBOUNCE_CYCLES; any bounce back restarts the count.
        if (s2 == level)
            cnt <= {CW{1'b0}};
        else if (cnt == DEBOUNCE_CYCLES - 1) begin
            cnt   <= {CW{1'b0}};
            level <= s2;
        end
        else
            cnt <= cnt + 1'b1;

        // 3. Delay for edge detect
        level_d <= level;
    end

    assign press = level & ~level_d;

endmodule
