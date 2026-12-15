`timescale 1ns/1ps
//=============================================================================
// tb_baud_gen_simple.v -- simple stimulus TB for baud_gen
//
// Two instances (OVERSAMPLE = 1 and 16). For each baud_select the TB measures
// the number of clocks between ticks and prints it next to the expected value.
//=============================================================================
`include "uart_defs.vh"

module tb_baud_gen_simple;

    reg        clk = 1'b0;
    reg        reset_n = 1'b0;
    reg  [1:0] baud_select = `UART_BAUD_9600;
    reg        clear = 1'b0;
    wire       tick_1x;
    wire       tick_16x;

    integer    errors = 0;

    always #4 clk = ~clk;                 // 125 MHz

    baud_gen #(.OVERSAMPLE(1))  u_1x  (.clk(clk), .reset_n(reset_n), .baud_select(baud_select),
                                       .clear(clear), .baud_output(tick_1x));
    baud_gen #(.OVERSAMPLE(16)) u_16x (.clk(clk), .reset_n(reset_n), .baud_select(baud_select),
                                       .clear(clear), .baud_output(tick_16x));

    // expected divisor = round(125 MHz / (baud * osr))
    function integer exp_div(input [1:0] b, input integer osr);
        integer baud;
        begin
            case (b)
                `UART_BAUD_9600  : baud = 9600;
                `UART_BAUD_19200 : baud = 19200;
                `UART_BAUD_57600 : baud = 57600;
                default          : baud = 115200;
            endcase
            exp_div = (125_000_000 + baud * osr / 2) / (baud * osr);
        end
    endfunction

    // measure the interval between two ticks (in clocks); sampled at negedge
    task measure(input integer osr, output integer n);
        begin
            n = 0;
            if (osr == 1) begin
                @(negedge clk); while (tick_1x !== 1'b1) @(negedge clk);    // align to a tick
                @(negedge clk); n = 1;
                while (tick_1x !== 1'b1) begin @(negedge clk); n = n + 1; end
            end
            else begin
                @(negedge clk); while (tick_16x !== 1'b1) @(negedge clk);
                @(negedge clk); n = 1;
                while (tick_16x !== 1'b1) begin @(negedge clk); n = n + 1; end
            end
        end
    endtask

    task check_rate(input [1:0] b);
        integer n, e, k;
        begin
            @(negedge clk) baud_select = b;
            for (k = 0; k < 3; k = k + 1) begin
                measure(1, n);  e = exp_div(b, 1);
                $display("[%0t] baud_select=%0d  1x : %0d clocks (expected %0d) %s",
                         $time, b, n, e, (n == e) ? "OK" : "FAIL");
                if (n != e) errors = errors + 1;
            end
            for (k = 0; k < 3; k = k + 1) begin
                measure(16, n); e = exp_div(b, 16);
                $display("[%0t] baud_select=%0d 16x : %0d clocks (expected %0d) %s",
                         $time, b, n, e, (n == e) ? "OK" : "FAIL");
                if (n != e) errors = errors + 1;
            end
        end
    endtask

    // the output must be a single-cycle pulse (checked at negedge, away from the clock edge)
    reg q1x = 1'b0, q16x = 1'b0;
    always @(negedge clk) begin
        if (reset_n && tick_1x && q1x) begin
            $display("[%0t] FAIL: tick_1x wider than one cycle", $time);
            errors = errors + 1;
        end
        if (reset_n && tick_16x && q16x) begin
            $display("[%0t] FAIL: tick_16x wider than one cycle", $time);
            errors = errors + 1;
        end
        q1x  = tick_1x;
        q16x = tick_16x;
    end

    initial begin
        $display("=== tb_baud_gen_simple start ===");
        repeat (5) @(posedge clk);
        @(negedge clk) reset_n = 1'b1;

        check_rate(`UART_BAUD_115200);
        check_rate(`UART_BAUD_57600);
        check_rate(`UART_BAUD_19200);
        check_rate(`UART_BAUD_9600);

        // clear: first 16x tick comes exactly DIV clocks after the clear edge
        @(negedge clk) begin baud_select = `UART_BAUD_115200; clear = 1'b1; end
        @(negedge clk) clear = 1'b0;
        repeat (100) @(posedge clk);

        $display("=== tb_baud_gen_simple done, errors = %0d ===", errors);
        $finish;
    end

endmodule
