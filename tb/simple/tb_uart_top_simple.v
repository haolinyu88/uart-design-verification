`timescale 1ns/1ps
//=============================================================================
// tb_uart_top_simple.v -- simple loopback TB for uart_top
//
// rx is tied to tx. Every byte written to transmit must come back through the
// receive register. All stimulus goes through the system register interface.
//=============================================================================
`include "uart_defs.vh"

module tb_uart_top_simple;

    reg        clk = 1'b0;
    reg        reset_n = 1'b0;

    wire       system_ready;
    reg        system_valid = 1'b0;
    reg  [1:0] system_address = 2'b00;
    reg        system_write = 1'b0;
    reg  [7:0] system_write_data = 8'h00;
    reg        system_read_ready = 1'b0;
    wire       system_read_valid;
    wire [7:0] system_read_data;
    wire       tx;

    integer    errors = 0;

    always #4 clk = ~clk;                 // 125 MHz

    uart_top u_dut (
        .clk(clk), .reset_n(reset_n),
        .system_ready(system_ready), .system_valid(system_valid),
        .system_address(system_address), .system_write(system_write),
        .system_write_data(system_write_data),
        .system_read_ready(system_read_ready), .system_read_valid(system_read_valid),
        .system_read_data(system_read_data),
        .tx(tx), .rx(tx)                  // loopback
    );

    //-------------------------------------------------------------------------
    // Register access tasks (same as the controller TB)
    //-------------------------------------------------------------------------
    task reg_write(input [1:0] addr, input [7:0] data);
        begin
            @(posedge clk); #1;
            system_address    = addr;
            system_write      = 1'b1;
            system_write_data = data;
            system_valid      = 1'b1;
            @(negedge clk);
            while (system_ready !== 1'b1) @(negedge clk);
            @(posedge clk);
            #1 system_valid = 1'b0;
        end
    endtask

    task reg_read(input [1:0] addr, output [7:0] data);
        begin
            @(posedge clk); #1;
            system_address    = addr;
            system_write      = 1'b0;
            system_valid      = 1'b1;
            system_read_ready = 1'b1;
            @(negedge clk);
            while (system_ready !== 1'b1) @(negedge clk);
            @(posedge clk);
            #1 system_valid = 1'b0;
            @(negedge clk);
            while (system_read_valid !== 1'b1) @(negedge clk);
            data = system_read_data;
            @(posedge clk);
            #1 system_read_ready = 1'b0;
        end
    endtask

    // poll status[0] until TX is idle (do this before changing config, see B6)
    task wait_tx_idle;
        reg [7:0] s;
        begin
            reg_read(`UART_ADDR_STATUS, s);
            while (s[0] !== 1'b1) reg_read(`UART_ADDR_STATUS, s);
        end
    endtask

    //-------------------------------------------------------------------------
    // loopback: set config, send one byte, read it back with its status
    //-------------------------------------------------------------------------
    task loopback(input [7:0] cfg, input [7:0] data);
        reg [7:0] d, s, exp;
        begin
            wait_tx_idle;
            reg_write(`UART_ADDR_CONFIG, cfg);
            reg_write(`UART_ADDR_TRANSMIT, data);
            reg_read(`UART_ADDR_RECEIVE, d);              // blocks until the frame is received
            reg_read(`UART_ADDR_STATUS, s);
            exp = cfg[`UART_CFG_DATA_BIT] ? data : {1'b0, data[6:0]};
            if (d !== exp || s[2:1] !== `UART_ERR_NONE) begin
                $display("[%0t] FAIL: config=%h sent %h, received %h, status %h", $time, cfg, data, d, s);
                errors = errors + 1;
            end
            else
                $display("[%0t] loopback OK: config=%h data=%h status=%h", $time, cfg, d, s);
        end
    endtask

    //-------------------------------------------------------------------------
    // Stimulus
    //   config byte = {2'b00, parity[5:4], stop[3], data[2], baud[1:0]}
    //-------------------------------------------------------------------------
    initial begin
        $display("=== tb_uart_top_simple start ===");
        repeat (5) @(posedge clk);
        #1 reset_n = 1'b1;
        repeat (5) @(posedge clk);

        loopback(8'h04, 8'h55);   // 9600   8N1 (reset config)
        loopback(8'h07, 8'hA5);   // 115200 8N1
        loopback(8'h27, 8'h3C);   // 115200 8E1
        loopback(8'h1E, 8'hC3);   // 57600  8O2
        loopback(8'h2B, 8'hFF);   // 115200 7E2 (reads 7F)
        loopback(8'h15, 8'h68);   // 19200  8O1
        loopback(8'h0F, 8'h00);   // 115200 8N2
        loopback(8'h0F, 8'hFF);

        // demo cases from the board test
        loopback(8'h14, 8'h68);   // a: 9600   8O1 'h'
        loopback(8'h2A, 8'h40);   // b: 57600  7E2 '@'
        loopback(8'h0F, 8'h42);   // c: 115200 8N2 'B'

        $display("=== tb_uart_top_simple done, errors = %0d ===", errors);
        $finish;
    end

endmodule
