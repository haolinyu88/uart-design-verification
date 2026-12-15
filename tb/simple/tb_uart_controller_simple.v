`timescale 1ns/1ps
//=============================================================================
// tb_uart_controller_simple.v -- simple stimulus TB for uart_controller
//
//   reg_write() / reg_read() : register access tasks (system interface)
//   transmitter emulation    : tx_ready tied high (spec p20)
//   receiver emulation       : config_ready tied high; mock_rx_frame() offers
//                              one data byte + error code on the read interface
//=============================================================================
`include "uart_defs.vh"

module tb_uart_controller_simple;

    reg        clk = 1'b0;
    reg        reset_n = 1'b0;

    // system interface (TB = system)
    wire       system_ready;
    reg        system_valid = 1'b0;
    reg  [1:0] system_address = 2'b00;
    reg        system_write = 1'b0;
    reg  [7:0] system_write_data = 8'h00;
    reg        system_read_ready = 1'b0;
    wire       system_read_valid;
    wire [7:0] system_read_data;

    // TX side (TB = mock transmitter)
    reg        tx_ready = 1'b1;           // tied high
    wire       tx_valid;
    wire [1:0] tx_baud_rate;
    wire       tx_data_bits;
    wire [7:0] tx_data;
    wire       tx_stop_bits;
    wire [1:0] tx_parity;

    // RX side (TB = mock receiver)
    reg        config_ready = 1'b1;       // tied high
    wire       config_valid;
    wire [1:0] config_baud_rate;
    wire       config_data_bits;
    wire       config_stop_bits;
    wire [1:0] config_parity;
    wire       rx_ready;
    reg        rx_valid = 1'b0;
    reg  [7:0] rx_data = 8'h00;
    reg  [1:0] rx_error = 2'b00;

    integer    errors = 0;

    always #4 clk = ~clk;                 // 125 MHz

    uart_controller u_dut (
        .clk(clk), .reset_n(reset_n),
        .system_ready(system_ready), .system_valid(system_valid),
        .system_address(system_address), .system_write(system_write),
        .system_write_data(system_write_data),
        .system_read_ready(system_read_ready), .system_read_valid(system_read_valid),
        .system_read_data(system_read_data),
        .tx_ready(tx_ready), .tx_valid(tx_valid), .tx_baud_rate(tx_baud_rate),
        .tx_data_bits(tx_data_bits), .tx_data(tx_data), .tx_stop_bits(tx_stop_bits),
        .tx_parity(tx_parity),
        .config_ready(config_ready), .config_valid(config_valid),
        .config_baud_rate(config_baud_rate), .config_data_bits(config_data_bits),
        .config_stop_bits(config_stop_bits), .config_parity(config_parity),
        .rx_ready(rx_ready), .rx_valid(rx_valid), .rx_data(rx_data), .rx_error(rx_error)
    );

    //-------------------------------------------------------------------------
    // Register access tasks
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
            @(posedge clk);                       // handshake on this edge
            #1 system_valid = 1'b0;
            $display("[%0t] WR addr=%0d data=%h", $time, addr, data);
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
            @(posedge clk);                       // request handshake
            #1 system_valid = 1'b0;
            @(negedge clk);
            while (system_read_valid !== 1'b1) @(negedge clk);
            data = system_read_data;
            @(posedge clk);                       // read-data handshake
            #1 system_read_ready = 1'b0;
            $display("[%0t] RD addr=%0d -> %h", $time, addr, data);
        end
    endtask

    task check_read(input [1:0] addr, input [7:0] exp);
        reg [7:0] d;
        begin
            reg_read(addr, d);
            if (d !== exp) begin
                $display("[%0t] FAIL: addr %0d read %h, expected %h", $time, addr, d, exp);
                errors = errors + 1;
            end
        end
    endtask

    //-------------------------------------------------------------------------
    // Mock receiver: offer one frame, hold rx_valid until the rx_ready handshake
    //-------------------------------------------------------------------------
    task mock_rx_frame(input [7:0] data, input [1:0] err);
        begin
            @(posedge clk); #1;
            rx_data  = data;
            rx_error = err;
            rx_valid = 1'b1;
            @(negedge clk);
            while (rx_ready !== 1'b1) @(negedge clk);
            @(posedge clk);                       // handshake on this edge
            #1 rx_valid = 1'b0;
            $display("[%0t] mock RX delivered data=%h err=%b", $time, data, err);
        end
    endtask

    //-------------------------------------------------------------------------
    // Monitors: print what the controller sends to TX and RX
    //-------------------------------------------------------------------------
    always @(posedge clk) begin
        if (reset_n && tx_valid && tx_ready)
            $display("[%0t]   -> TX request: baud=%0d data_bits=%0d stop=%0d parity=%0d data=%h",
                     $time, tx_baud_rate, tx_data_bits ? 8 : 7, tx_stop_bits ? 2 : 1, tx_parity, tx_data);
        if (reset_n && config_valid && config_ready)
            $display("[%0t]   -> RX config:  baud=%0d data_bits=%0d stop=%0d parity=%0d",
                     $time, config_baud_rate, config_data_bits ? 8 : 7, config_stop_bits ? 2 : 1, config_parity);
    end

    //-------------------------------------------------------------------------
    // Stimulus
    //-------------------------------------------------------------------------
    reg [7:0] d;

    initial begin
        $display("=== tb_uart_controller_simple start ===");
        repeat (5) @(posedge clk);
        #1 reset_n = 1'b1;

        // reset values: status = 01 (tx_ready), config = 04 (9600 8N1), transmit reads 0
        check_read(`UART_ADDR_STATUS,   8'h01);
        check_read(`UART_ADDR_CONFIG,   8'h04);
        check_read(`UART_ADDR_TRANSMIT, 8'h00);

        // config: write and read back; bits [7:6] are dropped
        reg_write(`UART_ADDR_CONFIG, 8'h2B);  check_read(`UART_ADDR_CONFIG, 8'h2B);   // 115200 7E2
        reg_write(`UART_ADDR_CONFIG, 8'h1E);  check_read(`UART_ADDR_CONFIG, 8'h1E);   // 57600 8O2
        reg_write(`UART_ADDR_CONFIG, 8'hFF);  check_read(`UART_ADDR_CONFIG, 8'h3F);
        reg_write(`UART_ADDR_CONFIG, 8'h07);  check_read(`UART_ADDR_CONFIG, 8'h07);   // 115200 8N1

        // transmit: each write sends one request to TX with the current config
        reg_write(`UART_ADDR_TRANSMIT, 8'hA5);
        reg_write(`UART_ADDR_TRANSMIT, 8'h5A);
        check_read(`UART_ADDR_TRANSMIT, 8'h00);                                       // write-only

        // read-only / write-only: these writes must have no effect
        reg_write(`UART_ADDR_STATUS,  8'hFF);
        reg_write(`UART_ADDR_RECEIVE, 8'hFF);
        check_read(`UART_ADDR_STATUS, 8'h01);
        check_read(`UART_ADDR_CONFIG, 8'h07);

        // receive: the read fetches one frame from the mock receiver
        fork
            mock_rx_frame(8'hB2, `UART_ERR_PARITY);
            check_read(`UART_ADDR_RECEIVE, 8'hB2);
        join
        check_read(`UART_ADDR_STATUS, 8'h03);                                         // [2:1] = 01 parity

        fork
            mock_rx_frame(8'h3C, `UART_ERR_STOP);
            check_read(`UART_ADDR_RECEIVE, 8'h3C);
        join
        check_read(`UART_ADDR_STATUS, 8'h05);                                         // [2:1] = 10 stop

        fork
            mock_rx_frame(8'h77, `UART_ERR_NONE);
            check_read(`UART_ADDR_RECEIVE, 8'h77);
        join
        check_read(`UART_ADDR_STATUS, 8'h01);                                         // error cleared

        // status[0] follows tx_ready
        tx_ready = 1'b0;
        check_read(`UART_ADDR_STATUS, 8'h00);
        tx_ready = 1'b1;
        check_read(`UART_ADDR_STATUS, 8'h01);

        repeat (10) @(posedge clk);
        $display("=== tb_uart_controller_simple done, errors = %0d ===", errors);
        $finish;
    end

endmodule
