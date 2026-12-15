`timescale 1ns/1ps
//=============================================================================
// tb_uart_rx_simple.v -- simple stimulus TB for uart_rx
//
// Tasks (spec p14):
//   set_config()  -- configuration update over the config interface
//   uart_send()   -- send one UART frame on the rx line (optional parity /
//                    stop-bit error injection)
//   read_data()   -- read one result over the Controller Read Interface
//=============================================================================
`include "uart_defs.vh"

module tb_uart_rx_simple;

    reg        clk = 1'b0;
    reg        reset_n = 1'b0;

    // config interface (TB = controller)
    wire       config_ready;
    reg        config_valid = 1'b0;
    reg  [1:0] config_baud_rate = `UART_BAUD_9600;
    reg        config_data_bits = `UART_DATA_8BIT;
    reg        config_stop_bits = `UART_STOP_1;
    reg  [1:0] config_parity = `UART_PAR_NONE;

    // read interface
    reg        rx_ready = 1'b0;
    wire       rx_valid;
    wire [7:0] rx_data;
    wire [1:0] rx_error;

    reg        rx = 1'b1;                 // serial line, idle high

    // current config (used to format frames)
    reg  [1:0] cur_baud = `UART_BAUD_9600;
    reg        cur_db = `UART_DATA_8BIT;
    reg        cur_sb = `UART_STOP_1;
    reg  [1:0] cur_par = `UART_PAR_NONE;

    integer    errors = 0;

    always #4 clk = ~clk;                 // 125 MHz

    uart_rx u_dut (
        .clk(clk), .reset_n(reset_n),
        .config_ready(config_ready), .config_valid(config_valid),
        .config_baud_rate(config_baud_rate), .config_data_bits(config_data_bits),
        .config_stop_bits(config_stop_bits), .config_parity(config_parity),
        .rx_ready(rx_ready), .rx_valid(rx_valid), .rx_data(rx_data), .rx_error(rx_error),
        .rx(rx)
    );

    function real bit_ns(input [1:0] b);
        begin
            case (b)
                `UART_BAUD_9600  : bit_ns = 1.0e9 / 9600.0;
                `UART_BAUD_19200 : bit_ns = 1.0e9 / 19200.0;
                `UART_BAUD_57600 : bit_ns = 1.0e9 / 57600.0;
                default          : bit_ns = 1.0e9 / 115200.0;
            endcase
        end
    endfunction

    //-------------------------------------------------------------------------
    // set_config: ready-valid handshake on the config interface
    //-------------------------------------------------------------------------
    task set_config(input [1:0] baud, input db, input sb, input [1:0] par);
        begin
            @(posedge clk); #1;
            config_baud_rate = baud;
            config_data_bits = db;
            config_stop_bits = sb;
            config_parity    = par;
            config_valid     = 1'b1;
            @(negedge clk);
            while (config_ready !== 1'b1) @(negedge clk);
            @(posedge clk);                       // handshake on this edge
            #1 config_valid = 1'b0;
            cur_baud = baud; cur_db = db; cur_sb = sb; cur_par = par;
            $display("[%0t] config: baud=%0d data_bits=%0d stop=%0d parity=%0d",
                     $time, baud, db ? 8 : 7, sb ? 2 : 1, par);
        end
    endtask

    //-------------------------------------------------------------------------
    // uart_send: drive one frame on rx with the current config
    //   bad_par  = 1 : flip the parity bit
    //   bad_stop = 1 : send the (first) stop bit as 0
    //-------------------------------------------------------------------------
    task uart_send(input [7:0] data, input bad_par, input bad_stop);
        real    bp;
        integer i, nd;
        reg     p;
        begin
            bp = bit_ns(cur_baud);
            nd = cur_db ? 8 : 7;
            rx = 1'b0;            #(bp);              // start bit
            for (i = 0; i < nd; i = i + 1) begin
                rx = data[i];     #(bp);              // data, LSB first
            end
            if (cur_par == `UART_PAR_ODD || cur_par == `UART_PAR_EVEN) begin
                p = (cur_par == `UART_PAR_ODD) ? ~^(cur_db ? data : {1'b0, data[6:0]})
                                               :  ^(cur_db ? data : {1'b0, data[6:0]});
                rx = p ^ bad_par; #(bp);              // parity
            end
            rx = !bad_stop;       #(bp);              // stop bit 1
            if (cur_sb) begin
                rx = 1'b1;        #(bp);              // stop bit 2
            end
            rx = 1'b1;                                // idle
        end
    endtask

    //-------------------------------------------------------------------------
    // read_data: raise rx_ready, wait for rx_valid, take the data on the handshake
    //-------------------------------------------------------------------------
    task read_data(output [7:0] d, output [1:0] e);
        begin
            @(posedge clk); #1 rx_ready = 1'b1;
            @(negedge clk);
            while (rx_valid !== 1'b1) @(negedge clk);
            d = rx_data;
            e = rx_error;
            @(posedge clk);                       // handshake on this edge
            #1 rx_ready = 1'b0;
        end
    endtask

    // send a frame, read it back and compare
    task check_frame(input [7:0] data, input bad_par, input bad_stop, input [1:0] exp_err);
        reg [7:0] d, exp_d;
        reg [1:0] e;
        begin
            uart_send(data, bad_par, bad_stop);
            read_data(d, e);
            exp_d = cur_db ? data : {1'b0, data[6:0]};
            if (d !== exp_d || e !== exp_err) begin
                $display("[%0t] FAIL: got data=%h err=%b, expected data=%h err=%b", $time, d, e, exp_d, exp_err);
                errors = errors + 1;
            end
            else
                $display("[%0t] received OK: data=%h err=%b", $time, d, e);
            #(bit_ns(cur_baud) * 2.0);            // some idle between frames
        end
    endtask

    //-------------------------------------------------------------------------
    // Stimulus
    //-------------------------------------------------------------------------
    reg [7:0] d;
    reg [1:0] e;

    initial begin
        $display("=== tb_uart_rx_simple start ===");
        repeat (5) @(posedge clk);
        #1 reset_n = 1'b1;
        if (config_ready !== 1'b1 || rx_valid !== 1'b0) begin
            $display("FAIL: after reset config_ready=%b rx_valid=%b", config_ready, rx_valid);
            errors = errors + 1;
        end
        #1000;

        // reset config is 9600 8N1
        check_frame(8'h55, 1'b0, 1'b0, `UART_ERR_NONE);

        // different configurations
        set_config(`UART_BAUD_115200, `UART_DATA_8BIT, `UART_STOP_2, `UART_PAR_EVEN);
        check_frame(8'hA5, 1'b0, 1'b0, `UART_ERR_NONE);
        check_frame(8'h00, 1'b0, 1'b0, `UART_ERR_NONE);
        check_frame(8'hFF, 1'b0, 1'b0, `UART_ERR_NONE);

        set_config(`UART_BAUD_57600, `UART_DATA_7BIT, `UART_STOP_1, `UART_PAR_ODD);
        check_frame(8'h6B, 1'b0, 1'b0, `UART_ERR_NONE);
        check_frame(8'hFF, 1'b0, 1'b0, `UART_ERR_NONE);   // 7-bit: reads 7F

        set_config(`UART_BAUD_19200, `UART_DATA_8BIT, `UART_STOP_1, `UART_PAR_NONE);
        check_frame(8'h3C, 1'b0, 1'b0, `UART_ERR_NONE);

        // error injection
        set_config(`UART_BAUD_115200, `UART_DATA_8BIT, `UART_STOP_1, `UART_PAR_EVEN);
        check_frame(8'h42, 1'b1, 1'b0, `UART_ERR_PARITY); // parity error -> 01
        check_frame(8'h42, 1'b0, 1'b1, `UART_ERR_STOP);   // stop error   -> 10
        check_frame(8'h42, 1'b1, 1'b1, `UART_ERR_PARITY); // both -> parity wins (D4)
        check_frame(8'h42, 1'b0, 1'b0, `UART_ERR_NONE);   // clean frame after errors

        $display("=== tb_uart_rx_simple done, errors = %0d ===", errors);
        $finish;
    end

endmodule
