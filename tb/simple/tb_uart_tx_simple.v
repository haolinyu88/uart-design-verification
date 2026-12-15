`timescale 1ns/1ps
//=============================================================================
// tb_uart_tx_simple.v -- simple stimulus TB for uart_tx
//
// send_frame() is the reusable transmit-request task: it drives the config and
// data, raises tx_valid and waits for the tx_ready handshake.
// A small monitor decodes each frame from the tx line (mid-bit sampling) and
// compares it with the request.
//=============================================================================
`include "uart_defs.vh"

module tb_uart_tx_simple;

    reg        clk = 1'b0;
    reg        reset_n = 1'b0;

    // request interface (TB = controller)
    wire       tx_ready;
    reg        tx_valid = 1'b0;
    reg  [1:0] tx_baud_rate = `UART_BAUD_9600;
    reg        tx_data_bits = `UART_DATA_8BIT;
    reg  [7:0] tx_data = 8'h00;
    reg        tx_stop_bits = `UART_STOP_1;
    reg  [1:0] tx_parity = `UART_PAR_NONE;
    wire       tx;

    integer    errors = 0;
    integer    n_frames = 0;

    always #4 clk = ~clk;                 // 125 MHz

    uart_tx u_dut (
        .clk(clk), .reset_n(reset_n),
        .tx_ready(tx_ready), .tx_valid(tx_valid),
        .tx_baud_rate(tx_baud_rate), .tx_data_bits(tx_data_bits), .tx_data(tx_data),
        .tx_stop_bits(tx_stop_bits), .tx_parity(tx_parity),
        .tx(tx)
    );

    // bit period in ns for a baud select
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
    // Expected frame, set at each handshake (read by the monitor)
    //-------------------------------------------------------------------------
    reg  [1:0] exp_baud;
    reg        exp_db, exp_sb;
    reg  [1:0] exp_par;
    reg  [7:0] exp_data;

    //-------------------------------------------------------------------------
    // send_frame: one transmit request (ready-valid)
    //   Drive after a posedge, check tx_ready at negedge, so the handshake is
    //   the next posedge where valid && ready -- no race with the DUT.
    //-------------------------------------------------------------------------
    task send_frame(input [1:0] baud, input db, input sb, input [1:0] par, input [7:0] data);
        begin
            @(posedge clk); #1;
            tx_baud_rate = baud;
            tx_data_bits = db;
            tx_stop_bits = sb;
            tx_parity    = par;
            tx_data      = data;
            tx_valid     = 1'b1;
            @(negedge clk);
            while (tx_ready !== 1'b1) @(negedge clk);
            @(posedge clk);                       // handshake on this edge
            exp_baud = baud; exp_db = db; exp_sb = sb; exp_par = par; exp_data = data;
            #1 tx_valid = 1'b0;
            $display("[%0t] request accepted: baud=%0d data_bits=%0d stop=%0d parity=%0d data=%h",
                     $time, baud, db ? 8 : 7, sb ? 2 : 1, par, data);
        end
    endtask

    // wait until TX is idle again (frame finished)
    task wait_idle;
        begin
            @(negedge clk);
            while (tx_ready !== 1'b1) @(negedge clk);
            repeat (10) @(posedge clk);
        end
    endtask

    //-------------------------------------------------------------------------
    // Line monitor: decode a frame from tx and compare with the request
    //-------------------------------------------------------------------------
    reg  [7:0] got;
    reg        got_par, par_exp, stop_ok;
    real       bp;
    integer    i, nd;
    reg  [1:0] m_baud, m_par;
    reg        m_db, m_sb;
    reg  [7:0] m_data;

    initial begin
        forever begin
            @(negedge tx);
            if (reset_n) begin : mon_frame
                m_baud = exp_baud; m_db = exp_db; m_sb = exp_sb; m_par = exp_par; m_data = exp_data;
                bp = bit_ns(m_baud);
                nd = m_db ? 8 : 7;
                #(bp / 2.0);                                   // middle of the start bit
                if (tx !== 1'b0) begin
                    $display("[%0t] FAIL: start bit not low at mid-bit", $time);
                    errors = errors + 1;
                end
                got = 8'h00;
                for (i = 0; i < nd; i = i + 1) begin
                    #(bp);
                    got[i] = tx;                               // LSB first
                end
                if (m_par == `UART_PAR_ODD || m_par == `UART_PAR_EVEN) begin
                    #(bp);
                    got_par = tx;
                    par_exp = (m_par == `UART_PAR_ODD) ? ~^got : ^got;
                    if (got_par !== par_exp) begin
                        $display("[%0t] FAIL: parity bit %b, expected %b", $time, got_par, par_exp);
                        errors = errors + 1;
                    end
                end
                stop_ok = 1'b1;
                #(bp);           if (tx !== 1'b1) stop_ok = 1'b0;
                if (m_sb) begin #(bp); if (tx !== 1'b1) stop_ok = 1'b0; end
                if (!stop_ok) begin
                    $display("[%0t] FAIL: stop bit not high", $time);
                    errors = errors + 1;
                end
                if (!m_db) m_data[7] = 1'b0;                   // 7-bit mode: bit 7 not sent
                n_frames = n_frames + 1;
                if (got !== m_data) begin
                    $display("[%0t] FAIL: line data %h, expected %h", $time, got, m_data);
                    errors = errors + 1;
                end
                else
                    $display("[%0t] frame on line OK: data=%h", $time, got);
            end
        end
    end

    // a reset aborts the frame being decoded
    always @(negedge reset_n) disable mon_frame;

    //-------------------------------------------------------------------------
    // Stimulus
    //-------------------------------------------------------------------------
    initial begin
        $display("=== tb_uart_tx_simple start ===");
        repeat (5) @(posedge clk);
        #1 reset_n = 1'b1;
        if (tx !== 1'b1 || tx_ready !== 1'b1) begin
            $display("FAIL: after reset tx=%b tx_ready=%b (expected 1, 1)", tx, tx_ready);
            errors = errors + 1;
        end

        // one frame per configuration
        send_frame(`UART_BAUD_9600,   `UART_DATA_8BIT, `UART_STOP_1, `UART_PAR_NONE, 8'h55); wait_idle;
        send_frame(`UART_BAUD_115200, `UART_DATA_8BIT, `UART_STOP_2, `UART_PAR_EVEN, 8'h55); wait_idle;
        send_frame(`UART_BAUD_57600,  `UART_DATA_7BIT, `UART_STOP_1, `UART_PAR_ODD,  8'h55); wait_idle;
        send_frame(`UART_BAUD_19200,  `UART_DATA_8BIT, `UART_STOP_1, `UART_PAR_ODD,  8'hA5); wait_idle;
        send_frame(`UART_BAUD_115200, `UART_DATA_7BIT, `UART_STOP_2, `UART_PAR_EVEN, 8'hFF); wait_idle;  // bit 7 ignored
        send_frame(`UART_BAUD_115200, `UART_DATA_8BIT, `UART_STOP_1, `UART_PAR_RSVD, 8'h3C); wait_idle;  // RSVD = none

        // back-to-back: next request waits for tx_ready
        send_frame(`UART_BAUD_115200, `UART_DATA_8BIT, `UART_STOP_1, `UART_PAR_NONE, 8'h01);
        send_frame(`UART_BAUD_115200, `UART_DATA_8BIT, `UART_STOP_1, `UART_PAR_EVEN, 8'h80);
        send_frame(`UART_BAUD_57600,  `UART_DATA_8BIT, `UART_STOP_2, `UART_PAR_ODD,  8'hC3);
        wait_idle;

        // reset in the middle of a frame: tx must return high
        send_frame(`UART_BAUD_9600, `UART_DATA_8BIT, `UART_STOP_1, `UART_PAR_NONE, 8'h00);
        #(bit_ns(`UART_BAUD_9600) * 3.0);
        @(posedge clk); #1 reset_n = 1'b0;
        repeat (3) @(posedge clk);
        #1 reset_n = 1'b1;
        if (tx !== 1'b1 || tx_ready !== 1'b1) begin
            $display("FAIL: after mid-frame reset tx=%b tx_ready=%b", tx, tx_ready);
            errors = errors + 1;
        end
        send_frame(`UART_BAUD_115200, `UART_DATA_8BIT, `UART_STOP_1, `UART_PAR_NONE, 8'h96); wait_idle;
        #(bit_ns(`UART_BAUD_115200) * 2.0);

        $display("=== tb_uart_tx_simple done, frames = %0d, errors = %0d ===", n_frames, errors);
        $finish;
    end

endmodule
