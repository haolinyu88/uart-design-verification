`timescale 1ns/1ps

`include "uart_defs.vh"

module uart_top #(
    parameter integer CLK_FREQ_HZ = `UART_CLK_FREQ_HZ
)(
    //-------------------------------------------------------------------------
    // System
    //-------------------------------------------------------------------------
    input  wire       clk,
    input  wire       reset_n,

    //-------------------------------------------------------------------------
    // System register interface
    //-------------------------------------------------------------------------
    output wire       system_ready,
    input  wire       system_valid,
    input  wire [1:0] system_address,
    input  wire       system_write,
    input  wire [7:0] system_write_data,
    input  wire       system_read_ready,
    output wire       system_read_valid,
    output wire [7:0] system_read_data,

    //-------------------------------------------------------------------------
    // UART lines
    //-------------------------------------------------------------------------
    output wire       tx,
    input  wire       rx
);

    //-------------------------------------------------------------------------
    // Controller <-> Transmitter
    //-------------------------------------------------------------------------
    wire       tx_ready;
    wire       tx_valid;
    wire [1:0] tx_baud_rate;
    wire       tx_data_bits;
    wire [7:0] tx_data;
    wire       tx_stop_bits;
    wire [1:0] tx_parity;

    //-------------------------------------------------------------------------
    // Controller <-> Receiver (config)
    //-------------------------------------------------------------------------
    wire       config_ready;
    wire       config_valid;
    wire [1:0] config_baud_rate;
    wire       config_data_bits;
    wire       config_stop_bits;
    wire [1:0] config_parity;

    //-------------------------------------------------------------------------
    // Controller <-> Receiver (read data)
    //-------------------------------------------------------------------------
    wire       rx_ready;
    wire       rx_valid;
    wire [7:0] rx_data;
    wire [1:0] rx_error;

    //=========================================================================
    // Controller / register block
    //=========================================================================
    uart_controller u_controller (
        .clk                (clk),
        .reset_n            (reset_n),

        .system_ready       (system_ready),
        .system_valid       (system_valid),
        .system_address     (system_address),
        .system_write       (system_write),
        .system_write_data  (system_write_data),
        .system_read_ready  (system_read_ready),
        .system_read_valid  (system_read_valid),
        .system_read_data   (system_read_data),

        .tx_ready           (tx_ready),
        .tx_valid           (tx_valid),
        .tx_baud_rate       (tx_baud_rate),
        .tx_data_bits       (tx_data_bits),
        .tx_data            (tx_data),
        .tx_stop_bits       (tx_stop_bits),
        .tx_parity          (tx_parity),

        .config_ready       (config_ready),
        .config_valid       (config_valid),
        .config_baud_rate   (config_baud_rate),
        .config_data_bits   (config_data_bits),
        .config_stop_bits   (config_stop_bits),
        .config_parity      (config_parity),

        .rx_ready           (rx_ready),
        .rx_valid           (rx_valid),
        .rx_data            (rx_data),
        .rx_error           (rx_error)
    );

    //=========================================================================
    // Transmitter
    //=========================================================================
    uart_tx #(
        .CLK_FREQ_HZ        (CLK_FREQ_HZ)
    ) u_tx (
        .clk                (clk),
        .reset_n            (reset_n),

        .tx_ready           (tx_ready),
        .tx_valid           (tx_valid),
        .tx_baud_rate       (tx_baud_rate),
        .tx_data_bits       (tx_data_bits),
        .tx_data            (tx_data),
        .tx_stop_bits       (tx_stop_bits),
        .tx_parity          (tx_parity),

        .tx                 (tx)
    );

    //=========================================================================
    // Receiver
    //=========================================================================
    uart_rx #(
        .CLK_FREQ_HZ        (CLK_FREQ_HZ),
        .OSR                (`UART_OSR)
    ) u_rx (
        .clk                (clk),
        .reset_n            (reset_n),

        .config_ready       (config_ready),
        .config_valid       (config_valid),
        .config_baud_rate   (config_baud_rate),
        .config_data_bits   (config_data_bits),
        .config_stop_bits   (config_stop_bits),
        .config_parity      (config_parity),

        .rx_ready           (rx_ready),
        .rx_valid           (rx_valid),
        .rx_data            (rx_data),
        .rx_error           (rx_error),

        .rx                 (rx)
    );

endmodule
