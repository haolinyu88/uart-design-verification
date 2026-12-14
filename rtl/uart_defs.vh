//=============================================================================

//=============================================================================
`ifndef UART_DEFS_VH
`define UART_DEFS_VH

//-----------------------------------------------------------------------------
// System
//-----------------------------------------------------------------------------
`define UART_CLK_FREQ_HZ   125_000_000   // 125 MHz system clock (Table 1)
`define UART_OSR           16            // RX oversampling ratio

//-----------------------------------------------------------------------------
// baud_rate (2 bits) -- Tables 1 / 5
//-----------------------------------------------------------------------------
`define UART_BAUD_9600     2'b00
`define UART_BAUD_19200    2'b01
`define UART_BAUD_57600    2'b10
`define UART_BAUD_115200   2'b11

//-----------------------------------------------------------------------------
// data_bits (1 bit)
//-----------------------------------------------------------------------------
`define UART_DATA_7BIT     1'b0
`define UART_DATA_8BIT     1'b1

//-----------------------------------------------------------------------------
// stop_bits (1 bit)
//-----------------------------------------------------------------------------
`define UART_STOP_1        1'b0
`define UART_STOP_2        1'b1

//-----------------------------------------------------------------------------
// parity (2 bits). Note: odd = 01, even = 10.
//-----------------------------------------------------------------------------
`define UART_PAR_NONE      2'b00
`define UART_PAR_ODD       2'b01
`define UART_PAR_EVEN      2'b10
`define UART_PAR_RSVD      2'b11

//-----------------------------------------------------------------------------
// rx_error (2 bits) -- Table 2
// The spec defines no overrun code (11 = reserved) and no priority when parity
// and stop errors occur together. Here parity error wins (docs/spec_notes.md).
//-----------------------------------------------------------------------------
`define UART_ERR_NONE      2'b00
`define UART_ERR_PARITY    2'b01
`define UART_ERR_STOP      2'b10
`define UART_ERR_RSVD      2'b11

//-----------------------------------------------------------------------------
// Register addresses (2 bits) -- Table 4
//-----------------------------------------------------------------------------
`define UART_ADDR_STATUS   2'b00   // RO: [0] tx_ready, [2:1] rx_error
`define UART_ADDR_CONFIG   2'b01   // RW: [1:0] baud, [2] data, [3] stop, [5:4] parity
`define UART_ADDR_TRANSMIT 2'b10   // WO: write starts a frame, reads return 0
`define UART_ADDR_RECEIVE  2'b11   // RO: read fetches data from RX

//-----------------------------------------------------------------------------
// config register fields -- Table 5
//-----------------------------------------------------------------------------
`define UART_CFG_BAUD_MSB  1
`define UART_CFG_BAUD_LSB  0
`define UART_CFG_DATA_BIT  2
`define UART_CFG_STOP_BIT  3
`define UART_CFG_PAR_MSB   5
`define UART_CFG_PAR_LSB   4
`define UART_CFG_WIDTH     6    // 6 bits used; upper 2 read as 0

//-----------------------------------------------------------------------------
// status register fields -- Table 4
//-----------------------------------------------------------------------------
`define UART_ST_TXRDY_BIT  0
`define UART_ST_ERR_MSB    2
`define UART_ST_ERR_LSB    1
`define UART_ST_WIDTH      3    // 3 bits used; upper 5 read as 0

`endif // UART_DEFS_VH
