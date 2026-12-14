`timescale 1ns/1ps

//=============================================================================
`include "uart_defs.vh"

module uart_controller (
    //-------------------------------------------------------------------------
    // System (Table 3)
    //-------------------------------------------------------------------------
    input  wire       clk,                 // 125 MHz
    input  wire       reset_n,             // synchronous, active low

    //-------------------------------------------------------------------------
    // System interface -- request channel (ready-valid slave)
    //-------------------------------------------------------------------------
    output reg        system_ready,        // can accept an access (registered)
    input  wire       system_valid,        // access valid
    input  wire [1:0] system_address,      // register address, Table 4
    input  wire       system_write,        // 1 = write, 0 = read
    input  wire [7:0] system_write_data,   // write data

    //-------------------------------------------------------------------------
    // System interface -- read response channel (ready-valid master)
    //-------------------------------------------------------------------------
    input  wire       system_read_ready,   // system ready for read data
    output reg        system_read_valid,   // read data valid (registered)
    output reg  [7:0] system_read_data,    // read data

    //-------------------------------------------------------------------------
    // Transmitter interface (ready-valid master)
    //-------------------------------------------------------------------------
    input  wire       tx_ready,
    output reg        tx_valid,
    output reg  [1:0] tx_baud_rate,
    output reg        tx_data_bits,
    output reg  [7:0] tx_data,
    output reg        tx_stop_bits,
    output reg  [1:0] tx_parity,

    //-------------------------------------------------------------------------
    // Receiver config interface (ready-valid master)
    //-------------------------------------------------------------------------
    input  wire       config_ready,
    output reg        config_valid,
    output reg  [1:0] config_baud_rate,
    output reg        config_data_bits,
    output reg        config_stop_bits,
    output reg  [1:0] config_parity,

    //-------------------------------------------------------------------------
    // Receiver read interface (ready side)
    //-------------------------------------------------------------------------
    output reg        rx_ready,
    input  wire       rx_valid,
    input  wire [7:0] rx_data,
    input  wire [1:0] rx_error
);

    //-------------------------------------------------------------------------
    // FSM states
    //-------------------------------------------------------------------------
    localparam [2:0] S_IDLE     = 3'd0; // system_ready = 1, wait for access
    localparam [2:0] S_DECODE   = 3'd1; // dispatch on address / write
    localparam [2:0] S_CFG_WAIT = 3'd2; // write config: wait config_ready
    localparam [2:0] S_TX_WAIT  = 3'd3; // write transmit: wait tx_ready
    localparam [2:0] S_RX_WAIT  = 3'd4; // read receive: wait rx_valid (may be long)
    localparam [2:0] S_RD_RESP  = 3'd5; // return read data, wait system_read_ready

    reg [2:0] state, next_state;

    //-------------------------------------------------------------------------
    // Registers (spec: no separate module needed)
    //-------------------------------------------------------------------------
    // status: 3 real bits.
    //   [0]   tx_ready -- live tx_ready input, not latched (decision D5)
    //   [2:1] rx_error -- error of the most recent RX fetch (decision D6)
    reg [1:0] reg_status_err;      // status[2:1]

    // config: 6 real bits
    reg [`UART_CFG_WIDTH-1:0] reg_config;

    // transmit / receive: full 8 bits
    reg [7:0] reg_transmit;
    reg [7:0] reg_receive;

    // Reset config (decision D7): 9600 / 8 bits / none / 1 stop = 6'b00_0_1_00.
    // Must match uart_rx's reset value so config reads back what RX uses.
    localparam [`UART_CFG_WIDTH-1:0] CFG_RESET =
        {`UART_PAR_NONE, `UART_STOP_1, `UART_DATA_8BIT, `UART_BAUD_9600};

    //-------------------------------------------------------------------------
    // Latched request (captured on the IDLE handshake)
    //-------------------------------------------------------------------------
    reg [1:0] req_addr;
    reg       req_write;
    reg [7:0] req_wdata;

    //-------------------------------------------------------------------------
    // Handshakes
    //-------------------------------------------------------------------------
    wire      sys_handshake;   // system_ready && system_valid
    wire      rd_handshake;    // system_read_valid && system_read_ready
    wire      cfg_handshake;   // config_valid && config_ready
    wire      txr_handshake;   // tx_valid && tx_ready
    wire      rxd_handshake;   // rx_ready && rx_valid

    assign sys_handshake = system_ready      && system_valid;
    assign rd_handshake  = system_read_valid && system_read_ready;
    assign cfg_handshake = config_valid      && config_ready;
    assign txr_handshake = tx_valid          && tx_ready;
    assign rxd_handshake = rx_ready          && rx_valid;

    //-------------------------------------------------------------------------
    // config register fields (for tx_* / config_* outputs)
    //-------------------------------------------------------------------------
    wire [1:0] cfg_baud  = reg_config[`UART_CFG_BAUD_MSB:`UART_CFG_BAUD_LSB];
    wire       cfg_data  = reg_config[`UART_CFG_DATA_BIT];
    wire       cfg_stop  = reg_config[`UART_CFG_STOP_BIT];
    wire [1:0] cfg_par   = reg_config[`UART_CFG_PAR_MSB:`UART_CFG_PAR_LSB];

    //-------------------------------------------------------------------------
    // Decode branches (true only in S_DECODE)
    //   Writes to status / receive match none -> back to IDLE, no effect
    //-------------------------------------------------------------------------
    wire in_decode   = (state == S_DECODE);
    wire dec_wr_cfg  = in_decode &&  req_write && (req_addr == `UART_ADDR_CONFIG);
    wire dec_wr_tx   = in_decode &&  req_write && (req_addr == `UART_ADDR_TRANSMIT);
    wire dec_rd_rx   = in_decode && !req_write && (req_addr == `UART_ADDR_RECEIVE);
    wire dec_rd_reg  = in_decode && !req_write && (req_addr != `UART_ADDR_RECEIVE);

    // Plain register read data (narrow registers zero-extended, spec p18).
    //   transmit is write-only and reads 0. Spec p19 "read-only outputs zeros"
    //   is a typo (docs/spec_notes.md errata); receive is RO and returns data.
    reg [7:0] reg_rdata;
    always @(*) begin
        case (req_addr)
            `UART_ADDR_STATUS : reg_rdata = {5'b0, reg_status_err, tx_ready}; // live tx_ready
            `UART_ADDR_CONFIG : reg_rdata = {2'b0, reg_config};
            default           : reg_rdata = 8'h00;  // TRANSMIT (WO); RECEIVE uses another path
        endcase
    end


    //=========================================================================
    // Next-state logic
    //=========================================================================
    always @(*) begin
        next_state = state;  // default: hold (no latch)
        case (state)
            S_IDLE     : if (sys_handshake) next_state = S_DECODE;
            S_DECODE   : begin
                if      (dec_wr_cfg) next_state = S_CFG_WAIT;
                else if (dec_wr_tx)  next_state = S_TX_WAIT;
                else if (dec_rd_rx)  next_state = S_RX_WAIT;
                else if (dec_rd_reg) next_state = S_RD_RESP;
                else                 next_state = S_IDLE;     // write to RO register: ignored
            end
            S_CFG_WAIT : if (cfg_handshake) next_state = S_IDLE;
            S_TX_WAIT  : if (txr_handshake) next_state = S_IDLE;
            S_RX_WAIT  : if (rxd_handshake) next_state = S_RD_RESP;
            S_RD_RESP  : if (rd_handshake)  next_state = S_IDLE;
            default    : next_state = S_IDLE;
        endcase
    end


    //=========================================================================
    // State register + request latch + system_ready
   
    //=========================================================================
    always @(posedge clk) begin
        if (!reset_n) begin
            state        <= S_IDLE;
            system_ready <= 1'b1;
            req_addr     <= 2'b00;
            req_write    <= 1'b0;
            req_wdata    <= 8'h00;
        end
        else begin
            state <= next_state;
            if (sys_handshake) begin
                req_addr     <= system_address;
                req_write    <= system_write;
                req_wdata    <= system_write_data;
                system_ready <= 1'b0;
            end
            else if (state != S_IDLE && next_state == S_IDLE) begin
                system_ready <= 1'b1;
            end
        end
    end


    //=========================================================================
    // Register writes + RX fetch capture
    //   write config   : low 6 bits kept, upper 2 dropped (spec p18)
    //   write transmit : stored in transmit register (spec p19 step 1)
    //   status / receive are read-only; they update only on the RX handshake
    //=========================================================================
    always @(posedge clk) begin
        if (!reset_n) begin
            reg_config     <= CFG_RESET;
            reg_transmit   <= 8'h00;
            reg_receive    <= 8'h00;
            reg_status_err <= `UART_ERR_NONE;
        end
        else begin
            if (dec_wr_cfg) reg_config   <= req_wdata[`UART_CFG_WIDTH-1:0];
            if (dec_wr_tx)  reg_transmit <= req_wdata;
            if (rxd_handshake) begin
                reg_receive    <= rx_data;
                reg_status_err <= rx_error;
            end
        end
    end


    //=========================================================================
    // RX config outputs
    
    //=========================================================================
    always @(posedge clk) begin
        if (!reset_n) begin
            config_valid     <= 1'b0;
            config_baud_rate <= CFG_RESET[`UART_CFG_BAUD_MSB:`UART_CFG_BAUD_LSB];
            config_data_bits <= CFG_RESET[`UART_CFG_DATA_BIT];
            config_stop_bits <= CFG_RESET[`UART_CFG_STOP_BIT];
            config_parity    <= CFG_RESET[`UART_CFG_PAR_MSB:`UART_CFG_PAR_LSB];
        end
        else if (dec_wr_cfg) begin
            config_valid     <= 1'b1;
            config_baud_rate <= req_wdata[`UART_CFG_BAUD_MSB:`UART_CFG_BAUD_LSB];
            config_data_bits <= req_wdata[`UART_CFG_DATA_BIT];
            config_stop_bits <= req_wdata[`UART_CFG_STOP_BIT];
            config_parity    <= req_wdata[`UART_CFG_PAR_MSB:`UART_CFG_PAR_LSB];
        end
        else if (cfg_handshake) begin
            config_valid     <= 1'b0;
        end
    end


    //=========================================================================
    // TX request outputs
    
    //=========================================================================
    always @(posedge clk) begin
        if (!reset_n) begin
            tx_valid     <= 1'b0;
            tx_baud_rate <= CFG_RESET[`UART_CFG_BAUD_MSB:`UART_CFG_BAUD_LSB];
            tx_data_bits <= CFG_RESET[`UART_CFG_DATA_BIT];
            tx_stop_bits <= CFG_RESET[`UART_CFG_STOP_BIT];
            tx_parity    <= CFG_RESET[`UART_CFG_PAR_MSB:`UART_CFG_PAR_LSB];
            tx_data      <= 8'h00;
        end
        else if (dec_wr_tx) begin
            tx_valid     <= 1'b1;
            tx_baud_rate <= cfg_baud;
            tx_data_bits <= cfg_data;
            tx_stop_bits <= cfg_stop;
            tx_parity    <= cfg_par;
            tx_data      <= req_wdata;   // same value written to reg_transmit
        end
        else if (txr_handshake) begin
            tx_valid     <= 1'b0;
        end
    end


    //=========================================================================
    // RX read request (rx_ready)
    //   High on a receive read, low after the rx_valid handshake. No timeout
    //   (known issue B2).
    //=========================================================================
    always @(posedge clk) begin
        if (!reset_n)           rx_ready <= 1'b0;
        else if (dec_rd_rx)     rx_ready <= 1'b1;
        else if (rxd_handshake) rx_ready <= 1'b0;
    end


    //=========================================================================
    // Read response channel
    //   plain registers: data and valid set in S_DECODE
    //   receive        : rx_data used directly on the RX handshake
    //                    (reg_receive updates on the same edge)
    //   valid and data hold until the handshake.
    //=========================================================================
    always @(posedge clk) begin
        if (!reset_n) begin
            system_read_valid <= 1'b0;
            system_read_data  <= 8'h00;
        end
        else if (dec_rd_reg) begin
            system_read_valid <= 1'b1;
            system_read_data  <= reg_rdata;
        end
        else if (rxd_handshake) begin
            system_read_valid <= 1'b1;
            system_read_data  <= rx_data;
        end
        else if (rd_handshake) begin
            system_read_valid <= 1'b0;
        end
    end

endmodule
