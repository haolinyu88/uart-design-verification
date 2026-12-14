//=============================================================================
// uart_tb_pkg.sv -- shared UART TB utilities (pure functions: encodings / reference model / baud constants)
//
// Shared by all TBs: encodings, reference model (frame encode/decode, parity)
// and baud period constants. Used by every module-level directed TB.
//
// Rule: the reference model is derived from the spec, independent of the RTL.
//       Never change it just to match the RTL -- the scoreboard would be meaningless.
//=============================================================================
`ifndef UART_TB_PKG_SV
`define UART_TB_PKG_SV

package uart_tb_pkg;

  //---------------------------------------------------------------------------
  // encodings (match rtl/uart_defs.vh; enums give readable names in prints)
  //---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    BAUD_9600   = 2'b00,
    BAUD_19200  = 2'b01,
    BAUD_57600  = 2'b10,
    BAUD_115200 = 2'b11
  } baud_e;

  typedef enum logic [1:0] {
    PAR_NONE = 2'b00,
    PAR_ODD  = 2'b01,   // note: odd comes first
    PAR_EVEN = 2'b10,
    PAR_RSVD = 2'b11
  } parity_e;

  typedef enum logic [1:0] {
    ERR_NONE   = 2'b00,
    ERR_PARITY = 2'b01,
    ERR_STOP   = 2'b10,
    ERR_RSVD   = 2'b11
  } rx_err_e;

  typedef enum logic [1:0] {
    ADDR_STATUS   = 2'b00,
    ADDR_CONFIG   = 2'b01,
    ADDR_TRANSMIT = 2'b10,
    ADDR_RECEIVE  = 2'b11
  } addr_e;

  //---------------------------------------------------------------------------
  // one frame: config + payload
  //---------------------------------------------------------------------------
  typedef struct packed {
    baud_e   baud;
    logic    data_bits;   // 0 = 7 bit, 1 = 8 bit
    logic    stop_bits;   // 0 = 1 stop, 1 = 2 stop
    parity_e parity;
    logic [7:0] data;
  } uart_cfg_t;

  //---------------------------------------------------------------------------
  // baud rate -> bit period (ns)
  //
  // These are IDEAL values, used to drive the rx line from the TB.
  // The RTL's 125 MHz divisor rounding gives up to -0.269% error; the mismatch
  // is intentional and also exercises the receiver's frequency tolerance.
  // For tolerance-limit tests use baud_period_skewed() below.
  //---------------------------------------------------------------------------
  function automatic real baud_period_ns(baud_e b);
    case (b)
      BAUD_9600   : return 1.0e9 /   9600.0;  // 104166.67 ns
      BAUD_19200  : return 1.0e9 /  19200.0;  //  52083.33 ns
      BAUD_57600  : return 1.0e9 /  57600.0;  //  17361.11 ns
      BAUD_115200 : return 1.0e9 / 115200.0;  //   8680.56 ns
      default     : return 1.0e9 /   9600.0;
    endcase
  endfunction

  //---------------------------------------------------------------------------
  // actual RTL divisor (expected values for tb_baud_gen)
  //   DIV = round(125e6 / (baud * OSR))
  //---------------------------------------------------------------------------
  function automatic int unsigned expected_div(baud_e b, int unsigned osr);
    int unsigned f;
    case (b)
      BAUD_9600   : f =   9600 * osr;
      BAUD_19200  : f =  19200 * osr;
      BAUD_57600  : f =  57600 * osr;
      BAUD_115200 : f = 115200 * osr;
      default     : f =   9600 * osr;
    endcase
    return (125_000_000 + f/2) / f;
  endfunction

  //---------------------------------------------------------------------------
  // number of data bits
  //---------------------------------------------------------------------------
  function automatic int unsigned n_data_bits(logic data_bits);
    return data_bits ? 8 : 7;
  endfunction

  //---------------------------------------------------------------------------
  // mask data[7] in 7-bit mode (RTL must ignore it)
  //---------------------------------------------------------------------------
  function automatic logic [7:0] mask_data(logic [7:0] d, logic data_bits);
    return data_bits ? d : {1'b0, d[6:0]};
  endfunction

  //---------------------------------------------------------------------------
  // Reference model: parity bit
  //
  //   even -> total ones in data+parity even ->  ^data
  //   odd  -> total ones odd                 -> ~^data
  //
  //   The spec p3 wording ("Odd: parity = 1 if number of ones is odd") is wrong;
  //   the protocol definition is used. RSVD is treated as NONE (returns 0).
  //---------------------------------------------------------------------------
  function automatic logic calc_parity(logic [7:0] d, logic data_bits, parity_e p);
    logic [7:0] dm = mask_data(d, data_bits);
    case (p)
      PAR_EVEN : return  ^dm;
      PAR_ODD  : return ~^dm;
      default  : return 1'b0;   // NONE / RSVD: no parity bit
    endcase
  endfunction

  function automatic bit parity_enabled(parity_e p);
    return (p == PAR_ODD) || (p == PAR_EVEN);
  endfunction

  //---------------------------------------------------------------------------
  // total bits per frame (start + data + parity? + stop)
  //---------------------------------------------------------------------------
  function automatic int unsigned frame_bits(uart_cfg_t c);
    return 1 + n_data_bits(c.data_bits)
             + (parity_enabled(c.parity) ? 1 : 0)
             + (c.stop_bits ? 2 : 1);
  endfunction

  //=========================================================================
  // Reference model 1: config + data -> bit sequence on the line (one element per bit period)
  //   start(0) + data (LSB first, 7/8 bits) + parity? + stop(1) x 1/2
  //   Golden for the TX scoreboard; also used by the RX line driver.
  //=========================================================================
  function automatic void frame_to_bits(input uart_cfg_t c, output logic bits[$]);
    bits = {};
    bits.push_back(1'b0);                                   // start
    for (int i = 0; i < n_data_bits(c.data_bits); i++)
      bits.push_back(c.data[i]);                            // data, LSB first
    if (parity_enabled(c.parity))
      bits.push_back(calc_parity(c.data, c.data_bits, c.parity));
    repeat (c.stop_bits ? 2 : 1) bits.push_back(1'b1);      // stop
  endfunction

  //=========================================================================
  // Reference model 2: bit sequence -> data + expected error code (an ideal receiver)
  //   bits must be in frame_to_bits format (from the start bit, length = frame_bits).
  //   Error priority per decision D4: parity over stop.
  //   In 7-bit mode data[7] is always 0.
  //=========================================================================
  function automatic void bits_to_frame(input logic bits[$], input uart_cfg_t c,
                                        output logic [7:0] data, output rx_err_e err);
    int unsigned nd  = n_data_bits(c.data_bits);
    int unsigned pos = 1 + nd;                              // position after the last data bit
    bit par_bad  = 1'b0;
    bit stop_bad = 1'b0;
    data = 8'h00;
    for (int i = 0; i < nd; i++) data[i] = bits[1 + i];
    if (parity_enabled(c.parity)) begin
      par_bad = (bits[pos] !== calc_parity(data, c.data_bits, c.parity));
      pos++;
    end
    repeat (c.stop_bits ? 2 : 1) begin
      if (bits[pos] !== 1'b1) stop_bad = 1'b1;
      pos++;
    end
    err = par_bad ? ERR_PARITY : (stop_bad ? ERR_STOP : ERR_NONE);
  endfunction

  //=========================================================================
  // baud skew injection (RX tolerance tests)
  //   skew_pct > 0: sender is SLOWER than nominal (longer bit period).
  //=========================================================================
  function automatic real baud_period_skewed(baud_e b, real skew_pct);
    return baud_period_ns(b) * (1.0 + skew_pct / 100.0);
  endfunction

endpackage

`endif // UART_TB_PKG_SV
