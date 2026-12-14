//=============================================================================
// uart_txn -- one UART transaction (like uvm_sequence_item)
//
// The same class means different things in different places:
//   - from a sequence    : config + data to send, plus stimulus controls (gap / withdraw)
//   - from req monitor   : config + data the DUT accepted; err is always NONE
//   - from line monitor  : config + data seen on the line + decoded err
// The scoreboard compares protocol fields only (compare()), not stimulus controls.
//=============================================================================
class uart_txn;

  //---------------------------------------------------------------------------
  // protocol fields
  //---------------------------------------------------------------------------
  rand baud_e      baud;
  rand logic       data_bits;     // 0 = 7 bit, 1 = 8 bit
  rand logic       stop_bits;     // 0 = 1 stop, 1 = 2 stop
  rand parity_e    parity;
  rand logic [7:0] data;
  rx_err_e         err = ERR_NONE;

  //---------------------------------------------------------------------------
  // stimulus control fields (driver only)
  //---------------------------------------------------------------------------
  // cycles TX stays idle (tx_ready=1, valid=0) before this request.
  // 0 = back-to-back: valid stays high after the previous handshake; handshake as soon as TX is idle.
  rand int unsigned gap;
  // >0: raise valid only this many cycles, withdraw if no handshake (illegal use; checks TX ignores it)
  int unsigned      withdraw_after = 0;

  // ---- line driver controls (uart_line_driver, RX TB) ----
  real              idle_bits    = 2.0;  // idle bit periods before the frame; 0 = back-to-back
  real              skew_pct     = 0.0;  // sender baud error (%), >0 = sender slower
  bit               inj_par      = 0;    // flip the parity bit (no effect without parity)
  bit [1:0]         inj_stop     = 0;    // bit i = 1: send stop bit i as 0
  int unsigned      glitch_ticks = 0;    // >0: no frame, only a low pulse this many 16x ticks long

  //---------------------------------------------------------------------------
  // observed fields (filled by monitors)
  //---------------------------------------------------------------------------
  int unsigned idle_before;       // req monitor: cycles TX was idle (ready=1) before the handshake
  time         t_start;           // line monitor: start-bit falling edge time

  //---------------------------------------------------------------------------
  // default constraints: legal config, biased to fast baud (a 9600 frame costs 1.25 ms of sim time)
  //---------------------------------------------------------------------------
  constraint c_parity_legal { parity inside {PAR_NONE, PAR_ODD, PAR_EVEN}; }
  constraint c_baud_dist    { baud dist {BAUD_115200 := 6, BAUD_57600 := 2,
                                         BAUD_19200 := 1, BAUD_9600 := 1}; }
  constraint c_gap          { gap dist {0 := 3, [1:10] := 4, [11:200] := 3}; }

  //---------------------------------------------------------------------------
  // helpers
  //---------------------------------------------------------------------------
  function uart_cfg_t to_cfg();
    uart_cfg_t c;
    c.baud      = baud;
    c.data_bits = data_bits;
    c.stop_bits = stop_bits;
    c.parity    = parity;
    c.data      = data;
    return c;
  endfunction

  function void set_cfg(baud_e b, logic db, logic sb, parity_e p, logic [7:0] d);
    baud = b; data_bits = db; stop_bits = sb; parity = p; data = d;
  endfunction

  // one bit on the line = this many 125 MHz clocks (1x divisor, computed from the spec)
  function int unsigned bit_cycles();
    return expected_div(baud, 1);
  endfunction

  function int unsigned n_frame_bits();
    return frame_bits(to_cfg());
  endfunction

  function uart_txn copy();
    uart_txn t = new();
    t.baud = baud; t.data_bits = data_bits; t.stop_bits = stop_bits;
    t.parity = parity; t.data = data; t.err = err;
    t.gap = gap; t.withdraw_after = withdraw_after;
    t.idle_bits = idle_bits; t.skew_pct = skew_pct; t.inj_par = inj_par;
    t.inj_stop = inj_stop; t.glitch_ticks = glitch_ticks;
    t.idle_before = idle_before; t.t_start = t_start;
    return t;
  endfunction

  // Convention: this = expected, rhs = actual.
  //   expected data may carry bit 7 (the TB sends 8'hFF in 7-bit mode on purpose);
  //   actual data must EQUAL the masked value -- in 7-bit mode the DUT's bit 7
  //   must be 0; masking both sides would let that bug through.
  function bit compare_payload(uart_txn rhs);
    return rhs.data === mask_data(data, data_bits) && err == rhs.err;
  endfunction

  // exact compare without masking: tx_data in controller -> TX requests is the
  // raw 8 bits (in 7-bit mode TX drops bit 7 itself; the controller must not change it)
  function bit compare_exact(uart_txn rhs);
    return baud == rhs.baud && data_bits == rhs.data_bits &&
           stop_bits == rhs.stop_bits && parity == rhs.parity &&
           data === rhs.data && err == rhs.err;
  endfunction

  // protocol fields + full payload
  function bit compare(uart_txn rhs);
    return baud == rhs.baud && data_bits == rhs.data_bits &&
           stop_bits == rhs.stop_bits && parity == rhs.parity &&
           compare_payload(rhs);
  endfunction

  function string cfg_str();
    return $sformatf("%s %0d%s%0d", baud.name(), n_data_bits(data_bits),
                     (parity == PAR_ODD)  ? "O" :
                     (parity == PAR_EVEN) ? "E" :
                     (parity == PAR_RSVD) ? "R" : "N",
                     stop_bits ? 2 : 1);
  endfunction

  function string convert2string();
    return $sformatf("{%s data=%h err=%s}", cfg_str(), data, err.name());
  endfunction

endclass
