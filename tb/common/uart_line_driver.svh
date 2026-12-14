//=============================================================================
// uart_line_driver -- plays the remote UART device, sending frames on a line
//                     (like uvm_driver)
//
// Unlike the other drivers it does NOT follow the DUT clock: a real remote
// device has its own oscillator with no phase relation to our 125 MHz. So
// line_o is driven in absolute time (#delay, real ns) and each frame start
// gets a random 0-8 ns sub-cycle offset, so the synchronizer / start detect
// see realistic timing. (The spec appendix task drives on @(posedge clk_9600),
// i.e. assumes a shared clock, and cannot test an asynchronous input.)
//
// For each frame the reference model computes what an ideal receiver should
// get (bits_to_frame on the bits actually sent, so injected errors show up in
// the expected error code and priority rule D4 lives only in the model) and
// sends it to the scoreboard through ap.
//
// Injection (uart_txn control fields):
//   idle_bits    idle before the frame (bit periods), 0 = back-to-back
//   skew_pct     sender baud-rate error
//   inj_par      flip the parity bit
//   inj_stop     send the selected stop bit(s) as 0
//   glitch_ticks no frame, just a short low pulse (false start bit)
//
// Two bugs in the spec appendix task: stop bits are driven rx = 0 (must be 1)
// and parity is missing. Both follow the protocol here.
//=============================================================================
class uart_line_driver;

  virtual uart_if      vif;
  mailbox #(uart_txn)  seq_mb;
  uart_mbox_fanout     ap = new();        // expected (ideal receiver result)

  bit                  busy = 0;
  int unsigned         n_frames = 0;
  int unsigned         n_glitches = 0;
  time                 t_last_start;      // falling edge of the last start bit
  time                 t_last_end;        // end of the last stop bit

  function new(virtual uart_if vif, mailbox #(uart_txn) seq_mb);
    this.vif    = vif;
    this.seq_mb = seq_mb;
  endfunction

  function void idle_line();
    vif.line_o = 1'b1;
    busy = 0;
  endfunction

  task run();
    uart_txn t;
    vif.line_o = 1'b1;
    forever begin
      seq_mb.get(t);
      busy = 1;
      drive(t);
      busy = 0;
    end
  endtask

  task drive(uart_txn t);
    real        bp = baud_period_skewed(t.baud, t.skew_pct);   // sender bit period (ns)
    uart_cfg_t  c  = t.to_cfg();
    logic       bits[$];
    int unsigned nd = n_data_bits(t.data_bits);
    int unsigned pos;
    logic [7:0] d;
    rx_err_e    e;
    uart_txn    x;

    // pre-frame idle + random sub-cycle offset (not for back-to-back, which must be zero-gap)
    if (t.idle_bits > 0.0) begin
      #(t.idle_bits * bp);
      #($urandom_range(0, 7999) / 1000.0);
    end

    // false start: one low pulse only, no expected item
    if (t.glitch_ticks > 0) begin
      vif.line_o = 1'b0;
      #(t.glitch_ticks * expected_div(t.baud, 16) * 8.0);
      vif.line_o = 1'b1;
      n_glitches++;
      tb_report::info("LINE_DRV", $sformatf("glitch %0d ticks @ %s", t.glitch_ticks,
                                            t.baud.name()), 1);
      return;
    end

    // reference model builds the bit sequence, then errors are injected
    frame_to_bits(c, bits);
    pos = 1 + nd;
    if (parity_enabled(t.parity)) begin
      if (t.inj_par) bits[pos] = ~bits[pos];
      pos++;
    end
    for (int s = 0; s < (t.stop_bits ? 2 : 1); s++)
      if (t.inj_stop[s]) bits[pos + s] = 1'b0;

    // expected = ideal receiver's decode of the bits actually sent
    bits_to_frame(bits, c, d, e);
    x         = t.copy();
    x.err     = e;
    x.t_start = $time;
    ap.write(x);
    tb_report::info("LINE_DRV", $sformatf("send %s skew=%0.2f%% inj_par=%0b inj_stop=%b",
                                          x.convert2string(), t.skew_pct, t.inj_par, t.inj_stop), 1);

    t_last_start = $time;
    foreach (bits[i]) begin
      vif.line_o = bits[i];
      #(bp);
    end
    vif.line_o   = 1'b1;
    t_last_end   = $time;
    n_frames++;
  endtask

endclass
