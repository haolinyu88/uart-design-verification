//=============================================================================
// uart_line_monitor -- decodes frames from one UART line (like uvm_monitor)
//
// An ideal receiver: knows each frame's config, samples the whole frame every
// clock, decodes data and error code, and ap.write()s it.
//
// Per-frame config:
//   cfg_mb != null : one item per start bit (TX TB: from the req monitor, i.e.
//                    requests the DUT accepted, 1:1). None available = a frame
//                    nobody requested.
//   cfg_mb == null : fixed_cfg (set by the test for top / loopback).
//
// Check (much stricter than one mid-bit sample): all frame_bits x DIV cycles
// are captured and all DIV samples of bit k must equal that bit, i.e. every
// bit is exactly DIV clocks wide and edges occur only at k*DIV. Mid-bit
// sampling alone would pass bits that are tens of cycles off.
// (Spec: one bit = one baud tick = DIV clocks; TX output delay from the tick
//  is fixed, so edge spacing is exactly DIV. Testplan FT_TX_09 allows +/-1;
//  exact is used here.)
//
// Reset: a frame is dropped if reset_n = 0 during capture.
//=============================================================================
class uart_line_monitor;

  string               name;
  virtual uart_if      vif;
  mailbox #(uart_txn)  cfg_mb;           // may be null
  uart_txn             fixed_cfg;
  uart_mbox_fanout     ap = new();

  int unsigned         n_frames = 0;
  int unsigned         n_timing_err = 0;

  function new(string name, virtual uart_if vif, mailbox #(uart_txn) cfg_mb = null);
    this.name   = name;
    this.vif    = vif;
    this.cfg_mb = cfg_mb;
  endfunction

  task run();
    logic prev = 1'b1, cur;
    forever begin
      @(vif.mon_cb);
      if (!vif.mon_cb.reset_n) begin prev = 1'b1; continue; end
      cur = vif.mon_cb.line;
      if (prev === 1'b1 && cur === 1'b0) begin
        capture(prev);                   // on return prev = last sample of the frame
      end
      else begin
        if (cur !== 1'b0 && cur !== 1'b1)
          tb_report::error(name, $sformatf("line is %b (not 0/1) out of reset", cur));
        prev = cur;
      end
    end
  endtask

  //---------------------------------------------------------------------------
  // Entered on the first low sample of the start bit
  //---------------------------------------------------------------------------
  task capture(output logic last);
    uart_txn     c, t;
    logic        s[$];
    logic        bits[$];
    int unsigned div, nb, n_all;
    logic [7:0]  d;
    rx_err_e     e;
    time         t0 = $time;
    bit          bad_timing = 0;

    last = 1'b1;
    if (cfg_mb != null) begin
      if (!cfg_mb.try_get(c)) begin
        tb_report::error(name, "start bit on the line but no request was accepted for it");
        wait_line_idle();
        return;
      end
    end
    else c = fixed_cfg;

    div   = c.bit_cycles();
    nb    = c.n_frame_bits();
    n_all = nb * div;

    s.push_back(1'b0);
    for (int i = 1; i < n_all; i++) begin
      @(vif.mon_cb);
      if (!vif.mon_cb.reset_n) begin
        tb_report::info(name, $sformatf("frame %s aborted by reset", c.cfg_str()), 1);
        return;
      end
      s.push_back(vif.mon_cb.line);
    end
    last = s[n_all-1];

    // take each bit's midpoint value and require it constant for the whole bit
    for (int k = 0; k < nb; k++) begin
      logic v = s[k*div + div/2];
      bits.push_back(v);
      for (int j = k*div; j < (k+1)*div; j++) begin
        if (s[j] !== v && !bad_timing) begin
          bad_timing = 1;
          n_timing_err++;
          tb_report::error(name, $sformatf(
            "%s frame @%0t: bit %0d (of %0d) not stable for %0d cycles -- cycle %0d of the bit is %b, mid is %b",
            c.cfg_str(), t0, k, nb, div, j - k*div, s[j], v));
        end
      end
    end

    bits_to_frame(bits, c.to_cfg(), d, e);
    t         = c.copy();
    t.data    = d;
    t.err     = e;
    t.t_start = t0;
    n_frames++;
    tb_report::info(name, $sformatf("frame %s", t.convert2string()), 1);
    ap.write(t);
  endtask

  // after an unexpected frame, wait until the line is idle (high for 2 slowest bit periods)
  task wait_line_idle();
    int unsigned hi = 0;
    while (hi < 2 * expected_div(BAUD_9600, 1)) begin
      @(vif.mon_cb);
      hi = (vif.mon_cb.line === 1'b1) ? hi + 1 : 0;
    end
  endtask

endclass
