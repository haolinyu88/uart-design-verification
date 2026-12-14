`timescale 1ns/1ps
//=============================================================================
// tb_uart_top.sv -- uart_top integration TB (layered classes, no UVM)
//
// The spec only asks for FPGA board testing of the top (p22), not simulation. This TB
// drives everything through the system register interface (as software sees it), plus a switchable rx line.
//
//   rx input select (loopback bit):
//     loopback = 1 : rx = tx            -- end to end: data written to transmit must be read from receive
//     loopback = 0 : rx = external peer -- uart_line_driver plays the peer, can inject errors / overrun
//
// Structure:
//
//   sequence --sys_seq_mb--> sys_driver ==sys_if==> [uart_top] --tx--> txl (uart_if) --+
//            --line_seq_mb-> uart_line_driver ==rxl (uart_if)==> mux <-- loopback -----+
//                                                                  +--> [uart_top].rx
//
//   sys_monitor.ap ---> top_model (register model + end-to-end expectations)
//   top_model: transmit write -> TX_LINE_SB expected (config snapshot + data),
//                             and passes the config to the tx line monitor (cycle-exact decode)
//              receive read -> must equal the ideal decode of the next frame on the rx line:
//                             from the tx line monitor in loopback, from the line driver otherwise
//              status read  -> [2:1] = error code of the frame from the last receive read
//   tx line monitor.ap ---> TX_LINE_SB (actual) / rx expected queue / coverage
//
//   Internal interfaces (controller<->tx, controller<->rx) get passive monitors (UVM passive agent):
//     protocol checks only (valid held until handshake, rx_error never 11, ...), no comparison.
//
// Split with the unit TBs: they already cover each module's function; this TB checks
//   - wiring / parameters (config fields in the right bits, rx_error not swapped ...)
//   - cross-module interaction (TX/RX same config, back-to-back, overrun, config switch timing)
//   - system-level behavior of known issues (B1, B6)
//
// Testplan mapping (docs/testplan.md):
//   TC_TOP_01  loopback single frame (reset config + 115200)     -> seq_sanity
//   TC_TOP_02  loopback over all configs (48 + parity RSVD 16)   -> seq_cfg_all
//   TC_TOP_03  256 data values (115200 8E1)                      -> seq_data_256
//   TC_TOP_04  consecutive frames, none lost (1 / 2-4 / 5-16)    -> seq_burst
//   TC_TOP_05  config change between frames takes effect         -> seq_cfg_switch
//   TC_TOP_06  recovery after mid-frame reset (TX busy / RX busy / mid-access) -> test_reset_mid
//   TC_TOP_07  B1 overrun loses data with no error code (KNOWN_ISSUE) -> test_b1_overrun
//   TC_TOP_08  B6 config write right after transmit write (KNOWN_ISSUE) -> test_b6
//   TC_TOP_09  external peer parity / stop errors reach status end to end -> seq_ext_errors
//   TC_TOP_10  external peer +/-3% skew (12-bit frame) must pass      -> seq_ext_skew
//              In loopback TX/RX share a clock, so an RX divisor off by a few percent still
//              passes (mutant P6 showed this); only an "external oscillator" catches it.
//
// Usage: vsim ... +verbose (print every txn) / +vcd (dump top-level VCD)
//=============================================================================
`include "uart_defs.vh"

module tb_uart_top;

  import uart_tb_pkg::*;
  import uart_tb_env_pkg::*;
  import line_agent_pkg::*;
  import tx_agent_pkg::*;
  import rx_agent_pkg::*;
  import sys_agent_pkg::*;

  localparam real CLK_PERIOD = 8.0;   // 125 MHz

  // config register after reset (D7: 9600 / 8 bits / none / 1 stop) = 6'h04
  localparam logic [5:0] CFG_RESET = {PAR_NONE, 1'b0, 1'b1, BAUD_9600};

  logic clk = 1'b0;
  logic reset_n = 1'b0;

  always #(CLK_PERIOD/2.0) clk = ~clk;

  //---------------------------------------------------------------------------
  // interfaces + DUT
  //---------------------------------------------------------------------------
  sys_if     sys (.clk(clk), .reset_n(reset_n));
  uart_if    txl (.clk(clk), .reset_n(reset_n));   // DUT tx line (monitor only)
  uart_if    rxl (.clk(clk), .reset_n(reset_n));   // external peer line (line driver)
  tx_req_if  txi (.clk(clk), .reset_n(reset_n));   // internal: controller <-> uart_tx (passive)
  rx_host_if rxi (.clk(clk), .reset_n(reset_n));   // internal: controller <-> uart_rx (passive)

  bit  loopback = 1'b1;
  wire rx_in    = loopback ? txl.line : rxl.line;

  uart_top u_dut (
    .clk               (clk),
    .reset_n           (reset_n),
    .system_ready      (sys.system_ready),
    .system_valid      (sys.system_valid),
    .system_address    (sys.system_address),
    .system_write      (sys.system_write),
    .system_write_data (sys.system_write_data),
    .system_read_ready (sys.system_read_ready),
    .system_read_valid (sys.system_read_valid),
    .system_read_data  (sys.system_read_data),
    .tx                (txl.line),
    .rx                (rx_in)
  );

  // internal interfaces: connect uart_top's nets to the passive interfaces (wires; TB *_o stay z)
  assign txi.tx_ready         = u_dut.tx_ready;
  assign txi.tx_valid         = u_dut.tx_valid;
  assign txi.tx_baud_rate     = u_dut.tx_baud_rate;
  assign txi.tx_data_bits     = u_dut.tx_data_bits;
  assign txi.tx_data          = u_dut.tx_data;
  assign txi.tx_stop_bits     = u_dut.tx_stop_bits;
  assign txi.tx_parity        = u_dut.tx_parity;
  assign rxi.config_ready     = u_dut.config_ready;
  assign rxi.config_valid     = u_dut.config_valid;
  assign rxi.config_baud_rate = u_dut.config_baud_rate;
  assign rxi.config_data_bits = u_dut.config_data_bits;
  assign rxi.config_stop_bits = u_dut.config_stop_bits;
  assign rxi.config_parity    = u_dut.config_parity;
  assign rxi.rx_ready         = u_dut.rx_ready;
  assign rxi.rx_valid         = u_dut.rx_valid;
  assign rxi.rx_data          = u_dut.rx_data;
  assign rxi.rx_error         = u_dut.rx_error;

  initial begin
    sys.system_valid      = 1'b0;
    sys.system_address    = 2'b00;
    sys.system_write      = 1'b0;
    sys.system_write_data = 8'h00;
    sys.system_read_ready = 1'b0;
    rxl.line_o            = 1'b1;     // external line idles high
  end


  //===========================================================================
  // system-level reference model
  //===========================================================================
  class top_model;
    mailbox #(reg_txn)  acc_mb = new();
    mailbox #(uart_txn) rx_exp = new();      // frames arriving on the rx line, in order (ideal decode)
    mailbox #(uart_txn) tx_exp;              // -> TX_LINE_SB.exp_mb
    mailbox #(uart_txn) mon_cfg_mb;          // -> tx line monitor's cfg_mb

    logic [5:0]  cfg;
    logic [1:0]  st_err;
    // mute = 1: receive / status reads are logged, not compared (for "wrong per spec" cases like B6)
    bit          mute = 0;
    int unsigned rx_wait_ns = 30_000_000;    // max wait for the expected frame on a receive read (> slowest frame)
    int unsigned n_checked = 0, n_rx = 0, n_bad = 0;
    uart_txn     last_rx_exp;

    function new(mailbox #(uart_txn) tx_exp, mailbox #(uart_txn) mon_cfg_mb);
      this.tx_exp     = tx_exp;
      this.mon_cfg_mb = mon_cfg_mb;
      reset();
    endfunction

    function void reset();
      cfg    = CFG_RESET;
      st_err = ERR_NONE;
    endfunction

    function void flush();
      reg_txn  a;
      uart_txn r;
      while (acc_mb.try_get(a)) ;
      while (rx_exp.try_get(r)) ;
    endfunction

    static function uart_txn cfg_txn(logic [5:0] c, logic [7:0] d);
      uart_txn t = new();
      t.set_cfg(baud_e'(c[1:0]), c[2], c[3], parity_e'(c[5:4]), d);
      return t;
    endfunction

    task run();
      reg_txn a;
      forever begin
        acc_mb.get(a);
        predict(a);
      end
    endtask

    // a receive read can come before the tx line monitor finishes the frame (RX hands over at
    // the stop-bit midpoint), so block for the expected frame, up to rx_wait_ns.
    task get_rx_exp(output uart_txn r);
      r = null;
      fork
        rx_exp.get(r);
        #(rx_wait_ns * 1ns);
      join_any
      disable fork;
    endtask

    task predict(reg_txn a);
      logic [7:0] exp_d;
      logic [7:0] mask = 8'hFF;
      uart_txn    r, t;
      bit         skip = 0;
      if (a.write) begin
        case (a.addr)
          ADDR_CONFIG   : cfg = a.wdata[5:0];
          ADDR_TRANSMIT : begin
                            t = cfg_txn(cfg, a.wdata);
                            tx_exp.put(t);
                            mon_cfg_mb.put(t.copy());
                          end
          default       : ;
        endcase
        return;
      end
      case (a.addr)
        ADDR_STATUS   : begin exp_d = {5'b0, st_err, 1'b0}; mask = 8'hFE; skip = mute; end
        ADDR_CONFIG   : exp_d = {2'b00, cfg};
        ADDR_TRANSMIT : exp_d = 8'h00;
        default       : begin
                          get_rx_exp(r);
                          if (r == null) begin
                            n_bad++;
                            tb_report::error("TOP_MODEL", $sformatf(
                              "%s returned but no frame reached the rx line", a.convert2string()));
                            return;
                          end
                          n_rx++;
                          last_rx_exp = r;
                          exp_d  = mask_data(r.data, r.data_bits);
                          st_err = r.err;
                          skip   = mute;
                        end
      endcase
      if (skip) begin
        tb_report::info("TOP_MODEL", $sformatf("(muted) %s", a.convert2string()), 1);
        return;
      end
      n_checked++;
      if ((a.rdata & mask) !== (exp_d & mask)) begin
        n_bad++;
        tb_report::error("TOP_MODEL", $sformatf("%s, expected %h (mask %h)%s", a.convert2string(),
                         exp_d, mask, (a.addr == ADDR_RECEIVE) ? {" for frame ", r.convert2string()} : ""));
      end
      else
        tb_report::info("TOP_MODEL", $sformatf("OK %s", a.convert2string()), 1);
    endtask
  endclass


  //===========================================================================
  // coverage
  //===========================================================================
  class top_coverage;
    mailbox #(uart_txn) txf_mb = new();      // frames on the tx line (loopback)
    mailbox #(uart_txn) ext_mb = new();      // frames from the external peer
    uart_txn f, x;

    // consecutive frame count (COV_TOP_BTB): idle < 2 bit periods counts as consecutive
    int unsigned run_len = 0;
    time         prev_end = 0;
    int unsigned run_sample;

    // COV_TOP_CFG: 48 bins + RSVD column
    covergroup cg_cfg;
      cp_baud : coverpoint f.baud;
      cp_db   : coverpoint f.data_bits;
      cp_sb   : coverpoint f.stop_bits;
      cp_par  : coverpoint f.parity {
        bins none = {PAR_NONE}; bins odd = {PAR_ODD}; bins even = {PAR_EVEN}; bins rsvd = {PAR_RSVD};
      }
      x_full  : cross cp_baud, cp_db, cp_sb, cp_par { ignore_bins no_rsvd = binsof(cp_par.rsvd); }
    endgroup

    // COV_TOP_DATA: 256 values in 8-bit frames; 7-bit mode x sent bit 7 = 1
    covergroup cg_data;
      cp_data : coverpoint f.data iff (f.data_bits) { bins v[] = {[0:255]}; }
    endgroup

    covergroup cg_btb;
      cp_run : coverpoint run_sample { bins one = {1}; bins b2_4 = {[2:4]}; bins b5_16 = {[5:16]}; }
    endgroup

    // errors injected by the external peer (system-level CR_ERR_CFG)
    covergroup cg_err;
      cp_err : coverpoint x.err { bins none = {ERR_NONE}; bins parity = {ERR_PARITY}; bins stop = {ERR_STOP};
                                  illegal_bins rsvd = {ERR_RSVD}; }
      cp_par : coverpoint x.parity { bins none = {PAR_NONE}; bins odd = {PAR_ODD}; bins even = {PAR_EVEN};
                                     ignore_bins rsvd = {PAR_RSVD}; }
      cp_sb  : coverpoint x.stop_bits;
      x_par  : cross cp_err, cp_par {
        illegal_bins par_err_no_parity = binsof(cp_err.parity) && binsof(cp_par.none);
        ignore_bins  stop_only = binsof(cp_err.stop);
      }
      x_sb   : cross cp_err, cp_sb { ignore_bins par_only = binsof(cp_err.parity); }
    endgroup

    function new();
      cg_cfg = new(); cg_data = new(); cg_btb = new(); cg_err = new();
    endfunction

    function void end_run();
      if (run_len > 0) begin
        run_sample = run_len;
        cg_btb.sample();
      end
      run_len = 0;
    endfunction

    task run();
      fork
        forever begin
          real bp;
          txf_mb.get(f);
          cg_cfg.sample();
          cg_data.sample();
          bp = baud_period_ns(f.baud);
          if (run_len > 0 && f.t_start - prev_end < 2.0 * bp) run_len++;
          else begin end_run(); run_len = 1; end
          prev_end = f.t_start + f.n_frame_bits() * f.bit_cycles() * 8;
        end
        forever begin ext_mb.get(x); cg_err.sample(); end
      join
    endtask

    function void flush();
      uart_txn t;
      while (txf_mb.try_get(t)) ;
      while (ext_mb.try_get(t)) ;
      end_run();
    endfunction
  endclass


  //===========================================================================
  // env
  //===========================================================================
  class top_env;
    mailbox #(reg_txn)  sys_seq_mb  = new();
    mailbox #(uart_txn) line_seq_mb = new();
    mailbox #(uart_txn) mon_cfg_mb  = new();

    sys_driver        sys_drv;
    sys_monitor       sys_mon;
    uart_line_monitor tx_line_mon;
    uart_line_driver  line_drv;
    tx_req_monitor    tx_mon;       // passive, protocol checks only
    rx_host_monitor   rx_mon;       // passive, protocol checks only
    uart_scoreboard   tx_sb;
    top_model         model;
    top_coverage      cov;

    virtual sys_if    svif;
    process           procs[$];

    function new(virtual sys_if svif, virtual uart_if txv, virtual uart_if rxv,
                 virtual tx_req_if tiv, virtual rx_host_if riv);
      this.svif   = svif;
      sys_drv     = new(svif, sys_seq_mb);
      sys_mon     = new(svif);
      tx_line_mon = new("TX_LINE_MON", txv, mon_cfg_mb);
      line_drv    = new(rxv, line_seq_mb);
      tx_mon      = new(tiv);
      rx_mon      = new(riv);
      tx_sb       = new("TX_LINE_SB");
      model       = new(tx_sb.exp_mb, mon_cfg_mb);
      cov         = new();
      sys_mon.ap.connect(model.acc_mb);
      tx_line_mon.ap.connect(tx_sb.act_mb);
      tx_line_mon.ap.connect(model.rx_exp);      // loopback: frames on tx are what rx receives
      tx_line_mon.ap.connect(cov.txf_mb);
      line_drv.ap.connect(model.rx_exp);         // external mode: frames from the peer
      line_drv.ap.connect(cov.ext_mb);
    endfunction

    task start();
      fork
        begin procs.push_back(process::self()); sys_drv.run();     end
        begin procs.push_back(process::self()); sys_mon.run();     end
        begin procs.push_back(process::self()); tx_line_mon.run(); end
        begin procs.push_back(process::self()); line_drv.run();    end
        begin procs.push_back(process::self()); tx_mon.run();      end
        begin procs.push_back(process::self()); rx_mon.run();      end
        begin procs.push_back(process::self()); tx_sb.run();       end
        begin procs.push_back(process::self()); model.run();       end
        begin procs.push_back(process::self()); cov.run();         end
      join_none
      #0;
    endtask

    function void idle_bus();
      sys_drv.idle_bus();
      line_drv.idle_line();
    endfunction

    function void stop();
      reg_txn  r;
      uart_txn u;
      foreach (procs[i]) procs[i].kill();
      procs.delete();
      idle_bus();
      while (sys_seq_mb.try_get(r)) ;
      while (line_seq_mb.try_get(u)) ;
      while (mon_cfg_mb.try_get(u)) ;
      tx_sb.flush();
      model.flush();
      model.reset();
      model.mute = 0;
      cov.flush();
      rx_mon.reset_cfg();
    endfunction

    function bit quiet();
      return sys_drv.idle() && line_seq_mb.num() == 0 && !line_drv.busy &&
             tx_sb.pending() == 0 && model.acc_mb.num() == 0;
    endfunction

    task wait_drain(output bit ok, input int unsigned max_cycles = 0);
      int unsigned stable = 0, n = 0;
      ok = 1;
      while (stable < 3) begin
        @(svif.mon_cb);
        n++;
        stable = quiet() ? stable + 1 : 0;
        if (max_cycles > 0 && n >= max_cycles) begin ok = 0; return; end
      end
    endtask

    task drain();
      bit ok;
      wait_drain(ok, 10_000_000);       // 80 ms, hang guard only
      if (!ok)
        tb_report::error("ENV", $sformatf(
          "drain timeout: sys idle=%0b, line busy=%0b, tx frames expected=%0d, model backlog=%0d",
          sys_drv.idle(), line_drv.busy, tx_sb.pending(), model.acc_mb.num()));
    endtask

    // wait only for system bus accesses to finish (not line frames) -- for status polling
    //   on the edge of the last read handshake the driver / sys_monitor order is undefined;
    //   one more edge guarantees the monitor has published it to last_rd.
    task wait_sys();
      do @(svif.mon_cb); while (!sys_drv.idle() || model.acc_mb.num() != 0);
      @(svif.mon_cb);
    endtask
  endclass


  //===========================================================================
  // sequences
  //===========================================================================
  virtual class top_seq_base;
    top_env      env;
    string       name;
    int unsigned n_frames = 0;

    function new(top_env env, string name);
      this.env = env; this.name = name;
    endfunction

    task wr(addr_e a, logic [7:0] d);
      reg_txn t = new();
      void'(t.randomize() with { addr == a; write == 1'b1; wdata == d; });
      env.sys_seq_mb.put(t);
    endtask

    task rd(addr_e a);
      reg_txn t = new();
      void'(t.randomize() with { addr == a; write == 1'b0; });
      env.sys_seq_mb.put(t);
    endtask

    // one full loopback: send a frame, read back data and error code
    task loop1(logic [7:0] d);
      wr(ADDR_TRANSMIT, d);
      rd(ADDR_RECEIVE);
      rd(ADDR_STATUS);
      n_frames++;
    endtask

    // external peer sends a frame in (b, db, sb, p) (RX config written by the sequence first)
    task ext1(logic [5:0] c, logic [7:0] d, bit inj_par = 0, bit [1:0] inj_stop = 0);
      uart_txn t = top_model::cfg_txn(c, d);
      t.idle_bits = 2.0;
      t.inj_par   = inj_par;
      t.inj_stop  = inj_stop;
      env.line_seq_mb.put(t);
      rd(ADDR_RECEIVE);
      rd(ADDR_STATUS);
      n_frames++;
    endtask

    static function logic [5:0] mkcfg(baud_e b, logic db, logic sb, parity_e p);
      return {p, sb, db, b};
    endfunction

    pure virtual task body();
  endclass

  // TC_TOP_01: loopback with the reset config (TX and RX reset configs must match), then 115200 8N1
  class seq_sanity extends top_seq_base;
    function new(top_env env); super.new(env, "sanity"); endfunction
    task body();
      rd(ADDR_CONFIG);                                     // 6'h04
      loop1(8'hA5);                                        // 9600 8N1 (reset value)
      wr(ADDR_CONFIG, mkcfg(BAUD_115200, 1'b1, 1'b0, PAR_NONE));
      loop1(8'h55);
    endtask
  endclass

  // TC_TOP_02: 64 configs (48 legal + 16 parity RSVD); 7-bit configs send bit 7 = 1 on purpose
  class seq_cfg_all extends top_seq_base;
    function new(top_env env); super.new(env, "cfg_all"); endfunction
    task body();
      logic [5:0] c;
      for (int i = 0; i < 64; i++) begin
        c = i;
        wr(ADDR_CONFIG, {2'($urandom), c});                // top 2 bits random, must be dropped
        loop1(8'($urandom) | (c[2] ? 8'h00 : 8'h80));
        if (c[1:0] inside {BAUD_57600, BAUD_115200})       // one more frame at fast baud
          loop1(8'($urandom));
      end
    endtask
  endclass

  // TC_TOP_03: 256 data values at 115200 8E1
  class seq_data_256 extends top_seq_base;
    function new(top_env env); super.new(env, "data_256"); endfunction
    task body();
      wr(ADDR_CONFIG, mkcfg(BAUD_115200, 1'b1, 1'b0, PAR_EVEN));
      for (int d = 0; d < 256; d++) loop1(d[7:0]);
    endtask
  endclass

  // TC_TOP_04: consecutive frames -- no idle on the line
  //   write tx0; then each write (blocks until the previous frame is sent) is followed by reading the previous frame; finally read the last one.
  //   RX is always emptied before the next frame arrives, so no overrun (contrast with B1).
  class seq_burst extends top_seq_base;
    function new(top_env env); super.new(env, "burst"); endfunction
    task body();
      int unsigned lens[5] = '{1, 3, 4, 8, 16};
      foreach (lens[k]) begin
        env.drain();                                       // line idle > 2 bits first; each group counted separately
        #(4 * baud_period_ns(BAUD_9600) * 1ns);
        wr(ADDR_CONFIG, {2'($urandom_range(0, 2)), 1'($urandom), 1'($urandom), 2'($urandom_range(2, 3))});
        wr(ADDR_TRANSMIT, 8'($urandom));
        for (int i = 1; i < lens[k]; i++) begin
          wr(ADDR_TRANSMIT, 8'($urandom));
          rd(ADDR_RECEIVE);
          rd(ADDR_STATUS);
        end
        rd(ADDR_RECEIVE);
        rd(ADDR_STATUS);
        n_frames += lens[k];
      end
      env.drain();
      #(4 * baud_period_ns(BAUD_9600) * 1ns);
    endtask
  endclass

  // TC_TOP_05: config changes between frames take effect (baud / parity / width / stop)
  class seq_cfg_switch extends top_seq_base;
    function new(top_env env); super.new(env, "cfg_switch"); endfunction
    task body();
      logic [5:0] seq_c[6] = '{
        mkcfg(BAUD_19200,  1'b1, 1'b0, PAR_NONE),
        mkcfg(BAUD_115200, 1'b0, 1'b1, PAR_ODD),
        mkcfg(BAUD_57600,  1'b1, 1'b1, PAR_EVEN),
        mkcfg(BAUD_115200, 1'b1, 1'b0, PAR_EVEN),
        mkcfg(BAUD_19200,  1'b0, 1'b0, PAR_ODD),
        mkcfg(BAUD_115200, 1'b1, 1'b0, PAR_NONE)};
      foreach (seq_c[i]) begin
        wr(ADDR_CONFIG, seq_c[i]);
        loop1(8'($urandom));
        rd(ADDR_CONFIG);
      end
    endtask
  endclass

  // external peer error injection; error code reaches status[2:1] (system part of CR_ERR_CFG)
  class seq_ext_errors extends top_seq_base;
    function new(top_env env); super.new(env, "ext_errors"); endfunction
    task body();
      parity_e    ps[3] = '{PAR_NONE, PAR_ODD, PAR_EVEN};
      logic [5:0] c;
      foreach (ps[p])
        for (int sb = 0; sb < 2; sb++) begin
          c = mkcfg(BAUD_115200, 1'b1, sb[0], ps[p]);
          wr(ADDR_CONFIG, c);
          ext1(c, 8'($urandom));                                     // no error
          if (ps[p] != PAR_NONE) ext1(c, 8'($urandom), 1'b1, 2'b00); // parity error
          ext1(c, 8'($urandom), 1'b0, 2'b01);                        // 1st stop error
          if (sb) ext1(c, 8'($urandom), 1'b0, 2'b10);                // 2nd stop error
          if (ps[p] != PAR_NONE) ext1(c, 8'($urandom), 1'b1, 2'b01); // both -> parity (D4)
          env.drain();          // the peer does not wait: finish this group before changing config
        end
      wr(ADDR_CONFIG, mkcfg(BAUD_115200, 1'b1, 1'b0, PAR_NONE));
    endtask
  endclass


  // external peer with skew: the RX unit TB requires |skew| <= 3% to pass (theory limit 4.17%).
  //   repeated here at both ends (+-3%) to check the clock/divisor parameters uart_top gives RX.
  class seq_ext_skew extends top_seq_base;
    function new(top_env env); super.new(env, "ext_skew"); endfunction
    task body();
      real        sk[2] = '{-3.0, 3.0};
      baud_e      bs[2] = '{BAUD_115200, BAUD_9600};
      logic [5:0] c;
      uart_txn    t;
      foreach (bs[b]) begin
        c = mkcfg(bs[b], 1'b1, 1'b1, PAR_EVEN);              // 8E2 = 12 bits
        wr(ADDR_CONFIG, c);
        foreach (sk[k])
          repeat (bs[b] == BAUD_9600 ? 2 : 6) begin
            t = top_model::cfg_txn(c, 8'($urandom));
            t.idle_bits = 2.0;
            t.skew_pct  = sk[k];
            env.line_seq_mb.put(t);
            rd(ADDR_RECEIVE);
            rd(ADDR_STATUS);
            n_frames++;
          end
        env.drain();
      end
      wr(ADDR_CONFIG, mkcfg(BAUD_115200, 1'b1, 1'b0, PAR_NONE));
    endtask
  endclass


  //===========================================================================
  // env / test helpers
  //===========================================================================
  top_env env;

  task automatic run_seq(top_seq_base s);
    int unsigned e0 = tb_report::errors;
    s.body();
    env.drain();
    $display("  %-16s %4d frames   errors %0d", s.name, s.n_frames, tb_report::errors - e0);
  endtask

  class seq_inline extends top_seq_base;
    function new(top_env env, string name = "inline"); super.new(env, name); endfunction
    task body(); endtask
  endclass

  // switch rx input (only while the line is idle, or RX sees half a frame)
  task automatic set_loopback(bit lb);
    env.drain();
    loopback = lb;
    repeat (4) @(posedge clk);
  endtask

  // poll status[0] until TX is idle (software workaround for B6)
  task automatic poll_tx_idle(seq_inline s);
    int unsigned n = 0;
    do begin
      s.rd(ADDR_STATUS);
      env.wait_sys();
      n++;
    end while (env.sys_mon.last_rd.rdata[0] !== 1'b1 && n < 100_000);
  endtask


  //===========================================================================
  // SVA
  //===========================================================================
  wire sys_hs    = sys.system_valid && sys.system_ready;
  wire rd_status = sys_hs && !sys.system_write && sys.system_address == ADDR_STATUS;

  a_rst : assert property (@(posedge clk) !reset_n |=>
                           sys.system_ready && !sys.system_read_valid && txl.line === 1'b1)
    else tb_report::error("SVA", "a_rst: system_ready / read_valid / tx line not at reset values");

  a_single : assert property (@(posedge clk) disable iff (!reset_n) sys_hs |=> !sys.system_ready)
    else tb_report::error("SVA", "a_single: system_ready still high after a handshake");

  a_rdv_hold : assert property (@(posedge clk) disable iff (!reset_n)
                 sys.system_read_valid && !sys.system_read_ready |=>
                 sys.system_read_valid && $stable(sys.system_read_data))
    else tb_report::error("SVA", "a_rdv_hold: read return valid/data not held");

  // status[0] = live tx_ready of uart_tx (D5; top-level wiring must be right too)
  a_status_live : assert property (@(posedge clk) disable iff (!reset_n)
                    rd_status |=> ##1 (sys.system_read_valid && sys.system_read_data[0] == $past(u_dut.tx_ready)))
    else tb_report::error("SVA", "a_status_live: status[0] is not uart_tx's tx_ready");

  a_known : assert property (@(posedge clk) disable iff (!reset_n)
              !$isunknown({sys.system_ready, sys.system_read_valid, txl.line}))
    else tb_report::error("SVA", "a_known: X/Z on a top-level output");

  // COV_TOP_RST
  typedef enum { RST_TX_SENDING, RST_RX_RECEIVING, RST_REG_ACCESS } rst_pt_e;
  covergroup cg_rst with function sample(rst_pt_e p);
    cp : coverpoint p;
  endgroup
  cg_rst cov_rst = new();


  //===========================================================================
  // directed tests
  //===========================================================================
  // TC_TOP_06: reset at three points; the system must recover cleanly
  //   after reset: line high, no rx_valid, config reads 6'h04, default-config loopback works.
  task automatic test_reset_mid(rst_pt_e pt);
    int unsigned e0 = tb_report::errors;
    seq_inline   s = new(env);
    int unsigned n = 0;
    logic [5:0]  c = s.mkcfg(BAUD_115200, 1'b1, 1'b1, PAR_ODD);
    case (pt)
      RST_TX_SENDING : begin
        s.wr(ADDR_CONFIG, c);
        s.wr(ADDR_TRANSMIT, 8'($urandom));
        while (txl.line !== 1'b0) @(posedge clk);
        repeat ($urandom_range(1, 11 * expected_div(BAUD_115200, 1))) @(posedge clk);
      end
      RST_RX_RECEIVING : begin
        set_loopback(1'b0);
        s.wr(ADDR_CONFIG, c);
        env.wait_sys();
        begin
          uart_txn t = top_model::cfg_txn(c, 8'($urandom));
          t.idle_bits = 1.0;
          env.line_seq_mb.put(t);
        end
        while (u_dut.u_rx.state === 3'd0) @(posedge clk);
        repeat ($urandom_range(1, 10 * expected_div(BAUD_115200, 1))) @(posedge clk);
      end
      default : begin   // mid-access: the second transmit write is stuck in controller S_TX_WAIT
        s.wr(ADDR_CONFIG, c);
        s.wr(ADDR_TRANSMIT, 8'($urandom));
        s.wr(ADDR_TRANSMIT, 8'($urandom));
        while (u_dut.u_controller.state !== 3'd3 || u_dut.tx_ready !== 1'b0) begin
          @(posedge clk);
          if (++n > 100_000) begin tb_report::error("TC06", "never reached S_TX_WAIT"); break; end
        end
        repeat ($urandom_range(1, 500)) @(posedge clk);
      end
    endcase
    cov_rst.sample(pt);
    env.stop();
    reset_n = 1'b0;
    repeat (3) @(posedge clk);
    env.idle_bus();
    loopback = 1'b1;
    #1 reset_n = 1'b1;
    env.start();
    // one quiet frame after reset (115200, up to 12 bits): RX must not output data, line stays high
    repeat (14 * expected_div(BAUD_115200, 1)) begin
      @(posedge clk);
      if (u_dut.rx_valid === 1'b1) begin
        tb_report::error("TC06", $sformatf("%s: rx_valid after reset", pt.name()));
        break;
      end
    end
    s.rd(ADDR_CONFIG);                                     // 6'h04
    s.rd(ADDR_STATUS);                                     // err 00
    s.loop1(8'h5A);                                        // default 9600 8N1
    s.wr(ADDR_CONFIG, c);
    s.loop1(8'($urandom));
    env.drain();
    $display("  reset %-17s errors %0d", pt.name(), tb_report::errors - e0);
  endtask

  // TC_TOP_07 / known issue B1: overrun
  //   three transmit writes without reads (each blocks until the previous frame is sent);
  //   all three reach RX, only the last remains, and status shows no overrun.
  task automatic test_b1_overrun();
    int unsigned e0 = tb_report::errors;
    seq_inline   s = new(env);
    uart_txn     lost[$], t;
    s.wr(ADDR_CONFIG, s.mkcfg(BAUD_115200, 1'b1, 1'b0, PAR_NONE));
    s.wr(ADDR_TRANSMIT, 8'h11);
    s.wr(ADDR_TRANSMIT, 8'h22);
    s.wr(ADDR_TRANSMIT, 8'h33);
    env.drain();                                           // all three frames sent (decoded by tx line monitor)
    repeat (100) @(posedge clk);
    while (env.model.rx_exp.num() > 1) begin               // first two frames lost per B1
      void'(env.model.rx_exp.try_get(t));
      lost.push_back(t);
    end
    if (lost.size() != 2)
      tb_report::error("B1", $sformatf("expected 3 frames on the line, model saw %0d", lost.size() + 1));
    else
      $display("  KNOWN_ISSUE: B1 -- frames %h, %h overwritten by %h before being read, no error code",
               lost[0].data, lost[1].data, 8'h33);
    s.rd(ADDR_RECEIVE);                                    // 33 (checked by model)
    s.rd(ADDR_STATUS);                                     // err 00: no overrun indication
    env.drain();
    repeat (100) @(posedge clk);
    if (u_dut.rx_valid !== 1'b0)
      tb_report::error("B1", "rx_valid still high after reading the surviving frame");
    $display("  %-16s errors %0d", "b1_overrun", tb_report::errors - e0);
  endtask

  // TC_TOP_08 / known issue B6: config write right after a transmit write
  //   TX latched 8N1 on the transmit write, but before the start bit goes out RX accepts 8E1.
  //   Measured in docs/spec_notes.md: 03 -> 03 + err 01 (false parity error); 01 -> 01 + err 00.
  //   Control: poll status[0] for TX idle before changing config; must be correct with err 00 (normal compare).
  task automatic test_b6();
    int unsigned e0 = tb_report::errors;
    seq_inline   s = new(env);
    logic [7:0]  ds[2]   = '{8'h03, 8'h01};
    logic [1:0]  docd[2] = '{2'b01, 2'b00};       // measured err from spec_notes.md
    logic [7:0]  rdat;
    logic [1:0]  rerr;
    foreach (ds[i]) begin
      s.wr(ADDR_CONFIG, 8'h07);                   // 115200 8N1
      env.drain();
      env.model.mute = 1;
      s.wr(ADDR_TRANSMIT, ds[i]);
      s.wr(ADDR_CONFIG, 8'h27);                   // immediately: 115200 8E1
      s.rd(ADDR_RECEIVE);
      env.wait_sys();
      rdat = env.sys_mon.last_rd.rdata;
      s.rd(ADDR_STATUS);
      env.wait_sys();
      rerr = env.sys_mon.last_rd.rdata[2:1];
      env.drain();
      env.model.st_err = rerr;                    // sync model with the DUT's actual status, then resume compare
      env.model.mute   = 0;
      if (rdat !== ds[i])
        tb_report::error("B6", $sformatf("data %h received as %h", ds[i], rdat));
      else if (rerr !== docd[i])
        tb_report::warning("B6", $sformatf("data %h: err = %b, spec_notes.md recorded %b", ds[i], rerr, docd[i]));
      $display("  KNOWN_ISSUE: B6 -- TX sent %h as 8N1, RX already 8E1: received %h err %b%s",
               ds[i], rdat, rerr, (rerr == 2'b00) ? " (mismatch invisible)" : " (false parity error)");
    end
    // control group: poll status[0] before changing config
    foreach (ds[i]) begin
      s.wr(ADDR_CONFIG, 8'h07);
      s.wr(ADDR_TRANSMIT, ds[i]);
      poll_tx_idle(s);
      s.wr(ADDR_CONFIG, 8'h27);
      s.rd(ADDR_RECEIVE);                         // model: compared against 8N1 expected
      s.rd(ADDR_STATUS);
      env.drain();
    end
    $display("  %-16s errors %0d", "b6_workaround", tb_report::errors - e0);
  endtask


  //===========================================================================
  // main flow
  //===========================================================================
  initial begin
    seq_sanity     s_san;
    seq_cfg_all    s_cfg;
    seq_data_256   s_dat;
    seq_burst      s_btb;
    seq_cfg_switch s_sw;
    seq_ext_errors s_err;
    seq_ext_skew   s_skw;

    if ($test$plusargs("verbose")) tb_report::verbose = 1;
    tb_report::tb_name    = "tb_uart_top";
    tb_report::max_errors = 500;
    $display("=== tb_uart_top start ===");

    env = new(sys, txl, rxl, txi, rxi);
    reset_n = 1'b0;
    repeat (5) @(posedge clk);
    #1 reset_n = 1'b1;
    env.start();

    $display("--- loopback ---");
    s_san = new(env);  run_seq(s_san);               // TC_TOP_01
    s_cfg = new(env);  run_seq(s_cfg);               // TC_TOP_02
    s_dat = new(env);  run_seq(s_dat);               // TC_TOP_03
    s_btb = new(env);  run_seq(s_btb);               // TC_TOP_04
    s_sw  = new(env);  run_seq(s_sw);                // TC_TOP_05

    $display("--- external peer ---");
    set_loopback(1'b0);
    s_err = new(env);  run_seq(s_err);
    s_skw = new(env);  run_seq(s_skw);
    set_loopback(1'b1);

    $display("--- known issues ---");
    test_b1_overrun();                               // TC_TOP_07
    test_b6();                                       // TC_TOP_08

    $display("--- TC_TOP_06: reset mid-operation ---");
    test_reset_mid(RST_TX_SENDING);
    test_reset_mid(RST_RX_RECEIVING);
    test_reset_mid(RST_REG_ACCESS);

    $display("--- summary ---");
    env.cov.end_run();
    env.tx_sb.report();
    if (env.model.rx_exp.num() != 0)
      tb_report::error("TOP_MODEL", $sformatf("%0d frame(s) reached RX but were never read", env.model.rx_exp.num()));
    $display("  [TOP_MODEL] reads checked = %0d (receive %0d), bad = %0d",
             env.model.n_checked, env.model.n_rx, env.model.n_bad);
    $display("  [TX_LINE_MON] frames = %0d, [LINE_DRV] frames = %0d", env.tx_line_mon.n_frames, env.line_drv.n_frames);
    $display("  [internal] tx requests = %0d, rx reads = %0d, rx config handshakes = %0d",
             env.tx_mon.n_accepted, env.rx_mon.n_read, env.rx_mon.n_cfg);
    $display("--- coverage ---");
    $display("  COV_TOP_CFG (48)  : %5.1f %%", env.cov.cg_cfg.x_full.get_coverage());
    $display("  parity RSVD hit   : %5.1f %%", env.cov.cg_cfg.cp_par.get_coverage());
    $display("  COV_TOP_DATA (256): %5.1f %%", env.cov.cg_data.cp_data.get_coverage());
    $display("  COV_TOP_BTB       : %5.1f %%", env.cov.cg_btb.cp_run.get_coverage());
    $display("  CR_ERR x parity   : %5.1f %%", env.cov.cg_err.x_par.get_coverage());
    $display("  CR_ERR x stop     : %5.1f %%", env.cov.cg_err.x_sb.get_coverage());
    $display("  COV_TOP_RST       : %5.1f %%", cov_rst.cp.get_coverage());

    $display("=== tb_uart_top done, errors = %0d ===", tb_report::errors);
    $finish;
  end

  initial begin
    #2s;
    tb_report::error("WATCHDOG", "TIMEOUT");
    $display("=== tb_uart_top done, errors = %0d (TIMEOUT) ===", tb_report::errors);
    $finish;
  end

  initial begin
    if ($test$plusargs("vcd")) begin
      $dumpfile("tb_uart_top.vcd");
      $dumpvars(1, tb_uart_top);
    end
  end

endmodule
