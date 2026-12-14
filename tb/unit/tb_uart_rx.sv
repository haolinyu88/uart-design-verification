`timescale 1ns/1ps
//=============================================================================
// tb_uart_rx.sv -- uart_rx unit TB (layered classes, no UVM)
//
// Spec requirements (p14 "UART Receiver Simulation"):
//   - task: send UART frames on the rx line  -> uart_line_driver   (tb/common)
//   - task: send config updates              -> rx_cfg_driver      (tb/common)
//   - task: read data via the Controller Read Interface with rx_ready, always listening
//                                        -> rx_reader + rx_host_monitor (tb/common)
//   - config sweep / error injection / output check -> the sequences and test steps below
//
// Structure:
//
//   sequence --line_seq_mb--> uart_line_driver ==uart_if(rx)==> [uart_rx]
//            --cfg_seq_mb---> rx_cfg_driver   ==rx_host_if===>     |
//                             rx_reader (rx_ready policy) ======>     |
//                                                                  |
//   uart_line_driver.ap (ideal decode of the bits sent = expected)   |
//        +--> scoreboard.exp_mb, coverage                          |
//   rx_host_monitor.ap (data/err at the read handshake = actual) <---+
//        +--> scoreboard.act_mb, coverage
//
//   The scoreboard compares data + err only (cmp_cfg = 0): the read interface has no frame config.
//   In 7-bit mode actual bit 7 must be exactly 0 (uart_txn::compare_payload).
//
// The line driver ignores the DUT clock: bits are sent in absolute time with a random
// sub-cycle offset per frame, like a real asynchronous device (see uart_line_driver.svh).
//
// Testplan mapping (docs/testplan.md):
//   TC_RX_01  reset values (config_ready=1, rx_valid=0); synchronizer by code review -> test_reset_values
//   TC_RX_02/03  basic reception + 48 configs                              -> seq_cfg_sweep
//   TC_RX_04  7-bit output right-aligned, bit 7 = 0                        -> seq_7bit
//   TC_RX_05  parity error -> 01                                           -> seq_errors
//   TC_RX_06  stop error -> 10; with 2 stop bits either one is reported    -> seq_errors
//   TC_RX_07  both errors: parity wins (D4)                                -> seq_errors
//   TC_RX_08  false start (glitch) N = 1/4/7 ticks rejected; N = 8 characterized -> test_glitch
//   TC_RX_09  rx_valid drops on handshake; S_DONE on the read-handshake cycle loses no frame -> test_done_vs_read + SVA
//   TC_RX_10  config change while idle takes effect                        -> set_cfg in each sequence
//   TC_RX_11  config change mid-frame: blocked until frame end, frame uses old config -> test_cfg_mid_frame
//   (extra)   config handshake on the start-detect cycle: accepted -> frame uses new config -> test_cfg_race
//   TC_RX_12  skew tolerance sweep (characterize + |skew| <= 3% must pass) -> test_skew_sweep
//   TC_RX_13  back-to-back                                                 -> seq_b2b
//   TC_RX_14  reset mid-frame (6 states)                                   -> test_reset_in_state
//   B1        overrun overwrites old data (known issue, KNOWN_ISSUE)       -> test_overrun
//
// Usage: vsim ... +verbose (print every txn) / +vcd (dump top-level VCD)
//=============================================================================
`include "uart_defs.vh"

module tb_uart_rx;

  import uart_tb_pkg::*;
  import uart_tb_env_pkg::*;
  import line_agent_pkg::*;
  import rx_agent_pkg::*;

  localparam real CLK_PERIOD = 8.0;   // 125 MHz

  logic clk = 1'b0;
  logic reset_n = 1'b0;

  always #(CLK_PERIOD/2.0) clk = ~clk;

  //---------------------------------------------------------------------------
  // interfaces + DUT
  //---------------------------------------------------------------------------
  uart_if    line_if (.clk(clk), .reset_n(reset_n));
  rx_host_if host_if (.clk(clk), .reset_n(reset_n));

  uart_rx u_dut (
    .clk              (clk),
    .reset_n          (reset_n),
    .config_ready     (host_if.config_ready),
    .config_valid     (host_if.config_valid),
    .config_baud_rate (host_if.config_baud_rate),
    .config_data_bits (host_if.config_data_bits),
    .config_stop_bits (host_if.config_stop_bits),
    .config_parity    (host_if.config_parity),
    .rx_ready         (host_if.rx_ready),
    .rx_valid         (host_if.rx_valid),
    .rx_data          (host_if.rx_data),
    .rx_error         (host_if.rx_error),
    .rx               (line_if.line)
  );

  // rx must be 1 (idle) from time 0, or the DUT sees a false start at reset release
  initial begin
    line_if.line_o           = 1'b1;
    host_if.config_valid_o     = 1'b0;
    host_if.config_baud_rate_o = 2'b00;
    host_if.config_data_bits_o = 1'b1;
    host_if.config_stop_bits_o = 1'b0;
    host_if.config_parity_o    = 2'b00;
    host_if.rx_ready_o         = 1'b0;
  end


  //===========================================================================
  // coverage collector: subscribes to expected (line driver) and actual (host monitor)
  //===========================================================================
  class rx_coverage;
    mailbox #(uart_txn) exp_mb = new();
    mailbox #(uart_txn) act_mb = new();
    uart_txn e, a;

    // COV_RX_CFG / CR_CFG_FULL: 48 bins + RSVD column
    covergroup cg_cfg;
      cp_baud : coverpoint e.baud;
      cp_db   : coverpoint e.data_bits;
      cp_sb   : coverpoint e.stop_bits;
      cp_par  : coverpoint e.parity {
        bins none = {PAR_NONE}; bins odd = {PAR_ODD}; bins even = {PAR_EVEN};
        bins rsvd = {PAR_RSVD};
      }
      x_full  : cross cp_baud, cp_db, cp_sb, cp_par {
        ignore_bins no_rsvd = binsof(cp_par.rsvd);
      }
    endgroup

    // COV_RX_DATA + CR_DATA_CFG (7-bit mode x sent data bit 7 = 1)
    covergroup cg_data;
      cp_data : coverpoint e.data {
        bins zero = {8'h00}; bins ones = {8'hFF}; bins h55 = {8'h55}; bins haa = {8'hAA};
        bins walk1[] = {8'h01, 8'h02, 8'h04, 8'h08, 8'h10, 8'h20, 8'h40, 8'h80};
        bins walk0[] = {8'hFE, 8'hFD, 8'hFB, 8'hF7, 8'hEF, 8'hDF, 8'hBF, 8'h7F};
      }
      cp_db   : coverpoint e.data_bits;
      cp_b7   : coverpoint e.data[7];
      x_db_b7 : cross cp_db, cp_b7;
    endgroup

    // injection / skew / frame gap
    covergroup cg_stim;
      cp_both : coverpoint (e.inj_par && parity_enabled(e.parity) && e.inj_stop != 0) {
        bins both = {1};                                      // COV_RX_ERR_BOTH
      }
      // real cannot be a coverpoint; convert to integer units of 0.01
      cp_skew : coverpoint int'(e.skew_pct * 100.0) {         // COV_RX_SKEW
        bins zero = {0};
        bins pos_small = {[1:100]};    bins neg_small = {[-100:-1]};
        bins pos_mid   = {[101:300]};  bins neg_mid   = {[-300:-101]};
        bins pos_big   = {[301:500]};  bins neg_big   = {[-500:-301]};
      }
      cp_idle : coverpoint int'(e.idle_bits * 100.0) {        // COV_RX_BTB
        bins b2b = {0}; bins lt1 = {[1:99]};
        bins short_gap = {[100:1000]}; bins long_gap = {[1001:100000]};
      }
    endgroup

    // COV_RX_ERR + CR_ERR_CFG: error code read x config at the time
    covergroup cg_err;
      cp_err : coverpoint a.err {
        bins none = {ERR_NONE}; bins parity = {ERR_PARITY}; bins stop = {ERR_STOP};
        illegal_bins rsvd = {ERR_RSVD};
      }
      cp_par : coverpoint a.parity {
        bins none = {PAR_NONE}; bins odd = {PAR_ODD}; bins even = {PAR_EVEN};
        ignore_bins rsvd = {PAR_RSVD};
      }
      cp_sb  : coverpoint a.stop_bits;
      x_err_par : cross cp_err, cp_par {
        illegal_bins par_err_no_parity = binsof(cp_err.parity) && binsof(cp_par.none);
      }
      x_err_sb  : cross cp_err, cp_sb;
    endgroup

    function new();
      cg_cfg = new(); cg_data = new(); cg_stim = new(); cg_err = new();
    endfunction

    task run();
      fork
        forever begin exp_mb.get(e); cg_cfg.sample(); cg_data.sample(); cg_stim.sample(); end
        forever begin act_mb.get(a); cg_err.sample(); end
      join
    endtask

    function void flush();
      uart_txn x;
      while (exp_mb.try_get(x)) ;
      while (act_mb.try_get(x)) ;
    endfunction
  endclass


  //===========================================================================
  // env
  //===========================================================================
  class rx_env;
    mailbox #(uart_txn) line_seq_mb = new();
    mailbox #(uart_txn) cfg_seq_mb  = new();

    uart_line_driver line_drv;
    rx_cfg_driver    cfg_drv;
    rx_reader        reader;
    rx_host_monitor  host_mon;
    uart_scoreboard  sb;
    rx_coverage      cov;

    virtual rx_host_if hvif;
    process            procs[$];

    // config the TB sent to RX (frames are formatted with it).
    // host_mon.cur_cfg is not used: the monitor updates it on the handshake cycle and the
    // cfg driver finishes on the same cycle; process order is undefined, so it may be stale.
    uart_txn           rx_cfg;

    function new(virtual uart_if lvif, virtual rx_host_if hvif);
      this.hvif = hvif;
      line_drv = new(lvif, line_seq_mb);
      cfg_drv  = new(hvif, cfg_seq_mb);
      reader   = new(hvif);
      host_mon = new(hvif);
      sb       = new("RX_SB");
      sb.cmp_cfg = 0;
      cov      = new();
      line_drv.ap.connect(sb.exp_mb);
      line_drv.ap.connect(cov.exp_mb);
      host_mon.ap.connect(sb.act_mb);
      host_mon.ap.connect(cov.act_mb);
      reset_rx_cfg();
    endfunction

    // RX reset config (D7: 9600 / 8 bits / none / 1 stop)
    function void reset_rx_cfg();
      rx_cfg = new();
      rx_cfg.set_cfg(BAUD_9600, 1'b1, 1'b0, PAR_NONE, 8'h00);
      host_mon.reset_cfg();
    endfunction

    // send config and wait for the handshake
    task configure(baud_e b, logic db, logic sb, parity_e p);
      uart_txn t = new();
      t.set_cfg(b, db, sb, p, 8'h00);
      rx_cfg = t.copy();
      cfg_seq_mb.put(t);
      do @(hvif.mon_cb); while (cfg_seq_mb.num() != 0 || cfg_drv.busy);
    endtask

    task start();
      fork
        begin procs.push_back(process::self()); line_drv.run(); end
        begin procs.push_back(process::self()); cfg_drv.run();  end
        begin procs.push_back(process::self()); reader.run();   end
        begin procs.push_back(process::self()); host_mon.run(); end
        begin procs.push_back(process::self()); sb.run();       end
        begin procs.push_back(process::self()); cov.run();      end
      join_none
      #0;
    endtask

    function void stop();
      uart_txn t;
      foreach (procs[i]) procs[i].kill();
      procs.delete();
      line_drv.idle_line();
      cfg_drv.idle_bus();
      while (line_seq_mb.try_get(t)) ;
      while (cfg_seq_mb.try_get(t)) ;
      sb.flush();
      cov.flush();
    endfunction

    // wait until: line frames sent, configs done, all expected read back and compared.
    // with max_cycles > 0, return 0 on timeout (for tests with the read interface off).
    task wait_drain(output bit ok, input int unsigned max_cycles = 0);
      int unsigned stable = 0, n = 0;
      ok = 1;
      while (stable < 3) begin
        @(hvif.mon_cb);
        n++;
        if (line_seq_mb.num() == 0 && !line_drv.busy && cfg_seq_mb.num() == 0 &&
            !cfg_drv.busy && sb.pending() == 0)
          stable++;
        else
          stable = 0;
        if (max_cycles > 0 && n >= max_cycles) begin ok = 0; return; end
      end
    endtask

    task drain();
      bit ok;
      wait_drain(ok, 50_000_000);       // 400 ms, hang guard only
      if (!ok) tb_report::error("ENV", $sformatf("drain timeout, %0d expected frame(s) never read",
                                                 sb.pending()));
    endtask
  endclass


  //===========================================================================
  // sequences: control config and line frames together (like a UVM virtual sequence)
  //===========================================================================
  virtual class rx_seq_base;
    rx_env       env;
    string       name;
    int unsigned n_items = 0;

    function new(rx_env env, string name);
      this.env = env; this.name = name;
    endfunction

    pure virtual task body();

    // change RX config: first wait for all earlier frames to be received and read (else queued frames use the wrong config)
    task set_cfg(baud_e b, logic db, logic sb, parity_e p);
      env.drain();
      env.configure(b, db, sb, p);
    endtask

    // send one frame formatted with the current RX config
    task send(logic [7:0] d, real idle = 2.0, real skew = 0.0,
              bit inj_par = 0, bit [1:0] inj_stop = 2'b00);
      uart_txn t = env.rx_cfg.copy();
      t.data = d; t.idle_bits = idle; t.skew_pct = skew;
      t.inj_par = inj_par; t.inj_stop = inj_stop;
      env.line_seq_mb.put(t);
      n_items++;
    endtask
  endclass

  // smoke: 9600 8N1 0x55
  class seq_sanity extends rx_seq_base;
    function new(rx_env env); super.new(env, "sanity"); endfunction
    task body();
      set_cfg(BAUD_9600, 1'b1, 1'b0, PAR_NONE);
      send(8'h55);
    endtask
  endclass

  // TC_RX_02/03/10: 48 configs, frames after each change (1 frame for slow baud, 3 for fast)
  class seq_cfg_sweep extends rx_seq_base;
    function new(rx_env env); super.new(env, "cfg_sweep"); endfunction
    task body();
      parity_e pars[3] = '{PAR_NONE, PAR_ODD, PAR_EVEN};
      for (int b = 0; b < 4; b++)
        for (int db = 0; db < 2; db++)
          for (int sb = 0; sb < 2; sb++)
            foreach (pars[p]) begin
              set_cfg(baud_e'(b), db[0], sb[0], pars[p]);
              repeat ((b >= 2) ? 3 : 1) send(8'($urandom), $urandom_range(1, 4));
            end
    endtask
  endclass

  // COV_RX_DATA: special values + walking-1/0, three frame formats
  class seq_data_walk extends rx_seq_base;
    function new(rx_env env); super.new(env, "data_walk"); endfunction
    task body();
      logic [7:0] vals[$] = '{8'h00, 8'hFF, 8'h55, 8'hAA};
      for (int i = 0; i < 8; i++) begin
        vals.push_back(8'h01 << i);
        vals.push_back(~(8'h01 << i));
      end
      set_cfg(BAUD_115200, 1'b1, 1'b0, PAR_NONE); foreach (vals[i]) send(vals[i], 1.0);
      set_cfg(BAUD_115200, 1'b1, 1'b1, PAR_EVEN); foreach (vals[i]) send(vals[i], 1.0);
      set_cfg(BAUD_57600,  1'b0, 1'b0, PAR_ODD);  foreach (vals[i]) send(vals[i], 1.0);
    endtask
  endclass

  // TC_RX_04: 7-bit mode -- output {1'b0, data[6:0]}; sending 0xFF must give 0x7F
  //   (a misaligned shift gives 0xFE or leaks a bit from the previous frame)
  class seq_7bit extends rx_seq_base;
    function new(rx_env env); super.new(env, "7bit_align"); endfunction
    task body();
      parity_e pars[3] = '{PAR_NONE, PAR_ODD, PAR_EVEN};
      logic [7:0] vals[6] = '{8'hFF, 8'h7F, 8'h80, 8'h01, 8'h40, 8'hD5};
      foreach (pars[p])
        for (int sb = 0; sb < 2; sb++) begin
          set_cfg(BAUD_115200, 1'b0, sb[0], pars[p]);
          foreach (vals[v]) send(vals[v], 1.0);
        end
    endtask
  endclass

  // TC_RX_05/06/07: error injection. Expected codes come from the reference model decoding the bits sent.
  class seq_errors extends rx_seq_base;
    function new(rx_env env); super.new(env, "error_inject"); endfunction
    task body();
      parity_e pars[2] = '{PAR_ODD, PAR_EVEN};
      parity_e sp[3]   = '{PAR_NONE, PAR_ODD, PAR_EVEN};
      // TC_RX_05: parity error, both polarities x 7/8 bits
      foreach (pars[p])
        for (int db = 0; db < 2; db++) begin
          set_cfg(BAUD_115200, db[0], 1'b0, pars[p]);
          repeat (4) send(8'($urandom), 2.0, 0.0, 1'b1, 2'b00);
          send(8'($urandom));                                     // must receive normally after an error frame
        end
      // TC_RX_06: stop error -- 1 stop; 2 stop with 1st / 2nd / both wrong
      //   all three parity modes: CR_ERR_CFG needs stop error x {none, odd, even}
      foreach (sp[p]) begin
        set_cfg(BAUD_115200, 1'b1, 1'b0, sp[p]);
        repeat (3) send(8'($urandom), 2.0, 0.0, 1'b0, 2'b01);
        send(8'($urandom));
        set_cfg(BAUD_115200, 1'b1, 1'b1, sp[p]);
        repeat (2) send(8'($urandom), 2.0, 0.0, 1'b0, 2'b01);
        repeat (2) send(8'($urandom), 2.0, 0.0, 1'b0, 2'b10);
        repeat (2) send(8'($urandom), 2.0, 0.0, 1'b0, 2'b11);
        send(8'($urandom));
      end
      // TC_RX_07: parity + stop error together -> 01 (D4)
      foreach (pars[p]) begin
        set_cfg(BAUD_57600, 1'b1, 1'b1, pars[p]);
        repeat (3) send(8'($urandom), 2.0, 0.0, 1'b1, 2'b01);
        repeat (3) send(8'($urandom), 2.0, 0.0, 1'b1, 2'b10);
        send(8'($urandom));
      end
    endtask
  endclass

  // other half of TC_RX_08 / D3: parity = RSVD received as NONE (no parity bit expected)
  class seq_rsvd extends rx_seq_base;
    function new(rx_env env); super.new(env, "parity_rsvd"); endfunction
    task body();
      for (int db = 0; db < 2; db++)
        for (int sb = 0; sb < 2; sb++) begin
          set_cfg(BAUD_115200, db[0], sb[0], PAR_RSVD);
          repeat (3) send(8'($urandom), 1.0);
        end
    endtask
  endclass

  // TC_RX_13: back-to-back (next start right after the stop), three formats,
  //   read interface ALWAYS and RANDOM
  class seq_b2b extends rx_seq_base;
    function new(rx_env env); super.new(env, "back_to_back"); endfunction
    task body();
      set_cfg(BAUD_115200, 1'b1, 1'b0, PAR_NONE);
      send(8'($urandom), 2.0); repeat (11) send(8'($urandom), 0.0);
      set_cfg(BAUD_57600, 1'b0, 1'b1, PAR_EVEN);
      send(8'($urandom), 2.0); repeat (11) send(8'($urandom), 0.0);
      env.drain();
      env.reader.set_mode(RD_RANDOM);
      set_cfg(BAUD_115200, 1'b1, 1'b0, PAR_ODD);
      send(8'($urandom), 2.0); repeat (11) send(8'($urandom), 0.0);
      env.drain();
      env.reader.set_mode(RD_ALWAYS);
    endtask
  endclass

  // constrained random: new config every 8 frames; gaps < 1 bit / short / long; random read back pressure
  class seq_random extends rx_seq_base;
    int unsigned n;
    function new(rx_env env, int unsigned n); super.new(env, "random"); this.n = n; endfunction
    task body();
      uart_txn c;
      env.reader.set_mode(RD_RANDOM);
      for (int i = 0; i < n; i++) begin
        if (i % 8 == 0) begin
          c = new();
          if (!c.randomize()) tb_report::error("SEQ", "randomize failed");
          set_cfg(c.baud, c.data_bits, c.stop_bits, c.parity);
        end
        case ($urandom_range(0, 3))
          0       : send(8'($urandom), $urandom_range(1, 99) / 100.0);   // < 1 bit
          1, 2    : send(8'($urandom), $urandom_range(1, 10));
          default : send(8'($urandom), $urandom_range(11, 40));
        endcase
      end
      env.drain();
      env.reader.set_mode(RD_ALWAYS);
    endtask
  endclass


  //===========================================================================
  // module-level checks
  //===========================================================================
  // after reset: rx_valid = 0, config_ready = 1
  a_rst_valid : assert property (@(posedge clk) !reset_n |=> !host_if.rx_valid)
    else tb_report::error("SVA", "rx_valid high after reset");
  a_rst_cfgrdy : assert property (@(posedge clk) !reset_n |=> host_if.config_ready)
    else tb_report::error("SVA", "config_ready low after reset");
  // FT_RX_13: rx_valid drops only after a read handshake (held before it)
  a_valid_hold : assert property (@(posedge clk) disable iff (!reset_n)
                                  host_if.rx_valid && !host_if.rx_ready |=> host_if.rx_valid)
    else tb_report::error("SVA", "rx_valid dropped without read handshake");
  a_known : assert property (@(posedge clk) disable iff (!reset_n)
                             !$isunknown({host_if.rx_valid, host_if.config_ready}))
    else tb_report::error("SVA", "rx_valid / config_ready is X");

  // count config_ready falling edges (false-start test checks RX entered START)
  int unsigned n_cr_fall = 0;
  logic        cr_q = 1'b1;
  always @(posedge clk) begin
    if (reset_n && cr_q === 1'b1 && host_if.config_ready === 1'b0) n_cr_fall++;
    cr_q = reset_n ? host_if.config_ready : 1'b1;
  end

  // COV_RX_RST / COV_RX_FALSESTART (sampled in the tests)
  covergroup cg_rst with function sample(logic [2:0] st);
    cp_state : coverpoint st {
      bins idle = {3'd0}; bins start = {3'd1}; bins data = {3'd2};
      bins parity = {3'd3}; bins stop = {3'd4}; bins done = {3'd5};
    }
  endgroup
  covergroup cg_falsestart with function sample(int unsigned n);
    cp_n : coverpoint n { bins one = {1}; bins mid = {[2:7]}; bins edge8 = {8}; }
  endgroup
  cg_rst        cov_rst = new();
  cg_falsestart cov_fs  = new();

  rx_env env;


  //===========================================================================
  // test steps
  //===========================================================================
  task automatic do_reset(int unsigned cycles = 5);
    @(posedge clk); #1;
    reset_n = 1'b0;
    repeat (cycles) @(posedge clk);
    #1;
    reset_n = 1'b1;
  endtask

  task automatic run_seq(rx_seq_base s);
    int unsigned e0 = tb_report::errors;
    s.body();
    env.drain();
    $display("  %-16s %4d frames   errors %0d", s.name, s.n_items, tb_report::errors - e0);
  endtask

  // send one frame in the current RX config (for test steps)
  task automatic send_now(logic [7:0] d, real idle = 2.0);
    uart_txn t = env.rx_cfg.copy();
    t.data = d; t.idle_bits = idle;
    env.line_seq_mb.put(t);
  endtask

  task automatic cfg_now(baud_e b, logic db, logic sb, parity_e p);
    env.configure(b, db, sb, p);
  endtask

  function automatic real bit_ns(baud_e b);
    return baud_period_ns(b);
  endfunction

  // TC_RX_01: reset values
  task automatic test_reset_values();
    do_reset();
    repeat (3) @(posedge clk);
    #1;
    if (host_if.config_ready !== 1'b1) tb_report::error("TC01", "config_ready != 1 after reset");
    if (host_if.rx_valid !== 1'b0)     tb_report::error("TC01", "rx_valid != 0 after reset");
    $display("  %-16s config_ready=%b rx_valid=%b", "reset_values",
             host_if.config_ready, host_if.rx_valid);
  endtask

  // TC_RX_08: false start bit
  //   low pulse of N = 1/4/7 16x ticks (all under half a bit): RX must enter START
  //   (config_ready drops), see 1 at mid-bit and give up, no rx_valid, config_ready back.
  //   N = 8 is at the sample point and indeterminate; behavior is only recorded (monitor muted).
  //   Then a normal frame checks no state is left over.
  task automatic test_glitch();
    int unsigned ns[4] = '{1, 4, 7, 8};
    baud_e       bs[2] = '{BAUD_115200, BAUD_9600};
    uart_txn     t;
    int unsigned e0 = tb_report::errors;
    int unsigned cr0, rd0;
    bit          ok;
    foreach (bs[b]) begin
      cfg_now(bs[b], 1'b1, 1'b0, PAR_NONE);
      foreach (ns[i]) begin
        cr0 = n_cr_fall; rd0 = env.host_mon.n_read;
        if (ns[i] == 8) env.host_mon.mute = 1;
        t = env.rx_cfg.copy(); t.glitch_ticks = ns[i]; t.idle_bits = 2.0;
        env.line_seq_mb.put(t);
        env.wait_drain(ok, 50_000_000);
        #(12 * bit_ns(bs[b]));                     // wait one full frame to see if data appears
        cov_fs.sample(ns[i]);
        if (ns[i] < 8) begin
          if (env.host_mon.n_read != rd0)
            tb_report::error("TC08", $sformatf("%s glitch %0d ticks produced rx_valid",
                                               bs[b].name(), ns[i]));
          if (n_cr_fall == cr0)
            tb_report::error("TC08", $sformatf("%s glitch %0d ticks: RX never left IDLE (config_ready stayed 1)",
                                               bs[b].name(), ns[i]));
          if (host_if.config_ready !== 1'b1)
            tb_report::error("TC08", $sformatf("%s glitch %0d ticks: config_ready not restored",
                                               bs[b].name(), ns[i]));
        end
        else begin
          $display("  glitch 8 ticks @ %-11s (characterize): %0d frame(s) read%s",
                   bs[b].name(), env.host_mon.n_read - rd0,
                   (env.host_mon.n_read != rd0) ?
                     $sformatf(", data=%h err=%s", env.host_mon.last_read.data,
                               env.host_mon.last_read.err.name()) : "");
          env.host_mon.mute = 0;
        end
      end
      send_now(8'h5A);                             // normal frame after the glitch
      env.drain();
    end
    $display("  %-16s errors %0d", "glitch", tb_report::errors - e0);
  endtask

  // TC_RX_11: config change mid-frame
  //   send 57600/7O1 at bit 3 of an 8E2 frame: config_ready must block it until near frame end
  //   (handshake at the earliest during the last stop bit -- RX finishes at its midpoint);
  //   this frame uses the old config (scoreboard), the next frame the new one.
  task automatic test_cfg_mid_frame();
    int unsigned e0 = tb_report::errors;
    real         bp;
    time         t_req, t_hs, t_start;
    uart_txn     t;
    cfg_now(BAUD_115200, 1'b1, 1'b1, PAR_EVEN);
    bp = bit_ns(BAUD_115200);
    t_start = env.line_drv.t_last_start;
    send_now(8'hC6);
    while (env.line_drv.t_last_start == t_start) @(posedge clk);    // wait for this frame's start
    t_start = env.line_drv.t_last_start;
    #(3 * bp);
    t_req = $time;
    env.configure(BAUD_57600, 1'b0, 1'b0, PAR_ODD);
    t_hs = env.cfg_drv.t_last_handshake;
    if (t_hs < t_start + 11 * bp)          // 12-bit frame: earliest during bit 12 (last stop)
      tb_report::error("TC11", $sformatf("config accepted %0.1f bits into the frame -- not blocked",
                                         (t_hs - t_start) / bp));
    env.drain();
    send_now(8'h3B);                       // frame in the new config
    env.drain();
    $display("  %-16s requested at bit %0.1f, accepted at bit %0.2f   errors %0d", "cfg_mid_frame",
             (t_req - t_start) / bp, (t_hs - t_start) / bp, tb_report::errors - e0);
  endtask

  // (extra) config handshake near the start-detect cycle
  //   ready-valid: a handshake means the config was accepted, so this frame must use it.
  //   RX drops config_ready on the start-detect cycle, so a handshake on that cycle still counts.
  //   Sweep k = cycles from the rx falling edge to config_valid:
  //     handshake before / on start -> frame decoded with the new config (7E1)
  //     handshake blocked to frame end -> frame decoded with the old config (8N1)
  //   Both are legal; the observed handshake time must match the config used.
  //   7E1 and 8N1 frames are the same length (10 bits); even parity of 0x54 is 1:
  //     7E1 gives 0x54, 8N1 gives 0xD4 (parity read as bit 7)
  task automatic test_cfg_race();
    int unsigned e0 = tb_report::errors;
    real         bp = bit_ns(BAUD_115200);
    time         t_fall, t_hs;
    uart_txn     t;
    int unsigned rd0;
    int          first_old = -1;
    logic [7:0]  exp_new, exp_old, got;
    bit          used_new, hs_early;
    exp_new = 8'h54;
    exp_old = 8'hD4;
    env.host_mon.mute = 1;
    for (int k = 0; k <= 6; k++) begin
      cfg_now(BAUD_115200, 1'b1, 1'b0, PAR_NONE);          // old config 8N1
      #(2 * bp);
      rd0 = env.host_mon.n_read;
      // 7E1 frame, bypassing cur_cfg (RX is still 8N1)
      t = new(); t.set_cfg(BAUD_115200, 1'b0, 1'b0, PAR_EVEN, 8'h54); t.idle_bits = 0.0;
      // Drive config through drv_cb, the same path rx_cfg_driver uses. Direct writes
      // to config_*_o here made xsim drop later drv_cb drives of an unchanged value,
      // leaving RX stuck at 7E1 for the rest of the test.
      @(host_if.drv_cb);                                    // edge0
      // edge where the DUT first samples config_valid = kth edge after the falling edge (k = 0: the next edge)
      fork
        begin
          #2;
          t_fall = $time;
          env.line_seq_mb.put(t);                           // line driver goes low at once (idle = 0)
        end
        begin
          repeat (k) @(host_if.drv_cb);                     // drive at edge k -> sampled at edge k+1
          host_if.drv_cb.config_baud_rate_o <= BAUD_115200;
          host_if.drv_cb.config_data_bits_o <= 1'b0;
          host_if.drv_cb.config_stop_bits_o <= 1'b0;
          host_if.drv_cb.config_parity_o    <= PAR_EVEN;
          host_if.drv_cb.config_valid_o     <= 1'b1;
          do @(host_if.drv_cb); while (host_if.drv_cb.config_ready !== 1'b1);
          t_hs = $time;
          host_if.drv_cb.config_valid_o <= 1'b0;
        end
      join
      while (env.host_mon.n_read == rd0) @(posedge clk);
      got      = env.host_mon.last_read.data;
      used_new = (got == exp_new);
      hs_early = (t_hs < t_fall + bp / 2.0);
      if (got != exp_new && got != exp_old)
        tb_report::error("CFG_RACE", $sformatf("k=%0d: got %h, neither new (%h) nor old (%h) config",
                                               k, got, exp_new, exp_old));
      else if (used_new != hs_early)
        tb_report::error("CFG_RACE", $sformatf(
          "k=%0d: handshake %0d ns after the falling edge but frame decoded with %s config",
          k, t_hs - t_fall, used_new ? "NEW" : "OLD"));
      if (!used_new && first_old < 0) first_old = k;
      env.rx_cfg.set_cfg(BAUD_115200, 1'b0, 1'b0, PAR_EVEN, 8'h00);   // the handshake always completes eventually
      env.sb.flush();                                       // line driver's 7E1 expected does not apply
      #(2 * bp);
    end
    env.host_mon.mute = 0;
    $display("  %-16s handshake accepted up to k=%0d edges after the fall, blocked from k=%0d   errors %0d",
             "cfg_race", first_old - 1, first_old, tb_report::errors - e0);
  endtask

  // TC_RX_09 (extended): S_DONE on the read-handshake cycle
  //   frame A is not read (rx_valid held); rx_ready is given on frame B's S_DONE cycle:
  //   that handshake reads A while B is written to the output register; rx_valid must stay -> B is read next.
  //   If the RTL lets the handshake override S_DONE, B is lost.
  task automatic test_done_vs_read();
    int unsigned e0 = tb_report::errors;
    bit          ok;
    cfg_now(BAUD_115200, 1'b1, 1'b0, PAR_NONE);
    env.reader.set_mode(RD_OFF);
    send_now(8'hA1);
    while (host_if.rx_valid !== 1'b1) @(posedge clk);
    send_now(8'hB2);
    do begin @(posedge clk); #1; end while (u_dut.state !== 3'd5);   // white box: B's S_DONE
    host_if.rx_ready_o = 1'b1;                                          // handshake at the end of this cycle
    @(posedge clk); #1;
    host_if.rx_ready_o = 1'b0;
    env.reader.set_mode(RD_ALWAYS);
    env.wait_drain(ok, 20 * expected_div(BAUD_115200, 1));
    if (!ok) begin
      tb_report::error("TC09", $sformatf("%0d frame(s) lost when S_DONE and the read handshake coincide",
                                         env.sb.pending()));
      env.sb.flush();
    end
    $display("  %-16s errors %0d", "done_vs_read", tb_report::errors - e0);
  endtask

  // known issue B1: overrun
  //   read interface off, send frames A and B. RX has no FIFO: B overwrites A with no error code.
  //   Logged as KNOWN_ISSUE (not a failure), but the behavior must be "only B left":
  //   after opening the read interface exactly one frame is read, and it is B.
  task automatic test_overrun();
    int unsigned e0 = tb_report::errors;
    int unsigned rd0;
    uart_txn     lost;
    bit          ok;
    cfg_now(BAUD_115200, 1'b1, 1'b0, PAR_NONE);
    env.reader.set_mode(RD_OFF);
    rd0 = env.host_mon.n_read;
    send_now(8'h11);
    send_now(8'h22);
    while (env.line_seq_mb.num() != 0 || env.line_drv.busy) @(posedge clk);
    #(2 * bit_ns(BAUD_115200));
    if (!env.sb.exp_mb.try_get(lost))                   // A is lost per B1
      tb_report::error("B1", "no expected frame queued for the overrun pair");
    else
      $display("  KNOWN_ISSUE: B1 -- frame %h overwritten by the next frame, no error code",
               lost.data);
    env.reader.set_mode(RD_ALWAYS);
    env.wait_drain(ok, 50_000);
    #(12 * bit_ns(BAUD_115200));
    if (!ok) tb_report::error("B1", "surviving frame was not read");
    if (env.host_mon.n_read - rd0 != 1)
      tb_report::error("B1", $sformatf("read %0d frames after overrun, expected exactly 1",
                                       env.host_mon.n_read - rd0));
    $display("  %-16s frames read after overrun = %0d (data %h)   errors %0d", "overrun_B1",
             env.host_mon.n_read - rd0, env.host_mon.last_read.data, tb_report::errors - e0);
  endtask

  // TC_RX_12: skew tolerance sweep
  //   115200 / 8E2 (12 bits, longest frame), 10 random frames per point.
  //   |skew| <= 3%: must all pass (normal compare, errors are FAIL).
  //   |skew| >  3%: characterization only. Reports the first failing point on each side and its error code
  //   (a fast sender gives err = 00 "silent bad data" -- worse than a reported error).
  task automatic test_skew_sweep();
    int unsigned e0 = tb_report::errors;
    real         p;
    real         lo_fail = -99.0, hi_fail = 99.0;
    int unsigned m0, c0;
    bit          ok;
    string       line = "";
    cfg_now(BAUD_115200, 1'b1, 1'b1, PAR_EVEN);
    for (int i = -14; i <= 14; i++) begin
      p = i * 0.5;
      env.sb.characterize = (p > 3.0 || p < -3.0);
      m0 = env.sb.n_char_mismatch + env.sb.n_mismatch;
      c0 = env.sb.n_char_mismatch;
      repeat (10) begin
        uart_txn t = env.rx_cfg.copy();
        t.data = 8'($urandom); t.idle_bits = 3.0; t.skew_pct = p;
        env.line_seq_mb.put(t);
      end
      env.wait_drain(ok, 200_000);
      if (!ok) begin                                        // a frame never came out (dropped)
        if (env.sb.characterize) env.sb.n_char_mismatch += env.sb.pending();
        else tb_report::error("TC12", $sformatf("skew %0.1f%%: %0d frame(s) lost", p, env.sb.pending()));
        env.sb.flush();
        #(20 * bit_ns(BAUD_115200));
      end
      if (env.sb.n_char_mismatch + env.sb.n_mismatch != m0) begin
        if (p < 0.0 && p > lo_fail) lo_fail = p;
        if (p > 0.0 && p < hi_fail) hi_fail = p;
        line = {line, $sformatf(" %0.1f%%:%0d(err %s)", p,
                                env.sb.n_char_mismatch + env.sb.n_mismatch - m0,
                                env.sb.last_act.err.name())};
      end
    end
    env.sb.characterize = 0;
    $display("  %-16s first failing skew: %0.1f%% (fast sender) / +%0.1f%% (slow sender)",
             "skew_sweep", lo_fail, hi_fail);
    $display("                   failing points (frames wrong of 10, last err):%s", line);
    $display("                   theory for a 12-bit frame: +/-%0.2f%%   errors %0d",
             50.0 / 12.0, tb_report::errors - e0);
  endtask

  // TC_RX_14: reset mid-frame (once in each of 6 states)
  //   after reset: no rx_valid, config_ready = 1, config back to default (D7),
  //   and frames are received after reconfiguring.
  task automatic test_reset_in_state(logic [2:0] target, string sname);
    int unsigned e0 = tb_report::errors;
    int unsigned n = 0, rd0;
    if (target != 3'd0) begin
      cfg_now(BAUD_115200, 1'b1, 1'b1, PAR_ODD);
      send_now(8'($urandom));
      if (target == 3'd5) begin
        // S_DONE lasts one cycle: seeing next_state == DONE, a reset next cycle lands on DONE
        do begin @(posedge clk); #1; n++; end
          while (u_dut.state !== 3'd4 || u_dut.next_state !== 3'd5);
        @(posedge clk); #1;
      end
      else begin
        while (u_dut.state !== target) begin
          @(posedge clk); #1;
          if (++n > 20 * expected_div(BAUD_115200, 1)) begin
            tb_report::error("TC14", $sformatf("FSM never reached %s", sname));
            return;
          end
        end
        repeat ($urandom_range(0, 300)) begin
          if (u_dut.state !== target) break;
          @(posedge clk); #1;
        end
      end
    end
    cov_rst.sample(u_dut.state);
    env.stop();
    rd0 = env.host_mon.n_read;
    reset_n = 1'b0;
    repeat (3) @(posedge clk);
    #1 reset_n = 1'b1;
    env.reset_rx_cfg();
    env.start();
    #(14 * bit_ns(BAUD_115200));                          // one quiet frame after reset
    if (env.host_mon.n_read != rd0)
      tb_report::error("TC14", $sformatf("%s: spurious rx_valid after reset", sname));
    if (host_if.config_ready !== 1'b1)
      tb_report::error("TC14", $sformatf("%s: config_ready = %b after reset", sname, host_if.config_ready));
    send_now(8'h96);                                      // also received in the default 9600 8N1
    env.drain();
    cfg_now(BAUD_115200, 1'b0, 1'b0, PAR_EVEN);
    send_now(8'($urandom));
    env.drain();
    $display("  reset in %-7s errors %0d", sname, tb_report::errors - e0);
  endtask


  //===========================================================================
  // main flow
  //===========================================================================
  initial begin
    seq_sanity    s_sanity;
    seq_cfg_sweep s_sweep;
    seq_data_walk s_walk;
    seq_7bit      s_7bit;
    seq_errors    s_err;
    seq_rsvd      s_rsvd;
    seq_b2b       s_b2b;
    seq_random    s_rand;

    if ($test$plusargs("verbose")) tb_report::verbose = 1;
    $display("=== tb_uart_rx start ===");

    env = new(line_if, host_if);

    $display("--- TC_RX_01: reset values ---");
    test_reset_values();
    env.start();

    $display("--- sequences ---");
    s_sanity = new(env);      run_seq(s_sanity);
    s_sweep  = new(env);      run_seq(s_sweep);     // TC_RX_02/03/10
    s_7bit   = new(env);      run_seq(s_7bit);      // TC_RX_04
    s_walk   = new(env);      run_seq(s_walk);      // COV_RX_DATA
    s_err    = new(env);      run_seq(s_err);       // TC_RX_05/06/07
    s_rsvd   = new(env);      run_seq(s_rsvd);      // D3
    s_b2b    = new(env);      run_seq(s_b2b);       // TC_RX_13
    s_rand   = new(env, 160); run_seq(s_rand);

    $display("--- directed ---");
    test_glitch();                                  // TC_RX_08
    test_cfg_mid_frame();                           // TC_RX_11
    test_cfg_race();
    test_done_vs_read();                            // TC_RX_09
    test_overrun();                                 // B1
    test_skew_sweep();                              // TC_RX_12

    $display("--- TC_RX_14: reset in each FSM state ---");
    test_reset_in_state(3'd0, "IDLE");
    test_reset_in_state(3'd1, "START");
    test_reset_in_state(3'd2, "DATA");
    test_reset_in_state(3'd3, "PARITY");
    test_reset_in_state(3'd4, "STOP");
    test_reset_in_state(3'd5, "DONE");

    $display("--- summary ---");
    env.sb.report();
    $display("  [RX_HOST_MON] reads = %0d, config handshakes = %0d", env.host_mon.n_read, env.host_mon.n_cfg);
    $display("  [LINE_DRV] frames = %0d, glitches = %0d", env.line_drv.n_frames, env.line_drv.n_glitches);
    $display("--- coverage ---");
    $display("  CR_CFG_FULL (48)  : %5.1f %%", env.cov.cg_cfg.x_full.get_coverage());
    $display("  parity RSVD hit   : %5.1f %%", env.cov.cg_cfg.cp_par.get_coverage());
    $display("  COV_RX_DATA       : %5.1f %%", env.cov.cg_data.cp_data.get_coverage());
    $display("  CR_DATA_CFG       : %5.1f %%", env.cov.cg_data.x_db_b7.get_coverage());
    $display("  COV_RX_ERR        : %5.1f %%", env.cov.cg_err.cp_err.get_coverage());
    $display("  CR_ERR_CFG (par)  : %5.1f %%", env.cov.cg_err.x_err_par.get_coverage());
    $display("  CR_ERR_CFG (stop) : %5.1f %%", env.cov.cg_err.x_err_sb.get_coverage());
    $display("  COV_RX_ERR_BOTH   : %5.1f %%", env.cov.cg_stim.cp_both.get_coverage());
    $display("  COV_RX_SKEW       : %5.1f %%", env.cov.cg_stim.cp_skew.get_coverage());
    $display("  COV_RX_BTB        : %5.1f %%", env.cov.cg_stim.cp_idle.get_coverage());
    $display("  COV_RX_FALSESTART : %5.1f %%", cov_fs.cp_n.get_coverage());
    $display("  COV_RX_RST        : %5.1f %%", cov_rst.cp_state.get_coverage());

    $display("=== tb_uart_rx done, errors = %0d ===", tb_report::errors);
    $finish;
  end

  initial begin
    #2s;
    tb_report::error("WATCHDOG", "TIMEOUT");
    $display("=== tb_uart_rx done, errors = %0d (TIMEOUT) ===", tb_report::errors);
    $finish;
  end

  initial begin
    if ($test$plusargs("vcd")) begin
      $dumpfile("tb_uart_rx.vcd");
      $dumpvars(1, tb_uart_rx);
    end
  end

endmodule
