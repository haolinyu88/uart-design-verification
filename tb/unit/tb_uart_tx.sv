`timescale 1ns/1ps
//=============================================================================
// tb_uart_tx.sv -- uart_tx unit TB (layered classes, no UVM)
//
// Spec requirements (p9-p10 "UART Transmitter Simulation"):
//   - a REUSABLE task that issues a transmit request: drive tx_baud_rate / tx_data_bits /
//     tx_stop_bits / tx_parity / tx_data, raise tx_valid and wait for the tx_ready handshake
//       -> tx_req_driver::drive_one()  (tb/common/tx_req_driver.svh)
//   - use it to sweep many configs (baud / parity / data bits / data / stop bits)
//       -> the sequence classes below
//   Beyond the spec, results are checked automatically: frames decoded from the tx line
//   are compared with a reference model, so no visual waveform checks and it can regress.
//
// Structure (maps 1:1 to UVM, see tb/common/uart_tb_env_pkg.sv):
//
//   sequence --seq_mb--> tx_req_driver ==tx_req_if==> [uart_tx] ==uart_if(tx)==>
//                                                          |                 |
//                        tx_req_monitor <--tx_req_if-------+                 |
//                          | ap (accepted requests = expected)               |
//                          +--> scoreboard.exp_mb                            |
//                          +--> line_monitor.cfg_mb (per-frame config)       |
//                          +--> coverage                                     |
//                          +--> frame length check (always block below)      |
//                        uart_line_monitor <---------------------------------+
//                          | ap (frames decoded from the line = actual)
//                          +--> scoreboard.act_mb
//
// Testplan mapping (docs/testplan.md):
//   TC_TX_01  reset: tx=1, tx_ready=1                           -> TC01 + SVA
//   TC_TX_02  handshake captures all 5 config inputs; tx_ready=0 while sending -> scoreboard + SVA
//   TC_TX_03  frame structure + every bit exactly DIV wide      -> line monitor (always on)
//   TC_TX_04  7-bit mode ignores data[7]                        -> seq_7bit_mask
//   TC_TX_05  odd/even parity / no parity bit for NONE          -> seq_cfg_sweep + frame length check
//   TC_TX_06  back-to-back                                      -> seq_b2b
//   TC_TX_07  reset mid-frame (once in each of 6 states)        -> test_reset_in_state()
//   TC_TX_08  parity = RSVD treated as NONE (D3)                -> seq_rsvd
//   (extra)   valid withdrawn before handshake is not accepted  -> test_withdraw()
//   (extra)   handshake phase corner on a baud change (decision D8) -> test_baud_switch_phase()
//   coverage  CR_CFG_FULL 48 bins + RSVD, COV_TX_DATA, CR_DATA_CFG, COV_TX_BTB, COV_TX_RST
//
// Usage:
//   vsim ... +verbose    print every handshake / frame / compare
//   vsim ... +vcd        dump top-level VCD (use the GUI for screenshots)
//=============================================================================
`include "uart_defs.vh"

module tb_uart_tx;

  import uart_tb_pkg::*;
  import uart_tb_env_pkg::*;
  import line_agent_pkg::*;
  import tx_agent_pkg::*;

  localparam real CLK_PERIOD = 8.0;   // 125 MHz

  logic clk = 1'b0;
  logic reset_n = 1'b0;

  always #(CLK_PERIOD/2.0) clk = ~clk;

  //---------------------------------------------------------------------------
  // interfaces + DUT
  //---------------------------------------------------------------------------
  tx_req_if req_if  (.clk(clk), .reset_n(reset_n));
  uart_if   line_if (.clk(clk), .reset_n(reset_n));

  logic tx;
  assign line_if.line = tx;

  uart_tx u_dut (
    .clk          (clk),
    .reset_n      (reset_n),
    .tx_ready     (req_if.tx_ready),
    .tx_valid     (req_if.tx_valid),
    .tx_baud_rate (req_if.tx_baud_rate),
    .tx_data_bits (req_if.tx_data_bits),
    .tx_data      (req_if.tx_data),
    .tx_stop_bits (req_if.tx_stop_bits),
    .tx_parity    (req_if.tx_parity),
    .tx           (tx)
  );

  // defined payload before reset, for cleaner waveforms
  initial begin
    req_if.tx_valid_o     = 1'b0;
    req_if.tx_baud_rate_o = 2'b00;
    req_if.tx_data_bits_o = 1'b1;
    req_if.tx_data_o      = 8'h00;
    req_if.tx_stop_bits_o = 1'b0;
    req_if.tx_parity_o    = 2'b00;
  end


  //===========================================================================
  // coverage collector (like uvm_subscriber): subscribes to accepted requests from the req monitor
  //===========================================================================
  class tx_coverage;
    mailbox #(uart_txn) mb = new();
    uart_txn t;

    // CR_CFG_FULL: 4 baud x 2 data x 2 stop x 3 parity = 48 bins; RSVD separate, not in the total
    covergroup cg_cfg;
      cp_baud : coverpoint t.baud;
      cp_db   : coverpoint t.data_bits;
      cp_sb   : coverpoint t.stop_bits;
      cp_par  : coverpoint t.parity {
        bins none = {PAR_NONE}; bins odd = {PAR_ODD}; bins even = {PAR_EVEN};
        bins rsvd = {PAR_RSVD};
      }
      x_full  : cross cp_baud, cp_db, cp_sb, cp_par {
        ignore_bins no_rsvd = binsof(cp_par.rsvd);
      }
    endgroup

    // COV_TX_DATA + CR_DATA_CFG (7-bit mode x data[7]=1 is the only way to catch a 7-bit mask bug)
    covergroup cg_data;
      cp_data : coverpoint t.data {
        bins zero  = {8'h00};  bins ones = {8'hFF};
        bins h55   = {8'h55};  bins haa  = {8'hAA};
        bins walk1[] = {8'h01, 8'h02, 8'h04, 8'h08, 8'h10, 8'h20, 8'h40, 8'h80};
        bins walk0[] = {8'hFE, 8'hFD, 8'hFB, 8'hF7, 8'hEF, 8'hDF, 8'hBF, 8'h7F};
      }
      cp_db   : coverpoint t.data_bits;
      cp_b7   : coverpoint t.data[7];
      x_db_b7 : cross cp_db, cp_b7;
    endgroup

    // COV_TX_BTB: cycles TX was idle before the handshake (0 = back-to-back)
    covergroup cg_btb;
      cp_idle : coverpoint t.idle_before {
        bins b2b = {0}; bins short_gap = {[1:10]}; bins long_gap = {[11:$]};
      }
    endgroup

    function new();
      cg_cfg  = new();
      cg_data = new();
      cg_btb  = new();
    endfunction

    task run();
      forever begin
        mb.get(t);
        cg_cfg.sample();
        cg_data.sample();
        cg_btb.sample();
      end
    endtask

    function void flush();
      uart_txn x;
      while (mb.try_get(x)) ;
    endfunction
  endclass


  //===========================================================================
  // env: creates and connects all components (like uvm_env)
  //===========================================================================
  class tx_env;
    mailbox #(uart_txn) seq_mb      = new();   // sequence -> driver
    mailbox #(uart_txn) line_cfg_mb = new();   // req monitor -> line monitor
    mailbox #(uart_txn) len_mb      = new();   // req monitor -> frame length check

    tx_req_driver     drv;
    tx_req_monitor    req_mon;
    uart_line_monitor line_mon;
    uart_scoreboard   sb;
    tx_coverage       cov;

    virtual tx_req_if rvif;
    process           procs[$];

    function new(virtual tx_req_if rvif, virtual uart_if lvif);
      this.rvif = rvif;
      drv      = new(rvif, seq_mb);
      req_mon  = new(rvif);
      line_mon = new("TX_LINE_MON", lvif, line_cfg_mb);
      sb       = new("TX_SB");
      cov      = new();
      // connect
      req_mon.ap.connect(sb.exp_mb);
      req_mon.ap.connect(line_cfg_mb);
      req_mon.ap.connect(cov.mb);
      req_mon.ap.connect(len_mb);
      line_mon.ap.connect(sb.act_mb);
    endfunction

    // start run() of all components (like UVM run_phase)
    task start();
      fork
        begin procs.push_back(process::self()); drv.run();      end
        begin procs.push_back(process::self()); req_mon.run();  end
        begin procs.push_back(process::self()); line_mon.run(); end
        begin procs.push_back(process::self()); sb.run();       end
        begin procs.push_back(process::self()); cov.run();      end
      join_none
      #0;
    endtask

    // stop all components and flush in-flight data (call before reset)
    function void stop();
      uart_txn t;
      foreach (procs[i]) procs[i].kill();
      procs.delete();
      drv.idle_bus();
      while (seq_mb.try_get(t)) ;
      while (line_cfg_mb.try_get(t)) ;
      while (len_mb.try_get(t)) ;
      sb.flush();
      cov.flush();
    endfunction

    // wait until all submitted requests are sent and all line frames compared
    task wait_drain();
      int unsigned rdy = 0;
      while (rdy < 3) begin
        @(rvif.mon_cb);
        if (seq_mb.num() == 0 && !drv.busy && sb.pending() == 0 && rvif.mon_cb.tx_ready)
          rdy++;
        else
          rdy = 0;
      end
    endtask
  endclass


  //===========================================================================
  // sequences (like uvm_sequence): only create txns and put them in seq_mb
  //===========================================================================
  virtual class tx_seq_base;
    mailbox #(uart_txn) mb;
    string              name;
    int unsigned        n_items = 0;

    function new(mailbox #(uart_txn) mb, string name);
      this.mb = mb; this.name = name;
    endfunction

    pure virtual task body();

    // send one request with the given config; gap = cycles valid stays low before it
    task send(baud_e b, logic db, logic sb, parity_e p, logic [7:0] d,
              int unsigned gap = 5);
      uart_txn t = new();
      t.set_cfg(b, db, sb, p, d);
      t.gap = gap;
      mb.put(t);
      n_items++;
    endtask

    task send_txn(uart_txn t);
      mb.put(t);
      n_items++;
    endtask
  endclass

  // smoke test after TC_TX_01: 9600 8N1 0x55
  class seq_sanity extends tx_seq_base;
    function new(mailbox #(uart_txn) mb); super.new(mb, "sanity"); endfunction
    task body();
      send(BAUD_9600, 1'b1, 1'b0, PAR_NONE, 8'h55);
    endtask
  endclass

  // TC_TX_02/03/05: all 48 legal configs, random data each
  class seq_cfg_sweep extends tx_seq_base;
    function new(mailbox #(uart_txn) mb); super.new(mb, "cfg_sweep"); endfunction
    task body();
      parity_e pars[3] = '{PAR_NONE, PAR_ODD, PAR_EVEN};
      for (int b = 0; b < 4; b++)
        for (int db = 0; db < 2; db++)
          for (int sb = 0; sb < 2; sb++)
            foreach (pars[p])
              send(baud_e'(b), db[0], sb[0], pars[p], 8'($urandom), $urandom_range(1, 20));
    endtask
  endclass

  // COV_TX_DATA: special values + walking-1 / walking-0 in 3 frame formats
  class seq_data_walk extends tx_seq_base;
    function new(mailbox #(uart_txn) mb); super.new(mb, "data_walk"); endfunction
    task body();
      logic [7:0] vals[$] = '{8'h00, 8'hFF, 8'h55, 8'hAA};
      for (int i = 0; i < 8; i++) begin
        vals.push_back(8'h01 << i);
        vals.push_back(~(8'h01 << i));
      end
      foreach (vals[i]) begin
        send(BAUD_115200, 1'b1, 1'b0, PAR_NONE, vals[i], 3);
        send(BAUD_115200, 1'b1, 1'b1, PAR_EVEN, vals[i], 3);
        send(BAUD_57600,  1'b0, 1'b0, PAR_ODD,  vals[i], 3);
      end
    endtask
  endclass

  // TC_TX_04: 7-bit mode, data[7]=1 must be ignored (7 bits on the line, parity over 7 bits)
  //   0xFF: data[6:0] has 7 ones (odd) -> even parity bit = 1, odd = 0;
  //         an RTL that counts bit 7 (8 ones) gives the opposite, so this case always catches it.
  class seq_7bit_mask extends tx_seq_base;
    function new(mailbox #(uart_txn) mb); super.new(mb, "7bit_mask"); endfunction
    task body();
      parity_e pars[3] = '{PAR_NONE, PAR_ODD, PAR_EVEN};
      logic [7:0] vals[4] = '{8'hFF, 8'h80, 8'hAA, 8'hD5};
      foreach (pars[p])
        foreach (vals[v])
          for (int sb = 0; sb < 2; sb++)
            send(BAUD_115200, 1'b0, sb[0], pars[p], vals[v], 4);
    endtask
  endclass

  // TC_TX_08: parity = RSVD(11) treated as NONE (D3): 16 baud/data/stop combinations
  //   the expected txn has parity = RSVD; the reference model sends no parity bit for RSVD,
  //   and the frame length check confirms there is no extra bit.
  class seq_rsvd extends tx_seq_base;
    function new(mailbox #(uart_txn) mb); super.new(mb, "parity_rsvd"); endfunction
    task body();
      for (int b = 0; b < 4; b++)
        for (int db = 0; db < 2; db++)
          for (int sb = 0; sb < 2; sb++)
            send(baud_e'(b), db[0], sb[0], PAR_RSVD, 8'($urandom), 2);
    endtask
  endclass

  // TC_TX_06: back-to-back -- gap = 0, valid never drops, config changes every frame
  class seq_b2b extends tx_seq_base;
    int unsigned n;
    function new(mailbox #(uart_txn) mb, int unsigned n = 24);
      super.new(mb, "back_to_back"); this.n = n;
    endfunction
    task body();
      uart_txn t;
      for (int i = 0; i < n; i++) begin
        t = new();
        if (!t.randomize() with { baud inside {BAUD_115200, BAUD_57600}; gap == 0; })
          tb_report::error("SEQ", "randomize failed");
        if (i == 0) t.gap = 5;          // the first one starts from idle
        send_txn(t);
      end
    endtask
  endclass

  // constrained random: legal configs, biased to fast baud, gap 0 / short / long
  class seq_random extends tx_seq_base;
    int unsigned n;
    function new(mailbox #(uart_txn) mb, int unsigned n);
      super.new(mb, "random"); this.n = n;
    endfunction
    task body();
      uart_txn t;
      repeat (n) begin
        t = new();
        if (!t.randomize()) tb_report::error("SEQ", "randomize failed");
        send_txn(t);
      end
    endtask
  endclass


  //===========================================================================
  // module-level checks
  //===========================================================================

  // ---- SVA (always on) --------------------------------------------------
  // AST_TX_RST_HIGH: tx must be high after reset, or the peer sees a false start bit
  a_rst_tx_high : assert property (@(posedge clk) !reset_n |=> tx)
    else tb_report::error("SVA", "tx not high after reset");
  // tx_ready = 1 after reset
  a_rst_ready   : assert property (@(posedge clk) !reset_n |=> req_if.tx_ready)
    else tb_report::error("SVA", "tx_ready not 1 after reset");
  // AST_TX_BUSY_NOT_READY (black-box): line low = sending a frame, must not be ready
  a_busy_not_rdy : assert property (@(posedge clk) disable iff (!reset_n)
                                    !tx |-> !req_if.tx_ready)
    else tb_report::error("SVA", "tx_ready high while a frame is on the line");
  // ready must drop the cycle after a handshake (no two requests back to back)
  a_rdy_drop    : assert property (@(posedge clk) disable iff (!reset_n)
                                   req_if.tx_valid && req_if.tx_ready |=> !req_if.tx_ready)
    else tb_report::error("SVA", "tx_ready still high after handshake");
  // tx must not be X/Z
  a_tx_known    : assert property (@(posedge clk) disable iff (!reset_n) !$isunknown(tx))
    else tb_report::error("SVA", "tx is X/Z");

  // ---- frame length check (FT_TX_07 / FT_TX_08 / TC_TX_08) ---------------
  //   the line monitor only sees levels: if the RTL sent an extra parity bit of value 1
  //   with parity=NONE, it would look like "normal frame + idle" and go unnoticed.
  //   So the cycles from start falling edge to tx_ready rising are measured:
  //     dur = frame_bits * DIV + K, K a fixed pipeline delay independent of config
  //   K must be the same for all frames and |K| <= 3; an extra or missing bit shifts K by DIV.
  //   (signals are read in an always block: pre-NBA values of this edge, no race.)
  int unsigned cyc = 0;
  bit          len_in_frame = 0;
  int unsigned len_t0;
  uart_txn     len_cfg;
  int          k_ref;
  bit          k_set = 0;
  int unsigned n_len_checked = 0;
  logic        tx_q = 1'b1, rdy_q = 1'b1;
  tx_env       env;

  always @(posedge clk) begin
    cyc++;
    if (!reset_n || env == null) begin
      len_in_frame = 0; tx_q = 1'b1; rdy_q = 1'b1;
    end
    else begin
      if (tx_q === 1'b1 && tx === 1'b0 && !len_in_frame)
        if (env.len_mb.try_get(len_cfg)) begin
          len_in_frame = 1;
          len_t0       = cyc;
        end
      if (rdy_q === 1'b0 && req_if.tx_ready === 1'b1 && len_in_frame) begin
        int k;
        k = int'(cyc - len_t0) - int'(len_cfg.n_frame_bits() * len_cfg.bit_cycles());
        if (!k_set) begin
          k_ref = k; k_set = 1;
          $display("  [LEN] frame duration = frame_bits*DIV + (%0d) cycles (reference K)", k);
          if (k > 3 || k < -3)
            tb_report::error("LEN", $sformatf("reference K = %0d is not a small pipeline delay", k));
        end
        else if (k != k_ref)
          tb_report::error("LEN", $sformatf("%s: frame duration off by %0d cycles (K=%0d, ref %0d)",
                                            len_cfg.cfg_str(), k - k_ref, k, k_ref));
        n_len_checked++;
        len_in_frame = 0;
      end
      tx_q  = tx;
      rdy_q = req_if.tx_ready;
    end
  end

  // ---- COV_TX_RST: FSM state when reset happens (white box, coverage only) ---
  covergroup cg_rst with function sample(logic [2:0] st);
    cp_state : coverpoint st {
      bins idle = {3'd0}; bins sync = {3'd1}; bins start = {3'd2};
      bins data = {3'd3}; bins parity = {3'd4}; bins stop = {3'd5};
    }
  endgroup
  cg_rst cov_rst = new();


  //===========================================================================
  // test steps
  //===========================================================================

  // synchronous reset: change reset_n 1 ns after an edge, effective at the next edge
  task automatic do_reset(int unsigned cycles = 5);
    @(posedge clk); #1;
    reset_n = 1'b0;
    repeat (cycles) @(posedge clk);
    #1;
    reset_n = 1'b1;
  endtask

  // run a sequence and wait until it is all sent and compared
  task automatic run_seq(tx_seq_base s);
    int unsigned e0 = tb_report::errors;
    s.body();
    env.wait_drain();
    $display("  %-14s %4d frames   errors %0d", s.name, s.n_items, tb_report::errors - e0);
  endtask

  // TC_TX_01: tx = 1 and tx_ready = 1 during and after reset
  task automatic test_reset_values();
    do_reset();
    repeat (2) @(posedge clk);
    #1;
    if (tx !== 1'b1)              tb_report::error("TC01", $sformatf("tx = %b after reset", tx));
    if (req_if.tx_ready !== 1'b1) tb_report::error("TC01", $sformatf("tx_ready = %b after reset", req_if.tx_ready));
    $display("  %-14s tx=%b tx_ready=%b", "reset_values", tx, req_if.tx_ready);
  endtask

  // extra: valid withdrawn before the handshake (illegal use)
  //   start a long 19200 frame to keep TX busy, then hold valid 50 cycles and withdraw.
  //   expected: not accepted, no extra frame on the line (the line monitor would report
  //   "start bit but no request"), withdraw count = 1.
  task automatic test_withdraw();
    uart_txn t;
    int unsigned e0 = tb_report::errors;
    int unsigned acc0, wd0;
    acc0 = env.req_mon.n_accepted;
    wd0  = env.drv.n_withdrawn;
    env.req_mon.chk_valid_stable = 0;        // protocol violated on purpose here
    t = new(); t.set_cfg(BAUD_19200, 1'b1, 1'b0, PAR_NONE, 8'h3C); t.gap = 3;
    env.seq_mb.put(t);
    t = new(); t.set_cfg(BAUD_115200, 1'b1, 1'b0, PAR_NONE, 8'hC3); t.gap = 100;
    t.withdraw_after = 50;
    env.seq_mb.put(t);
    env.wait_drain();
    repeat (2 * expected_div(BAUD_19200, 1)) @(posedge clk);   // wait longer for a ghost frame
    env.req_mon.chk_valid_stable = 1;
    if (env.drv.n_withdrawn != wd0 + 1)
      tb_report::error("WITHDRAW", "the request was accepted -- TX was expected to be busy");
    if (env.req_mon.n_accepted != acc0 + 1)
      tb_report::error("WITHDRAW", $sformatf("accepted %0d requests, expected 1",
                                             env.req_mon.n_accepted - acc0));
    $display("  %-14s accepted %0d, withdrawn %0d   errors %0d", "valid_withdraw",
             env.req_mon.n_accepted - acc0, env.drv.n_withdrawn - wd0, tb_report::errors - e0);
  endtask

  // Decision D8: handshake phase sweep on a baud change
  //   uart_tx's baud_gen output is registered; on the handshake cycle the mux still selects the OLD rate.
  //   If the old counter ticks on that cycle, S_SYNC takes the old tick as the alignment
  //   point while the new counter's phase is arbitrary -> wrong start bit width.
  //   The RTL avoids it with clear = handshake, which clears all counters.
  //   The corner only occurs at 1/DIV of handshake phases and random tests almost never hit it,
  //   so the test aligns to the old counter's (115200) tick in white box and sweeps the phase:
  //     p = 0..15 and DIV-12..DIV-1 (the handshake lags the alignment point by a few cycles; the
  //     two windows cover several cycles on each side of "handshake on the old tick")
  //   Frame 2 must be 9600: at 125 MHz the 57600 / 19200 divisors 2170 / 6510 are exact
  //   multiples of 115200's 1085, so those counters stay phase-locked from reset; old and new
  //   ticks coincide and the start bit is "accidentally" right, hiding the bug (measured: with
  //   57600 a mutant without clear passes). 9600's 13021 is not a multiple of 1085.
  //   The line monitor's per-cycle check catches the wrong start bit width.
  task automatic test_baud_switch_phase();
    uart_txn     t;
    int unsigned e0  = tb_report::errors;
    int unsigned div = expected_div(BAUD_115200, 1);
    int unsigned ps[$];
    for (int unsigned p = 0; p < 16; p++)         ps.push_back(p);
    for (int unsigned p = div - 12; p < div; p++) ps.push_back(p);
    foreach (ps[i]) begin
      t = new(); t.set_cfg(BAUD_115200, 1'b0, 1'b0, PAR_NONE, 8'($urandom)); t.gap = 1;
      env.seq_mb.put(t);
      env.wait_drain();
      do @(posedge clk); while (u_dut.u_baud_gen.u_div_115200.tick !== 1'b1);
      repeat (ps[i]) @(posedge clk);
      t = new(); t.set_cfg(BAUD_9600, 1'b0, 1'b0, PAR_NONE, 8'($urandom)); t.gap = 1;
      env.seq_mb.put(t);
      env.wait_drain();
    end
    $display("  %-14s %4d phases  errors %0d", "baud_switch", ps.size(), tb_report::errors - e0);
  endtask

  // TC_TX_07: reset mid-frame -- wait for the FSM to reach the target state, then reset
  //   checks: tx = 1 right after the reset cycle (SVA a_rst_tx_high), tx_ready = 1,
  //           and the next frame is fully normal (no leftover state).
  //   an 8E2 frame passes through all of SYNC/START/DATA/PARITY/STOP.
  task automatic test_reset_in_state(logic [2:0] target, string sname);
    uart_txn t;
    int unsigned e0 = tb_report::errors;
    int unsigned n  = 0;
    if (target != 3'd0) begin
      t = new(); t.set_cfg(BAUD_115200, 1'b1, 1'b1, PAR_EVEN, 8'($urandom)); t.gap = 2;
      env.seq_mb.put(t);
      // white box: wait for the target state, then a few random cycles (mid-state)
      while (u_dut.state !== target) begin
        @(posedge clk);
        if (++n > 20 * expected_div(BAUD_115200, 1)) begin
          tb_report::error("TC07", $sformatf("FSM never reached state %s", sname));
          return;
        end
      end
      repeat ($urandom_range(0, 200)) begin
        if (u_dut.state !== target) break;
        @(posedge clk);
      end
    end
    cov_rst.sample(u_dut.state);
    env.stop();
    do_reset(3);
    @(posedge clk); #1;
    if (tx !== 1'b1)              tb_report::error("TC07", $sformatf("%s: tx = %b after reset", sname, tx));
    if (req_if.tx_ready !== 1'b1) tb_report::error("TC07", $sformatf("%s: tx_ready = %b after reset", sname, req_if.tx_ready));
    env.start();
    // must send frames normally after reset
    t = new(); t.set_cfg(BAUD_115200, 1'b0, 1'b0, PAR_ODD, 8'($urandom)); t.gap = 2;
    env.seq_mb.put(t);
    env.wait_drain();
    $display("  reset in %-6s errors %0d", sname, tb_report::errors - e0);
  endtask


  //===========================================================================
  // main flow
  //===========================================================================
  initial begin
    seq_sanity    s_sanity;
    seq_cfg_sweep s_sweep;
    seq_data_walk s_walk;
    seq_7bit_mask s_7bit;
    seq_rsvd      s_rsvd;
    seq_b2b       s_b2b;
    seq_random    s_rand;

    if ($test$plusargs("verbose")) tb_report::verbose = 1;
    $display("=== tb_uart_tx start ===");

    env = new(req_if, line_if);

    $display("--- TC_TX_01: reset values ---");
    test_reset_values();
    env.start();

    $display("--- sequences ---");
    s_sanity = new(env.seq_mb);      run_seq(s_sanity);   // smoke
    s_sweep  = new(env.seq_mb);      run_seq(s_sweep);    // TC_TX_02/03/05, CR_CFG_FULL
    s_7bit   = new(env.seq_mb);      run_seq(s_7bit);     // TC_TX_04
    s_walk   = new(env.seq_mb);      run_seq(s_walk);     // COV_TX_DATA
    s_rsvd   = new(env.seq_mb);      run_seq(s_rsvd);     // TC_TX_08
    s_b2b    = new(env.seq_mb);      run_seq(s_b2b);      // TC_TX_06
    s_rand   = new(env.seq_mb, 200); run_seq(s_rand);     // constrained random

    $display("--- D8: baud switch handshake phase sweep ---");
    test_baud_switch_phase();

    $display("--- valid withdraw (illegal use) ---");
    test_withdraw();

    $display("--- TC_TX_07: reset in each FSM state ---");
    test_reset_in_state(3'd0, "IDLE");
    test_reset_in_state(3'd1, "SYNC");
    test_reset_in_state(3'd2, "START");
    test_reset_in_state(3'd3, "DATA");
    test_reset_in_state(3'd4, "PARITY");
    test_reset_in_state(3'd5, "STOP");

    // ---- summary
    $display("--- summary ---");
    env.sb.report();
    $display("  [TX_LINE_MON] frames = %0d, timing errors = %0d",
             env.line_mon.n_frames, env.line_mon.n_timing_err);
    $display("  [LEN] frames checked = %0d, K = %0d", n_len_checked, k_ref);
    $display("  [TX_DRV] sent = %0d, withdrawn = %0d", env.drv.n_sent, env.drv.n_withdrawn);
    $display("--- coverage ---");
    $display("  CR_CFG_FULL (48)  : %5.1f %%", env.cov.cg_cfg.x_full.get_coverage());
    $display("  parity RSVD hit   : %5.1f %%", env.cov.cg_cfg.cp_par.get_coverage());
    $display("  COV_TX_DATA       : %5.1f %%", env.cov.cg_data.cp_data.get_coverage());
    $display("  CR_DATA_CFG       : %5.1f %%", env.cov.cg_data.x_db_b7.get_coverage());
    $display("  COV_TX_BTB        : %5.1f %%", env.cov.cg_btb.cp_idle.get_coverage());
    $display("  COV_TX_RST        : %5.1f %%", cov_rst.cp_state.get_coverage());

    $display("=== tb_uart_tx done, errors = %0d ===", tb_report::errors);
    $finish;
  end

  // watchdog
  initial begin
    #500ms;
    tb_report::error("WATCHDOG", "TIMEOUT");
    $display("=== tb_uart_tx done, errors = %0d (TIMEOUT) ===", tb_report::errors);
    $finish;
  end

  initial begin
    if ($test$plusargs("vcd")) begin
      $dumpfile("tb_uart_tx.vcd");
      $dumpvars(1, tb_uart_tx);
    end
  end

endmodule
