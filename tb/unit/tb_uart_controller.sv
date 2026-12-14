`timescale 1ns/1ps
//=============================================================================
// tb_uart_controller.sv -- uart_controller unit TB (layered classes, no UVM)
//
// Spec requirements (p20 "UART Controller Simulation"):
//   1. Register Access Task : write various values to each register and read back -> sys_driver + sequences
//   2. Transmission Emulation: tx_ready tied high          -> tx_ready_responder (RDY_ALWAYS)
//   3. Receiver Emulation    : mock receiver giving frames and 2-bit error codes per config
//                                                          -> rx_mock_device
// Beyond the spec:
//   - tx_ready / config_ready / system_read_ready / rx_valid can all be randomly
//     delayed (back pressure); tied-high cannot catch bugs like an early valid drop
//   - the read-receive-with-no-data deadlock (known issue B2) is a KNOWN_ISSUE test
//
// Structure:
//
//   sequence --sys_seq_mb--> sys_driver ==sys_if==> [uart_controller] ==tx_req_if==> tx_ready_responder
//            --frame_mb----> rx_mock_device <==rx_host_if============>              (acts as uart_tx)
//                            (acts as uart_rx)
//
//   sys_monitor.ap (completed accesses) --> ctrl_model (register reference model + read data check)
//                                     --> coverage
//   For each config / transmit write, ctrl_model puts an expected item in the matching scoreboard:
//     tx_req_monitor.ap  (requests the controller sent to TX)   --> TX_REQ_SB  (exact 8-bit data)
//     rx_host_monitor.cfg_ap (config the controller sent to RX) --> RX_CFG_SB
//   rx_host_monitor.ap (data/err the controller took from RX) --> ctrl_model: the next receive
//     read must return it, and status[2:1] must become its err.
//
//   Unwanted side effects are checked too: a request on TX/RX after a status / receive
//   write is an "unexpected actual" in the scoreboard; SVA also checks the cause of each valid.
//
// Testplan mapping (docs/testplan.md):
//   TC_CTRL_01  reset values                                 -> test_reset_values + seq_reset_read
//   TC_CTRL_02  address/write/data latched on the handshake  -> sys_driver junk after handshake + read-back checks
//   TC_CTRL_03  config write/read loop, FF reads back 3F      -> seq_cfg_loop
//   TC_CTRL_04  status read-only + status[0] live tx_ready (D5) -> seq_ro_wo + test_status_live + SVA
//   TC_CTRL_05  transmit write-only reads 0 / receive write ignored -> seq_ro_wo
//   TC_CTRL_06  config write -> one RX config handshake       -> seq_side + RX_CFG_SB
//   TC_CTRL_07  transmit write -> tx_* = current config       -> seq_side + TX_REQ_SB
//   TC_CTRL_08  receive read; status[2:1] updated only then (D6) -> seq_receive
//   TC_CTRL_09  receive read with no data hangs (B2, KNOWN_ISSUE) -> test_b2
//   TC_CTRL_10  back pressure: valid held, payload stable     -> seq_random (RDY_RANDOM) + SVA
//   CR_RST_STATE reset x 6 FSM states                          -> test_reset_in_state
//
// Usage: vsim ... +verbose (print every txn) / +vcd (dump top-level VCD)
//=============================================================================
`include "uart_defs.vh"

module tb_uart_controller;

  import uart_tb_pkg::*;
  import uart_tb_env_pkg::*;
  import tx_agent_pkg::*;
  import rx_agent_pkg::*;
  import sys_agent_pkg::*;

  localparam real CLK_PERIOD = 8.0;   // 125 MHz

  // config register after reset (decision D7: 9600 / 8 bits / none / 1 stop), Table 4 bit layout:
  //   [5:4] parity, [3] stop_bits, [2] data_bits, [1:0] baud
  localparam logic [5:0] CFG_RESET = {PAR_NONE, 1'b0, 1'b1, BAUD_9600};   // = 6'h04

  logic clk = 1'b0;
  logic reset_n = 1'b0;

  always #(CLK_PERIOD/2.0) clk = ~clk;

  //---------------------------------------------------------------------------
  // interfaces + DUT
  //---------------------------------------------------------------------------
  sys_if     sys (.clk(clk), .reset_n(reset_n));
  tx_req_if  txi (.clk(clk), .reset_n(reset_n));
  rx_host_if rxi (.clk(clk), .reset_n(reset_n));

  uart_controller u_dut (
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
    .tx_ready          (txi.tx_ready),
    .tx_valid          (txi.tx_valid),
    .tx_baud_rate      (txi.tx_baud_rate),
    .tx_data_bits      (txi.tx_data_bits),
    .tx_data           (txi.tx_data),
    .tx_stop_bits      (txi.tx_stop_bits),
    .tx_parity         (txi.tx_parity),
    .config_ready      (rxi.config_ready),
    .config_valid      (rxi.config_valid),
    .config_baud_rate  (rxi.config_baud_rate),
    .config_data_bits  (rxi.config_data_bits),
    .config_stop_bits  (rxi.config_stop_bits),
    .config_parity     (rxi.config_parity),
    .rx_ready          (rxi.rx_ready),
    .rx_valid          (rxi.rx_valid),
    .rx_data           (rxi.rx_data),
    .rx_error          (rxi.rx_error)
  );

  // TB-side initial values: system bus idle, mock TX/RX ready, no RX data
  initial begin
    sys.system_valid       = 1'b0;
    sys.system_address     = 2'b00;
    sys.system_write       = 1'b0;
    sys.system_write_data  = 8'h00;
    sys.system_read_ready  = 1'b0;
    txi.tx_ready_o         = 1'b1;
    rxi.config_ready_o     = 1'b1;
    rxi.rx_valid_o         = 1'b0;
    rxi.rx_data_o          = 8'h00;
    rxi.rx_error_o         = 2'b00;
  end


  //===========================================================================
  // Register reference model (predictor + read data check)
  //
  // Input is completed accesses from sys_monitor, not what the sequence meant to send.
  //   write config   : update model; expect one RX config handshake with the low 6 bits
  //   write transmit : expect one TX request handshake, config = current config, data = value
  //   write status / receive : no side effect (one would reach the scoreboard unexpected)
  //   read status    : [7:3] = 0, [2:1] = err of the last receive; [0] is live tx_ready,
  //                    tied to the access cycle, checked by SVA a_status_live, masked here
  //   read config    : {2'b0, config}
  //   read transmit  : 0 (write-only)
  //   read receive   : must equal the data the controller took from RX (rx_host_monitor),
  //                    and status[2:1] becomes its err
  //===========================================================================
  class ctrl_model;
    mailbox #(reg_txn)  acc_mb  = new();
    mailbox #(uart_txn) rxrd_mb = new();
    mailbox #(uart_txn) tx_exp;
    mailbox #(uart_txn) cfg_exp;

    logic [5:0]  cfg;
    logic [1:0]  st_err;
    int unsigned n_checked = 0;
    int unsigned n_bad = 0;

    function new(mailbox #(uart_txn) tx_exp, mailbox #(uart_txn) cfg_exp);
      this.tx_exp  = tx_exp;
      this.cfg_exp = cfg_exp;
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
      while (rxrd_mb.try_get(r)) ;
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

    function void predict(reg_txn a);
      logic [7:0] exp_d;
      logic [7:0] mask = 8'hFF;
      uart_txn    r;
      if (a.write) begin
        case (a.addr)
          ADDR_CONFIG   : begin
                            cfg = a.wdata[5:0];
                            void'(cfg_exp.try_put(cfg_txn(cfg, 8'h00)));
                          end
          ADDR_TRANSMIT : void'(tx_exp.try_put(cfg_txn(cfg, a.wdata)));
          default       : ;
        endcase
        return;
      end
      case (a.addr)
        ADDR_STATUS   : begin exp_d = {5'b0, st_err, 1'b0}; mask = 8'hFE; end
        ADDR_CONFIG   : exp_d = {2'b00, cfg};
        ADDR_TRANSMIT : exp_d = 8'h00;
        default       : begin   // ADDR_RECEIVE
                          if (!rxrd_mb.try_get(r)) begin
                            n_bad++;
                            tb_report::error("CTRL_MODEL", $sformatf(
                              "%s completed but the controller never took a frame from RX",
                              a.convert2string()));
                            return;
                          end
                          exp_d  = r.data;
                          st_err = r.err;
                        end
      endcase
      n_checked++;
      if ((a.rdata & mask) !== (exp_d & mask)) begin
        n_bad++;
        tb_report::error("CTRL_MODEL", $sformatf("%s, expected %h (mask %h)",
                                                 a.convert2string(), exp_d, mask));
      end
      else
        tb_report::info("CTRL_MODEL", $sformatf("OK %s", a.convert2string()), 1);
    endfunction
  endclass


  //===========================================================================
  // coverage (transaction level): subscribes to sys_monitor completed accesses
  //===========================================================================
  class ctrl_coverage;
    mailbox #(reg_txn) acc_mb = new();
    reg_txn a;

    // COV_CT_ACCESS (4 addresses x read/write) + COV_CT_SIDE (3 side-effect accesses)
    covergroup cg_acc;
      cp_addr : coverpoint a.addr;
      cp_wr   : coverpoint a.write;
      x_acc   : cross cp_addr, cp_wr;
      cp_side : coverpoint {a.write, a.addr} {
        bins wr_config   = {3'b101};
        bins wr_transmit = {3'b110};
        bins rd_receive  = {3'b011};
      }
      // request blocked by the previous access (valid waiting while system_ready = 0)
      cp_req_wait : coverpoint a.req_wait { bins none = {0}; bins blocked = {[1:$]}; }
    endgroup

    // COV_CT_STATUS: {tx_ready, rx_error} on status reads
    covergroup cg_status;
      cp_txr : coverpoint a.rdata[0];
      cp_err : coverpoint a.rdata[2:1] {
        bins none = {ERR_NONE}; bins parity = {ERR_PARITY}; bins stop = {ERR_STOP};
        bins rsvd = {ERR_RSVD};
      }
      x_st   : cross cp_txr, cp_err { ignore_bins no_rsvd = binsof(cp_err.rsvd); }
    endgroup

    // config write values: 64 legal combinations + nonzero top 2 bits (FT_CT_03)
    covergroup cg_cfgw;
      cp_val : coverpoint a.wdata[5:0];
      cp_hi  : coverpoint a.wdata[7:6] { bins zero = {0}; bins nonzero = {[1:3]}; }
    endgroup

    function new();
      cg_acc = new(); cg_status = new(); cg_cfgw = new();
    endfunction

    task run();
      forever begin
        acc_mb.get(a);
        cg_acc.sample();
        if (!a.write && a.addr == ADDR_STATUS) cg_status.sample();
        if (a.write && a.addr == ADDR_CONFIG)  cg_cfgw.sample();
      end
    endtask

    function void flush();
      reg_txn x;
      while (acc_mb.try_get(x)) ;
    endfunction
  endclass


  //===========================================================================
  // env
  //===========================================================================
  class ctrl_env;
    mailbox #(reg_txn)  sys_seq_mb = new();
    mailbox #(uart_txn) frame_mb   = new();

    sys_driver         sys_drv;
    sys_monitor        sys_mon;
    tx_ready_responder tx_rsp;
    tx_req_monitor     tx_mon;
    rx_mock_device     rx_mock;
    rx_host_monitor    rx_mon;
    uart_scoreboard    tx_sb;
    uart_scoreboard    cfg_sb;
    ctrl_model         model;
    ctrl_coverage      cov;

    virtual sys_if     svif;
    process            procs[$];

    function new(virtual sys_if svif, virtual tx_req_if tvif, virtual rx_host_if rvif);
      this.svif = svif;
      sys_drv = new(svif, sys_seq_mb);
      sys_mon = new(svif);
      tx_rsp  = new(tvif);
      tx_mon  = new(tvif);
      rx_mock = new(rvif, frame_mb);
      rx_mon  = new(rvif);
      rx_mon.allow_rsvd_err = 1;          // mock sends 11 on purpose; checks controller pass-through
      tx_sb   = new("TX_REQ_SB");
      tx_sb.exact_data = 1;               // tx_data is the raw 8 bits, not masked in 7-bit mode
      cfg_sb  = new("RX_CFG_SB");
      model   = new(tx_sb.exp_mb, cfg_sb.exp_mb);
      cov     = new();
      sys_mon.ap.connect(model.acc_mb);
      sys_mon.ap.connect(cov.acc_mb);
      tx_mon.ap.connect(tx_sb.act_mb);
      rx_mon.cfg_ap.connect(cfg_sb.act_mb);
      rx_mon.ap.connect(model.rxrd_mb);
    endfunction

    task start();
      fork
        begin procs.push_back(process::self()); sys_drv.run(); end
        begin procs.push_back(process::self()); sys_mon.run(); end
        begin procs.push_back(process::self()); tx_rsp.run();  end
        begin procs.push_back(process::self()); tx_mon.run();  end
        begin procs.push_back(process::self()); rx_mock.run(); end
        begin procs.push_back(process::self()); rx_mon.run();  end
        begin procs.push_back(process::self()); tx_sb.run();   end
        begin procs.push_back(process::self()); cfg_sb.run();  end
        begin procs.push_back(process::self()); model.run();   end
        begin procs.push_back(process::self()); cov.run();     end
      join_none
      #0;
    endtask

    // Pins back to idle (direct assign). Called again during reset: a killed process may
    // have scheduled a clocking-block drive before the kill that lands after it.
    function void idle_bus();
      sys_drv.idle_bus();
      tx_rsp.idle_bus();
      rx_mock.idle_bus();
    endfunction

    function void stop();
      reg_txn  r;
      uart_txn u;
      foreach (procs[i]) procs[i].kill();
      procs.delete();
      idle_bus();
      while (sys_seq_mb.try_get(r)) ;
      while (frame_mb.try_get(u)) ;
      tx_sb.flush();
      cfg_sb.flush();
      model.flush();
      model.reset();
      cov.flush();
      rx_mon.reset_cfg();
      rx_mock.reset_cfg();
    endfunction

    function bit quiet();
      return sys_drv.idle() && frame_mb.num() == 0 && !rx_mock.busy &&
             tx_sb.pending() == 0 && cfg_sb.pending() == 0 && model.acc_mb.num() == 0;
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
      wait_drain(ok, 200_000);
      if (!ok)
        tb_report::error("ENV", $sformatf(
          "drain timeout: sys_drv idle=%0b, frames queued=%0d, mock busy=%0b, tx exp=%0d, cfg exp=%0d",
          sys_drv.idle(), frame_mb.num(), rx_mock.busy, tx_sb.pending(), cfg_sb.pending()));
    endtask
  endclass


  //===========================================================================
  // sequences
  //===========================================================================
  virtual class ctrl_seq_base;
    ctrl_env     env;
    string       name;
    int unsigned n_items = 0;

    function new(ctrl_env env, string name);
      this.env = env; this.name = name;
    endfunction

    // gap / rd_lat < 0: use reg_txn's random distribution
    task wr(addr_e a, logic [7:0] d, int gap = -1);
      reg_txn t = new();
      void'(t.randomize() with { addr == a; write == 1'b1; wdata == d; });
      if (gap >= 0) t.gap = gap;
      env.sys_seq_mb.put(t);
      n_items++;
    endtask

    task rd(addr_e a, int rd_lat = -1, int gap = -1);
      reg_txn t = new();
      void'(t.randomize() with { addr == a; write == 1'b0; });
      if (rd_lat >= 0) t.rd_lat = rd_lat;
      if (gap >= 0)    t.gap    = gap;
      env.sys_seq_mb.put(t);
      n_items++;
    endtask

    // give the mock receiver one frame (one per receive read, in order)
    //   gap = 0: valid before rx_ready; gap > 0: rx_ready first, valid gap cycles later
    task push_frame(logic [7:0] d, rx_err_e e, int unsigned gap = 0);
      uart_txn f = new();
      f.data = d; f.err = e; f.gap = gap;
      env.frame_mb.put(f);
    endtask

    static function int unsigned rand_frame_gap();
      randcase
        3 : return 0;
        1 : return 1;
        2 : return $urandom_range(2, 5);
        1 : return $urandom_range(6, 10);
      endcase
    endfunction

    static function rx_err_e rand_err();
      randcase
        4 : return ERR_NONE;
        2 : return ERR_PARITY;
        2 : return ERR_STOP;
        1 : return ERR_RSVD;
      endcase
    endfunction

    pure virtual task body();
  endclass

  // TC_CTRL_01 read-back part: status / config / transmit after reset
  class seq_reset_read extends ctrl_seq_base;
    function new(ctrl_env env); super.new(env, "reset_read"); endfunction
    task body();
      rd(ADDR_STATUS, 0, 1);       // {0, err=00, tx_ready=1}
      rd(ADDR_CONFIG, 0, 1);       // 6'h04 (D7)
      rd(ADDR_TRANSMIT, 0, 1);     // 0
    endtask
  endclass

  // TC_CTRL_03: write/read all 64 legal config values; top 2 bits random, must read back 0
  class seq_cfg_loop extends ctrl_seq_base;
    function new(ctrl_env env); super.new(env, "cfg_loop"); endfunction
    task body();
      logic [5:0] v;
      for (int i = 0; i < 64; i++) begin
        v = i;
        wr(ADDR_CONFIG, {2'($urandom), v});
        rd(ADDR_CONFIG);
      end
      wr(ADDR_CONFIG, 8'hFF);      // spec p18: reads back 8'h3F
      rd(ADDR_CONFIG);
      wr(ADDR_CONFIG, 8'hC0);      // top bits 1, low bits 0 -> reads back 0
      rd(ADDR_CONFIG);
    endtask
  endclass

  // TC_CTRL_04/05: read-only / write-only registers
  class seq_ro_wo extends ctrl_seq_base;
    function new(ctrl_env env); super.new(env, "ro_wo"); endfunction
    task body();
      logic [7:0] vals[4] = '{8'hFF, 8'h00, 8'hA5, 8'h5A};
      wr(ADDR_CONFIG, 8'h2B);
      foreach (vals[i]) begin
        wr(ADDR_STATUS, vals[i]);  // no side effect
        rd(ADDR_STATUS);
        wr(ADDR_RECEIVE, vals[i]); // ignored: no RX fetch, config unchanged
        rd(ADDR_CONFIG);
        rd(ADDR_STATUS);
        wr(ADDR_TRANSMIT, vals[i]);// write-only: reads back 0
        rd(ADDR_TRANSMIT);
      end
    endtask
  endclass

  // TC_CTRL_06/07: config / transmit write side effects (testplan steps A/B + random mix)
  class seq_side extends ctrl_seq_base;
    function new(ctrl_env env); super.new(env, "side_effects"); endfunction
    task body();
      // A = 9600 / 7 bit / odd / 2 stop ; B = 115200 / 8 bit / even / 1 stop
      logic [5:0] cfg_a = {PAR_ODD,  1'b1, 1'b0, BAUD_9600};
      logic [5:0] cfg_b = {PAR_EVEN, 1'b0, 1'b1, BAUD_115200};
      wr(ADDR_CONFIG, cfg_a);
      wr(ADDR_TRANSMIT, 8'h5A);    // tx_* must be config A
      wr(ADDR_CONFIG, cfg_b);
      wr(ADDR_TRANSMIT, 8'hA5);    // tx_* must be config B
      wr(ADDR_CONFIG, cfg_a);
      wr(ADDR_TRANSMIT, 8'hFF);    // in 7-bit config tx_data is still FF (TX drops bit 7)
      repeat (30) begin
        if ($urandom_range(0, 1)) wr(ADDR_CONFIG, 8'($urandom));
        repeat ($urandom_range(1, 3)) wr(ADDR_TRANSMIT, 8'($urandom));
      end
    endtask
  endclass

  // TC_CTRL_08: receive reads; status[2:1] updated only on a fetch (D6)
  class seq_receive extends ctrl_seq_base;
    function new(ctrl_env env); super.new(env, "receive"); endfunction
    task body();
      rx_err_e errs[4] = '{ERR_PARITY, ERR_STOP, ERR_RSVD, ERR_NONE};
      foreach (errs[i])
        for (int g = 0; g < 2; g++) begin
          push_frame(8'($urandom), errs[i], g ? $urandom_range(1, 10) : 0);
          rd(ADDR_RECEIVE);
          rd(ADDR_STATUS);                       // err now in status
          wr(ADDR_CONFIG, 8'($urandom));         // config / transmit writes leave status[2:1]
          wr(ADDR_TRANSMIT, 8'($urandom));
          rd(ADDR_STATUS);
        end
      // frames per config: in 7-bit mode the mock outputs bit 7 = 0, controller forwards as is
      wr(ADDR_CONFIG, {PAR_NONE, 1'b0, 1'b0, BAUD_115200});
      repeat (4) begin
        push_frame(8'h80 | 8'($urandom), ERR_NONE, rand_frame_gap());
        rd(ADDR_RECEIVE);
      end
      wr(ADDR_CONFIG, CFG_RESET);
    endtask
  endclass

  // random mixed accesses (main body of TC_CTRL_02 / TC_CTRL_10)
  class seq_random extends ctrl_seq_base;
    int unsigned n;
    function new(ctrl_env env, int unsigned n = 300, string name = "random");
      super.new(env, name);
      this.n = n;
    endfunction
    task body();
      reg_txn t;
      repeat (n) begin
        t = new();
        void'(t.randomize());
        if (!t.write && t.addr == ADDR_RECEIVE)
          push_frame(8'($urandom), rand_err(), rand_frame_gap());
        env.sys_seq_mb.put(t);
        n_items++;
      end
    endtask
  endclass


  //===========================================================================
  // env / test helpers
  //===========================================================================
  ctrl_env env;

  task automatic run_seq(ctrl_seq_base s);
    int unsigned e0 = tb_report::errors;
    s.body();
    env.drain();
    $display("  %-16s %4d accesses   errors %0d", s.name, s.n_items, tb_report::errors - e0);
  endtask

  // system bus hang watchdog: error if system_ready stays 0 for more than ready_timeout cycles.
  // Normal accesses wait at most a few dozen (far-end delay up to 12 + busy); only B2
  // waits forever, and that test disables it (ready_timeout = 0).
  int unsigned ready_timeout = 5000;
  int unsigned ready_low = 0;
  always @(posedge clk) begin
    if (!reset_n || sys.system_ready === 1'b1) ready_low = 0;
    else begin
      ready_low++;
      if (ready_timeout != 0 && ready_low == ready_timeout)
        tb_report::error("SYS_HANG", $sformatf("system_ready stuck low for %0d cycles", ready_timeout));
    end
  end


  //===========================================================================
  // SVA (cycle-level checks; transaction-level ones are in the model / scoreboard)
  //===========================================================================
  wire sys_hs = sys.system_valid && sys.system_ready;
  wire rxd_hs = rxi.rx_ready && rxi.rx_valid;
  wire rd_status  = sys_hs && !sys.system_write && sys.system_address == ADDR_STATUS;

  // reset: system_ready = 1, all master valids / rx_ready = 0 (TC_CTRL_01)
  a_rst : assert property (@(posedge clk) !reset_n |=>
                           sys.system_ready && !sys.system_read_valid && !txi.tx_valid &&
                           !rxi.config_valid && !rxi.rx_ready)
    else tb_report::error("SVA", "a_rst: outputs not at reset values");

  // one access at a time: system_ready must be 0 the cycle after a handshake
  a_single : assert property (@(posedge clk) disable iff (!reset_n) sys_hs |=> !sys.system_ready)
    else tb_report::error("SVA", "a_single: system_ready still high after a handshake");

  // master valid held until handshake with stable payload (FT_CT_13 / ready-valid rule)
  a_rdv_hold : assert property (@(posedge clk) disable iff (!reset_n)
                 sys.system_read_valid && !sys.system_read_ready |=>
                 sys.system_read_valid && $stable(sys.system_read_data))
    else tb_report::error("SVA", "a_rdv_hold: read return valid/data not held");
  a_txv_hold : assert property (@(posedge clk) disable iff (!reset_n)
                 txi.tx_valid && !txi.tx_ready |=> txi.tx_valid &&
                 $stable({txi.tx_baud_rate, txi.tx_data_bits, txi.tx_stop_bits, txi.tx_parity, txi.tx_data}))
    else tb_report::error("SVA", "a_txv_hold: tx_valid/tx_* not held");
  a_cfgv_hold : assert property (@(posedge clk) disable iff (!reset_n)
                 rxi.config_valid && !rxi.config_ready |=> rxi.config_valid &&
                 $stable({rxi.config_baud_rate, rxi.config_data_bits, rxi.config_stop_bits, rxi.config_parity}))
    else tb_report::error("SVA", "a_cfgv_hold: config_valid/config_* not held");
  a_rxr_hold : assert property (@(posedge clk) disable iff (!reset_n)
                 rxi.rx_ready && !rxi.rx_valid |=> rxi.rx_ready)
    else tb_report::error("SVA", "a_rxr_hold: rx_ready dropped before data arrived");

  // status[0] is live tx_ready (D5): handshake at E, DECODE builds read data at E+1 (from
  // tx_ready sampled at E+1), read_data visible at E+2. A latched value or another signal fails when tx_ready changes.
  a_status_live : assert property (@(posedge clk) disable iff (!reset_n)
                    rd_status |=> ##1 (sys.system_read_valid && sys.system_read_data[0] == $past(txi.tx_ready)))
    else tb_report::error("SVA", "a_status_live: status[0] is not the live tx_ready");

  // cause of each valid: only its own access may trigger it (RO writes / other reads have no side effect)
  //   handshake at E, DECODE raises valid at E+1 -> rising edge sampled at E+2, hence $past(..., 2)
  a_tx_cause  : assert property (@(posedge clk) disable iff (!reset_n)
                  $rose(txi.tx_valid) |-> $past(sys_hs && sys.system_write && sys.system_address == ADDR_TRANSMIT, 2))
    else tb_report::error("SVA", "a_tx_cause: tx_valid rose without a transmit write");
  a_cfg_cause : assert property (@(posedge clk) disable iff (!reset_n)
                  $rose(rxi.config_valid) |-> $past(sys_hs && sys.system_write && sys.system_address == ADDR_CONFIG, 2))
    else tb_report::error("SVA", "a_cfg_cause: config_valid rose without a config write");
  a_rxr_cause : assert property (@(posedge clk) disable iff (!reset_n)
                  $rose(rxi.rx_ready) |-> $past(sys_hs && !sys.system_write && sys.system_address == ADDR_RECEIVE, 2))
    else tb_report::error("SVA", "a_rxr_cause: rx_ready rose without a receive read");
  a_rdv_cause : assert property (@(posedge clk) disable iff (!reset_n)
                  $rose(sys.system_read_valid) |->
                  $past(sys_hs && !sys.system_write && sys.system_address != ADDR_RECEIVE, 2) || $past(rxd_hs, 1))
    else tb_report::error("SVA", "a_rdv_cause: read return without a matching read");

  a_known : assert property (@(posedge clk) disable iff (!reset_n)
              !$isunknown({sys.system_ready, sys.system_read_valid, txi.tx_valid, rxi.config_valid, rxi.rx_ready}))
    else tb_report::error("SVA", "a_known: X/Z on a handshake output");


  //===========================================================================
  // pin-level coverage: far-end back-pressure cycles per channel (COV_CT_BP) + FSM state at reset
  //   RD / TX / CFG: controller is master, count cycles valid waits for ready
  //   RX           : controller drives ready, count cycles rx_ready waits for rx_valid
  //===========================================================================
  typedef enum { CH_RD, CH_TX, CH_CFG, CH_RX } ch_e;

  covergroup cg_bp with function sample(ch_e ch, int unsigned lat);
    cp_ch  : coverpoint ch;
    cp_lat : coverpoint lat { bins l0 = {0}; bins l1 = {1}; bins l2_5 = {[2:5]}; bins l6p = {[6:$]}; }
    x_bp   : cross cp_ch, cp_lat;
  endgroup
  cg_bp cov_bp = new();

  covergroup cg_rst with function sample(logic [2:0] st);
    cp_state : coverpoint st { bins s[] = {[0:5]}; }
  endgroup
  cg_rst cov_rst = new();

  int unsigned w_rd = 0, w_tx = 0, w_cfg = 0, w_rx = 0;
  always @(posedge clk) begin
    if (!reset_n) begin
      w_rd = 0; w_tx = 0; w_cfg = 0; w_rx = 0;
    end
    else begin
      if (sys.system_read_valid && sys.system_read_ready) begin cov_bp.sample(CH_RD, w_rd); w_rd = 0; end
      else if (sys.system_read_valid) w_rd++;
      if (txi.tx_valid && txi.tx_ready) begin cov_bp.sample(CH_TX, w_tx); w_tx = 0; end
      else if (txi.tx_valid) w_tx++;
      if (rxi.config_valid && rxi.config_ready) begin cov_bp.sample(CH_CFG, w_cfg); w_cfg = 0; end
      else if (rxi.config_valid) w_cfg++;
      if (rxi.rx_ready && rxi.rx_valid) begin cov_bp.sample(CH_RX, w_rx); w_rx = 0; end
      else if (rxi.rx_ready) w_rx++;
    end
  end


  //===========================================================================
  // directed tests
  //===========================================================================
  // TC_CTRL_01: outputs during / after reset (env not started yet, check pins directly)
  task automatic test_reset_values();
    int unsigned e0 = tb_report::errors;
    reset_n = 1'b0;
    repeat (5) @(posedge clk);
    #1 reset_n = 1'b1;
    repeat (2) @(posedge clk);
    #1;
    if (sys.system_ready !== 1'b1)      tb_report::error("TC01", "system_ready != 1 after reset");
    if (sys.system_read_valid !== 1'b0) tb_report::error("TC01", "system_read_valid != 0 after reset");
    if (txi.tx_valid !== 1'b0)          tb_report::error("TC01", "tx_valid != 0 after reset");
    if (rxi.config_valid !== 1'b0)      tb_report::error("TC01", "config_valid != 0 after reset");
    if (rxi.rx_ready !== 1'b0)          tb_report::error("TC01", "rx_ready != 0 after reset");
    $display("  %-16s system_ready=%b read_valid=%b tx_valid=%b config_valid=%b rx_ready=%b   errors %0d",
             "reset_values", sys.system_ready, sys.system_read_valid, txi.tx_valid,
             rxi.config_valid, rxi.rx_ready, tb_report::errors - e0);
  endtask

  // one-shot small sequences (for directed tests)
  class seq_inline extends ctrl_seq_base;
    function new(ctrl_env env, string name = "inline"); super.new(env, name); endfunction
    task body(); endtask
  endclass

  // TC_CTRL_04 (D5): status[0] is live tx_ready; also fills the 2 x 3 COV_CT_STATUS grid
  //   tx_ready is set by the test (RDY_MANUAL) with no transmit writes, so it only models TX busy/idle
  task automatic test_status_live();
    int unsigned e0 = tb_report::errors;
    seq_inline   s = new(env);
    rx_err_e     errs[3] = '{ERR_NONE, ERR_PARITY, ERR_STOP};
    foreach (errs[i]) begin
      s.push_frame(8'($urandom), errs[i]);
      s.rd(ADDR_RECEIVE);
      env.drain();
      for (int v = 0; v < 2; v++) begin
        env.tx_rsp.gen.manual_val = v[0];
        env.tx_rsp.gen.set_mode(RDY_MANUAL);
        repeat (3) @(posedge clk);
        s.rd(ADDR_STATUS);
        env.drain();
        if (env.sys_mon.last_rd == null || env.sys_mon.last_rd.addr != ADDR_STATUS)
          tb_report::error("TC04", "status read did not complete");
        else if (env.sys_mon.last_rd.rdata[0] !== v[0] || env.sys_mon.last_rd.rdata[2:1] !== errs[i])
          tb_report::error("TC04", $sformatf("status = %h with tx_ready = %0d, err = %s",
                                             env.sys_mon.last_rd.rdata, v, errs[i].name()));
      end
    end
    // tx_ready toggles while the request is queued: the status read uses that cycle's value (SVA a_status_live)
    repeat (20) begin
      env.tx_rsp.gen.manual_val = $urandom_range(0, 1);
      s.rd(ADDR_STATUS, -1, 0);
      repeat ($urandom_range(1, 4)) @(posedge clk);
    end
    env.drain();
    env.tx_rsp.gen.set_mode(RDY_ALWAYS);
    repeat (2) @(posedge clk);
    $display("  %-16s errors %0d", "status_live", tb_report::errors - e0);
  endtask

  // TC_CTRL_09 / known issue B2: receive read with no data, controller waits forever
  task automatic test_b2();
    int unsigned e0 = tb_report::errors;
    seq_inline   s = new(env);
    int unsigned low = 0;
    bit          ok;
    ready_timeout = 0;                               // hanging here is expected
    s.rd(ADDR_RECEIVE);
    while (sys.system_ready !== 1'b0) @(posedge clk);
    repeat (2000) begin
      @(posedge clk);
      if (sys.system_ready === 1'b0 && rxi.rx_ready === 1'b1) low++;
    end
    if (low == 2000)
      $display("  KNOWN_ISSUE: B2 -- receive read with no RX data: system_ready held low for %0d cycles (no timeout)", low);
    else
      tb_report::error("B2", $sformatf("expected the controller to block, system_ready low for only %0d cycles", low));
    // once data arrives it must complete and later accesses are unaffected
    s.push_frame(8'h3C, ERR_STOP, 0);
    s.rd(ADDR_STATUS);
    env.wait_drain(ok, 10_000);
    if (!ok) tb_report::error("B2", "controller did not recover after the frame arrived");
    ready_timeout = 5000;
    $display("  %-16s errors %0d", "b2_no_data", tb_report::errors - e0);
  endtask

  // CR_RST_STATE: reset in each of the 6 FSM states
  //   after reset: outputs back to reset values (SVA a_rst), config reads 6'h04, status err = 0,
  //   and all three side-effect accesses complete.
  task automatic test_reset_in_state(logic [2:0] target, string sname);
    int unsigned e0 = tb_report::errors;
    int unsigned n = 0;
    seq_inline   s = new(env);
    case (target)
      3'd1 : s.wr(ADDR_CONFIG, 8'h3F, 0);                                  // DECODE
      3'd2 : begin env.rx_mock.cfg_gen.manual_val = 0;                      // CFG_WAIT
                   env.rx_mock.cfg_gen.set_mode(RDY_MANUAL);
                   s.wr(ADDR_CONFIG, 8'h2E); end
      3'd3 : begin env.tx_rsp.gen.manual_val = 0;                           // TX_WAIT
                   env.tx_rsp.gen.set_mode(RDY_MANUAL);
                   s.wr(ADDR_TRANSMIT, 8'h77); end
      3'd4 : s.rd(ADDR_RECEIVE);                                            // RX_WAIT (no data)
      3'd5 : s.rd(ADDR_CONFIG, 12);                                         // RD_RESP (12-cycle back pressure)
      default : ;
    endcase
    if (target != 3'd0) begin
      while (u_dut.state !== target) begin
        @(posedge clk); #1;
        if (++n > 1000) begin
          tb_report::error("RST", $sformatf("FSM never reached %s", sname));
          break;
        end
      end
    end
    cov_rst.sample(u_dut.state);
    env.stop();
    reset_n = 1'b0;
    repeat (3) @(posedge clk);
    env.rx_mock.cfg_gen.set_mode(RDY_ALWAYS);
    env.tx_rsp.gen.set_mode(RDY_ALWAYS);
    env.idle_bus();
    #1 reset_n = 1'b1;
    @(posedge clk); #1;
    if (sys.system_ready !== 1'b1 || txi.tx_valid !== 1'b0 || rxi.config_valid !== 1'b0 ||
        rxi.rx_ready !== 1'b0 || sys.system_read_valid !== 1'b0)
      tb_report::error("RST", $sformatf("%s: outputs not at reset values after reset", sname));
    env.start();
    s.rd(ADDR_CONFIG);                       // 6'h04
    s.rd(ADDR_STATUS);                       // err = 00
    s.push_frame(8'($urandom), ERR_PARITY, 2);
    s.rd(ADDR_RECEIVE);
    s.wr(ADDR_CONFIG, 8'($urandom));
    s.wr(ADDR_TRANSMIT, 8'($urandom));
    s.rd(ADDR_STATUS);
    env.drain();
    $display("  reset in %-9s errors %0d", sname, tb_report::errors - e0);
  endtask


  //===========================================================================
  // main flow
  //===========================================================================
  initial begin
    seq_reset_read s_rst;
    seq_cfg_loop   s_cfg;
    seq_ro_wo      s_ro;
    seq_side       s_side;
    seq_receive    s_rcv;
    seq_random     s_rand;

    if ($test$plusargs("verbose")) tb_report::verbose = 1;
    tb_report::tb_name    = "tb_uart_controller";
    tb_report::max_errors = 500;
    $display("=== tb_uart_controller start ===");

    env = new(sys, txi, rxi);

    $display("--- TC_CTRL_01: reset values ---");
    test_reset_values();
    env.start();

    $display("--- sequences (tx_ready / config_ready tied high, spec p20) ---");
    s_rst  = new(env);  run_seq(s_rst);              // TC_CTRL_01
    s_cfg  = new(env);  run_seq(s_cfg);              // TC_CTRL_03
    s_ro   = new(env);  run_seq(s_ro);               // TC_CTRL_04/05
    s_side = new(env);  run_seq(s_side);             // TC_CTRL_06/07
    s_rcv  = new(env);  run_seq(s_rcv);              // TC_CTRL_08
    s_rand = new(env, 300, "random_tied");  run_seq(s_rand);

    $display("--- back pressure (random ready latency + busy on TX / RX config) ---");
    env.tx_rsp.gen.busy_max = 20;
    env.tx_rsp.gen.set_mode(RDY_RANDOM);
    env.rx_mock.cfg_gen.busy_max = 20;
    env.rx_mock.cfg_gen.set_mode(RDY_RANDOM);
    s_side = new(env);  run_seq(s_side);             // TC_CTRL_07 under back pressure
    s_rcv  = new(env);  run_seq(s_rcv);
    s_rand = new(env, 600, "random_bp");    run_seq(s_rand);   // TC_CTRL_10
    env.tx_rsp.gen.set_mode(RDY_ALWAYS);
    env.rx_mock.cfg_gen.set_mode(RDY_ALWAYS);

    $display("--- directed ---");
    test_status_live();                              // TC_CTRL_04 / D5
    test_b2();                                       // TC_CTRL_09 / B2

    $display("--- reset in each FSM state ---");
    test_reset_in_state(3'd0, "IDLE");
    test_reset_in_state(3'd1, "DECODE");
    test_reset_in_state(3'd2, "CFG_WAIT");
    test_reset_in_state(3'd3, "TX_WAIT");
    test_reset_in_state(3'd4, "RX_WAIT");
    test_reset_in_state(3'd5, "RD_RESP");

    $display("--- summary ---");
    env.tx_sb.report();
    env.cfg_sb.report();
    if (env.model.rxrd_mb.num() != 0)
      tb_report::error("CTRL_MODEL", $sformatf("%0d RX read handshake(s) not explained by a receive read",
                                               env.model.rxrd_mb.num()));
    $display("  [CTRL_MODEL] read data checked = %0d, bad = %0d", env.model.n_checked, env.model.n_bad);
    $display("  [SYS_MON] writes = %0d, reads = %0d", env.sys_mon.n_wr, env.sys_mon.n_rd);
    $display("  [RX_MOCK] frames delivered = %0d, config handshakes = %0d", env.rx_mock.n_frames, env.rx_mock.n_cfg);
    $display("--- coverage ---");
    $display("  COV_CT_ACCESS (8) : %5.1f %%", env.cov.cg_acc.x_acc.get_coverage());
    $display("  COV_CT_SIDE       : %5.1f %%", env.cov.cg_acc.cp_side.get_coverage());
    $display("  req blocked       : %5.1f %%", env.cov.cg_acc.cp_req_wait.get_coverage());
    $display("  COV_CT_STATUS (6) : %5.1f %%", env.cov.cg_status.x_st.get_coverage());
    $display("  status err 11     : %5.1f %%", env.cov.cg_status.cp_err.get_coverage());
    $display("  config values (64): %5.1f %%", env.cov.cg_cfgw.cp_val.get_coverage());
    $display("  config hi bits    : %5.1f %%", env.cov.cg_cfgw.cp_hi.get_coverage());
    $display("  COV_CT_BP (4 x 4) : %5.1f %%", cov_bp.x_bp.get_coverage());
    $display("  CR_RST_STATE      : %5.1f %%", cov_rst.cp_state.get_coverage());

    $display("=== tb_uart_controller done, errors = %0d ===", tb_report::errors);
    $finish;
  end

  initial begin
    #100ms;
    tb_report::error("WATCHDOG", "TIMEOUT");
    $display("=== tb_uart_controller done, errors = %0d (TIMEOUT) ===", tb_report::errors);
    $finish;
  end

  initial begin
    if ($test$plusargs("vcd")) begin
      $dumpfile("tb_uart_controller.vcd");
      $dumpvars(1, tb_uart_controller);
    end
  end

endmodule
