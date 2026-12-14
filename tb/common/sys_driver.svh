//=============================================================================
// sys_driver -- system interface master: issues register accesses and drives
//               the read response ready (spec p20 "Register Access Task",
//               like uvm_driver)
//
// Two processes:
//   req_loop : takes reg_txn from seq_mb, drives system_valid / address /
//              write / write_data until the system_ready handshake. Valid
//              stays high for back-to-back (next gap = 0). When valid drops,
//              address / write / write_data get random junk, so a DUT that
//              does not latch on the handshake (FT_CT_02) latches junk.
//   rsp_loop : one read response per accepted read; system_read_ready per
//              rd_lat (0 = high early; >0 = rd_lat cycles after valid).
//
// Read data is sampled by sys_monitor; the driver ignores it.
//=============================================================================
class sys_driver;

  virtual sys_if      vif;
  mailbox #(reg_txn)  seq_mb;
  mailbox #(reg_txn)  rsp_q = new();

  bit                 req_busy = 0;
  bit                 rsp_busy = 0;
  // Accepted reads whose response has not handshaken yet.
  //   rsp_q.num() + rsp_busy is not enough: when rsp_loop is blocked in get,
  //   put hands the item over directly, num() stays 0 and rsp_busy is set only
  //   when rsp_loop runs -- idle() would falsely report idle in between
  //   (tb_uart_top B6 then read a stale last_rd). This count is incremented
  //   before put and decremented after the response handshake: no window.
  int unsigned        n_rsp_pending = 0;
  int unsigned        n_sent = 0;

  function new(virtual sys_if vif, mailbox #(reg_txn) seq_mb);
    this.vif    = vif;
    this.seq_mb = seq_mb;
  endfunction

  function bit idle();
    return seq_mb.num() == 0 && !req_busy && n_rsp_pending == 0;
  endfunction

  function void idle_bus();
    reg_txn t;
    vif.system_valid      = 1'b0;
    vif.system_read_ready = 1'b0;
    while (rsp_q.try_get(t)) ;
    req_busy      = 0;
    rsp_busy      = 0;
    n_rsp_pending = 0;
  endfunction

  task run();
    fork
      req_loop();
      rsp_loop();
    join
  endtask

  // Edge alignment as in tx_req_driver (a blocking-get txn waits for an edge first)
  task req_loop();
    reg_txn t, nxt;
    bit     on_edge = 0;
    vif.drv_cb.system_valid <= 1'b0;
    forever begin
      if (!(on_edge && seq_mb.try_get(t))) begin
        seq_mb.get(t);
        on_edge = 0;
      end
      req_busy = 1;
      if (!on_edge) @(vif.drv_cb);
      if (t.gap > 0) begin
        vif.drv_cb.system_valid <= 1'b0;
        repeat (t.gap) @(vif.drv_cb);
      end
      vif.drv_cb.system_address    <= t.addr;
      vif.drv_cb.system_write      <= t.write;
      vif.drv_cb.system_write_data <= t.wdata;
      vif.drv_cb.system_valid      <= 1'b1;
      do @(vif.drv_cb); while (vif.drv_cb.system_ready !== 1'b1);   // handshake on this edge
      if (!t.write) begin
        n_rsp_pending++;
        rsp_q.put(t);
      end
      n_sent++;
      tb_report::info("SYS_DRV", $sformatf("accepted %s", t.convert2string()), 2);
      if (!(seq_mb.try_peek(nxt) && nxt.gap == 0)) begin
        vif.drv_cb.system_valid      <= 1'b0;
        vif.drv_cb.system_address    <= 2'($urandom);
        vif.drv_cb.system_write      <= 1'($urandom);
        vif.drv_cb.system_write_data <= 8'($urandom);
      end
      on_edge  = 1;
      req_busy = 0;
    end
  endtask

  task rsp_loop();
    reg_txn t;
    vif.drv_cb.system_read_ready <= 1'b0;
    forever begin
      rsp_q.get(t);
      rsp_busy = 1;
      if (t.rd_lat == 0) begin
        vif.drv_cb.system_read_ready <= 1'b1;
        do @(vif.drv_cb); while (vif.drv_cb.system_read_valid !== 1'b1);   // handshake on this edge
      end
      else begin
        vif.drv_cb.system_read_ready <= 1'b0;
        do @(vif.drv_cb); while (vif.drv_cb.system_read_valid !== 1'b1);   // E0: valid first sampled
        repeat (t.rd_lat - 1) @(vif.drv_cb);
        vif.drv_cb.system_read_ready <= 1'b1;
        @(vif.drv_cb);                                                       // E_lat: handshake
      end
      vif.drv_cb.system_read_ready <= 1'b0;
      n_rsp_pending--;
      rsp_busy = 0;
    end
  endtask

endclass
