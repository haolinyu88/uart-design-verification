//=============================================================================
// sys_monitor -- rebuilds completed register accesses from the system
//                interface pins (like uvm_monitor)
//
//   write: complete on the request handshake (writes have no response),
//          ap.write() at once
//   read : record the request at the handshake, fill rdata on the matching
//          response handshake, then ap.write(). The controller handles one
//          access at a time, so responses come in request order.
//
// Protocol checks on the DUT's read response channel (FT_CT_12 / FT_CT_13):
//   - system_read_valid must not drop, and system_read_data must not change,
//     before the handshake
//   - no system_read_valid without an outstanding read
//=============================================================================
class sys_monitor;

  virtual sys_if vif;
  reg_fanout     ap = new();

  int unsigned   n_wr = 0;
  int unsigned   n_rd = 0;
  reg_txn        last;       // most recent completed access (read or write)
  reg_txn        last_rd;    // most recent completed read

  function new(virtual sys_if vif);
    this.vif = vif;
  endfunction

  task run();
    reg_txn      pend_rd[$];
    reg_txn      t;
    int unsigned req_wait = 0, rd_wait = 0;
    bit          rv_pend = 0;
    logic [7:0]  rv_data;
    forever begin
      @(vif.mon_cb);
      if (!vif.mon_cb.reset_n) begin
        pend_rd.delete(); req_wait = 0; rd_wait = 0; rv_pend = 0;
        continue;
      end

      //---- read response channel ----
      if (rv_pend) begin
        if (vif.mon_cb.system_read_valid !== 1'b1)
          tb_report::error("SYS_MON", "system_read_valid dropped before the read handshake");
        else if (vif.mon_cb.system_read_data !== rv_data)
          tb_report::error("SYS_MON", $sformatf("system_read_data changed %h -> %h while waiting for read_ready",
                                                rv_data, vif.mon_cb.system_read_data));
      end
      // report a stray valid only on its first cycle (it may stay high)
      if (vif.mon_cb.system_read_valid === 1'b1 && pend_rd.size() == 0 && !rv_pend)
        tb_report::error("SYS_MON", "system_read_valid with no read request outstanding");

      if (vif.mon_cb.system_read_valid === 1'b1 && vif.mon_cb.system_read_ready === 1'b1) begin
        if (pend_rd.size() != 0) begin
          t         = pend_rd.pop_front();
          t.rdata   = vif.mon_cb.system_read_data;
          t.rd_wait = rd_wait;
          last      = t;
          last_rd   = t;
          n_rd++;
          tb_report::info("SYS_MON", t.convert2string(), 1);
          ap.write(t);
        end
        rd_wait = 0;
        rv_pend = 0;
      end
      else begin
        rv_pend = (vif.mon_cb.system_read_valid === 1'b1);
        rv_data = vif.mon_cb.system_read_data;
        if (rv_pend) rd_wait++;
      end

      //---- request channel ----
      if (vif.mon_cb.system_valid === 1'b1 && vif.mon_cb.system_ready === 1'b1) begin
        t          = new();
        t.addr     = addr_e'(vif.mon_cb.system_address);
        t.write    = vif.mon_cb.system_write;
        t.wdata    = vif.mon_cb.system_write_data;
        t.req_wait = req_wait;
        req_wait   = 0;
        if (t.write) begin
          last = t;
          n_wr++;
          tb_report::info("SYS_MON", t.convert2string(), 1);
          ap.write(t);
        end
        else
          pend_rd.push_back(t);
      end
      else if (vif.mon_cb.system_valid === 1'b1)
        req_wait++;
    end
  endtask

endclass
