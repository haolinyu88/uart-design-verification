//=============================================================================
// rx_cfg_driver -- sends configuration to uart_rx (spec p14 "config update task")
//
// ready-valid: drive config_*, raise config_valid, handshake on the edge where
// config_ready = 1, then drop valid.
// RX drops config_ready while receiving, so a config sent mid-frame blocks here
// until the frame ends -- the behavior the spec wants, no TB avoidance needed.
//=============================================================================
class rx_cfg_driver;

  virtual rx_host_if   vif;
  mailbox #(uart_txn)  seq_mb;

  bit                  busy = 0;
  int unsigned         n_cfg = 0;
  time                 t_last_handshake;

  function new(virtual rx_host_if vif, mailbox #(uart_txn) seq_mb);
    this.vif    = vif;
    this.seq_mb = seq_mb;
  endfunction

  function void idle_bus();
    vif.config_valid_o = 1'b0;
    busy = 0;
  endfunction

  // Edge alignment:
  //   A clocking-block drive (drv_cb.x <= v) takes effect at the next clocking
  //   event + output skew. If drive_one is called between edges, valid appears
  //   at E+#1, but the following @(drv_cb) is E itself, where ready was sampled
  //   before the DUT saw valid. The driver would think it handshook at E and
  //   schedule valid low at E+#1 too; the later write wins and the txn is
  //   silently lost.
  //   So a txn obtained by a blocking get (arbitrary time) first aligns with
  //   @(drv_cb). A back-to-back txn already in the mailbox right after an edge
  //   must not wait, or back-to-back would gain a bubble.
  task run();
    uart_txn t;
    bit      on_edge = 0;      // currently on a drv_cb edge (previous txn just ended)
    vif.drv_cb.config_valid_o <= 1'b0;
    forever begin
      if (!(on_edge && seq_mb.try_get(t))) begin
        seq_mb.get(t);
        on_edge = 0;
      end
      busy = 1;
      if (!on_edge) @(vif.drv_cb);
      drive_one(t);            // always returns right after a drv_cb edge
      on_edge = 1;
      busy = 0;
    end
  endtask

  task drive_one(uart_txn t);
    vif.drv_cb.config_baud_rate_o <= t.baud;
    vif.drv_cb.config_data_bits_o <= t.data_bits;
    vif.drv_cb.config_stop_bits_o <= t.stop_bits;
    vif.drv_cb.config_parity_o    <= t.parity;
    vif.drv_cb.config_valid_o     <= 1'b1;
    do @(vif.drv_cb); while (!vif.drv_cb.config_ready);     // handshake on this edge
    vif.drv_cb.config_valid_o <= 1'b0;
    t_last_handshake = $time;
    n_cfg++;
    tb_report::info("RX_CFG_DRV", $sformatf("config %s", t.cfg_str()), 1);
  endtask

endclass
