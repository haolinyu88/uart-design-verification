//=============================================================================
// rx_host_monitor -- monitors uart_rx's config and read interfaces (like uvm_monitor)
//
// Config handshake: records the active config (cur_cfg) and its time.
// Read handshake  : on rx_valid && rx_ready, sample rx_data / rx_error into an
//                   actual and ap.write() it; cfg fields come from cur_cfg
//                   (the read interface carries no config).
//
// Protocol checks:
//   - rx_valid must not drop before a read handshake (rx_data may be
//     overwritten by the next frame -- known issue B1, not reported here)
//   - rx_error must not be 11 (reserved) while rx_valid
//
// mute = 1: reads go only to last_read / n_muted, not the scoreboard (for
//           tests that judge the result themselves, e.g. config race,
//           false-start characterization).
//
// cfg_ap: one txn per config handshake (config fields, data = 0). The
//         controller TB uses it to check "config register write -> config
//         sent to RX".
// allow_rsvd_err = 1: do not flag rx_error = 11. A real uart_rx never sends
//         11, but the controller TB's mock receiver does, to check the
//         controller passes it through.
//=============================================================================
class rx_host_monitor;

  virtual rx_host_if vif;
  uart_mbox_fanout   ap = new();
  uart_mbox_fanout   cfg_ap = new();
  bit                allow_rsvd_err = 0;

  uart_txn           cur_cfg;           // config RX is using (TB view)
  time               t_last_cfg;
  int unsigned       n_cfg = 0;
  int unsigned       n_read = 0;
  bit                mute = 0;
  int unsigned       n_muted = 0;
  uart_txn           last_read;
  time               t_last_read;

  function new(virtual rx_host_if vif);
    this.vif = vif;
    reset_cfg();
  endfunction

  // RX reset config (decision D7: 9600 / 8 bits / none / 1 stop)
  function void reset_cfg();
    cur_cfg = new();
    cur_cfg.set_cfg(BAUD_9600, 1'b1, 1'b0, PAR_NONE, 8'h00);
  endfunction

  task run();
    uart_txn t;
    bit      pend = 0;
    forever begin
      @(vif.mon_cb);
      if (!vif.mon_cb.reset_n) begin pend = 0; continue; end

      if (vif.mon_cb.config_valid && vif.mon_cb.config_ready) begin
        cur_cfg = new();
        cur_cfg.set_cfg(baud_e'(vif.mon_cb.config_baud_rate), vif.mon_cb.config_data_bits,
                        vif.mon_cb.config_stop_bits, parity_e'(vif.mon_cb.config_parity), 8'h00);
        t_last_cfg = $time;
        n_cfg++;
        cfg_ap.write(cur_cfg);
      end

      if (pend && !vif.mon_cb.rx_valid)
        tb_report::error("RX_HOST_MON", "rx_valid dropped without a read handshake");
      if (!allow_rsvd_err && vif.mon_cb.rx_valid && vif.mon_cb.rx_error === 2'b11)
        tb_report::error("RX_HOST_MON", "rx_error = 11 (reserved) with rx_valid");

      if (vif.mon_cb.rx_valid && vif.mon_cb.rx_ready) begin
        t      = cur_cfg.copy();
        t.data = vif.mon_cb.rx_data;
        t.err  = rx_err_e'(vif.mon_cb.rx_error);
        last_read   = t;
        t_last_read = $time;
        n_read++;
        pend = 0;
        if (mute) begin
          n_muted++;
          tb_report::info("RX_HOST_MON", $sformatf("read (muted) %s", t.convert2string()), 1);
        end
        else begin
          tb_report::info("RX_HOST_MON", $sformatf("read %s", t.convert2string()), 1);
          ap.write(t);
        end
      end
      else
        pend = vif.mon_cb.rx_valid;
    end
  endtask

endclass
