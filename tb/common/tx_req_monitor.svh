//=============================================================================
// tx_req_monitor -- collects the requests the DUT actually accepted on
//                   tx_req_if (like uvm_monitor + analysis port)
//
// Pins only, not the driver: expected values come from what the DUT really
// accepted, so driver bugs are caught too.
//
// One ap.write() per handshake (err = NONE: TX frames should be error-free).
// Also checks the protocol: once valid is high it must not drop or change
// payload before the handshake (checks the TB driver; disabled with
// chk_valid_stable for the withdraw test).
//=============================================================================
class tx_req_monitor;

  virtual tx_req_if  vif;
  uart_mbox_fanout   ap = new();

  bit                chk_valid_stable = 1;
  int unsigned       n_accepted = 0;

  function new(virtual tx_req_if vif);
    this.vif = vif;
  endfunction

  task run();
    uart_txn     t;
    int unsigned idle = 0;
    bit          pend = 0;          // valid = 1 last cycle without handshake
    logic [12:0] pend_payload;      // {baud, db, sb, parity, data}
    logic [12:0] payload;

    forever begin
      @(vif.mon_cb);
      if (!vif.mon_cb.reset_n) begin idle = 0; pend = 0; continue; end

      payload = {vif.mon_cb.tx_baud_rate, vif.mon_cb.tx_data_bits, vif.mon_cb.tx_stop_bits,
                 vif.mon_cb.tx_parity, vif.mon_cb.tx_data};

      // Protocol check: waiting last cycle -> valid must still be 1 and payload unchanged
      if (chk_valid_stable && pend) begin
        if (!vif.mon_cb.tx_valid)
          tb_report::error("TX_REQ_MON", "tx_valid dropped before handshake");
        else if (payload !== pend_payload)
          tb_report::error("TX_REQ_MON", "payload changed while waiting for tx_ready");
      end

      if (vif.mon_cb.tx_valid && vif.mon_cb.tx_ready) begin
        t = new();
        t.baud        = baud_e'(vif.mon_cb.tx_baud_rate);
        t.data_bits   = vif.mon_cb.tx_data_bits;
        t.stop_bits   = vif.mon_cb.tx_stop_bits;
        t.parity      = parity_e'(vif.mon_cb.tx_parity);
        t.data        = vif.mon_cb.tx_data;
        t.err         = ERR_NONE;
        t.idle_before = idle;
        n_accepted++;
        tb_report::info("TX_REQ_MON", $sformatf("accepted %s", t.convert2string()), 1);
        ap.write(t);
        idle = 0;
        pend = 0;
      end
      else begin
        if (vif.mon_cb.tx_ready) idle++;
        pend         = vif.mon_cb.tx_valid;
        pend_payload = payload;
      end
    end
  endtask

endclass
