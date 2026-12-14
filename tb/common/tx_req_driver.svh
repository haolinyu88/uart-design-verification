//=============================================================================
// tx_req_driver -- turns uart_txn into a ready-valid handshake on tx_req_if
//                  (like uvm_driver; drive_one() is the reusable transmit
//                   request task required by spec p9)
//
// Handshake: tx_valid && tx_ready on a clock edge.
//   valid / payload are driven 1 ns after the edge (clocking output skew);
//   tx_ready is sampled by the clocking block = what the DUT saw on that edge.
//   Do not use wait(tx_ready): it is level-sensitive, may return between
//   edges, and valid would drop early.
//
// Back-to-back: when the next txn has gap == 0, valid stays high and only the
//   payload changes.
// Withdraw test: with txn.withdraw_after > 0, valid is dropped after that many
//   cycles without a handshake (illegal use; checks TX does not accept it).
//=============================================================================
class tx_req_driver;

  virtual tx_req_if    vif;
  mailbox #(uart_txn)  seq_mb;        // sequence -> driver

  bit                  busy = 0;      // processing a txn (for drain)
  int unsigned         n_sent = 0;
  int unsigned         n_withdrawn = 0;

  function new(virtual tx_req_if vif, mailbox #(uart_txn) seq_mb);
    this.vif    = vif;
    this.seq_mb = seq_mb;
  endfunction

  // On reset / env.stop(): drop valid immediately (direct assign, no edge)
  function void idle_bus();
    vif.tx_valid_o = 1'b0;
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
    vif.drv_cb.tx_valid_o <= 1'b0;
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

  //---------------------------------------------------------------------------
  // Send one request (the reusable task of spec p9)
  //   1. gap > 0: wait for TX idle, then gap more cycles;
  //      gap == 0 right after a handshake -> back-to-back, valid stays high
  //   2. drive baud / data_bits / stop_bits / parity / data, raise valid
  //   3. check tx_ready on each edge until the handshake
  //   4. drop valid unless a back-to-back txn follows
  //---------------------------------------------------------------------------
  task drive_one(uart_txn t);
    int unsigned n = 0;
    uart_txn     nxt;

    if (t.withdraw_after > 0) begin
      // withdraw test raises valid while TX is busy, so gap is a plain delay here
      vif.drv_cb.tx_valid_o <= 1'b0;
      repeat (t.gap) @(vif.drv_cb);
    end
    else if (t.gap > 0) begin
      // gap counts from TX idle (tx_ready = 1): wait gap cycles, then valid.
      // Counting from the previous handshake would be swallowed by the
      // ~10k-cycle frame, making every short gap back-to-back.
      vif.drv_cb.tx_valid_o <= 1'b0;
      do @(vif.drv_cb); while (!vif.drv_cb.tx_ready);
      repeat (t.gap - 1) @(vif.drv_cb);
    end

    vif.drv_cb.tx_baud_rate_o <= t.baud;
    vif.drv_cb.tx_data_bits_o <= t.data_bits;
    vif.drv_cb.tx_stop_bits_o <= t.stop_bits;
    vif.drv_cb.tx_parity_o    <= t.parity;
    vif.drv_cb.tx_data_o      <= t.data;
    vif.drv_cb.tx_valid_o     <= 1'b1;

    forever begin
      @(vif.drv_cb);
      n++;
      if (vif.drv_cb.tx_ready) break;                         // handshake on this edge
      if (t.withdraw_after > 0 && n >= t.withdraw_after) begin // withdraw (illegal use)
        vif.drv_cb.tx_valid_o <= 1'b0;
        n_withdrawn++;
        tb_report::info("TX_DRV", $sformatf("withdrew %s after %0d cycles", t.convert2string(), n), 1);
        return;
      end
    end

    n_sent++;
    tb_report::info("TX_DRV", $sformatf("handshake %s after %0d cycles", t.convert2string(), n), 1);

    // back-to-back: next txn already queued with gap == 0 -> keep valid high
    if (!(seq_mb.try_peek(nxt) && nxt.gap == 0 && nxt.withdraw_after == 0))
      vif.drv_cb.tx_valid_o <= 1'b0;
  endtask

endclass
