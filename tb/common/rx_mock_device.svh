//=============================================================================
// rx_mock_device -- mock receiver: plays uart_rx's two controller-side
//                   interfaces (spec p20 "Receiver Emulation", controller TB)
//
// Config: config_ready follows the rdy_gen policy; each config handshake
//         updates cur_cfg (the RX config used to build data frames).
// Read  : the test / sequence puts uart_txn (data + err) into frame_mb; the
//         mock presents each on rx_valid / rx_data / rx_error and waits for
//         the controller's rx_ready handshake.
//
//   "Generate correct frames for the config" (spec): in 7-bit mode rx_data[7]
//   is 0, as the real uart_rx outputs. err is passed as given, including 11
//   (checks controller pass-through).
//
//   frame.gap orders valid vs ready:
//     gap = 0 : raise valid at once (a frame is waiting; a read handshakes
//               immediately)
//     gap > 0 : wait for the controller's rx_ready, then gap cycles before
//               valid (controller waits in S_RX_WAIT -- the blocking path)
//=============================================================================
class rx_mock_device;

  virtual rx_host_if   vif;
  mailbox #(uart_txn)  frame_mb;
  rdy_gen              cfg_gen = new();

  uart_txn             cur_cfg;
  bit                  busy = 0;
  int unsigned         n_frames = 0;
  int unsigned         n_cfg = 0;

  function new(virtual rx_host_if vif, mailbox #(uart_txn) frame_mb);
    this.vif      = vif;
    this.frame_mb = frame_mb;
    reset_cfg();
  endfunction

  // Real uart_rx reset config (D7: 9600 / 8 bits / none / 1 stop)
  function void reset_cfg();
    cur_cfg = new();
    cur_cfg.set_cfg(BAUD_9600, 1'b1, 1'b0, PAR_NONE, 8'h00);
  endfunction

  function void idle_bus();
    vif.rx_valid_o     = 1'b0;
    vif.config_ready_o = (cfg_gen.mode == RDY_MANUAL) ? cfg_gen.manual_val : 1'b1;
    cfg_gen.restart();
    busy = 0;
  endfunction

  task run();
    fork
      cfg_loop();
      rd_loop();
    join
  endtask

  task cfg_loop();
    forever begin
      @(vif.dev_cb);
      if (!vif.dev_cb.reset_n) begin
        reset_cfg();
        cfg_gen.restart();
        vif.dev_cb.config_ready_o <= (cfg_gen.mode == RDY_MANUAL) ? cfg_gen.manual_val : 1'b1;
        continue;
      end
      if (vif.dev_cb.config_valid === 1'b1 && vif.dev_cb.config_ready === 1'b1) begin
        cur_cfg = new();
        cur_cfg.set_cfg(baud_e'(vif.dev_cb.config_baud_rate), vif.dev_cb.config_data_bits,
                        vif.dev_cb.config_stop_bits, parity_e'(vif.dev_cb.config_parity), 8'h00);
        n_cfg++;
      end
      vif.dev_cb.config_ready_o <= cfg_gen.next(vif.dev_cb.config_valid === 1'b1,
                                                vif.dev_cb.config_ready === 1'b1);
    end
  endtask

  task rd_loop();
    uart_txn t;
    vif.dev_cb.rx_valid_o <= 1'b0;
    forever begin
      frame_mb.get(t);
      busy = 1;
      @(vif.dev_cb);                                   // align to the edge (see tx_req_driver)
      if (t.gap > 0) begin
        while (vif.dev_cb.rx_ready !== 1'b1) @(vif.dev_cb);
        repeat (t.gap - 1) @(vif.dev_cb);
      end
      vif.dev_cb.rx_data_o  <= mask_data(t.data, cur_cfg.data_bits);
      vif.dev_cb.rx_error_o <= t.err;
      vif.dev_cb.rx_valid_o <= 1'b1;
      do @(vif.dev_cb); while (vif.dev_cb.rx_ready !== 1'b1);   // handshake on this edge
      vif.dev_cb.rx_valid_o <= 1'b0;
      n_frames++;
      tb_report::info("RX_MOCK", $sformatf("delivered %s", t.convert2string()), 1);
      busy = 0;
    end
  endtask

endclass
