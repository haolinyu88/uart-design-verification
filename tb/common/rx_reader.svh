//=============================================================================
// rx_reader -- rx_ready policy on the read interface (spec p14: always
//   listening, rx_ready starts the handshake)
//
//   RD_ALWAYS : rx_ready = 1, data read as soon as it appears
//   RD_RANDOM : random ready each cycle (allowed by the protocol), read latency
//   RD_OFF    : no reads (overrun test); also lets a test drive rx_ready
//
// Read data is sampled from the pins by rx_host_monitor; this only drives ready.
//=============================================================================
typedef enum { RD_ALWAYS, RD_RANDOM, RD_OFF } rd_mode_e;

class rx_reader;

  virtual rx_host_if vif;
  rd_mode_e          mode = RD_ALWAYS;

  function new(virtual rx_host_if vif);
    this.vif = vif;
  endfunction

  // Change mode. RD_OFF waits one edge before driving ready low:
  //   run() already scheduled "rx_ready <= 1 @ edge+#1" on the last edge;
  //   writing 0 directly here would be overwritten by that pending drive.
  //   After the next edge (run() no longer drives in RD_OFF) this task writes
  //   0 with no race. On return, ready goes 0 at "current edge + #1".
  task set_mode(rd_mode_e m);
    mode = m;
    if (m == RD_OFF) begin
      @(vif.drv_cb);
      vif.drv_cb.rx_ready_o <= 1'b0;
    end
  endtask

  task run();
    forever begin
      @(vif.drv_cb);
      case (mode)
        RD_ALWAYS : vif.drv_cb.rx_ready_o <= 1'b1;
        RD_RANDOM : vif.drv_cb.rx_ready_o <= ($urandom_range(0, 3) == 0);
        default   : ;   // RD_OFF: leave it to the test
      endcase
    end
  endtask

endclass
