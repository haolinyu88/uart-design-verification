//=============================================================================
// tx_ready_responder -- acts as the uart_tx request slave (controller TB)
//
// Drives tx_ready only. The requests the controller sends are sampled from
// the pins by tx_req_monitor and checked against the controller register
// model (config snapshot + data on a transmit write).
// Policy from rdy_gen: always high (spec) / random delay + busy / manual.
//=============================================================================
class tx_ready_responder;

  virtual tx_req_if vif;
  rdy_gen           gen = new();

  function new(virtual tx_req_if vif);
    this.vif = vif;
  endfunction

  // Called from env.stop(): back to ready = 1, like a real uart_tx after reset
  function void idle_bus();
    vif.tx_ready_o = (gen.mode == RDY_MANUAL) ? gen.manual_val : 1'b1;
    gen.restart();
  endfunction

  task run();
    forever begin
      @(vif.rsp_cb);
      if (!vif.rsp_cb.reset_n) begin
        gen.restart();
        vif.rsp_cb.tx_ready_o <= (gen.mode == RDY_MANUAL) ? gen.manual_val : 1'b1;
        continue;
      end
      vif.rsp_cb.tx_ready_o <= gen.next(vif.rsp_cb.tx_valid === 1'b1, vif.rsp_cb.tx_ready === 1'b1);
    end
  endtask

endclass
