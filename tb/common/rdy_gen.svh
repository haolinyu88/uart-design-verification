//=============================================================================
// rdy_gen -- ready policy for a ready-valid slave (TB as slave)
//
// In the controller TB the TB plays uart_tx (tx_ready) and uart_rx
// (config_ready); both use this model.
//
//   RDY_ALWAYS : ready = 1 (spec p20 for TX: "tie it high")
//   RDY_RANDOM : random delay lat per request (cycles ready lags valid), then
//                ready low for a random busy time after the handshake
//                (far end busy with a frame)
//   RDY_MANUAL : ready = manual_val, set by the test (e.g. live status[0])
//
// Call next(valid sampled, ready sampled) once per edge; the result is driven
// onto ready after the edge. All driving happens in one process, so changing
// mode only changes variables and never creates competing drivers.
//
// Latency: with lat = L > 0, if valid is first sampled at edge E0 the
// handshake happens at E_L, i.e. valid waits L cycles (same as COV_CT_BP).
//=============================================================================
typedef enum { RDY_ALWAYS, RDY_RANDOM, RDY_MANUAL } rdy_mode_e;

class rdy_gen;

  rdy_mode_e   mode = RDY_ALWAYS;
  // lat distribution: weights of 0 / 1 / 2-5 / 6-12 (the four COV_CT_BP bins)
  int unsigned w_lat[4] = '{4, 2, 2, 1};
  int unsigned busy_max = 0;        // ready low for 0..busy_max cycles after a handshake
  bit          manual_val = 1'b1;

  int unsigned lat, busy, cnt;

  function new();
    restart();
  endfunction

  function void set_mode(rdy_mode_e m);
    mode = m;
    restart();
  endfunction

  function void restart();
    lat  = pick_lat();
    busy = 0;
    cnt  = 0;
  endfunction

  function int unsigned pick_lat();
    randcase
      w_lat[0] : return 0;
      w_lat[1] : return 1;
      w_lat[2] : return $urandom_range(2, 5);
      w_lat[3] : return $urandom_range(6, 12);
    endcase
  endfunction

  function bit next(bit valid_s, bit ready_s);
    case (mode)
      RDY_ALWAYS : return 1'b1;
      RDY_MANUAL : return manual_val;
      default    : ;
    endcase
    if (valid_s && ready_s) begin            // handshake on this edge -> redraw for the next request
      busy = (busy_max > 0) ? $urandom_range(0, busy_max) : 0;
      lat  = pick_lat();
      cnt  = 0;
    end
    else if (valid_s)
      cnt++;
    if (busy > 0) begin
      busy--;
      return 1'b0;
    end
    if (lat == 0) return 1'b1;               // ready before valid
    return (cnt >= lat);
  endfunction

endclass
