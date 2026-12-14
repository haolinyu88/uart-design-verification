//=============================================================================
// uart_scoreboard -- in-order expected vs actual (like uvm_scoreboard)
//
// UART is a single in-order channel: each actual is compared with the oldest
// expected.
//   - actual with no expected      -> DUT produced an extra frame
//   - expected left at end of test -> DUT dropped a frame (report())
//
// Compare rules are in uart_txn::compare(): config + data (bit 7 masked in
// 7-bit mode) + err.
//=============================================================================
class uart_scoreboard;

  string               name;
  mailbox #(uart_txn)  exp_mb = new();
  mailbox #(uart_txn)  act_mb = new();

  int unsigned         n_match = 0;
  int unsigned         n_mismatch = 0;

  // cmp_cfg = 0: compare data + err only (RX read interface has no frame config)
  bit                  cmp_cfg = 1;
  // exact_data = 1: exact 8-bit data compare, no data_bits masking (uart_txn::compare_exact)
  bit                  exact_data = 0;
  // characterize = 1: characterization mode (e.g. skew points beyond tolerance); mismatches are counted, not errors
  bit                  characterize = 0;
  int unsigned         n_char_match = 0;
  int unsigned         n_char_mismatch = 0;
  uart_txn             last_act;

  function new(string name);
    this.name = name;
  endfunction

  task run();
    uart_txn a, e;
    forever begin
      act_mb.get(a);
      if (!exp_mb.try_get(e)) begin
        n_mismatch++;
        tb_report::error(name, $sformatf("unexpected actual %s (no expected pending)",
                                         a.convert2string()));
        continue;
      end
      last_act = a;
      if (exact_data ? e.compare_exact(a) : cmp_cfg ? e.compare(a) : e.compare_payload(a)) begin
        if (characterize) n_char_match++; else n_match++;
        tb_report::info(name, $sformatf("MATCH %s", a.convert2string()), 1);
      end
      else if (characterize) begin
        n_char_mismatch++;
        tb_report::info(name, $sformatf("(characterize) expected %s actual %s",
                                        e.convert2string(), a.convert2string()), 1);
      end
      else begin
        n_mismatch++;
        tb_report::error(name, $sformatf("MISMATCH expected %s actual %s",
                                         e.convert2string(), a.convert2string()));
      end
    end
  endtask

  function int unsigned pending();
    return exp_mb.num();
  endfunction

  // Called on reset: in-flight expected items will never get an actual
  function void flush();
    uart_txn t;
    while (exp_mb.try_get(t)) ;
    while (act_mb.try_get(t)) ;
  endfunction

  function void report();
    if (exp_mb.num() != 0)
      tb_report::error(name, $sformatf("%0d expected frame(s) never appeared", exp_mb.num()));
    $display("  [%s] match = %0d, mismatch = %0d, leftover expected = %0d",
             name, n_match, n_mismatch, exp_mb.num());
  endfunction

endclass
