//=============================================================================
// tb_report -- global error count (minimal uvm_report_server)
//
// All components report here; at the end only tb_report::errors matters.
// Static members: no instance or handle passing needed.
//=============================================================================
class tb_report;

  static int unsigned errors   = 0;
  static int unsigned warnings = 0;
  static int unsigned verbose  = 0;    // 1 = print every comparison
  // Stop the simulation after max_errors errors (0 = no limit; like UVM
  // max_quit_count). A badly broken DUT (e.g. a stuck valid) can otherwise
  // flood the log with per-cycle errors.
  static int unsigned max_errors = 0;
  static string       tb_name    = "tb";

  static function void error(string id, string msg);
    errors++;
    $error("[%0t] [%s] %s", $time, id, msg);
    if (max_errors != 0 && errors >= max_errors) begin
      $display("=== %s done, errors = %0d (MAX_ERRORS reached, aborted) ===", tb_name, errors);
      $finish;
    end
  endfunction

  static function void warning(string id, string msg);
    warnings++;
    $warning("[%0t] [%s] %s", $time, id, msg);
  endfunction

  static function void info(string id, string msg, int unsigned level = 0);
    if (level <= verbose) $display("[%0t] [%s] %s", $time, id, msg);
  endfunction

endclass
