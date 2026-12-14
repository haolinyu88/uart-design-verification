//=============================================================================
// uart_mbox_fanout -- 1-to-N broadcast (like uvm_analysis_port)
//
// The monitor only calls write(t). Each subscriber (scoreboard / coverage /
// checker) connects its own mailbox and gets its own copy, so no subscriber
// can modify what another sees.
//=============================================================================
class uart_mbox_fanout;

  mailbox #(uart_txn) subs[$];

  function void connect(mailbox #(uart_txn) mb);
    subs.push_back(mb);
  endfunction

  function void write(uart_txn t);
    foreach (subs[i]) void'(subs[i].try_put(t.copy()));   // unbounded mailbox, try_put always succeeds
  endfunction

endclass
