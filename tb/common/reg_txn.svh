//=============================================================================
// reg_txn -- one register access (system interface sequence item)
//
//   protocol : addr / write / wdata; rdata for reads (filled by the monitor)
//   stimulus : gap    -- cycles system_valid stays low before the request
//                        (0 = back-to-back, valid not dropped)
//              rd_lat -- cycles from system_read_valid to system_read_ready
//                        (0 = ready before valid, no back-pressure)
//   observed : req_wait -- cycles valid waited for system_ready
//              rd_wait  -- cycles read valid waited for the handshake
//=============================================================================
class reg_txn;

  rand addr_e       addr;
  rand bit          write;
  rand logic [7:0]  wdata;
  logic [7:0]       rdata;

  rand int unsigned gap;
  rand int unsigned rd_lat;

  int unsigned      req_wait;
  int unsigned      rd_wait;

  constraint c_gap    { gap    dist {0 := 3, [1:3] := 3, [4:20] := 2}; }
  constraint c_rd_lat { rd_lat dist {0 := 4, 1 := 2, [2:5] := 2, [6:12] := 1}; }

  function reg_txn copy();
    reg_txn t = new();
    t.addr = addr; t.write = write; t.wdata = wdata; t.rdata = rdata;
    t.gap = gap; t.rd_lat = rd_lat; t.req_wait = req_wait; t.rd_wait = rd_wait;
    return t;
  endfunction

  function string convert2string();
    if (write) return $sformatf("WR %-13s <- %h", addr.name(), wdata);
    else       return $sformatf("RD %-13s -> %h", addr.name(), rdata);
  endfunction

endclass

// 1-to-N broadcast (analysis port for reg_txn)
class reg_fanout;
  mailbox #(reg_txn) subs[$];
  function void connect(mailbox #(reg_txn) mb);
    subs.push_back(mb);
  endfunction
  function void write(reg_txn t);
    foreach (subs[i]) void'(subs[i].try_put(t.copy()));
  endfunction
endclass
