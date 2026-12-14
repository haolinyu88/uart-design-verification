# UART Design and Verification

A complete UART (baud generator, transmitter, receiver, register controller, top level) in synthesizable Verilog-2001, verified with self-checking SystemVerilog testbenches and demonstrated on a Digilent Zybo (Zynq-7010) board with the Vivado ILA.

Built as the ECE4/530 (Fall 2026) final project. The course spec is not included in this repo; [docs/spec_notes.md](docs/spec_notes.md) has the distilled requirements, errata and design decisions.

## Results

All five testbenches pass under Vivado 2025.2 xsim, with 100% functional coverage.

| Testbench | What it checks | Result |
|---|---|---|
| `tb_baud_gen` | all 8 divisors (4 baud x 1x/16x), exact interval every pulse, single-cycle pulse (SVA), clear alignment incl. clear-on-tick corner, reset, baud change while running | 0 errors |
| `tb_uart_tx` | 48 configs, data patterns, 7-bit masking, reserved parity, back-to-back, reset in every FSM state, baud-change handshake phase corner; every bit checked to be exactly DIV clocks wide | 0 errors, 436 frames |
| `tb_uart_rx` | 48 configs, parity/stop errors and priority, false start bits, config change mid-frame, config/start race, +/-3% baud skew, back-to-back, overrun, reset in every state | 0 errors |
| `tb_uart_controller` | every register with many values, RO/WO behavior, side effects on TX/RX, back pressure on all channels, reset in every state | 0 errors, 724 writes / 679 reads |
| `tb_uart_top` | loopback over all configs and 256 data values, bursts, external peer with injected errors and skew, reset mid-operation, system-level known issues | 0 errors, 405 frames |

On the board, the three demo cases (9600 8O1, 57600 7E2, 115200 8N2) were captured with the ILA, including corrupted frames from an error injector on the loopback path. Screenshots: [docs/ila_screenshots](docs/ila_screenshots), simulation waveforms: [docs/sim_screenshots](docs/sim_screenshots).

## Architecture

```
            system register interface (ready-valid)
                          |
                  +-------v--------+
                  | uart_controller|  status / config / transmit / receive
                  +---+--------+---+
        tx request    |        |    config + read
      (ready-valid)   |        |    (ready-valid)
                 +----v---+ +--v-----+
                 | uart_tx| | uart_rx|  2-flop synchronizer on rx
                 +----+---+ +---^----+
             1x baud_gen|       |16x baud_gen
                       tx       rx
```

| Item | Value |
|---|---|
| Clock / reset | 125 MHz, synchronous active-low reset |
| Baud rates | 9600 / 19200 / 57600 / 115200 |
| Frame | start + 7 or 8 data bits (LSB first) + none/odd/even parity + 1 or 2 stop bits |
| Dividers | TX 1x: 13021 / 6510 / 2170 / 1085; RX 16x: 814 / 407 / 136 / 68 |
| Interfaces | all ready-valid with registered outputs |

Register map:

| Addr | Register | Access | Fields |
|---|---|---|---|
| `00` | status | RO | `[0]` tx_ready (live), `[2:1]` last rx_error |
| `01` | config | RW | `[1:0]` baud, `[2]` data bits, `[3]` stop bits, `[5:4]` parity |
| `10` | transmit | WO | write starts a frame; reads 0 |
| `11` | receive | RO | read fetches a frame from RX (blocks until one arrives) |

## Verification approach

The testbenches are class-based SystemVerilog without UVM, but structured the same way (sequence -> driver -> interface -> DUT -> monitor -> scoreboard / coverage):

- **Monitors sample pins only.** Expected values come from what the DUT actually accepted on its interfaces, so driver bugs are caught too.
- **Reference model derived from the spec**, independent of the RTL ([tb/common/uart_tb_pkg.sv](tb/common/uart_tb_pkg.sv)).
- **Cycle-exact line checking.** The UART line monitor samples every clock of a frame and requires every bit to be exactly DIV cycles wide, not just correct at mid-bit.
- **Asynchronous line driver.** The RX stimulus runs in absolute time with a random sub-cycle offset per frame, like a real remote device with its own oscillator.
- **Directed corner cases** for things random tests almost never hit (e.g. a handshake landing on the old baud tick, see design decision D8).
- **SVA** for interface protocol rules (valid held until handshake, stable payload, single-cycle pulses, reset values).

## Design decisions

Where the spec is silent ([docs/spec_notes.md](docs/spec_notes.md), section 6):

| # | Decision |
|---|---|
| D1 | `baud_gen` gets a `clear` input to align the tick phase (RX: start-bit edge, so sampling lands mid-bit) |
| D2 | two-flop synchronizer on the asynchronous `rx` input |
| D3 | parity code `11` (reserved) is treated as no parity |
| D4 | parity error has priority over stop-bit error |
| D5 | `status[0]` is the live `tx_ready` |
| D6 | `status[2:1]` updates only when the controller fetches data from RX |
| D7 | reset configuration 9600 / 8 bits / no parity / 1 stop |
| D8 | `uart_tx` clears its baud generator on the request handshake, so the start bit is a full bit wide after a baud change |

## Known issues (spec-level, reproduced in the testbenches)

| # | Issue |
|---|---|
| B1 | RX has no FIFO and no overrun code: an unread frame is silently overwritten |
| B2 | reading `receive` has no timeout: with no traffic the register bus hangs |
| B6 | writing `config` right after `transmit` can switch RX before TX sends the frame; workaround: poll `status[0]` first |

## Debug note: an xsim clocking-block quirk

`tb_uart_rx` first reported 136 errors under xsim. The driver's log said the RX was configured as 8N1, but the pin-level monitor saw 7E1. One directed test wrote `config_*_o` directly while the config driver drove the same variables through a clocking block. xsim then skipped later clocking-block drives whose value matched that block's previous drive, so the pins stayed at the directly written values. The fix was to drive everything through the clocking block. The RTL was correct throughout.

## Repository layout

```
rtl/            Verilog RTL (uart_defs.vh, baud_gen, uart_tx, uart_rx, uart_controller, uart_top)
fpga/           board wrapper, button conditioning, error injector, XDC (Zybo Rev. B)
tb/common/      shared TB code: interfaces, drivers, monitors, scoreboard, reference model
tb/unit/        the five testbenches
tb/sim/         Makefile and file lists (VCS default, SIM=questa for QuestaSim)
docs/           spec notes, FSM bubble diagrams, test plan, report, screenshots
```

## Running

Vivado: add `rtl/*.v`, `tb/common/*.sv` and the testbench to the simulation set, add `rtl/` and `tb/common/` as include directories, set the testbench as top and run behavioral simulation. Each testbench ends with `=== <tb> done, errors = N ===`. Add `-testplusarg verbose` to print every transaction.

Makefile (VCS or QuestaSim):

```
make -C tb/sim TB=tb_uart_tx run
make -C tb/sim SIM=questa regress
```
