#=============================================================================
# UART project simulation Makefile
#
# Usage:
#   make TB=tb_baud_gen        comp elab run     # one TB
#   make TB=tb_uart_top  run
#   make regress                                 # all 5 TBs in dependency order
#   make clean
#
# Default simulator is VCS (same as the Ax4_lite2Spi project). For QuestaSim add SIM=questa:
#   make SIM=questa TB=tb_baud_gen run
#
# Phase 1 uses module-level directed TBs without UVM, so there is no +UVM_TESTNAME.
# A Phase 2 UVM env would go in ../uvm/ with its own target.
#=============================================================================

#############################
# User variables
#############################
TB   ?= tb_baud_gen
SEED ?= 1
SIM  ?= vcs

# TBs to run (make regress order = testplan P0 -> P2)
REGRESS_TBS = tb_baud_gen tb_uart_tx tb_uart_rx tb_uart_controller tb_uart_top

#############################
# File lists
#############################
RTL_DIR = ../../rtl
TB_DIR  = ..

DFILES  = $(RTL_DIR)/baud_gen.v
DFILES += $(RTL_DIR)/uart_tx.v
DFILES += $(RTL_DIR)/uart_rx.v
DFILES += $(RTL_DIR)/uart_controller.v
DFILES += $(RTL_DIR)/uart_top.v

VFILES  = $(TB_DIR)/common/uart_tb_pkg.sv
VFILES += $(TB_DIR)/common/uart_if.sv
VFILES += $(TB_DIR)/common/tx_req_if.sv
VFILES += $(TB_DIR)/common/rx_host_if.sv
VFILES += $(TB_DIR)/common/sys_if.sv
VFILES += $(TB_DIR)/common/uart_tb_env_pkg.sv     # `includes the *.svh in the same directory
VFILES += $(TB_DIR)/common/line_agent_pkg.sv
VFILES += $(TB_DIR)/common/tx_agent_pkg.sv
VFILES += $(TB_DIR)/common/rx_agent_pkg.sv
VFILES += $(TB_DIR)/common/sys_agent_pkg.sv
VFILES += $(TB_DIR)/unit/$(TB).sv

INCDIRS = +incdir+$(RTL_DIR) +incdir+$(TB_DIR)/common +incdir+$(TB_DIR)/sva

#############################
# VCS
#############################
VCS_COMP = vlogan -full64 -sverilog -timescale=1ns/1ps -nc -l comp_$(TB).log $(INCDIRS)
VCS_ELAB = vcs -full64 -debug_access+all -sim_res=1ps -l elab_$(TB).log
VCS_RUN  = ./$(TB).simv -l run_$(TB)_$(SEED).log +ntb_random_seed=$(SEED)

#############################
# QuestaSim
#############################
QUESTA_COMP = vlog -sv -timescale 1ns/1ps -l comp_$(TB).log $(INCDIRS)
QUESTA_RUN  = vsim -c $(TB) -do "run -all; quit -f" -l run_$(TB)_$(SEED).log -sv_seed $(SEED)
QUESTA_GUI  = vsim $(TB) -do "add wave -r /*; run -all"

#############################
# Targets
#############################
.PHONY: comp elab run rung regress clean help

ifeq ($(SIM),questa)

comp:
	vlib work
	$(QUESTA_COMP) $(DFILES) $(VFILES)

elab: comp

run: comp
	$(QUESTA_RUN)

rung: comp
	$(QUESTA_GUI)

else

comp:
	$(VCS_COMP) $(DFILES) $(VFILES)

elab: comp
	$(VCS_ELAB) -top $(TB) -o $(TB).simv

run: elab
	$(VCS_RUN)

rung: elab
	$(VCS_RUN) -gui

endif

# Run all TBs in testplan phase order.
# Serial and fail-fast: if baud_gen fails, the later TBs tell you nothing.
regress:
	@for t in $(REGRESS_TBS); do \
	  echo "=============== $$t ==============="; \
	  $(MAKE) TB=$$t SIM=$(SIM) run || exit 1; \
	done
	@echo "=============== regress done ==============="

clean:
	rm -rf work csrc *.simv *.simv.daidir *.log *.vcd *.vpd ucli.key \
	       AN.DB DVEfiles vlogan.log transcript modelsim.ini

help:
	@echo "make [SIM=vcs|questa] [TB=<name>] [SEED=<n>] {comp|elab|run|rung|regress|clean}"
	@echo "available TBs: $(REGRESS_TBS)"
