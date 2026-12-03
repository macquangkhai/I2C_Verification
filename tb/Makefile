#==============================================================================#
# Vivado xsim Makefile for i2c_master_axil UVM Testbench
#==============================================================================#

TEST ?= i2c_write_read_test
SNAP ?= sim_snap

HIGH_TESTS := \
	phase2_smoke_test \
	i2c_reg_rw_test \
	i2c_write_read_test \
	i2c_single_write_test \
	i2c_single_read_test \
	i2c_rstart_test \
	i2c_nack_test \
	i2c_fifo_stress_test

LOW_TESTS := \
	i2c_prescale_test \
	i2c_addr_sweep_test

ALL_TESTS := $(HIGH_TESTS) $(LOW_TESTS)

RTL_DIR := ../rtl/source
AXI_DIR := ../uvm/AXI_VIP
I2C_DIR := ../uvm/I2C_VIP/I2C_tb_files/src

XVLOG_OPTS := -sv -L uvm \
	-i $(AXI_DIR) \
	-i $(I2C_DIR)/master_agt_top \
	-i $(I2C_DIR)/slave_agt_top \
	-i $(I2C_DIR)/env \
	-i $(I2C_DIR)/test

RTL_FILES := \
	$(RTL_DIR)/axis_fifo.v \
	$(RTL_DIR)/i2c_master.v \
	$(RTL_DIR)/i2c_master_axil.v

VIP_FILES := \
	$(AXI_DIR)/axi_defs.sv \
	$(AXI_DIR)/interface/axi_if.sv \
	$(AXI_DIR)/assertions/axi_assertions.sv \
	$(AXI_DIR)/assertions/axi_assertions_bind.sv \
	$(AXI_DIR)/axi_pkg.sv \
	$(I2C_DIR)/interface/i2c_intf.sv \
	$(I2C_DIR)/test/i2c_agent_pkg.sv

TB_FILES := \
	smoke_test_pkg.sv \
	soc_i2c_pkg.sv \
	i2c_master_axil_wrapper.sv \
	tb_top.sv

.PHONY: all comp elab run regress cov clean

all: run

comp:
	xvlog $(XVLOG_OPTS) $(RTL_FILES) $(VIP_FILES) $(TB_FILES)

elab: comp
	xelab -L uvm tb_top -s $(SNAP) -debug typical

run: elab
	xsim $(SNAP) -testplusarg UVM_TESTNAME=$(TEST) -testplusarg ASSERT_ON -R

regress: elab
	@rm -rf xsim.covdb
	@fail=0; \
	for t in $(ALL_TESTS); do \
		echo "=== Running $$t ==="; \
		xsim $(SNAP) -testplusarg UVM_TESTNAME=$$t -testplusarg ASSERT_ON -cov_db_name $$t -log regress_$$t.log -R >/dev/null; \
		err=$$(grep -E "^UVM_(ERROR|FATAL) :" regress_$$t.log | awk '{s+=$$NF} END{print s+0}'); \
		if [ "$$err" = "0" ]; then \
			echo "  [PASS] $$t"; \
		else \
			echo "  [FAIL] $$t (errors/fatals=$$err)"; \
			fail=1; \
		fi; \
	done; \
	exit $$fail

cov:
	@echo "=== Functional Coverage Summary (from UVM cg_i2c logs) ==="
	@grep -h "COV_REPORT" regress_*.log || echo "Run 'make regress' first to generate logs."

clean:
	rm -rf xsim.dir xsim.covdb cov_report *.log *.pb *.jou *.wdb
