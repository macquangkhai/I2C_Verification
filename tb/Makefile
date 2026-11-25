#==============================================================================#
# Vivado xsim Makefile for i2c_master_axil UVM Testbench (Phase 2)
#==============================================================================#

TEST ?= i2c_write_read_test
SNAP ?= sim_snap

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
	$(AXI_DIR)/axi_pkg.sv \
	$(I2C_DIR)/interface/i2c_intf.sv \
	$(I2C_DIR)/test/i2c_agent_pkg.sv

TB_FILES := \
	smoke_test_pkg.sv \
	soc_i2c_pkg.sv \
	i2c_master_axil_wrapper.sv \
	tb_top.sv

.PHONY: all comp elab run clean

all: run

comp:
	xvlog $(XVLOG_OPTS) $(RTL_FILES) $(VIP_FILES) $(TB_FILES)

elab: comp
	xelab -L uvm tb_top -s $(SNAP) -debug typical

run: elab
	xsim $(SNAP) -testplusarg UVM_TESTNAME=$(TEST) -R

clean:
	rm -rf xsim.dir *.log *.pb *.jou *.wdb
