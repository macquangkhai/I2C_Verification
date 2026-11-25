`timescale 1ns / 1ps

module tb_top;

    import uvm_pkg::*;
    `include "uvm_macros.svh"
    import axi_defs::*;
    import axi_pkg::*;
    import i2c_agent_pkg::*;
    import smoke_test_pkg::*;
    import soc_i2c_pkg::*;

    //-------------------------------------------------------------------------
    // 1. Clock & Reset Generation (100 MHz)
    //-------------------------------------------------------------------------
    bit clk;

    initial begin
        clk = 1'b0;
        forever #5ns clk = ~clk;
    end

    //-------------------------------------------------------------------------
    // 2. Virtual Interfaces
    //-------------------------------------------------------------------------
    axi_if   u_axi_if (clk);
    i2c_intf u_i2c_if ();

    initial begin
        u_i2c_if.clk_int = 1'b1; // Release SCL so DUT i2c_master_axil drives it
        u_axi_if.ARESETn = 1'b0;
        #50ns;
        u_axi_if.ARESETn = 1'b1;
    end

    //-------------------------------------------------------------------------
    // 3. DUT Wrapper Instantiation
    //-------------------------------------------------------------------------
    i2c_master_axil_wrapper u_dut_wrapper (
        .axi_vif (u_axi_if),
        .i2c_vif (u_i2c_if)
    );

    //-------------------------------------------------------------------------
    // 4. UVM Config DB & Test Launch
    //-------------------------------------------------------------------------
    initial begin
        uvm_config_db#(virtual axi_if)::set(null, "*", "vif", u_axi_if);
        uvm_config_db#(virtual axi_if)::set(null, "*", "axi_vif", u_axi_if);
        uvm_config_db#(virtual i2c_intf)::set(null, "*", "i2c_vif", u_i2c_if);

        run_test("i2c_write_read_test");
    end

endmodule : tb_top
