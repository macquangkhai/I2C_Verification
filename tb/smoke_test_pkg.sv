package smoke_test_pkg;

    import uvm_pkg::*;
    `include "uvm_macros.svh"

    class phase2_smoke_test extends uvm_test;
        `uvm_component_utils(phase2_smoke_test)

        virtual axi_if   axi_vif;
        virtual i2c_intf i2c_vif;

        function new(string name = "phase2_smoke_test", uvm_component parent = null);
            super.new(name, parent);
        endfunction

        function void build_phase(uvm_phase phase);
            super.build_phase(phase);
            if (!uvm_config_db#(virtual axi_if)::get(this, "", "vif", axi_vif))
                `uvm_fatal("SMOKE_TEST", "Failed to get virtual axi_if from uvm_config_db")
            if (!uvm_config_db#(virtual i2c_intf)::get(this, "", "i2c_vif", i2c_vif))
                `uvm_fatal("SMOKE_TEST", "Failed to get virtual i2c_intf from uvm_config_db")
        endfunction

        task run_phase(uvm_phase phase);
            phase.raise_objection(this);
            `uvm_info("SMOKE_TEST", "Waiting for AXI ARESETn deassertion...", UVM_LOW)
            wait (axi_vif.ARESETn === 1'b1);
            #50ns;
            `uvm_info("SMOKE_TEST", $sformatf("Phase 2 Smoke Check PASS! SCL=%b, SDA=%b", i2c_vif.scl, i2c_vif.sda), UVM_LOW)
            phase.drop_objection(this);
        endtask
    endclass : phase2_smoke_test

endpackage : smoke_test_pkg
