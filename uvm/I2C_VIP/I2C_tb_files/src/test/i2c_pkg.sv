package i2c_pkg;
    import uvm_pkg::*;
    import i2c_agent_pkg::*;
    
    `include "uvm_macros.svh"

    `include "../env/environment_config.sv"
    `include "../master_agt_top/master_agt_top.sv"
    `include "../slave_agt_top/slave_agt_top.sv"
    
    `include "../env/virtual_sequencer.sv"
    `include "../env/virtual_sequence.sv"
    `include "../env/scoreboard.sv"
    
    `include "../env/environment.sv"
    
    `include "../test/i2c_test.sv"

endpackage
