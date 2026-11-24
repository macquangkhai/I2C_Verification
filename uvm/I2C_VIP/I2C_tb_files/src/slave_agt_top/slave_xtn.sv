// ############################################################################
//
// Project : Verification of I2C VIP
//
// File_name : slave_xtn.sv
//
// https://github.com/muneebullashariff/i2c_vip
//
// ############################################################################

//-----------------------------------------------------------------------------
// Class: slave_xtn
// Description of the class :
// This class contains variables that would ultimately be provided to
// interface
//-----------------------------------------------------------------------------


class slave_xtn extends uvm_sequence_item;
  rand bit [6:0] addr;
  rand bit       rw;          // 0 = Write (Master->Slave), 1 = Read (Slave->Master)
  rand bit [7:0] data[$];     // Data bytes transferred
  bit            ack[$];      // 0 = ACK, 1 = NACK for each byte
  rand bit       nack_on_addr = 1'b0;
  rand bit       nack_on_data = 1'b0;
  bit            stop_seen;

  `uvm_object_utils_begin(slave_xtn)
    `uvm_field_int(addr, UVM_ALL_ON)
    `uvm_field_int(rw, UVM_ALL_ON)
    `uvm_field_queue_int(data, UVM_ALL_ON)
    `uvm_field_queue_int(ack, UVM_ALL_ON)
    `uvm_field_int(nack_on_addr, UVM_ALL_ON)
    `uvm_field_int(nack_on_data, UVM_ALL_ON)
    `uvm_field_int(stop_seen, UVM_ALL_ON)
  `uvm_object_utils_end


//---------------------------------------------
// Externally defined tasks and functions
//---------------------------------------------


extern function new(string name="slave_xtn");

endclass

//-----------------------------------------------------------------------------
// Constructor: new
// Initializes the slave_xtn class object
//
// Parameters:
//  name   - instance name of the slave_xtn
//-----------------------------------------------------------------------------


function slave_xtn::new(string name="slave_xtn");
	super.new(name);
endfunction
