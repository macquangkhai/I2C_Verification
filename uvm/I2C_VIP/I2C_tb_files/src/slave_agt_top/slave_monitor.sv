// ############################################################################
//
// Project : Verification of I2C VIP
//
// File_name : slave_monitor.sv
//
// https://github.com/muneebullashariff/i2c_vip
//
// ############################################################################

//-----------------------------------------------------------------------------
// Class: slave_monitor
// Description of the class :
// Samples I2C bus (Start, 7-bit Address + R/W, Data bytes, ACK/NACK, Stop)
// and broadcasts completed transactions via analysis port.
//-----------------------------------------------------------------------------

class slave_monitor extends uvm_monitor;
  `uvm_component_utils(slave_monitor)

  uvm_analysis_port #(slave_xtn) ap;
  slave_agent_config             scfg;
  virtual i2c_intf               vif;

  extern function new(string name = "slave_monitor", uvm_component parent);
  extern function void build_phase(uvm_phase phase);
  extern function void connect_phase(uvm_phase phase);
  extern task run_phase(uvm_phase phase);
  extern task wait_start();
  extern task monitor_transaction();

endclass: slave_monitor


function slave_monitor::new(string name = "slave_monitor", uvm_component parent);
  super.new(name, parent);
  ap = new("ap", this);
endfunction: new


function void slave_monitor::build_phase(uvm_phase phase);
  super.build_phase(phase);
  if (!uvm_config_db#(slave_agent_config)::get(this, "", "SLAVE_AGT_CONFIG", scfg))
    `uvm_fatal("slave_monitor", "Cannot get SLAVE_AGT_CONFIG from uvm_config_db")
endfunction: build_phase


function void slave_monitor::connect_phase(uvm_phase phase);
  super.connect_phase(phase);
  vif = scfg.vif;
endfunction: connect_phase


task slave_monitor::wait_start();
  forever begin
    @(negedge vif.sda);
    if (vif.scl === 1'b1)
      break;
  end
endtask: wait_start


task slave_monitor::monitor_transaction();
  slave_xtn xtn;
  bit [7:0] addr_rw;
  bit [7:0] data_byte;
  bit       ack_bit;
  bit       stop_or_rstart;
  bit       is_rstart;

  forever begin
    xtn = slave_xtn::type_id::create("xtn");
    is_rstart      = 1'b0;
    stop_or_rstart = 1'b0;

    // 1. Sample 7-bit Address + R/W
    for (int i = 7; i >= 0; i--) begin
      @(posedge vif.scl);
      addr_rw[i] = vif.sda;
    end
    xtn.addr = addr_rw[7:1];
    xtn.rw   = addr_rw[0];

    // 2. Sample Address ACK/NACK
    @(posedge vif.scl);
    ack_bit = vif.sda;
    xtn.ack.push_back(ack_bit);

    if (ack_bit === 1'b1) begin
      // NACK on address: wait for STOP or Repeated START
      forever begin
        @(vif.sda);
        if (vif.scl === 1'b1) begin
          is_rstart     = (vif.sda === 1'b0);
          xtn.stop_seen = !is_rstart;
          break;
        end
      end
      ap.write(xtn);
      if (is_rstart) continue;
      else return;
    end

    // 3. Sample Data Bytes + ACK/NACK until STOP or Repeated START
    forever begin
      for (int i = 7; i >= 0; i--) begin
        fork
          begin : sample_data_bit
            @(posedge vif.scl);
            data_byte[i] = vif.sda;
          end
          begin : detect_stop_or_rstart
            forever begin
              @(vif.sda);
              if (vif.scl === 1'b1) begin
                stop_or_rstart = 1'b1;
                is_rstart      = (vif.sda === 1'b0);
                break;
              end
            end
          end
        join_any
        disable fork;
        if (stop_or_rstart) break;
      end

      if (stop_or_rstart) begin
        xtn.stop_seen = !is_rstart;
        break;
      end

      xtn.data.push_back(data_byte);

      // Sample ACK/NACK bit
      @(posedge vif.scl);
      ack_bit = vif.sda;
      xtn.ack.push_back(ack_bit);
    end

    ap.write(xtn);
    if (is_rstart) continue;
    else return;
  end
endtask: monitor_transaction


task slave_monitor::run_phase(uvm_phase phase);
  super.run_phase(phase);
  forever begin
    wait_start();
    monitor_transaction();
  end
endtask: run_phase
