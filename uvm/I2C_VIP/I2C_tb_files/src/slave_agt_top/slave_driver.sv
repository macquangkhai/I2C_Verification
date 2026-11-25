//  ###########################################################################
//
//  Licensed to the Apache Software Foundation (ASF) under one
//  or more contributor license agreements.  See the NOTICE file
//  distributed with this work for additional information
//  regarding copyright ownership.  The ASF licenses this file
//  to you under the Apache License, Version 2.0 (the
//  "License"); you may not use this file except in compliance
//  with the License.  You may obtain a copy of the License at
//
//  http://www.apache.org/licenses/LICENSE-2.0
//
//  Unless required by applicable law or agreed to in writing,
//  software distributed under the License is distributed on an
//  "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY
//  KIND, either express or implied.  See the License for the
//  specific language governing permissions and limitations
//  under the License.
//
//  ###########################################################################


//-----------------------------------------------------------------------------
// Class: slave_driver
// Description of the class :
// Open-drain I2C Slave Driver supporting 7-bit addressing, Write/Read, ACK/NACK,
// Repeated Start, and Stop detection.
//-----------------------------------------------------------------------------

class slave_driver extends uvm_driver#(slave_xtn);
  `uvm_component_utils(slave_driver)

  slave_agent_config scfg;
  virtual i2c_intf   vif;

  extern function new(string name = "slave_driver", uvm_component parent);
  extern function void build_phase(uvm_phase phase);
  extern function void connect_phase(uvm_phase phase);
  extern task run_phase(uvm_phase phase);
  extern task wait_start();
  extern task handle_transaction();
  extern task drive_ack(input bit nack);

endclass: slave_driver


function slave_driver::new(string name = "slave_driver", uvm_component parent);
  super.new(name, parent);
endfunction: new


function void slave_driver::build_phase(uvm_phase phase);
  super.build_phase(phase);
  if (!uvm_config_db#(slave_agent_config)::get(this, "", "SLAVE_AGT_CONFIG", scfg))
    `uvm_fatal("slave_driver", "Cannot get SLAVE_AGT_CONFIG from uvm_config_db")
endfunction: build_phase


function void slave_driver::connect_phase(uvm_phase phase);
  super.connect_phase(phase);
  vif = scfg.vif;
endfunction: connect_phase


task slave_driver::wait_start();
  forever begin
    @(negedge vif.sda);
    if (vif.scl === 1'b1)
      break;
  end
endtask: wait_start


task slave_driver::drive_ack(input bit nack);
  @(negedge vif.scl);
  vif.sda_slave_int <= nack; // 0 = ACK, 1 = NACK (release)
  @(negedge vif.scl);
  vif.sda_slave_int <= 1'b1; // Release SDA after ACK/NACK bit
endtask: drive_ack


task slave_driver::handle_transaction();
  bit [7:0] addr_rw;
  bit [7:0] rx_byte;
  bit [7:0] tx_byte;
  bit       rw;
  bit       addr_match;
  bit       send_nack;
  bit       stop_or_rstart;
  bit       is_rstart;
  int       byte_idx;
  slave_xtn rsp_xtn;

  forever begin
    is_rstart = 1'b0;
    stop_or_rstart = 1'b0;

    // 1. Sample 7-bit Address + 1-bit R/W on posedge scl
    for (int i = 7; i >= 0; i--) begin
      @(posedge vif.scl);
      addr_rw[i] = vif.sda;
    end
    rw = addr_rw[0];
    addr_match = scfg.accept_any_addr || (addr_rw[7:1] == scfg.slave_addr);

    // Try to fetch a sequence item if available (non-blocking)
    rsp_xtn = null;
    seq_item_port.try_next_item(rsp_xtn);

    send_nack = (!addr_match) || (rsp_xtn != null && rsp_xtn.nack_on_addr);
    drive_ack(send_nack);

    if (send_nack) begin
      if (rsp_xtn != null) seq_item_port.item_done();
      // Wait for STOP or Repeated START
      forever begin
        @(vif.sda);
        if (vif.scl === 1'b1) begin
          if (vif.sda === 1'b0) is_rstart = 1'b1; // Repeated START
          break;
        end
      end
      if (is_rstart) continue;
      else return;
    end

    // 2. Data Phase (Write or Read) until STOP or Repeated START
    byte_idx = 0;
    forever begin
      if (rw == 1'b0) begin
        // WRITE: Master -> Slave
        for (int i = 7; i >= 0; i--) begin
          fork
            begin : sample_bit
              @(posedge vif.scl);
              rx_byte[i] = vif.sda;
            end
            begin : detect_ctrl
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

        if (stop_or_rstart) break;

        // Drive ACK/NACK after 8th data bit
        drive_ack(rsp_xtn != null && rsp_xtn.nack_on_data);
        byte_idx++;
      end else begin
        // READ: Slave -> Master
        if (rsp_xtn != null && byte_idx < rsp_xtn.data.size())
          tx_byte = rsp_xtn.data[byte_idx];
        else
          tx_byte = 8'hA0 + byte_idx[7:0];

        for (int i = 7; i >= 0; i--) begin
          if (!(byte_idx == 0 && i == 7))
            @(negedge vif.scl);
          vif.sda_slave_int <= tx_byte[i];
        end
        // Release SDA on 9th falling edge so Master can drive ACK/NACK
        @(negedge vif.scl);
        vif.sda_slave_int <= 1'b1;

        // Sample Master ACK/NACK on 9th rising edge
        @(posedge vif.scl);
        if (vif.sda === 1'b1) begin
          // Master sent NACK -> expect STOP or Repeated START
          forever begin
            @(vif.sda);
            if (vif.scl === 1'b1) begin
              is_rstart = (vif.sda === 1'b0);
              break;
            end
          end
          break;
        end
        byte_idx++;
      end
    end

    if (rsp_xtn != null) seq_item_port.item_done();

    if (is_rstart) continue;
    else return;
  end
endtask: handle_transaction


task slave_driver::run_phase(uvm_phase phase);
  super.run_phase(phase);
  vif.sda_slave_int <= 1'b1;

  forever begin
    wait_start();
    handle_transaction();
  end
endtask: run_phase
