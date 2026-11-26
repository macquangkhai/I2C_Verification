package soc_i2c_pkg;

    import uvm_pkg::*;
    `include "uvm_macros.svh"
    import axi_defs::*;
    import axi_pkg::*;
    import i2c_agent_pkg::*;

    // DUT Register Offsets (i2c_master_axil)
    localparam bit [31:0] REG_STATUS   = 32'h0000_0000;
    localparam bit [31:0] REG_COMMAND  = 32'h0000_0004;
    localparam bit [31:0] REG_DATA     = 32'h0000_0008;
    localparam bit [31:0] REG_PRESCALE = 32'h0000_000C;

    //-------------------------------------------------------------------------
    // 1. Scoreboard: Compare AXI Data Register vs I2C Bus Transactions
    //-------------------------------------------------------------------------
    class i2c_axi_scoreboard extends uvm_scoreboard;
        `uvm_component_utils(i2c_axi_scoreboard)

        uvm_tlm_analysis_fifo #(axi_txn)   axi_fifo;
        uvm_tlm_analysis_fifo #(slave_xtn) i2c_fifo;

        bit [7:0] exp_wr_q[$];
        bit [7:0] exp_rd_q[$];
        int       pass_cnt;
        int       err_cnt;

        function new(string name = "i2c_axi_scoreboard", uvm_component parent = null);
            super.new(name, parent);
            axi_fifo = new("axi_fifo", this);
            i2c_fifo = new("i2c_fifo", this);
        endfunction

        task run_phase(uvm_phase phase);
            fork
                collect_axi();
                collect_i2c();
            join
        endtask

        task collect_axi();
            axi_txn txn;
            forever begin
                axi_fifo.get(txn);
                if (txn.is_write) begin
                    if ((txn.AWADDR & 32'hF) == REG_DATA && txn.WDATA.size() > 0) begin
                        // Bit 8 is data_valid (or 8-bit write via WSTRB[0])
                        if (txn.WDATA[0][8] === 1'b1 || txn.WSTRB[0] === 4'b0001) begin
                            exp_wr_q.push_back(txn.WDATA[0][7:0]);
                            `uvm_info("SCB_AXI", $sformatf("Queued expected I2C WRITE byte: 0x%02h", txn.WDATA[0][7:0]), UVM_MEDIUM)
                        end
                    end
                end else begin
                    if ((txn.ARADDR & 32'hF) == REG_DATA && txn.RDATA.size() > 0) begin
                        if (txn.RDATA[0][8] === 1'b1) begin // data_valid == 1
                            bit [7:0] got_rd = txn.RDATA[0][7:0];
                            if (exp_rd_q.size() == 0) begin
                                `uvm_error("SCB_ERR", $sformatf("Unexpected AXI READ data 0x%02h (no I2C read queued)", got_rd))
                                err_cnt++;
                            end else begin
                                bit [7:0] exp_rd = exp_rd_q.pop_front();
                                if (got_rd === exp_rd) begin
                                    `uvm_info("SCB_PASS", $sformatf("I2C->AXI READ match: 0x%02h", got_rd), UVM_LOW)
                                    pass_cnt++;
                                end else begin
                                    `uvm_error("SCB_ERR", $sformatf("I2C->AXI READ mismatch: exp=0x%02h, got=0x%02h", exp_rd, got_rd))
                                    err_cnt++;
                                end
                            end
                        end
                    end
                end
            end
        endtask

        task collect_i2c();
            slave_xtn xtn;
            forever begin
                i2c_fifo.get(xtn);
                `uvm_info("SCB_I2C", $sformatf("Observed I2C txn: addr=0x%02h rw=%0b bytes=%0d", xtn.addr, xtn.rw, xtn.data.size()), UVM_MEDIUM)
                if (xtn.rw == 1'b0) begin
                    foreach (xtn.data[i]) begin
                        if (exp_wr_q.size() == 0) begin
                            `uvm_error("SCB_ERR", $sformatf("Unexpected I2C WRITE byte 0x%02h", xtn.data[i]))
                            err_cnt++;
                        end else begin
                            bit [7:0] exp_wr = exp_wr_q.pop_front();
                            if (xtn.data[i] === exp_wr) begin
                                `uvm_info("SCB_PASS", $sformatf("AXI->I2C WRITE match: 0x%02h", xtn.data[i]), UVM_LOW)
                                pass_cnt++;
                            end else begin
                                `uvm_error("SCB_ERR", $sformatf("AXI->I2C WRITE mismatch: exp=0x%02h, got=0x%02h", exp_wr, xtn.data[i]))
                                err_cnt++;
                            end
                        end
                    end
                end else begin
                    foreach (xtn.data[i]) begin
                        exp_rd_q.push_back(xtn.data[i]);
                        `uvm_info("SCB_I2C", $sformatf("Queued expected AXI READ byte: 0x%02h", xtn.data[i]), UVM_MEDIUM)
                    end
                end
            end
        endtask

        function void report_phase(uvm_phase phase);
            super.report_phase(phase);
            `uvm_info("SCB_SUMMARY", $sformatf("Scoreboard Summary: PASS=%0d, ERR=%0d, Pending WR=%0d, Pending RD=%0d",
                      pass_cnt, err_cnt, exp_wr_q.size(), exp_rd_q.size()), UVM_LOW)
            if (err_cnt > 0 || exp_wr_q.size() > 0 || exp_rd_q.size() > 0)
                `uvm_error("SCB_FAIL", "Scoreboard had mismatches or leftover pending bytes!")
        endfunction
    endclass : i2c_axi_scoreboard

    //-------------------------------------------------------------------------
    // 2. Functional Coverage Subscriber
    //-------------------------------------------------------------------------
    class i2c_coverage extends uvm_subscriber #(slave_xtn);
        `uvm_component_utils(i2c_coverage)

        slave_xtn cov_xtn;

        covergroup cg_i2c;
            cp_rw: coverpoint cov_xtn.rw {
                bins write = {1'b0};
                bins read  = {1'b1};
            }
            cp_addr: coverpoint cov_xtn.addr {
                bins target_50 = {7'h50};
                bins others    = default;
            }
            cp_stop: coverpoint cov_xtn.stop_seen {
                bins stop_ok = {1'b1};
            }
            cross_rw_addr: cross cp_rw, cp_addr;
        endgroup

        function new(string name = "i2c_coverage", uvm_component parent = null);
            super.new(name, parent);
            cg_i2c = new();
        endfunction

        function void write(slave_xtn t);
            cov_xtn = t;
            cg_i2c.sample();
        endfunction
    endclass : i2c_coverage

    //-------------------------------------------------------------------------
    // 3. Virtual Sequencer
    //-------------------------------------------------------------------------
    class soc_virtual_sequencer extends uvm_sequencer;
        `uvm_component_utils(soc_virtual_sequencer)

        axi_pkg::master_seqr           axi_seqr;
        i2c_agent_pkg::slave_sequencer i2c_seqr;

        function new(string name = "soc_virtual_sequencer", uvm_component parent = null);
            super.new(name, parent);
        endfunction
    endclass : soc_virtual_sequencer

    //-------------------------------------------------------------------------
    // 4. Integrated Environment (AXI_VIP + I2C_VIP)
    //-------------------------------------------------------------------------
    class soc_i2c_env extends uvm_env;
        `uvm_component_utils(soc_i2c_env)

        axi_pkg::master_agent        axi_agt;
        i2c_agent_pkg::slave_agent   i2c_slv_agt;
        axi_pkg::m_config            axi_cfg;
        i2c_agent_pkg::slave_agent_config i2c_cfg;

        soc_virtual_sequencer        v_seqr;
        i2c_axi_scoreboard           scb;
        i2c_coverage                 cov;

        function new(string name = "soc_i2c_env", uvm_component parent = null);
            super.new(name, parent);
        endfunction

        function void build_phase(uvm_phase phase);
            super.build_phase(phase);

            axi_cfg = axi_pkg::m_config::type_id::create("axi_cfg");
            if (!uvm_config_db#(virtual axi_if)::get(this, "", "vif", axi_cfg.vif))
                `uvm_fatal("SOC_ENV", "Cannot get virtual axi_if")
            axi_cfg.is_active = UVM_ACTIVE;
            uvm_config_db#(axi_pkg::m_config)::set(this, "axi_agt*", "m_config", axi_cfg);

            i2c_cfg = i2c_agent_pkg::slave_agent_config::type_id::create("i2c_cfg");
            if (!uvm_config_db#(virtual i2c_intf)::get(this, "", "i2c_vif", i2c_cfg.vif))
                `uvm_fatal("SOC_ENV", "Cannot get virtual i2c_intf")
            i2c_cfg.is_active       = UVM_ACTIVE;
            i2c_cfg.slave_addr      = 7'h50;
            i2c_cfg.accept_any_addr = 1'b0;
            uvm_config_db#(i2c_agent_pkg::slave_agent_config)::set(this, "i2c_slv_agt*", "SLAVE_AGT_CONFIG", i2c_cfg);

            axi_agt     = axi_pkg::master_agent::type_id::create("axi_agt", this);
            i2c_slv_agt = i2c_agent_pkg::slave_agent::type_id::create("i2c_slv_agt", this);
            v_seqr      = soc_virtual_sequencer::type_id::create("v_seqr", this);
            scb         = i2c_axi_scoreboard::type_id::create("scb", this);
            cov         = i2c_coverage::type_id::create("cov", this);
        endfunction

        function void connect_phase(uvm_phase phase);
            super.connect_phase(phase);
            v_seqr.axi_seqr = axi_agt.seqrh;
            v_seqr.i2c_seqr = i2c_slv_agt.sequencer;

            axi_agt.monh.analysis_port.connect(scb.axi_fifo.analysis_export);
            i2c_slv_agt.monitor.ap.connect(scb.i2c_fifo.analysis_export);
            i2c_slv_agt.monitor.ap.connect(cov.analysis_export);
        endfunction
    endclass : soc_i2c_env

    //-------------------------------------------------------------------------
    // 5. AXI4-Lite Single-Beat Sequences & I2C Slave Response Sequence
    //-------------------------------------------------------------------------
    class axi_axil_wr_seq extends uvm_sequence #(axi_txn);
        `uvm_object_utils(axi_axil_wr_seq)

        bit [31:0] addr;
        bit [31:0] data;
        bit [3:0]  strb = 4'hF;

        function new(string name = "axi_axil_wr_seq");
            super.new(name);
        endfunction

        task body();
            axi_txn req = axi_txn::type_id::create("req");
            start_item(req);
            req.is_write = 1'b1;
            req.AWADDR   = addr;
            req.AWID     = '0;
            req.AWLEN    = 8'd0;
            req.AWSIZE   = 3'b010;
            req.AWBURST  = 2'b01;
            req.BREADY   = 1'b1;
            req.WDATA.delete();
            req.WSTRB.delete();
            req.WDATA.push_back(data);
            req.WSTRB.push_back(strb);
            finish_item(req);
        endtask
    endclass : axi_axil_wr_seq

    class axi_axil_rd_seq extends uvm_sequence #(axi_txn);
        `uvm_object_utils(axi_axil_rd_seq)

        bit [31:0] addr;
        bit [31:0] rdata;

        function new(string name = "axi_axil_rd_seq");
            super.new(name);
        endfunction

        task body();
            axi_txn req = axi_txn::type_id::create("req");
            start_item(req);
            req.is_write = 1'b0;
            req.ARADDR   = addr;
            req.ARID     = '0;
            req.ARLEN    = 8'd0;
            req.ARSIZE   = 3'b010;
            req.ARBURST  = 2'b01;
            req.RREADY   = 1'b1;
            finish_item(req);
            if (req.RDATA.size() > 0)
                rdata = req.RDATA[0];
        endtask
    endclass : axi_axil_rd_seq

    class i2c_slave_rsp_seq extends uvm_sequence #(slave_xtn);
        `uvm_object_utils(i2c_slave_rsp_seq)

        bit [7:0] rsp_bytes[$];
        bit       nack_addr = 1'b0;
        bit       nack_data = 1'b0;

        function new(string name = "i2c_slave_rsp_seq");
            super.new(name);
        endfunction

        task body();
            slave_xtn req = slave_xtn::type_id::create("req");
            start_item(req);
            req.nack_on_addr = nack_addr;
            req.nack_on_data = nack_data;
            foreach (rsp_bytes[i])
                req.data.push_back(rsp_bytes[i]);
            finish_item(req);
        endtask
    endclass : i2c_slave_rsp_seq

    //-------------------------------------------------------------------------
    // 6. Virtual Sequences
    //-------------------------------------------------------------------------
    class i2c_reg_rw_vseq extends uvm_sequence;
        `uvm_object_utils(i2c_reg_rw_vseq)
        `uvm_declare_p_sequencer(soc_virtual_sequencer)

        function new(string name = "i2c_reg_rw_vseq");
            super.new(name);
        endfunction

        task axil_write(bit [31:0] addr, bit [31:0] data);
            axi_axil_wr_seq seq = axi_axil_wr_seq::type_id::create("wr_seq");
            seq.addr = addr;
            seq.data = data;
            seq.start(p_sequencer.axi_seqr);
        endtask

        task axil_read(bit [31:0] addr, output bit [31:0] data);
            axi_axil_rd_seq seq = axi_axil_rd_seq::type_id::create("rd_seq");
            seq.addr = addr;
            seq.start(p_sequencer.axi_seqr);
            data = seq.rdata;
        endtask

        task check_reg(string name, bit [31:0] addr, bit [31:0] exp);
            bit [31:0] got;
            axil_read(addr, got);
            if (got === exp)
                `uvm_info("REG_RW_PASS", $sformatf("%s (0x%02h) match: 0x%08h", name, addr, got), UVM_LOW)
            else
                `uvm_error("REG_RW_ERR", $sformatf("%s (0x%02h) mismatch: exp=0x%08h, got=0x%08h", name, addr, exp, got))
        endtask

        task body();
            bit [31:0] test_vals[4] = '{32'hABCD_1234, 32'h0000_FFFF, 32'h0000_0000, 32'h0000_0004};

            // 1. Check reset values of Status (0x00) and Prescale (0x0C)
            check_reg("STATUS_RESET",   REG_STATUS,   32'h0000_4900); // cmd/wr/rd_empty = 1
            check_reg("PRESCALE_RESET", REG_PRESCALE, 32'h0000_0001); // DEFAULT_PRESCALE = 1

            // 2. Write & readback Prescale (lower 16 bits RW, upper 16 bits always 0)
            foreach (test_vals[i]) begin
                axil_write(REG_PRESCALE, test_vals[i]);
                check_reg($sformatf("PRESCALE_RW_%0d", i), REG_PRESCALE, {16'h0000, test_vals[i][15:0]});
            end

            // 3. Attempt write to Read-Only Status bits -> must remain 0x0000_4900
            axil_write(REG_STATUS, 32'hFFFF_FFFF);
            check_reg("STATUS_RO_CHECK", REG_STATUS, 32'h0000_4900);
        endtask
    endclass : i2c_reg_rw_vseq

    class i2c_write_read_vseq extends uvm_sequence;
        `uvm_object_utils(i2c_write_read_vseq)
        `uvm_declare_p_sequencer(soc_virtual_sequencer)

        function new(string name = "i2c_write_read_vseq");
            super.new(name);
        endfunction

        task axil_write(bit [31:0] addr, bit [31:0] data);
            axi_axil_wr_seq seq = axi_axil_wr_seq::type_id::create("wr_seq");
            seq.addr = addr;
            seq.data = data;
            seq.start(p_sequencer.axi_seqr);
        endtask

        task axil_read(bit [31:0] addr, output bit [31:0] data);
            axi_axil_rd_seq seq = axi_axil_rd_seq::type_id::create("rd_seq");
            seq.addr = addr;
            seq.start(p_sequencer.axi_seqr);
            data = seq.rdata;
        endtask

        task wait_i2c_idle();
            bit [31:0] status;
            do begin
                axil_read(REG_STATUS, status);
            end while (status[0] === 1'b1); // bit 0 = busy
        endtask

        task body();
            bit [31:0] rdata;
            i2c_slave_rsp_seq slv_wr_rsp;
            i2c_slave_rsp_seq slv_rd_rsp;

            // 1. Set Prescale = 4 (fast simulation I2C clock)
            axil_write(REG_PRESCALE, 32'h0000_0004);

            // 2. Queue Slave response (ACK write) & Master Write 2 bytes (0xA5, 0x3C) to 7'h50
            slv_wr_rsp = i2c_slave_rsp_seq::type_id::create("slv_wr_rsp");
            fork
                slv_wr_rsp.start(p_sequencer.i2c_seqr);
                begin
                    // Push 2 bytes into WRITE_FIFO: bit[8]=data_valid, bit[9]=data_last
                    axil_write(REG_DATA, 32'h0000_01A5);
                    axil_write(REG_DATA, 32'h0000_033C); // data_valid=1, data_last=1
                    // Command: start(8)=1, write_multiple(11)=1, stop(12)=1, addr=7'h50 -> 0x1950
                    axil_write(REG_COMMAND, 32'h0000_1950);
                end
            join
            wait_i2c_idle();

            // 3. Queue Slave Read response (0x5A, 0xC3) & Master Read 2 bytes from 7'h50
            slv_rd_rsp = i2c_slave_rsp_seq::type_id::create("slv_rd_rsp");
            slv_rd_rsp.rsp_bytes.push_back(8'h5A);
            slv_rd_rsp.rsp_bytes.push_back(8'hC3);
            fork
                slv_rd_rsp.start(p_sequencer.i2c_seqr);
                begin
                    // Command 1: start(8)=1, read(9)=1, addr=7'h50 -> 0x0350
                    axil_write(REG_COMMAND, 32'h0000_0350);
                    // Command 2: read(9)=1, stop(12)=1, addr=7'h50 -> 0x1250
                    axil_write(REG_COMMAND, 32'h0000_1250);
                end
            join
            wait_i2c_idle();

            // 4. Pull 2 read bytes from READ_FIFO via REG_DATA
            axil_read(REG_DATA, rdata);
            axil_read(REG_DATA, rdata);
        endtask
    endclass : i2c_write_read_vseq

    //-------------------------------------------------------------------------
    // 7. Base Test & Write/Read Test
    //-------------------------------------------------------------------------
    class soc_i2c_base_test extends uvm_test;
        `uvm_component_utils(soc_i2c_base_test)

        soc_i2c_env env;

        function new(string name = "soc_i2c_base_test", uvm_component parent = null);
            super.new(name, parent);
        endfunction

        function void build_phase(uvm_phase phase);
            super.build_phase(phase);
            env = soc_i2c_env::type_id::create("env", this);
        endfunction
    endclass : soc_i2c_base_test

    class i2c_reg_rw_test extends soc_i2c_base_test;
        `uvm_component_utils(i2c_reg_rw_test)

        function new(string name = "i2c_reg_rw_test", uvm_component parent = null);
            super.new(name, parent);
        endfunction

        task run_phase(uvm_phase phase);
            i2c_reg_rw_vseq vseq = i2c_reg_rw_vseq::type_id::create("vseq");
            phase.raise_objection(this);
            vseq.start(env.v_seqr);
            #50ns;
            phase.drop_objection(this);
        endtask
    endclass : i2c_reg_rw_test

    class i2c_write_read_test extends soc_i2c_base_test;
        `uvm_component_utils(i2c_write_read_test)

        function new(string name = "i2c_write_read_test", uvm_component parent = null);
            super.new(name, parent);
        endfunction

        task run_phase(uvm_phase phase);
            i2c_write_read_vseq vseq = i2c_write_read_vseq::type_id::create("vseq");
            phase.raise_objection(this);
            vseq.start(env.v_seqr);
            #100ns;
            phase.drop_objection(this);
        endtask
    endclass : i2c_write_read_test

endpackage : soc_i2c_pkg
