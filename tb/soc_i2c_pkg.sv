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

        bit       enable_sb        = 1'b1;
        bit       expect_nack_abort = 1'b0;
        bit [7:0] exp_wr_q[$];
        bit [7:0] exp_rd_q[$];
        int       pass_cnt;
        int       err_cnt;
        int       nack_seen_cnt;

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
                if (!enable_sb) continue;

                if (txn.is_write) begin
                    if ((txn.AWADDR & 32'hF) == REG_DATA && txn.WDATA.size() > 0) begin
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
                if (!enable_sb) continue;

                `uvm_info("SCB_I2C", $sformatf("Observed I2C txn: addr=0x%02h rw=%0b bytes=%0d stop=%0b",
                          xtn.addr, xtn.rw, xtn.data.size(), xtn.stop_seen), UVM_MEDIUM)

                if (xtn.ack.size() > 0 && xtn.ack[0] === 1'b1) begin
                    nack_seen_cnt++;
                    if (expect_nack_abort && xtn.rw == 1'b0 && exp_wr_q.size() > 0) begin
                        bit [7:0] dropped = exp_wr_q.pop_front();
                        `uvm_info("SCB_PASS", $sformatf("NACK on addr 0x%02h aborted write byte 0x%02h as expected", xtn.addr, dropped), UVM_LOW)
                        pass_cnt++;
                    end
                    continue;
                end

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
            `uvm_info("SCB_SUMMARY", $sformatf("Scoreboard Summary: PASS=%0d, ERR=%0d, NACKs=%0d, Pending WR=%0d, Pending RD=%0d",
                      pass_cnt, err_cnt, nack_seen_cnt, exp_wr_q.size(), exp_rd_q.size()), UVM_LOW)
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
                bins addr_24 = {7'h24};
                bins addr_50 = {7'h50};
                bins addr_7e = {7'h7E};
                bins others  = default;
            }
            cp_stop: coverpoint cov_xtn.stop_seen {
                bins stop_ok = {1'b1};
                bins rstart  = {1'b0};
            }
            cp_addr_ack: coverpoint cov_xtn.ack[0] iff (cov_xtn.ack.size() > 0) {
                bins ack  = {1'b0};
                bins nack = {1'b1};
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

        function void report_phase(uvm_phase phase);
            super.report_phase(phase);
            `uvm_info("COV_REPORT", $sformatf("Functional Coverage: total=%.2f%% (rw=%.1f%%, addr=%.1f%%, stop/rstart=%.1f%%, ack/nack=%.1f%%, cross=%.1f%%)",
                      cg_i2c.get_inst_coverage(),
                      cg_i2c.cp_rw.get_inst_coverage(),
                      cg_i2c.cp_addr.get_inst_coverage(),
                      cg_i2c.cp_stop.get_inst_coverage(),
                      cg_i2c.cp_addr_ack.get_inst_coverage(),
                      cg_i2c.cross_rw_addr.get_inst_coverage()), UVM_LOW)
        endfunction
    endclass : i2c_coverage

    //-------------------------------------------------------------------------
    // 3. Virtual Sequencer
    //-------------------------------------------------------------------------
    class soc_virtual_sequencer extends uvm_sequencer;
        `uvm_component_utils(soc_virtual_sequencer)

        axi_pkg::master_seqr              axi_seqr;
        i2c_agent_pkg::slave_sequencer    i2c_seqr;
        i2c_agent_pkg::slave_agent_config i2c_cfg;
        virtual i2c_intf                  i2c_vif;

        function new(string name = "soc_virtual_sequencer", uvm_component parent = null);
            super.new(name, parent);
        endfunction
    endclass : soc_virtual_sequencer

    //-------------------------------------------------------------------------
    // 4. Integrated Environment (AXI_VIP + I2C_VIP)
    //-------------------------------------------------------------------------
    class soc_i2c_env extends uvm_env;
        `uvm_component_utils(soc_i2c_env)

        axi_pkg::master_agent             axi_agt;
        i2c_agent_pkg::i2c_slave_agent    i2c_slv_agt;
        axi_pkg::m_config                 axi_cfg;
        i2c_agent_pkg::slave_agent_config i2c_cfg;

        soc_virtual_sequencer             v_seqr;
        i2c_axi_scoreboard                scb;
        i2c_coverage                      cov;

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
            i2c_slv_agt = i2c_agent_pkg::i2c_slave_agent::type_id::create("i2c_slv_agt", this);
            v_seqr      = soc_virtual_sequencer::type_id::create("v_seqr", this);
            scb         = i2c_axi_scoreboard::type_id::create("scb", this);
            cov         = i2c_coverage::type_id::create("cov", this);
        endfunction

        function void connect_phase(uvm_phase phase);
            super.connect_phase(phase);
            v_seqr.axi_seqr = axi_agt.seqrh;
            v_seqr.i2c_seqr = i2c_slv_agt.sequencer;
            v_seqr.i2c_cfg  = i2c_cfg;
            v_seqr.i2c_vif  = i2c_cfg.vif;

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
    // 6. Base & Test Virtual Sequences
    //-------------------------------------------------------------------------
    class soc_i2c_base_vseq extends uvm_sequence;
        `uvm_object_utils(soc_i2c_base_vseq)
        `uvm_declare_p_sequencer(soc_virtual_sequencer)

        function new(string name = "soc_i2c_base_vseq");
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
            end while (status[0] === 1'b1);
        endtask

        task check_reg(string name, bit [31:0] addr, bit [31:0] exp);
            bit [31:0] got;
            axil_read(addr, got);
            if (got === exp)
                `uvm_info("REG_CHECK_PASS", $sformatf("%s (0x%02h) match: 0x%08h", name, addr, got), UVM_LOW)
            else
                `uvm_error("REG_CHECK_ERR", $sformatf("%s (0x%02h) mismatch: exp=0x%08h, got=0x%08h", name, addr, exp, got))
        endtask
    endclass : soc_i2c_base_vseq

    class i2c_reg_rw_vseq extends soc_i2c_base_vseq;
        `uvm_object_utils(i2c_reg_rw_vseq)

        function new(string name = "i2c_reg_rw_vseq");
            super.new(name);
        endfunction

        task body();
            bit [31:0] test_vals[4] = '{32'hABCD_1234, 32'h0000_FFFF, 32'h0000_0000, 32'h0000_0004};

            check_reg("STATUS_RESET",   REG_STATUS,   32'h0000_4900);
            check_reg("PRESCALE_RESET", REG_PRESCALE, 32'h0000_0001);

            foreach (test_vals[i]) begin
                axil_write(REG_PRESCALE, test_vals[i]);
                check_reg($sformatf("PRESCALE_RW_%0d", i), REG_PRESCALE, {16'h0000, test_vals[i][15:0]});
            end

            axil_write(REG_STATUS, 32'hFFFF_FFFF);
            check_reg("STATUS_RO_CHECK", REG_STATUS, 32'h0000_4900);
        endtask
    endclass : i2c_reg_rw_vseq

    class i2c_write_read_vseq extends soc_i2c_base_vseq;
        `uvm_object_utils(i2c_write_read_vseq)

        function new(string name = "i2c_write_read_vseq");
            super.new(name);
        endfunction

        task body();
            bit [31:0] rdata;
            i2c_slave_rsp_seq slv_wr_rsp = i2c_slave_rsp_seq::type_id::create("slv_wr_rsp");
            i2c_slave_rsp_seq slv_rd_rsp = i2c_slave_rsp_seq::type_id::create("slv_rd_rsp");

            axil_write(REG_PRESCALE, 32'h0000_0004);

            fork
                slv_wr_rsp.start(p_sequencer.i2c_seqr);
                begin
                    axil_write(REG_DATA, 32'h0000_01A5);
                    axil_write(REG_DATA, 32'h0000_033C);
                    axil_write(REG_COMMAND, 32'h0000_1950); // start + write_multiple + stop
                end
            join
            wait_i2c_idle();

            slv_rd_rsp.rsp_bytes.push_back(8'h5A);
            slv_rd_rsp.rsp_bytes.push_back(8'hC3);
            fork
                slv_rd_rsp.start(p_sequencer.i2c_seqr);
                begin
                    axil_write(REG_COMMAND, 32'h0000_0350); // start + read
                    axil_write(REG_COMMAND, 32'h0000_1250); // read + stop
                end
            join
            wait_i2c_idle();

            axil_read(REG_DATA, rdata);
            axil_read(REG_DATA, rdata);
        endtask
    endclass : i2c_write_read_vseq

    class i2c_single_write_vseq extends soc_i2c_base_vseq;
        `uvm_object_utils(i2c_single_write_vseq)

        function new(string name = "i2c_single_write_vseq");
            super.new(name);
        endfunction

        task body();
            i2c_slave_rsp_seq slv_rsp = i2c_slave_rsp_seq::type_id::create("slv_rsp");

            axil_write(REG_PRESCALE, 32'h0000_0004);
            fork
                slv_rsp.start(p_sequencer.i2c_seqr);
                begin
                    axil_write(REG_DATA, 32'h0000_0155);    // 1 byte: 0x55
                    axil_write(REG_COMMAND, 32'h0000_1550); // start(8) + write(10) + stop(12) + addr 0x50
                end
            join
            wait_i2c_idle();
        endtask
    endclass : i2c_single_write_vseq

    class i2c_single_read_vseq extends soc_i2c_base_vseq;
        `uvm_object_utils(i2c_single_read_vseq)

        function new(string name = "i2c_single_read_vseq");
            super.new(name);
        endfunction

        task body();
            bit [31:0] rdata;
            i2c_slave_rsp_seq slv_rsp = i2c_slave_rsp_seq::type_id::create("slv_rsp");
            slv_rsp.rsp_bytes.push_back(8'hE7);

            axil_write(REG_PRESCALE, 32'h0000_0004);
            fork
                slv_rsp.start(p_sequencer.i2c_seqr);
                axil_write(REG_COMMAND, 32'h0000_1350); // start(8) + read(9) + stop(12) + addr 0x50
            join
            wait_i2c_idle();

            axil_read(REG_DATA, rdata);
            if (rdata[8] !== 1'b1 || rdata[7:0] !== 8'hE7)
                `uvm_error("SINGLE_RD_ERR", $sformatf("Expected 0x01E7, got 0x%08h", rdata))
            else
                `uvm_info("SINGLE_RD_PASS", $sformatf("Read 1 byte OK: 0x%02h", rdata[7:0]), UVM_LOW)
        endtask
    endclass : i2c_single_read_vseq

    class i2c_rstart_vseq extends soc_i2c_base_vseq;
        `uvm_object_utils(i2c_rstart_vseq)

        function new(string name = "i2c_rstart_vseq");
            super.new(name);
        endfunction

        task body();
            bit [31:0] rdata;
            i2c_slave_rsp_seq slv_wr = i2c_slave_rsp_seq::type_id::create("slv_wr");
            i2c_slave_rsp_seq slv_rd = i2c_slave_rsp_seq::type_id::create("slv_rd");
            slv_rd.rsp_bytes.push_back(8'h7B);

            axil_write(REG_PRESCALE, 32'h0000_0004);

            fork
                begin
                    slv_wr.start(p_sequencer.i2c_seqr);
                    slv_rd.start(p_sequencer.i2c_seqr);
                end
                begin
                    // Phase 1: Write 0x1D WITHOUT STOP
                    axil_write(REG_DATA, 32'h0000_011D);
                    axil_write(REG_COMMAND, 32'h0000_0550); // start(8) + write(10), stop=0
                    // Phase 2: Repeated START + Read 1 byte + STOP
                    axil_write(REG_COMMAND, 32'h0000_1350); // start(8) + read(9) + stop(12)
                end
            join
            wait_i2c_idle();

            axil_read(REG_DATA, rdata);
            if (rdata[8] !== 1'b1 || rdata[7:0] !== 8'h7B)
                `uvm_error("RSTART_ERR", $sformatf("Expected 0x017B, got 0x%08h", rdata))
            else
                `uvm_info("RSTART_PASS", $sformatf("Repeated Start Write+Read OK: 0x%02h", rdata[7:0]), UVM_LOW)
        endtask
    endclass : i2c_rstart_vseq

    class i2c_nack_vseq extends soc_i2c_base_vseq;
        `uvm_object_utils(i2c_nack_vseq)

        function new(string name = "i2c_nack_vseq");
            super.new(name);
        endfunction

        task body();
            bit [31:0] status;
            i2c_slave_rsp_seq slv_rsp = i2c_slave_rsp_seq::type_id::create("slv_rsp");
            slv_rsp.nack_addr = 1'b1;

            axil_write(REG_PRESCALE, 32'h0000_0004);

            fork
                slv_rsp.start(p_sequencer.i2c_seqr);
                begin
                    axil_write(REG_DATA, 32'h0000_01AA);
                    axil_write(REG_COMMAND, 32'h0000_1550); // start + write + stop
                end
            join
            wait_i2c_idle();

            // Check miss_ack (bit 3) is set
            axil_read(REG_STATUS, status);
            if (status[3] !== 1'b1)
                `uvm_error("NACK_ERR", $sformatf("Expected Status.miss_ack (bit 3) == 1, got Status=0x%08h", status))
            else
                `uvm_info("NACK_PASS", $sformatf("Status.miss_ack asserted as expected: 0x%08h", status), UVM_LOW)

            // Clear miss_ack via W1C (write 1 to bit 3)
            axil_write(REG_STATUS, 32'h0000_0008);
            axil_read(REG_STATUS, status);
            if (status[3] !== 1'b0)
                `uvm_error("NACK_ERR", $sformatf("Expected Status.miss_ack cleared to 0 after W1C, got Status=0x%08h", status))
            else
                `uvm_info("NACK_PASS", "Status.miss_ack cleared cleanly via W1C", UVM_LOW)
        endtask
    endclass : i2c_nack_vseq

    class i2c_fifo_stress_vseq extends soc_i2c_base_vseq;
        `uvm_object_utils(i2c_fifo_stress_vseq)

        function new(string name = "i2c_fifo_stress_vseq");
            super.new(name);
        endfunction

        task body();
            bit [31:0] status;

            // 1. Overflow WRITE_FIFO (DEPTH=32 + 2 pipeline stages -> push 36 bytes while CMD_FIFO empty)
            for (int i = 0; i < 36; i++) begin
                axil_write(REG_DATA, 32'h0000_0100 | (i & 8'hFF));
            end
            axil_read(REG_STATUS, status);
            if (status[12] !== 1'b1 || status[13] !== 1'b1)
                `uvm_error("FIFO_ERR", $sformatf("Expected wr_full(12)=1 and wr_ovf(13)=1, got Status=0x%08h", status))
            else
                `uvm_info("FIFO_PASS", $sformatf("WRITE_FIFO full & overflow detected: Status=0x%08h", status), UVM_LOW)

            // 2. Overflow CMD_FIFO using slow Prescale so I2C engine stays busy on 1st command
            axil_write(REG_PRESCALE, 32'h0000_0200);
            for (int i = 0; i < 36; i++) begin
                axil_write(REG_COMMAND, 32'h0000_1550);
            end
            axil_read(REG_STATUS, status);
            if (status[9] !== 1'b1 || status[10] !== 1'b1)
                `uvm_error("FIFO_ERR", $sformatf("Expected cmd_full(9)=1 and cmd_ovf(10)=1, got Status=0x%08h", status))
            else
                `uvm_info("FIFO_PASS", $sformatf("CMD_FIFO full & overflow detected: Status=0x%08h", status), UVM_LOW)

            // 3. Clear cmd_ovf (bit 10) and wr_ovf (bit 13) via W1C
            axil_write(REG_STATUS, 32'h0000_2400);
            axil_read(REG_STATUS, status);
            if (status[10] !== 1'b0 || status[13] !== 1'b0)
                `uvm_error("FIFO_ERR", $sformatf("Expected cmd_ovf & wr_ovf cleared via W1C, got Status=0x%08h", status))
            else
                `uvm_info("FIFO_PASS", $sformatf("Overflow flags cleared cleanly via W1C: Status=0x%08h", status), UVM_LOW)
        endtask
    endclass : i2c_fifo_stress_vseq

    class i2c_prescale_vseq extends soc_i2c_base_vseq;
        `uvm_object_utils(i2c_prescale_vseq)

        function new(string name = "i2c_prescale_vseq");
            super.new(name);
        endfunction

        task measure_scl_period(input bit [15:0] prescale_val, input bit [7:0] wr_byte, output time scl_period);
            i2c_slave_rsp_seq slv_rsp = i2c_slave_rsp_seq::type_id::create("slv_rsp");
            time t1, t2;

            axil_write(REG_PRESCALE, {16'h0000, prescale_val});
            fork
                slv_rsp.start(p_sequencer.i2c_seqr);
                begin
                    axil_write(REG_DATA, {24'h0000_01, wr_byte});
                    axil_write(REG_COMMAND, 32'h0000_1550); // start + write + stop at 0x50
                end
                begin
                    // Measure period between 3rd and 4th rising SCL edge during transfer
                    repeat (3) @(posedge p_sequencer.i2c_vif.scl);
                    t1 = $time;
                    @(posedge p_sequencer.i2c_vif.scl);
                    t2 = $time;
                    scl_period = t2 - t1;
                end
            join
            wait_i2c_idle();
        endtask

        task body();
            time t_p1, t_p25;

            measure_scl_period(16'd1,  8'hA1, t_p1);
            `uvm_info("PRESCALE_INFO", $sformatf("Prescale=1  -> measured SCL period = %0t", t_p1), UVM_LOW)

            measure_scl_period(16'd25, 8'hB2, t_p25);
            `uvm_info("PRESCALE_INFO", $sformatf("Prescale=25 -> measured SCL period = %0t", t_p25), UVM_LOW)

            // RTL quarter-period uses delay_next = prescale (+ synchronizer/scl_rise cycles)
            if (t_p1 >= 40ns && t_p1 <= 160ns && t_p25 >= 1000ns && t_p25 <= 1200ns && t_p25 > (t_p1 * 6))
                `uvm_info("PRESCALE_PASS", $sformatf("SCL period scales cleanly: T(1)=%0t, T(25)=%0t", t_p1, t_p25), UVM_LOW)
            else
                `uvm_error("PRESCALE_ERR", $sformatf("Unexpected SCL period scaling: T(1)=%0t, T(25)=%0t", t_p1, t_p25))
        endtask
    endclass : i2c_prescale_vseq

    class i2c_addr_sweep_vseq extends soc_i2c_base_vseq;
        `uvm_object_utils(i2c_addr_sweep_vseq)

        function new(string name = "i2c_addr_sweep_vseq");
            super.new(name);
        endfunction

        task body();
            bit [6:0] addrs[3] = '{7'h24, 7'h50, 7'h7E};
            bit [31:0] status;

            axil_write(REG_PRESCALE, 32'h0000_0004);

            foreach (addrs[i]) begin
                i2c_slave_rsp_seq slv_rsp = i2c_slave_rsp_seq::type_id::create($sformatf("slv_rsp_%0d", i));
                bit [7:0] wr_byte = 8'h30 + i[7:0];

                p_sequencer.i2c_cfg.slave_addr      = addrs[i];
                p_sequencer.i2c_cfg.accept_any_addr = 1'b0;

                fork
                    slv_rsp.start(p_sequencer.i2c_seqr);
                    begin
                        axil_write(REG_DATA, {24'h0000_01, wr_byte});
                        axil_write(REG_COMMAND, 32'h0000_1500 | {25'd0, addrs[i]});
                    end
                join
                wait_i2c_idle();

                axil_read(REG_STATUS, status);
                if (status[3] !== 1'b0)
                    `uvm_error("ADDR_SWEEP_ERR", $sformatf("Unexpected NACK for slave addr 0x%02h (Status=0x%08h)", addrs[i], status))
                else
                    `uvm_info("ADDR_SWEEP_PASS", $sformatf("Address 0x%02h ACKed and wrote 0x%02h OK", addrs[i], wr_byte), UVM_LOW)
            end
        endtask
    endclass : i2c_addr_sweep_vseq

    //-------------------------------------------------------------------------
    // 7. Tests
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

    class i2c_single_write_test extends soc_i2c_base_test;
        `uvm_component_utils(i2c_single_write_test)

        function new(string name = "i2c_single_write_test", uvm_component parent = null);
            super.new(name, parent);
        endfunction

        task run_phase(uvm_phase phase);
            i2c_single_write_vseq vseq = i2c_single_write_vseq::type_id::create("vseq");
            phase.raise_objection(this);
            vseq.start(env.v_seqr);
            #100ns;
            phase.drop_objection(this);
        endtask
    endclass : i2c_single_write_test

    class i2c_single_read_test extends soc_i2c_base_test;
        `uvm_component_utils(i2c_single_read_test)

        function new(string name = "i2c_single_read_test", uvm_component parent = null);
            super.new(name, parent);
        endfunction

        task run_phase(uvm_phase phase);
            i2c_single_read_vseq vseq = i2c_single_read_vseq::type_id::create("vseq");
            phase.raise_objection(this);
            vseq.start(env.v_seqr);
            #100ns;
            phase.drop_objection(this);
        endtask
    endclass : i2c_single_read_test

    class i2c_rstart_test extends soc_i2c_base_test;
        `uvm_component_utils(i2c_rstart_test)

        function new(string name = "i2c_rstart_test", uvm_component parent = null);
            super.new(name, parent);
        endfunction

        task run_phase(uvm_phase phase);
            i2c_rstart_vseq vseq = i2c_rstart_vseq::type_id::create("vseq");
            phase.raise_objection(this);
            vseq.start(env.v_seqr);
            #100ns;
            phase.drop_objection(this);
        endtask
    endclass : i2c_rstart_test

    class i2c_nack_test extends soc_i2c_base_test;
        `uvm_component_utils(i2c_nack_test)

        function new(string name = "i2c_nack_test", uvm_component parent = null);
            super.new(name, parent);
        endfunction

        task run_phase(uvm_phase phase);
            i2c_nack_vseq vseq = i2c_nack_vseq::type_id::create("vseq");
            phase.raise_objection(this);
            env.scb.expect_nack_abort = 1'b1;
            vseq.start(env.v_seqr);
            #100ns;
            phase.drop_objection(this);
        endtask
    endclass : i2c_nack_test

    class i2c_fifo_stress_test extends soc_i2c_base_test;
        `uvm_component_utils(i2c_fifo_stress_test)

        function new(string name = "i2c_fifo_stress_test", uvm_component parent = null);
            super.new(name, parent);
        endfunction

        task run_phase(uvm_phase phase);
            i2c_fifo_stress_vseq vseq = i2c_fifo_stress_vseq::type_id::create("vseq");
            phase.raise_objection(this);
            env.scb.enable_sb = 1'b0;
            vseq.start(env.v_seqr);
            #100ns;
            phase.drop_objection(this);
        endtask
    endclass : i2c_fifo_stress_test

    class i2c_prescale_test extends soc_i2c_base_test;
        `uvm_component_utils(i2c_prescale_test)

        function new(string name = "i2c_prescale_test", uvm_component parent = null);
            super.new(name, parent);
        endfunction

        task run_phase(uvm_phase phase);
            i2c_prescale_vseq vseq = i2c_prescale_vseq::type_id::create("vseq");
            phase.raise_objection(this);
            vseq.start(env.v_seqr);
            #100ns;
            phase.drop_objection(this);
        endtask
    endclass : i2c_prescale_test

    class i2c_addr_sweep_test extends soc_i2c_base_test;
        `uvm_component_utils(i2c_addr_sweep_test)

        function new(string name = "i2c_addr_sweep_test", uvm_component parent = null);
            super.new(name, parent);
        endfunction

        task run_phase(uvm_phase phase);
            i2c_addr_sweep_vseq vseq = i2c_addr_sweep_vseq::type_id::create("vseq");
            phase.raise_objection(this);
            vseq.start(env.v_seqr);
            #100ns;
            phase.drop_objection(this);
        endtask
    endclass : i2c_addr_sweep_test

endpackage : soc_i2c_pkg
