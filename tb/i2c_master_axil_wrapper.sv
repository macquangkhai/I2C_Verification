`timescale 1ns / 1ps

//-----------------------------------------------------------------------------
// Module: i2c_master_axil_wrapper
// Description:
//   Adapter wrapper connecting AXI4 VIP interface (axi_if) and I2C VIP
//   interface (i2c_intf) to the AXI4-Lite I2C Master DUT (i2c_master_axil).
//-----------------------------------------------------------------------------
module i2c_master_axil_wrapper #(
    parameter int DEFAULT_PRESCALE = 1,
    parameter int CMD_FIFO_DEPTH   = 32,
    parameter int WRITE_FIFO_DEPTH = 32,
    parameter int READ_FIFO_DEPTH  = 32
) (
    axi_if   axi_vif,
    i2c_intf i2c_vif
);

    // Latch AXI4 transaction IDs so BID / RID match AWID / ARID
    logic [axi_defs::ID_WIDTH-1:0] awid_q;
    logic [axi_defs::ID_WIDTH-1:0] arid_q;

    always_ff @(posedge axi_vif.ACLK or negedge axi_vif.ARESETn) begin
        if (!axi_vif.ARESETn) begin
            awid_q <= '0;
            arid_q <= '0;
        end else begin
            if (axi_vif.AWVALID && axi_vif.AWREADY)
                awid_q <= axi_vif.AWID;
            if (axi_vif.ARVALID && axi_vif.ARREADY)
                arid_q <= axi_vif.ARID;
        end
    end

    assign axi_vif.BID   = awid_q;
    assign axi_vif.RID   = arid_q;
    assign axi_vif.RLAST = 1'b1; // AXI4-Lite always transfers 1 beat

    // Open-drain I2C wires
    wire i2c_scl_i;
    wire i2c_scl_o;
    wire i2c_scl_t;
    wire i2c_sda_i;
    wire i2c_sda_o;
    wire i2c_sda_t;

    assign i2c_vif.scl = i2c_scl_t ? 1'bz : i2c_scl_o;
    assign i2c_scl_i   = i2c_vif.scl;

    assign i2c_vif.sda = i2c_sda_t ? 1'bz : i2c_sda_o;
    assign i2c_sda_i   = i2c_vif.sda;

    // Instantiate DUT
    i2c_master_axil #(
        .DEFAULT_PRESCALE (DEFAULT_PRESCALE),
        .FIXED_PRESCALE   (0),
        .CMD_FIFO         (1),
        .CMD_FIFO_DEPTH   (CMD_FIFO_DEPTH),
        .WRITE_FIFO       (1),
        .WRITE_FIFO_DEPTH (WRITE_FIFO_DEPTH),
        .READ_FIFO        (1),
        .READ_FIFO_DEPTH  (READ_FIFO_DEPTH)
    ) u_i2c_master_axil (
        .clk           (axi_vif.ACLK),
        .rst           (~axi_vif.ARESETn),

        // AXI4-Lite Slave Interface
        .s_axil_awaddr (axi_vif.AWADDR[3:0]),
        .s_axil_awprot (3'b000),
        .s_axil_awvalid(axi_vif.AWVALID),
        .s_axil_awready(axi_vif.AWREADY),

        .s_axil_wdata  (axi_vif.WDATA),
        .s_axil_wstrb  (axi_vif.WSTRB),
        .s_axil_wvalid (axi_vif.WVALID),
        .s_axil_wready (axi_vif.WREADY),

        .s_axil_bresp  (axi_vif.BRESP),
        .s_axil_bvalid (axi_vif.BVALID),
        .s_axil_bready (axi_vif.BREADY),

        .s_axil_araddr (axi_vif.ARADDR[3:0]),
        .s_axil_arprot (3'b000),
        .s_axil_arvalid(axi_vif.ARVALID),
        .s_axil_arready(axi_vif.ARREADY),

        .s_axil_rdata  (axi_vif.RDATA),
        .s_axil_rresp  (axi_vif.RRESP),
        .s_axil_rvalid (axi_vif.RVALID),
        .s_axil_rready (axi_vif.RREADY),

        // I2C Open-Drain Interface
        .i2c_scl_i     (i2c_scl_i),
        .i2c_scl_o     (i2c_scl_o),
        .i2c_scl_t     (i2c_scl_t),
        .i2c_sda_i     (i2c_sda_i),
        .i2c_sda_o     (i2c_sda_o),
        .i2c_sda_t     (i2c_sda_t)
    );

endmodule : i2c_master_axil_wrapper
