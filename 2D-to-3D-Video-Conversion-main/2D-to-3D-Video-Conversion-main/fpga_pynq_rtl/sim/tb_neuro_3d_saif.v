// =============================================================================
// Testbench: tb_neuro_3d_saif
// Description:
//   SAIF switching-activity benchmark testbench for post-implementation
//   netlist power comparison in Vivado 2018.2:
//     - Sparse Neuromorphic Mode (default): power_gate_en = 1
//     - Dense Synchronous Mode (+define+DENSE_MODE or +DENSE): power_gate_en = 0
//   Drives 1 seed frame + 4 sparse-motion frames (small 12x12 moving object
//   in a 64x48 scene -> ~94% static sparsity).
// =============================================================================
`timescale 1ns / 1ps

module tb_neuro_3d_saif;

    localparam integer DATA_WIDTH = 32;
    localparam integer W = 64;
    localparam integer H = 48;

    reg aclk = 1'b0;
    always #5 aclk = ~aclk; // 100 MHz

    reg aresetn = 1'b0;

    reg  [5:0]  awaddr = 6'd0;
    reg  [2:0]  awprot = 3'd0;
    reg         awvalid = 1'b0;
    wire        awready;
    reg  [31:0] wdata = 32'd0;
    reg  [3:0]  wstrb = 4'hF;
    reg         wvalid = 1'b0;
    wire        wready;
    wire [1:0]  bresp;
    wire        bvalid;
    reg         bready = 1'b0;
    reg  [5:0]  araddr = 6'd0;
    reg  [2:0]  arprot = 3'd0;
    reg         arvalid = 1'b0;
    wire        arready;
    wire [31:0] rdata;
    wire [1:0]  rresp;
    wire        rvalid;
    reg         rready = 1'b0;

    reg  [DATA_WIDTH-1:0] s_tdata = 32'd0;
    reg  [3:0]            s_tkeep = 4'hF;
    reg                   s_tvalid = 1'b0;
    wire                  s_tready;
    reg                   s_tuser = 1'b0;
    reg                   s_tlast = 1'b0;

    wire [DATA_WIDTH-1:0] m_tdata;
    wire [3:0]            m_tkeep;
    wire                  m_tvalid;
    reg                   m_tready = 1'b1;
    wire                  m_tuser;
    wire                  m_tlast;

    neuro_3d_rtl_top dut (
        .aclk               (aclk),
        .aresetn            (aresetn),
        .s_axi_ctrl_awaddr  (awaddr),
        .s_axi_ctrl_awprot  (awprot),
        .s_axi_ctrl_awvalid (awvalid),
        .s_axi_ctrl_awready (awready),
        .s_axi_ctrl_wdata   (wdata),
        .s_axi_ctrl_wstrb   (wstrb),
        .s_axi_ctrl_wvalid  (wvalid),
        .s_axi_ctrl_wready  (wready),
        .s_axi_ctrl_bresp   (bresp),
        .s_axi_ctrl_bvalid  (bvalid),
        .s_axi_ctrl_bready  (bready),
        .s_axi_ctrl_araddr  (araddr),
        .s_axi_ctrl_arprot  (arprot),
        .s_axi_ctrl_arvalid (arvalid),
        .s_axi_ctrl_arready (arready),
        .s_axi_ctrl_rdata   (rdata),
        .s_axi_ctrl_rresp   (rresp),
        .s_axi_ctrl_rvalid  (rvalid),
        .s_axi_ctrl_rready  (rready),
        .s_axis_tdata       (s_tdata),
        .s_axis_tkeep       (s_tkeep),
        .s_axis_tvalid      (s_tvalid),
        .s_axis_tready      (s_tready),
        .s_axis_tuser       (s_tuser),
        .s_axis_tlast       (s_tlast),
        .m_axis_tdata       (m_tdata),
        .m_axis_tkeep       (m_tkeep),
        .m_axis_tvalid      (m_tvalid),
        .m_axis_tready      (m_tready),
        .m_axis_tuser       (m_tuser),
        .m_axis_tlast       (m_tlast)
    );

    task axi_write;
        input [5:0]  addr;
        input [31:0] data;
        begin
            @(posedge aclk);
            awaddr  <= addr;
            awvalid <= 1'b1;
            wdata   <= data;
            wstrb   <= 4'hF;
            wvalid  <= 1'b1;
            bready  <= 1'b1;
            wait (awready && wready);
            @(posedge aclk);
            awvalid <= 1'b0;
            wvalid  <= 1'b0;
            wait (bvalid);
            @(posedge aclk);
            bready  <= 1'b0;
        end
    endtask

    task send_frame;
        input integer box_x0;
        input integer box_y0;
        input integer box_w;
        input integer box_h;
        integer x, y;
        reg [7:0] pix;
        begin
            for (y = 0; y < H; y = y + 1) begin
                for (x = 0; x < W; x = x + 1) begin
                    if (x >= box_x0 && x < (box_x0 + box_w) &&
                        y >= box_y0 && y < (box_y0 + box_h))
                        pix = 8'd220;
                    else
                        pix = 8'd24;

                    @(posedge aclk);
                    while (!s_tready) @(posedge aclk);
                    s_tvalid <= 1'b1;
                    s_tdata  <= {8'h00, pix, pix, pix};
                    s_tuser  <= (x == 0 && y == 0);
                    s_tlast  <= (x == (W - 1) && y == (H - 1));
                end
            end
            @(posedge aclk);
            while (!s_tready) @(posedge aclk);
            s_tvalid <= 1'b0;
            s_tuser  <= 1'b0;
            s_tlast  <= 1'b0;
            repeat (16) @(posedge aclk);
        end
    endtask

    reg dense_mode;

    initial begin
        dense_mode = $test$plusargs("DENSE");
        aresetn = 1'b0;
        repeat (10) @(posedge aclk);
        aresetn = 1'b1;
        repeat (5) @(posedge aclk);

        axi_write(6'h04, W);
        axi_write(6'h08, H);
        axi_write(6'h0C, (32'd3 << 16) | (32'd1 << 8) | 32'd4);
        axi_write(6'h10, (32'd8 << 16) | (32'd3 << 8) | 32'd6);
        axi_write(6'h14, 32'd12);

        if (dense_mode) begin
            $display("[SAIF_TB] Running DENSE BASELINE (power_gate_en=0)...");
            axi_write(6'h00, 32'h0000_0051); // enable=1, power_gate_en=0, stream_mode=1
        end else begin
            $display("[SAIF_TB] Running NEUROMORPHIC SPARSE (power_gate_en=1)...");
            axi_write(6'h00, 32'h0000_0059); // enable=1, power_gate_en=1, stream_mode=1
        end
        repeat (20) @(posedge aclk);

        // Seed + 4 sparse-motion frames (~94% static background)
        send_frame(10, 16, 12, 12);
        send_frame(14, 16, 12, 12);
        send_frame(18, 16, 12, 12);
        send_frame(22, 16, 12, 12);
        send_frame(22, 16, 12, 12); // static tail frame

        $display("[SAIF_TB] Completed 5-frame sequence.");
        $finish;
    end

endmodule
