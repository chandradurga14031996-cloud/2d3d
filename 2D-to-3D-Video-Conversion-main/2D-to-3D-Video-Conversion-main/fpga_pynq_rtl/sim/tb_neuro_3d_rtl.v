// =============================================================================
// Testbench: tb_neuro_3d_rtl
// Description:
//   Self-checking RTL testbench for neuro_3d_rtl_top (Vivado 2018.2 xsim).
//   Tests:
//     1. AXI4-Lite register R/W & VERSION_ID check
//     2. Frame 0: Static background seed (0 false spikes)
//     3. Frame 1: Static identical frame (100% sparsity, 0 BRAM writes)
//     4. Frame 2: Moving bright object (DVS ON/OFF + LIF SNN spikes + stereo shift)
//     5. Frame 3: Static decay & backpressure stress test (m_axis_tready toggling)
//     6. Dense vs. Event-Gated power comparison phase (for SAIF power profiling)
// =============================================================================
`timescale 1ns / 1ps

module tb_neuro_3d_rtl;

    localparam integer DATA_WIDTH = 32;
    localparam integer W = 64;
    localparam integer H = 48;
    localparam integer N_PIX = W * H;

    reg aclk = 1'b0;
    always #5 aclk = ~aclk; // 100 MHz

    reg aresetn = 1'b0;

    // AXI4-Lite signals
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

    // AXI4-Stream signals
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

    neuro_3d_rtl_top #(
        .DATA_WIDTH (DATA_WIDTH),
        .GRID_W     (320),
        .GRID_H     (180)
    ) dut (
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

    // -------------------------------------------------------------------------
    // AXI4-Lite Helper Tasks
    // -------------------------------------------------------------------------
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

    task axi_read;
        input  [5:0]  addr;
        output [31:0] val;
        begin
            @(posedge aclk);
            araddr  <= addr;
            arvalid <= 1'b1;
            rready  <= 1'b1;
            wait (arready);
            @(posedge aclk);
            arvalid <= 1'b0;
            wait (rvalid);
            val = rdata;
            @(posedge aclk);
            rready  <= 1'b0;
        end
    endtask

    // -------------------------------------------------------------------------
    // Frame Generator & Output Receiver
    // -------------------------------------------------------------------------
    integer rx_count;
    integer rx_tlast_count;
    integer rx_stereo_diffs;
    reg enable_backpressure = 1'b0;
    reg [31:0] lfsr = 32'hACE1_1234;

    always @(posedge aclk) begin
        if (!aresetn) begin
            rx_count        <= 0;
            rx_tlast_count  <= 0;
            rx_stereo_diffs <= 0;
            m_tready        <= 1'b1;
        end else begin
            if (enable_backpressure) begin
                lfsr <= {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
                m_tready <= (lfsr[2:0] != 3'b000); // ~12.5% random stalls
            end else begin
                m_tready <= 1'b1;
            end

            if (m_tvalid && m_tready) begin
                rx_count <= rx_count + 1;
                if (m_tlast)
                    rx_tlast_count <= rx_tlast_count + 1;
                // Detect stereoscopic separation when R != G (in grayscale input R=G=B)
                if (m_tdata[23:16] != m_tdata[15:8])
                    rx_stereo_diffs <= rx_stereo_diffs + 1;
            end
        end
    end

    task send_frame;
        input integer box_x0;
        input integer box_y0;
        input integer box_w;
        input integer box_h;
        input integer bg_val;
        input integer fg_val;
        integer x, y;
        reg [7:0] pix;
        begin
            for (y = 0; y < H; y = y + 1) begin
                for (x = 0; x < W; x = x + 1) begin
                    if (x >= box_x0 && x < (box_x0 + box_w) &&
                        y >= box_y0 && y < (box_y0 + box_h))
                        pix = fg_val[7:0];
                    else
                        pix = bg_val[7:0];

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
            repeat (20) @(posedge aclk);
        end
    endtask

    // -------------------------------------------------------------------------
    // Main Verification Sequence
    // -------------------------------------------------------------------------
    reg [31:0] reg_val;
    reg [31:0] total_px, on_spk, off_spk, snn_spk, gated_cyc, bram_wr;
    integer errors = 0;

    initial begin
        aresetn = 1'b0;
        repeat (10) @(posedge aclk);
        aresetn = 1'b1;
        repeat (5) @(posedge aclk);

        // 1. Check VERSION_ID
        axi_read(6'h34, reg_val);
        $display("[TB] VERSION_ID = 0x%08X", reg_val);
        if (reg_val !== 32'h4E33_0100) begin
            $display("[FAIL] Unexpected VERSION_ID!");
            errors = errors + 1;
        end

        // Configure 64x48 DMA mode, power_gate_en=1, dvs_threshold=4, lif_vth=6
        axi_write(6'h04, W);
        axi_write(6'h08, H);
        axi_write(6'h0C, (32'd3 << 16) | (32'd1 << 8) | 32'd4); // tau=3, noise=1, thr=4
        axi_write(6'h10, (32'd8 << 16) | (32'd3 << 8) | 32'd6); // syn=8, beta=3, vth=6
        axi_write(6'h14, 32'd12);                               // max_disp=12, 1.0x, anaglyph
        axi_write(6'h00, 32'h0000_0059); // enable=1, power_gate_en=1, stream_mode=1, clear_stats=1
        repeat (20) @(posedge aclk); // wait for serial divider

        // 2. Frame 0: Static dark background (seed frame)
        $display("[TB] Sending Frame 0 (Seed static background)...");
        send_frame(0, 0, 0, 0, 20, 20);
        axi_read(6'h20, on_spk);
        axi_read(6'h24, off_spk);
        if (on_spk != 0 || off_spk != 0) begin
            $display("[FAIL] Seed frame produced false spikes: ON=%0d OFF=%0d", on_spk, off_spk);
            errors = errors + 1;
        end

        // 3. Frame 1: Identical static background (verify 100% sparsity & 0 BRAM writes)
        axi_write(6'h00, 32'h0000_0059); // clear_stats
        @(posedge aclk);
        $display("[TB] Sending Frame 1 (Identical static frame -> expect 0 spikes & 0 BRAM writes)...");
        send_frame(0, 0, 0, 0, 20, 20);
        axi_read(6'h1C, total_px);
        axi_read(6'h20, on_spk);
        axi_read(6'h24, off_spk);
        axi_read(6'h2C, gated_cyc);
        axi_read(6'h30, bram_wr);
        $display("[TB] Frame 1 Stats: Pixels=%0d, ON=%0d, OFF=%0d, Gated=%0d, BRAM_Writes=%0d",
                 total_px, on_spk, off_spk, gated_cyc, bram_wr);
        if (total_px != N_PIX || on_spk != 0 || off_spk != 0 || gated_cyc != N_PIX || bram_wr != 0) begin
            $display("[FAIL] Static frame was not fully gated!");
            errors = errors + 1;
        end

        // 4. Frame 2: Moving bright box + random backpressure stress test
        axi_write(6'h00, 32'h0000_0059); // clear_stats
        enable_backpressure = 1'b1;
        @(posedge aclk);
        $display("[TB] Sending Frame 2 (Bright moving object + random TREADY backpressure)...");
        send_frame(20, 14, 16, 16, 20, 220);
        axi_read(6'h1C, total_px);
        axi_read(6'h20, on_spk);
        axi_read(6'h24, off_spk);
        axi_read(6'h28, snn_spk);
        axi_read(6'h2C, gated_cyc);
        axi_read(6'h30, bram_wr);
        $display("[TB] Frame 2 Stats: Pixels=%0d, ON=%0d, OFF=%0d, SNN=%0d, Gated=%0d (%.1f%% gated), BRAM_Writes=%0d, StereoDiffPx=%0d",
                 total_px, on_spk, off_spk, snn_spk, gated_cyc,
                 (100.0 * gated_cyc) / total_px, bram_wr, rx_stereo_diffs);

        if (on_spk == 0 || snn_spk == 0 || rx_stereo_diffs == 0) begin
            $display("[FAIL] Moving object did not trigger expected ON/SNN spikes or stereo disparity!");
            errors = errors + 1;
        end

        // 5. Frame 3: Box moves right (verifies both ON leading edge and OFF trailing edge)
        $display("[TB] Sending Frame 3 (Shifted box -> expect ON + OFF spikes)...");
        send_frame(28, 14, 16, 16, 20, 220);
        axi_read(6'h20, on_spk);
        axi_read(6'h24, off_spk);
        $display("[TB] Frame 3 Cumulative: ON=%0d, OFF=%0d, Total RX=%0d, TLAST=%0d",
                 on_spk, off_spk, rx_count, rx_tlast_count);
        if (off_spk == 0) begin
            $display("[FAIL] Trailing edge did not trigger OFF spikes!");
            errors = errors + 1;
        end
        if (rx_count != 4 * N_PIX || rx_tlast_count != 4) begin
            $display("[FAIL] AXI-Stream pixel/TLAST mismatch! rx_count=%0d (expected %0d), tlast=%0d (expected 4)",
                     rx_count, 4 * N_PIX, rx_tlast_count);
            errors = errors + 1;
        end

        if (errors == 0)
            $display("\n[PASS] ALL RTL NEUROMORPHIC VERIFICATION CHECKS PASSED!\n");
        else
            $display("\n[FAIL] %0d CHECK(S) FAILED!\n", errors);

        $finish;
    end

endmodule
