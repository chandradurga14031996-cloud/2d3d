// =============================================================================
// Module: neuro_axi_lite_ctrl
// Description:
//   AXI4-Lite Slave control and hardware neuromorphic telemetry register bank.
//
// Register Map (byte offsets):
//   0x00 : CTRL
//          [0] core_enable     (default 1)
//          [1] bypass_mode     (default 0)
//          [2] invert_depth    (default 0)
//          [3] power_gate_en   (default 1 - enables event-driven SNN/BRAM gating)
//          [4] stream_mode     (0 = Video TUSER/TLAST, 1 = DMA frame counters)
//          [5] soft_reset      (self-clearing 1-cycle pulse on write 1)
//          [6] clear_stats     (self-clearing 1-cycle pulse on write 1)
//   0x04 : FRAME_WIDTH       ([15:0], default 640)
//   0x08 : FRAME_HEIGHT      ([15:0], default 360)
//   0x0C : DVS_PARAM
//          [5:0]   dvs_threshold (default 6)
//          [13:8]  noise_floor   (default 1)
//          [18:16] tau_shift     (default 3 -> decay 1/8)
//   0x10 : LIF_PARAM
//          [4:0]   lif_vth       (default 12)
//          [10:8]  beta_shift    (default 3 -> leak 1/8)
//          [20:16] syn_weight    (default 8)
//   0x14 : STEREO_PARAM
//          [4:0]   max_disparity  (default 16)
//          [9:8]   strength_shift (0=1x, 1=0.5x, 2=2x)
//          [17:16] depth_mode     (0=3D anaglyph, 1=depth grayscale, 2=DVS spikes)
//   0x18 : STATUS            (RO: [31:16]=frame_count, [0]=frame_active)
//   0x1C : STAT_TOTAL_PIXELS (RO)
//   0x20 : STAT_ON_SPIKES    (RO)
//   0x24 : STAT_OFF_SPIKES   (RO)
//   0x28 : STAT_SNN_SPIKES   (RO)
//   0x2C : STAT_GATED_CYCLES (RO)
//   0x30 : STAT_BRAM_WRITES  (RO)
//   0x34 : VERSION_ID        (RO: 32'h4E33_0100)
// =============================================================================
`timescale 1ns / 1ps

module neuro_axi_lite_ctrl #(
    parameter integer C_S_AXI_ADDR_WIDTH = 6,
    parameter integer C_S_AXI_DATA_WIDTH = 32
)(
    input  wire                                S_AXI_ACLK,
    input  wire                                S_AXI_ARESETN,

    // Write address channel
    input  wire [C_S_AXI_ADDR_WIDTH-1:0]       S_AXI_AWADDR,
    input  wire [2:0]                          S_AXI_AWPROT,
    input  wire                                S_AXI_AWVALID,
    output wire                                S_AXI_AWREADY,

    // Write data channel
    input  wire [C_S_AXI_DATA_WIDTH-1:0]       S_AXI_WDATA,
    input  wire [(C_S_AXI_DATA_WIDTH/8)-1:0]   S_AXI_WSTRB,
    input  wire                                S_AXI_WVALID,
    output wire                                S_AXI_WREADY,

    // Write response channel
    output wire [1:0]                          S_AXI_BRESP,
    output wire                                S_AXI_BVALID,
    input  wire                                S_AXI_BREADY,

    // Read address channel
    input  wire [C_S_AXI_ADDR_WIDTH-1:0]       S_AXI_ARADDR,
    input  wire [2:0]                          S_AXI_ARPROT,
    input  wire                                S_AXI_ARVALID,
    output wire                                S_AXI_ARREADY,

    // Read data channel
    output wire [C_S_AXI_DATA_WIDTH-1:0]       S_AXI_RDATA,
    output wire [1:0]                          S_AXI_RRESP,
    output wire                                S_AXI_RVALID,
    input  wire                                S_AXI_RREADY,

    // Configuration outputs
    output reg                                 cfg_enable,
    output reg                                 cfg_bypass_mode,
    output reg                                 cfg_invert_depth,
    output reg                                 cfg_power_gate_en,
    output reg                                 cfg_stream_mode,
    output reg                                 cfg_soft_reset_pulse,
    output reg                                 cfg_clear_stats_pulse,
    output reg  [15:0]                         cfg_width,
    output reg  [15:0]                         cfg_height,
    output reg  [5:0]                          cfg_dvs_threshold,
    output reg  [5:0]                          cfg_noise_floor,
    output reg  [2:0]                          cfg_tau_shift,
    output reg  [4:0]                          cfg_lif_vth,
    output reg  [2:0]                          cfg_beta_shift,
    output reg  [4:0]                          cfg_syn_weight,
    output reg  [4:0]                          cfg_max_disparity,
    output reg  [1:0]                          cfg_strength_shift,
    output reg  [1:0]                          cfg_depth_mode,

    // Telemetry inputs
    input  wire                                stat_frame_active,
    input  wire [15:0]                         stat_frame_count,
    input  wire [31:0]                         stat_total_pixels,
    input  wire [31:0]                         stat_on_spikes,
    input  wire [31:0]                         stat_off_spikes,
    input  wire [31:0]                         stat_snn_spikes,
    input  wire [31:0]                         stat_gated_cycles,
    input  wire [31:0]                         stat_bram_writes
);

    reg [C_S_AXI_ADDR_WIDTH-1:0] axi_awaddr;
    reg                          axi_awready;
    reg                          axi_wready;
    reg [1:0]                    axi_bresp;
    reg                          axi_bvalid;
    reg [C_S_AXI_ADDR_WIDTH-1:0] axi_araddr;
    reg                          axi_arready;
    reg [C_S_AXI_DATA_WIDTH-1:0] axi_rdata;
    reg [1:0]                    axi_rresp;
    reg                          axi_rvalid;
    reg                          aw_en;

    assign S_AXI_AWREADY = axi_awready;
    assign S_AXI_WREADY  = axi_wready;
    assign S_AXI_BRESP   = axi_bresp;
    assign S_AXI_BVALID  = axi_bvalid;
    assign S_AXI_ARREADY = axi_arready;
    assign S_AXI_RDATA   = axi_rdata;
    assign S_AXI_RRESP   = axi_rresp;
    assign S_AXI_RVALID  = axi_rvalid;

    wire slv_reg_wren = axi_wready && S_AXI_WVALID && axi_awready && S_AXI_AWVALID;
    wire slv_reg_rden = axi_arready && S_AXI_ARVALID && ~axi_rvalid;

    // Write address handshake
    always @(posedge S_AXI_ACLK) begin
        if (!S_AXI_ARESETN) begin
            axi_awready <= 1'b0;
            aw_en       <= 1'b1;
            axi_awaddr  <= {C_S_AXI_ADDR_WIDTH{1'b0}};
        end else begin
            if (~axi_awready && S_AXI_AWVALID && S_AXI_WVALID && aw_en) begin
                axi_awready <= 1'b1;
                aw_en       <= 1'b0;
                axi_awaddr  <= S_AXI_AWADDR;
            end else if (S_AXI_BREADY && axi_bvalid) begin
                aw_en       <= 1'b1;
                axi_awready <= 1'b0;
            end else begin
                axi_awready <= 1'b0;
            end
        end
    end

    // Write data handshake
    always @(posedge S_AXI_ACLK) begin
        if (!S_AXI_ARESETN) begin
            axi_wready <= 1'b0;
        end else begin
            if (~axi_wready && S_AXI_WVALID && S_AXI_AWVALID && aw_en) begin
                axi_wready <= 1'b1;
            end else begin
                axi_wready <= 1'b0;
            end
        end
    end

    // Write response
    always @(posedge S_AXI_ACLK) begin
        if (!S_AXI_ARESETN) begin
            axi_bvalid <= 1'b0;
            axi_bresp  <= 2'b00;
        end else begin
            if (slv_reg_wren && ~axi_bvalid) begin
                axi_bvalid <= 1'b1;
                axi_bresp  <= 2'b00;
            end else if (S_AXI_BREADY && axi_bvalid) begin
                axi_bvalid <= 1'b0;
            end
        end
    end

    // Register writes
    always @(posedge S_AXI_ACLK) begin
        if (!S_AXI_ARESETN) begin
            cfg_enable            <= 1'b1;
            cfg_bypass_mode       <= 1'b0;
            cfg_invert_depth      <= 1'b0;
            cfg_power_gate_en     <= 1'b1;
            cfg_stream_mode       <= 1'b1; // Default DMA frame-buffer mode
            cfg_soft_reset_pulse  <= 1'b0;
            cfg_clear_stats_pulse <= 1'b0;
            cfg_width             <= 16'd640;
            cfg_height            <= 16'd360;
            cfg_dvs_threshold     <= 6'd6;
            cfg_noise_floor       <= 6'd1;
            cfg_tau_shift         <= 3'd3;
            cfg_lif_vth           <= 5'd12;
            cfg_beta_shift        <= 3'd3;
            cfg_syn_weight        <= 5'd8;
            cfg_max_disparity     <= 5'd16;
            cfg_strength_shift    <= 2'd0;
            cfg_depth_mode        <= 2'd0;
        end else begin
            cfg_soft_reset_pulse  <= 1'b0;
            cfg_clear_stats_pulse <= 1'b0;

            if (slv_reg_wren) begin
                case (axi_awaddr[5:2])
                    4'h0: begin // 0x00 CTRL
                        if (S_AXI_WSTRB[0]) begin
                            cfg_enable            <= S_AXI_WDATA[0];
                            cfg_bypass_mode       <= S_AXI_WDATA[1];
                            cfg_invert_depth      <= S_AXI_WDATA[2];
                            cfg_power_gate_en     <= S_AXI_WDATA[3];
                            cfg_stream_mode       <= S_AXI_WDATA[4];
                            cfg_soft_reset_pulse  <= S_AXI_WDATA[5];
                            cfg_clear_stats_pulse <= S_AXI_WDATA[6];
                        end
                    end
                    4'h1: begin // 0x04 FRAME_WIDTH
                        if (S_AXI_WSTRB[0]) cfg_width[7:0]  <= S_AXI_WDATA[7:0];
                        if (S_AXI_WSTRB[1]) cfg_width[15:8] <= S_AXI_WDATA[15:8];
                    end
                    4'h2: begin // 0x08 FRAME_HEIGHT
                        if (S_AXI_WSTRB[0]) cfg_height[7:0]  <= S_AXI_WDATA[7:0];
                        if (S_AXI_WSTRB[1]) cfg_height[15:8] <= S_AXI_WDATA[15:8];
                    end
                    4'h3: begin // 0x0C DVS_PARAM
                        if (S_AXI_WSTRB[0]) cfg_dvs_threshold <= S_AXI_WDATA[5:0];
                        if (S_AXI_WSTRB[1]) cfg_noise_floor   <= S_AXI_WDATA[13:8];
                        if (S_AXI_WSTRB[2]) cfg_tau_shift     <= S_AXI_WDATA[18:16];
                    end
                    4'h4: begin // 0x10 LIF_PARAM
                        if (S_AXI_WSTRB[0]) cfg_lif_vth    <= S_AXI_WDATA[4:0];
                        if (S_AXI_WSTRB[1]) cfg_beta_shift <= S_AXI_WDATA[10:8];
                        if (S_AXI_WSTRB[2]) cfg_syn_weight <= S_AXI_WDATA[20:16];
                    end
                    4'h5: begin // 0x14 STEREO_PARAM
                        if (S_AXI_WSTRB[0]) cfg_max_disparity  <= S_AXI_WDATA[4:0];
                        if (S_AXI_WSTRB[1]) cfg_strength_shift <= S_AXI_WDATA[9:8];
                        if (S_AXI_WSTRB[2]) cfg_depth_mode     <= S_AXI_WDATA[17:16];
                    end
                    default: ;
                endcase
            end
        end
    end

    // Read address handshake
    always @(posedge S_AXI_ACLK) begin
        if (!S_AXI_ARESETN) begin
            axi_arready <= 1'b0;
            axi_araddr  <= {C_S_AXI_ADDR_WIDTH{1'b0}};
        end else begin
            if (~axi_arready && S_AXI_ARVALID) begin
                axi_arready <= 1'b1;
                axi_araddr  <= S_AXI_ARADDR;
            end else begin
                axi_arready <= 1'b0;
            end
        end
    end

    // Read data mux
    always @(posedge S_AXI_ACLK) begin
        if (!S_AXI_ARESETN) begin
            axi_rvalid <= 1'b0;
            axi_rresp  <= 2'b00;
            axi_rdata  <= 32'd0;
        end else begin
            if (slv_reg_rden) begin
                axi_rvalid <= 1'b1;
                axi_rresp  <= 2'b00;
                case (axi_araddr[5:2])
                    4'h0: axi_rdata <= {25'd0, 2'b00, cfg_stream_mode, cfg_power_gate_en, cfg_invert_depth, cfg_bypass_mode, cfg_enable};
                    4'h1: axi_rdata <= {16'd0, cfg_width};
                    4'h2: axi_rdata <= {16'd0, cfg_height};
                    4'h3: axi_rdata <= {13'd0, cfg_tau_shift, 2'd0, cfg_noise_floor, 2'd0, cfg_dvs_threshold};
                    4'h4: axi_rdata <= {11'd0, cfg_syn_weight, 5'd0, cfg_beta_shift, 3'd0, cfg_lif_vth};
                    4'h5: axi_rdata <= {14'd0, cfg_depth_mode, 6'd0, cfg_strength_shift, 3'd0, cfg_max_disparity};
                    4'h6: axi_rdata <= {stat_frame_count, 15'd0, stat_frame_active};
                    4'h7: axi_rdata <= stat_total_pixels;
                    4'h8: axi_rdata <= stat_on_spikes;
                    4'h9: axi_rdata <= stat_off_spikes;
                    4'hA: axi_rdata <= stat_snn_spikes;
                    4'hB: axi_rdata <= stat_gated_cycles;
                    4'hC: axi_rdata <= stat_bram_writes;
                    4'hD: axi_rdata <= 32'h4E33_0100;
                    default: axi_rdata <= 32'd0;
                endcase
            end else if (axi_rvalid && S_AXI_RREADY) begin
                axi_rvalid <= 1'b0;
            end
        end
    end

endmodule
