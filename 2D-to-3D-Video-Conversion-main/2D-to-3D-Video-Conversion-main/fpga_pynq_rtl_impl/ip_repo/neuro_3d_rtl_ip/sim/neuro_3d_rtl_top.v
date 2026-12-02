// =============================================================================
// Module: neuro_3d_rtl_top
// Description:
//   Top-level Vivado 2018.2 IP Integrator module wrapping:
//     1. neuro_axi_lite_ctrl (AXI4-Lite Slave register & telemetry interface)
//     2. neuro_3d_core_rtl   (Pure-RTL low-power neuromorphic 2D-to-3D core)
// =============================================================================
`timescale 1ns / 1ps

module neuro_3d_rtl_top #(
    parameter integer DATA_WIDTH         = 32,
    parameter integer GRID_W             = 320,
    parameter integer GRID_H             = 180,
    parameter integer C_S_AXI_ADDR_WIDTH = 6,
    parameter integer C_S_AXI_DATA_WIDTH = 32
)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 aclk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_axi_ctrl:s_axis:m_axis, ASSOCIATED_RESET aresetn" *)
    input  wire                                  aclk,

    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 aresetn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire                                  aresetn,

    // AXI4-Lite Control Slave
    input  wire [C_S_AXI_ADDR_WIDTH-1:0]         s_axi_ctrl_awaddr,
    input  wire [2:0]                            s_axi_ctrl_awprot,
    input  wire                                  s_axi_ctrl_awvalid,
    output wire                                  s_axi_ctrl_awready,
    input  wire [C_S_AXI_DATA_WIDTH-1:0]         s_axi_ctrl_wdata,
    input  wire [(C_S_AXI_DATA_WIDTH/8)-1:0]     s_axi_ctrl_wstrb,
    input  wire                                  s_axi_ctrl_wvalid,
    output wire                                  s_axi_ctrl_wready,
    output wire [1:0]                            s_axi_ctrl_bresp,
    output wire                                  s_axi_ctrl_bvalid,
    input  wire                                  s_axi_ctrl_bready,
    input  wire [C_S_AXI_ADDR_WIDTH-1:0]         s_axi_ctrl_araddr,
    input  wire [2:0]                            s_axi_ctrl_arprot,
    input  wire                                  s_axi_ctrl_arvalid,
    output wire                                  s_axi_ctrl_arready,
    output wire [C_S_AXI_DATA_WIDTH-1:0]         s_axi_ctrl_rdata,
    output wire [1:0]                            s_axi_ctrl_rresp,
    output wire                                  s_axi_ctrl_rvalid,
    input  wire                                  s_axi_ctrl_rready,

    // AXI4-Stream Slave (Input Video / DMA MM2S)
    input  wire [DATA_WIDTH-1:0]                 s_axis_tdata,
    input  wire [(DATA_WIDTH/8)-1:0]             s_axis_tkeep,
    input  wire                                  s_axis_tvalid,
    output wire                                  s_axis_tready,
    input  wire                                  s_axis_tuser,
    input  wire                                  s_axis_tlast,

    // AXI4-Stream Master (Output Video / DMA S2MM)
    output wire [DATA_WIDTH-1:0]                 m_axis_tdata,
    output wire [(DATA_WIDTH/8)-1:0]             m_axis_tkeep,
    output wire                                  m_axis_tvalid,
    input  wire                                  m_axis_tready,
    output wire                                  m_axis_tuser,
    output wire                                  m_axis_tlast
);

    // Always assert all byte lanes valid on output AXI4-Stream
    assign m_axis_tkeep = {(DATA_WIDTH/8){1'b1}};

    wire        cfg_enable;
    wire        cfg_bypass_mode;
    wire        cfg_invert_depth;
    wire        cfg_power_gate_en;
    wire        cfg_stream_mode;
    wire        cfg_soft_reset_pulse;
    wire        cfg_clear_stats_pulse;
    wire [15:0] cfg_width;
    wire [15:0] cfg_height;
    wire [5:0]  cfg_dvs_threshold;
    wire [5:0]  cfg_noise_floor;
    wire [2:0]  cfg_tau_shift;
    wire [4:0]  cfg_lif_vth;
    wire [2:0]  cfg_beta_shift;
    wire [4:0]  cfg_syn_weight;
    wire [4:0]  cfg_max_disparity;
    wire [1:0]  cfg_strength_shift;
    wire [1:0]  cfg_depth_mode;

    wire        stat_frame_active;
    wire [15:0] stat_frame_count;
    wire [31:0] stat_total_pixels;
    wire [31:0] stat_on_spikes;
    wire [31:0] stat_off_spikes;
    wire [31:0] stat_snn_spikes;
    wire [31:0] stat_gated_cycles;
    wire [31:0] stat_bram_writes;

    neuro_axi_lite_ctrl #(
        .C_S_AXI_ADDR_WIDTH (C_S_AXI_ADDR_WIDTH),
        .C_S_AXI_DATA_WIDTH (C_S_AXI_DATA_WIDTH)
    ) u_axi_ctrl (
        .S_AXI_ACLK            (aclk),
        .S_AXI_ARESETN         (aresetn),
        .S_AXI_AWADDR          (s_axi_ctrl_awaddr),
        .S_AXI_AWPROT          (s_axi_ctrl_awprot),
        .S_AXI_AWVALID         (s_axi_ctrl_awvalid),
        .S_AXI_AWREADY         (s_axi_ctrl_awready),
        .S_AXI_WDATA           (s_axi_ctrl_wdata),
        .S_AXI_WSTRB           (s_axi_ctrl_wstrb),
        .S_AXI_WVALID          (s_axi_ctrl_wvalid),
        .S_AXI_WREADY          (s_axi_ctrl_wready),
        .S_AXI_BRESP           (s_axi_ctrl_bresp),
        .S_AXI_BVALID          (s_axi_ctrl_bvalid),
        .S_AXI_BREADY          (s_axi_ctrl_bready),
        .S_AXI_ARADDR          (s_axi_ctrl_araddr),
        .S_AXI_ARPROT          (s_axi_ctrl_arprot),
        .S_AXI_ARVALID         (s_axi_ctrl_arvalid),
        .S_AXI_ARREADY         (s_axi_ctrl_arready),
        .S_AXI_RDATA           (s_axi_ctrl_rdata),
        .S_AXI_RRESP           (s_axi_ctrl_rresp),
        .S_AXI_RVALID          (s_axi_ctrl_rvalid),
        .S_AXI_RREADY          (s_axi_ctrl_rready),
        .cfg_enable            (cfg_enable),
        .cfg_bypass_mode       (cfg_bypass_mode),
        .cfg_invert_depth      (cfg_invert_depth),
        .cfg_power_gate_en     (cfg_power_gate_en),
        .cfg_stream_mode       (cfg_stream_mode),
        .cfg_soft_reset_pulse  (cfg_soft_reset_pulse),
        .cfg_clear_stats_pulse (cfg_clear_stats_pulse),
        .cfg_width             (cfg_width),
        .cfg_height            (cfg_height),
        .cfg_dvs_threshold     (cfg_dvs_threshold),
        .cfg_noise_floor       (cfg_noise_floor),
        .cfg_tau_shift         (cfg_tau_shift),
        .cfg_lif_vth           (cfg_lif_vth),
        .cfg_beta_shift        (cfg_beta_shift),
        .cfg_syn_weight        (cfg_syn_weight),
        .cfg_max_disparity     (cfg_max_disparity),
        .cfg_strength_shift    (cfg_strength_shift),
        .cfg_depth_mode        (cfg_depth_mode),
        .stat_frame_active     (stat_frame_active),
        .stat_frame_count      (stat_frame_count),
        .stat_total_pixels     (stat_total_pixels),
        .stat_on_spikes        (stat_on_spikes),
        .stat_off_spikes       (stat_off_spikes),
        .stat_snn_spikes       (stat_snn_spikes),
        .stat_gated_cycles     (stat_gated_cycles),
        .stat_bram_writes      (stat_bram_writes)
    );

    neuro_3d_core_rtl #(
        .DATA_WIDTH (DATA_WIDTH),
        .GRID_W     (GRID_W),
        .GRID_H     (GRID_H)
    ) u_neuro_core (
        .aclk                  (aclk),
        .aresetn               (aresetn),
        .s_axis_tdata          (s_axis_tdata),
        .s_axis_tvalid         (s_axis_tvalid),
        .s_axis_tready         (s_axis_tready),
        .s_axis_tuser          (s_axis_tuser),
        .s_axis_tlast          (s_axis_tlast),
        .m_axis_tdata          (m_axis_tdata),
        .m_axis_tvalid         (m_axis_tvalid),
        .m_axis_tready         (m_axis_tready),
        .m_axis_tuser          (m_axis_tuser),
        .m_axis_tlast          (m_axis_tlast),
        .cfg_enable            (cfg_enable),
        .cfg_bypass_mode       (cfg_bypass_mode),
        .cfg_invert_depth      (cfg_invert_depth),
        .cfg_power_gate_en     (cfg_power_gate_en),
        .cfg_stream_mode       (cfg_stream_mode),
        .cfg_soft_reset_pulse  (cfg_soft_reset_pulse),
        .cfg_clear_stats_pulse (cfg_clear_stats_pulse),
        .cfg_width             (cfg_width),
        .cfg_height            (cfg_height),
        .cfg_dvs_threshold     (cfg_dvs_threshold),
        .cfg_noise_floor       (cfg_noise_floor),
        .cfg_tau_shift         (cfg_tau_shift),
        .cfg_lif_vth           (cfg_lif_vth),
        .cfg_beta_shift        (cfg_beta_shift),
        .cfg_syn_weight        (cfg_syn_weight),
        .cfg_max_disparity     (cfg_max_disparity),
        .cfg_strength_shift    (cfg_strength_shift),
        .cfg_depth_mode        (cfg_depth_mode),
        .stat_frame_active     (stat_frame_active),
        .stat_frame_count      (stat_frame_count),
        .stat_total_pixels     (stat_total_pixels),
        .stat_on_spikes        (stat_on_spikes),
        .stat_off_spikes       (stat_off_spikes),
        .stat_snn_spikes       (stat_snn_spikes),
        .stat_gated_cycles     (stat_gated_cycles),
        .stat_bram_writes      (stat_bram_writes)
    );

endmodule
