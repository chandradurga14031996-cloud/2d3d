// =============================================================================
// Module: neuro_3d_core_rtl
// Description:
//   Pure-RTL, multiplier-free, activity-gated Neuromorphic 2D-to-3D Core
//   for Xilinx Zynq-7020 (PYNQ-Z2) in Vivado 2018.2 (No HLS).
//
// Pipeline Stages (5-stage stall-safe AXI4-Stream pipeline):
//   Stage 0: Coordinate tracking, zero-DSP Y luminance, Log-LUT, BRAM read req
//   Stage 1: Retinal DVS ON/OFF spike generation & event-driven gating decision
//   Stage 2: Event-gated Time Surface, Manhattan gradient, LIF SNN & BRAM write
//   Stage 3: Zero-DSP Perspective + Cortical Fusion & Disparity calculation
//   Stage 4: 31-tap Stereo Shift FIFO & Red/Cyan Anaglyph / Preview Output
// =============================================================================
`timescale 1ns / 1ps

module neuro_3d_core_rtl #(
    parameter integer DATA_WIDTH = 32,
    parameter integer GRID_W     = 320,
    parameter integer GRID_H     = 180
)(
    input  wire                   aclk,
    input  wire                   aresetn,

    // AXI4-Stream Slave (Input Video / DMA)
    input  wire [DATA_WIDTH-1:0]  s_axis_tdata,
    input  wire                   s_axis_tvalid,
    output wire                   s_axis_tready,
    input  wire                   s_axis_tuser,
    input  wire                   s_axis_tlast,

    // AXI4-Stream Master (Output Video / DMA)
    output reg  [DATA_WIDTH-1:0]  m_axis_tdata,
    output reg                    m_axis_tvalid,
    input  wire                   m_axis_tready,
    output reg                    m_axis_tuser,
    output reg                    m_axis_tlast,

    // Configuration inputs from AXI4-Lite registers
    input  wire                   cfg_enable,
    input  wire                   cfg_bypass_mode,
    input  wire                   cfg_invert_depth,
    input  wire                   cfg_power_gate_en,
    input  wire                   cfg_stream_mode,
    input  wire                   cfg_soft_reset_pulse,
    input  wire                   cfg_clear_stats_pulse,
    input  wire [15:0]            cfg_width,
    input  wire [15:0]            cfg_height,
    input  wire [5:0]             cfg_dvs_threshold,
    input  wire [5:0]             cfg_noise_floor,
    input  wire [2:0]             cfg_tau_shift,
    input  wire [4:0]             cfg_lif_vth,
    input  wire [2:0]             cfg_beta_shift,
    input  wire [4:0]             cfg_syn_weight,
    input  wire [4:0]             cfg_max_disparity,
    input  wire [1:0]             cfg_strength_shift,
    input  wire [1:0]             cfg_depth_mode,

    // Hardware telemetry outputs
    output reg                    stat_frame_active,
    output reg  [15:0]            stat_frame_count,
    output reg  [31:0]            stat_total_pixels,
    output reg  [31:0]            stat_on_spikes,
    output reg  [31:0]            stat_off_spikes,
    output reg  [31:0]            stat_snn_spikes,
    output reg  [31:0]            stat_gated_cycles,
    output reg  [31:0]            stat_bram_writes
);

    localparam integer GRID_SIZE = GRID_W * GRID_H; // 57,600 cells (~26 BRAM36k)

    // -------------------------------------------------------------------------
    // On-Chip Memories
    // -------------------------------------------------------------------------
    // 16-bit packed neuromorphic state per macro-cell:
    //   [15:10] log_prev (6b)
    //   [9:5]   time_surface (5b)
    //   [4:0]   lif_vmem (5b)
    (* ram_style = "block" *) reg [15:0] state_mem [0:GRID_SIZE-1];
    (* ram_style = "distributed" *) reg [4:0] ts_row_buf [0:GRID_W-1];
    (* ram_style = "distributed" *) reg [7:0] row_depth_buf [0:GRID_W-1];

    integer init_i;
    initial begin
        for (init_i = 0; init_i < GRID_SIZE; init_i = init_i + 1)
            state_mem[init_i] = 16'd0;
        for (init_i = 0; init_i < GRID_W; init_i = init_i + 1) begin
            ts_row_buf[init_i]    = 5'd0;
            row_depth_buf[init_i] = 8'd0;
        end
    end

    // -------------------------------------------------------------------------
    // Pipeline Flow Control (Stall-Safe AXI4-Stream)
    // -------------------------------------------------------------------------
    wire pipe_advance = !m_axis_tvalid || m_axis_tready;
    assign s_axis_tready = cfg_enable && pipe_advance;

    wire valid_in = cfg_enable && s_axis_tvalid;

    // -------------------------------------------------------------------------
    // Serial Division for Perspective Step (Q8.8: (255 << 8) / (height - 1))
    // Runs only when cfg_height changes (~16 cycles, 0 DSPs)
    // -------------------------------------------------------------------------
    reg [15:0] cached_height;
    reg [15:0] persp_step_q8;
    reg [15:0] div_dividend;
    reg [15:0] div_divisor;
    reg [15:0] div_quotient;
    reg [16:0] div_rem;
    reg [4:0]  div_cnt;
    reg        div_busy;

    always @(posedge aclk) begin
        if (!aresetn || cfg_soft_reset_pulse) begin
            cached_height <= 16'd0;
            persp_step_q8 <= 16'd182; // ~255*256/359 default for 360p
            div_busy      <= 1'b0;
            div_cnt       <= 5'd0;
            div_dividend  <= 16'd0;
            div_divisor   <= 16'd1;
            div_quotient  <= 16'd0;
            div_rem       <= 17'd0;
        end else begin
            if (!div_busy && (cfg_height != cached_height)) begin
                cached_height <= cfg_height;
                div_dividend  <= 16'd65280; // 255 << 8
                div_divisor   <= (cfg_height > 16'd1) ? (cfg_height - 16'd1) : 16'd1;
                div_quotient  <= 16'd0;
                div_rem       <= 17'd0;
                div_cnt       <= 5'd16;
                div_busy      <= 1'b1;
            end else if (div_busy) begin
                if (div_cnt != 5'd0) begin
                    // 1-bit restoring division step
                    if ({div_rem[15:0], div_dividend[15]} >= {1'b0, div_divisor}) begin
                        div_rem      <= {div_rem[15:0], div_dividend[15]} - {1'b0, div_divisor};
                        div_quotient <= {div_quotient[14:0], 1'b1};
                    end else begin
                        div_rem      <= {div_rem[15:0], div_dividend[15]};
                        div_quotient <= {div_quotient[14:0], 1'b0};
                    end
                    div_dividend <= {div_dividend[14:0], 1'b0};
                    div_cnt      <= div_cnt - 5'd1;
                end else begin
                    persp_step_q8 <= div_quotient;
                    div_busy      <= 1'b0;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Dynamic Receptive-Field Stride Selection (No Multiplier / Divider)
    // -------------------------------------------------------------------------
    reg [1:0] x_shift;
    reg [2:0] x_mask;
    reg [1:0] y_shift;
    reg [2:0] y_mask;

    always @(*) begin
        if (cfg_width <= 16'd320) begin
            x_shift = 2'd0; x_mask = 3'b000;
        end else if (cfg_width <= 16'd640) begin
            x_shift = 2'd1; x_mask = 3'b001;
        end else if (cfg_width <= 16'd1280) begin
            x_shift = 2'd2; x_mask = 3'b011;
        end else begin
            x_shift = 2'd3; x_mask = 3'b111;
        end

        if (cfg_height <= 16'd180) begin
            y_shift = 2'd0; y_mask = 3'b000;
        end else if (cfg_height <= 16'd360) begin
            y_shift = 2'd1; y_mask = 3'b001;
        end else if (cfg_height <= 16'd720) begin
            y_shift = 2'd2; y_mask = 3'b011;
        end else begin
            y_shift = 2'd3; y_mask = 3'b111;
        end
    end

    // -------------------------------------------------------------------------
    // STAGE 0A: Coordinates, Luminance, Log-LUT, Cell Address Computation
    // -------------------------------------------------------------------------
    reg [15:0] x_cnt;
    reg [15:0] y_cnt;
    reg [15:0] persp_q8;

    wire sof_in = cfg_stream_mode ? ((x_cnt == 16'd0) && (y_cnt == 16'd0)) : s_axis_tuser;
    wire [15:0] cur_x = sof_in ? 16'd0 : x_cnt;
    wire [15:0] cur_y = sof_in ? 16'd0 : y_cnt;

    wire is_eol_dma = (cur_x >= (cfg_width - 16'd1));
    wire is_eof_dma = is_eol_dma && (cur_y >= (cfg_height - 16'd1));
    wire eol_event  = cfg_stream_mode ? is_eol_dma : s_axis_tlast;

    // Zero-DSP luminance: Y = (R*77 + G*150 + B*29) >> 8
    wire [7:0] r_in = s_axis_tdata[23:16];
    wire [7:0] g_in = s_axis_tdata[15:8];
    wire [7:0] b_in = s_axis_tdata[7:0];

    wire [15:0] r_term = ({8'd0, r_in} << 6) + ({8'd0, r_in} << 3) + ({8'd0, r_in} << 2) + {8'd0, r_in};
    wire [15:0] g_term = ({8'd0, g_in} << 7) + ({8'd0, g_in} << 4) + ({8'd0, g_in} << 2) + ({8'd0, g_in} << 1);
    wire [15:0] b_term = ({8'd0, b_in} << 4) + ({8'd0, b_in} << 3) + ({8'd0, b_in} << 2) + {8'd0, b_in};
    wire [15:0] y_sum  = r_term + g_term + b_term;
    wire [7:0]  gray_s0a = y_sum[15:8];

    wire [5:0] log_curr_s0a;
    log_lut_rom u_log_lut (
        .addr (gray_s0a),
        .data (log_curr_s0a)
    );

    // Macro-cell coordinates
    wire [15:0] gx_raw = cur_x >> x_shift;
    wire [15:0] gy_raw = cur_y >> y_shift;
    wire [8:0]  gx_s0a  = (gx_raw >= GRID_W) ? (GRID_W - 1) : gx_raw[8:0];
    wire [7:0]  gy_s0a  = (gy_raw >= GRID_H) ? (GRID_H - 1) : gy_raw[7:0];
    wire [15:0] cell_addr_s0a = ({gy_s0a, 8'b0}) + ({2'b0, gy_s0a, 6'b0}) + {7'b0, gx_s0a};
    wire        is_sample_s0a = ((cur_x[2:0] & x_mask) == 3'b000) && ((cur_y[2:0] & y_mask) == 3'b000);

    wire [7:0]  persp_s0a = sof_in ? 8'd0 : (persp_q8[15:8] > 8'd255 ? 8'd255 : persp_q8[15:8]);

    // Stage 0A -> Stage 0B Registers (isolates BRAM address from combinational logic)
    reg        v0b;
    reg [23:0] rgb_s0b;
    reg [15:0] x_s0b;
    reg [8:0]  gx_s0b;
    reg [15:0] cell_addr_s0b;
    reg        is_sample_s0b;
    reg [5:0]  log_curr_s0b;
    reg [7:0]  persp_s0b;
    reg        sof_s0b, eof_s0b, tuser_s0b, tlast_s0b;
    reg        seed_frame_s0b;

    always @(posedge aclk) begin
        if (!aresetn || cfg_soft_reset_pulse) begin
            x_cnt             <= 16'd0;
            y_cnt             <= 16'd0;
            persp_q8          <= 16'd0;
            stat_frame_count  <= 16'd0;
            stat_frame_active <= 1'b0;
            v0b               <= 1'b0;
            rgb_s0b           <= 24'd0;
            x_s0b             <= 16'd0;
            gx_s0b            <= 9'd0;
            cell_addr_s0b     <= 16'd0;
            is_sample_s0b     <= 1'b0;
            log_curr_s0b      <= 6'd0;
            persp_s0b         <= 8'd0;
            sof_s0b           <= 1'b0;
            eof_s0b           <= 1'b0;
            tuser_s0b         <= 1'b0;
            tlast_s0b         <= 1'b0;
            seed_frame_s0b    <= 1'b1;
        end else if (pipe_advance) begin
            v0b <= valid_in;
            if (valid_in) begin
                rgb_s0b        <= s_axis_tdata[23:0];
                x_s0b          <= cur_x;
                gx_s0b         <= gx_s0a;
                cell_addr_s0b  <= cell_addr_s0a;
                is_sample_s0b  <= is_sample_s0a;
                log_curr_s0b   <= log_curr_s0a;
                persp_s0b      <= persp_s0a;
                sof_s0b        <= sof_in;
                eof_s0b        <= is_eof_dma;
                tuser_s0b      <= s_axis_tuser;
                tlast_s0b      <= s_axis_tlast;
                seed_frame_s0b <= (stat_frame_count == 16'd0);

                if (sof_in) begin
                    stat_frame_active <= 1'b1;
                end

                if (is_eof_dma) begin
                    x_cnt             <= 16'd0;
                    y_cnt             <= 16'd0;
                    persp_q8          <= 16'd0;
                    stat_frame_count  <= stat_frame_count + 16'd1;
                    stat_frame_active <= 1'b0;
                end else if (eol_event) begin
                    x_cnt    <= 16'd0;
                    y_cnt    <= cur_y + 16'd1;
                    persp_q8 <= (sof_in ? 16'd0 : persp_q8) + persp_step_q8;
                end else begin
                    x_cnt    <= cur_x + 16'd1;
                    y_cnt    <= cur_y;
                    if (sof_in)
                        persp_q8 <= 16'd0;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // STAGE 0B -> STAGE 1A -> STAGE 1B: BRAM Read + Output Register (DOB_REG)
    // -------------------------------------------------------------------------
    reg        v1a;
    reg [23:0] rgb_s1a;
    reg [15:0] x_s1a;
    reg [8:0]  gx_s1a;
    reg [15:0] cell_addr_s1a;
    reg        is_sample_s1a;
    reg [5:0]  log_curr_s1a;
    reg [7:0]  persp_s1a;
    reg        sof_s1a, eof_s1a, tuser_s1a, tlast_s1a;
    reg        seed_frame_s1a;
    reg [15:0] state_rdata_s1a;
    reg [4:0]  ts_above_s1a;

    always @(posedge aclk) begin
        if (!aresetn || cfg_soft_reset_pulse) begin
            v1a            <= 1'b0;
            rgb_s1a        <= 24'd0;
            x_s1a          <= 16'd0;
            gx_s1a         <= 9'd0;
            cell_addr_s1a  <= 16'd0;
            is_sample_s1a  <= 1'b0;
            log_curr_s1a   <= 6'd0;
            persp_s1a      <= 8'd0;
            sof_s1a        <= 1'b0;
            eof_s1a        <= 1'b0;
            tuser_s1a      <= 1'b0;
            tlast_s1a      <= 1'b0;
            seed_frame_s1a <= 1'b1;
        end else if (pipe_advance) begin
            v1a <= v0b;
            if (v0b) begin
                rgb_s1a        <= rgb_s0b;
                x_s1a          <= x_s0b;
                gx_s1a         <= gx_s0b;
                cell_addr_s1a  <= cell_addr_s0b;
                is_sample_s1a  <= is_sample_s0b;
                log_curr_s1a   <= log_curr_s0b;
                persp_s1a      <= persp_s0b;
                sof_s1a        <= sof_s0b;
                eof_s1a        <= eof_s0b;
                tuser_s1a      <= tuser_s0b;
                tlast_s1a      <= tlast_s0b;
                seed_frame_s1a <= seed_frame_s0b;
            end
        end
    end

    // Separate BRAM read block (no reset on data out -> enables RAMB36E1 DOB_REG)
    always @(posedge aclk) begin
        if (pipe_advance && v0b && (is_sample_s0b || !cfg_power_gate_en)) begin
            state_rdata_s1a <= state_mem[cell_addr_s0b];
            ts_above_s1a    <= ts_row_buf[gx_s0b];
        end
    end

    reg        v1;
    reg [23:0] rgb_s1;
    reg [15:0] x_s1;
    reg [8:0]  gx_s1;
    reg [15:0] cell_addr_s1;
    reg        is_sample_s1;
    reg [5:0]  log_curr_s1;
    reg [7:0]  persp_s1;
    reg        sof_s1, eof_s1, tuser_s1, tlast_s1;
    reg        seed_frame_s1;
    reg [15:0] state_rdata_s1;
    reg [4:0]  ts_above_s1;

    always @(posedge aclk) begin
        if (!aresetn || cfg_soft_reset_pulse) begin
            v1             <= 1'b0;
            rgb_s1         <= 24'd0;
            x_s1           <= 16'd0;
            gx_s1          <= 9'd0;
            cell_addr_s1   <= 16'd0;
            is_sample_s1   <= 1'b0;
            log_curr_s1    <= 6'd0;
            persp_s1       <= 8'd0;
            sof_s1         <= 1'b0;
            eof_s1         <= 1'b0;
            tuser_s1       <= 1'b0;
            tlast_s1       <= 1'b0;
            seed_frame_s1  <= 1'b1;
        end else if (pipe_advance) begin
            v1 <= v1a;
            if (v1a) begin
                rgb_s1        <= rgb_s1a;
                x_s1          <= x_s1a;
                gx_s1         <= gx_s1a;
                cell_addr_s1  <= cell_addr_s1a;
                is_sample_s1  <= is_sample_s1a;
                log_curr_s1   <= log_curr_s1a;
                persp_s1      <= persp_s1a;
                sof_s1        <= sof_s1a;
                eof_s1        <= eof_s1a;
                tuser_s1      <= tuser_s1a;
                tlast_s1      <= tlast_s1a;
                seed_frame_s1 <= seed_frame_s1a;
            end
        end
    end

    always @(posedge aclk) begin
        if (pipe_advance && v1a && (is_sample_s1a || !cfg_power_gate_en)) begin
            state_rdata_s1 <= state_rdata_s1a;
            ts_above_s1    <= ts_above_s1a;
        end
    end

    // -------------------------------------------------------------------------
    // STAGE 1: Retinal DVS Temporal Contrast & Activity Gating Decision
    // -------------------------------------------------------------------------
    wire [5:0] log_prev_s1 = state_rdata_s1[15:10];
    wire [4:0] ts_prev_s1  = state_rdata_s1[9:5];
    wire [4:0] v_prev_s1   = state_rdata_s1[4:0];

    wire signed [6:0] diff_s1     = $signed({1'b0, log_curr_s1}) - $signed({1'b0, log_prev_s1});
    wire [5:0]        abs_diff_s1 = diff_s1[6] ? (~diff_s1[5:0] + 6'd1) : diff_s1[5:0];

    wire on_spike_s1  = is_sample_s1 && !seed_frame_s1 && (diff_s1 > $signed({1'b0, cfg_dvs_threshold}));
    wire off_spike_s1 = is_sample_s1 && !seed_frame_s1 && (diff_s1 < -$signed({1'b0, cfg_dvs_threshold}));
    wire event_s1     = on_spike_s1 || off_spike_s1;

    wire cell_active_s1 = event_s1 || (ts_prev_s1 != 5'd0) || (v_prev_s1 != 5'd0) || seed_frame_s1;
    wire snn_gate_s1    = cfg_power_gate_en ? (is_sample_s1 && cell_active_s1) : is_sample_s1;
    wire log_changed_s1 = seed_frame_s1 || event_s1 || (abs_diff_s1 > cfg_noise_floor);

    // Stage 1 -> Stage 2 Registers
    reg        v2;
    reg [23:0] rgb_s2;
    reg [15:0] x_s2;
    reg [8:0]  gx_s2;
    reg        is_sample_s2;
    reg [7:0]  persp_s2;
    reg        sof_s2, eof_s2, tuser_s2, tlast_s2;
    reg        snn_gate_s2;
    reg        event_s2, on_spike_s2, off_spike_s2, seed_frame_s2, log_changed_s2;
    reg [15:0] cell_addr_s2;
    reg [5:0]  log_curr_s2, log_prev_s2;
    reg [4:0]  ts_prev_s2, v_prev_s2, ts_above_s2;

    always @(posedge aclk) begin
        if (!aresetn || cfg_soft_reset_pulse) begin
            v2             <= 1'b0;
            rgb_s2         <= 24'd0;
            x_s2           <= 16'd0;
            gx_s2          <= 9'd0;
            is_sample_s2   <= 1'b0;
            persp_s2       <= 8'd0;
            sof_s2         <= 1'b0;
            eof_s2         <= 1'b0;
            tuser_s2       <= 1'b0;
            tlast_s2       <= 1'b0;
            snn_gate_s2    <= 1'b0;
            event_s2       <= 1'b0;
            on_spike_s2    <= 1'b0;
            off_spike_s2   <= 1'b0;
            seed_frame_s2  <= 1'b0;
            log_changed_s2 <= 1'b0;
            cell_addr_s2   <= 16'd0;
            log_curr_s2    <= 6'd0;
            log_prev_s2    <= 6'd0;
            ts_prev_s2     <= 5'd0;
            v_prev_s2      <= 5'd0;
            ts_above_s2    <= 5'd0;
        end else if (pipe_advance) begin
            v2 <= v1;
            if (v1) begin
                rgb_s2         <= rgb_s1;
                x_s2           <= x_s1;
                gx_s2          <= gx_s1;
                is_sample_s2   <= is_sample_s1;
                persp_s2       <= persp_s1;
                sof_s2         <= sof_s1;
                eof_s2         <= eof_s1;
                tuser_s2       <= tuser_s1;
                tlast_s2       <= tlast_s1;
                snn_gate_s2    <= snn_gate_s1;
                event_s2       <= event_s1;
                on_spike_s2    <= on_spike_s1;
                off_spike_s2   <= off_spike_s1;
                seed_frame_s2  <= seed_frame_s1;
                log_changed_s2 <= log_changed_s1;

                // Event-driven clock enable on neuromorphic state registers
                if (snn_gate_s1 || log_changed_s1) begin
                    cell_addr_s2  <= cell_addr_s1;
                    log_curr_s2   <= log_curr_s1;
                    log_prev_s2   <= log_prev_s1;
                    ts_prev_s2    <= ts_prev_s1;
                    v_prev_s2     <= v_prev_s1;
                    ts_above_s2   <= ts_above_s1;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // STAGE 2A: Event-Gated Time Surface Decay & LIF Leak
    // -------------------------------------------------------------------------
    // Operand isolation when power_gate_en=1 and cell is quiescent
    wire iso_en_s2 = !cfg_power_gate_en || snn_gate_s2;
    wire [4:0] ts_prev_iso  = iso_en_s2 ? ts_prev_s2  : 5'd0;
    wire [4:0] v_prev_iso   = iso_en_s2 ? v_prev_s2   : 5'd0;
    wire [4:0] ts_above_iso = iso_en_s2 ? ts_above_s2 : 5'd0;

    // Exponential Time Surface Decay (zero-DSP bit-shift)
    wire [4:0] ts_shift_amt = ts_prev_iso >> cfg_tau_shift;
    wire [4:0] ts_decayed   = (ts_prev_iso == 5'd0) ? 5'd0 :
                              ((ts_shift_amt == 5'd0) ? (ts_prev_iso - 5'd1) : (ts_prev_iso - ts_shift_amt));
    wire [4:0] ts_next_s2a  = event_s2 ? 5'd31 : ts_decayed;

    // LIF Membrane Leak (zero-DSP bit-shift)
    wire [4:0] v_shift_amt  = v_prev_iso >> cfg_beta_shift;
    wire [4:0] v_leaked_s2a = (v_prev_iso == 5'd0) ? 5'd0 :
                              ((v_shift_amt == 5'd0) ? (v_prev_iso - 5'd1) : (v_prev_iso - v_shift_amt));

    wire we_state_s2a = v2 && is_sample_s2 &&
                        (cfg_power_gate_en ? (snn_gate_s2 || log_changed_s2) : 1'b1);
    wire [5:0] wlog_s2a = log_changed_s2 ? log_curr_s2 : log_prev_s2;

    // Stage 2A -> Stage 2B Registers
    reg        v2b;
    reg [23:0] rgb_s2b;
    reg [15:0] x_s2b;
    reg [8:0]  gx_s2b;
    reg        is_sample_s2b;
    reg [7:0]  persp_s2b;
    reg        sof_s2b, eof_s2b, tuser_s2b, tlast_s2b;
    reg        snn_gate_s2b;
    reg        event_s2b, on_spike_s2b, off_spike_s2b, seed_frame_s2b;
    reg        we_state_s2b;
    reg [15:0] cell_addr_s2b;
    reg [5:0]  wlog_s2b;
    reg [4:0]  ts_next_s2b, v_leaked_s2b, ts_above_s2b;
    reg [4:0]  ts_left_reg;

    always @(posedge aclk) begin
        if (!aresetn || cfg_soft_reset_pulse) begin
            v2b            <= 1'b0;
            rgb_s2b        <= 24'd0;
            x_s2b          <= 16'd0;
            gx_s2b         <= 9'd0;
            is_sample_s2b  <= 1'b0;
            persp_s2b      <= 8'd0;
            sof_s2b        <= 1'b0;
            eof_s2b        <= 1'b0;
            tuser_s2b      <= 1'b0;
            tlast_s2b      <= 1'b0;
            snn_gate_s2b   <= 1'b0;
            event_s2b      <= 1'b0;
            on_spike_s2b   <= 1'b0;
            off_spike_s2b  <= 1'b0;
            seed_frame_s2b <= 1'b0;
            we_state_s2b   <= 1'b0;
            cell_addr_s2b  <= 16'd0;
            wlog_s2b       <= 6'd0;
            ts_next_s2b    <= 5'd0;
            v_leaked_s2b   <= 5'd0;
            ts_above_s2b   <= 5'd0;
            ts_left_reg    <= 5'd0;
        end else if (pipe_advance) begin
            v2b <= v2;
            if (v2) begin
                rgb_s2b        <= rgb_s2;
                x_s2b          <= x_s2;
                gx_s2b         <= gx_s2;
                is_sample_s2b  <= is_sample_s2;
                persp_s2b      <= persp_s2;
                sof_s2b        <= sof_s2;
                eof_s2b        <= eof_s2;
                tuser_s2b      <= tuser_s2;
                tlast_s2b      <= tlast_s2;
                snn_gate_s2b   <= snn_gate_s2;
                event_s2b      <= event_s2;
                on_spike_s2b   <= on_spike_s2;
                off_spike_s2b  <= off_spike_s2;
                seed_frame_s2b <= seed_frame_s2;
                we_state_s2b   <= we_state_s2a;

                if (snn_gate_s2 || log_changed_s2) begin
                    cell_addr_s2b <= cell_addr_s2;
                    wlog_s2b      <= wlog_s2a;
                end

                if (snn_gate_s2) begin
                    ts_next_s2b  <= ts_next_s2a;
                    v_leaked_s2b <= v_leaked_s2a;
                    ts_above_s2b <= ts_above_iso;
                    ts_left_reg  <= ts_next_s2a;
                end else if (is_sample_s2) begin
                    ts_next_s2b  <= 5'd0;
                    v_leaked_s2b <= 5'd0;
                    ts_above_s2b <= 5'd0;
                    ts_left_reg  <= 5'd0;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // STAGE 2B: Manhattan Gradient, LIF Threshold/Reset & Registered BRAM Write
    // -------------------------------------------------------------------------
    wire iso_en_s2b = !cfg_power_gate_en || snn_gate_s2b;
    wire [4:0] ts_left_iso_s2b  = (iso_en_s2b && (x_s2b != 16'd0)) ? ts_left_reg : 5'd0;
    wire [4:0] ts_above_iso_s2b = iso_en_s2b ? ts_above_s2b : 5'd0;
    wire [4:0] ts_next_iso_s2b  = iso_en_s2b ? ts_next_s2b  : 5'd0;
    wire [4:0] v_leaked_iso_s2b = iso_en_s2b ? v_leaked_s2b : 5'd0;

    wire [4:0] dx_ts = (ts_next_iso_s2b >= ts_left_iso_s2b)  ? (ts_next_iso_s2b - ts_left_iso_s2b)  : (ts_left_iso_s2b - ts_next_iso_s2b);
    wire [4:0] dy_ts = (ts_next_iso_s2b >= ts_above_iso_s2b) ? (ts_next_iso_s2b - ts_above_iso_s2b) : (ts_above_iso_s2b - ts_next_iso_s2b);
    wire [5:0] grad_sum_s2b = {1'b0, dx_ts} + {1'b0, dy_ts};
    wire [4:0] grad_ts_s2b  = grad_sum_s2b[5] ? 5'd31 : grad_sum_s2b[4:0];

    wire [4:0] i_syn_s2b     = event_s2b ? cfg_syn_weight : {2'b00, grad_ts_s2b[4:2]};
    wire [5:0] v_sum_s2b     = {1'b0, v_leaked_iso_s2b} + {1'b0, i_syn_s2b};
    wire       snn_spike_s2b = iso_en_s2b && !seed_frame_s2b && (v_sum_s2b >= {1'b0, cfg_lif_vth});
    wire [5:0] v_post_s2b    = snn_spike_s2b ? (v_sum_s2b - {1'b0, cfg_lif_vth}) : v_sum_s2b;
    wire [4:0] v_next_s2b    = v_post_s2b[5] ? 5'd31 : v_post_s2b[4:0];

    // Registered BRAM write signals (zero combinational logic on RAMB36E1 DIADI/ADDR)
    reg        bram_we_reg;
    reg [15:0] bram_waddr_reg;
    reg [15:0] bram_wdata_reg;
    reg [8:0]  ts_row_waddr_reg;
    reg [4:0]  ts_row_wdata_reg;

    // Stage 2B -> Stage 3 Registers
    reg        v3;
    reg [23:0] rgb_s3;
    reg [15:0] x_s3;
    reg [8:0]  gx_s3;
    reg        is_sample_s3;
    reg [7:0]  persp_s3;
    reg        sof_s3, eof_s3, tuser_s3, tlast_s3;
    reg        on_spike_s3, off_spike_s3;
    reg [4:0]  ts_next_s3, grad_ts_s3, v_next_s3;
    reg        snn_spike_s3;

    always @(posedge aclk) begin
        if (!aresetn || cfg_soft_reset_pulse) begin
            bram_we_reg      <= 1'b0;
            bram_waddr_reg   <= 16'd0;
            bram_wdata_reg   <= 16'd0;
            ts_row_waddr_reg <= 9'd0;
            ts_row_wdata_reg <= 5'd0;
            v3               <= 1'b0;
            rgb_s3           <= 24'd0;
            x_s3             <= 16'd0;
            gx_s3            <= 9'd0;
            is_sample_s3     <= 1'b0;
            persp_s3         <= 8'd0;
            sof_s3           <= 1'b0;
            eof_s3           <= 1'b0;
            tuser_s3         <= 1'b0;
            tlast_s3         <= 1'b0;
            on_spike_s3      <= 1'b0;
            off_spike_s3     <= 1'b0;
            ts_next_s3       <= 5'd0;
            grad_ts_s3       <= 5'd0;
            v_next_s3        <= 5'd0;
            snn_spike_s3     <= 1'b0;
        end else begin
            // Execute registered BRAM write on next clock (0 logic delay to RAMB36E1)
            if (bram_we_reg) begin
                state_mem[bram_waddr_reg]    <= bram_wdata_reg;
                ts_row_buf[ts_row_waddr_reg] <= ts_row_wdata_reg;
            end

            bram_we_reg <= (v2b && pipe_advance && we_state_s2b);
            if (v2b && pipe_advance && we_state_s2b) begin
                bram_waddr_reg   <= cell_addr_s2b;
                bram_wdata_reg   <= {wlog_s2b, ts_next_iso_s2b, v_next_s2b};
                ts_row_waddr_reg <= gx_s2b;
                ts_row_wdata_reg <= ts_next_iso_s2b;
            end

            if (pipe_advance) begin
                v3 <= v2b;
                if (v2b) begin
                    rgb_s3       <= rgb_s2b;
                    x_s3         <= x_s2b;
                    gx_s3        <= gx_s2b;
                    is_sample_s3 <= is_sample_s2b;
                    persp_s3     <= persp_s2b;
                    sof_s3       <= sof_s2b;
                    eof_s3       <= eof_s2b;
                    tuser_s3     <= tuser_s2b;
                    tlast_s3     <= tlast_s2b;
                    on_spike_s3  <= on_spike_s2b;
                    off_spike_s3 <= off_spike_s2b;

                    if (snn_gate_s2b) begin
                        ts_next_s3   <= ts_next_iso_s2b;
                        grad_ts_s3   <= grad_ts_s2b;
                        v_next_s3    <= v_next_s2b;
                        snn_spike_s3 <= snn_spike_s2b;
                    end else if (is_sample_s2b) begin
                        ts_next_s3   <= 5'd0;
                        grad_ts_s3   <= 5'd0;
                        v_next_s3    <= 5'd0;
                        snn_spike_s3 <= 1'b0;
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // STAGE 3: Cortical Depth Fusion & Disparity Calculation (Zero DSP)
    // -------------------------------------------------------------------------
    wire [7:0] motion_8b_s3 = {ts_next_s3, ts_next_s3[4:2]};
    wire [7:0] grad_8b_s3   = {grad_ts_s3, grad_ts_s3[4:2]};
    wire [7:0] snn_8b_s3    = snn_spike_s3 ? 8'd255 : {v_next_s3, v_next_s3[4:2]};

    // Shift-add fusion: 0.50*Perspective + 0.25*TimeSurface + 0.125*Grad + 0.125*SNN
    wire [8:0] fused_calc_s3 = {2'b00, persp_s3[7:1]} +
                               {3'b000, motion_8b_s3[7:2]} +
                               {4'b0000, grad_8b_s3[7:3]} +
                               {4'b0000, snn_8b_s3[7:3]};
    wire [7:0] fused_clamped_s3 = fused_calc_s3[8] ? 8'd255 : fused_calc_s3[7:0];

    wire [7:0] cached_depth_s3 = row_depth_buf[gx_s3];
    wire [7:0] raw_depth_s3    = is_sample_s3 ? fused_clamped_s3 : cached_depth_s3;
    wire [7:0] depth_final_s3  = cfg_invert_depth ? (8'd255 - raw_depth_s3) : raw_depth_s3;

    // Zero-DSP Disparity: (depth[7:3] * max_disparity) >> 5, scaled by strength_shift
    (* use_dsp = "no" *) wire [9:0] disp_prod_s3 = depth_final_s3[7:3] * cfg_max_disparity;
    wire [4:0] disp_base_s3 = disp_prod_s3[9:5];
    reg  [5:0] disp_scaled_s3;

    always @(*) begin
        case (cfg_strength_shift)
            2'd1:    disp_scaled_s3 = {2'b00, disp_base_s3[4:1]}; // 0.5x
            2'd2:    disp_scaled_s3 = {disp_base_s3, 1'b0};        // 2.0x
            default: disp_scaled_s3 = {1'b0, disp_base_s3};        // 1.0x
        endcase
    end
    wire [4:0] disp_clamped_s3 = (disp_scaled_s3 > 6'd31) ? 5'd31 : disp_scaled_s3[4:0];

    // Stage 3 -> Stage 4 Registers
    reg        v4;
    reg [23:0] rgb_s4;
    reg [15:0] x_s4;
    reg [4:0]  disp_s4;
    reg [7:0]  depth_s4;
    reg        on_spike_s4, off_spike_s4;
    reg        sof_s4, eof_s4, tuser_s4, tlast_s4;

    always @(posedge aclk) begin
        if (!aresetn || cfg_soft_reset_pulse) begin
            v4           <= 1'b0;
            rgb_s4       <= 24'd0;
            x_s4         <= 16'd0;
            disp_s4      <= 5'd0;
            depth_s4     <= 8'd0;
            on_spike_s4  <= 1'b0;
            off_spike_s4 <= 1'b0;
            sof_s4       <= 1'b0;
            eof_s4       <= 1'b0;
            tuser_s4     <= 1'b0;
            tlast_s4     <= 1'b0;
        end else begin
            if (v3 && pipe_advance && is_sample_s3) begin
                row_depth_buf[gx_s3] <= fused_clamped_s3;
            end

            if (pipe_advance) begin
                v4 <= v3;
                if (v3) begin
                    rgb_s4       <= rgb_s3;
                    x_s4         <= x_s3;
                    disp_s4      <= disp_clamped_s3;
                    depth_s4     <= depth_final_s3;
                    on_spike_s4  <= on_spike_s3;
                    off_spike_s4 <= off_spike_s3;
                    sof_s4       <= sof_s3;
                    eof_s4       <= eof_s3;
                    tuser_s4     <= tuser_s3;
                    tlast_s4     <= tlast_s3;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // STAGE 4: 31-Tap Stereo Shift FIFO & Output Generation
    // -------------------------------------------------------------------------
    reg [15:0] shift_fifo [0:30];
    integer k;

    // Prevent left-edge scanline bleed by clamping effective disparity to x
    wire [4:0] eff_disp_s4 = (x_s4 < {11'd0, disp_s4}) ? x_s4[4:0] : disp_s4;
    wire [15:0] right_gb_s4 = (eff_disp_s4 == 5'd0) ? rgb_s4[15:0] : shift_fifo[eff_disp_s4 - 5'd1];

    reg [23:0] out_rgb_s4;
    always @(*) begin
        if (cfg_bypass_mode) begin
            out_rgb_s4 = rgb_s4;
        end else begin
            case (cfg_depth_mode)
                2'd1: // Grayscale Neuromorphic Depth Map
                    out_rgb_s4 = {depth_s4, depth_s4, depth_s4};
                2'd2: begin // DVS ON/OFF Spike Visualization
                    if (on_spike_s4)
                        out_rgb_s4 = 24'h00FF00; // Green = ON spike
                    else if (off_spike_s4)
                        out_rgb_s4 = 24'hFF0000; // Red = OFF spike
                    else
                        out_rgb_s4 = {2'b00, rgb_s4[23:18], 2'b00, rgb_s4[15:10], 2'b00, rgb_s4[7:2]};
                end
                default: // Red/Cyan 3D Anaglyph
                    out_rgb_s4 = {rgb_s4[23:16], right_gb_s4};
            endcase
        end
    end

    always @(posedge aclk) begin
        if (!aresetn || cfg_soft_reset_pulse) begin
            m_axis_tvalid <= 1'b0;
            m_axis_tdata  <= {DATA_WIDTH{1'b0}};
            m_axis_tuser  <= 1'b0;
            m_axis_tlast  <= 1'b0;
            for (k = 0; k < 31; k = k + 1)
                shift_fifo[k] <= 16'd0;
        end else if (pipe_advance) begin
            m_axis_tvalid <= v4;
            if (v4) begin
                // Update 31-tap stereo shift register (G & B channels only)
                shift_fifo[0] <= rgb_s4[15:0];
                for (k = 1; k < 31; k = k + 1)
                    shift_fifo[k] <= shift_fifo[k - 1];

                if (DATA_WIDTH > 24)
                    m_axis_tdata <= {{(DATA_WIDTH-24){1'b0}}, out_rgb_s4};
                else
                    m_axis_tdata <= out_rgb_s4;

                m_axis_tuser <= cfg_stream_mode ? sof_s4 : tuser_s4;
                m_axis_tlast <= cfg_stream_mode ? eof_s4 : tlast_s4;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Hardware Neuromorphic Telemetry Counters (For Sparsity & Power Metrics)
    // -------------------------------------------------------------------------
    always @(posedge aclk) begin
        if (!aresetn || cfg_soft_reset_pulse || cfg_clear_stats_pulse) begin
            stat_total_pixels <= 32'd0;
            stat_on_spikes    <= 32'd0;
            stat_off_spikes   <= 32'd0;
            stat_snn_spikes   <= 32'd0;
            stat_gated_cycles <= 32'd0;
            stat_bram_writes  <= 32'd0;
        end else begin
            if (v2 && pipe_advance) begin
                stat_total_pixels <= stat_total_pixels + 32'd1;
                if (on_spike_s2)  stat_on_spikes  <= stat_on_spikes + 32'd1;
                if (off_spike_s2) stat_off_spikes <= stat_off_spikes + 32'd1;
                if (!snn_gate_s2) stat_gated_cycles <= stat_gated_cycles + 32'd1;
            end
            if (v2b && pipe_advance && snn_spike_s2b) begin
                stat_snn_spikes <= stat_snn_spikes + 32'd1;
            end
            if (bram_we_reg) begin
                stat_bram_writes <= stat_bram_writes + 32'd1;
            end
        end
    end

endmodule
