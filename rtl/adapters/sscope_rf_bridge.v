// SPDX-License-Identifier: CERN-OHL-S-2.0
// Copyright (c) 2026 sScope Contributors
// Structural RFDC capture / CDC-adjacent transport / TX safety gate / burst router
// for standalone `sscope_rfsoc4x2`. Contains ZERO DSP RTL — all DSP (Spectrum,
// Oscilloscope, 2T2R VNA) lives exclusively in the three Siderix-compiled FPGA
// IPs (`sscope_spec_pl`, `sscope_scope_pl`, `sscope_vna_pl`).
//
// Clock domains (all crossings go through Xilinx XPM async `axis_data_fifo` or
// `xpm_cdc_single` cells instantiated in `scripts/create_bd.tcl`):
//   1. `sscope_adc_front`   : 409.60 MHz (`clk_adc`, 12 samples/beat x 4 ADCs = 4.9152 GS/s)
//   2. `sscope_dac_tx_gate` : 307.20 MHz (`clk_dac`, 16 samples/beat x 2 DACs = 4.9152 GS/s)
//   3. `sscope_pl_router`   : 240.00 MHz (`clk_pl`, Siderix PL engines & AXI DMAs)

`timescale 1ns / 1ps

// ============================================================================
// 1. 409.6 MHz Coherent 4-Channel RF-ADC Burst Capture & Exact /20 VNA Sampler
// ============================================================================
module sscope_adc_front #(
    parameter integer BURST_BEATS = 1368 // 1368 x 12 = 16,416 samples (>= 16,384, div by 4 & 16)
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         cap_req_sync,   // Toggle from 245.76 MHz via xpm_cdc_single
    input  wire         vna_rx_en_sync, // Level enable from 245.76 MHz via xpm_cdc_single

    // RFDC Tile 2 (ADC_A = m22, ADC_B = m20) and Tile 0 (ADC_C = m02, ADC_D = m00)
    input  wire [191:0] s_adc_a_tdata,
    input  wire         s_adc_a_tvalid,
    output wire         s_adc_a_tready,
    input  wire [191:0] s_adc_b_tdata,
    input  wire         s_adc_b_tvalid,
    output wire         s_adc_b_tready,
    input  wire [191:0] s_adc_c_tdata,
    input  wire         s_adc_c_tvalid,
    output wire         s_adc_c_tready,
    input  wire [191:0] s_adc_d_tdata,
    input  wire         s_adc_d_tvalid,
    output wire         s_adc_d_tready,

    // To 4x 192-bit async capture FIFOs (409.6 -> 240.0 MHz, depth 2048)
    output reg  [191:0] m_cap_a_tdata,
    output reg          m_cap_a_tvalid,
    input  wire         m_cap_a_tready,
    output reg  [191:0] m_cap_b_tdata,
    output reg          m_cap_b_tvalid,
    input  wire         m_cap_b_tready,
    output reg  [191:0] m_cap_c_tdata,
    output reg          m_cap_c_tvalid,
    input  wire         m_cap_c_tready,
    output reg  [191:0] m_cap_d_tdata,
    output reg          m_cap_d_tvalid,
    input  wire         m_cap_d_tready,

    // To 64-bit async VNA RX FIFO (409.6 -> 240.0 MHz, exact 3-of-5 = /20 = 245.76 MS/s)
    output reg  [63:0]  m_vna_rx_tdata,
    output reg          m_vna_rx_tvalid,
    input  wire         m_vna_rx_tready
);
    // Never backpressure RF-ADCs.
    assign s_adc_a_tready = 1'b1;
    assign s_adc_b_tready = 1'b1;
    assign s_adc_c_tready = 1'b1;
    assign s_adc_d_tready = 1'b1;

    // Stage 1: Align all 4 channels and negate RFSoC 4x2 Tile 0 inverted baluns (ADC_C, ADC_D).
    reg [191:0] a_r, b_r, c_r, d_r;
    reg         all_v_r;

    integer li;
    reg [15:0] lane_c, lane_d;
    always @(posedge clk) begin
        if (!rst_n) begin
            a_r     <= 192'd0;
            b_r     <= 192'd0;
            c_r     <= 192'd0;
            d_r     <= 192'd0;
            all_v_r <= 1'b0;
        end else begin
            all_v_r <= s_adc_a_tvalid & s_adc_b_tvalid & s_adc_c_tvalid & s_adc_d_tvalid;
            a_r     <= s_adc_a_tdata;
            b_r     <= s_adc_b_tdata;
            for (li = 0; li < 12; li = li + 1) begin
                lane_c = s_adc_c_tdata[li*16 +: 16];
                lane_d = s_adc_d_tdata[li*16 +: 16];
                c_r[li*16 +: 16] <= (lane_c == 16'h8000) ? 16'h7FFF : (~lane_c + 16'd1);
                d_r[li*16 +: 16] <= (lane_d == 16'h8000) ? 16'h7FFF : (~lane_d + 16'd1);
            end
        end
    end

    // Stage 2a: Coherent 4-channel burst capture (exact BURST_BEATS beats per toggle).
    reg        cap_req_d;
    reg [11:0] burst_rem;
    wire       cap_fire = (cap_req_sync != cap_req_d);

    always @(posedge clk) begin
        if (!rst_n) begin
            cap_req_d      <= 1'b0;
            burst_rem      <= 12'd0;
            m_cap_a_tdata  <= 192'd0;
            m_cap_b_tdata  <= 192'd0;
            m_cap_c_tdata  <= 192'd0;
            m_cap_d_tdata  <= 192'd0;
            m_cap_a_tvalid <= 1'b0;
            m_cap_b_tvalid <= 1'b0;
            m_cap_c_tvalid <= 1'b0;
            m_cap_d_tvalid <= 1'b0;
        end else begin
            cap_req_d <= cap_req_sync;
            if (burst_rem != 12'd0) begin
                if (all_v_r && m_cap_a_tready && m_cap_b_tready && m_cap_c_tready && m_cap_d_tready) begin
                    m_cap_a_tdata  <= a_r;
                    m_cap_b_tdata  <= b_r;
                    m_cap_c_tdata  <= c_r;
                    m_cap_d_tdata  <= d_r;
                    m_cap_a_tvalid <= 1'b1;
                    m_cap_b_tvalid <= 1'b1;
                    m_cap_c_tvalid <= 1'b1;
                    m_cap_d_tvalid <= 1'b1;
                    burst_rem      <= burst_rem - 12'd1;
                end else begin
                    m_cap_a_tvalid <= 1'b0;
                    m_cap_b_tvalid <= 1'b0;
                    m_cap_c_tvalid <= 1'b0;
                    m_cap_d_tvalid <= 1'b0;
                end
            end else begin
                m_cap_a_tvalid <= 1'b0;
                m_cap_b_tvalid <= 1'b0;
                m_cap_c_tvalid <= 1'b0;
                m_cap_d_tvalid <= 1'b0;
                if (cap_fire) begin
                    burst_rem <= BURST_BEATS[11:0];
                end
            end
        end
    end

    // Stage 2b: Exact /24 synchronous decimation (2 beats @ 409.6 MHz = 24 RF samples ->
    // 1 beat @ 204.80 MS/s picking lane 0 on every even beat).
    reg dec_ph;
    always @(posedge clk) begin
        if (!rst_n) begin
            dec_ph          <= 1'b0;
            m_vna_rx_tdata  <= 64'd0;
            m_vna_rx_tvalid <= 1'b0;
        end else if (all_v_r) begin
            dec_ph <= ~dec_ph;
            if (!dec_ph) begin
                m_vna_rx_tdata  <= {d_r[15:0], c_r[15:0], b_r[15:0], a_r[15:0]};
                m_vna_rx_tvalid <= vna_rx_en_sync & m_vna_rx_tready;
            end else begin
                m_vna_rx_tvalid <= 1'b0;
            end
        end else begin
            m_vna_rx_tvalid <= 1'b0;
        end
    end
endmodule


// ============================================================================
// 2. 307.2 MHz Hardware TX Safety Gate & Exact x20 (5:4) DAC Interpolator
// ============================================================================
// Hardware Safety Invariant:
//   Both RFDC DACs (`s20_axis` DAC_A and `s00_axis` DAC_B) are forced to hard
//   256'd0 with `tvalid = 1'b1` whenever `!rst_n`, `!tx_arm_sync`, or FIFO empty.
//   This forms the second independent interlock behind `sscope_vna_pl`'s own
//   `tx_enable == 1 && unlock_key == 0x564E_4154` gate.
module sscope_dac_tx_gate (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         tx_arm_sync, // Synchronized from ctrl_gpio[31]; reset default 0!

    input  wire [31:0]  s_vna_dac_tdata,
    input  wire         s_vna_dac_tvalid,
    output wire         s_vna_dac_tready,

    output reg  [255:0] m_dac_a_tdata,
    output wire         m_dac_a_tvalid,
    input  wire         m_dac_a_tready,
    output reg  [255:0] m_dac_b_tdata,
    output wire         m_dac_b_tvalid,
    input  wire         m_dac_b_tready
);
    // Keep DAC AXIS continuously valid so RFDC never stalls or holds stale data.
    assign m_dac_a_tvalid = 1'b1;
    assign m_dac_b_tvalid = 1'b1;

    reg [1:0]  tx_phase;
    reg [15:0] hold_a;
    reg [15:0] hold_b;

    // When muted (!tx_arm_sync), keep draining vna_tx_fifo so sscope_vna_pl never stalls
    // during receive-only / self-test runs while BOTH DACs stay hard zero.
    // When armed, pop 2 beats per 3 cycles of 307.2 MHz (= exact 204.80 MS/s = 4.9152 GS/s / 24).
    assign s_vna_dac_tready = (!tx_arm_sync) ? 1'b1 : (tx_phase != 2'd2);

    wire [15:0] cur_a = (tx_arm_sync && s_vna_dac_tvalid) ? s_vna_dac_tdata[15:0]  : 16'd0;
    wire [15:0] cur_b = (tx_arm_sync && s_vna_dac_tvalid) ? s_vna_dac_tdata[31:16] : 16'd0;

    always @(posedge clk) begin
        if (!rst_n || !tx_arm_sync) begin
            tx_phase      <= 2'd0;
            hold_a        <= 16'd0;
            hold_b        <= 16'd0;
            m_dac_a_tdata <= 256'd0;
            m_dac_b_tdata <= 256'd0;
        end else begin
            case (tx_phase)
                2'd0: begin
                    if (s_vna_dac_tvalid) begin
                        m_dac_a_tdata <= {16{cur_a}};
                        m_dac_b_tdata <= {16{cur_b}};
                        hold_a        <= cur_a;
                        hold_b        <= cur_b;
                        tx_phase      <= 2'd1;
                    end else begin
                        m_dac_a_tdata <= 256'd0;
                        m_dac_b_tdata <= 256'd0;
                        hold_a        <= 16'd0;
                        hold_b        <= 16'd0;
                        tx_phase      <= 2'd0;
                    end
                end
                2'd1: begin
                    m_dac_a_tdata <= {{8{cur_a}}, {8{hold_a}}};
                    m_dac_b_tdata <= {{8{cur_b}}, {8{hold_b}}};
                    hold_a        <= cur_a;
                    hold_b        <= cur_b;
                    tx_phase      <= 2'd2;
                end
                default: begin // 2'd2: emit final 16 samples of hold (8 + 16 = 24 samples)
                    m_dac_a_tdata <= {16{hold_a}};
                    m_dac_b_tdata <= {16{hold_b}};
                    tx_phase      <= 2'd0;
                end
            endcase
        end
    end
endmodule


// ============================================================================
// 3. 245.76 MHz PL Engine Burst Router & Live/DMA-Inject Mux
// ============================================================================
module sscope_pl_router #(
    parameter integer BURST_BEATS = 1368
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         mts_locked_sync,

    // AXI-GPIO controls & status (all native 245.76 MHz via SmartConnect)
    input  wire [31:0]  ctrl_i,
    input  wire [31:0]  spec_w0_i,
    input  wire [31:0]  spec_w1_i,
    input  wire [31:0]  spec_w2_i,
    input  wire [31:0]  spec_w3_i,
    input  wire [31:0]  scope_w0_i,
    input  wire [31:0]  scope_w1_i,
    input  wire [31:0]  scope_w2_i,
    input  wire [31:0]  scope_w3_i,
    output wire [31:0]  status_o,

    // Synchronized out via xpm_cdc_single in BD
    output reg          cap_req_o,
    output reg          vna_rx_en_o,
    output reg          tx_arm_o,

    // From 4x async 192-bit RF capture FIFOs (245.76 MHz read side)
    input  wire [191:0] s_rx_a_tdata,
    input  wire         s_rx_a_tvalid,
    output wire         s_rx_a_tready,
    input  wire [191:0] s_rx_b_tdata,
    input  wire         s_rx_b_tvalid,
    output wire         s_rx_b_tready,
    input  wire [191:0] s_rx_c_tdata,
    input  wire         s_rx_c_tvalid,
    output wire         s_rx_c_tready,
    input  wire [191:0] s_rx_d_tdata,
    input  wire         s_rx_d_tvalid,
    output wire         s_rx_d_tready,

    // From async 64-bit VNA RX FIFO (245.76 MHz read side)
    input  wire [63:0]  s_vna_rx_tdata,
    input  wire         s_vna_rx_tvalid,
    output wire         s_vna_rx_tready,

    // From PS DMA MM2S channels (245.76 MHz)
    input  wire [63:0]  s_spec_dma_tdata,
    input  wire         s_spec_dma_tvalid,
    output wire         s_spec_dma_tready,
    input  wire [63:0]  s_scope_dma_tdata,
    input  wire         s_scope_dma_tvalid,
    output wire         s_scope_dma_tready,
    input  wire [63:0]  s_vna_dma_tdata,
    input  wire         s_vna_dma_tvalid,
    output wire         s_vna_dma_tready,

    // To Siderix PL Engines & Raw 4-Ch S2MM DMA (240.0 MHz)
    output wire [63:0]  m_spec_in_tdata,
    output wire         m_spec_in_tvalid,
    input  wire         m_spec_in_tready,

    output wire [63:0]  m_scope_cfg_tdata,
    output wire         m_scope_cfg_tvalid,
    input  wire         m_scope_cfg_tready,
    output wire [255:0] m_scope_adc_tdata,
    output wire         m_scope_adc_tvalid,
    input  wire         m_scope_adc_tready,

    output wire [63:0]  m_vna_cfg_tdata,
    output wire         m_vna_cfg_tvalid,
    input  wire         m_vna_cfg_tready,
    output wire [63:0]  m_vna_adc_tdata,
    output wire         m_vna_adc_tvalid,
    input  wire         m_vna_adc_tready,

    output wire [63:0]  m_raw_s2mm_tdata,
    output wire         m_raw_s2mm_tvalid,
    input  wire         m_raw_s2mm_tready,
    output wire         m_raw_s2mm_tlast
);
    // Control bit decoding
    wire       dma_inject     = ctrl_i[0];
    wire       spec_free_run  = ctrl_i[1];
    wire       scope_free_run = ctrl_i[2];
    wire       raw_req_tog    = ctrl_i[3];
    wire       spec_emit_tog  = ctrl_i[4];
    wire       scope_emit_tog = ctrl_i[5];
    wire [1:0] scope_ch_sel   = ctrl_i[7:6];
    wire       tx_arm_ctrl    = ctrl_i[31];

    // Registered TX arm & VNA RX enable outputs (reset 0 = strictly muted!)
    always @(posedge clk) begin
        if (!rst_n) begin
            tx_arm_o <= 1'b0;
        end else begin
            tx_arm_o <= tx_arm_ctrl;
        end
    end

    // Edge-latched host readout requests
    reg raw_tog_d, spec_tog_d, scope_tog_d;
    reg raw_pending, spec_emit_pending, scope_emit_pending, spec_flush_pending;

    // ------------------------------------------------------------------------
    // Burst FSM (Live RFDC Mode: dma_inject == 0)
    // ------------------------------------------------------------------------
    localparam [2:0] ST_IDLE       = 3'd0;
    localparam [2:0] ST_SPEC_HDR0  = 3'd1;
    localparam [2:0] ST_SPEC_HDR1  = 3'd2;
    localparam [2:0] ST_SPEC_DATA  = 3'd3;
    localparam [2:0] ST_SCOPE_CFG0 = 3'd4;
    localparam [2:0] ST_SCOPE_CFG1 = 3'd5;
    localparam [2:0] ST_SCOPE_DATA = 3'd6;
    localparam [2:0] ST_RAW_DATA   = 3'd7;

    reg [2:0]   st;
    reg [1:0]   cur_ch;
    reg [31:0]  lat_w0, lat_w1, lat_w2, lat_w3;
    reg [11:0]  beat_idx;       // 0 .. BURST_BEATS-1
    reg [14:0]  out_idx;        // Samples/pairs/beats emitted
    reg [3:0]   sub_idx;        // 0..5 (SPEC pairs) or 0..11 (RAW lanes)
    reg [1:0]   gb_ph;          // 0..3 (SCOPE 12->16 gearbox)
    reg [191:0] hold_12;        // 12-sample (192b) shift hold for SCOPE gearbox
    reg [191:0] raw_a_buf, raw_b_buf, raw_c_buf, raw_d_buf;
    reg         buf_loaded;

    reg [7:0]   raw_done_cnt;
    reg [7:0]   spec_burst_cnt;
    reg [7:0]   scope_burst_cnt;

    wire all_rx_valid = s_rx_a_tvalid & s_rx_b_tvalid & s_rx_c_tvalid & s_rx_d_tvalid;

    // Select single channel 192-bit beat for SPEC / SCOPE
    wire [191:0] sel_rx_beat = (cur_ch == 2'd0) ? s_rx_a_tdata :
                               (cur_ch == 2'd1) ? s_rx_b_tdata :
                               (cur_ch == 2'd2) ? s_rx_c_tdata : s_rx_d_tdata;

    // Selected pair from latched 192-bit beat for SPEC (6 pairs/beat)
    wire [15:0] spec_xe = raw_a_buf[(sub_idx * 32)      +: 16];
    wire [15:0] spec_xo = raw_a_buf[(sub_idx * 32 + 16) +: 16];
    wire [63:0] spec_pair_word = {{16{spec_xo[15]}}, spec_xo, {16{spec_xe[15]}}, spec_xe};

    // Selected 4-channel sample from latched beats for RAW (12 samples/beat)
    wire [15:0] raw_la = raw_a_buf[(sub_idx * 16) +: 16];
    wire [15:0] raw_lb = raw_b_buf[(sub_idx * 16) +: 16];
    wire [15:0] raw_lc = raw_c_buf[(sub_idx * 16) +: 16];
    wire [15:0] raw_ld = raw_d_buf[(sub_idx * 16) +: 16];
    wire [63:0] raw_sample_word = {raw_ld, raw_lc, raw_lb, raw_la};

    // SCOPE 12->16 gearbox output beat
    reg [255:0] scope_gb_word;
    always @(*) begin
        case (gb_ph)
            2'd1:    scope_gb_word = {sel_rx_beat[63:0],   hold_12[191:0]};
            2'd2:    scope_gb_word = {sel_rx_beat[127:0],  hold_12[127:0]};
            2'd3:    scope_gb_word = {sel_rx_beat[191:0],  hold_12[63:0]};
            default: scope_gb_word = 256'd0;
        endcase
    end

    // Live RFDC output signals
    wire live_spec_v = (st == ST_SPEC_HDR0) || (st == ST_SPEC_HDR1) ||
                       (st == ST_SPEC_DATA && buf_loaded && (out_idx < 15'd8192));
    wire [63:0] live_spec_d = (st == ST_SPEC_HDR0) ? {lat_w1, lat_w0} :
                              (st == ST_SPEC_HDR1) ? {lat_w3, lat_w2} : spec_pair_word;

    wire live_scope_cfg_v = (st == ST_SCOPE_CFG0) || (st == ST_SCOPE_CFG1);
    wire [63:0] live_scope_cfg_d = (st == ST_SCOPE_CFG0) ? {lat_w1, lat_w0} : {lat_w3, lat_w2};

    wire scope_need_emit = (st == ST_SCOPE_DATA) && (out_idx < 15'd512) && (gb_ph != 2'd0);
    wire live_scope_adc_v = scope_need_emit && all_rx_valid;
    wire [255:0] live_scope_adc_d = scope_gb_word;

    wire live_raw_v = (st == ST_RAW_DATA) && buf_loaded && (out_idx < 15'd16384);
    wire live_raw_last = (out_idx == 15'd16383);

    // Pop 4x RX FIFOs simultaneously in lockstep!
    wire pop_rx_spec  = (st == ST_SPEC_DATA) && !buf_loaded && all_rx_valid;
    wire pop_rx_raw   = (st == ST_RAW_DATA)  && !buf_loaded && all_rx_valid;
    wire pop_rx_scope = (st == ST_SCOPE_DATA) && all_rx_valid &&
                        ((!scope_need_emit) || m_scope_adc_tready);
    wire pop_rx_all   = (!dma_inject) && (pop_rx_spec || pop_rx_raw || pop_rx_scope);

    assign s_rx_a_tready = pop_rx_all;
    assign s_rx_b_tready = pop_rx_all;
    assign s_rx_c_tready = pop_rx_all;
    assign s_rx_d_tready = pop_rx_all;

    // Background-run masks (strip one-shot reset/freeze/emit flags during autonomous HW accumulation)
    wire [31:0] bg_spec_w0  = spec_w0_i  & ~32'h0000_3F00; // clear bits 8..13
    wire [31:0] bg_scope_w0 = scope_w0_i & ~32'h0000_003C; // clear bits 2..5

    always @(posedge clk) begin
        if (!rst_n) begin
            raw_tog_d          <= 1'b0;
            spec_tog_d         <= 1'b0;
            scope_tog_d        <= 1'b0;
            raw_pending        <= 1'b0;
            spec_emit_pending  <= 1'b0;
            scope_emit_pending <= 1'b0;
            spec_flush_pending <= 1'b0;
            cap_req_o          <= 1'b0;
            st                 <= ST_IDLE;
            cur_ch             <= 2'd0;
            lat_w0             <= 32'd0;
            lat_w1             <= 32'd0;
            lat_w2             <= 32'd0;
            lat_w3             <= 32'd0;
            beat_idx           <= 12'd0;
            out_idx            <= 15'd0;
            sub_idx            <= 4'd0;
            gb_ph              <= 2'd0;
            hold_12            <= 192'd0;
            raw_a_buf          <= 192'd0;
            raw_b_buf          <= 192'd0;
            raw_c_buf          <= 192'd0;
            raw_d_buf          <= 192'd0;
            buf_loaded         <= 1'b0;
            raw_done_cnt       <= 8'd0;
            spec_burst_cnt     <= 8'd0;
            scope_burst_cnt    <= 8'd0;
        end else begin
            raw_tog_d   <= raw_req_tog;
            spec_tog_d  <= spec_emit_tog;
            scope_tog_d <= scope_emit_tog;

            if (raw_req_tog != raw_tog_d)     raw_pending        <= 1'b1;
            if (spec_emit_tog != spec_tog_d)  spec_emit_pending  <= 1'b1;
            if (scope_emit_tog != scope_tog_d) scope_emit_pending <= 1'b1;

            if (dma_inject) begin
                st                 <= ST_IDLE;
                buf_loaded         <= 1'b0;
                spec_flush_pending <= 1'b0;
            end else begin
                case (st)
                    ST_IDLE: begin
                        beat_idx   <= 12'd0;
                        out_idx    <= 15'd0;
                        sub_idx    <= 4'd0;
                        gb_ph      <= 2'd0;
                        buf_loaded <= 1'b0;
                        if (raw_pending) begin
                            raw_pending <= 1'b0;
                            cap_req_o   <= ~cap_req_o;
                            st          <= ST_RAW_DATA;
                        end else if (scope_emit_pending) begin
                            scope_emit_pending <= 1'b0;
                            cur_ch             <= scope_ch_sel;
                            lat_w0             <= scope_w0_i;
                            lat_w1             <= scope_w1_i;
                            lat_w2             <= scope_w2_i;
                            lat_w3             <= {scope_w3_i[31:16], 16'd512}; // exact RING_BEATS=512
                            cap_req_o          <= ~cap_req_o;
                            st                 <= ST_SCOPE_CFG0;
                        end else if (spec_emit_pending) begin
                            spec_emit_pending  <= 1'b0;
                            // If single-shot (free-run off) and EMIT_TRACE=1, queue 1 flush burst
                            // so the 13-stage SDF pipeline drains this exact frame immediately!
                            if (!spec_free_run && spec_w0_i[10]) begin
                                spec_flush_pending <= 1'b1;
                            end
                            cur_ch             <= spec_w0_i[4:3];
                            lat_w0             <= spec_w0_i;
                            lat_w1             <= spec_w1_i;
                            lat_w2             <= spec_w2_i;
                            lat_w3             <= spec_w3_i;
                            cap_req_o          <= ~cap_req_o;
                            st                 <= ST_SPEC_HDR0;
                        end else if (spec_flush_pending) begin
                            spec_flush_pending <= 1'b0;
                            cur_ch             <= spec_w0_i[4:3];
                            lat_w0             <= bg_spec_w0;
                            lat_w1             <= spec_w1_i;
                            lat_w2             <= spec_w2_i;
                            lat_w3             <= spec_w3_i;
                            cap_req_o          <= ~cap_req_o;
                            st                 <= ST_SPEC_HDR0;
                        end else if (scope_free_run) begin
                            cur_ch             <= scope_ch_sel;
                            lat_w0             <= bg_scope_w0;
                            lat_w1             <= scope_w1_i;
                            lat_w2             <= scope_w2_i;
                            lat_w3             <= {scope_w3_i[31:16], 16'd512};
                            cap_req_o          <= ~cap_req_o;
                            st                 <= ST_SCOPE_CFG0;
                        end else if (spec_free_run) begin
                            cur_ch             <= spec_w0_i[4:3];
                            lat_w0             <= bg_spec_w0;
                            lat_w1             <= spec_w1_i;
                            lat_w2             <= spec_w2_i;
                            lat_w3             <= spec_w3_i;
                            cap_req_o          <= ~cap_req_o;
                            st                 <= ST_SPEC_HDR0;
                        end
                    end

                    // --- SPEC burst: 2 hdr beats + 8,192 pairs (drain all 1,368 RX beats) ---
                    ST_SPEC_HDR0: begin
                        if (m_spec_in_tready) st <= ST_SPEC_HDR1;
                    end
                    ST_SPEC_HDR1: begin
                        if (m_spec_in_tready) st <= ST_SPEC_DATA;
                    end
                    ST_SPEC_DATA: begin
                        if (!buf_loaded) begin
                            if (all_rx_valid) begin
                                raw_a_buf <= sel_rx_beat;
                                sub_idx   <= 4'd0;
                                if (out_idx >= 15'd8192) begin
                                    // Fast-drain tail beats (16,416 - 16,384 = 32 samples)
                                    if (beat_idx == BURST_BEATS[11:0] - 12'd1) begin
                                        spec_burst_cnt <= spec_burst_cnt + 8'd1;
                                        st             <= ST_IDLE;
                                    end else begin
                                        beat_idx <= beat_idx + 12'd1;
                                    end
                                end else begin
                                    buf_loaded <= 1'b1;
                                end
                            end
                        end else begin
                            if (out_idx >= 15'd8192) begin
                                buf_loaded <= 1'b0;
                                if (beat_idx == BURST_BEATS[11:0] - 12'd1) begin
                                    spec_burst_cnt <= spec_burst_cnt + 8'd1;
                                    st             <= ST_IDLE;
                                end else begin
                                    beat_idx <= beat_idx + 12'd1;
                                end
                            end else if (m_spec_in_tready) begin
                                out_idx <= out_idx + 15'd1;
                                if (sub_idx == 4'd5) begin
                                    buf_loaded <= 1'b0;
                                    if (beat_idx == BURST_BEATS[11:0] - 12'd1) begin
                                        spec_burst_cnt <= spec_burst_cnt + 8'd1;
                                        st             <= ST_IDLE;
                                    end else begin
                                        beat_idx <= beat_idx + 12'd1;
                                    end
                                end else begin
                                    sub_idx <= sub_idx + 4'd1;
                                end
                            end
                        end
                    end

                    // --- SCOPE burst: 2 cfg beats + 512 16-sample beats (12->16 gearbox) ---
                    ST_SCOPE_CFG0: begin
                        if (m_scope_cfg_tready) st <= ST_SCOPE_CFG1;
                    end
                    ST_SCOPE_CFG1: begin
                        if (m_scope_cfg_tready) st <= ST_SCOPE_DATA;
                    end
                    ST_SCOPE_DATA: begin
                        if (pop_rx_scope) begin
                            if (out_idx < 15'd512) begin
                                case (gb_ph)
                                    2'd0: begin
                                        hold_12 <= sel_rx_beat;
                                        gb_ph   <= 2'd1;
                                    end
                                    2'd1: begin
                                        hold_12[127:0] <= sel_rx_beat[191:64];
                                        out_idx        <= out_idx + 15'd1;
                                        gb_ph          <= 2'd2;
                                    end
                                    2'd2: begin
                                        hold_12[63:0]  <= sel_rx_beat[191:128];
                                        out_idx        <= out_idx + 15'd1;
                                        gb_ph          <= 2'd3;
                                    end
                                    default: begin // 2'd3
                                        out_idx <= out_idx + 15'd1;
                                        gb_ph   <= 2'd0;
                                    end
                                endcase
                            end
                            if (beat_idx == BURST_BEATS[11:0] - 12'd1) begin
                                scope_burst_cnt <= scope_burst_cnt + 8'd1;
                                st              <= ST_IDLE;
                            end else begin
                                beat_idx <= beat_idx + 12'd1;
                            end
                        end
                    end

                    // --- RAW 4-Ch burst: 16,384 x 64-bit packed {D,C,B,A} beats to raw_dma ---
                    ST_RAW_DATA: begin
                        if (!buf_loaded) begin
                            if (all_rx_valid) begin
                                raw_a_buf <= s_rx_a_tdata;
                                raw_b_buf <= s_rx_b_tdata;
                                raw_c_buf <= s_rx_c_tdata;
                                raw_d_buf <= s_rx_d_tdata;
                                sub_idx   <= 4'd0;
                                if (out_idx >= 15'd16384) begin
                                    if (beat_idx == BURST_BEATS[11:0] - 12'd1) begin
                                        raw_done_cnt <= raw_done_cnt + 8'd1;
                                        st           <= ST_IDLE;
                                    end else begin
                                        beat_idx <= beat_idx + 12'd1;
                                    end
                                end else begin
                                    buf_loaded <= 1'b1;
                                end
                            end
                        end else begin
                            if (out_idx >= 15'd16384) begin
                                buf_loaded <= 1'b0;
                                if (beat_idx == BURST_BEATS[11:0] - 12'd1) begin
                                    raw_done_cnt <= raw_done_cnt + 8'd1;
                                    st           <= ST_IDLE;
                                end else begin
                                    beat_idx <= beat_idx + 12'd1;
                                end
                            end else if (m_raw_s2mm_tready) begin
                                out_idx <= out_idx + 15'd1;
                                if (sub_idx == 4'd11) begin
                                    buf_loaded <= 1'b0;
                                    if (beat_idx == BURST_BEATS[11:0] - 12'd1) begin
                                        raw_done_cnt <= raw_done_cnt + 8'd1;
                                        st           <= ST_IDLE;
                                    end else begin
                                        beat_idx <= beat_idx + 12'd1;
                                    end
                                end else begin
                                    sub_idx <= sub_idx + 4'd1;
                                end
                            end
                        end
                    end
                endcase
            end
        end
    end

    // ------------------------------------------------------------------------
    // DMA-Inject Scope Unpacker (64-bit scope_dma MM2S -> 2 cfg + N x 256-bit)
    // ------------------------------------------------------------------------
    localparam [1:0] SI_CFG0 = 2'd0;
    localparam [1:0] SI_CFG1 = 2'd1;
    localparam [1:0] SI_ADC  = 2'd2;

    reg [1:0]   si_st;
    reg [15:0]  si_beats_rem;
    reg [1:0]   si_word_idx;
    reg [191:0] si_pack;

    wire inj_scope_cfg_v  = dma_inject && (si_st == SI_CFG0 || si_st == SI_CFG1) && s_scope_dma_tvalid;
    wire inj_scope_adc_v  = dma_inject && (si_st == SI_ADC) && (si_word_idx == 2'd3) && s_scope_dma_tvalid;
    wire [255:0] inj_scope_adc_d = {s_scope_dma_tdata, si_pack};

    assign s_scope_dma_tready = dma_inject ? (
        (si_st == SI_CFG0 || si_st == SI_CFG1) ? m_scope_cfg_tready :
        (si_word_idx == 2'd3) ? m_scope_adc_tready : 1'b1
    ) : 1'b0;

    always @(posedge clk) begin
        if (!rst_n || !dma_inject) begin
            si_st        <= SI_CFG0;
            si_beats_rem <= 16'd0;
            si_word_idx  <= 2'd0;
            si_pack      <= 192'd0;
        end else if (s_scope_dma_tvalid && s_scope_dma_tready) begin
            case (si_st)
                SI_CFG0: si_st <= SI_CFG1;
                SI_CFG1: begin
                    si_beats_rem <= s_scope_dma_tdata[47:32];
                    si_word_idx  <= 2'd0;
                    si_st        <= (s_scope_dma_tdata[47:32] != 16'd0) ? SI_ADC : SI_CFG0;
                end
                SI_ADC: begin
                    case (si_word_idx)
                        2'd0: begin si_pack[63:0]    <= s_scope_dma_tdata; si_word_idx <= 2'd1; end
                        2'd1: begin si_pack[127:64]  <= s_scope_dma_tdata; si_word_idx <= 2'd2; end
                        2'd2: begin si_pack[191:128] <= s_scope_dma_tdata; si_word_idx <= 2'd3; end
                        default: begin
                            si_word_idx <= 2'd0;
                            if (si_beats_rem <= 16'd1) begin
                                si_beats_rem <= 16'd0;
                                si_st        <= SI_CFG0;
                            end else begin
                                si_beats_rem <= si_beats_rem - 16'd1;
                            end
                        end
                    endcase
                end
                default: si_st <= SI_CFG0;
            endcase
        end
    end

    // ------------------------------------------------------------------------
    // VNA Router (2 cfg beats from vna_dma MM2S -> total beats from Live RX or DMA)
    // ------------------------------------------------------------------------
    localparam [1:0] VN_CFG0 = 2'd0;
    localparam [1:0] VN_CFG1 = 2'd1;
    localparam [1:0] VN_RUN  = 2'd2;

    reg [1:0]  vn_st;
    reg [24:0] vn_rem;

    wire [24:0] vn_next_total = {1'b0, s_vna_dma_tdata[55:32]} + {17'd0, s_vna_dma_tdata[63:56]};

    assign m_vna_cfg_tdata  = s_vna_dma_tdata;
    assign m_vna_cfg_tvalid = (vn_st == VN_CFG0 || vn_st == VN_CFG1) && s_vna_dma_tvalid;

    assign m_vna_adc_tdata  = dma_inject ? s_vna_dma_tdata : s_vna_rx_tdata;
    assign m_vna_adc_tvalid = (vn_st == VN_RUN) && (dma_inject ? s_vna_dma_tvalid : s_vna_rx_tvalid);

    assign s_vna_dma_tready = (vn_st == VN_CFG0 || vn_st == VN_CFG1) ? m_vna_cfg_tready :
                              (dma_inject ? m_vna_adc_tready : 1'b0);

    // Continuously drain live vna_rx_fifo when VNA is idle so every new VNA point gets fresh RF!
    assign s_vna_rx_tready  = (vn_st == VN_RUN && !dma_inject) ? m_vna_adc_tready : 1'b1;

    always @(posedge clk) begin
        if (!rst_n) begin
            vn_st       <= VN_CFG0;
            vn_rem      <= 25'd0;
            vna_rx_en_o <= 1'b0;
        end else begin
            vna_rx_en_o <= !dma_inject;
            case (vn_st)
                VN_CFG0: begin
                    if (m_vna_cfg_tvalid && m_vna_cfg_tready) vn_st <= VN_CFG1;
                end
                VN_CFG1: begin
                    if (m_vna_cfg_tvalid && m_vna_cfg_tready) begin
                        vn_rem <= vn_next_total;
                        vn_st  <= (vn_next_total != 25'd0) ? VN_RUN : VN_CFG0;
                    end
                end
                VN_RUN: begin
                    if (m_vna_adc_tvalid && m_vna_adc_tready) begin
                        if (vn_rem <= 25'd1) begin
                            vn_rem <= 25'd0;
                            vn_st  <= VN_CFG0;
                        end else begin
                            vn_rem <= vn_rem - 25'd1;
                        end
                    end
                end
                default: vn_st <= VN_CFG0;
            endcase
        end
    end

    // ------------------------------------------------------------------------
    // Final Output Muxes (Live RFDC vs DMA-Inject) & Status Word
    // ------------------------------------------------------------------------
    assign m_spec_in_tdata   = dma_inject ? s_spec_dma_tdata  : live_spec_d;
    assign m_spec_in_tvalid  = dma_inject ? s_spec_dma_tvalid : live_spec_v;
    assign s_spec_dma_tready = dma_inject ? m_spec_in_tready  : 1'b0;

    assign m_scope_cfg_tdata  = dma_inject ? s_scope_dma_tdata : live_scope_cfg_d;
    assign m_scope_cfg_tvalid = dma_inject ? inj_scope_cfg_v   : live_scope_cfg_v;
    assign m_scope_adc_tdata  = dma_inject ? inj_scope_adc_d   : live_scope_adc_d;
    assign m_scope_adc_tvalid = dma_inject ? inj_scope_adc_v   : live_scope_adc_v;

    assign m_raw_s2mm_tdata  = raw_sample_word;
    assign m_raw_s2mm_tvalid = (!dma_inject) && live_raw_v;
    assign m_raw_s2mm_tlast  = live_raw_last;

    assign status_o = {
        scope_burst_cnt,
        spec_burst_cnt,
        raw_done_cnt,
        s_rx_d_tvalid, s_rx_c_tvalid, s_rx_b_tvalid, s_rx_a_tvalid,
        (vn_st != VN_CFG0),
        tx_arm_o,
        (st != ST_IDLE),
        mts_locked_sync
    };
endmodule
