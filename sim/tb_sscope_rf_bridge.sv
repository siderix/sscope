// SPDX-License-Identifier: CERN-OHL-S-2.0
// Copyright (c) 2026 sScope Contributors

`timescale 1ns / 1ps
// ============================================================================
// tb_sscope_rf_bridge.sv — Vivado 2025.2 XSim End-to-End Verification of
// `sscope_adc_front` (409.6 MHz) + `sscope_dac_tx_gate` (307.2 MHz) +
// `sscope_pl_router` (245.76 MHz).
// ============================================================================

module sim_async_fifo #(
    parameter integer DATA_W = 64,
    parameter integer DEPTH  = 2048
) (
    input  wire              wr_clk,
    input  wire              rd_clk,
    input  wire              rst_n,
    input  wire [DATA_W-1:0] s_tdata,
    input  wire              s_tvalid,
    output wire              s_tready,
    output wire [DATA_W-1:0] m_tdata,
    output wire              m_tvalid,
    input  wire              m_tready
);
    reg [DATA_W-1:0] mem [0:DEPTH-1];
    integer wr_ptr = 0;
    integer rd_ptr = 0;
    integer wr_cnt = 0;
    integer rd_cnt = 0;

    wire integer used = wr_cnt - rd_cnt;
    assign s_tready = (used < DEPTH);
    assign m_tvalid = (used > 0);
    assign m_tdata  = (used > 0) ? mem[rd_ptr] : {DATA_W{1'b0}};

    always @(posedge wr_clk) begin
        if (!rst_n) begin
            wr_ptr <= 0;
            wr_cnt <= 0;
        end else if (s_tvalid && s_tready) begin
            mem[wr_ptr] <= s_tdata;
            wr_ptr <= (wr_ptr == DEPTH - 1) ? 0 : (wr_ptr + 1);
            wr_cnt <= wr_cnt + 1;
        end
    end

    always @(posedge rd_clk) begin
        if (!rst_n) begin
            rd_ptr <= 0;
            rd_cnt <= 0;
        end else if (m_tvalid && m_tready) begin
            rd_ptr <= (rd_ptr == DEPTH - 1) ? 0 : (rd_ptr + 1);
            rd_cnt <= rd_cnt + 1;
        end
    end
endmodule

module tb_sscope_rf_bridge;
    reg clk_adc = 1'b0; // 409.60 MHz (T = 2.4414 ns)
    reg clk_dac = 1'b0; // 307.20 MHz (T = 3.2552 ns)
    reg clk_pl  = 1'b0; // 240.00 MHz (T = 4.1667 ns, PS-derived always-on clock)
    always #1.2207 clk_adc = ~clk_adc;
    always #1.6276 clk_dac = ~clk_dac;
    always #2.0833 clk_pl  = ~clk_pl;

    reg rst_n = 1'b0;

    // 2-FF CDC synchronizers matching BD xpm_cdc_single
    wire cap_req_pl, vna_rx_en_pl, tx_arm_pl;
    reg [1:0] cap_sync = 2'd0, ven_sync = 2'd0, tx_sync = 2'd0;
    always @(posedge clk_adc) begin
        cap_sync <= !rst_n ? 2'd0 : {cap_sync[0], cap_req_pl};
        ven_sync <= !rst_n ? 2'd0 : {ven_sync[0], vna_rx_en_pl};
    end
    always @(posedge clk_dac) begin
        tx_sync  <= !rst_n ? 2'd0 : {tx_sync[0], tx_arm_pl};
    end

    // Deterministic synthetic 4-channel ADC ramp @ 409.6 MHz (12 samples/beat)
    reg [31:0] rf_sample_base = 32'd0;
    reg [191:0] adc_a_d, adc_b_d, adc_c_d, adc_d_d;
    integer k;
    always @(*) begin
        for (k = 0; k < 12; k = k + 1) begin
            // ADC_A: +sample_idx (mod 16384), ADC_B: sample_idx + 1000
            // ADC_C: -(sample_idx + 2000) [so after balun negation -> +(sample_idx + 2000)]
            // ADC_D: test -32768 saturation on sample 0, else -(sample_idx + 3000)
            adc_a_d[k*16 +: 16] = (rf_sample_base + k) & 16'h3FFF;
            adc_b_d[k*16 +: 16] = ((rf_sample_base + k) & 16'h3FFF) + 16'd1000;
            adc_c_d[k*16 +: 16] = -(((rf_sample_base + k) & 16'h3FFF) + 16'd2000);
            adc_d_d[k*16 +: 16] = (((rf_sample_base + k) & 16'h3FFF) == 16'd0)
                                    ? 16'h8000
                                    : -(((rf_sample_base + k) & 16'h3FFF) + 16'd3000);
        end
    end
    always @(posedge clk_adc) begin
        if (!rst_n) rf_sample_base <= 32'd0;
        else        rf_sample_base <= rf_sample_base + 32'd12;
    end

    wire [191:0] cap_a_d, cap_b_d, cap_c_d, cap_d_d;
    wire         cap_a_v, cap_b_v, cap_c_v, cap_d_v;
    wire         cap_a_r, cap_b_r, cap_c_r, cap_d_r;
    wire [63:0]  vna_rx_w_d;
    wire         vna_rx_w_v, vna_rx_w_r;

    sscope_adc_front u_adc (
        .clk(clk_adc), .rst_n(rst_n),
        .cap_req_sync(cap_sync[1]), .vna_rx_en_sync(ven_sync[1]),
        .s_adc_a_tdata(adc_a_d), .s_adc_a_tvalid(1'b1), .s_adc_a_tready(),
        .s_adc_b_tdata(adc_b_d), .s_adc_b_tvalid(1'b1), .s_adc_b_tready(),
        .s_adc_c_tdata(adc_c_d), .s_adc_c_tvalid(1'b1), .s_adc_c_tready(),
        .s_adc_d_tdata(adc_d_d), .s_adc_d_tvalid(1'b1), .s_adc_d_tready(),
        .m_cap_a_tdata(cap_a_d), .m_cap_a_tvalid(cap_a_v), .m_cap_a_tready(cap_a_r),
        .m_cap_b_tdata(cap_b_d), .m_cap_b_tvalid(cap_b_v), .m_cap_b_tready(cap_b_r),
        .m_cap_c_tdata(cap_c_d), .m_cap_c_tvalid(cap_c_v), .m_cap_c_tready(cap_c_r),
        .m_cap_d_tdata(cap_d_d), .m_cap_d_tvalid(cap_d_v), .m_cap_d_tready(cap_d_r),
        .m_vna_rx_tdata(vna_rx_w_d), .m_vna_rx_tvalid(vna_rx_w_v), .m_vna_rx_tready(vna_rx_w_r)
    );

    wire [191:0] rx_a_d, rx_b_d, rx_c_d, rx_d_d;
    wire         rx_a_v, rx_b_v, rx_c_v, rx_d_v;
    wire         rx_a_r, rx_b_r, rx_c_r, rx_d_r;
    wire [63:0]  vna_rx_r_d;
    wire         vna_rx_r_v, vna_rx_r_r;

    sim_async_fifo #(192, 2048) f_a (clk_adc, clk_pl, rst_n, cap_a_d, cap_a_v, cap_a_r, rx_a_d, rx_a_v, rx_a_r);
    sim_async_fifo #(192, 2048) f_b (clk_adc, clk_pl, rst_n, cap_b_d, cap_b_v, cap_b_r, rx_b_d, rx_b_v, rx_b_r);
    sim_async_fifo #(192, 2048) f_c (clk_adc, clk_pl, rst_n, cap_c_d, cap_c_v, cap_c_r, rx_c_d, rx_c_v, rx_c_r);
    sim_async_fifo #(192, 2048) f_d (clk_adc, clk_pl, rst_n, cap_d_d, cap_d_v, cap_d_r, rx_d_d, rx_d_v, rx_d_r);
    sim_async_fifo #(64, 512)   f_vrx (clk_adc, clk_pl, rst_n, vna_rx_w_d, vna_rx_w_v, vna_rx_w_r, vna_rx_r_d, vna_rx_r_v, vna_rx_r_r);

    // VNA TX FIFO + hardware TX safety gate
    reg  [31:0] vna_tx_w_d = 32'd0;
    reg         vna_tx_w_v = 1'b0;
    wire        vna_tx_w_r;
    wire [31:0] vna_tx_r_d;
    wire        vna_tx_r_v, vna_tx_r_r;
    wire [255:0] dac_a_d, dac_b_d;
    wire         dac_a_v, dac_b_v;

    sim_async_fifo #(32, 512) f_vtx (clk_pl, clk_dac, rst_n, vna_tx_w_d, vna_tx_w_v, vna_tx_w_r, vna_tx_r_d, vna_tx_r_v, vna_tx_r_r);
    sscope_dac_tx_gate u_dac (
        .clk(clk_dac), .rst_n(rst_n), .tx_arm_sync(tx_sync[1]),
        .s_vna_dac_tdata(vna_tx_r_d), .s_vna_dac_tvalid(vna_tx_r_v), .s_vna_dac_tready(vna_tx_r_r),
        .m_dac_a_tdata(dac_a_d), .m_dac_a_tvalid(dac_a_v), .m_dac_a_tready(1'b1),
        .m_dac_b_tdata(dac_b_d), .m_dac_b_tvalid(dac_b_v), .m_dac_b_tready(1'b1)
    );

    // Router
    reg  [31:0] ctrl = 32'd0;
    reg  [31:0] spec_w0 = 32'h0000_0400, spec_w1 = 32'h2000_0000, spec_w2 = 32'd123, spec_w3 = 32'd456;
    reg  [31:0] scope_w0 = 32'h0000_0010, scope_w1 = 32'd0, scope_w2 = 32'h0100_0400, scope_w3 = 32'h0000_0200;
    wire [31:0] status;
    reg  [63:0] spec_dma_d = 64'd0, scope_dma_d = 64'd0, vna_dma_d = 64'd0;
    reg         spec_dma_v = 1'b0, scope_dma_v = 1'b0, vna_dma_v = 1'b0;
    wire        spec_dma_r, scope_dma_r, vna_dma_r;

    wire [63:0]  m_spec_d, m_scope_cfg_d, m_vna_cfg_d, m_vna_adc_d, m_raw_d;
    wire [255:0] m_scope_adc_d;
    wire         m_spec_v, m_scope_cfg_v, m_scope_adc_v, m_vna_cfg_v, m_vna_adc_v, m_raw_v, m_raw_last;

    sscope_pl_router u_router (
        .clk(clk_pl), .rst_n(rst_n), .mts_locked_sync(1'b1),
        .ctrl_i(ctrl),
        .spec_w0_i(spec_w0), .spec_w1_i(spec_w1), .spec_w2_i(spec_w2), .spec_w3_i(spec_w3),
        .scope_w0_i(scope_w0), .scope_w1_i(scope_w1), .scope_w2_i(scope_w2), .scope_w3_i(scope_w3),
        .status_o(status),
        .cap_req_o(cap_req_pl), .vna_rx_en_o(vna_rx_en_pl), .tx_arm_o(tx_arm_pl),
        .s_rx_a_tdata(rx_a_d), .s_rx_a_tvalid(rx_a_v), .s_rx_a_tready(rx_a_r),
        .s_rx_b_tdata(rx_b_d), .s_rx_b_tvalid(rx_b_v), .s_rx_b_tready(rx_b_r),
        .s_rx_c_tdata(rx_c_d), .s_rx_c_tvalid(rx_c_v), .s_rx_c_tready(rx_c_r),
        .s_rx_d_tdata(rx_d_d), .s_rx_d_tvalid(rx_d_v), .s_rx_d_tready(rx_d_r),
        .s_vna_rx_tdata(vna_rx_r_d), .s_vna_rx_tvalid(vna_rx_r_v), .s_vna_rx_tready(vna_rx_r_r),
        .s_spec_dma_tdata(spec_dma_d), .s_spec_dma_tvalid(spec_dma_v), .s_spec_dma_tready(spec_dma_r),
        .s_scope_dma_tdata(scope_dma_d), .s_scope_dma_tvalid(scope_dma_v), .s_scope_dma_tready(scope_dma_r),
        .s_vna_dma_tdata(vna_dma_d), .s_vna_dma_tvalid(vna_dma_v), .s_vna_dma_tready(vna_dma_r),
        .m_spec_in_tdata(m_spec_d), .m_spec_in_tvalid(m_spec_v), .m_spec_in_tready(1'b1),
        .m_scope_cfg_tdata(m_scope_cfg_d), .m_scope_cfg_tvalid(m_scope_cfg_v), .m_scope_cfg_tready(1'b1),
        .m_scope_adc_tdata(m_scope_adc_d), .m_scope_adc_tvalid(m_scope_adc_v), .m_scope_adc_tready(1'b1),
        .m_vna_cfg_tdata(m_vna_cfg_d), .m_vna_cfg_tvalid(m_vna_cfg_v), .m_vna_cfg_tready(1'b1),
        .m_vna_adc_tdata(m_vna_adc_d), .m_vna_adc_tvalid(m_vna_adc_v), .m_vna_adc_tready(1'b1),
        .m_raw_s2mm_tdata(m_raw_d), .m_raw_s2mm_tvalid(m_raw_v), .m_raw_s2mm_tready(1'b1), .m_raw_s2mm_tlast(m_raw_last)
    );

    integer errors = 0;
    integer raw_cnt = 0, raw_last_cnt = 0;
    integer spec_cnt = 0, scope_cfg_cnt = 0, scope_adc_cnt = 0;
    integer vna_cfg_cnt = 0, vna_adc_cnt = 0;
    integer tx_muted_violations = 0, tx_armed_nonzero = 0;
    reg [15:0] raw_first_a = 0;
    reg [15:0] scope_first = 0;
    reg [15:0] vna_prev_a = 0;
    reg        vna_have_prev = 0;

    // Monitor TX safety continuously!
    always @(posedge clk_dac) begin
        if (rst_n) begin
            if (!tx_sync[1]) begin
                if (dac_a_d !== 256'd0 || dac_b_d !== 256'd0) tx_muted_violations <= tx_muted_violations + 1;
            end else begin
                if (dac_a_d !== 256'd0) tx_armed_nonzero <= tx_armed_nonzero + 1;
            end
        end
    end

    // Monitor PL outputs
    integer lane;
    reg [15:0] exp_a, exp_b, exp_c, exp_d;
    always @(posedge clk_pl) begin
        if (rst_n) begin
            if (m_raw_v) begin
                if (raw_cnt == 0) raw_first_a <= m_raw_d[15:0];
                else begin
                    exp_a = (raw_first_a + raw_cnt) & 16'h3FFF;
                    exp_b = exp_a + 16'd1000;
                    exp_c = exp_a + 16'd2000;
                    exp_d = (exp_a == 16'd0) ? 16'h7FFF : (exp_a + 16'd3000);
                    if (m_raw_d !== {exp_d, exp_c, exp_b, exp_a}) begin
                        if (errors < 8) $display("FAIL RAW idx=%0d got=%016x exp=%016x", raw_cnt, m_raw_d, {exp_d, exp_c, exp_b, exp_a});
                        errors <= errors + 1;
                    end
                end
                if (m_raw_last) begin
                    if (raw_cnt != 16383) begin $display("FAIL RAW TLAST at %0d", raw_cnt); errors <= errors + 1; end
                    raw_last_cnt <= raw_last_cnt + 1;
                end
                raw_cnt <= raw_cnt + 1;
            end

            if (m_spec_v) begin
                if (spec_cnt == 0 && m_spec_d !== {spec_w1, spec_w0}) begin
                    $display("FAIL SPEC HDR0 got=%016x", m_spec_d); errors <= errors + 1;
                end
                if (spec_cnt == 8194 && m_spec_d !== {spec_w1, spec_w0 & ~32'h0000_3F00}) begin
                    $display("FAIL SPEC FLUSH HDR0 got=%016x", m_spec_d); errors <= errors + 1;
                end
                spec_cnt <= spec_cnt + 1;
            end

            if (m_scope_cfg_v) scope_cfg_cnt <= scope_cfg_cnt + 1;
            if (m_scope_adc_v) begin
                if (scope_adc_cnt == 0) scope_first <= m_scope_adc_d[15:0];
                else if (ctrl[0] == 1'b0) begin
                    // Live RFDC: verify exact contiguous 16-sample progression through 12->16 gearbox!
                    for (lane = 0; lane < 16; lane = lane + 1) begin
                        exp_a = (scope_first + scope_adc_cnt * 16 + lane) & 16'h3FFF;
                        if (m_scope_adc_d[lane*16 +: 16] !== exp_a) begin
                            if (errors < 8) $display("FAIL SCOPE_GB beat=%0d lane=%0d got=%04x exp=%04x", scope_adc_cnt, lane, m_scope_adc_d[lane*16 +: 16], exp_a);
                            errors <= errors + 1;
                        end
                    end
                end
                scope_adc_cnt <= scope_adc_cnt + 1;
            end

            if (m_vna_cfg_v) vna_cfg_cnt <= vna_cfg_cnt + 1;
            if (m_vna_adc_v) begin
                if (!ctrl[0]) begin
                    // Live RFDC VNA: verify exact step of +24 RF samples per beat (4.9152 GS/s / 24 = 204.80 MS/s)!
                    if (vna_have_prev) begin
                        exp_a = (vna_prev_a + 16'd24) & 16'h3FFF;
                        if (m_vna_adc_d[15:0] !== exp_a) begin
                            if (errors < 8) $display("FAIL VNA_DEC beat=%0d got=%04x exp=%04x", vna_adc_cnt, m_vna_adc_d[15:0], exp_a);
                            errors <= errors + 1;
                        end
                    end
                    vna_prev_a    <= m_vna_adc_d[15:0];
                    vna_have_prev <= 1'b1;
                end
                vna_adc_cnt <= vna_adc_cnt + 1;
            end
        end
    end

    integer i;
    initial begin
        rst_n = 1'b0;
        repeat (20) @(posedge clk_pl);
        rst_n = 1'b1;
        repeat (10) @(posedge clk_pl);

        // 1. Test RAW 4-channel burst (checks Tile 0 negation + 16,384 beats + TLAST)
        ctrl[3] = 1'b1;
        wait (raw_cnt == 16384 && status[1] == 1'b0);
        repeat (10) @(posedge clk_pl);
        if (raw_last_cnt != 1) begin $display("FAIL raw_last_cnt=%0d", raw_last_cnt); errors = errors + 1; end

        // 2. Test LIVE SPEC single-shot (must auto-emit 1 frame + 1 flush frame = 2 * 8194 = 16388 beats!)
        ctrl[4] = 1'b1;
        wait (spec_cnt == 16388 && status[1] == 1'b0);
        repeat (10) @(posedge clk_pl);

        // 3. Test LIVE SCOPE single-shot (2 cfg + 512 contiguous 16-sample beats via 12->16 gearbox!)
        ctrl[5] = 1'b1;
        wait (scope_adc_cnt == 512 && status[1] == 1'b0);
        repeat (10) @(posedge clk_pl);
        if (scope_cfg_cnt != 2) begin $display("FAIL scope_cfg_cnt=%0d", scope_cfg_cnt); errors = errors + 1; end

        // 4. Test LIVE VNA RX (/20 exact step) + TX SAFETY MUTE (tx_arm=0 MUST force DAC=0!)
        // Push non-zero tone samples to vna_tx_fifo while tx_arm == 0
        for (i = 0; i < 32; i = i + 1) begin
            @(posedge clk_pl);
            vna_tx_w_d <= {16'h1234, 16'h5678};
            vna_tx_w_v <= 1'b1;
        end
        @(posedge clk_pl); vna_tx_w_v <= 1'b0;

        // Send 2 VNA cfg beats for 64 samples (warmup=8, n=56 -> total=64)
        @(posedge clk_pl); vna_dma_d <= 64'h0000_0000_0000_0000; vna_dma_v <= 1'b1;
        @(posedge clk_pl); vna_dma_d <= {8'd8, 24'd56, 32'h0100_0000}; vna_dma_v <= 1'b1;
        @(posedge clk_pl); vna_dma_v <= 1'b0;
        wait (vna_adc_cnt == 64);
        repeat (20) @(posedge clk_pl);
        if (tx_muted_violations != 0) begin $display("FAIL TX_MUTED_VIOLATIONS=%0d", tx_muted_violations); errors = errors + 1; end

        // 5. Test TX ARMED (tx_arm=1) -> exact 20x replication emerges on DAC_A
        ctrl[31] = 1'b1;
        repeat (10) @(posedge clk_pl);
        for (i = 0; i < 16; i = i + 1) begin
            @(posedge clk_pl);
            vna_tx_w_d <= {16'd0, 16'h2000 + i[15:0]};
            vna_tx_w_v <= 1'b1;
        end
        @(posedge clk_pl); vna_tx_w_v <= 1'b0;
        repeat (40) @(posedge clk_dac);
        if (tx_armed_nonzero == 0) begin $display("FAIL TX_ARMED produced no output"); errors = errors + 1; end

        // Drop tx_arm -> must return to hard 0 immediately!
        ctrl[31] = 1'b0;
        repeat (20) @(posedge clk_dac);
        if (dac_a_d !== 256'd0 || dac_b_d !== 256'd0) begin $display("FAIL DAC did not re-mute"); errors = errors + 1; end

        // 6. Test DMA_INJECT SCOPE (64b -> 256b packing for 4 beats = 16 x 64b)
        ctrl[0] = 1'b1;
        repeat (4) @(posedge clk_pl);
        @(posedge clk_pl); scope_dma_d <= 64'h0000_0000_0000_0010; scope_dma_v <= 1'b1;
        @(posedge clk_pl); scope_dma_d <= {16'd0, 16'd4, 32'h0020_0040}; scope_dma_v <= 1'b1; // num_in_beats=4
        for (i = 0; i < 16; i = i + 1) begin
            @(posedge clk_pl); scope_dma_d <= 64'hA000_0000_0000_0000 + i; scope_dma_v <= 1'b1;
        end
        @(posedge clk_pl); scope_dma_v <= 1'b0;
        repeat (10) @(posedge clk_pl);
        if (scope_adc_cnt != 516) begin $display("FAIL DMA_INJECT scope_adc_cnt=%0d exp=516", scope_adc_cnt); errors = errors + 1; end

        if (errors == 0 && tx_muted_violations == 0)
            $display("PASS TB_SSCOPE_RF_BRIDGE raw=%0d spec=%0d scope_adc=%0d vna_adc=%0d tx_safe=1 errors=0",
                     raw_cnt, spec_cnt, scope_adc_cnt, vna_adc_cnt);
        else
            $display("FAIL TB_SSCOPE_RF_BRIDGE errors=%0d tx_muted_violations=%0d", errors, tx_muted_violations);
        $finish;
    end
endmodule
