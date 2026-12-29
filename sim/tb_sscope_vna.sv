// SPDX-License-Identifier: CERN-OHL-S-2.0
// Copyright (c) 2026 sScope Contributors

`timescale 1ns / 1ps
// ============================================================================
// tb_sscope_vna.sv — Vivado 2025.2 XSim Cycle-Exact L3 Verification for
// `sscope_vna_pl` (2T2R Stepped-CW CORDIC Stimulus + 4-Ch Coherent I/Q).
//
// Verifies:
//   - 0 bit mismatches on `m_axis_dac_tdata` (all 1,584 beats)
//   - 0 bit mismatches on `m_axis_iq_tdata` + `m_axis_iq_tlast` (all 51 words)
//   - Explicit hardware TX safety assertion:
//       * Point 0 (locked/bad key): m_axis_dac_tdata === 32'h0000_0000 ALWAYS
//       * Point 1 (Port 0 = DAC_A): m_axis_dac_tdata[31:16] === 16'h0000 ALWAYS
//       * Point 2 (Port 1 = DAC_B): m_axis_dac_tdata[15:0]  === 16'h0000 ALWAYS
//   - Both +BP=0 (wire speed) and +BP=1 (PRNG backpressure & input stalls)
// ============================================================================

module tb_sscope_vna;
    localparam integer MAX_CFGS = 64;
    localparam integer MAX_ADC  = 8192;
    localparam integer MAX_IQ   = 512;
    localparam integer PT_BEATS = 528; // 16 warmup + 512 integration samples

    reg         clk = 1'b0;
    reg         rst_n = 1'b0;
    always #2.0345 clk = ~clk; // 245.76 MHz exact RFSoC 4x2 PL clock

    reg  [63:0] s_axis_cfg_tdata  = 64'd0;
    reg         s_axis_cfg_tvalid = 1'b0;
    wire        s_axis_cfg_tready;

    reg  [63:0] s_axis_adc_tdata  = 64'd0;
    reg         s_axis_adc_tvalid = 1'b0;
    wire        s_axis_adc_tready;

    wire [31:0] m_axis_dac_tdata;
    wire        m_axis_dac_tvalid;
    reg         m_axis_dac_tready = 1'b1;

    wire [31:0] m_axis_iq_tdata;
    wire        m_axis_iq_tvalid;
    reg         m_axis_iq_tready  = 1'b1;
    wire        m_axis_iq_tlast;

    siderix_kernel dut (
        .clk               (clk),
        .rst_n             (rst_n),
        .s_axis_cfg_tdata  (s_axis_cfg_tdata),
        .s_axis_cfg_tvalid (s_axis_cfg_tvalid),
        .s_axis_cfg_tready (s_axis_cfg_tready),
        .s_axis_adc_tdata  (s_axis_adc_tdata),
        .s_axis_adc_tvalid (s_axis_adc_tvalid),
        .s_axis_adc_tready (s_axis_adc_tready),
        .m_axis_dac_tdata  (m_axis_dac_tdata),
        .m_axis_dac_tvalid (m_axis_dac_tvalid),
        .m_axis_dac_tready (m_axis_dac_tready),
        .m_axis_iq_tdata   (m_axis_iq_tdata),
        .m_axis_iq_tvalid  (m_axis_iq_tvalid),
        .m_axis_iq_tready  (m_axis_iq_tready),
        .m_axis_iq_tlast   (m_axis_iq_tlast)
    );

    integer bp_en = 0;
    reg [31:0] lfsr = 32'h51D3_7A01;
    always @(posedge clk) begin
        if (!rst_n) begin
            lfsr <= 32'h51D3_7A01;
            m_axis_dac_tready <= 1'b1;
            m_axis_iq_tready  <= 1'b1;
        end else begin
            lfsr <= {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
            if (bp_en != 0) begin
                m_axis_dac_tready <= (lfsr[1:0] != 2'b00);
                m_axis_iq_tready  <= (lfsr[3:2] != 2'b00);
            end else begin
                m_axis_dac_tready <= 1'b1;
                m_axis_iq_tready  <= 1'b1;
            end
        end
    end

    reg [63:0] cfg_mem      [0:MAX_CFGS-1];
    reg [63:0] adc_mem      [0:MAX_ADC-1];
    reg [31:0] dac_gold_mem [0:MAX_ADC-1];
    reg [35:0] iq_gold_mem  [0:MAX_IQ-1]; // [32]=tlast, [31:0]=tdata

    integer num_cfgs = 0;
    integer num_adc  = 0;
    integer num_dac  = 0;
    integer num_iq   = 0;

    integer dac_rx    = 0;
    integer iq_rx     = 0;
    integer errors    = 0;
    integer tx_safe_ok = 1;
    longint unsigned cyc_cnt = 0;

    always @(posedge clk) begin
        if (!rst_n) begin
            cyc_cnt    <= 0;
            dac_rx     <= 0;
            iq_rx      <= 0;
            errors     <= 0;
            tx_safe_ok <= 1;
        end else begin
            cyc_cnt <= cyc_cnt + 1;
            if (m_axis_dac_tvalid && m_axis_dac_tready) begin
                if (dac_rx < num_dac) begin
                    if (m_axis_dac_tdata !== dac_gold_mem[dac_rx]) begin
                        if (errors < 16)
                            $display("FAIL DAC idx=%0d got=%08x exp=%08x", dac_rx, m_axis_dac_tdata, dac_gold_mem[dac_rx]);
                        errors <= errors + 1;
                    end
                    // Explicit hardware safety checks
                    if (dac_rx < PT_BEATS && m_axis_dac_tdata !== 32'h0000_0000) begin
                        $display("FAIL TX_SAFETY locked point0 idx=%0d got=%08x", dac_rx, m_axis_dac_tdata);
                        tx_safe_ok <= 0;
                        errors <= errors + 1;
                    end
                    if (dac_rx >= PT_BEATS && dac_rx < 2*PT_BEATS && m_axis_dac_tdata[31:16] !== 16'h0000) begin
                        $display("FAIL TX_SAFETY port0 DAC_B nonzero idx=%0d got=%08x", dac_rx, m_axis_dac_tdata);
                        tx_safe_ok <= 0;
                        errors <= errors + 1;
                    end
                    if (dac_rx >= 2*PT_BEATS && m_axis_dac_tdata[15:0] !== 16'h0000) begin
                        $display("FAIL TX_SAFETY port1 DAC_A nonzero idx=%0d got=%08x", dac_rx, m_axis_dac_tdata);
                        tx_safe_ok <= 0;
                        errors <= errors + 1;
                    end
                end else begin
                    if (errors < 16) $display("FAIL EXTRA DAC dac_rx=%0d", dac_rx);
                    errors <= errors + 1;
                end
                dac_rx <= dac_rx + 1;
            end
            if (m_axis_iq_tvalid && m_axis_iq_tready) begin
                if (iq_rx < num_iq) begin
                    if (m_axis_iq_tdata !== iq_gold_mem[iq_rx][31:0]) begin
                        if (errors < 16)
                            $display("FAIL IQ idx=%0d got=%08x exp=%08x", iq_rx, m_axis_iq_tdata, iq_gold_mem[iq_rx][31:0]);
                        errors <= errors + 1;
                    end
                    if (m_axis_iq_tlast !== iq_gold_mem[iq_rx][32]) begin
                        if (errors < 16)
                            $display("FAIL IQ_TLAST idx=%0d got=%b exp=%b", iq_rx, m_axis_iq_tlast, iq_gold_mem[iq_rx][32]);
                        errors <= errors + 1;
                    end
                end else begin
                    if (errors < 16) $display("FAIL EXTRA IQ iq_rx=%0d", iq_rx);
                    errors <= errors + 1;
                end
                iq_rx <= iq_rx + 1;
            end
        end
    end

    string vec_dir;
    integer fd, rc;
    reg [63:0] tmp64;
    reg [31:0] tmp32;
    reg [35:0] tmp36;
    longint unsigned start_cyc, end_cyc;

    initial begin
        if (!$value$plusargs("VEC_DIR=%s", vec_dir)) vec_dir = ".";
        void'($value$plusargs("BP=%d", bp_en));

        fd = $fopen({vec_dir, "/sscope_vna_pl_cfg.hex"}, "r");
        if (fd == 0) begin $display("FAIL open cfg"); $finish; end
        while (!$feof(fd)) begin
            rc = $fscanf(fd, "%h\n", tmp64);
            if (rc == 1) begin cfg_mem[num_cfgs] = tmp64; num_cfgs = num_cfgs + 1; end
        end
        $fclose(fd);

        fd = $fopen({vec_dir, "/sscope_vna_pl_adc.hex"}, "r");
        if (fd == 0) begin $display("FAIL open adc"); $finish; end
        while (!$feof(fd)) begin
            rc = $fscanf(fd, "%h\n", tmp64);
            if (rc == 1) begin adc_mem[num_adc] = tmp64; num_adc = num_adc + 1; end
        end
        $fclose(fd);

        fd = $fopen({vec_dir, "/sscope_vna_pl_dac_golden.hex"}, "r");
        if (fd == 0) begin $display("FAIL open dac_gold"); $finish; end
        while (!$feof(fd)) begin
            rc = $fscanf(fd, "%h\n", tmp32);
            if (rc == 1) begin dac_gold_mem[num_dac] = tmp32; num_dac = num_dac + 1; end
        end
        $fclose(fd);

        fd = $fopen({vec_dir, "/sscope_vna_pl_iq_golden.hex"}, "r");
        if (fd == 0) begin $display("FAIL open iq_gold"); $finish; end
        while (!$feof(fd)) begin
            rc = $fscanf(fd, "%h\n", tmp36);
            if (rc == 1) begin iq_gold_mem[num_iq] = tmp36; num_iq = num_iq + 1; end
        end
        $fclose(fd);

        rst_n = 1'b0;
        repeat (8) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        start_cyc = cyc_cnt;
        fork
            begin : drive_cfg
                integer i;
                for (i = 0; i < num_cfgs; i = i + 1) begin
                    if (bp_en != 0 && lfsr[5:4] == 2'b00) begin
                        s_axis_cfg_tvalid <= 1'b0;
                        @(posedge clk);
                    end
                    s_axis_cfg_tdata  <= cfg_mem[i];
                    s_axis_cfg_tvalid <= 1'b1;
                    @(posedge clk);
                    while (!s_axis_cfg_tready) @(posedge clk);
                end
                s_axis_cfg_tvalid <= 1'b0;
            end
            begin : drive_adc
                integer j;
                for (j = 0; j < num_adc; j = j + 1) begin
                    if (bp_en != 0 && lfsr[7:6] == 2'b00) begin
                        s_axis_adc_tvalid <= 1'b0;
                        @(posedge clk);
                    end
                    s_axis_adc_tdata  <= adc_mem[j];
                    s_axis_adc_tvalid <= 1'b1;
                    @(posedge clk);
                    while (!s_axis_adc_tready) @(posedge clk);
                end
                s_axis_adc_tvalid <= 1'b0;
            end
        join

        begin : wait_done
            integer guard;
            guard = 0;
            while ((dac_rx < num_dac || iq_rx < num_iq) && guard < 500000) begin
                @(posedge clk);
                guard = guard + 1;
            end
        end
        repeat (8) @(posedge clk);
        end_cyc = cyc_cnt;

        if (dac_rx != num_dac || iq_rx != num_iq) begin
            $display("FAIL TB_SSCOPE_VNA BP=%0d dac=%0d/%0d iq=%0d/%0d errors=%0d",
                     bp_en, dac_rx, num_dac, iq_rx, num_iq, errors);
        end else if (errors == 0 && tx_safe_ok == 1) begin
            $display("PASS TB_SSCOPE_VNA BP=%0d dac=%0d iq=%0d cycles=%0d tx_safe=1 errors=0",
                     bp_en, dac_rx, iq_rx, end_cyc - start_cyc);
        end else begin
            $display("FAIL TB_SSCOPE_VNA BP=%0d dac=%0d iq=%0d tx_safe=%0d errors=%0d",
                     bp_en, dac_rx, iq_rx, tx_safe_ok, errors);
        end
        $finish;
    end
endmodule
