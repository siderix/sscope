// SPDX-License-Identifier: CERN-OHL-S-2.0
// Copyright (c) 2026 sScope Contributors

`timescale 1ns / 1ps
// ============================================================================
// tb_sscope_scope.sv — Vivado 2025.2 XSim Cycle-Exact L3 Verification for
// `sscope_scope_pl` (16-sample/beat Trigger + 512-col Envelope + 512x128 DPO).
//
// Verifies 0 bit mismatches + exact TLAST across all 17,944 output words
// under BOTH +BP=0 (wire speed) and +BP=1 (PRNG backpressure & input stalls).
// ============================================================================

module tb_sscope_scope;
    localparam integer MAX_CFGS = 64;
    localparam integer MAX_ADC  = 4096;
    localparam integer MAX_OUT  = 32768;

    reg          clk = 1'b0;
    reg          rst_n = 1'b0;
    always #2.0345 clk = ~clk; // 245.76 MHz exact RFSoC 4x2 PL clock

    reg  [63:0]  s_axis_cfg_tdata  = 64'd0;
    reg          s_axis_cfg_tvalid = 1'b0;
    wire         s_axis_cfg_tready;

    reg  [255:0] s_axis_adc_tdata  = 256'd0;
    reg          s_axis_adc_tvalid = 1'b0;
    wire         s_axis_adc_tready;

    wire [31:0]  m_axis_out_tdata;
    wire         m_axis_out_tvalid;
    reg          m_axis_out_tready = 1'b1;
    wire         m_axis_out_tlast;

    siderix_kernel dut (
        .clk               (clk),
        .rst_n             (rst_n),
        .s_axis_cfg_tdata  (s_axis_cfg_tdata),
        .s_axis_cfg_tvalid (s_axis_cfg_tvalid),
        .s_axis_cfg_tready (s_axis_cfg_tready),
        .s_axis_adc_tdata  (s_axis_adc_tdata),
        .s_axis_adc_tvalid (s_axis_adc_tvalid),
        .s_axis_adc_tready (s_axis_adc_tready),
        .m_axis_out_tdata  (m_axis_out_tdata),
        .m_axis_out_tvalid (m_axis_out_tvalid),
        .m_axis_out_tready (m_axis_out_tready),
        .m_axis_out_tlast  (m_axis_out_tlast)
    );

    integer bp_en = 0;
    reg [31:0] lfsr = 32'h51D3_5C01;
    always @(posedge clk) begin
        if (!rst_n) begin
            lfsr <= 32'h51D3_5C01;
            m_axis_out_tready <= 1'b1;
        end else begin
            lfsr <= {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
            if (bp_en != 0)
                m_axis_out_tready <= (lfsr[2:0] != 3'b000) && (lfsr[5:4] != 2'b00);
            else
                m_axis_out_tready <= 1'b1;
        end
    end

    reg [63:0]  cfg_mem  [0:MAX_CFGS-1];
    reg [255:0] adc_mem  [0:MAX_ADC-1];
    reg [35:0]  gold_mem [0:MAX_OUT-1];

    integer num_cfgs = 0;
    integer num_adc  = 0;
    integer num_out  = 0;
    integer rx_cnt   = 0;
    integer errors   = 0;
    longint unsigned cyc_cnt = 0;

    always @(posedge clk) begin
        if (!rst_n) begin
            cyc_cnt <= 0;
            rx_cnt  <= 0;
            errors  <= 0;
        end else begin
            cyc_cnt <= cyc_cnt + 1;
            if (m_axis_out_tvalid && m_axis_out_tready) begin
                if (rx_cnt < num_out) begin
                    if (m_axis_out_tdata !== gold_mem[rx_cnt][31:0]) begin
                        if (errors < 16)
                            $display("FAIL SCOPE idx=%0d got=%08x exp=%08x", rx_cnt, m_axis_out_tdata, gold_mem[rx_cnt][31:0]);
                        errors <= errors + 1;
                    end
                    if (m_axis_out_tlast !== gold_mem[rx_cnt][32]) begin
                        if (errors < 16)
                            $display("FAIL SCOPE_TLAST idx=%0d got=%b exp=%b", rx_cnt, m_axis_out_tlast, gold_mem[rx_cnt][32]);
                        errors <= errors + 1;
                    end
                end else begin
                    if (errors < 16) $display("FAIL EXTRA SCOPE rx_cnt=%0d", rx_cnt);
                    errors <= errors + 1;
                end
                rx_cnt <= rx_cnt + 1;
            end
        end
    end

    string vec_dir;
    integer fd, rc;
    reg [63:0]  tmp64;
    reg [255:0] tmp256;
    reg [35:0]  tmp36;
    longint unsigned start_cyc, end_cyc;

    initial begin
        if (!$value$plusargs("VEC_DIR=%s", vec_dir)) vec_dir = ".";
        void'($value$plusargs("BP=%d", bp_en));

        fd = $fopen({vec_dir, "/sscope_scope_pl_cfg.hex"}, "r");
        if (fd == 0) begin $display("FAIL open cfg"); $finish; end
        while (!$feof(fd)) begin
            rc = $fscanf(fd, "%h\n", tmp64);
            if (rc == 1) begin cfg_mem[num_cfgs] = tmp64; num_cfgs = num_cfgs + 1; end
        end
        $fclose(fd);

        fd = $fopen({vec_dir, "/sscope_scope_pl_adc.hex"}, "r");
        if (fd == 0) begin $display("FAIL open adc"); $finish; end
        while (!$feof(fd)) begin
            rc = $fscanf(fd, "%h\n", tmp256);
            if (rc == 1) begin adc_mem[num_adc] = tmp256; num_adc = num_adc + 1; end
        end
        $fclose(fd);

        fd = $fopen({vec_dir, "/sscope_scope_pl_golden.hex"}, "r");
        if (fd == 0) begin $display("FAIL open gold"); $finish; end
        while (!$feof(fd)) begin
            rc = $fscanf(fd, "%h\n", tmp36);
            if (rc == 1) begin gold_mem[num_out] = tmp36; num_out = num_out + 1; end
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
                    if (bp_en != 0 && lfsr[7:6] == 2'b00) begin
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
                    if (bp_en != 0 && lfsr[9:8] == 2'b00) begin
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
            while (rx_cnt < num_out && guard < 1000000) begin
                @(posedge clk);
                guard = guard + 1;
            end
        end
        repeat (8) @(posedge clk);
        end_cyc = cyc_cnt;

        if (rx_cnt != num_out) begin
            $display("FAIL TB_SSCOPE_SCOPE BP=%0d rx=%0d/%0d errors=%0d", bp_en, rx_cnt, num_out, errors);
        end else if (errors == 0) begin
            $display("PASS TB_SSCOPE_SCOPE BP=%0d words=%0d cycles=%0d errors=0", bp_en, rx_cnt, end_cyc - start_cyc);
        end else begin
            $display("FAIL TB_SSCOPE_SCOPE BP=%0d words=%0d errors=%0d", bp_en, rx_cnt, errors);
        end
        $finish;
    end
endmodule
