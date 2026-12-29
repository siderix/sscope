// SPDX-License-Identifier: CERN-OHL-S-2.0
// Copyright (c) 2026 sScope Contributors

`timescale 1ns / 1ps
// ============================================================================
// tb_sscope_spec.sv — Vivado 2025.2 XSim Cycle-Exact L3 Verification for
// `sscope_spec_pl` (16K-real-as-8K-complex Streaming SDF FFT + Q11.4 Log-Mag +
// 1536-col Live/Max/Min/Avg/Hold + 256x128 2D DPX Histogram).
//
// Stimulus includes real `rx2a1.npy` Frame 0 CH1 + synthetic 750 MHz burst Frame 1
// + 1-frame flush to drain the 13-stage SDF pipeline.
// Verifies 0 bit mismatches + exact TLAST under BOTH +BP=0 and +BP=1.
// ============================================================================

module tb_sscope_spec;
    localparam integer MAX_IN  = 32768;
    localparam integer MAX_OUT = 32768;

    reg         clk = 1'b0;
    reg         rst_n = 1'b0;
    always #2.0345 clk = ~clk; // 245.76 MHz exact RFSoC 4x2 PL clock

    reg  [63:0] s_axis_in_tdata  = 64'd0;
    reg         s_axis_in_tvalid = 1'b0;
    wire        s_axis_in_tready;

    wire [31:0] m_axis_out_tdata;
    wire        m_axis_out_tvalid;
    reg         m_axis_out_tready = 1'b1;
    wire        m_axis_out_tlast;

    siderix_kernel dut (
        .clk               (clk),
        .rst_n             (rst_n),
        .s_axis_in_tdata   (s_axis_in_tdata),
        .s_axis_in_tvalid  (s_axis_in_tvalid),
        .s_axis_in_tready  (s_axis_in_tready),
        .m_axis_out_tdata  (m_axis_out_tdata),
        .m_axis_out_tvalid (m_axis_out_tvalid),
        .m_axis_out_tready (m_axis_out_tready),
        .m_axis_out_tlast  (m_axis_out_tlast)
    );

    integer bp_en = 0;
    reg [31:0] lfsr = 32'h51D3_5E01;
    always @(posedge clk) begin
        if (!rst_n) begin
            lfsr <= 32'h51D3_5E01;
            m_axis_out_tready <= 1'b1;
        end else begin
            lfsr <= {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
            if (bp_en != 0)
                m_axis_out_tready <= (lfsr[2:0] != 3'b000) && (lfsr[5:4] != 2'b00);
            else
                m_axis_out_tready <= 1'b1;
        end
    end

    reg [63:0] in_mem   [0:MAX_IN-1];
    reg [35:0] gold_mem [0:MAX_OUT-1];

    integer num_in  = 0;
    integer num_out = 0;
    integer rx_cnt  = 0;
    integer errors  = 0;
    longint unsigned cyc_cnt = 0;
    longint unsigned first_out_cyc = 0;
    longint unsigned frame0_end_cyc = 0;
    longint unsigned frame1_end_cyc = 0;

    always @(posedge clk) begin
        if (!rst_n) begin
            cyc_cnt        <= 0;
            rx_cnt         <= 0;
            errors         <= 0;
            first_out_cyc  <= 0;
            frame0_end_cyc <= 0;
            frame1_end_cyc <= 0;
        end else begin
            cyc_cnt <= cyc_cnt + 1;
            if (m_axis_out_tvalid && m_axis_out_tready) begin
                if (rx_cnt == 0) first_out_cyc <= cyc_cnt;
                if (rx_cnt < num_out) begin
                    if (m_axis_out_tdata !== gold_mem[rx_cnt][31:0]) begin
                        if (errors < 16)
                            $display("FAIL SPEC idx=%0d got=%08x exp=%08x", rx_cnt, m_axis_out_tdata, gold_mem[rx_cnt][31:0]);
                        errors <= errors + 1;
                    end
                    if (m_axis_out_tlast !== gold_mem[rx_cnt][32]) begin
                        if (errors < 16)
                            $display("FAIL SPEC_TLAST idx=%0d got=%b exp=%b", rx_cnt, m_axis_out_tlast, gold_mem[rx_cnt][32]);
                        errors <= errors + 1;
                    end
                    if (m_axis_out_tlast) begin
                        if (frame0_end_cyc == 0) frame0_end_cyc <= cyc_cnt;
                        else frame1_end_cyc <= cyc_cnt;
                    end
                end else begin
                    if (errors < 16) $display("FAIL EXTRA SPEC rx_cnt=%0d", rx_cnt);
                    errors <= errors + 1;
                end
                rx_cnt <= rx_cnt + 1;
            end
        end
    end

    string vec_dir;
    integer fd, rc, i;
    reg [63:0] tmp64;
    reg [35:0] tmp36;
    longint unsigned start_cyc, in_done_cyc, end_cyc;

    initial begin
        if (!$value$plusargs("VEC_DIR=%s", vec_dir)) vec_dir = ".";
        void'($value$plusargs("BP=%d", bp_en));

        fd = $fopen({vec_dir, "/sscope_spec_pl_in.hex"}, "r");
        if (fd == 0) begin $display("FAIL open in"); $finish; end
        while (!$feof(fd)) begin
            rc = $fscanf(fd, "%h\n", tmp64);
            if (rc == 1) begin in_mem[num_in] = tmp64; num_in = num_in + 1; end
        end
        $fclose(fd);

        fd = $fopen({vec_dir, "/sscope_spec_pl_golden.hex"}, "r");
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
        for (i = 0; i < num_in; i = i + 1) begin
            if (bp_en != 0 && lfsr[7:6] == 2'b00) begin
                s_axis_in_tvalid <= 1'b0;
                @(posedge clk);
            end
            s_axis_in_tdata  <= in_mem[i];
            s_axis_in_tvalid <= 1'b1;
            @(posedge clk);
            while (!s_axis_in_tready) @(posedge clk);
        end
        s_axis_in_tvalid <= 1'b0;
        in_done_cyc = cyc_cnt;

        begin : wait_done
            integer guard;
            guard = 0;
            while (rx_cnt < num_out && guard < 2000000) begin
                @(posedge clk);
                guard = guard + 1;
            end
        end
        repeat (8) @(posedge clk);
        end_cyc = cyc_cnt;

        if (rx_cnt != num_out) begin
            $display("FAIL TB_SSCOPE_SPEC BP=%0d rx=%0d/%0d errors=%0d", bp_en, rx_cnt, num_out, errors);
        end else if (errors == 0) begin
            $display("PASS TB_SSCOPE_SPEC BP=%0d in_beats=%0d words=%0d in_cycles=%0d total_cycles=%0d errors=0",
                     bp_en, num_in, rx_cnt, in_done_cyc - start_cyc, end_cyc - start_cyc);
        end else begin
            $display("FAIL TB_SSCOPE_SPEC BP=%0d words=%0d errors=%0d", bp_en, rx_cnt, errors);
        end
        $finish;
    end
endmodule
