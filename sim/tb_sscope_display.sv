// SPDX-License-Identifier: CERN-OHL-S-2.0
// Copyright (c) 2026 sScope Contributors

`timescale 1ns / 1ps
// ============================================================================
// tb_sscope_display.sv — Vivado 2025.2 XSim Cycle-Exact L3 Verification for
// `sscope_display_pl` (1920x1080 RGB565 2-px/cycle Benchtop Display Renderer).
//
// Models Xilinx `axi_datamover:5.1` S2MM (104-bit 64-bit-address CMD, 64-bit
// data+TLAST, 8-bit STS) across full 1920x1080 frames (Spectrum+Waterfall+DPX,
// Scope+Envelope+DPO, 2-Port VNA, plus invalid-address safety rejection).
// Verifies 0 mismatches across every 104-bit DataMover command, every strip
// beat count & TLAST, every 96-bit (FNV64 + IEEE CRC32) pixel digest, and
// every atomic completion word under BOTH +BP=0 and +BP=1.
// Optional +DUMP_DIR=<path> writes raw XSim-rendered RGB565 1920x1080 frames!
// ============================================================================

module tb_sscope_display;
    localparam integer MAX_CMD_WORDS = 131072;
    localparam integer MAX_STRIPS    = 512;
    localparam integer MAX_DONE      = 16;
    localparam integer STRIPS_PER_FRAME = 68;

    reg         clk = 1'b0;
    reg         rst_n = 1'b0;
    always #2.083 clk = ~clk; // 240.0 MHz exact RFSoC 4x2 PL clock

    reg  [31:0]  s_axis_cmd_tdata  = 32'd0;
    reg          s_axis_cmd_tvalid = 1'b0;
    wire         s_axis_cmd_tready;

    reg  [7:0]   s_s2mm_sts_tdata  = 8'h80;
    reg          s_s2mm_sts_tvalid = 1'b0;
    wire         s_s2mm_sts_tready;

    wire [127:0] m_s2mm_cmd_tdata;
    wire         m_s2mm_cmd_tvalid;
    reg          m_s2mm_cmd_tready = 1'b1;

    wire [63:0]  m_s2mm_data_tdata;
    wire         m_s2mm_data_tvalid;
    reg          m_s2mm_data_tready = 1'b1;
    wire         m_s2mm_data_tlast;

    wire [31:0]  m_axis_done_tdata;
    wire         m_axis_done_tvalid;
    reg          m_axis_done_tready = 1'b1;
    wire         m_axis_done_tlast;

    siderix_kernel dut (
        .clk                 (clk),
        .rst_n               (rst_n),
        .s_axis_cmd_tdata    (s_axis_cmd_tdata),
        .s_axis_cmd_tvalid   (s_axis_cmd_tvalid),
        .s_axis_cmd_tready   (s_axis_cmd_tready),
        .s_s2mm_sts_tdata    (s_s2mm_sts_tdata),
        .s_s2mm_sts_tvalid   (s_s2mm_sts_tvalid),
        .s_s2mm_sts_tready   (s_s2mm_sts_tready),
        .m_s2mm_cmd_tdata    (m_s2mm_cmd_tdata),
        .m_s2mm_cmd_tvalid   (m_s2mm_cmd_tvalid),
        .m_s2mm_cmd_tready   (m_s2mm_cmd_tready),
        .m_s2mm_data_tdata   (m_s2mm_data_tdata),
        .m_s2mm_data_tvalid  (m_s2mm_data_tvalid),
        .m_s2mm_data_tready  (m_s2mm_data_tready),
        .m_s2mm_data_tlast   (m_s2mm_data_tlast),
        .m_axis_done_tdata   (m_axis_done_tdata),
        .m_axis_done_tvalid  (m_axis_done_tvalid),
        .m_axis_done_tready  (m_axis_done_tready),
        .m_axis_done_tlast   (m_axis_done_tlast)
    );

    // Pure combinational IEEE-802.3 CRC32 byte update (exact match with gen_display_vectors.rs)
    function automatic [31:0] crc32_byte(input [31:0] c_in, input [7:0] b);
        reg [31:0] c;
        integer k;
        begin
            c = c_in ^ {24'd0, b};
            for (k = 0; k < 8; k = k + 1) begin
                if (c[0]) c = (c >> 1) ^ 32'hEDB8_8320;
                else      c = (c >> 1);
            end
            crc32_byte = c;
        end
    endfunction

    function automatic [31:0] crc32_u64(input [31:0] c_in, input [63:0] w);
        reg [31:0] c;
        begin
            c = crc32_byte(c_in, w[7:0]);
            c = crc32_byte(c,    w[15:8]);
            c = crc32_byte(c,    w[23:16]);
            c = crc32_byte(c,    w[31:24]);
            c = crc32_byte(c,    w[39:32]);
            c = crc32_byte(c,    w[47:40]);
            c = crc32_byte(c,    w[55:48]);
            c = crc32_byte(c,    w[63:56]);
            crc32_u64 = c;
        end
    endfunction

    integer bp_en = 0;
    reg [31:0] lfsr = 32'h51D3_D159;
    always @(posedge clk) begin
        if (!rst_n) begin
            lfsr <= 32'h51D3_D159;
            m_s2mm_cmd_tready  <= 1'b1;
            m_s2mm_data_tready <= 1'b1;
            m_axis_done_tready <= 1'b1;
        end else begin
            lfsr <= {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
            if (bp_en != 0) begin
                m_s2mm_cmd_tready  <= (lfsr[1:0] != 2'b00);
                m_s2mm_data_tready <= (lfsr[3:2] != 2'b00) && (lfsr[6:4] != 3'b000);
                m_axis_done_tready <= (lfsr[8:7] != 2'b00);
            end else begin
                m_s2mm_cmd_tready  <= 1'b1;
                m_s2mm_data_tready <= 1'b1;
                m_axis_done_tready <= 1'b1;
            end
        end
    end

    // Stimulus & golden storage
    reg [31:0]  cmd_mem        [0:MAX_CMD_WORDS-1];
    reg [127:0] gold_dm_cmd    [0:MAX_STRIPS-1];
    reg [31:0]  gold_beats     [0:MAX_STRIPS-1];
    reg [63:0]  gold_fnv       [0:MAX_STRIPS-1];
    reg [31:0]  gold_crc       [0:MAX_STRIPS-1];
    reg [35:0]  gold_done      [0:MAX_DONE-1];

    integer num_cmd_words = 0;
    integer num_strips    = 0;
    integer num_done      = 0;

    integer dm_cmd_cnt    = 0;
    integer strip_rx_cnt  = 0;
    integer strip_beats   = 0;
    integer done_rx_cnt   = 0;
    integer sts_pending   = 0;
    integer errors        = 0;

    reg [63:0] cur_fnv    = 64'hCBF2_9CE4_8422_2325;
    reg [31:0] cur_crc    = 32'hFFFF_FFFF;

    longint unsigned cyc_cnt        = 0;
    longint unsigned total_data_beats = 0;
    longint unsigned frame0_start_cyc = 0;
    longint unsigned frame0_end_cyc   = 0;

    string dump_dir;
    integer dump_en = 0;
    integer dump_fd = 0;
    integer dump_frame_idx = 0;

    // Monitor m_s2mm_cmd (104-bit PG022 64-bit-address DataMover command)
    always @(posedge clk) begin
        if (!rst_n) begin
            dm_cmd_cnt <= 0;
            frame0_start_cyc <= 0;
        end else if (m_s2mm_cmd_tvalid && m_s2mm_cmd_tready) begin
            if (dm_cmd_cnt == 0) frame0_start_cyc <= cyc_cnt;
            if (dm_cmd_cnt < num_strips) begin
                if (m_s2mm_cmd_tdata[103:0] !== gold_dm_cmd[dm_cmd_cnt][103:0]) begin
                    if (errors < 16)
                        $display("FAIL DM_CMD idx=%0d got=%026x exp=%026x",
                                 dm_cmd_cnt, m_s2mm_cmd_tdata[103:0], gold_dm_cmd[dm_cmd_cnt][103:0]);
                    errors <= errors + 1;
                end
            end else begin
                if (errors < 16) $display("FAIL EXTRA DM_CMD idx=%0d", dm_cmd_cnt);
                errors <= errors + 1;
            end
            dm_cmd_cnt <= dm_cmd_cnt + 1;
        end
    end

    // Monitor m_s2mm_data (64-bit 4xRGB565 pixel beats + strip TLAST) and queue S2MM STS
    always @(posedge clk) begin
        reg [63:0] next_fnv;
        reg [31:0] next_crc;
        reg [31:0] final_crc;
        integer next_beats;
        integer sts_inc;
        integer sts_dec;
        if (!rst_n) begin
            cyc_cnt           <= 0;
            strip_rx_cnt      <= 0;
            strip_beats       <= 0;
            total_data_beats  <= 0;
            sts_pending       <= 0;
            s_s2mm_sts_tvalid <= 1'b0;
            s_s2mm_sts_tdata  <= 8'h80;
            cur_fnv           <= 64'hCBF2_9CE4_8422_2325;
            cur_crc           <= 32'hFFFF_FFFF;
        end else begin
            cyc_cnt <= cyc_cnt + 1;
            sts_inc = 0;
            sts_dec = (s_s2mm_sts_tvalid && s_s2mm_sts_tready) ? 1 : 0;

            if (m_s2mm_data_tvalid && m_s2mm_data_tready) begin
                total_data_beats <= total_data_beats + 1;
                next_fnv   = (cur_fnv ^ m_s2mm_data_tdata) * 64'h0000_0100_0000_01B3;
                next_crc   = crc32_u64(cur_crc, m_s2mm_data_tdata);
                next_beats = strip_beats + 1;

                if (dump_en) begin
                    if (dump_fd == 0) begin
                        dump_fd = $fopen($sformatf("%s/xsim_frame%0d.rgb565", dump_dir, dump_frame_idx), "wb");
                    end
                    if (dump_fd != 0) begin
                        $fwrite(dump_fd, "%c%c%c%c%c%c%c%c",
                            m_s2mm_data_tdata[7:0],   m_s2mm_data_tdata[15:8],
                            m_s2mm_data_tdata[23:16], m_s2mm_data_tdata[31:24],
                            m_s2mm_data_tdata[39:32], m_s2mm_data_tdata[47:40],
                            m_s2mm_data_tdata[55:48], m_s2mm_data_tdata[63:56]);
                    end
                end

                if (m_s2mm_data_tlast) begin
                    final_crc = next_crc ^ 32'hFFFF_FFFF;
                    if (strip_rx_cnt < num_strips) begin
                        if (next_beats !== gold_beats[strip_rx_cnt]) begin
                            if (errors < 16)
                                $display("FAIL STRIP_BEATS strip=%0d got=%0d exp=%0d",
                                         strip_rx_cnt, next_beats, gold_beats[strip_rx_cnt]);
                            errors <= errors + 1;
                        end
                        if (next_fnv !== gold_fnv[strip_rx_cnt] || final_crc !== gold_crc[strip_rx_cnt]) begin
                            if (errors < 16)
                                $display("FAIL STRIP_DIGEST strip=%0d fnv=%016x(exp %016x) crc=%08x(exp %08x)",
                                         strip_rx_cnt, next_fnv, gold_fnv[strip_rx_cnt], final_crc, gold_crc[strip_rx_cnt]);
                            errors <= errors + 1;
                        end
                    end else begin
                        if (errors < 16) $display("FAIL EXTRA STRIP strip=%0d", strip_rx_cnt);
                        errors <= errors + 1;
                    end

                    if (dump_en && ((strip_rx_cnt + 1) % STRIPS_PER_FRAME == 0)) begin
                        if (dump_fd != 0) begin
                            $fclose(dump_fd);
                            dump_fd = 0;
                        end
                        dump_frame_idx = dump_frame_idx + 1;
                    end

                    strip_rx_cnt <= strip_rx_cnt + 1;
                    strip_beats  <= 0;
                    cur_fnv      <= 64'hCBF2_9CE4_8422_2325;
                    cur_crc      <= 32'hFFFF_FFFF;
                    sts_inc       = 1;
                    if (((strip_rx_cnt + 1) % 17) == 0)
                        $display("INFO TB_SSCOPE_DISPLAY BP=%0d strip=%0d/%0d cyc=%0d errs=%0d",
                                 bp_en, strip_rx_cnt + 1, num_strips, cyc_cnt, errors);
                end else begin
                    strip_beats <= next_beats;
                    cur_fnv     <= next_fnv;
                    cur_crc     <= next_crc;
                end
            end

            sts_pending <= sts_pending + sts_inc - sts_dec;
            if ((sts_pending + sts_inc - sts_dec) > 0) begin
                if (bp_en != 0 && lfsr[11:10] == 2'b00 && !s_s2mm_sts_tvalid)
                    s_s2mm_sts_tvalid <= 1'b0;
                else
                    s_s2mm_sts_tvalid <= 1'b1;
                s_s2mm_sts_tdata <= 8'h80; // PG022 OKAY status
            end else begin
                s_s2mm_sts_tvalid <= 1'b0;
            end
        end
    end

    // Monitor m_axis_done (atomic completion word + TLAST)
    always @(posedge clk) begin
        if (!rst_n) begin
            done_rx_cnt    <= 0;
            frame0_end_cyc <= 0;
        end else if (m_axis_done_tvalid && m_axis_done_tready) begin
            if (done_rx_cnt == 0) frame0_end_cyc <= cyc_cnt;
            if (done_rx_cnt < num_done) begin
                if (m_axis_done_tdata !== gold_done[done_rx_cnt][31:0]) begin
                    if (errors < 16)
                        $display("FAIL DONE_WORD idx=%0d got=%08x exp=%08x",
                                 done_rx_cnt, m_axis_done_tdata, gold_done[done_rx_cnt][31:0]);
                    errors <= errors + 1;
                end
                if (m_axis_done_tlast !== gold_done[done_rx_cnt][32]) begin
                    if (errors < 16)
                        $display("FAIL DONE_TLAST idx=%0d got=%b exp=%b",
                                 done_rx_cnt, m_axis_done_tlast, gold_done[done_rx_cnt][32]);
                    errors <= errors + 1;
                end
            end else begin
                if (errors < 16) $display("FAIL EXTRA DONE idx=%0d", done_rx_cnt);
                errors <= errors + 1;
            end
            done_rx_cnt <= done_rx_cnt + 1;
        end
    end

    string vec_dir;
    integer fd, rc, i;
    reg [31:0]  t_w0, t_w1, t_w2, t_w3, t_beats, t_crc;
    reg [63:0]  t_fnv;
    reg [35:0]  t_done;

    initial begin
        if (!$value$plusargs("VEC_DIR=%s", vec_dir)) vec_dir = ".";
        void'($value$plusargs("BP=%d", bp_en));
        if ($value$plusargs("DUMP_DIR=%s", dump_dir)) dump_en = 1;

        fd = $fopen({vec_dir, "/sscope_display_pl_cmd.hex"}, "r");
        if (fd == 0) begin $display("FAIL open display cmd.hex"); $finish; end
        while (!$feof(fd)) begin
            rc = $fscanf(fd, "%h\n", t_w0);
            if (rc == 1) begin
                cmd_mem[num_cmd_words] = t_w0;
                num_cmd_words = num_cmd_words + 1;
            end
        end
        $fclose(fd);

        fd = $fopen({vec_dir, "/sscope_display_pl_golden.hex"}, "r");
        if (fd == 0) begin $display("FAIL open display golden.hex"); $finish; end
        rc = $fscanf(fd, "%h %h\n", num_strips, num_done);
        if (rc != 2) begin $display("FAIL parse display golden header"); $finish; end
        for (i = 0; i < num_strips; i = i + 1) begin
            rc = $fscanf(fd, "%h %h %h %h %h %h %h\n", t_w0, t_w1, t_w2, t_w3, t_beats, t_fnv, t_crc);
            if (rc != 7) begin $display("FAIL parse strip %0d", i); $finish; end
            gold_dm_cmd[i] = {t_w3, t_w2, t_w1, t_w0};
            gold_beats[i]  = t_beats;
            gold_fnv[i]    = t_fnv;
            gold_crc[i]    = t_crc;
        end
        for (i = 0; i < num_done; i = i + 1) begin
            rc = $fscanf(fd, "%h\n", t_done);
            if (rc != 1) begin $display("FAIL parse done %0d", i); $finish; end
            gold_done[i] = t_done;
        end
        $fclose(fd);

        rst_n = 1'b0;
        repeat (8) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        for (i = 0; i < num_cmd_words; i = i + 1) begin
            if (bp_en != 0 && lfsr[13:12] == 2'b00) begin
                s_axis_cmd_tvalid <= 1'b0;
                @(posedge clk);
            end
            s_axis_cmd_tdata  <= cmd_mem[i];
            s_axis_cmd_tvalid <= 1'b1;
            @(posedge clk);
            while (!s_axis_cmd_tready) @(posedge clk);
        end
        s_axis_cmd_tvalid <= 1'b0;

        begin : wait_done
            integer guard;
            guard = 0;
            while ((done_rx_cnt < num_done || strip_rx_cnt < num_strips) && guard < 12000000) begin
                @(posedge clk);
                guard = guard + 1;
            end
        end
        repeat (16) @(posedge clk);
        if (dump_fd != 0) $fclose(dump_fd);

        if (dm_cmd_cnt != num_strips || strip_rx_cnt != num_strips || done_rx_cnt != num_done) begin
            $display("FAIL TB_SSCOPE_DISPLAY BP=%0d dm_cmds=%0d/%0d strips=%0d/%0d done=%0d/%0d errors=%0d",
                     bp_en, dm_cmd_cnt, num_strips, strip_rx_cnt, num_strips, done_rx_cnt, num_done, errors);
        end else if (errors == 0) begin
            $display("PASS TB_SSCOPE_DISPLAY BP=%0d cmd_words=%0d dm_cmds=%0d strips=%0d beats=%0d done=%0d frame0_cycles=%0d errors=0",
                     bp_en, num_cmd_words, dm_cmd_cnt, strip_rx_cnt, total_data_beats, done_rx_cnt,
                     frame0_end_cyc - frame0_start_cyc);
        end else begin
            $display("FAIL TB_SSCOPE_DISPLAY BP=%0d strips=%0d errors=%0d", bp_en, strip_rx_cnt, errors);
        end
        $finish;
    end
endmodule
