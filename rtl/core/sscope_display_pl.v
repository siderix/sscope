`timescale 1ns / 1ps

// SPDX-License-Identifier: CERN-OHL-S-2.0
// Copyright (c) 2026 sScope Contributors @ UCSD
// sScope PL 1080p60 Benchtop Display Renderer (sscope_display_pl, SGL 2D)

// Siderix RAM-backed channel FIFO.
//
// The same registered show-ahead channel as `siderix_fifo` with SHOW_AHEAD=1
// and no initial tokens: pre-edge occupancy decides empty and full, a push
// becomes the visible head on the next clock. Validity qualifies the head;
// storage powers up at zero. One inferred 1W1R RAM uses the selected RAM_STYLE.
// READ_LATENCY 0 drives the head; READ_LATENCY 1 prefetches it with write bypass,
// so the head keeps the registers channel's timing exactly.

module siderix_kernel__siderix_fifo_ram #(
    parameter integer DATA_W = 32,
    parameter integer DEPTH = 512,
    parameter integer READ_LATENCY = 1,
    parameter RAM_STYLE = "block",
    parameter integer TAIL_W = 0
) (
    input  wire              clk,
    input  wire              reset,
    // Initialization empties the channel before this edge's transfers.
    input  wire              initialize,
    input  wire              push,
    input  wire              pop,
    input  wire [DATA_W-1:0] din,
    output wire [DATA_W-1:0] dout,
    output wire              empty,
    output wire              full,
    output wire [((DEPTH <= 1) ? 1 : $clog2(DEPTH + 1))-1:0] occupancy
);
    localparam integer ADDR_W = (DEPTH <= 1) ? 1 : $clog2(DEPTH);
    localparam integer COUNT_W = (DEPTH <= 1) ? 1 : $clog2(DEPTH + 1);

    reg [ADDR_W-1:0] wr_ptr;
    reg [ADDR_W-1:0] rd_ptr;
    reg [COUNT_W-1:0] level;
    wire [COUNT_W-1:0] visible_level = initialize ? {COUNT_W{1'b0}} : level;
    wire [ADDR_W-1:0] read_index = initialize ? {ADDR_W{1'b0}} : rd_ptr;
    wire [ADDR_W-1:0] write_index = initialize ? {ADDR_W{1'b0}} : wr_ptr;
    assign empty = (visible_level == 0);
    assign full  = (visible_level == DEPTH);
    assign occupancy = visible_level;
    wire pop_accepted = pop && !empty;
    wire push_accepted = push && (!full || pop_accepted);
    wire [ADDR_W-1:0] next_read = !pop_accepted ? read_index :
        (read_index == DEPTH - 1) ? {ADDR_W{1'b0}} : read_index + 1'b1;

    wire [DATA_W-1:0] mem_dout;

    generate
        if (TAIL_W > 0 && TAIL_W < DATA_W) begin : split_mem
            localparam integer MAIN_W = DATA_W - TAIL_W;
            (* ram_style = RAM_STYLE *) reg [MAIN_W-1:0] main_mem [0:DEPTH-1];
            (* ram_style = "distributed" *) reg [TAIL_W-1:0] tail_mem [0:DEPTH-1];
            integer power_up_index;
            initial for (power_up_index = 0; power_up_index < DEPTH; power_up_index = power_up_index + 1) begin
                main_mem[power_up_index] = 0;
                tail_mem[power_up_index] = 0;
            end
            always @(posedge clk)
                // Reset clears the pointers and level, so a word stored during reset
                // is never visible; the RAM write enable carries no reset term.
                if (push_accepted) begin
                    main_mem[write_index] <= din[MAIN_W-1:0];
                    tail_mem[write_index] <= din[DATA_W-1:MAIN_W];
                end
            if (READ_LATENCY == 0) begin : combinational_read
                assign mem_dout = {tail_mem[read_index], main_mem[read_index]};
            end else begin : registered_read
                reg [MAIN_W-1:0] main_q = 0;
                reg [TAIL_W-1:0] tail_q = 0;
                always @(posedge clk) begin
                    main_q <= main_mem[next_read];
                    tail_q <= tail_mem[next_read];
                end
                assign mem_dout = {tail_q, main_q};
            end
        end else begin : unified_mem
            (* ram_style = RAM_STYLE *) reg [DATA_W-1:0] mem [0:DEPTH-1];
            integer power_up_index;
            initial for (power_up_index = 0; power_up_index < DEPTH; power_up_index = power_up_index + 1) mem[power_up_index] = 0;
            always @(posedge clk)
                // Reset clears the pointers and level, so a word stored during reset
                // is never visible; the RAM write enable carries no reset term.
                if (push_accepted) mem[write_index] <= din;
            if (READ_LATENCY == 0) begin : combinational_read
                assign mem_dout = mem[read_index];
            end else begin : registered_read
                reg [DATA_W-1:0] ram_q = 0;
                always @(posedge clk) ram_q <= mem[next_read];
                assign mem_dout = ram_q;
            end
        end

        if (READ_LATENCY == 0) begin : combinational_head
            assign dout = mem_dout;
        end else begin : prefetched_head
            reg [DATA_W-1:0] bypass_q = 0;
            reg bypass_head = 0;
            // The head after this edge is the word this edge writes exactly
            // when the write lands at the next read index.
            always @(posedge clk) begin
                if (reset) bypass_head <= 1'b0;
                else bypass_head <= push_accepted && (write_index == next_read);
                // bypass_head is only high on the single cycle following a colliding push,
                // so unconditional capture avoids a wide push_accepted CE fanout cone.
                bypass_q <= din;
            end
            assign dout = bypass_head ? bypass_q : mem_dout;
        end
    endgenerate

    always @(posedge clk) begin
        if (reset) begin
            wr_ptr <= 0;
            rd_ptr <= 0;
            level  <= 0;
        end else begin
            wr_ptr <= !push_accepted ? write_index :
                (write_index == DEPTH - 1) ? {ADDR_W{1'b0}} : write_index + 1'b1;
            rd_ptr <= next_read;
            case ({push_accepted, pop_accepted})
                2'b10: level <= visible_level + 1'b1;
                2'b01: level <= visible_level - 1'b1;
                default: level <= visible_level;
            endcase
        end
    end
endmodule

module siderix_kernel__siderix_alu_shift #(
    parameter integer WIDTH = 32,
    parameter integer SHIFT_W = 6,
    parameter integer OUT_WIDTH = WIDTH,
    parameter integer OUTPUT_LATENCY = 0,
    parameter [2:0] FUNCTIONS = 3'h7,
    parameter integer POISON_IDLE = 0
) (
    input  wire                        clk,
    input  wire                        reset,
    input  wire                        ce,
    input  wire [1:0]                  sel,
    input  wire signed [WIDTH-1:0]     a,
    input  wire [SHIFT_W-1:0]          shamt,
    output wire signed [OUT_WIDTH-1:0] y
);
    localparam integer ZERO_ON_IDLE = 0;
    localparam [1:0]
        SEL_SHL  = 2'd0,
        SEL_SHRU = 2'd1,
        SEL_SHRS = 2'd2;

    wire [WIDTH-1:0] ua = a;

    localparam integer LOWEST = $clog2(FUNCTIONS & (~FUNCTIONS + 1));
    wire [1:0] f = (FUNCTIONS & (FUNCTIONS - 1)) == 0 || !((FUNCTIONS >> sel) & 1) ? LOWEST : sel;

    reg signed [WIDTH-1:0] y_comb;
    always @(*) begin
        case (f)
            SEL_SHL:  y_comb = ua << shamt;
            SEL_SHRU: y_comb = ua >> shamt;
            SEL_SHRS: y_comb = a >>> shamt;
            default: y_comb = ua << shamt;
        endcase
    end

    generate
        if (OUTPUT_LATENCY != 0) begin : gen_output_pipe
            reg signed [OUT_WIDTH-1:0] y_pipe [0:OUTPUT_LATENCY-1];
            integer i;
            always @(posedge clk) begin
                if (reset) begin
                    for (i = 0; i < OUTPUT_LATENCY; i = i + 1)
                        y_pipe[i] <= {OUT_WIDTH{1'b0}};
                end else begin
                    if (ce)
                        y_pipe[0] <= y_comb;
                    else if (ZERO_ON_IDLE)
                        y_pipe[0] <= '0;
                    for (i = 1; i < OUTPUT_LATENCY; i = i + 1)
                        y_pipe[i] <= y_pipe[i-1];
                end
            end
            assign y = y_pipe[OUTPUT_LATENCY-1];
        end else begin : gen_combinational_output
`ifdef SIDERIX_POISON_IDLE
            assign y = POISON_IDLE && !ce ? {OUT_WIDTH{1'bx}} : y_comb;
`else
            assign y = y_comb;
`endif
        end
    endgenerate
endmodule

// Compiler-authored ordered selectors or balanced priority, per read site.
module siderix_kernel__siderix_memory_forward #(
    parameter integer WORD_W = 32, ADDR_W = 1, PORTS = 1, READER = 0,
    parameter integer WRITE_GRANULE_W = WORD_W,
    parameter integer WRITE_LANES = (WORD_W + WRITE_GRANULE_W - 1) / WRITE_GRANULE_W,
    parameter integer PAIRS = 0, NODES = 0, ROOT = PAIRS,
    parameter [((NODES > 0) ? NODES : 1)-1:0] BALANCED = 0,
    parameter [((PAIRS > 0) ? PAIRS*32 : 1)-1:0] WRITERS = 0, READERS = 0,
    parameter [((PAIRS > 0) ? PAIRS : 1)-1:0] SAME_WORD = 0,
    parameter [((NODES > 0) ? NODES*32 : 1)-1:0] OLDER = 0, NEWER = 0
) (
    input wire [WORD_W-1:0] stored_word,
    input wire [PORTS-1:0] en,
    input wire [PORTS*ADDR_W-1:0] addr,
    input wire [PORTS*WRITE_LANES-1:0] be,
    input wire [PORTS*WORD_W-1:0] wdata,
    output wire [WORD_W-1:0] word
);
    localparam integer MASK_LEAVES = ROOT > PAIRS ? BALANCED[(ROOT > PAIRS) ? (ROOT-PAIRS-1) : 0] : 0;
    wire [WRITE_LANES-1:0] matched [0:PAIRS+NODES] /* verilator split_var */;
    wire [WORD_W-1:0] data [0:PAIRS+NODES] /* verilator split_var */;
    assign matched[PAIRS] = 0;
    assign data[PAIRS] = stored_word;
    genvar p, b, n;
    generate for (p = 0; p < PAIRS; p = p + 1) begin : gen_match
        localparam integer WRITER = WRITERS[p*32 +: 32];
        wire hit = READERS[p*32 +: 32] == READER && en[WRITER] &&
            (SAME_WORD[p] || addr[WRITER*ADDR_W +: ADDR_W] == addr[READER*ADDR_W +: ADDR_W]);
        assign matched[p] = {WRITE_LANES{hit}} & be[WRITER*WRITE_LANES +: WRITE_LANES];
        for (b = 0; b < WORD_W; b = b + 1) begin : gen_data
            assign data[p][b] = wdata[WRITER*WORD_W+b] & (!MASK_LEAVES || matched[p][b/WRITE_GRANULE_W]);
        end
    end
    for (n = 0; n < NODES; n = n + 1) begin : gen_priority
        localparam integer O = OLDER[n*32 +: 32], N = NEWER[n*32 +: 32];
        assign matched[PAIRS+1+n] = matched[O] | matched[N];
        for (b = 0; b < WORD_W; b = b + 1) begin : gen_data
            assign data[PAIRS+1+n][b] = BALANCED[n]
                ? data[N][b] | (data[O][b] & ~matched[N][b/WRITE_GRANULE_W])
                : (matched[N][b/WRITE_GRANULE_W] ? data[N][b] : data[O][b]);
        end
    end endgenerate
    assign word = data[ROOT];
endmodule

module siderix_kernel__siderix_ram_sdp #(
    parameter integer WORD_W = 36,
    parameter integer ADDR_W = 9,
    parameter integer DEPTH = 512,
    parameter integer READ_LATENCY = 1,
    parameter RAM_STYLE = "block",
    parameter integer FORWARD_NODES = 0,
    parameter [((FORWARD_NODES > 0) ? FORWARD_NODES : 1)-1:0] FORWARD_BALANCED = 0,
    parameter [((FORWARD_NODES > 0) ? FORWARD_NODES*32 : 1)-1:0] FORWARD_OLDER = 0, FORWARD_NEWER = 0,
    parameter [2*32-1:0] FORWARD_ROOTS = 0,
    parameter integer FORWARD_PAIRS = 0,
    parameter [((FORWARD_PAIRS > 0) ? FORWARD_PAIRS*32 : 1)-1:0] FORWARD_WRITERS = 0, FORWARD_READERS = 0,
    parameter [((FORWARD_PAIRS > 0) ? FORWARD_PAIRS : 1)-1:0] FORWARD_SAME_WORD = 0,
    parameter integer WRITE_GRANULE_W = WORD_W,
    parameter integer WRITE_LANES = (WORD_W + WRITE_GRANULE_W - 1) / WRITE_GRANULE_W,
    parameter integer CLEAR_ON_RESET = 0,
    parameter integer READ_ONLY = 0,
    parameter integer INIT_ENABLE = 0,
    parameter [((INIT_ENABLE != 0) ? (DEPTH*WORD_W) : 1)-1:0] INIT_WORDS = 1'b0
) (
    input wire clk, input wire reset,
    input wire w_en, input wire [ADDR_W-1:0] w_addr,
    input wire [WORD_W-1:0] w_data,
    input wire [WRITE_LANES-1:0] w_be,
    input wire r_en, input wire [ADDR_W-1:0] r_addr,
    output wire [WORD_W-1:0] r_data, r_data_native
);
    (* ram_style = RAM_STYLE, rom_style = RAM_STYLE *) reg [WORD_W-1:0] mem [0:DEPTH-1];
    wire [WORD_W-1:0] init_word_0;
    generate if (INIT_ENABLE != 0) begin : gen_init
        integer i;
        initial for (i = 0; i < DEPTH; i = i + 1)
            mem[i] = INIT_WORDS[(i*WORD_W) +: WORD_W];
        assign init_word_0 = INIT_WORDS[0 +: WORD_W];
    end else begin : gen_no_init
        assign init_word_0 = {WORD_W{1'b0}};
    end endgenerate

    // Resetting a scalar is a command through the same single write port.
    wire clear_word = reset && (CLEAR_ON_RESET != 0);
    wire [ADDR_W-1:0] write_address = clear_word ? {ADDR_W{1'b0}} : w_addr;
    wire [WORD_W-1:0] write_data = clear_word ? init_word_0 : w_data;
    generate for (genvar lane = 0; lane < WRITE_LANES; lane = lane + 1) begin : gen_write_lane
        localparam integer LO = lane * WRITE_GRANULE_W;
        localparam integer W = (LO + WRITE_GRANULE_W <= WORD_W) ? WRITE_GRANULE_W : WORD_W - LO;
        if (!READ_ONLY) always @(posedge clk)
            if (clear_word || (!reset && w_en && w_be[lane]))
                mem[write_address][LO +: W] <= write_data[LO +: W];
    end endgenerate

    wire [WORD_W-1:0] read_word;
    siderix_kernel__siderix_memory_forward #(.WORD_W(WORD_W), .ADDR_W(ADDR_W), .PORTS(2), .READER(1),
        .WRITE_GRANULE_W(WRITE_GRANULE_W), .PAIRS(FORWARD_PAIRS),
        .WRITERS(FORWARD_WRITERS), .READERS(FORWARD_READERS), .SAME_WORD(FORWARD_SAME_WORD),
        .NODES(FORWARD_NODES), .OLDER(FORWARD_OLDER), .NEWER(FORWARD_NEWER), .BALANCED(FORWARD_BALANCED),
        .ROOT(FORWARD_ROOTS[32 +: 32])) bypass (
        .stored_word(mem[r_addr]), .en({1'b0, w_en & !reset}), .addr({r_addr, w_addr}),
        .be({{WRITE_LANES{1'b0}}, w_be}), .wdata({{WORD_W{1'b0}}, w_data}), .word(read_word));
    generate
        if (READ_LATENCY == 0) begin : gen_read_async
            assign r_data = read_word;
            assign r_data_native = mem[r_addr];
        end else begin : gen_read_registered
            reg [WORD_W-1:0] r_pipe [0:READ_LATENCY-1];
            integer p;
            always @(posedge clk) begin
                if (reset)
                    for (p = 0; p < READ_LATENCY; p = p + 1)
                        r_pipe[p] <= {WORD_W{1'b0}};
                else begin
                    if (r_en) r_pipe[0] <= read_word;
                    for (p = 1; p < READ_LATENCY; p = p + 1)
                        r_pipe[p] <= r_pipe[p-1];
                end
            end
            assign r_data = r_pipe[READ_LATENCY-1];
            assign r_data_native = r_data;
        end
    endgenerate
endmodule

// True-dual-port BRAM template for Vivado inference.
//
// This mirrors the production stem BRAM contract: synchronous read,
// symmetric read/write ports, and block-RAM inference through
// `(* ram_style = "block" *)`. Kernel ports write complete words; external
// BRAM windows retain byte write enables. WRITE_GRANULE_W projects that
// explicit port contract without widening the stored payload.
module siderix_kernel__siderix_bram_tdp #(
    parameter integer WORD_W = 32,
    parameter integer ADDR_W = 8,
    parameter integer DEPTH = 256,
    parameter integer READ_LATENCY = 1,
    parameter integer USE_XPM = 0,
    parameter WRITE_MODE_A = "no_change",
    parameter WRITE_MODE_B = "no_change",
    parameter integer WRITE_GRANULE_W = 8,
    parameter integer WRITE_LANES = (WORD_W + WRITE_GRANULE_W - 1) / WRITE_GRANULE_W,
    parameter integer CLEAR_ON_RESET = 0,
    parameter integer READ_ONLY = 0,
    parameter integer INIT_ENABLE = 0,
    parameter [((INIT_ENABLE != 0) ? (DEPTH*WORD_W) : 1)-1:0] INIT_WORDS = 1'b0
) (
    input  wire                     clk,
    input  wire                     reset,
    input  wire                     p0_en,
    input  wire                     p0_we,
    input  wire [ADDR_W-1:0]        p0_addr,
    input  wire [WRITE_LANES-1:0]    p0_be,
    input  wire [WORD_W-1:0]        p0_wdata,
    output wire [WORD_W-1:0]        p0_rdata,
    input  wire                     p1_en,
    input  wire                     p1_we,
    input  wire [ADDR_W-1:0]        p1_addr,
    input  wire [WRITE_LANES-1:0]    p1_be,
    input  wire [WORD_W-1:0]        p1_wdata,
    output wire [WORD_W-1:0]        p1_rdata
);
    localparam integer LOGICAL_DEPTH = (DEPTH < 1) ? 1 : DEPTH;
    localparam integer PHYS_DEPTH = (LOGICAL_DEPTH < 2) ? 2 : LOGICAL_DEPTH;
    localparam integer RD_LAT = (READ_LATENCY < 1) ? 1 : READ_LATENCY;
    localparam integer RD_EXTRA = (RD_LAT > 1) ? (RD_LAT - 1) : 0;

    generate
        if (LOGICAL_DEPTH <= 1) begin : gen_scalar_bank
            // Vivado cannot infer a legal true-dual-port BRAM from a
            // one-word array. Keep the Xilinx synchronous-read contract,
            // but materialize the degenerate bank as one scalar word
            // inside this Xilinx template instead of falling back to the
            // generic async 1RW test RAM.
            (* DONT_TOUCH = "true" *) reg [WORD_W-1:0] mem0;

            reg [WORD_W-1:0] p0_do_s0;
            reg [WORD_W-1:0] p1_do_s0;

            wire [WRITE_LANES-1:0] p0_we_vec = p0_we ? p0_be : {WRITE_LANES{1'b0}};
            wire [WRITE_LANES-1:0] p1_we_vec = p1_we ? p1_be : {WRITE_LANES{1'b0}};

            integer bit_i;

            initial begin
                if (INIT_ENABLE != 0)
                    mem0 = INIT_WORDS[0 +: WORD_W];
                else
                    mem0 = {WORD_W{1'b0}};
            end

            always @(posedge clk) begin
                if (reset) begin
                    if (!READ_ONLY && CLEAR_ON_RESET != 0) begin
                        if (INIT_ENABLE != 0)
                            mem0 <= INIT_WORDS[0 +: WORD_W];
                        else
                            mem0 <= {WORD_W{1'b0}};
                    end
                    p0_do_s0 <= {WORD_W{1'b0}};
                    p1_do_s0 <= {WORD_W{1'b0}};
                end else begin
`ifndef SYNTHESIS
                    if (p0_en && p0_addr >= LOGICAL_DEPTH)
                        $fatal(1, "siderix_bram_tdp: p0_addr %0d out of range for DEPTH=%0d", p0_addr, DEPTH);
                    if (p1_en && p1_addr >= LOGICAL_DEPTH)
                        $fatal(1, "siderix_bram_tdp: p1_addr %0d out of range for DEPTH=%0d", p1_addr, DEPTH);
                    if (p0_en && p0_we && p1_en && p1_we)
                        $fatal(1, "siderix_bram_tdp: simultaneous writes to a one-word TDP bank are undefined");
`endif

                    if (p0_en && ((WRITE_MODE_A == "read_first") || ~|p0_we_vec)) begin
                        p0_do_s0 <= mem0;
                    end
                    if (p1_en && ((WRITE_MODE_B == "read_first") || ~|p1_we_vec)) begin
                        p1_do_s0 <= mem0;
                    end

                    for (bit_i = 0; bit_i < WORD_W; bit_i = bit_i + 1) begin
                        if (!READ_ONLY && p0_en && p0_we && p0_be[bit_i / WRITE_GRANULE_W])
                            mem0[bit_i] <= p0_wdata[bit_i];
                        if (!READ_ONLY && p1_en && p1_we && p1_be[bit_i / WRITE_GRANULE_W])
                            mem0[bit_i] <= p1_wdata[bit_i];
                    end
                end
            end

            if (RD_LAT <= 1) begin : gen_scalar_rd_lat1
                assign p0_rdata = p0_do_s0;
                assign p1_rdata = p1_do_s0;
            end else begin : gen_scalar_rd_latN
                reg [WORD_W-1:0] p0_do_pipe [0:RD_EXTRA-1];
                reg [WORD_W-1:0] p1_do_pipe [0:RD_EXTRA-1];
                integer pipe_i;

                always @(posedge clk) begin
                    if (reset) begin
                        for (pipe_i = 0; pipe_i < RD_EXTRA; pipe_i = pipe_i + 1) begin
                            p0_do_pipe[pipe_i] <= {WORD_W{1'b0}};
                            p1_do_pipe[pipe_i] <= {WORD_W{1'b0}};
                        end
                    end else begin
                        p0_do_pipe[0] <= p0_do_s0;
                        p1_do_pipe[0] <= p1_do_s0;
                        for (pipe_i = RD_EXTRA - 1; pipe_i > 0; pipe_i = pipe_i - 1) begin
                            p0_do_pipe[pipe_i] <= p0_do_pipe[pipe_i - 1];
                            p1_do_pipe[pipe_i] <= p1_do_pipe[pipe_i - 1];
                        end
                    end
                end

                assign p0_rdata = p0_do_pipe[RD_EXTRA - 1];
                assign p1_rdata = p1_do_pipe[RD_EXTRA - 1];
            end
        end else begin : gen_tdp_bank
`ifdef SYNTHESIS
        // Native memory construction selected the circuit and collision mode.
        // One reset contract with the model below: a port in reset neither
        // reads nor writes; the reset pins clear only the output stage.
        if (USE_XPM != 0) begin : gen_xpm_tdp
            (* DONT_TOUCH = "true" *) xpm_memory_tdpram #(
                .MEMORY_SIZE(LOGICAL_DEPTH * WORD_W),
                .MEMORY_PRIMITIVE("block"),
                .CLOCKING_MODE("common_clock"),
                .MEMORY_INIT_FILE("none"),
                .MEMORY_INIT_PARAM("0"),
                .USE_MEM_INIT(1),
                .RAM_DECOMP("area"),
                .WRITE_DATA_WIDTH_A(WORD_W),
                .READ_DATA_WIDTH_A(WORD_W),
                .BYTE_WRITE_WIDTH_A(WRITE_GRANULE_W),
                .ADDR_WIDTH_A(ADDR_W),
                .READ_RESET_VALUE_A("0"),
                .READ_LATENCY_A(RD_LAT),
                .WRITE_MODE_A(WRITE_MODE_A),
                .RST_MODE_A("SYNC"),
                .WRITE_DATA_WIDTH_B(WORD_W),
                .READ_DATA_WIDTH_B(WORD_W),
                .BYTE_WRITE_WIDTH_B(WRITE_GRANULE_W),
                .ADDR_WIDTH_B(ADDR_W),
                .READ_RESET_VALUE_B("0"),
                .READ_LATENCY_B(RD_LAT),
                .WRITE_MODE_B(WRITE_MODE_B),
                .RST_MODE_B("SYNC")
            ) xpm_tdp (
                .sleep(1'b0),
                .clka(clk), .rsta(reset), .ena(p0_en && !reset), .regcea(1'b1),
                .wea((p0_we && !reset) ? p0_be : {WRITE_LANES{1'b0}}),
                .addra(p0_addr), .dina(p0_wdata),
                .injectsbiterra(1'b0), .injectdbiterra(1'b0),
                .douta(p0_rdata), .sbiterra(), .dbiterra(),
                .clkb(clk), .rstb(reset), .enb(p1_en && !reset), .regceb(1'b1),
                .web((p1_we && !reset) ? p1_be : {WRITE_LANES{1'b0}}),
                .addrb(p1_addr), .dinb(p1_wdata),
                .injectsbiterrb(1'b0), .injectdbiterrb(1'b0),
                .doutb(p1_rdata), .sbiterrb(), .dbiterrb()
            );
        end else begin : gen_inferred_tdp
`endif
    // Vivado infers block RAM for non-degenerate true-dual-port banks.
    (* ram_style = "block", rom_style = "block", DONT_TOUCH = "true" *) reg [WORD_W-1:0] mem [0:PHYS_DEPTH-1];

    reg [WORD_W-1:0] p0_do_s0;
    reg [WORD_W-1:0] p1_do_s0;

    wire [WRITE_LANES-1:0] p0_we_vec = p0_we ? p0_be : {WRITE_LANES{1'b0}};
    wire [WRITE_LANES-1:0] p1_we_vec = p1_we ? p1_be : {WRITE_LANES{1'b0}};

    // Elaborating one constant slice per word avoids a quadratic dynamic
    // part-select through a large INIT_WORDS vector in event simulators.  The
    // generated assignments remain the single INIT_WORDS-backed contents used
    // by simulation and FPGA memory initialization.
    if ((INIT_ENABLE != 0) || (CLEAR_ON_RESET != 0)) begin : gen_initial_contents
        genvar init_i;
        for (init_i = 0; init_i < PHYS_DEPTH; init_i = init_i + 1) begin : gen_init_word
            initial begin
                if ((INIT_ENABLE != 0) && (init_i < LOGICAL_DEPTH))
                    mem[init_i] = INIT_WORDS[(init_i*WORD_W) +: WORD_W];
                else
                    mem[init_i] = {WORD_W{1'b0}};
            end
        end
    end

        if (!READ_ONLY && CLEAR_ON_RESET != 0) begin : gen_resettable_write
            integer clear_i;
            integer bit_i;
            always @(posedge clk) begin
                if (reset) begin
                    for (clear_i = 0; clear_i < PHYS_DEPTH; clear_i = clear_i + 1) begin
                        if ((INIT_ENABLE != 0) && (clear_i < LOGICAL_DEPTH))
                            mem[clear_i] <= INIT_WORDS[(clear_i*WORD_W) +: WORD_W];
                        else
                            mem[clear_i] <= {WORD_W{1'b0}};
                    end
                end else begin
`ifndef SYNTHESIS
                    if (p0_en && p0_addr >= LOGICAL_DEPTH)
                        $fatal(1, "siderix_bram_tdp: p0_addr %0d out of range for DEPTH=%0d", p0_addr, DEPTH);
                    if (p1_en && p1_addr >= LOGICAL_DEPTH)
                        $fatal(1, "siderix_bram_tdp: p1_addr %0d out of range for DEPTH=%0d", p1_addr, DEPTH);
`endif
                    for (bit_i = 0; bit_i < WORD_W; bit_i = bit_i + 1) begin
                        if (p0_en && p0_we && p0_be[bit_i / WRITE_GRANULE_W])
                            mem[p0_addr][bit_i] <= p0_wdata[bit_i];
                        if (p1_en && p1_we && p1_be[bit_i / WRITE_GRANULE_W])
                            mem[p1_addr][bit_i] <= p1_wdata[bit_i];
                    end
                end
            end
        end else if (!READ_ONLY) begin : gen_bram_write
            genvar p0_lane;
            for (p0_lane = 0; p0_lane < WRITE_LANES; p0_lane = p0_lane + 1) begin : gen_p0_lane
                localparam integer P0_LO = p0_lane * WRITE_GRANULE_W;
                localparam integer P0_W = ((P0_LO + WRITE_GRANULE_W) <= WORD_W) ? WRITE_GRANULE_W : (WORD_W - P0_LO);
                always @(posedge clk) begin
                    if (!reset) begin
`ifndef SYNTHESIS
                        if (p0_en && p0_addr >= LOGICAL_DEPTH)
                            $fatal(1, "siderix_bram_tdp: p0_addr %0d out of range for DEPTH=%0d", p0_addr, DEPTH);
`endif
                        if (p0_en && p0_we_vec[p0_lane])
                            mem[p0_addr][P0_LO +: P0_W] <= p0_wdata[P0_LO +: P0_W];
                    end
                end
            end

            genvar p1_lane;
            for (p1_lane = 0; p1_lane < WRITE_LANES; p1_lane = p1_lane + 1) begin : gen_p1_lane
                localparam integer P1_LO = p1_lane * WRITE_GRANULE_W;
                localparam integer P1_W = ((P1_LO + WRITE_GRANULE_W) <= WORD_W) ? WRITE_GRANULE_W : (WORD_W - P1_LO);
                always @(posedge clk) begin
                    if (!reset) begin
`ifndef SYNTHESIS
                        if (p1_en && p1_addr >= LOGICAL_DEPTH)
                            $fatal(1, "siderix_bram_tdp: p1_addr %0d out of range for DEPTH=%0d", p1_addr, DEPTH);
`endif
                        if (p1_en && p1_we_vec[p1_lane])
                            mem[p1_addr][P1_LO +: P1_W] <= p1_wdata[P1_LO +: P1_W];
                    end
                end
            end
        end

    always @(posedge clk) begin
        if (reset) begin
            p0_do_s0 <= {WORD_W{1'b0}};
        end else begin
`ifndef SYNTHESIS
            if (p0_en && p0_addr >= LOGICAL_DEPTH)
                $fatal(1, "siderix_bram_tdp: p0_addr %0d out of range for DEPTH=%0d", p0_addr, DEPTH);
`endif
            if (p0_en && ((WRITE_MODE_A == "read_first") || ~|p0_we_vec)) begin
                p0_do_s0 <= mem[p0_addr];
            end
        end
    end

    always @(posedge clk) begin
        if (reset) begin
            p1_do_s0 <= {WORD_W{1'b0}};
        end else begin
`ifndef SYNTHESIS
            if (p1_en && p1_addr >= LOGICAL_DEPTH)
                $fatal(1, "siderix_bram_tdp: p1_addr %0d out of range for DEPTH=%0d", p1_addr, DEPTH);
`endif
            if (p1_en && ((WRITE_MODE_B == "read_first") || ~|p1_we_vec)) begin
                p1_do_s0 <= mem[p1_addr];
            end
        end
    end

        if (RD_LAT <= 1) begin : gen_rd_lat1
            assign p0_rdata = p0_do_s0;
            assign p1_rdata = p1_do_s0;
        end else begin : gen_rd_latN
            reg [WORD_W-1:0] p0_do_pipe [0:RD_EXTRA-1];
            reg [WORD_W-1:0] p1_do_pipe [0:RD_EXTRA-1];
            integer pipe_i;

            always @(posedge clk) begin
                if (reset) begin
                    for (pipe_i = 0; pipe_i < RD_EXTRA; pipe_i = pipe_i + 1) begin
                        p0_do_pipe[pipe_i] <= {WORD_W{1'b0}};
                        p1_do_pipe[pipe_i] <= {WORD_W{1'b0}};
                    end
                end else begin
                    p0_do_pipe[0] <= p0_do_s0;
                    p1_do_pipe[0] <= p1_do_s0;
                    for (pipe_i = RD_EXTRA - 1; pipe_i > 0; pipe_i = pipe_i - 1) begin
                        p0_do_pipe[pipe_i] <= p0_do_pipe[pipe_i - 1];
                        p1_do_pipe[pipe_i] <= p1_do_pipe[pipe_i - 1];
                    end
                end
            end

            assign p0_rdata = p0_do_pipe[RD_EXTRA - 1];
            assign p1_rdata = p1_do_pipe[RD_EXTRA - 1];
        end
`ifdef SYNTHESIS
        end
`endif
        end
    endgenerate
endmodule

module siderix_kernel__siderix_regfile #(
    parameter integer WORD_W = 32,
    parameter integer ADDR_W = 1,
    parameter integer DEPTH = 1,
    parameter integer PORTS = 1,
    parameter integer READ_LATENCY = 0,
    parameter integer FORWARD_NODES = 0,
    parameter [((FORWARD_NODES > 0) ? FORWARD_NODES : 1)-1:0] FORWARD_BALANCED = 0,
    parameter [((FORWARD_NODES > 0) ? FORWARD_NODES*32 : 1)-1:0] FORWARD_OLDER = 0, FORWARD_NEWER = 0,
    parameter [PORTS*32-1:0] FORWARD_ROOTS = 0,
    parameter integer FORWARD_PAIRS = 0,
    parameter [((FORWARD_PAIRS > 0) ? FORWARD_PAIRS*32 : 1)-1:0] FORWARD_WRITERS = 0,
    parameter [((FORWARD_PAIRS > 0) ? FORWARD_PAIRS*32 : 1)-1:0] FORWARD_READERS = 0,
    parameter [((FORWARD_PAIRS > 0) ? FORWARD_PAIRS : 1)-1:0] FORWARD_SAME_WORD = 0,
    parameter integer WRITE_PRIORITIES = 0,
    parameter [((WRITE_PRIORITIES > 0) ? WRITE_PRIORITIES*32 : 1)-1:0] PRIORITY_BEFORE = 0,
    parameter [((WRITE_PRIORITIES > 0) ? WRITE_PRIORITIES*32 : 1)-1:0] PRIORITY_AFTER = 0,
    parameter [((WRITE_PRIORITIES > 0) ? WRITE_PRIORITIES : 1)-1:0] PRIORITY_SAME_WORD = 0,
    parameter integer WRITE_GRANULE_W = WORD_W,
    parameter integer WRITE_LANES = (WORD_W + WRITE_GRANULE_W - 1) / WRITE_GRANULE_W,
    parameter integer READ_ONLY = 0,
    // Packed compiler-authored edges. A FULL port explicitly reaches all rows;
    // otherwise OFFSETS[p..p+1] indexes that port's constant ROWS connections.
    parameter [PORTS-1:0] READ_FULL = {PORTS{1'b1}},
    parameter [PORTS-1:0] WRITE_FULL = {PORTS{1'b1}},
    parameter integer READ_CONNECTIONS = 0,
    parameter integer WRITE_CONNECTIONS = 0,
    parameter [(PORTS+1)*32-1:0] READ_OFFSETS = 0,
    parameter [(PORTS+1)*32-1:0] WRITE_OFFSETS = 0,
    parameter [((READ_CONNECTIONS > 0) ? READ_CONNECTIONS*ADDR_W : 1)-1:0] READ_ROWS = 0,
    parameter [((WRITE_CONNECTIONS > 0) ? WRITE_CONNECTIONS*ADDR_W : 1)-1:0] WRITE_ROWS = 0,
    parameter integer INIT_ENABLE = 0,
    parameter [((INIT_ENABLE != 0) ? (DEPTH*WORD_W) : 1)-1:0] INIT_WORDS = 1'b0
) (
    input  wire                         clk,
    input  wire                         reset,
    input  wire [PORTS-1:0]             en,
    input  wire [PORTS-1:0]             we,
    input  wire [PORTS*ADDR_W-1:0]      addr,
    input  wire [PORTS*ADDR_W-1:0]      read_index,
    input  wire [PORTS*WRITE_LANES-1:0] be,
    input  wire [PORTS*WORD_W-1:0]      wdata,
    output wire [PORTS*WORD_W-1:0]      rdata
);
    (* ram_style = "registers" *) reg [WORD_W-1:0] mem [0:DEPTH-1];
    localparam [DEPTH*WORD_W-1:0] INITIAL_WORDS =
        (INIT_ENABLE != 0) ? INIT_WORDS : {DEPTH*WORD_W{1'b0}};
    function automatic [WORD_W-1:0] initial_word(input integer row);
        initial_word = INITIAL_WORDS[row*WORD_W +: WORD_W];
    endfunction
    integer port_i, other_i;
    reg [PORTS*WRITE_LANES-1:0] commit_be;
    generate if (WRITE_PRIORITIES > 0) begin : gen_write_prio
        integer pair_p, before_p, after_p;
        always @* begin
            commit_be = be;
            for (pair_p = 0; pair_p < WRITE_PRIORITIES; pair_p = pair_p + 1) begin
                before_p = PRIORITY_BEFORE[pair_p*32 +: 32];
                after_p = PRIORITY_AFTER[pair_p*32 +: 32];
                if (en[after_p] && we[after_p] &&
                    (PRIORITY_SAME_WORD[pair_p] || addr[before_p*ADDR_W +: ADDR_W] == addr[after_p*ADDR_W +: ADDR_W]))
                    commit_be[before_p*WRITE_LANES +: WRITE_LANES] =
                        commit_be[before_p*WRITE_LANES +: WRITE_LANES] & ~be[after_p*WRITE_LANES +: WRITE_LANES];
            end
        end
    end else begin : gen_write_direct
        always @* commit_be = be;
    end endgenerate

    // Transpose the authored port-to-row edges at elaboration time.
    function automatic [PORTS-1:0] row_writers(input integer row);
        integer p, e;
        begin
            row_writers = WRITE_FULL;
            for (p = 0; p < PORTS; p = p + 1)
                for (e = WRITE_OFFSETS[p*32 +: 32];
                     e < WRITE_OFFSETS[(p+1)*32 +: 32]; e = e + 1)
                    if (WRITE_ROWS[e*ADDR_W +: ADDR_W] == row)
                        row_writers[p] = 1'b1;
        end
    endfunction
    function automatic integer first_writer(input [PORTS-1:0] writers);
        integer p;
        begin
            first_writer = -1;
            for (p = PORTS-1; p >= 0; p = p - 1)
                if (writers[p]) first_writer = p;
        end
    endfunction

    genvar row_g, lane_g, writer_g;
    generate if (!READ_ONLY) begin : gen_storage
        for (row_g = 0; row_g < DEPTH; row_g = row_g + 1) begin : gen_row
            localparam [PORTS-1:0] WRITERS = row_writers(row_g);
            localparam integer FIRST = first_writer(WRITERS);
            localparam [WORD_W-1:0] INITIAL = initial_word(row_g);
            for (lane_g = 0; lane_g < WRITE_LANES; lane_g = lane_g + 1) begin : gen_lane
                localparam integer LOW = lane_g*WRITE_GRANULE_W;
                localparam integer WIDTH = (WORD_W-LOW < WRITE_GRANULE_W) ? WORD_W-LOW : WRITE_GRANULE_W;
                initial mem[row_g][LOW +: WIDTH] = INITIAL[LOW +: WIDTH];
                if (FIRST >= 0) begin : gen_write
                    wire [PORTS-1:0] enabled;
                    for (writer_g = 0; writer_g < PORTS; writer_g = writer_g + 1) begin : gen_writer
                        if (WRITERS[writer_g]) begin : gen_connected
                            localparam integer FIXED = !WRITE_FULL[writer_g] &&
                                WRITE_OFFSETS[(writer_g+1)*32 +: 32] - WRITE_OFFSETS[writer_g*32 +: 32] == 1;
                            assign enabled[writer_g] = en[writer_g] && we[writer_g] &&
                                commit_be[writer_g*WRITE_LANES + lane_g] &&
                                (FIXED || addr[writer_g*ADDR_W +: ADDR_W] == row_g);
                        end else begin : gen_disconnected
                            assign enabled[writer_g] = 1'b0;
                        end
                    end
                    reg [WIDTH-1:0] data;
                    integer p;
                    always @* begin
                        // CE ignores D while idle; a singleton is a direct wire.
                        data = wdata[FIRST*WORD_W + LOW +: WIDTH];
                        for (p = FIRST+1; p < PORTS; p = p + 1)
                            if (WRITERS[p] && enabled[p]) data = wdata[p*WORD_W + LOW +: WIDTH];
                    end
                    always @(posedge clk)
                        if (reset) mem[row_g][LOW +: WIDTH] <= INITIAL[LOW +: WIDTH];
                        else if (|enabled) mem[row_g][LOW +: WIDTH] <= data;
                end
            end
        end
    end endgenerate

    always @(posedge clk) begin
        if (!reset) begin
            for (port_i = 0; port_i < PORTS; port_i = port_i + 1) begin
`ifndef SYNTHESIS
                if (en[port_i] && addr[port_i*ADDR_W +: ADDR_W] >= DEPTH)
                    $fatal(1, "siderix_regfile: port %0d addr %0d out of range for DEPTH=%0d",
                           port_i, addr[port_i*ADDR_W +: ADDR_W], DEPTH);
                for (other_i = 0; other_i < port_i; other_i = other_i + 1)
                    if (en[port_i] && we[port_i] && en[other_i] && we[other_i] &&
                        addr[port_i*ADDR_W +: ADDR_W] == addr[other_i*ADDR_W +: ADDR_W] &&
                        |(commit_be[port_i*WRITE_LANES +: WRITE_LANES] & commit_be[other_i*WRITE_LANES +: WRITE_LANES]))
                        $fatal(1, "siderix_regfile: ports %0d and %0d write one word", other_i, port_i);
`endif
            end
        end
    end

    genvar port_g;
    generate for (port_g = 0; port_g < PORTS; port_g = port_g + 1) begin : gen_port
        localparam integer FIRST = READ_OFFSETS[port_g*32 +: 32];
        localparam integer LIMIT = READ_OFFSETS[(port_g+1)*32 +: 32];
        wire [WORD_W-1:0] stored_word;
        wire [WORD_W-1:0] word;
        if (READ_FULL[port_g]) begin : gen_full
            assign stored_word = (READ_ONLY ? initial_word(addr[port_g*ADDR_W +: ADDR_W]) : mem[addr[port_g*ADDR_W +: ADDR_W]]);
        end else if (LIMIT == FIRST) begin : gen_none
            assign stored_word = {WORD_W{1'b0}};
        end else if (LIMIT == FIRST + 1) begin : gen_fixed
            assign stored_word = (READ_ONLY ? initial_word(READ_ROWS[FIRST*ADDR_W +: ADDR_W]) : mem[READ_ROWS[FIRST*ADDR_W +: ADDR_W]]);
        end else begin : gen_indexed
            localparam integer CONNECTIONS = LIMIT - FIRST;
            localparam integer INDEX_W = $clog2(CONNECTIONS);
            wire [WORD_W-1:0] slot [0:CONNECTIONS-1];
            genvar slot_g;
            for (slot_g = 0; slot_g < CONNECTIONS; slot_g = slot_g + 1) begin : gen_slot
                localparam integer ROW = READ_ROWS[(FIRST+slot_g)*ADDR_W +: ADDR_W];
                assign slot[slot_g] = READ_ONLY ? initial_word(ROW) : mem[ROW];
            end
            assign stored_word = slot[read_index[port_g*ADDR_W +: INDEX_W]];
        end
        siderix_kernel__siderix_memory_forward #(.WORD_W(WORD_W), .ADDR_W(ADDR_W), .PORTS(PORTS),
            .WRITE_GRANULE_W(WRITE_GRANULE_W), .READER(port_g),
            .PAIRS(FORWARD_PAIRS), .WRITERS(FORWARD_WRITERS),
            .READERS(FORWARD_READERS), .SAME_WORD(FORWARD_SAME_WORD),
            .NODES(FORWARD_NODES), .OLDER(FORWARD_OLDER), .NEWER(FORWARD_NEWER), .BALANCED(FORWARD_BALANCED),
            .ROOT(FORWARD_ROOTS[port_g*32 +: 32])) bypass (
            .stored_word(stored_word), .en(en & we), .addr(addr), .be(be),
            .wdata(wdata), .word(word));
        if (READ_LATENCY == 0 || (!READ_FULL[port_g] && LIMIT == FIRST)) begin : gen_read_comb
            assign rdata[port_g*WORD_W +: WORD_W] = word;
        end else begin : gen_read_registered
            reg [WORD_W-1:0] pipe [0:READ_LATENCY-1];
            integer stage;
            always @(posedge clk) begin
                if (reset)
                    for (stage = 0; stage < READ_LATENCY; stage = stage + 1)
                        pipe[stage] <= {WORD_W{1'b0}};
                else begin
                    if (en[port_g] && !we[port_g]) pipe[0] <= word;
                    for (stage = 1; stage < READ_LATENCY; stage = stage + 1)
                        pipe[stage] <= pipe[stage-1];
                end
            end
            assign rdata[port_g*WORD_W +: WORD_W] = pipe[READ_LATENCY-1];
        end
    end endgenerate
endmodule

// Typed integer FU primitive for siderix-codegen.
//
// Each programmable family has only the smallest local selector it needs.
// Compiler operation kinds are not hardware opcodes.
// OUTPUT_LATENCY is a mechanical realization of the compiler-authored
// FU-output boundary: 0 is combinational and N adds an N-stage output pipe.
// There is never an input register. Stage 0 accepts a new operation whenever
// ce is high; later stages advance every clock, so wall-clock latency remains
// exactly OUTPUT_LATENCY and every registered realization has II=1.
// FUNCTIONS holds one bit per family code the plan binds to the unit. Only
// bound codes have an arm; one bound code is hardwired and sel is not read; an
// unbound code never issues and shares the lowest bound arm.
// POISON_IDLE marks a scalar unit whose idle combinational result is
// undefined: under SIDERIX_POISON_IDLE (simulation only) it reads as X.

module siderix_kernel__siderix_alu_add_sub #(
    parameter integer WIDTH = 32,
    parameter integer OUTPUT_LATENCY = 0,
    parameter [3:0] FUNCTIONS = 4'hf,
    parameter integer POISON_IDLE = 0
) (
    input  wire                   clk,
    input  wire                   reset,
    input  wire                   ce,
    input  wire [1:0]             sel,
    input  wire signed [WIDTH-1:0] a,
    input  wire signed [WIDTH-1:0] b,
    output wire signed [WIDTH-1:0] y
);
    localparam integer ZERO_ON_IDLE = 0;
    localparam [1:0]
        SEL_ADD = 2'd0,
        SEL_SUB = 2'd1,
        SEL_NEG = 2'd2,
        SEL_MOV = 2'd3;

    localparam integer LOWEST = $clog2(FUNCTIONS & (~FUNCTIONS + 1));
    wire [1:0] f = (FUNCTIONS & (FUNCTIONS - 1)) == 0 || !((FUNCTIONS >> sel) & 1) ? LOWEST : sel;

    reg signed [WIDTH-1:0] y_comb;
    always @(*) begin
        case (f)
            SEL_ADD: y_comb = a + b;
            SEL_SUB: y_comb = a - b;
            SEL_NEG: y_comb = -a;
            SEL_MOV: y_comb = a;
            default: y_comb = a + b;
        endcase
    end

    generate
        if (OUTPUT_LATENCY != 0) begin : gen_output_pipe
            reg signed [WIDTH-1:0] y_pipe [0:OUTPUT_LATENCY-1];
            integer i;
            always @(posedge clk) begin
                if (reset) begin
                    for (i = 0; i < OUTPUT_LATENCY; i = i + 1)
                        y_pipe[i] <= {WIDTH{1'b0}};
                end else begin
                    if (ce)
                        y_pipe[0] <= y_comb;
                    else if (ZERO_ON_IDLE)
                        y_pipe[0] <= '0;
                    for (i = 1; i < OUTPUT_LATENCY; i = i + 1)
                        y_pipe[i] <= y_pipe[i-1];
                end
            end
            assign y = y_pipe[OUTPUT_LATENCY-1];
        end else begin : gen_combinational_output
`ifdef SIDERIX_POISON_IDLE
            assign y = POISON_IDLE && !ce ? {WIDTH{1'bx}} : y_comb;
`else
            assign y = y_comb;
`endif
        end
    endgenerate
endmodule

module siderix_kernel__siderix_alu_bitwise #(
    parameter integer WIDTH = 32,
    parameter integer OUTPUT_LATENCY = 0,
    parameter [2:0] FUNCTIONS = 3'h7,
    parameter integer POISON_IDLE = 0
) (
    input  wire                   clk,
    input  wire                   reset,
    input  wire                   ce,
    input  wire [1:0]             sel,
    input  wire signed [WIDTH-1:0] a,
    input  wire signed [WIDTH-1:0] b,
    output wire signed [WIDTH-1:0] y
);
    localparam integer ZERO_ON_IDLE = 0;
    localparam [1:0]
        SEL_AND = 2'd0,
        SEL_OR  = 2'd1,
        SEL_XOR = 2'd2;

    localparam integer LOWEST = $clog2(FUNCTIONS & (~FUNCTIONS + 1));
    wire [1:0] f = (FUNCTIONS & (FUNCTIONS - 1)) == 0 || !((FUNCTIONS >> sel) & 1) ? LOWEST : sel;

    reg signed [WIDTH-1:0] y_comb;
    always @(*) begin
        case (f)
            SEL_AND: y_comb = a & b;
            SEL_OR:  y_comb = a | b;
            SEL_XOR: y_comb = a ^ b;
            default: y_comb = a & b;
        endcase
    end

    generate
        if (OUTPUT_LATENCY != 0) begin : gen_output_pipe
            reg signed [WIDTH-1:0] y_pipe [0:OUTPUT_LATENCY-1];
            integer i;
            always @(posedge clk) begin
                if (reset) begin
                    for (i = 0; i < OUTPUT_LATENCY; i = i + 1)
                        y_pipe[i] <= {WIDTH{1'b0}};
                end else begin
                    if (ce)
                        y_pipe[0] <= y_comb;
                    else if (ZERO_ON_IDLE)
                        y_pipe[0] <= '0;
                    for (i = 1; i < OUTPUT_LATENCY; i = i + 1)
                        y_pipe[i] <= y_pipe[i-1];
                end
            end
            assign y = y_pipe[OUTPUT_LATENCY-1];
        end else begin : gen_combinational_output
`ifdef SIDERIX_POISON_IDLE
            assign y = POISON_IDLE && !ce ? {WIDTH{1'bx}} : y_comb;
`else
            assign y = y_comb;
`endif
        end
    endgenerate
endmodule

module siderix_kernel__siderix_alu_select #(
    parameter integer WIDTH = 32,
    parameter integer OUTPUT_LATENCY = 0,
    parameter integer POISON_IDLE = 0
) (
    input  wire                   clk,
    input  wire                   reset,
    input  wire                   ce,
    input  wire signed [WIDTH-1:0] a,
    input  wire signed [WIDTH-1:0] b,
    input  wire                   c,
    output wire signed [WIDTH-1:0] y
);
    localparam integer ZERO_ON_IDLE = 0;
    wire signed [WIDTH-1:0] y_comb = c ? a : b;

    generate
        if (OUTPUT_LATENCY != 0) begin : gen_output_pipe
            reg signed [WIDTH-1:0] y_pipe [0:OUTPUT_LATENCY-1];
            integer i;
            always @(posedge clk) begin
                if (reset) begin
                    for (i = 0; i < OUTPUT_LATENCY; i = i + 1)
                        y_pipe[i] <= {WIDTH{1'b0}};
                end else begin
                    if (ce)
                        y_pipe[0] <= y_comb;
                    else if (ZERO_ON_IDLE)
                        y_pipe[0] <= '0;
                    for (i = 1; i < OUTPUT_LATENCY; i = i + 1)
                        y_pipe[i] <= y_pipe[i-1];
                end
            end
            assign y = y_pipe[OUTPUT_LATENCY-1];
        end else begin : gen_combinational_output
`ifdef SIDERIX_POISON_IDLE
            assign y = POISON_IDLE && !ce ? {WIDTH{1'bx}} : y_comb;
`else
            assign y = y_comb;
`endif
        end
    endgenerate
endmodule

module siderix_kernel__siderix_alu_cmp #(
    parameter integer WIDTH = 32,
    parameter integer OUTPUT_LATENCY = 0,
    parameter [9:0] FUNCTIONS = 10'h3ff,
    parameter integer POISON_IDLE = 0
) (
    input  wire                   clk,
    input  wire                   reset,
    input  wire                   ce,
    input  wire [3:0]             sel,
    input  wire signed [WIDTH-1:0] a,
    input  wire signed [WIDTH-1:0] b,
    output wire signed [WIDTH-1:0] y
);
    localparam integer ZERO_ON_IDLE = 0;
    localparam [3:0]
        SEL_CMP_EQ  = 4'd0,
        SEL_CMP_NE  = 4'd1,
        SEL_CMP_SLT = 4'd2,
        SEL_CMP_SLE = 4'd3,
        SEL_CMP_SGT = 4'd4,
        SEL_CMP_SGE = 4'd5,
        SEL_CMP_ULT = 4'd6,
        SEL_CMP_ULE = 4'd7,
        SEL_CMP_UGT = 4'd8,
        SEL_CMP_UGE = 4'd9;

    wire [WIDTH-1:0] ua = a;
    wire [WIDTH-1:0] ub = b;

    localparam integer LOWEST = $clog2(FUNCTIONS & (~FUNCTIONS + 1));
    wire [3:0] f = (FUNCTIONS & (FUNCTIONS - 1)) == 0 || !((FUNCTIONS >> sel) & 1) ? LOWEST : sel;

    reg signed [WIDTH-1:0] y_comb;
    always @(*) begin
        case (f)
            SEL_CMP_EQ:  y_comb = (a == b);
            SEL_CMP_NE:  y_comb = (a != b);
            SEL_CMP_SLT: y_comb = ($signed(a) <  $signed(b));
            SEL_CMP_SLE: y_comb = ($signed(a) <= $signed(b));
            SEL_CMP_SGT: y_comb = ($signed(a) >  $signed(b));
            SEL_CMP_SGE: y_comb = ($signed(a) >= $signed(b));
            SEL_CMP_ULT: y_comb = (ua <  ub);
            SEL_CMP_ULE: y_comb = (ua <= ub);
            SEL_CMP_UGT: y_comb = (ua >  ub);
            SEL_CMP_UGE: y_comb = (ua >= ub);
            default:    y_comb = (a == b);
        endcase
    end

    generate
        if (OUTPUT_LATENCY != 0) begin : gen_output_pipe
            reg signed [WIDTH-1:0] y_pipe [0:OUTPUT_LATENCY-1];
            integer i;
            always @(posedge clk) begin
                if (reset) begin
                    for (i = 0; i < OUTPUT_LATENCY; i = i + 1)
                        y_pipe[i] <= {WIDTH{1'b0}};
                end else begin
                    if (ce)
                        y_pipe[0] <= y_comb;
                    else if (ZERO_ON_IDLE)
                        y_pipe[0] <= '0;
                    for (i = 1; i < OUTPUT_LATENCY; i = i + 1)
                        y_pipe[i] <= y_pipe[i-1];
                end
            end
            assign y = y_pipe[OUTPUT_LATENCY-1];
        end else begin : gen_combinational_output
`ifdef SIDERIX_POISON_IDLE
            assign y = POISON_IDLE && !ce ? {WIDTH{1'bx}} : y_comb;
`else
            assign y = y_comb;
`endif
        end
    endgenerate
endmodule

module siderix_kernel__siderix_alu_fcmp #(
    parameter integer WIDTH = 32,
    parameter integer OUTPUT_LATENCY = 0,
    parameter [9:0] FUNCTIONS = 10'h3ff,
    parameter integer POISON_IDLE = 0
) (
    input  wire                   clk,
    input  wire                   reset,
    input  wire                   ce,
    input  wire [3:0]             sel,
    input  wire signed [WIDTH-1:0] a,
    input  wire signed [WIDTH-1:0] b,
    output wire signed [WIDTH-1:0] y
);
    localparam integer ZERO_ON_IDLE = 0;
    localparam [3:0]
        SEL_CMP_EQ  = 4'd0,
        SEL_CMP_NE  = 4'd1,
        SEL_CMP_SLT = 4'd2,
        SEL_CMP_SLE = 4'd3,
        SEL_CMP_SGT = 4'd4,
        SEL_CMP_SGE = 4'd5,
        SEL_CMP_ULT = 4'd6,
        SEL_CMP_ULE = 4'd7,
        SEL_CMP_UGT = 4'd8,
        SEL_CMP_UGE = 4'd9;

    wire [WIDTH-1:0] ua = a;
    wire [WIDTH-1:0] ub = b;
    wire [31:0] fp_ua;
    wire [31:0] fp_ub;
    generate
        if (WIDTH >= 32) begin : gen_fp_view_wide
            assign fp_ua = ua[31:0];
            assign fp_ub = ub[31:0];
        end else begin : gen_fp_view_narrow
            assign fp_ua = {{(32-WIDTH){1'b0}}, ua};
            assign fp_ub = {{(32-WIDTH){1'b0}}, ub};
        end
    endgenerate
    wire fp_a_nan = (&fp_ua[30:23]) && (|fp_ua[22:0]);
    wire fp_b_nan = (&fp_ub[30:23]) && (|fp_ub[22:0]);
    wire fp_unordered = fp_a_nan || fp_b_nan;
    wire fp_a_zero = (fp_ua[30:0] == 31'd0);
    wire fp_b_zero = (fp_ub[30:0] == 31'd0);
    wire fp_eq = !fp_unordered && ((fp_a_zero && fp_b_zero) || (fp_ua == fp_ub));
    wire fp_lt = !fp_unordered && !fp_eq &&
                 ((fp_ua[31] != fp_ub[31]) ? fp_ua[31] :
                  (fp_ua[31] ? (fp_ua[30:0] > fp_ub[30:0]) : (fp_ua[30:0] < fp_ub[30:0])));
    wire fp_gt = !fp_unordered && !fp_eq && !fp_lt;

    localparam integer LOWEST = $clog2(FUNCTIONS & (~FUNCTIONS + 1));
    wire [3:0] f = (FUNCTIONS & (FUNCTIONS - 1)) == 0 || !((FUNCTIONS >> sel) & 1) ? LOWEST : sel;

    reg signed [WIDTH-1:0] y_comb;
    always @(*) begin
        case (f)
            SEL_CMP_EQ:  y_comb = fp_eq;
            SEL_CMP_NE:  y_comb = fp_unordered || !fp_eq;
            SEL_CMP_SLT: y_comb = fp_lt;
            SEL_CMP_SLE: y_comb = fp_lt || fp_eq;
            SEL_CMP_SGT: y_comb = fp_gt;
            SEL_CMP_SGE: y_comb = fp_gt || fp_eq;
            SEL_CMP_ULT: y_comb = fp_unordered || fp_lt;
            SEL_CMP_ULE: y_comb = fp_unordered || fp_lt || fp_eq;
            SEL_CMP_UGT: y_comb = fp_unordered || fp_gt;
            SEL_CMP_UGE: y_comb = fp_unordered || fp_gt || fp_eq;
            default:    y_comb = fp_eq;
        endcase
    end

    generate
        if (OUTPUT_LATENCY != 0) begin : gen_output_pipe
            reg signed [WIDTH-1:0] y_pipe [0:OUTPUT_LATENCY-1];
            integer i;
            always @(posedge clk) begin
                if (reset) begin
                    for (i = 0; i < OUTPUT_LATENCY; i = i + 1)
                        y_pipe[i] <= {WIDTH{1'b0}};
                end else begin
                    if (ce)
                        y_pipe[0] <= y_comb;
                    else if (ZERO_ON_IDLE)
                        y_pipe[0] <= '0;
                    for (i = 1; i < OUTPUT_LATENCY; i = i + 1)
                        y_pipe[i] <= y_pipe[i-1];
                end
            end
            assign y = y_pipe[OUTPUT_LATENCY-1];
        end else begin : gen_combinational_output
`ifdef SIDERIX_POISON_IDLE
            assign y = POISON_IDLE && !ce ? {WIDTH{1'bx}} : y_comb;
`else
            assign y = y_comb;
`endif
        end
    endgenerate
endmodule

module siderix_kernel__siderix_operator_f2_d21 (
    input clk,
    input rst_n,
    input start,
    output reg done,
    output ret,
    input [31:0] in_param_0,
    input [11:0] in_param_1,
    input [12:0] in_param_2,
    input in_param_3,
    output reg out_scalar_0,
    output reg [4:0] out_scalar_1
);
    `ifdef SIDERIX_OBSERVE
    wire siderix_observe;
    wire [64:0] siderix_clock;
    wire [31:0] siderix_transcript;
    string siderix_process;
    function automatic string siderix_channel_origin(input string root, input string owner);
        if (owner == "-") return root;
        return {root, owner.substr(1, owner.len() - 1)};
    endfunction
    string siderix_input_0;
    string siderix_input_1;
    string siderix_input_2;
    string siderix_input_3;
    `endif
    localparam integer RR_TRIP_RR_COUNTER_0 = 1;
    reg [0:0]rr_trace_running;
    wire [0:0] rr_trace_active = (start | rr_trace_running);

    wire [0:0] rr_node_0_y;
    wire [0:0] rr_node_1_y;
    wire [0:0] rr_node_2_y = (in_param_3 & rr_node_0_y);
    wire [0:0] rr_node_3_y = (rr_node_1_y & rr_node_2_y);
    wire [31:0] rr_node_4_y;
    wire [4:0] rr_node_6_y;

    wire signed [31:0] rr_node_0_in1_fit = {20'd0, in_param_1};
    wire signed [31:0] rr_node_1_in1_fit = {19'd0, in_param_2};
    wire signed [31:0] rr_node_4_in1_fit = {20'd0, in_param_1};
    wire signed [4:0] rr_node_5_in0_fit = rr_node_4_y[0 +: 5];
    wire [31:0] rr_node_5_in1_fit_src = 32'h0000001f;
    wire signed [4:0] rr_node_5_in1_fit = rr_node_5_in1_fit_src[0 +: 5];
    wire [31:0] rr_node_6_in2_fit_src = 32'h00000000;
    wire signed [4:0] rr_node_6_in2_fit = rr_node_6_in2_fit_src[0 +: 5];

    assign rr_node_0_y = ($unsigned(in_param_0) >= $unsigned(rr_node_0_in1_fit));
    assign rr_node_1_y = ($unsigned(in_param_0) < $unsigned(rr_node_1_in1_fit));
    assign rr_node_4_y = $signed(in_param_0) - $signed(rr_node_4_in1_fit);
    wire [4:0] rr_node_5_y = (rr_node_5_in0_fit & rr_node_5_in1_fit);
    siderix_kernel__siderix_alu_select #(
        .WIDTH(5),
        .OUTPUT_LATENCY(0)
    ) rr_node_6 (
        .clk(clk),
        .reset(!rst_n),
        .ce(rr_trace_active),
        .a(rr_node_5_y),
        .b(rr_node_6_in2_fit),
        .c(rr_node_3_y),
        .y(rr_node_6_y)
    );
    assign ret = 0;

    always @(posedge clk) begin
        if (!rst_n) begin
            rr_trace_running <= 1'd0;
            done <= 0;
            out_scalar_0 <= 0;
            out_scalar_1 <= 0;
        end else begin
            done <= (rr_trace_active && rr_trace_active);
            rr_trace_running <= (start ? (!rr_trace_active) : ((rr_trace_running & rr_trace_active) ? 1'd0 : rr_trace_running));
            if (((rr_trace_active) && (((1'd0 + 1'd1) == 1'd1))))
                out_scalar_0 <= rr_node_3_y;
            if (((rr_trace_active) && (((1'd0 + 1'd1) == 1'd1))))
                out_scalar_1 <= rr_node_6_y;
        end
    end
endmodule

module siderix_kernel__siderix_operator_f0_d1000000002_service0_start (
    input clk,
    input rst_n,
    input control_pin_launch_level,
    output control_pin_reset_ready,
    output stream_pin_endpoint0_available,
    output stream_pin_endpoint0_handshake,
    output stream_pin_endpoint0_consume,
    output stream_pin_endpoint0_drained,
    output stream_pin_endpoint0_valid,
    output stream_pin_endpoint0_ready,
    input stream_pin_endpoint0_peer,
    output [31:0] stream_pin_endpoint0_field0,
    input [31:0] stream_pin_endpoint0_ingress0,
    input stream_pin_endpoint1_available,
    input stream_pin_endpoint1_handshake,
    output stream_pin_endpoint1_consume,
    input stream_pin_endpoint1_drained,
    input stream_pin_endpoint1_valid,
    output stream_pin_endpoint1_ready,
    output stream_pin_endpoint1_reserved,
    output stream_pin_endpoint1_quota,
    output stream_pin_endpoint1_enqueue,
    output stream_pin_endpoint1_release,
    output stream_pin_endpoint1_publication,
    output [31:0] stream_pin_endpoint1_field0,
    output [31:0] stream_pin_endpoint1_field1,
    output [31:0] stream_pin_endpoint1_field2,
    output [31:0] stream_pin_endpoint1_field3,
    input stream_pin_endpoint2_available,
    input stream_pin_endpoint2_handshake,
    output stream_pin_endpoint2_consume,
    input stream_pin_endpoint2_drained,
    input stream_pin_endpoint2_valid,
    output stream_pin_endpoint2_ready,
    output [2:0] stream_pin_endpoint2_reserved,
    output stream_pin_endpoint2_quota,
    output stream_pin_endpoint2_enqueue,
    output [2:0] stream_pin_endpoint2_release,
    output stream_pin_endpoint2_publication,
    output [2:0] stream_pin_endpoint2_reserved_next,
    output [31:0] stream_pin_endpoint2_field0,
    output [31:0] stream_pin_endpoint2_field1,
    input stream_pin_endpoint3_available,
    input stream_pin_endpoint3_handshake,
    output stream_pin_endpoint3_consume,
    input stream_pin_endpoint3_drained,
    input stream_pin_endpoint3_valid,
    output stream_pin_endpoint3_ready,
    output stream_pin_endpoint3_reserved,
    output stream_pin_endpoint3_quota,
    output stream_pin_endpoint3_enqueue,
    output stream_pin_endpoint3_release,
    output stream_pin_endpoint3_publication,
    output [31:0] stream_pin_endpoint3_field0
);
    `ifdef SIDERIX_OBSERVE
    wire siderix_observe;
    wire [64:0] siderix_clock;
    wire [31:0] siderix_transcript;
    string siderix_process;
    function automatic string siderix_channel_origin(input string root, input string owner);
        if (owner == "-") return root;
        return {root, owner.substr(1, owner.len() - 1)};
    endfunction
    `endif
    `ifdef SIDERIX_OBSERVE
    string siderix_stream_s_axis_cmd;
    string siderix_stream_m_s2mm_cmd;
    string siderix_stream_pix_pair_out;
    string siderix_stream_frame_req_out;
    `endif
    // M14 kernel interface contract:
//   param `s_axis_cmd` (in, stream [32b, 1 field(s), 4B storage], axis, data=32b) → stream `s_axis_cmd`
//   param `m_s2mm_cmd` (out, stream [128b, 4 field(s), 16B storage], axis, data=128b) → stream `m_s2mm_cmd`
//   param `pix_pair_out` (out, stream [64b, 2 field(s), 8B storage], axis, data=64b) → stream `pix_pair_out`
//   param `frame_req_out` (out, stream [32b, 1 field(s), 4B storage], axis, data=32b) → stream `frame_req_out`
//   control: ap_ctrl on axilite_subordinate (M14 stub: direct ports)

(* DONT_TOUCH = "TRUE" *)
reg scope_reset_n_q = 1'd0;
reg bank9_reset_ready_q = 1'd0;
reg [10:0] bank9_reset_cycle_q = 11'd0;
reg bank13_reset_ready_q = 1'd0;
reg [10:0] bank13_reset_cycle_q = 11'd0;
reg bank17_reset_ready_q = 1'd0;
reg [10:0] bank17_reset_cycle_q = 11'd0;
reg bank21_reset_ready_q = 1'd0;
reg [10:0] bank21_reset_cycle_q = 11'd0;
reg bank25_reset_ready_q = 1'd0;
reg [10:0] bank25_reset_cycle_q = 11'd0;
reg bank29_reset_ready_q = 1'd0;
reg [10:0] bank29_reset_cycle_q = 11'd0;
reg bank33_reset_ready_q = 1'd0;
reg [10:0] bank33_reset_cycle_q = 11'd0;
reg bank37_reset_ready_q = 1'd0;
reg [10:0] bank37_reset_cycle_q = 11'd0;
reg bank41_reset_ready_q = 1'd0;
reg [10:0] bank41_reset_cycle_q = 11'd0;
reg bank45_reset_ready_q = 1'd0;
reg [10:0] bank45_reset_cycle_q = 11'd0;
reg bank49_reset_ready_q = 1'd0;
reg [10:0] bank49_reset_cycle_q = 11'd0;
reg bank53_reset_ready_q = 1'd0;
reg [10:0] bank53_reset_cycle_q = 11'd0;
reg bank57_reset_ready_q = 1'd0;
reg [10:0] bank57_reset_cycle_q = 11'd0;
reg bank61_reset_ready_q = 1'd0;
reg [10:0] bank61_reset_cycle_q = 11'd0;
reg bank65_reset_ready_q = 1'd0;
reg [10:0] bank65_reset_cycle_q = 11'd0;
reg bank69_reset_ready_q = 1'd0;
reg [10:0] bank69_reset_cycle_q = 11'd0;
reg bank72_reset_ready_q = 1'd0;
reg [12:0] bank72_reset_cycle_q = 13'd0;
reg bank76_reset_ready_q = 1'd0;
reg [12:0] bank76_reset_cycle_q = 13'd0;
reg bank80_reset_ready_q = 1'd0;
reg [12:0] bank80_reset_cycle_q = 13'd0;
reg bank88_reset_ready_q = 1'd0;
reg [13:0] bank88_reset_cycle_q = 14'd0;
reg blk1000088_admission_first_q = 1'd1;
reg blk1000088_token_first_s0 = 1'd0;
reg blk1000088_token_first_s1 = 1'd0;
reg blk1000088_token_first_s2 = 1'd0;
reg blk1000088_token_first_s3 = 1'd0;
reg blk1000088_token_first_s4 = 1'd0;
reg blk1000088_token_first_s5 = 1'd0;
reg blk1000088_token_first_s6 = 1'd0;
reg blk1000088_token_last_token_s0 = 1'd0;
reg blk1000088_token_last_token_s1 = 1'd0;
reg blk1000088_token_last_token_s2 = 1'd0;
reg blk1000088_token_last_token_s3 = 1'd0;
reg blk1000088_token_last_token_s4 = 1'd0;
reg blk1000088_token_last_token_s5 = 1'd0;
reg blk1000088_token_last_token_s6 = 1'd0;
reg blk1000088_r0_pending_q = 1'd1;
reg launch_seen_q = 1'd0;
reg blk1000001_r0_token_q = 1'd0;
reg blk1000016_r0_token_q = 1'd0;
reg blk1000017_r0_token_q = 1'd0;
reg blk1000018_r0_token_q = 1'd0;
reg blk1000019_r0_token_q = 1'd0;
reg blk1000020_r0_token_q = 1'd0;
reg blk1000021_r0_token_q = 1'd0;
reg blk1000022_r0_token_q = 1'd0;
reg blk1000023_r0_token_q = 1'd0;
reg blk1000024_r0_token_q = 1'd0;
reg blk1000025_r0_token_q = 1'd0;
reg blk1000026_r0_token_q = 1'd0;
reg blk1000027_r0_token_q = 1'd0;
reg blk1000028_r0_token_q = 1'd0;
reg blk1000029_r0_token_q = 1'd0;
reg blk1000030_r0_token_q = 1'd0;
reg blk1000031_r0_token_q = 1'd0;
reg blk1000032_r0_token_q = 1'd0;
reg blk1000033_r0_token_q = 1'd0;
reg blk1000034_r0_token_q = 1'd0;
reg blk1000035_r0_token_q = 1'd0;
reg blk1000036_r0_token_q = 1'd0;
reg blk1000037_r0_token_q = 1'd0;
reg blk1000038_r0_token_q = 1'd0;
reg blk1000039_r0_token_q = 1'd0;
reg blk1000040_r0_token_q = 1'd0;
reg blk1000041_r0_token_q = 1'd0;
reg blk1000042_r0_token_q = 1'd0;
reg blk1000044_r0_token_q = 1'd0;
reg blk1000045_r0_token_q = 1'd0;
reg blk1000046_r0_token_q = 1'd0;
reg blk1000047_r0_token_q = 1'd0;
reg blk1000049_r0_token_q = 1'd0;
reg blk1000050_r0_token_q = 1'd0;
reg blk1000052_r0_token_q = 1'd0;
reg blk1000054_r0_token_q = 1'd0;
reg blk1000056_r0_token_q = 1'd0;
reg blk1000058_r0_token_q = 1'd0;
reg blk1000060_r0_token_q = 1'd0;
reg blk1000062_r0_token_q = 1'd0;
reg blk1000063_r0_token_q = 1'd0;
reg blk1000065_r0_token_q = 1'd0;
reg blk1000067_r0_token_q = 1'd0;
reg blk1000069_r0_token_q = 1'd0;
reg blk1000071_r0_token_q = 1'd0;
reg blk1000073_r0_token_q = 1'd0;
reg blk1000075_r0_token_q = 1'd0;
reg blk1000076_r0_token_q = 1'd0;
reg blk1000077_r0_token_q = 1'd0;
reg blk1000079_r0_token_q = 1'd0;
reg blk1000082_r0_token_q = 1'd0;
reg blk1000083_r0_token_q = 1'd0;
reg blk1000084_r0_token_q = 1'd0;
reg blk1000085_r0_token_q = 1'd0;
reg blk1000086_r0_first_q = 1'd1;
reg blk1000086_r0_token_q = 1'd0;
reg blk1000087_r0_first_q = 1'd1;
reg blk1000087_r0_token_q = 1'd0;
reg blk1000088_r0_token_q = 1'd0;
reg [6:0] blk1000088_valid_q = 7'd0;
reg [10:0] blk1000088_admission_index_q = 11'd0;
reg blk1000088_admission_started_q = 1'd0;
reg blk1000089_r0_token_q = 1'd0;
reg blk1000090_r0_first_q = 1'd1;
reg blk1000090_r0_token_q = 1'd0;
reg blk1000091_r0_token_q = 1'd0;
reg blk1000092_r0_token_q = 1'd0;
reg blk1000093_r0_first_q = 1'd1;
reg blk1000093_r0_token_q = 1'd0;
reg blk1000094_r0_token_q = 1'd0;
reg blk1000095_r0_token_q = 1'd0;
reg blk1000096_r0_token_q = 1'd0;
reg blk1000097_r0_first_q = 1'd1;
reg blk1000097_r0_token_q = 1'd0;
reg blk1000098_r0_token_q = 1'd0;
reg blk1000099_r0_token_q = 1'd0;
reg blk1000100_r0_token_q = 1'd0;
reg blk1000101_r0_first_q = 1'd1;
reg blk1000101_r0_token_q = 1'd0;
reg blk1000102_r0_first_q = 1'd1;
reg blk1000102_r0_token_q = 1'd0;
reg blk1000103_r0_token_q = 1'd0;
reg blk1000104_r0_token_q = 1'd0;
reg blk1000105_r0_token_q = 1'd0;
reg blk1000106_r0_first_q = 1'd1;
reg blk1000106_r0_token_q = 1'd0;
reg blk1000107_r0_token_q = 1'd0;
reg blk1000108_r0_token_q = 1'd0;
reg blk1000109_r0_token_q = 1'd0;
reg blk1000110_r0_first_q = 1'd1;
reg blk1000110_r0_token_q = 1'd0;
reg blk1000111_r0_token_q = 1'd0;
reg blk1000112_r0_token_q = 1'd0;
reg blk1000113_r0_token_q = 1'd0;
reg blk1000114_r0_first_q = 1'd1;
reg blk1000114_r0_token_q = 1'd0;
reg blk1000115_r0_token_q = 1'd0;
reg blk1000116_r0_token_q = 1'd0;
reg blk1000117_r0_token_q = 1'd0;
reg blk1000118_r0_first_q = 1'd1;
reg blk1000118_r0_token_q = 1'd0;
reg blk1000119_r0_token_q = 1'd0;
reg blk1000120_r0_token_q = 1'd0;
reg blk1000121_r0_token_q = 1'd0;
reg blk1000122_r0_first_q = 1'd1;
reg blk1000122_r0_token_q = 1'd0;
reg blk1000123_r0_token_q = 1'd0;
reg blk1000124_r0_token_q = 1'd0;
reg blk1000125_r0_token_q = 1'd0;
reg blk1000126_r0_first_q = 1'd1;
reg blk1000126_r0_token_q = 1'd0;
reg blk1000127_r0_token_q = 1'd0;
reg blk1000128_r0_token_q = 1'd0;
reg blk1000129_r0_token_q = 1'd0;
reg blk1000130_r0_first_q = 1'd1;
reg blk1000130_r0_token_q = 1'd0;
reg blk1000131_r0_token_q = 1'd0;
reg blk1000132_r0_token_q = 1'd0;
reg blk1000133_r0_token_q = 1'd0;
reg blk1000134_r0_first_q = 1'd1;
reg blk1000134_r0_token_q = 1'd0;
reg blk1000135_r0_first_q = 1'd1;
reg blk1000135_r0_token_q = 1'd0;
reg blk1000136_r0_token_q = 1'd0;
reg [1:0] input_home_p0_count = 2'd0;
reg [31:0] input_home_p0_f0_r0 = 32'd0;
reg [31:0] input_home_p0_f0_r1 = 32'd0;
reg endpoint0_ready_q = 1'd0;
reg [2:0] stream_reserved_p2 = 3'd0;
reg [4:0] scalar_stage_r0 = 5'd0;
reg capture_b88_c0_s59_enable_source_r0_next_q = 1'd0;
reg capture_b88_c0_s59_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c0_s59_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c0_s60_enable_source_r0_next_q = 1'd0;
reg capture_b88_c0_s60_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c0_s60_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c0_s72_enable_source_r0_next_q = 1'd0;
reg capture_b88_c0_s72_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c0_s72_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c0_s73_enable_source_r0_next_q = 1'd0;
reg capture_b88_c0_s73_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c0_s73_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c0_s81_enable_source_r0_next_q = 1'd0;
reg capture_b88_c0_s81_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c0_s81_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c0_s82_enable_source_r0_next_q = 1'd0;
reg capture_b88_c0_s82_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c0_s82_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c0_s83_enable_source_r0_next_q = 1'd0;
reg capture_b88_c0_s83_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c0_s83_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c0_s85_enable_source_r0_next_q = 1'd0;
reg capture_b88_c0_s85_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c0_s85_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c0_s97_enable_source_r0_next_q = 1'd0;
reg capture_b88_c0_s97_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c0_s97_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c0_s117_enable_source_r0_next_q = 1'd0;
reg capture_b88_c0_s117_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c0_s117_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c0_s118_enable_source_r0_next_q = 1'd0;
reg capture_b88_c0_s118_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c0_s118_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c0_s119_enable_source_r0_next_q = 1'd0;
reg capture_b88_c0_s119_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c0_s119_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c0_s122_enable_source_r0_next_q = 1'd0;
reg capture_b88_c0_s122_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c0_s122_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c0_s124_enable_source_r0_next_q = 1'd0;
reg capture_b88_c0_s124_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c0_s124_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c0_s129_enable_source_r0_next_q = 1'd0;
reg capture_b88_c0_s129_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c0_s129_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c0_s145_enable_source_r0_next_q = 1'd0;
reg capture_b88_c0_s145_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c0_s145_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c0_s146_enable_source_r0_next_q = 1'd0;
reg capture_b88_c0_s146_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c0_s146_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c0_s149_enable_source_r0_next_q = 1'd0;
reg capture_b88_c0_s149_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c0_s149_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c0_s151_enable_source_r0_next_q = 1'd0;
reg capture_b88_c0_s151_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c0_s151_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c0_s154_enable_source_r0_next_q = 1'd0;
reg capture_b88_c0_s154_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c0_s154_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c0_s156_enable_source_r0_next_q = 1'd0;
reg capture_b88_c0_s156_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c0_s156_enable_source_r0_age1_q = 1'd0;
reg [2:0] capture_b88_c0_s327_enable_source_r0_next_q = 3'd0;
reg [2:0] capture_b88_c0_s327_enable_source_r0_age0_q = 3'd0;
reg [2:0] capture_b88_c0_s327_enable_source_r0_age1_q = 3'd0;
reg [2:0] capture_b88_c0_s327_enable_source_r0_age2_q = 3'd0;
reg [2:0] capture_b88_c0_s327_enable_source_r0_age3_q = 3'd0;
reg [2:0] capture_b88_c0_s327_enable_source_r0_age4_q = 3'd0;
reg [2:0] capture_b88_c0_s329_enable_source_r0_next_q = 3'd0;
reg [2:0] capture_b88_c0_s329_enable_source_r0_age0_q = 3'd0;
reg [2:0] capture_b88_c0_s329_enable_source_r0_age1_q = 3'd0;
reg [2:0] capture_b88_c0_s329_enable_source_r0_age2_q = 3'd0;
reg [2:0] capture_b88_c0_s329_enable_source_r0_age3_q = 3'd0;
reg [2:0] capture_b88_c0_s329_enable_source_r0_age4_q = 3'd0;
reg [2:0] capture_b88_c0_s351_enable_source_r0_next_q = 3'd0;
reg [2:0] capture_b88_c0_s351_enable_source_r0_age0_q = 3'd0;
reg [2:0] capture_b88_c0_s351_enable_source_r0_age1_q = 3'd0;
reg [2:0] capture_b88_c0_s351_enable_source_r0_age2_q = 3'd0;
reg [2:0] capture_b88_c0_s351_enable_source_r0_age3_q = 3'd0;
reg [2:0] capture_b88_c0_s351_enable_source_r0_age4_q = 3'd0;
reg [2:0] capture_b88_c0_s353_enable_source_r0_next_q = 3'd0;
reg [2:0] capture_b88_c0_s353_enable_source_r0_age0_q = 3'd0;
reg [2:0] capture_b88_c0_s353_enable_source_r0_age1_q = 3'd0;
reg [2:0] capture_b88_c0_s353_enable_source_r0_age2_q = 3'd0;
reg [2:0] capture_b88_c0_s353_enable_source_r0_age3_q = 3'd0;
reg [2:0] capture_b88_c0_s353_enable_source_r0_age4_q = 3'd0;
reg [2:0] capture_b88_c0_s373_enable_source_r0_next_q = 3'd0;
reg [2:0] capture_b88_c0_s373_enable_source_r0_age0_q = 3'd0;
reg [2:0] capture_b88_c0_s373_enable_source_r0_age1_q = 3'd0;
reg [2:0] capture_b88_c0_s373_enable_source_r0_age2_q = 3'd0;
reg [2:0] capture_b88_c0_s373_enable_source_r0_age3_q = 3'd0;
reg [2:0] capture_b88_c0_s373_enable_source_r0_age4_q = 3'd0;
reg [2:0] capture_b88_c0_s375_enable_source_r0_next_q = 3'd0;
reg [2:0] capture_b88_c0_s375_enable_source_r0_age0_q = 3'd0;
reg [2:0] capture_b88_c0_s375_enable_source_r0_age1_q = 3'd0;
reg [2:0] capture_b88_c0_s375_enable_source_r0_age2_q = 3'd0;
reg [2:0] capture_b88_c0_s375_enable_source_r0_age3_q = 3'd0;
reg [2:0] capture_b88_c0_s375_enable_source_r0_age4_q = 3'd0;
reg [2:0] capture_b88_c0_s387_enable_source_r0_next_q = 3'd0;
reg [2:0] capture_b88_c0_s387_enable_source_r0_age0_q = 3'd0;
reg [2:0] capture_b88_c0_s387_enable_source_r0_age1_q = 3'd0;
reg [2:0] capture_b88_c0_s387_enable_source_r0_age2_q = 3'd0;
reg [2:0] capture_b88_c0_s387_enable_source_r0_age3_q = 3'd0;
reg [2:0] capture_b88_c0_s387_enable_source_r0_age4_q = 3'd0;
reg [2:0] capture_b88_c0_s388_enable_source_r0_next_q = 3'd0;
reg [2:0] capture_b88_c0_s388_enable_source_r0_age0_q = 3'd0;
reg [2:0] capture_b88_c0_s388_enable_source_r0_age1_q = 3'd0;
reg [2:0] capture_b88_c0_s388_enable_source_r0_age2_q = 3'd0;
reg [2:0] capture_b88_c0_s388_enable_source_r0_age3_q = 3'd0;
reg [2:0] capture_b88_c0_s388_enable_source_r0_age4_q = 3'd0;
reg [2:0] capture_b88_c0_s431_enable_source_r0_next_q = 3'd0;
reg [2:0] capture_b88_c0_s431_enable_source_r0_age0_q = 3'd0;
reg [2:0] capture_b88_c0_s431_enable_source_r0_age1_q = 3'd0;
reg [2:0] capture_b88_c0_s431_enable_source_r0_age2_q = 3'd0;
reg [2:0] capture_b88_c0_s431_enable_source_r0_age3_q = 3'd0;
reg [2:0] capture_b88_c0_s431_enable_source_r0_age4_q = 3'd0;
reg [2:0] capture_b88_c0_s432_enable_source_r0_next_q = 3'd0;
reg [2:0] capture_b88_c0_s432_enable_source_r0_age0_q = 3'd0;
reg [2:0] capture_b88_c0_s432_enable_source_r0_age1_q = 3'd0;
reg [2:0] capture_b88_c0_s432_enable_source_r0_age2_q = 3'd0;
reg [2:0] capture_b88_c0_s432_enable_source_r0_age3_q = 3'd0;
reg [2:0] capture_b88_c0_s432_enable_source_r0_age4_q = 3'd0;
reg [2:0] capture_b88_c0_s432_enable_source_r0_age5_q = 3'd0;
reg [2:0] capture_b88_c0_s439_enable_source_r0_next_q = 3'd0;
reg [2:0] capture_b88_c0_s439_enable_source_r0_age0_q = 3'd0;
reg [2:0] capture_b88_c0_s439_enable_source_r0_age1_q = 3'd0;
reg [2:0] capture_b88_c0_s439_enable_source_r0_age2_q = 3'd0;
reg [2:0] capture_b88_c0_s439_enable_source_r0_age3_q = 3'd0;
reg [2:0] capture_b88_c0_s439_enable_source_r0_age4_q = 3'd0;
reg [2:0] capture_b88_c0_s440_enable_source_r0_next_q = 3'd0;
reg [2:0] capture_b88_c0_s440_enable_source_r0_age0_q = 3'd0;
reg [2:0] capture_b88_c0_s440_enable_source_r0_age1_q = 3'd0;
reg [2:0] capture_b88_c0_s440_enable_source_r0_age2_q = 3'd0;
reg [2:0] capture_b88_c0_s440_enable_source_r0_age3_q = 3'd0;
reg [2:0] capture_b88_c0_s440_enable_source_r0_age4_q = 3'd0;
reg [2:0] capture_b88_c0_s440_enable_source_r0_age5_q = 3'd0;
reg [2:0] capture_b88_c0_s459_enable_source_r0_next_q = 3'd0;
reg [2:0] capture_b88_c0_s459_enable_source_r0_age0_q = 3'd0;
reg [2:0] capture_b88_c0_s459_enable_source_r0_age1_q = 3'd0;
reg [2:0] capture_b88_c0_s459_enable_source_r0_age2_q = 3'd0;
reg [2:0] capture_b88_c0_s459_enable_source_r0_age3_q = 3'd0;
reg [2:0] capture_b88_c0_s459_enable_source_r0_age4_q = 3'd0;
reg [2:0] capture_b88_c0_s459_enable_source_r0_age5_q = 3'd0;
reg [2:0] capture_b88_c0_s460_enable_source_r0_next_q = 3'd0;
reg [2:0] capture_b88_c0_s460_enable_source_r0_age0_q = 3'd0;
reg [2:0] capture_b88_c0_s460_enable_source_r0_age1_q = 3'd0;
reg [2:0] capture_b88_c0_s460_enable_source_r0_age2_q = 3'd0;
reg [2:0] capture_b88_c0_s460_enable_source_r0_age3_q = 3'd0;
reg [2:0] capture_b88_c0_s460_enable_source_r0_age4_q = 3'd0;
reg [2:0] capture_b88_c0_s460_enable_source_r0_age5_q = 3'd0;
reg [2:0] capture_b88_c0_s497_enable_source_r0_next_q = 3'd0;
reg [2:0] capture_b88_c0_s497_enable_source_r0_age0_q = 3'd0;
reg [2:0] capture_b88_c0_s497_enable_source_r0_age1_q = 3'd0;
reg [2:0] capture_b88_c0_s497_enable_source_r0_age2_q = 3'd0;
reg [2:0] capture_b88_c0_s497_enable_source_r0_age3_q = 3'd0;
reg [2:0] capture_b88_c0_s497_enable_source_r0_age4_q = 3'd0;
reg [2:0] capture_b88_c0_s497_enable_source_r0_age5_q = 3'd0;
reg [1:0] capture_b88_c1_s112_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c1_s112_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c1_s112_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c1_s112_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c1_s112_enable_source_r0_age3_q = 2'd0;
reg [1:0] capture_b88_c1_s114_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c1_s114_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c1_s114_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c1_s114_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c1_s114_enable_source_r0_age3_q = 2'd0;
reg [1:0] capture_b88_c1_s115_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c1_s115_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c1_s115_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c1_s115_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c1_s115_enable_source_r0_age3_q = 2'd0;
reg [1:0] capture_b88_c1_s116_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c1_s116_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c1_s116_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c1_s116_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c1_s116_enable_source_r0_age3_q = 2'd0;
reg [1:0] capture_b88_c1_s117_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c1_s117_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c1_s117_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c1_s117_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c1_s117_enable_source_r0_age3_q = 2'd0;
reg [1:0] capture_b88_c1_s118_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c1_s118_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c1_s118_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c1_s118_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c1_s118_enable_source_r0_age3_q = 2'd0;
reg [1:0] capture_b88_c1_s142_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c1_s142_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c1_s142_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c1_s142_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c1_s144_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c1_s144_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c1_s144_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c1_s144_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c1_s145_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c1_s145_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c1_s145_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c1_s145_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c1_s146_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c1_s146_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c1_s146_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c1_s146_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c1_s147_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c1_s147_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c1_s147_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c1_s147_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c1_s148_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c1_s148_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c1_s148_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c1_s148_enable_source_r0_age2_q = 2'd0;
reg capture_b88_c1_s172_enable_source_r0_next_q = 1'd0;
reg capture_b88_c1_s172_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c1_s172_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c1_s174_enable_source_r0_next_q = 1'd0;
reg capture_b88_c1_s174_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c1_s174_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c1_s175_enable_source_r0_next_q = 1'd0;
reg capture_b88_c1_s175_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c1_s175_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c1_s176_enable_source_r0_next_q = 1'd0;
reg capture_b88_c1_s176_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c1_s176_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c1_s177_enable_source_r0_next_q = 1'd0;
reg capture_b88_c1_s177_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c1_s177_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c1_s178_enable_source_r0_next_q = 1'd0;
reg capture_b88_c1_s178_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c1_s178_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c1_s202_enable_source_r0_next_q = 1'd0;
reg capture_b88_c1_s202_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c1_s202_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c1_s204_enable_source_r0_next_q = 1'd0;
reg capture_b88_c1_s204_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c1_s204_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c1_s205_enable_source_r0_next_q = 1'd0;
reg capture_b88_c1_s205_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c1_s205_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c1_s206_enable_source_r0_next_q = 1'd0;
reg capture_b88_c1_s206_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c1_s206_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c1_s207_enable_source_r0_next_q = 1'd0;
reg capture_b88_c1_s207_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c1_s207_enable_source_r0_age1_q = 1'd0;
reg capture_b88_c1_s208_enable_source_r0_next_q = 1'd0;
reg capture_b88_c1_s208_enable_source_r0_age0_q = 1'd0;
reg capture_b88_c1_s208_enable_source_r0_age1_q = 1'd0;
reg [1:0] capture_b88_c1_s269_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c1_s269_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c1_s269_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c1_s269_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c1_s269_enable_source_r0_age3_q = 2'd0;
reg [1:0] capture_b88_c1_s270_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c1_s270_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c1_s270_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c1_s270_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c1_s270_enable_source_r0_age3_q = 2'd0;
reg [1:0] capture_b88_c1_s271_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c1_s271_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c1_s271_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c1_s271_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c1_s271_enable_source_r0_age3_q = 2'd0;
reg [1:0] capture_b88_c1_s273_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c1_s273_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c1_s273_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c1_s273_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c1_s273_enable_source_r0_age3_q = 2'd0;
reg [1:0] capture_b88_c1_s289_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c1_s289_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c1_s289_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c1_s289_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c1_s289_enable_source_r0_age3_q = 2'd0;
reg [1:0] capture_b88_c1_s291_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c1_s291_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c1_s291_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c1_s291_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c1_s291_enable_source_r0_age3_q = 2'd0;
reg [1:0] capture_b88_c2_s14_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c2_s14_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c2_s14_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c2_s14_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c2_s15_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c2_s15_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c2_s15_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c2_s15_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c2_s20_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c2_s20_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c2_s20_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c2_s20_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c2_s21_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c2_s21_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c2_s21_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c2_s21_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c2_s26_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c2_s26_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c2_s26_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c2_s26_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c2_s27_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c2_s27_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c2_s27_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c2_s27_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c2_s32_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c2_s32_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c2_s32_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c2_s32_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c2_s33_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c2_s33_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c2_s33_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c2_s33_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c2_s76_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c2_s76_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c2_s76_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c2_s76_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b88_c2_s77_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b88_c2_s77_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b88_c2_s77_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b88_c2_s77_enable_source_r0_age2_q = 2'd0;
reg operator0_body_slot0_live_q = 1'd0;
reg [1:0] operator0_body_slot0_age_q = 2'd0;
reg operator0_r0_complete_q = 1'd0;
reg [10:0] pipeline_b88_v4465_g0_q = 11'd0;
reg [9:0] pipeline_b88_v4466_g0_q = 10'd0;
reg [31:0] pipeline_b88_v4467_g0_q = 32'd0;
reg [31:0] pipeline_b88_v4468_g0_q = 32'd0;
reg [31:0] pipeline_b88_v4469_g0_q = 32'd0;
reg [31:0] pipeline_b88_v4470_g0_q = 32'd0;
wire bank9_reset_p0_en = (scope_reset_n_q & ($unsigned(bank9_reset_cycle_q) < $unsigned(11'd1024)));
wire [9:0] bank9_reset_p0_addr = bank9_reset_cycle_q;
wire bank13_reset_p0_en = (scope_reset_n_q & ($unsigned(bank13_reset_cycle_q) < $unsigned(11'd1024)));
wire [9:0] bank13_reset_p0_addr = bank13_reset_cycle_q;
wire bank17_reset_p0_en = (scope_reset_n_q & ($unsigned(bank17_reset_cycle_q) < $unsigned(11'd1024)));
wire [9:0] bank17_reset_p0_addr = bank17_reset_cycle_q;
wire bank21_reset_p0_en = (scope_reset_n_q & ($unsigned(bank21_reset_cycle_q) < $unsigned(11'd1024)));
wire [9:0] bank21_reset_p0_addr = bank21_reset_cycle_q;
wire bank25_reset_p0_en = (scope_reset_n_q & ($unsigned(bank25_reset_cycle_q) < $unsigned(11'd1024)));
wire [9:0] bank25_reset_p0_addr = bank25_reset_cycle_q;
wire bank29_reset_p0_en = (scope_reset_n_q & ($unsigned(bank29_reset_cycle_q) < $unsigned(11'd1024)));
wire [9:0] bank29_reset_p0_addr = bank29_reset_cycle_q;
wire bank33_reset_p0_en = (scope_reset_n_q & ($unsigned(bank33_reset_cycle_q) < $unsigned(11'd1024)));
wire [9:0] bank33_reset_p0_addr = bank33_reset_cycle_q;
wire bank37_reset_p0_en = (scope_reset_n_q & ($unsigned(bank37_reset_cycle_q) < $unsigned(11'd1024)));
wire [9:0] bank37_reset_p0_addr = bank37_reset_cycle_q;
wire bank41_reset_p0_en = (scope_reset_n_q & ($unsigned(bank41_reset_cycle_q) < $unsigned(11'd1024)));
wire [9:0] bank41_reset_p0_addr = bank41_reset_cycle_q;
wire bank45_reset_p0_en = (scope_reset_n_q & ($unsigned(bank45_reset_cycle_q) < $unsigned(11'd1024)));
wire [9:0] bank45_reset_p0_addr = bank45_reset_cycle_q;
wire bank49_reset_p0_en = (scope_reset_n_q & ($unsigned(bank49_reset_cycle_q) < $unsigned(11'd1024)));
wire [9:0] bank49_reset_p0_addr = bank49_reset_cycle_q;
wire bank53_reset_p0_en = (scope_reset_n_q & ($unsigned(bank53_reset_cycle_q) < $unsigned(11'd1024)));
wire [9:0] bank53_reset_p0_addr = bank53_reset_cycle_q;
wire bank57_reset_p0_en = (scope_reset_n_q & ($unsigned(bank57_reset_cycle_q) < $unsigned(11'd1024)));
wire [9:0] bank57_reset_p0_addr = bank57_reset_cycle_q;
wire bank61_reset_p0_en = (scope_reset_n_q & ($unsigned(bank61_reset_cycle_q) < $unsigned(11'd1024)));
wire [9:0] bank61_reset_p0_addr = bank61_reset_cycle_q;
wire bank65_reset_p0_en = (scope_reset_n_q & ($unsigned(bank65_reset_cycle_q) < $unsigned(11'd1024)));
wire [9:0] bank65_reset_p0_addr = bank65_reset_cycle_q;
wire bank69_reset_p0_en = (scope_reset_n_q & ($unsigned(bank69_reset_cycle_q) < $unsigned(11'd1024)));
wire [9:0] bank69_reset_p0_addr = bank69_reset_cycle_q;
wire bank72_reset_p0_en = (scope_reset_n_q & ($unsigned(bank72_reset_cycle_q) < $unsigned(13'd4096)));
wire [12:0] bank72_reset_p0_addr = (bank72_reset_cycle_q << 1);
wire [12:0] bank72_reset_p1_addr = ((bank72_reset_cycle_q << 1) + 13'd1);
wire bank76_reset_p0_en = (scope_reset_n_q & ($unsigned(bank76_reset_cycle_q) < $unsigned(13'd4096)));
wire [12:0] bank76_reset_p0_addr = (bank76_reset_cycle_q << 1);
wire [12:0] bank76_reset_p1_addr = ((bank76_reset_cycle_q << 1) + 13'd1);
wire bank80_reset_p0_en = (scope_reset_n_q & ($unsigned(bank80_reset_cycle_q) < $unsigned(13'd4096)));
wire [12:0] bank80_reset_p0_addr = (bank80_reset_cycle_q << 1);
wire [12:0] bank80_reset_p1_addr = ((bank80_reset_cycle_q << 1) + 13'd1);
wire bank88_reset_p0_en = (scope_reset_n_q & ($unsigned(bank88_reset_cycle_q) < $unsigned(14'd8192)));
wire [13:0] bank88_reset_p0_addr = (bank88_reset_cycle_q << 1);
wire [13:0] bank88_reset_p1_addr = ((bank88_reset_cycle_q << 1) + 14'd1);
wire reset_ready = bank88_reset_ready_q;
wire blk1000001_r0_live = blk1000001_r0_token_q;
wire blk1000016_r0_live = blk1000016_r0_token_q;
wire blk1000017_r0_live = blk1000017_r0_token_q;
wire blk1000018_r0_live = blk1000018_r0_token_q;
wire blk1000019_r0_live = blk1000019_r0_token_q;
wire blk1000020_r0_live = blk1000020_r0_token_q;
wire blk1000021_r0_live = blk1000021_r0_token_q;
wire blk1000022_r0_live = blk1000022_r0_token_q;
wire blk1000023_r0_live = blk1000023_r0_token_q;
wire blk1000024_r0_live = blk1000024_r0_token_q;
wire blk1000025_r0_live = blk1000025_r0_token_q;
wire blk1000026_r0_live = blk1000026_r0_token_q;
wire blk1000027_r0_live = blk1000027_r0_token_q;
wire blk1000028_r0_live = blk1000028_r0_token_q;
wire blk1000029_r0_live = blk1000029_r0_token_q;
wire blk1000030_r0_live = blk1000030_r0_token_q;
wire blk1000031_r0_live = blk1000031_r0_token_q;
wire blk1000031_r0_c0_commit;
wire [1:0] blk1000031_commit = {1'd0, blk1000031_r0_c0_commit};
wire [7:0] direct_out_b1000031_c0_s0_use_e0_exclude_c0_s0;
wire [31:0] direct_out_b1000031_c0_s1_use_e0_exclude_c0_s1 = ({{24{(($signed(direct_out_b1000031_c0_s0_use_e0_exclude_c0_s0) < 8'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000031_c0_s0_use_e0_exclude_c0_s0} << 24);
wire [7:0] direct_out_b1000031_c0_s2_use_e0_exclude_c0_s2 = $unsigned($signed(direct_out_b1000031_c0_s1_use_e0_exclude_c0_s1) >>> 24);
wire direct_out_b1000031_c0_s3_use_e0_exclude_c0_s3 = ($signed(32'd4) < $signed({{24{(($signed(direct_out_b1000031_c0_s2_use_e0_exclude_c0_s2) < 8'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000031_c0_s2_use_e0_exclude_c0_s2}));
wire blk1000032_r0_live = blk1000032_r0_token_q;
wire direct_out_b1000032_c0_s0_use_e0_exclude_c0_s0;
wire blk1000033_r0_live = blk1000033_r0_token_q;
wire [1:0] blk1000033_commit = {1'd0, blk1000033_r0_live};
wire [7:0] direct_out_b1000033_c0_s0_use_e0_exclude_c0_s0;
wire direct_out_b1000033_c0_s1_use_e0_exclude_c0_s1 = ($unsigned({{24{1'b0}}, direct_out_b1000033_c0_s0_use_e0_exclude_c0_s0}) == $unsigned(32'd1));
wire blk1000034_r0_live = blk1000034_r0_token_q;
wire direct_out_b1000034_c0_s0_use_e0_exclude_c0_s0;
wire blk1000035_r0_live = blk1000035_r0_token_q;
wire [1:0] blk1000035_commit = {1'd0, blk1000035_r0_live};
wire [7:0] direct_out_b1000035_c0_s0_use_e0_exclude_c0_s0;
wire direct_out_b1000035_c0_s1_use_e0_exclude_c0_s1 = ($unsigned({{24{1'b0}}, direct_out_b1000035_c0_s0_use_e0_exclude_c0_s0}) == $unsigned(32'd3));
wire blk1000036_r0_live = blk1000036_r0_token_q;
wire direct_out_b1000036_c0_s0_use_e0_exclude_c0_s0;
wire blk1000037_r0_live = blk1000037_r0_token_q;
wire direct_out_b1000037_c0_s0_use_e0_exclude_c0_s0;
wire blk1000038_r0_live = blk1000038_r0_token_q;
wire [1:0] blk1000038_commit = {1'd0, blk1000038_r0_live};
wire [7:0] direct_out_b1000038_c0_s0_use_e0_exclude_c0_s0;
wire direct_out_b1000038_c0_s1_use_e0_exclude_c0_s1 = ($unsigned({{24{1'b0}}, direct_out_b1000038_c0_s0_use_e0_exclude_c0_s0}) == $unsigned(32'd5));
wire blk1000039_r0_live = blk1000039_r0_token_q;
wire direct_out_b1000039_c0_s0_use_e0_exclude_c0_s0;
wire blk1000040_r0_live = blk1000040_r0_token_q;
wire [1:0] blk1000040_commit = {1'd0, blk1000040_r0_live};
wire [7:0] direct_out_b1000040_c0_s0_use_e0_exclude_c0_s0;
wire direct_out_b1000040_c0_s1_use_e0_exclude_c0_s1 = ($unsigned({{24{1'b0}}, direct_out_b1000040_c0_s0_use_e0_exclude_c0_s0}) == $unsigned(32'd7));
wire blk1000041_r0_live = blk1000041_r0_token_q;
wire direct_out_b1000041_c0_s0_use_e0_exclude_c0_s0;
wire blk1000042_r0_live = blk1000042_r0_token_q;
wire direct_out_b1000042_c0_s0_use_e0_exclude_c0_s0;
wire blk1000044_r0_live = blk1000044_r0_token_q;
wire blk1000045_r0_live = blk1000045_r0_token_q;
wire blk1000045_r0_c0_active = (blk1000045_r0_live & (!(|scalar_stage_r0)));
wire blk1000045_r0_c1_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd1)));
wire blk1000045_r0_c2_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd2)));
wire blk1000045_r0_c3_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd3)));
wire blk1000045_r0_c4_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd4)));
wire blk1000045_r0_c5_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd5)));
wire blk1000045_r0_c6_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd6)));
wire blk1000045_r0_c7_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd7)));
wire blk1000045_r0_c8_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd8)));
wire blk1000045_r0_c9_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd9)));
wire blk1000045_r0_c10_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd10)));
wire blk1000045_r0_c11_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd11)));
wire blk1000045_r0_c12_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd12)));
wire blk1000045_r0_c13_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd13)));
wire blk1000045_r0_c14_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd14)));
wire blk1000045_r0_c15_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd15)));
wire blk1000045_r0_c16_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd16)));
wire blk1000045_r0_c17_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd17)));
wire blk1000045_r0_c18_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd18)));
wire blk1000045_r0_c19_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd19)));
wire blk1000045_r0_c20_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd20)));
wire blk1000045_r0_c21_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd21)));
wire blk1000045_r0_c22_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd22)));
wire blk1000045_r0_c23_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd23)));
wire blk1000045_r0_c24_active = (blk1000045_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd24)));
wire blk1000045_r0_c0_commit;
wire blk1000045_r0_c1_commit;
wire blk1000045_r0_c2_commit;
wire blk1000045_r0_c3_commit;
wire blk1000045_r0_c4_commit;
wire blk1000045_r0_c5_commit;
wire blk1000045_r0_c6_commit;
wire blk1000045_r0_c7_commit;
wire blk1000045_r0_c8_commit;
wire blk1000045_r0_c9_commit;
wire blk1000045_r0_c10_commit;
wire blk1000045_r0_c11_commit;
wire blk1000045_r0_c12_commit;
wire blk1000045_r0_c13_commit;
wire blk1000045_r0_c14_commit;
wire blk1000045_r0_c15_commit;
wire blk1000045_r0_c16_commit;
wire blk1000045_r0_c17_commit;
wire blk1000045_r0_c18_commit;
wire blk1000045_r0_c19_commit;
wire blk1000045_r0_c20_commit;
wire blk1000045_r0_c21_commit;
wire blk1000045_r0_c22_commit;
wire blk1000045_r0_c23_commit;
wire [24:0] blk1000045_commit = {blk1000045_r0_c24_active, blk1000045_r0_c23_commit, blk1000045_r0_c22_commit, blk1000045_r0_c21_commit, blk1000045_r0_c20_commit, blk1000045_r0_c19_commit, blk1000045_r0_c18_commit, blk1000045_r0_c17_commit, blk1000045_r0_c16_commit, blk1000045_r0_c15_commit, blk1000045_r0_c14_commit, blk1000045_r0_c13_commit, blk1000045_r0_c12_commit, blk1000045_r0_c11_commit, blk1000045_r0_c10_commit, blk1000045_r0_c9_commit, blk1000045_r0_c8_commit, blk1000045_r0_c7_commit, blk1000045_r0_c6_commit, blk1000045_r0_c5_commit, blk1000045_r0_c4_commit, blk1000045_r0_c3_commit, blk1000045_r0_c2_commit, blk1000045_r0_c1_commit, blk1000045_r0_c0_commit};
wire [23:0] direct_out_b1000045_c0_s0_use_e0_exclude_c0_s0;
wire [7:0] direct_out_b1000045_c0_s1_use_e0_exclude_c0_s1 = direct_out_b1000045_c0_s0_use_e0_exclude_c0_s0[7:0];
wire [15:0] direct_out_b1000045_c3_s1_use_e3_exclude_c3_s1;
wire [11:0] direct_out_b1000045_c3_s2_use_e3_exclude_c3_s2 = direct_out_b1000045_c3_s1_use_e3_exclude_c3_s1[11:0];
wire [15:0] direct_out_b1000045_c4_s1_use_e4_exclude_c4_s1;
wire [11:0] direct_out_b1000045_c4_s2_use_e4_exclude_c4_s2 = direct_out_b1000045_c4_s1_use_e4_exclude_c4_s1[11:0];
wire [15:0] direct_out_b1000045_c5_s1_use_e5_exclude_c5_s1;
wire [11:0] direct_out_b1000045_c5_s2_use_e5_exclude_c5_s2 = direct_out_b1000045_c5_s1_use_e5_exclude_c5_s1[11:0];
wire [15:0] direct_out_b1000045_c10_s1_use_e10_exclude_c10_s1;
wire [11:0] direct_out_b1000045_c10_s2_use_e10_exclude_c10_s2 = direct_out_b1000045_c10_s1_use_e10_exclude_c10_s1[11:0];
wire [15:0] direct_out_b1000045_c11_s1_use_e11_exclude_c11_s1;
wire [11:0] direct_out_b1000045_c11_s2_use_e11_exclude_c11_s2 = direct_out_b1000045_c11_s1_use_e11_exclude_c11_s1[11:0];
wire [15:0] direct_out_b1000045_c12_s1_use_e12_exclude_c12_s1;
wire [11:0] direct_out_b1000045_c12_s2_use_e12_exclude_c12_s2 = direct_out_b1000045_c12_s1_use_e12_exclude_c12_s1[11:0];
wire [15:0] direct_out_b1000045_c13_s1_use_e13_exclude_c13_s1;
wire [11:0] direct_out_b1000045_c13_s2_use_e13_exclude_c13_s2 = direct_out_b1000045_c13_s1_use_e13_exclude_c13_s1[11:0];
wire [15:0] direct_out_b1000045_c14_s1_use_e14_exclude_c14_s1;
wire [11:0] direct_out_b1000045_c14_s2_use_e14_exclude_c14_s2 = direct_out_b1000045_c14_s1_use_e14_exclude_c14_s1[11:0];
wire [15:0] direct_out_b1000045_c15_s1_use_e15_exclude_c15_s1;
wire [11:0] direct_out_b1000045_c15_s2_use_e15_exclude_c15_s2 = direct_out_b1000045_c15_s1_use_e15_exclude_c15_s1[11:0];
wire [15:0] direct_out_b1000045_c16_s1_use_e16_exclude_c16_s1;
wire [11:0] direct_out_b1000045_c16_s2_use_e16_exclude_c16_s2 = direct_out_b1000045_c16_s1_use_e16_exclude_c16_s1[11:0];
wire [15:0] direct_out_b1000045_c17_s1_use_e17_exclude_c17_s1;
wire [11:0] direct_out_b1000045_c17_s2_use_e17_exclude_c17_s2 = direct_out_b1000045_c17_s1_use_e17_exclude_c17_s1[11:0];
wire [15:0] direct_out_b1000045_c18_s1_use_e18_exclude_c18_s1;
wire [11:0] direct_out_b1000045_c18_s2_use_e18_exclude_c18_s2 = direct_out_b1000045_c18_s1_use_e18_exclude_c18_s1[11:0];
wire blk1000046_r0_live = blk1000046_r0_token_q;
wire blk1000046_r0_c0_commit;
wire blk1000047_r0_live = blk1000047_r0_token_q;
wire blk1000047_r0_c0_active = (blk1000047_r0_live & (!scalar_stage_r0[0]));
wire blk1000047_r0_c1_active = (blk1000047_r0_live & ($unsigned({{63{1'b0}}, scalar_stage_r0[0]}) == $unsigned(64'd1)));
wire blk1000047_r0_c0_commit;
wire [1:0] blk1000047_commit = {blk1000047_r0_c1_active, blk1000047_r0_c0_commit};
wire [29:0] direct_out_b1000047_c0_s1_use_e0_exclude_c0_s1;
wire [13:0] direct_out_b1000047_c0_s2_use_e0_exclude_c0_s2 = (direct_out_b1000047_c0_s1_use_e0_exclude_c0_s1 >> 16);
wire blk1000047_c1_branch_use_e1;
wire blk1000049_r0_live = blk1000049_r0_token_q;
wire [1:0] blk1000049_commit = {1'd0, blk1000049_r0_live};
wire [23:0] direct_out_b1000049_c0_s0_use_e0_exclude_c0_s0;
wire [1:0] direct_out_b1000049_c0_s1_use_e0_exclude_c0_s1 = direct_out_b1000049_c0_s0_use_e0_exclude_c0_s0[1:0];
wire [15:0] direct_out_b1000049_c0_s2_use_e0_exclude_c0_s2;
wire [11:0] direct_out_b1000049_c0_s3_use_e0_exclude_c0_s3 = direct_out_b1000049_c0_s2_use_e0_exclude_c0_s2[11:0];
wire direct_out_b1000049_c0_s4_use_e0_exclude_c0_s4 = ($unsigned({{20{1'b0}}, direct_out_b1000049_c0_s3_use_e0_exclude_c0_s3}) < $unsigned(32'd1536));
wire [10:0] direct_out_b1000049_c0_s5_use_e0_exclude_c0_s5 = (direct_out_b1000049_c0_s4_use_e0_exclude_c0_s4 ? direct_out_b1000049_c0_s3_use_e0_exclude_c0_s3[10:0] : 11'd1536);
wire direct_out_b1000049_c0_s6_use_e0_exclude_c0_s6 = (!(|{{20{1'b0}}, direct_out_b1000049_c0_s3_use_e0_exclude_c0_s3}));
wire blk1000049_c0_branch_use_e0 = ($signed(32'd1) < $signed({{30{1'b0}}, direct_out_b1000049_c0_s1_use_e0_exclude_c0_s1}));
wire blk1000050_r0_live = blk1000050_r0_token_q;
wire blk1000050_c0_branch_use_e0;
wire blk1000052_r0_live = blk1000052_r0_token_q;
wire blk1000052_c0_branch_use_e0;
wire blk1000054_r0_live = blk1000054_r0_token_q;
wire blk1000054_c0_branch_use_e0;
wire blk1000056_r0_live = blk1000056_r0_token_q;
wire blk1000056_c0_branch_use_e0;
wire blk1000058_r0_live = blk1000058_r0_token_q;
wire blk1000058_c0_branch_use_e0;
wire blk1000060_r0_live = blk1000060_r0_token_q;
wire blk1000060_c0_branch_use_e0;
wire blk1000062_r0_live = blk1000062_r0_token_q;
wire [1:0] blk1000062_commit = {1'd0, blk1000062_r0_live};
wire [23:0] direct_out_b1000062_c0_s0_use_e0_exclude_c0_s0;
wire [1:0] direct_out_b1000062_c0_s1_use_e0_exclude_c0_s1 = direct_out_b1000062_c0_s0_use_e0_exclude_c0_s0[1:0];
wire [15:0] direct_out_b1000062_c0_s2_use_e0_exclude_c0_s2;
wire [11:0] direct_out_b1000062_c0_s3_use_e0_exclude_c0_s3 = direct_out_b1000062_c0_s2_use_e0_exclude_c0_s2[11:0];
wire direct_out_b1000062_c0_s4_use_e0_exclude_c0_s4 = ($unsigned({{20{1'b0}}, direct_out_b1000062_c0_s3_use_e0_exclude_c0_s3}) < $unsigned(32'd1536));
wire [10:0] direct_out_b1000062_c0_s5_use_e0_exclude_c0_s5 = (direct_out_b1000062_c0_s4_use_e0_exclude_c0_s4 ? direct_out_b1000062_c0_s3_use_e0_exclude_c0_s3[10:0] : 11'd1536);
wire direct_out_b1000062_c0_s6_use_e0_exclude_c0_s6 = (!(|{{20{1'b0}}, direct_out_b1000062_c0_s3_use_e0_exclude_c0_s3}));
wire blk1000062_c0_branch_use_e0 = ($signed(32'd1) < $signed({{30{1'b0}}, direct_out_b1000062_c0_s1_use_e0_exclude_c0_s1}));
wire blk1000063_r0_live = blk1000063_r0_token_q;
wire blk1000063_c0_branch_use_e0;
wire blk1000065_r0_live = blk1000065_r0_token_q;
wire blk1000065_c0_branch_use_e0;
wire blk1000067_r0_live = blk1000067_r0_token_q;
wire blk1000067_c0_branch_use_e0;
wire blk1000069_r0_live = blk1000069_r0_token_q;
wire blk1000069_c0_branch_use_e0;
wire blk1000071_r0_live = blk1000071_r0_token_q;
wire blk1000071_c0_branch_use_e0;
wire blk1000073_r0_live = blk1000073_r0_token_q;
wire blk1000073_c0_branch_use_e0;
wire blk1000075_r0_live = blk1000075_r0_token_q;
wire [1:0] blk1000075_commit = {1'd0, blk1000075_r0_live};
wire [23:0] direct_out_b1000075_c0_s0_use_e0_exclude_c0_s0;
wire [1:0] direct_out_b1000075_c0_s1_use_e0_exclude_c0_s1 = direct_out_b1000075_c0_s0_use_e0_exclude_c0_s0[1:0];
wire [30:0] direct_out_b1000075_c0_s3_use_e0_exclude_c0_s3;
wire [14:0] direct_out_b1000075_c0_s4_use_e0_exclude_c0_s4 = (direct_out_b1000075_c0_s3_use_e0_exclude_c0_s3 >> 16);
wire blk1000075_c0_branch_use_e0 = (!(|{{30{1'b0}}, direct_out_b1000075_c0_s1_use_e0_exclude_c0_s1}));
wire blk1000076_r0_live = blk1000076_r0_token_q;
wire blk1000076_c0_branch_use_e0;
wire blk1000077_r0_live = blk1000077_r0_token_q;
wire blk1000077_c0_branch_use_e0;
wire blk1000079_r0_live = blk1000079_r0_token_q;
wire blk1000079_c0_branch_use_e0;
wire blk1000082_r0_live = blk1000082_r0_token_q;
wire [1:0] blk1000082_commit = {1'd0, blk1000082_r0_live};
wire [6:0] direct_out_b1000082_c0_s1_use_e0_exclude_c0_s1;
wire [5:0] direct_out_b1000082_c0_s2_use_e0_exclude_c0_s2 = direct_out_b1000082_c0_s1_use_e0_exclude_c0_s1[5:0];
wire [14:0] direct_out_b1000082_c0_s3_use_e0_exclude_c0_s3 = ({{9{1'b0}}, direct_out_b1000082_c0_s2_use_e0_exclude_c0_s2} << 9);
wire blk1000083_r0_live = blk1000083_r0_token_q;
wire blk1000083_r0_c0_commit = (blk1000083_r0_live & stream_pin_endpoint3_available);
wire [11:0] direct_out_b1000083_c0_s0_use_e0_exclude_c0_s0;
wire direct_out_b1000083_c0_s1_use_e0_exclude_c0_s1;
wire direct_out_b1000083_c0_s2_use_e0_exclude_c0_s2 = (!(|{{20{1'b0}}, direct_out_b1000083_c0_s0_use_e0_exclude_c0_s0}));
wire direct_out_b1000083_c0_s3_use_e0_exclude_c0_s3;
wire direct_out_b1000083_c0_s4_use_e0_exclude_c0_s4;
wire direct_out_b1000083_c0_s5_use_e0_exclude_c0_s5 = (direct_out_b1000083_c0_s3_use_e0_exclude_c0_s3 ? direct_out_b1000083_c0_s1_use_e0_exclude_c0_s1 : direct_out_b1000083_c0_s4_use_e0_exclude_c0_s4);
wire direct_out_b1000083_c0_s6_use_e0_exclude_c0_s6 = (direct_out_b1000083_c0_s5_use_e0_exclude_c0_s5 & direct_out_b1000083_c0_s2_use_e0_exclude_c0_s2);
wire direct_out_b1000083_c0_s7_use_e0_exclude_c0_s7 = ($unsigned({{31{1'b0}}, direct_out_b1000083_c0_s6_use_e0_exclude_c0_s6}) != $unsigned(32'd1));
wire [8:0] direct_out_b1000083_c0_s8_use_e0_exclude_c0_s8 = (direct_out_b1000083_c0_s6_use_e0_exclude_c0_s6 ? 9'd256 : 9'd0);
wire [8:0] direct_out_b1000083_c0_s9_use_e0_exclude_c0_s9;
wire [31:0] direct_out_b1000083_c0_s10_use_e0_exclude_c0_s10 = {{23{1'b0}}, direct_out_b1000083_c0_s9_use_e0_exclude_c0_s9};
wire blk1000084_r0_live = blk1000084_r0_token_q;
wire [1:0] blk1000084_commit = {1'd0, blk1000084_r0_live};
wire [3:0] direct_out_b1000084_c0_s0_use_e0_exclude_c0_s0;
wire [2:0] direct_out_b1000084_c0_s1_use_e0_exclude_c0_s1;
wire [1:0] direct_out_b1000084_c0_s2_use_e0_exclude_c0_s2;
wire direct_out_b1000084_c0_s3_use_e0_exclude_c0_s3 = (!(|{{28{1'b0}}, direct_out_b1000084_c0_s0_use_e0_exclude_c0_s0}));
wire [10:0] direct_out_b1000084_c0_s4_use_e0_exclude_c0_s4 = (direct_out_b1000084_c0_s3_use_e0_exclude_c0_s3 ? 11'd1453 : 11'd1229);
wire [10:0] direct_out_b1000084_c0_s5_use_e0_exclude_c0_s5 = (direct_out_b1000084_c0_s3_use_e0_exclude_c0_s3 ? 11'd1634 : 11'd1382);
wire direct_out_b1000084_c0_s6_use_e0_exclude_c0_s6 = ($unsigned({{29{1'b0}}, direct_out_b1000084_c0_s1_use_e0_exclude_c0_s1}) == $unsigned(32'd4));
wire [8:0] direct_out_b1000084_c0_s7_use_e0_exclude_c0_s7 = (direct_out_b1000084_c0_s6_use_e0_exclude_c0_s6 ? 9'd272 : 9'd416);
wire [9:0] direct_out_b1000084_c0_s8_use_e0_exclude_c0_s8 = (direct_out_b1000084_c0_s3_use_e0_exclude_c0_s3 ? 10'd908 : 10'd768);
wire [8:0] direct_out_b1000084_c0_s9_use_e0_exclude_c0_s9 = (direct_out_b1000084_c0_s6_use_e0_exclude_c0_s6 ? 9'd272 : 9'd418);
wire direct_out_b1000084_c0_s10_use_e0_exclude_c0_s10 = ($unsigned({{30{1'b0}}, direct_out_b1000084_c0_s2_use_e0_exclude_c0_s2}) == $unsigned(32'd2));
wire [8:0] direct_out_b1000084_c0_s11_use_e0_exclude_c0_s11 = (direct_out_b1000084_c0_s10_use_e0_exclude_c0_s10 ? direct_out_b1000084_c0_s7_use_e0_exclude_c0_s7 : direct_out_b1000084_c0_s9_use_e0_exclude_c0_s9);
wire [9:0] direct_out_b1000084_c0_s12_use_e0_exclude_c0_s12 = (direct_out_b1000084_c0_s10_use_e0_exclude_c0_s10 ? 10'd416 : direct_out_b1000084_c0_s8_use_e0_exclude_c0_s8);
wire [10:0] direct_out_b1000084_c0_s13_use_e0_exclude_c0_s13 = (direct_out_b1000084_c0_s3_use_e0_exclude_c0_s3 ? 11'd1090 : 11'd922);
wire [10:0] direct_out_b1000084_c0_s14_use_e0_exclude_c0_s14 = (direct_out_b1000084_c0_s3_use_e0_exclude_c0_s3 ? 11'd1271 : 11'd1075);
wire [7:0] direct_out_b1000084_c0_s15_use_e0_exclude_c0_s15 = (direct_out_b1000084_c0_s3_use_e0_exclude_c0_s3 ? 8'd182 : 8'd154);
wire [8:0] direct_out_b1000084_c0_s16_use_e0_exclude_c0_s16 = (direct_out_b1000084_c0_s3_use_e0_exclude_c0_s3 ? 9'd363 : 9'd307);
wire [9:0] direct_out_b1000084_c0_s17_use_e0_exclude_c0_s17 = (direct_out_b1000084_c0_s3_use_e0_exclude_c0_s3 ? 10'd545 : 10'd461);
wire [9:0] direct_out_b1000084_c0_s18_use_e0_exclude_c0_s18 = (direct_out_b1000084_c0_s3_use_e0_exclude_c0_s3 ? 10'd726 : 10'd614);
wire [7:0] direct_out_b1000084_c0_s19_use_e0_exclude_c0_s19 = (direct_out_b1000084_c0_s10_use_e0_exclude_c0_s10 ? 8'd104 : direct_out_b1000084_c0_s15_use_e0_exclude_c0_s15);
wire [8:0] direct_out_b1000084_c0_s20_use_e0_exclude_c0_s20 = (direct_out_b1000084_c0_s10_use_e0_exclude_c0_s10 ? 9'd208 : direct_out_b1000084_c0_s16_use_e0_exclude_c0_s16);
wire [9:0] direct_out_b1000084_c0_s21_use_e0_exclude_c0_s21 = (direct_out_b1000084_c0_s10_use_e0_exclude_c0_s10 ? 10'd312 : direct_out_b1000084_c0_s17_use_e0_exclude_c0_s17);
wire [9:0] direct_out_b1000084_c0_s22_use_e0_exclude_c0_s22 = (direct_out_b1000084_c0_s10_use_e0_exclude_c0_s10 ? 10'd416 : direct_out_b1000084_c0_s18_use_e0_exclude_c0_s18);
wire [9:0] direct_out_b1000084_c0_s23_use_e0_exclude_c0_s23 = (direct_out_b1000084_c0_s10_use_e0_exclude_c0_s10 ? 10'd520 : direct_out_b1000084_c0_s8_use_e0_exclude_c0_s8);
wire [10:0] direct_out_b1000084_c0_s24_use_e0_exclude_c0_s24 = (direct_out_b1000084_c0_s10_use_e0_exclude_c0_s10 ? 11'd624 : direct_out_b1000084_c0_s13_use_e0_exclude_c0_s13);
wire [10:0] direct_out_b1000084_c0_s25_use_e0_exclude_c0_s25 = (direct_out_b1000084_c0_s10_use_e0_exclude_c0_s10 ? 11'd728 : direct_out_b1000084_c0_s14_use_e0_exclude_c0_s14);
wire [12:0] direct_out_b1000084_c0_s26_use_e0_exclude_c0_s26;
wire [12:0] direct_out_b1000084_c0_s27_use_e0_exclude_c0_s27;
wire [15:0] direct_out_b1000084_c0_s28_use_e0_exclude_c0_s28 = (direct_out_b1000084_c0_s10_use_e0_exclude_c0_s10 ? 16'd65535 : {{3{1'b0}}, direct_out_b1000084_c0_s26_use_e0_exclude_c0_s26});
wire [15:0] direct_out_b1000084_c0_s29_use_e0_exclude_c0_s29 = (direct_out_b1000084_c0_s10_use_e0_exclude_c0_s10 ? 16'd65535 : {{3{1'b0}}, direct_out_b1000084_c0_s27_use_e0_exclude_c0_s27});
wire [7:0] direct_out_b1000084_c0_s30_use_e0_exclude_c0_s30 = (direct_out_b1000084_c0_s6_use_e0_exclude_c0_s6 ? 8'd136 : 8'd208);
wire [8:0] direct_out_b1000084_c0_s31_use_e0_exclude_c0_s31 = (direct_out_b1000084_c0_s6_use_e0_exclude_c0_s6 ? 9'd204 : 9'd312);
wire [9:0] direct_out_b1000084_c0_s32_use_e0_exclude_c0_s32 = (direct_out_b1000084_c0_s6_use_e0_exclude_c0_s6 ? 10'd340 : 10'd520);
wire [9:0] direct_out_b1000084_c0_s33_use_e0_exclude_c0_s33 = (direct_out_b1000084_c0_s6_use_e0_exclude_c0_s6 ? 10'd408 : 10'd624);
wire [9:0] direct_out_b1000084_c0_s34_use_e0_exclude_c0_s34 = (direct_out_b1000084_c0_s6_use_e0_exclude_c0_s6 ? 10'd476 : 10'd728);
wire [7:0] direct_out_b1000084_c0_s35_use_e0_exclude_c0_s35 = (direct_out_b1000084_c0_s6_use_e0_exclude_c0_s6 ? 8'd136 : 8'd209);
wire [7:0] direct_out_b1000084_c0_s36_use_e0_exclude_c0_s36 = (direct_out_b1000084_c0_s10_use_e0_exclude_c0_s10 ? direct_out_b1000084_c0_s30_use_e0_exclude_c0_s30 : direct_out_b1000084_c0_s35_use_e0_exclude_c0_s35);
wire [8:0] direct_out_b1000084_c0_s37_use_e0_exclude_c0_s37 = (direct_out_b1000084_c0_s6_use_e0_exclude_c0_s6 ? 9'd204 : 9'd313);
wire [8:0] direct_out_b1000084_c0_s38_use_e0_exclude_c0_s38 = (direct_out_b1000084_c0_s10_use_e0_exclude_c0_s10 ? direct_out_b1000084_c0_s31_use_e0_exclude_c0_s31 : direct_out_b1000084_c0_s37_use_e0_exclude_c0_s37);
wire [9:0] direct_out_b1000084_c0_s39_use_e0_exclude_c0_s39 = (direct_out_b1000084_c0_s6_use_e0_exclude_c0_s6 ? 10'd340 : 10'd522);
wire [9:0] direct_out_b1000084_c0_s40_use_e0_exclude_c0_s40 = (direct_out_b1000084_c0_s10_use_e0_exclude_c0_s10 ? direct_out_b1000084_c0_s32_use_e0_exclude_c0_s32 : direct_out_b1000084_c0_s39_use_e0_exclude_c0_s39);
wire [9:0] direct_out_b1000084_c0_s41_use_e0_exclude_c0_s41 = (direct_out_b1000084_c0_s6_use_e0_exclude_c0_s6 ? 10'd408 : 10'd627);
wire [9:0] direct_out_b1000084_c0_s42_use_e0_exclude_c0_s42 = (direct_out_b1000084_c0_s10_use_e0_exclude_c0_s10 ? direct_out_b1000084_c0_s33_use_e0_exclude_c0_s33 : direct_out_b1000084_c0_s41_use_e0_exclude_c0_s41);
wire [9:0] direct_out_b1000084_c0_s43_use_e0_exclude_c0_s43 = (direct_out_b1000084_c0_s6_use_e0_exclude_c0_s6 ? 10'd476 : 10'd731);
wire [9:0] direct_out_b1000084_c0_s44_use_e0_exclude_c0_s44 = (direct_out_b1000084_c0_s10_use_e0_exclude_c0_s10 ? direct_out_b1000084_c0_s34_use_e0_exclude_c0_s34 : direct_out_b1000084_c0_s43_use_e0_exclude_c0_s43);
wire [6:0] direct_out_b1000084_c0_s45_use_e0_exclude_c0_s45 = (direct_out_b1000084_c0_s6_use_e0_exclude_c0_s6 ? 7'd68 : 7'd104);
wire [12:0] direct_out_b1000084_c0_s46_use_e0_exclude_c0_s46;
wire [12:0] direct_out_b1000084_c0_s47_use_e0_exclude_c0_s47;
wire [3:0] direct_out_b1000084_c0_s48_use_e0_exclude_c0_s48;
wire [1:0] direct_out_b1000084_c0_s49_use_e0_exclude_c0_s49 = direct_out_b1000084_c0_s48_use_e0_exclude_c0_s48[1:0];
wire [12:0] direct_out_b1000084_c0_s51_use_e0_exclude_c0_s51;
wire [12:0] direct_out_b1000084_c0_s52_use_e0_exclude_c0_s52;
wire [12:0] direct_out_b1000084_c0_s53_use_e0_exclude_c0_s53;
wire [12:0] direct_out_b1000084_c0_s54_use_e0_exclude_c0_s54;
wire [12:0] direct_out_b1000084_c0_s55_use_e0_exclude_c0_s55;
wire [12:0] direct_out_b1000084_c0_s56_use_e0_exclude_c0_s56;
wire [12:0] direct_out_b1000084_c0_s57_use_e0_exclude_c0_s57;
wire [3:0] direct_out_b1000084_c0_s58_use_e0_exclude_c0_s58;
wire [27:0] direct_out_b1000084_c0_s59_use_e0_exclude_c0_s59;
wire [3:0] direct_out_b1000084_c0_s60_use_e0_exclude_c0_s60 = direct_out_b1000084_c0_s59_use_e0_exclude_c0_s59[3:0];
wire [23:0] direct_out_b1000084_c0_s61_use_e0_exclude_c0_s61;
wire [3:0] direct_out_b1000084_c0_s62_use_e0_exclude_c0_s62 = direct_out_b1000084_c0_s61_use_e0_exclude_c0_s61[3:0];
wire [19:0] direct_out_b1000084_c0_s63_use_e0_exclude_c0_s63;
wire [3:0] direct_out_b1000084_c0_s64_use_e0_exclude_c0_s64 = direct_out_b1000084_c0_s63_use_e0_exclude_c0_s63[3:0];
wire [12:0] direct_out_b1000084_c0_s65_use_e0_exclude_c0_s65;
wire [5:0] direct_out_b1000084_c0_s66_use_e0_exclude_c0_s66 = (direct_out_b1000084_c0_s3_use_e0_exclude_c0_s3 ? 6'd36 : 6'd31);
wire direct_out_b1000084_c0_s67_use_e0_exclude_c0_s67 = ($unsigned({{30{1'b0}}, direct_out_b1000084_c0_s49_use_e0_exclude_c0_s49}) == $unsigned(32'd2));
wire direct_out_b1000084_c0_s68_use_e0_exclude_c0_s68 = ($unsigned({{30{1'b0}}, direct_out_b1000084_c0_s49_use_e0_exclude_c0_s49}) == $unsigned(32'd1));
wire [5:0] direct_out_b1000084_c0_s69_use_e0_exclude_c0_s69 = (direct_out_b1000084_c0_s10_use_e0_exclude_c0_s10 ? 6'd21 : direct_out_b1000084_c0_s66_use_e0_exclude_c0_s66);
wire direct_out_b1000084_c0_s70_use_e0_exclude_c0_s70 = ($unsigned({{30{1'b0}}, direct_out_b1000084_c0_s2_use_e0_exclude_c0_s2}) == $unsigned(32'd3));
wire [4:0] direct_out_b1000084_c0_s71_use_e0_exclude_c0_s71 = (direct_out_b1000084_c0_s6_use_e0_exclude_c0_s6 ? 5'd14 : 5'd21);
wire [12:0] direct_out_b1000084_c0_s78_use_e0_exclude_c0_s78 = (direct_out_b1000084_c0_s47_use_e0_exclude_c0_s47 + 13'd8189);
wire [12:0] direct_out_b1000084_c0_s79_use_e0_exclude_c0_s79 = (direct_out_b1000084_c0_s47_use_e0_exclude_c0_s47 + 13'd3);
wire [12:0] direct_out_b1000084_c0_s80_use_e0_exclude_c0_s80 = (direct_out_b1000084_c0_s47_use_e0_exclude_c0_s47 + 13'd1);
wire [7:0] direct_out_b1000084_c0_s81_use_e0_exclude_c0_s81 = (direct_out_b1000084_c0_s67_use_e0_exclude_c0_s67 ? 8'd255 : 8'd127);
wire [8:0] direct_out_b1000084_c0_s82_use_e0_exclude_c0_s82 = (direct_out_b1000084_c0_s68_use_e0_exclude_c0_s68 ? 9'd511 : 9'd255);
wire direct_out_b1000084_c0_s83_use_e0_exclude_c0_s83 = (!(|{{30{1'b0}}, direct_out_b1000084_c0_s49_use_e0_exclude_c0_s49}));
wire [12:0] direct_out_b1000084_c0_s84_use_e0_exclude_c0_s84 = (direct_out_b1000084_c0_s46_use_e0_exclude_c0_s46 + 13'd8189);
wire [12:0] direct_out_b1000084_c0_s85_use_e0_exclude_c0_s85 = (direct_out_b1000084_c0_s46_use_e0_exclude_c0_s46 + 13'd3);
wire direct_out_b1000084_c0_s86_use_e0_exclude_c0_s86 = ($unsigned({{28{1'b0}}, direct_out_b1000084_c0_s64_use_e0_exclude_c0_s64}) == $unsigned(32'd4));
wire direct_out_b1000084_c0_s87_use_e0_exclude_c0_s87 = ($unsigned({{28{1'b0}}, direct_out_b1000084_c0_s64_use_e0_exclude_c0_s64}) != $unsigned(32'd1));
wire direct_out_b1000084_c0_s88_use_e0_exclude_c0_s88 = ($unsigned({{28{1'b0}}, direct_out_b1000084_c0_s64_use_e0_exclude_c0_s64}) == $unsigned(32'd2));
wire direct_out_b1000084_c0_s89_use_e0_exclude_c0_s89 = ($unsigned({{28{1'b0}}, direct_out_b1000084_c0_s64_use_e0_exclude_c0_s64}) == $unsigned(32'd3));
wire direct_out_b1000084_c0_s90_use_e0_exclude_c0_s90 = ($unsigned({{28{1'b0}}, direct_out_b1000084_c0_s62_use_e0_exclude_c0_s62}) == $unsigned(32'd4));
wire direct_out_b1000084_c0_s91_use_e0_exclude_c0_s91 = ($unsigned({{28{1'b0}}, direct_out_b1000084_c0_s62_use_e0_exclude_c0_s62}) != $unsigned(32'd1));
wire direct_out_b1000084_c0_s92_use_e0_exclude_c0_s92 = ($unsigned({{28{1'b0}}, direct_out_b1000084_c0_s62_use_e0_exclude_c0_s62}) == $unsigned(32'd2));
wire direct_out_b1000084_c0_s93_use_e0_exclude_c0_s93 = ($unsigned({{28{1'b0}}, direct_out_b1000084_c0_s62_use_e0_exclude_c0_s62}) == $unsigned(32'd3));
wire direct_out_b1000084_c0_s94_use_e0_exclude_c0_s94 = ($unsigned({{28{1'b0}}, direct_out_b1000084_c0_s60_use_e0_exclude_c0_s60}) == $unsigned(32'd4));
wire direct_out_b1000084_c0_s95_use_e0_exclude_c0_s95 = ($unsigned({{28{1'b0}}, direct_out_b1000084_c0_s60_use_e0_exclude_c0_s60}) != $unsigned(32'd1));
wire direct_out_b1000084_c0_s96_use_e0_exclude_c0_s96 = ($unsigned({{28{1'b0}}, direct_out_b1000084_c0_s60_use_e0_exclude_c0_s60}) == $unsigned(32'd2));
wire direct_out_b1000084_c0_s97_use_e0_exclude_c0_s97 = ($unsigned({{28{1'b0}}, direct_out_b1000084_c0_s60_use_e0_exclude_c0_s60}) == $unsigned(32'd3));
wire direct_out_b1000084_c0_s98_use_e0_exclude_c0_s98 = ($unsigned({{28{1'b0}}, direct_out_b1000084_c0_s58_use_e0_exclude_c0_s58}) == $unsigned(32'd4));
wire direct_out_b1000084_c0_s99_use_e0_exclude_c0_s99 = ($unsigned({{28{1'b0}}, direct_out_b1000084_c0_s58_use_e0_exclude_c0_s58}) != $unsigned(32'd1));
wire direct_out_b1000084_c0_s100_use_e0_exclude_c0_s100 = ($unsigned({{28{1'b0}}, direct_out_b1000084_c0_s58_use_e0_exclude_c0_s58}) == $unsigned(32'd2));
wire direct_out_b1000084_c0_s101_use_e0_exclude_c0_s101 = ($unsigned({{28{1'b0}}, direct_out_b1000084_c0_s58_use_e0_exclude_c0_s58}) == $unsigned(32'd3));
wire [13:0] direct_out_b1000084_c0_s105_use_e0_exclude_c0_s105 = (14'd1 - {{1{1'b0}}, direct_out_b1000084_c0_s65_use_e0_exclude_c0_s65});
wire [13:0] direct_out_b1000084_c0_s110_use_e0_exclude_c0_s110 = (14'd1 - {{1{1'b0}}, direct_out_b1000084_c0_s46_use_e0_exclude_c0_s46});
wire [15:0] direct_out_b1000084_c0_s111_use_e0_exclude_c0_s111 = (direct_out_b1000084_c0_s29_use_e0_exclude_c0_s29 + 16'd65535);
wire [15:0] direct_out_b1000084_c0_s112_use_e0_exclude_c0_s112 = (direct_out_b1000084_c0_s28_use_e0_exclude_c0_s28 + 16'd65535);
wire [13:0] direct_out_b1000084_c0_s113_use_e0_exclude_c0_s113 = (14'd1 - {{1{1'b0}}, direct_out_b1000084_c0_s53_use_e0_exclude_c0_s53});
wire [13:0] direct_out_b1000084_c0_s114_use_e0_exclude_c0_s114 = (14'd1 - {{1{1'b0}}, direct_out_b1000084_c0_s54_use_e0_exclude_c0_s54});
wire [13:0] direct_out_b1000084_c0_s115_use_e0_exclude_c0_s115 = (14'd1 - {{1{1'b0}}, direct_out_b1000084_c0_s52_use_e0_exclude_c0_s52});
wire [13:0] direct_out_b1000084_c0_s116_use_e0_exclude_c0_s116 = (14'd1 - {{1{1'b0}}, direct_out_b1000084_c0_s51_use_e0_exclude_c0_s51});
wire [13:0] direct_out_b1000084_c0_s117_use_e0_exclude_c0_s117 = (14'd1 - {{1{1'b0}}, direct_out_b1000084_c0_s55_use_e0_exclude_c0_s55});
wire [13:0] direct_out_b1000084_c0_s118_use_e0_exclude_c0_s118 = (14'd1 - {{1{1'b0}}, direct_out_b1000084_c0_s56_use_e0_exclude_c0_s56});
wire [13:0] direct_out_b1000084_c0_s119_use_e0_exclude_c0_s119 = (14'd1 - {{1{1'b0}}, direct_out_b1000084_c0_s57_use_e0_exclude_c0_s57});
wire [27:0] direct_out_b1000084_c0_s120_use_e0_exclude_c0_s120;
wire direct_out_b1000084_c0_s121_use_e0_exclude_c0_s121 = direct_out_b1000084_c0_s120_use_e0_exclude_c0_s120[0];
wire [31:0] direct_out_b1000084_c0_s122_use_e0_exclude_c0_s122;
wire [8:0] direct_out_b1000084_c0_s123_use_e0_exclude_c0_s123 = (direct_out_b1000084_c0_s122_use_e0_exclude_c0_s122[8:0] & 9'd256);
wire [24:0] direct_out_b1000084_c0_s124_use_e0_exclude_c0_s124;
wire direct_out_b1000084_c0_s125_use_e0_exclude_c0_s125 = direct_out_b1000084_c0_s124_use_e0_exclude_c0_s124[0];
wire [23:0] direct_out_b1000084_c0_s126_use_e0_exclude_c0_s126;
wire direct_out_b1000084_c0_s127_use_e0_exclude_c0_s127 = direct_out_b1000084_c0_s126_use_e0_exclude_c0_s126[0];
wire [22:0] direct_out_b1000084_c0_s128_use_e0_exclude_c0_s128;
wire direct_out_b1000084_c0_s129_use_e0_exclude_c0_s129 = direct_out_b1000084_c0_s128_use_e0_exclude_c0_s128[0];
wire [21:0] direct_out_b1000084_c0_s130_use_e0_exclude_c0_s130;
wire direct_out_b1000084_c0_s131_use_e0_exclude_c0_s131 = direct_out_b1000084_c0_s130_use_e0_exclude_c0_s130[0];
wire [20:0] direct_out_b1000084_c0_s132_use_e0_exclude_c0_s132;
wire direct_out_b1000084_c0_s133_use_e0_exclude_c0_s133 = direct_out_b1000084_c0_s132_use_e0_exclude_c0_s132[0];
wire [19:0] direct_out_b1000084_c0_s134_use_e0_exclude_c0_s134;
wire direct_out_b1000084_c0_s135_use_e0_exclude_c0_s135 = direct_out_b1000084_c0_s134_use_e0_exclude_c0_s134[0];
wire [18:0] direct_out_b1000084_c0_s136_use_e0_exclude_c0_s136;
wire direct_out_b1000084_c0_s137_use_e0_exclude_c0_s137 = direct_out_b1000084_c0_s136_use_e0_exclude_c0_s136[0];
wire [17:0] direct_out_b1000084_c0_s138_use_e0_exclude_c0_s138;
wire direct_out_b1000084_c0_s139_use_e0_exclude_c0_s139 = direct_out_b1000084_c0_s138_use_e0_exclude_c0_s138[0];
wire [16:0] direct_out_b1000084_c0_s140_use_e0_exclude_c0_s140;
wire direct_out_b1000084_c0_s141_use_e0_exclude_c0_s141 = direct_out_b1000084_c0_s140_use_e0_exclude_c0_s140[0];
wire [15:0] direct_out_b1000084_c0_s142_use_e0_exclude_c0_s142;
wire direct_out_b1000084_c0_s143_use_e0_exclude_c0_s143 = direct_out_b1000084_c0_s142_use_e0_exclude_c0_s142[0];
wire [14:0] direct_out_b1000084_c0_s144_use_e0_exclude_c0_s144;
wire direct_out_b1000084_c0_s145_use_e0_exclude_c0_s145 = direct_out_b1000084_c0_s144_use_e0_exclude_c0_s144[0];
wire [13:0] direct_out_b1000084_c0_s146_use_e0_exclude_c0_s146;
wire direct_out_b1000084_c0_s147_use_e0_exclude_c0_s147 = direct_out_b1000084_c0_s146_use_e0_exclude_c0_s146[0];
wire [12:0] direct_out_b1000084_c0_s148_use_e0_exclude_c0_s148;
wire direct_out_b1000084_c0_s149_use_e0_exclude_c0_s149 = direct_out_b1000084_c0_s148_use_e0_exclude_c0_s148[0];
wire [11:0] direct_out_b1000084_c0_s150_use_e0_exclude_c0_s150;
wire direct_out_b1000084_c0_s151_use_e0_exclude_c0_s151 = direct_out_b1000084_c0_s150_use_e0_exclude_c0_s150[0];
wire [10:0] direct_out_b1000084_c0_s152_use_e0_exclude_c0_s152;
wire direct_out_b1000084_c0_s153_use_e0_exclude_c0_s153 = direct_out_b1000084_c0_s152_use_e0_exclude_c0_s152[0];
wire [9:0] direct_out_b1000084_c0_s154_use_e0_exclude_c0_s154;
wire direct_out_b1000084_c0_s155_use_e0_exclude_c0_s155 = direct_out_b1000084_c0_s154_use_e0_exclude_c0_s154[0];
wire [8:0] direct_out_b1000084_c0_s156_use_e0_exclude_c0_s156;
wire direct_out_b1000084_c0_s157_use_e0_exclude_c0_s157 = direct_out_b1000084_c0_s156_use_e0_exclude_c0_s156[0];
wire [7:0] direct_out_b1000084_c0_s158_use_e0_exclude_c0_s158;
wire direct_out_b1000084_c0_s159_use_e0_exclude_c0_s159 = direct_out_b1000084_c0_s158_use_e0_exclude_c0_s158[0];
wire [6:0] direct_out_b1000084_c0_s160_use_e0_exclude_c0_s160;
wire direct_out_b1000084_c0_s161_use_e0_exclude_c0_s161 = direct_out_b1000084_c0_s160_use_e0_exclude_c0_s160[0];
wire [5:0] direct_out_b1000084_c0_s162_use_e0_exclude_c0_s162;
wire direct_out_b1000084_c0_s163_use_e0_exclude_c0_s163 = direct_out_b1000084_c0_s162_use_e0_exclude_c0_s162[0];
wire [4:0] direct_out_b1000084_c0_s164_use_e0_exclude_c0_s164;
wire direct_out_b1000084_c0_s165_use_e0_exclude_c0_s165 = direct_out_b1000084_c0_s164_use_e0_exclude_c0_s164[0];
wire [15:0] direct_out_b1000084_c0_s173_use_e0_exclude_c0_s173;
wire [4:0] direct_out_b1000084_c0_s174_use_e0_exclude_c0_s174 = (direct_out_b1000084_c0_s173_use_e0_exclude_c0_s173 >> 11);
wire [10:0] direct_out_b1000084_c0_s175_use_e0_exclude_c0_s175 = (direct_out_b1000084_c0_s173_use_e0_exclude_c0_s173 >> 5);
wire [5:0] direct_out_b1000084_c0_s176_use_e0_exclude_c0_s176 = direct_out_b1000084_c0_s175_use_e0_exclude_c0_s175[5:0];
wire [15:0] direct_out_b1000084_c0_s178_use_e0_exclude_c0_s178;
wire [4:0] direct_out_b1000084_c0_s179_use_e0_exclude_c0_s179 = (direct_out_b1000084_c0_s178_use_e0_exclude_c0_s178 >> 11);
wire [10:0] direct_out_b1000084_c0_s180_use_e0_exclude_c0_s180 = (direct_out_b1000084_c0_s178_use_e0_exclude_c0_s178 >> 5);
wire [5:0] direct_out_b1000084_c0_s181_use_e0_exclude_c0_s181 = direct_out_b1000084_c0_s180_use_e0_exclude_c0_s180[5:0];
wire [15:0] direct_out_b1000084_c0_s183_use_e0_exclude_c0_s183;
wire [4:0] direct_out_b1000084_c0_s184_use_e0_exclude_c0_s184 = (direct_out_b1000084_c0_s183_use_e0_exclude_c0_s183 >> 11);
wire [10:0] direct_out_b1000084_c0_s185_use_e0_exclude_c0_s185 = (direct_out_b1000084_c0_s183_use_e0_exclude_c0_s183 >> 5);
wire [5:0] direct_out_b1000084_c0_s186_use_e0_exclude_c0_s186 = direct_out_b1000084_c0_s185_use_e0_exclude_c0_s185[5:0];
wire [15:0] direct_out_b1000084_c0_s188_use_e0_exclude_c0_s188;
wire [4:0] direct_out_b1000084_c0_s189_use_e0_exclude_c0_s189 = (direct_out_b1000084_c0_s188_use_e0_exclude_c0_s188 >> 11);
wire [10:0] direct_out_b1000084_c0_s190_use_e0_exclude_c0_s190 = (direct_out_b1000084_c0_s188_use_e0_exclude_c0_s188 >> 5);
wire [5:0] direct_out_b1000084_c0_s191_use_e0_exclude_c0_s191 = direct_out_b1000084_c0_s190_use_e0_exclude_c0_s190[5:0];
wire blk1000085_r0_live = blk1000085_r0_token_q;
wire [6:0] initial_r4360_read;
wire [6:0] direct_out_b1000085_c0_s0_use_e0_exclude_c0_s0 = (initial_r4360_read + 7'd1);
wire [31:0] initial_r4355_read;
wire [31:0] direct_out_b1000085_c0_s1_use_e0_exclude_c0_s1;
wire direct_out_b1000085_c0_s2_use_e0_exclude_c0_s2 = ($unsigned(direct_out_b1000085_c0_s1_use_e0_exclude_c0_s1) < $unsigned(initial_r4355_read));
wire [31:0] initial_r4356_read;
wire [31:0] direct_out_b1000085_c0_s3_use_e0_exclude_c0_s3 = (initial_r4356_read + {{31{1'b0}}, direct_out_b1000085_c0_s2_use_e0_exclude_c0_s2});
wire blk1000085_c0_branch_use_e0 = ($unsigned({{25{1'b0}}, direct_out_b1000085_c0_s0_use_e0_exclude_c0_s0}) == $unsigned(32'd68));
wire blk1000086_r0_live = blk1000086_r0_token_q;
wire blk1000086_r0_c0_commit = (blk1000086_r0_live & stream_pin_endpoint1_available);
wire [1:0] blk1000086_commit = {1'd0, blk1000086_r0_c0_commit};
wire direct_out_b1000086_c0_s0_use_e0_exclude_c0_s0 = ($unsigned({{25{1'b0}}, initial_r4360_read}) == $unsigned(32'd67));
wire [4:0] direct_out_b1000086_c0_s1_use_e0_exclude_c0_s1 = (direct_out_b1000086_c0_s0_use_e0_exclude_c0_s0 ? 5'd8 : 5'd16);
wire [15:0] direct_out_b1000086_c0_s2_use_e0_exclude_c0_s2 = (direct_out_b1000086_c0_s0_use_e0_exclude_c0_s0 ? 16'd30720 : 16'd61440);
wire [30:0] direct_out_b1000086_c0_s3_use_e0_exclude_c0_s3 = ({{15{1'b0}}, direct_out_b1000086_c0_s2_use_e0_exclude_c0_s2} | 31'd1082130432);
wire [31:0] direct_out_b1000086_c0_s4_use_e0_exclude_c0_s4 = {{1{1'b0}}, direct_out_b1000086_c0_s3_use_e0_exclude_c0_s3};
wire [3:0] direct_out_b1000086_c0_s5_use_e0_exclude_c0_s5 = (direct_out_b1000086_c0_s1_use_e0_exclude_c0_s1[3:0] + 4'd15);
wire [3:0] direct_out_b1000086_c0_s6_use_e0_exclude_c0_s6 = initial_r4360_read[3:0];
wire [31:0] direct_out_b1000086_c0_s9_use_e0_exclude_c0_s9 = {{28{1'b0}}, direct_out_b1000086_c0_s6_use_e0_exclude_c0_s6};
wire blk1000087_r0_live = blk1000087_r0_token_q;
wire blk1000087_r0_c0_active = (blk1000087_r0_live & (!scalar_stage_r0[0]));
wire blk1000087_r0_c1_active = (blk1000087_r0_live & ($unsigned({{63{1'b0}}, scalar_stage_r0[0]}) == $unsigned(64'd1)));
wire blk1000087_r0_c2_active = (blk1000087_r0_live & ($unsigned({{63{1'b0}}, scalar_stage_r0[0]}) == $unsigned(64'd2)));
wire [2:0] blk1000087_commit = {blk1000087_r0_c2_active, blk1000087_r0_c1_active, blk1000087_r0_c0_active};
wire [31:0] initial_r4364_read;
wire [31:0] direct_out_b1000087_c0_s0_use_e0_exclude_c0_s0;
wire [31:0] direct_out_b1000087_c0_s1_use_e0_exclude_c0_s1;
wire [31:0] direct_out_b1000087_c0_s2_use_e0_exclude_c0_s2;
wire [31:0] direct_out_b1000087_c0_s3_use_e0_exclude_c0_s3;
wire [31:0] direct_out_b1000087_c0_s4_use_e0_exclude_c0_s4;
wire [31:0] direct_out_b1000087_c0_s5_use_e0_exclude_c0_s5;
wire [31:0] direct_out_b1000087_c0_s6_use_e0_exclude_c0_s6;
wire [31:0] direct_out_b1000087_c0_s7_use_e0_exclude_c0_s7;
wire [31:0] direct_out_b1000087_c0_s8_use_e0_exclude_c0_s8;
wire [31:0] direct_out_b1000087_c0_s9_use_e0_exclude_c0_s9;
wire [31:0] direct_out_b1000087_c0_s10_use_e0_exclude_c0_s10;
wire [31:0] direct_out_b1000087_c0_s11_use_e0_exclude_c0_s11;
wire direct_out_b1000087_c0_s12_use_e0_exclude_c0_s12;
wire [31:0] direct_out_b1000087_c0_s13_use_e0_exclude_c0_s13 = (direct_out_b1000087_c0_s12_use_e0_exclude_c0_s12 ? direct_out_b1000087_c0_s0_use_e0_exclude_c0_s0 : direct_out_b1000087_c0_s6_use_e0_exclude_c0_s6);
wire direct_out_b1000087_c0_s14_use_e0_exclude_c0_s14;
wire [31:0] direct_out_b1000087_c0_s15_use_e0_exclude_c0_s15 = (direct_out_b1000087_c0_s14_use_e0_exclude_c0_s14 ? direct_out_b1000087_c0_s1_use_e0_exclude_c0_s1 : direct_out_b1000087_c0_s7_use_e0_exclude_c0_s7);
wire direct_out_b1000087_c0_s16_use_e0_exclude_c0_s16;
wire [31:0] direct_out_b1000087_c0_s17_use_e0_exclude_c0_s17 = (direct_out_b1000087_c0_s16_use_e0_exclude_c0_s16 ? direct_out_b1000087_c0_s2_use_e0_exclude_c0_s2 : direct_out_b1000087_c0_s8_use_e0_exclude_c0_s8);
wire direct_out_b1000087_c0_s18_use_e0_exclude_c0_s18;
wire [31:0] direct_out_b1000087_c0_s19_use_e0_exclude_c0_s19 = (direct_out_b1000087_c0_s18_use_e0_exclude_c0_s18 ? direct_out_b1000087_c0_s3_use_e0_exclude_c0_s3 : direct_out_b1000087_c0_s9_use_e0_exclude_c0_s9);
wire direct_out_b1000087_c0_s20_use_e0_exclude_c0_s20;
wire [31:0] direct_out_b1000087_c0_s21_use_e0_exclude_c0_s21 = (direct_out_b1000087_c0_s20_use_e0_exclude_c0_s20 ? direct_out_b1000087_c0_s4_use_e0_exclude_c0_s4 : direct_out_b1000087_c0_s10_use_e0_exclude_c0_s10);
wire direct_out_b1000087_c0_s22_use_e0_exclude_c0_s22;
wire [31:0] direct_out_b1000087_c0_s23_use_e0_exclude_c0_s23 = (direct_out_b1000087_c0_s22_use_e0_exclude_c0_s22 ? direct_out_b1000087_c0_s5_use_e0_exclude_c0_s5 : direct_out_b1000087_c0_s11_use_e0_exclude_c0_s11);
wire [31:0] direct_out_b1000087_c0_s24_use_e0_exclude_c0_s24 = (initial_r4364_read + 32'd4294966656);
wire direct_out_b1000087_c0_s25_use_e0_exclude_c0_s25;
wire direct_out_b1000087_c0_s26_use_e0_exclude_c0_s26;
wire direct_out_b1000087_c0_s27_use_e0_exclude_c0_s27 = (direct_out_b1000087_c0_s26_use_e0_exclude_c0_s26 & direct_out_b1000087_c0_s25_use_e0_exclude_c0_s25);
wire direct_out_b1000087_c0_s28_use_e0_exclude_c0_s28 = ($unsigned(direct_out_b1000087_c0_s13_use_e0_exclude_c0_s13) < $unsigned(32'd6));
wire direct_out_b1000087_c0_s29_use_e0_exclude_c0_s29 = ($unsigned(direct_out_b1000087_c0_s13_use_e0_exclude_c0_s13) < $unsigned(32'd5));
wire direct_out_b1000087_c0_s30_use_e0_exclude_c0_s30 = ($unsigned(direct_out_b1000087_c0_s15_use_e0_exclude_c0_s15) < $unsigned(32'd6));
wire direct_out_b1000087_c0_s31_use_e0_exclude_c0_s31 = ($unsigned(direct_out_b1000087_c0_s15_use_e0_exclude_c0_s15) < $unsigned(32'd5));
wire direct_out_b1000087_c0_s32_use_e0_exclude_c0_s32 = ($unsigned(direct_out_b1000087_c0_s17_use_e0_exclude_c0_s17) < $unsigned(32'd6));
wire direct_out_b1000087_c0_s33_use_e0_exclude_c0_s33 = ($unsigned(direct_out_b1000087_c0_s17_use_e0_exclude_c0_s17) < $unsigned(32'd5));
wire direct_out_b1000087_c0_s34_use_e0_exclude_c0_s34 = ($unsigned(direct_out_b1000087_c0_s19_use_e0_exclude_c0_s19) < $unsigned(32'd6));
wire direct_out_b1000087_c0_s35_use_e0_exclude_c0_s35 = ($unsigned(direct_out_b1000087_c0_s19_use_e0_exclude_c0_s19) < $unsigned(32'd5));
wire direct_out_b1000087_c0_s36_use_e0_exclude_c0_s36 = ($unsigned(direct_out_b1000087_c0_s21_use_e0_exclude_c0_s21) < $unsigned(32'd7));
wire direct_out_b1000087_c0_s37_use_e0_exclude_c0_s37 = ($unsigned(direct_out_b1000087_c0_s21_use_e0_exclude_c0_s21) < $unsigned(32'd6));
wire direct_out_b1000087_c0_s38_use_e0_exclude_c0_s38 = ($unsigned(direct_out_b1000087_c0_s23_use_e0_exclude_c0_s23) < $unsigned(32'd7));
wire direct_out_b1000087_c0_s39_use_e0_exclude_c0_s39 = ($unsigned(direct_out_b1000087_c0_s23_use_e0_exclude_c0_s23) < $unsigned(32'd6));
wire direct_out_b1000087_c0_s40_use_e0_exclude_c0_s40;
wire [31:0] direct_out_b1000087_c0_s41_use_e0_exclude_c0_s41 = (32'd5 - direct_out_b1000087_c0_s13_use_e0_exclude_c0_s13);
wire [31:0] direct_out_b1000087_c0_s42_use_e0_exclude_c0_s42 = (32'd4 - direct_out_b1000087_c0_s13_use_e0_exclude_c0_s13);
wire direct_out_b1000087_c0_s43_use_e0_exclude_c0_s43;
wire [31:0] direct_out_b1000087_c0_s44_use_e0_exclude_c0_s44 = (32'd5 - direct_out_b1000087_c0_s15_use_e0_exclude_c0_s15);
wire [31:0] direct_out_b1000087_c0_s45_use_e0_exclude_c0_s45 = (32'd4 - direct_out_b1000087_c0_s15_use_e0_exclude_c0_s15);
wire direct_out_b1000087_c0_s46_use_e0_exclude_c0_s46;
wire [31:0] direct_out_b1000087_c0_s47_use_e0_exclude_c0_s47 = (32'd5 - direct_out_b1000087_c0_s17_use_e0_exclude_c0_s17);
wire [31:0] direct_out_b1000087_c0_s48_use_e0_exclude_c0_s48 = (32'd4 - direct_out_b1000087_c0_s17_use_e0_exclude_c0_s17);
wire direct_out_b1000087_c0_s49_use_e0_exclude_c0_s49;
wire [31:0] direct_out_b1000087_c0_s50_use_e0_exclude_c0_s50 = (32'd5 - direct_out_b1000087_c0_s19_use_e0_exclude_c0_s19);
wire [31:0] direct_out_b1000087_c0_s51_use_e0_exclude_c0_s51 = (32'd4 - direct_out_b1000087_c0_s19_use_e0_exclude_c0_s19);
wire direct_out_b1000087_c0_s52_use_e0_exclude_c0_s52;
wire [31:0] direct_out_b1000087_c0_s53_use_e0_exclude_c0_s53 = (32'd6 - direct_out_b1000087_c0_s21_use_e0_exclude_c0_s21);
wire [31:0] direct_out_b1000087_c0_s54_use_e0_exclude_c0_s54 = (32'd5 - direct_out_b1000087_c0_s21_use_e0_exclude_c0_s21);
wire direct_out_b1000087_c0_s55_use_e0_exclude_c0_s55;
wire [31:0] direct_out_b1000087_c0_s56_use_e0_exclude_c0_s56 = (32'd6 - direct_out_b1000087_c0_s23_use_e0_exclude_c0_s23);
wire [31:0] direct_out_b1000087_c0_s57_use_e0_exclude_c0_s57 = (32'd5 - direct_out_b1000087_c0_s23_use_e0_exclude_c0_s23);
wire direct_out_b1000087_c0_s58_use_e0_exclude_c0_s58 = (direct_out_b1000087_c0_s40_use_e0_exclude_c0_s40 & direct_out_b1000087_c0_s28_use_e0_exclude_c0_s28);
wire direct_out_b1000087_c0_s59_use_e0_exclude_c0_s59 = (direct_out_b1000087_c0_s40_use_e0_exclude_c0_s40 & direct_out_b1000087_c0_s29_use_e0_exclude_c0_s29);
wire direct_out_b1000087_c0_s60_use_e0_exclude_c0_s60 = (direct_out_b1000087_c0_s43_use_e0_exclude_c0_s43 & direct_out_b1000087_c0_s30_use_e0_exclude_c0_s30);
wire direct_out_b1000087_c0_s61_use_e0_exclude_c0_s61 = (direct_out_b1000087_c0_s43_use_e0_exclude_c0_s43 & direct_out_b1000087_c0_s31_use_e0_exclude_c0_s31);
wire direct_out_b1000087_c0_s62_use_e0_exclude_c0_s62 = (direct_out_b1000087_c0_s46_use_e0_exclude_c0_s46 & direct_out_b1000087_c0_s32_use_e0_exclude_c0_s32);
wire direct_out_b1000087_c0_s63_use_e0_exclude_c0_s63 = (direct_out_b1000087_c0_s46_use_e0_exclude_c0_s46 & direct_out_b1000087_c0_s33_use_e0_exclude_c0_s33);
wire direct_out_b1000087_c0_s64_use_e0_exclude_c0_s64 = (direct_out_b1000087_c0_s49_use_e0_exclude_c0_s49 & direct_out_b1000087_c0_s34_use_e0_exclude_c0_s34);
wire direct_out_b1000087_c0_s65_use_e0_exclude_c0_s65 = (direct_out_b1000087_c0_s49_use_e0_exclude_c0_s49 & direct_out_b1000087_c0_s35_use_e0_exclude_c0_s35);
wire direct_out_b1000087_c0_s66_use_e0_exclude_c0_s66 = (direct_out_b1000087_c0_s52_use_e0_exclude_c0_s52 & direct_out_b1000087_c0_s36_use_e0_exclude_c0_s36);
wire direct_out_b1000087_c0_s67_use_e0_exclude_c0_s67 = (direct_out_b1000087_c0_s52_use_e0_exclude_c0_s52 & direct_out_b1000087_c0_s37_use_e0_exclude_c0_s37);
wire direct_out_b1000087_c0_s68_use_e0_exclude_c0_s68 = (direct_out_b1000087_c0_s55_use_e0_exclude_c0_s55 & direct_out_b1000087_c0_s38_use_e0_exclude_c0_s38);
wire direct_out_b1000087_c0_s69_use_e0_exclude_c0_s69 = (direct_out_b1000087_c0_s55_use_e0_exclude_c0_s55 & direct_out_b1000087_c0_s39_use_e0_exclude_c0_s39);
wire [31:0] direct_out_b1000087_c0_s70_use_e0_exclude_c0_s70 = (direct_out_b1000087_c0_s58_use_e0_exclude_c0_s58 ? direct_out_b1000087_c0_s41_use_e0_exclude_c0_s41 : 32'd0);
wire [31:0] direct_out_b1000087_c0_s71_use_e0_exclude_c0_s71 = (direct_out_b1000087_c0_s59_use_e0_exclude_c0_s59 ? direct_out_b1000087_c0_s42_use_e0_exclude_c0_s42 : 32'd0);
wire [31:0] direct_out_b1000087_c0_s72_use_e0_exclude_c0_s72 = (direct_out_b1000087_c0_s60_use_e0_exclude_c0_s60 ? direct_out_b1000087_c0_s44_use_e0_exclude_c0_s44 : 32'd0);
wire [31:0] direct_out_b1000087_c0_s73_use_e0_exclude_c0_s73 = (direct_out_b1000087_c0_s61_use_e0_exclude_c0_s61 ? direct_out_b1000087_c0_s45_use_e0_exclude_c0_s45 : 32'd0);
wire [31:0] direct_out_b1000087_c0_s74_use_e0_exclude_c0_s74 = (direct_out_b1000087_c0_s62_use_e0_exclude_c0_s62 ? direct_out_b1000087_c0_s47_use_e0_exclude_c0_s47 : 32'd0);
wire [31:0] direct_out_b1000087_c0_s75_use_e0_exclude_c0_s75 = (direct_out_b1000087_c0_s63_use_e0_exclude_c0_s63 ? direct_out_b1000087_c0_s48_use_e0_exclude_c0_s48 : 32'd0);
wire [31:0] direct_out_b1000087_c0_s76_use_e0_exclude_c0_s76 = (direct_out_b1000087_c0_s64_use_e0_exclude_c0_s64 ? direct_out_b1000087_c0_s50_use_e0_exclude_c0_s50 : 32'd0);
wire [31:0] direct_out_b1000087_c0_s77_use_e0_exclude_c0_s77 = (direct_out_b1000087_c0_s65_use_e0_exclude_c0_s65 ? direct_out_b1000087_c0_s51_use_e0_exclude_c0_s51 : 32'd0);
wire [31:0] direct_out_b1000087_c0_s78_use_e0_exclude_c0_s78 = (direct_out_b1000087_c0_s66_use_e0_exclude_c0_s66 ? direct_out_b1000087_c0_s53_use_e0_exclude_c0_s53 : 32'd0);
wire [31:0] direct_out_b1000087_c0_s79_use_e0_exclude_c0_s79 = (direct_out_b1000087_c0_s67_use_e0_exclude_c0_s67 ? direct_out_b1000087_c0_s54_use_e0_exclude_c0_s54 : 32'd0);
wire [31:0] direct_out_b1000087_c0_s80_use_e0_exclude_c0_s80 = (direct_out_b1000087_c0_s68_use_e0_exclude_c0_s68 ? direct_out_b1000087_c0_s56_use_e0_exclude_c0_s56 : 32'd0);
wire [31:0] direct_out_b1000087_c0_s81_use_e0_exclude_c0_s81 = (direct_out_b1000087_c0_s69_use_e0_exclude_c0_s69 ? direct_out_b1000087_c0_s57_use_e0_exclude_c0_s57 : 32'd0);
wire direct_out_b1000087_c0_s82_use_e0_exclude_c0_s82 = ($unsigned(direct_out_b1000087_c0_s24_use_e0_exclude_c0_s24) < $unsigned(32'd256));
wire direct_out_b1000087_c0_s83_use_e0_exclude_c0_s83;
wire [29:0] direct_out_b1000087_c0_s84_use_e0_exclude_c0_s84 = (direct_out_b1000087_c0_s24_use_e0_exclude_c0_s24 >> 2);
wire [29:0] direct_out_b1000087_c0_s85_use_e0_exclude_c0_s85 = (direct_out_b1000087_c0_s83_use_e0_exclude_c0_s83 ? direct_out_b1000087_c0_s84_use_e0_exclude_c0_s84 : 30'd0);
wire [31:0] direct_out_b1000087_c0_s86_use_e0_exclude_c0_s86 = (initial_r4364_read + 32'd4294966662);
wire [31:0] initial_r4365_read;
wire [15:0] direct_out_b1000087_c0_s87_use_e0_exclude_c0_s87 = (initial_r4365_read >> 16);
wire [31:0] direct_out_b1000087_c0_s88_use_e0_exclude_c0_s88 = (initial_r4364_read + 32'd4294967277);
wire [31:0] direct_out_b1000087_c0_s89_use_e0_exclude_c0_s89 = (initial_r4364_read + 32'd4294967282);
wire [31:0] direct_out_b1000087_c0_s90_use_e0_exclude_c0_s90 = (initial_r4364_read + 32'd4294967286);
wire [31:0] direct_out_b1000087_c0_s91_use_e0_exclude_c0_s91 = (initial_r4364_read + 32'd4294967280);
wire [31:0] direct_out_b1000087_c0_s92_use_e0_exclude_c0_s92 = (initial_r4364_read + 32'd4294967278);
wire [31:0] direct_out_b1000087_c0_s93_use_e0_exclude_c0_s93;
wire [31:0] direct_out_b1000087_c0_s95_use_e0_exclude_c0_s95;
wire [31:0] direct_out_b1000087_c0_s97_use_e0_exclude_c0_s97;
wire [31:0] direct_out_b1000087_c0_s99_use_e0_exclude_c0_s99;
wire [31:0] direct_out_b1000087_c0_s101_use_e0_exclude_c0_s101;
wire [31:0] direct_out_b1000087_c0_s103_use_e0_exclude_c0_s103;
wire [31:0] direct_out_b1000087_c0_s105_use_e0_exclude_c0_s105;
wire [31:0] direct_out_b1000087_c0_s107_use_e0_exclude_c0_s107;
wire [31:0] direct_out_b1000087_c0_s109_use_e0_exclude_c0_s109;
wire [31:0] direct_out_b1000087_c0_s111_use_e0_exclude_c0_s111;
wire [31:0] direct_out_b1000087_c0_s113_use_e0_exclude_c0_s113;
wire [31:0] direct_out_b1000087_c0_s115_use_e0_exclude_c0_s115;
wire [31:0] direct_out_b1000087_c0_s117_use_e0_exclude_c0_s117 = ({{4{(($signed(initial_r4364_read[27:0]) < 28'sd0) ? 1'b1 : 1'b0)}}, initial_r4364_read[27:0]} << 4);
wire [13:0] direct_out_b1000087_c0_s118_use_e0_exclude_c0_s118 = (direct_out_b1000087_c0_s117_use_e0_exclude_c0_s117[13:0] & 14'd16128);
wire direct_out_b1000087_c0_s119_use_e0_exclude_c0_s119;
wire [2:0] direct_out_b1000087_c0_s120_use_e0_exclude_c0_s120 = (initial_r4364_read[2:0] & 3'd4);
wire direct_out_b1000087_c0_s121_use_e0_exclude_c0_s121;
wire direct_out_b1000087_c0_s122_use_e0_exclude_c0_s122 = (direct_out_b1000087_c0_s121_use_e0_exclude_c0_s121 | direct_out_b1000087_c0_s119_use_e0_exclude_c0_s119);
wire direct_out_b1000087_c0_s123_use_e0_exclude_c0_s123;
wire direct_out_b1000087_c0_s124_use_e0_exclude_c0_s124;
wire direct_out_b1000087_c0_s125_use_e0_exclude_c0_s125;
wire direct_out_b1000087_c0_s126_use_e0_exclude_c0_s126 = (direct_out_b1000087_c0_s125_use_e0_exclude_c0_s125 | direct_out_b1000087_c0_s123_use_e0_exclude_c0_s123);
wire direct_out_b1000087_c0_s127_use_e0_exclude_c0_s127;
wire direct_out_b1000087_c0_s128_use_e0_exclude_c0_s128 = (direct_out_b1000087_c0_s127_use_e0_exclude_c0_s127 | direct_out_b1000087_c0_s124_use_e0_exclude_c0_s124);
wire [13:0] direct_out_b1000087_c0_s129_use_e0_exclude_c0_s129 = (initial_r4364_read[13:0] & 14'd16368);
wire direct_out_b1000087_c0_s130_use_e0_exclude_c0_s130 = (direct_out_b1000087_c0_s126_use_e0_exclude_c0_s126 | direct_out_b1000087_c0_s122_use_e0_exclude_c0_s122);
wire [3:0] direct_out_b1000087_c0_s131_use_e0_exclude_c0_s131 = initial_r4364_read[3:0];
wire direct_out_b1000087_c0_s132_use_e0_exclude_c0_s132;
wire direct_out_b1000087_c0_s133_use_e0_exclude_c0_s133 = (direct_out_b1000087_c0_s132_use_e0_exclude_c0_s132 | direct_out_b1000087_c0_s128_use_e0_exclude_c0_s128);
wire direct_out_b1000087_c0_s134_use_e0_exclude_c0_s134 = (direct_out_b1000087_c0_s133_use_e0_exclude_c0_s133 | direct_out_b1000087_c0_s130_use_e0_exclude_c0_s130);
wire direct_out_b1000087_c0_s135_use_e0_exclude_c0_s135;
wire direct_out_b1000087_c0_s136_use_e0_exclude_c0_s136 = (direct_out_b1000087_c0_s132_use_e0_exclude_c0_s132 | direct_out_b1000087_c0_s135_use_e0_exclude_c0_s135);
wire direct_out_b1000087_c0_s137_use_e0_exclude_c0_s137;
wire direct_out_b1000087_c0_s138_use_e0_exclude_c0_s138;
wire direct_out_b1000087_c0_s139_use_e0_exclude_c0_s139 = (direct_out_b1000087_c0_s138_use_e0_exclude_c0_s138 | direct_out_b1000087_c0_s137_use_e0_exclude_c0_s137);
wire direct_out_b1000087_c0_s140_use_e0_exclude_c0_s140 = (!direct_out_b1000087_c0_s134_use_e0_exclude_c0_s134);
wire direct_out_b1000087_c0_s141_use_e0_exclude_c0_s141 = (direct_out_b1000087_c0_s27_use_e0_exclude_c0_s27 & direct_out_b1000087_c0_s139_use_e0_exclude_c0_s139);
wire direct_out_b1000087_c0_s142_use_e0_exclude_c0_s142 = ($unsigned(initial_r4364_read) == $unsigned(32'd901));
wire direct_out_b1000087_c0_s143_use_e0_exclude_c0_s143;
wire direct_out_b1000087_c0_s144_use_e0_exclude_c0_s144 = (direct_out_b1000087_c0_s143_use_e0_exclude_c0_s143 & direct_out_b1000087_c0_s27_use_e0_exclude_c0_s27);
wire [31:0] initial_r4366_read;
wire direct_out_b1000087_c0_s145_use_e0_exclude_c0_s145 = (!(|initial_r4366_read));
wire direct_out_b1000087_c0_s146_use_e0_exclude_c0_s146 = (direct_out_b1000087_c0_s145_use_e0_exclude_c0_s145 & direct_out_b1000087_c0_s140_use_e0_exclude_c0_s140);
wire direct_out_b1000087_c0_s147_use_e0_exclude_c0_s147 = ($unsigned(initial_r4364_read) == $unsigned(32'd634));
wire direct_out_b1000087_c0_s148_use_e0_exclude_c0_s148 = (direct_out_b1000087_c0_s147_use_e0_exclude_c0_s147 | direct_out_b1000087_c0_s142_use_e0_exclude_c0_s142);
wire direct_out_b1000087_c0_s149_use_e0_exclude_c0_s149;
wire direct_out_b1000087_c0_s150_use_e0_exclude_c0_s150 = (direct_out_b1000087_c0_s149_use_e0_exclude_c0_s149 & direct_out_b1000087_c0_s27_use_e0_exclude_c0_s27);
wire direct_out_b1000087_c0_s151_use_e0_exclude_c0_s151;
wire direct_out_b1000087_c0_s152_use_e0_exclude_c0_s152 = ($unsigned(direct_out_b1000087_c0_s86_use_e0_exclude_c0_s86) < $unsigned(32'd268));
wire direct_out_b1000087_c0_s153_use_e0_exclude_c0_s153 = (!(|{{29{1'b0}}, direct_out_b1000087_c0_s120_use_e0_exclude_c0_s120}));
wire [31:0] direct_out_b1000087_c0_s154_use_e0_exclude_c0_s154;
wire [14:0] direct_out_b1000087_c0_s156_use_e0_exclude_c0_s156 = ({{1{1'b0}}, direct_out_b1000087_c0_s118_use_e0_exclude_c0_s118} - {{1{1'b0}}, direct_out_b1000087_c0_s129_use_e0_exclude_c0_s129});
wire [31:0] direct_out_b1000087_c0_s157_use_e0_exclude_c0_s157 = (direct_out_b1000087_c0_s27_use_e0_exclude_c0_s27 ? direct_out_b1000087_c0_s154_use_e0_exclude_c0_s154 : 32'd0);
wire direct_out_b1000087_c0_s158_use_e0_exclude_c0_s158 = (direct_out_b1000087_c0_s27_use_e0_exclude_c0_s27 & direct_out_b1000087_c0_s134_use_e0_exclude_c0_s134);
wire direct_out_b1000087_c0_s159_use_e0_exclude_c0_s159 = (direct_out_b1000087_c0_s132_use_e0_exclude_c0_s132 & direct_out_b1000087_c0_s25_use_e0_exclude_c0_s25);
wire direct_out_b1000087_c0_s160_use_e0_exclude_c0_s160 = (direct_out_b1000087_c0_s27_use_e0_exclude_c0_s27 & direct_out_b1000087_c0_s151_use_e0_exclude_c0_s151);
wire direct_out_b1000087_c0_s161_use_e0_exclude_c0_s161 = (direct_out_b1000087_c0_s27_use_e0_exclude_c0_s27 & direct_out_b1000087_c0_s146_use_e0_exclude_c0_s146);
wire [7:0] direct_out_b1000087_c0_s162_use_e0_exclude_c0_s162;
wire direct_out_b1000087_c0_s163_use_e0_exclude_c0_s163;
wire direct_out_b1000087_c0_s164_use_e0_exclude_c0_s164;
wire direct_out_b1000087_c0_s165_use_e0_exclude_c0_s165 = (direct_out_b1000087_c0_s164_use_e0_exclude_c0_s164 | direct_out_b1000087_c0_s163_use_e0_exclude_c0_s163);
wire direct_out_b1000087_c0_s166_use_e0_exclude_c0_s166;
wire direct_out_b1000087_c0_s167_use_e0_exclude_c0_s167 = (direct_out_b1000087_c0_s166_use_e0_exclude_c0_s166 & direct_out_b1000087_c0_s144_use_e0_exclude_c0_s144);
wire [5:0] direct_out_b1000087_c0_s168_use_e0_exclude_c0_s168 = (direct_out_b1000087_c0_s162_use_e0_exclude_c0_s162 >> 2);
wire [30:0] direct_out_b1000087_c0_s172_use_e0_exclude_c0_s172;
wire [31:0] direct_out_b1000087_c0_s173_use_e0_exclude_c0_s173 = ({{7{1'b0}}, direct_out_b1000087_c0_s172_use_e0_exclude_c0_s172[24:0]} << 7);
wire [12:0] direct_out_b1000087_c0_s174_use_e0_exclude_c0_s174 = (direct_out_b1000087_c0_s173_use_e0_exclude_c0_s173[12:0] & 13'd8064);
wire direct_out_b1000087_c0_s200_use_e0_exclude_c0_s200 = ($unsigned(direct_out_b1000087_c0_s88_use_e0_exclude_c0_s88) < $unsigned(32'd9));
wire direct_out_b1000087_c0_s201_use_e0_exclude_c0_s201 = ($unsigned(direct_out_b1000087_c0_s89_use_e0_exclude_c0_s89) < $unsigned(32'd18));
wire direct_out_b1000087_c0_s202_use_e0_exclude_c0_s202 = ($unsigned(direct_out_b1000087_c0_s90_use_e0_exclude_c0_s90) < $unsigned(32'd26));
wire direct_out_b1000087_c0_s203_use_e0_exclude_c0_s203 = ($unsigned(direct_out_b1000087_c0_s91_use_e0_exclude_c0_s91) < $unsigned(32'd15));
wire direct_out_b1000087_c0_s204_use_e0_exclude_c0_s204 = ($unsigned(direct_out_b1000087_c0_s92_use_e0_exclude_c0_s92) < $unsigned(32'd10));
wire [10:0] direct_out_b1000087_c0_s205_use_e0_exclude_c0_s205 = ({{3{1'b0}}, direct_out_b1000087_c0_s162_use_e0_exclude_c0_s162} << 3);
wire [4:0] direct_out_b1000087_c0_s206_use_e0_exclude_c0_s206 = (direct_out_b1000087_c0_s205_use_e0_exclude_c0_s205[4:0] & 5'd24);
wire direct_out_b1000087_c0_s212_use_e0_exclude_c0_s212 = (!(|{{28{1'b0}}, direct_out_b1000087_c0_s131_use_e0_exclude_c0_s131}));
wire direct_out_b1000087_c0_s213_use_e0_exclude_c0_s213 = ($unsigned({{28{1'b0}}, direct_out_b1000087_c0_s131_use_e0_exclude_c0_s131}) == $unsigned(32'd15));
wire direct_out_b1000087_c0_s214_use_e0_exclude_c0_s214 = ($unsigned({{28{1'b0}}, direct_out_b1000087_c0_s131_use_e0_exclude_c0_s131}) < $unsigned(32'd3));
wire direct_out_b1000087_c0_s215_use_e0_exclude_c0_s215 = ($unsigned(32'd13) < $unsigned({{28{1'b0}}, direct_out_b1000087_c0_s131_use_e0_exclude_c0_s131}));
wire [31:0] direct_out_b1000087_c0_s216_use_e0_exclude_c0_s216 = (direct_out_b1000087_c0_s93_use_e0_exclude_c0_s93 + 32'd1);
wire [31:0] direct_out_b1000087_c0_s217_use_e0_exclude_c0_s217 = (direct_out_b1000087_c0_s95_use_e0_exclude_c0_s95 + 32'd1);
wire [31:0] direct_out_b1000087_c0_s218_use_e0_exclude_c0_s218 = (direct_out_b1000087_c0_s97_use_e0_exclude_c0_s97 + 32'd1);
wire [31:0] direct_out_b1000087_c0_s219_use_e0_exclude_c0_s219 = (direct_out_b1000087_c0_s99_use_e0_exclude_c0_s99 + 32'd1);
wire [31:0] direct_out_b1000087_c0_s220_use_e0_exclude_c0_s220 = (direct_out_b1000087_c0_s101_use_e0_exclude_c0_s101 + 32'd1);
wire [31:0] direct_out_b1000087_c0_s221_use_e0_exclude_c0_s221 = (direct_out_b1000087_c0_s103_use_e0_exclude_c0_s103 + 32'd1);
wire [31:0] direct_out_b1000087_c0_s222_use_e0_exclude_c0_s222 = (direct_out_b1000087_c0_s105_use_e0_exclude_c0_s105 + 32'd1);
wire [31:0] direct_out_b1000087_c0_s223_use_e0_exclude_c0_s223 = (direct_out_b1000087_c0_s107_use_e0_exclude_c0_s107 + 32'd1);
wire [31:0] direct_out_b1000087_c0_s224_use_e0_exclude_c0_s224 = (direct_out_b1000087_c0_s109_use_e0_exclude_c0_s109 + 32'd1);
wire [31:0] direct_out_b1000087_c0_s225_use_e0_exclude_c0_s225 = (direct_out_b1000087_c0_s111_use_e0_exclude_c0_s111 + 32'd1);
wire [31:0] direct_out_b1000087_c0_s226_use_e0_exclude_c0_s226 = (direct_out_b1000087_c0_s113_use_e0_exclude_c0_s113 + 32'd1);
wire [31:0] direct_out_b1000087_c0_s227_use_e0_exclude_c0_s227 = (direct_out_b1000087_c0_s115_use_e0_exclude_c0_s115 + 32'd1);
wire [1:0] direct_out_b1000087_c0_s228_use_e0_exclude_c0_s228 = (direct_out_b1000087_c0_s206_use_e0_exclude_c0_s206 >> 3);
wire direct_out_b1000087_c0_s229_use_e0_exclude_c0_s229 = direct_out_b1000087_c0_s228_use_e0_exclude_c0_s228[0];
wire direct_out_b1000087_c0_s230_use_e0_exclude_c0_s230 = (direct_out_b1000087_c0_s206_use_e0_exclude_c0_s206 >> 4);
wire [30:0] initial_r4367_read;
wire direct_out_b1000087_c0_s233_use_e0_exclude_c0_s233 = ($unsigned(initial_r4364_read) < $unsigned(32'd46));
wire [4:0] captured_output_b87_child0_out1_e1_w5;
wire [10:0] blk1000088_admission_next_use_e0 = ((blk1000088_admission_started_q ? blk1000088_admission_index_q : 11'd0) + 11'd2);
wire blk1000088_admission_last_use_e0 = (!($unsigned(blk1000088_admission_next_use_e0) < $unsigned(11'd1920)));
wire blk1000088_admission_first = blk1000088_admission_first_q;
wire blk1000088_r0_preparation;
wire blk1000088_r0_admit;
wire blk1000088_r0_drain_last = blk1000088_token_last_token_s5;
wire blk1000088_r0_live = blk1000088_r0_token_q;
wire blk1000088_r0_c1_active = (blk1000088_r0_live & (((blk1000088_valid_q >> 3'd0) & 1'b1) != 1'b0));
wire blk1000088_r0_c2_active = (blk1000088_r0_live & (((blk1000088_valid_q >> 3'd1) & 1'b1) != 1'b0));
wire blk1000088_r0_c3_active = (blk1000088_r0_live & (((blk1000088_valid_q >> 3'd2) & 1'b1) != 1'b0));
wire blk1000088_r0_c4_active = (blk1000088_r0_live & (((blk1000088_valid_q >> 3'd3) & 1'b1) != 1'b0));
wire blk1000088_r0_c5_active = (blk1000088_r0_live & (((blk1000088_valid_q >> 3'd4) & 1'b1) != 1'b0));
wire blk1000088_r0_c6_active = (blk1000088_r0_live & (((blk1000088_valid_q >> 3'd5) & 1'b1) != 1'b0));
wire blk1000088_r0_c7_active = (blk1000088_r0_live & (((blk1000088_valid_q >> 3'd6) & 1'b1) != 1'b0));
wire blk1000088_r0_c0_selected = (blk1000088_r0_admit & blk1000088_r0_live);
wire blk1000088_r0_c1_selected = (blk1000088_r0_c1_active & blk1000088_r0_live);
wire blk1000088_r0_c2_selected = (blk1000088_r0_c2_active & blk1000088_r0_live);
wire blk1000088_r0_c3_selected = (blk1000088_r0_c3_active & blk1000088_r0_live);
wire blk1000088_r0_c4_selected = (blk1000088_r0_c4_active & blk1000088_r0_live);
wire blk1000088_r0_c5_selected = (blk1000088_r0_c5_active & blk1000088_r0_live);
wire blk1000088_r0_c6_selected = (blk1000088_r0_c6_active & blk1000088_r0_live);
wire blk1000088_r0_c7_selected = (blk1000088_r0_c7_active & blk1000088_r0_live);
wire [7:0] blk1000088_commit = {blk1000088_r0_c7_selected, blk1000088_r0_c6_selected, blk1000088_r0_c5_selected, blk1000088_r0_c4_selected, blk1000088_r0_c3_selected, blk1000088_r0_c2_selected, blk1000088_r0_c1_selected, blk1000088_r0_c0_selected};
wire [31:0] direct_out_b1000088_c0_s1_use_e0_exclude_c0_s1;
wire [15:0] direct_out_b1000088_c0_s2_use_e0_exclude_c0_s2 = (direct_out_b1000088_c0_s1_use_e0_exclude_c0_s1 >> 16);
wire [13:0] direct_out_b1000088_c0_s3_use_e0_exclude_c0_s3;
wire [13:0] direct_out_b1000088_c0_s4_use_e0_exclude_c0_s4;
wire [13:0] direct_out_b1000088_c0_s5_use_e0_exclude_c0_s5;
wire [13:0] direct_out_b1000088_c0_s6_use_e0_exclude_c0_s6;
wire [13:0] direct_out_b1000088_c0_s7_use_e0_exclude_c0_s7;
wire [13:0] direct_out_b1000088_c0_s8_use_e0_exclude_c0_s8;
wire [13:0] direct_out_b1000088_c0_s9_use_e0_exclude_c0_s9;
wire [8:0] direct_out_b1000088_c0_s12_use_e0_exclude_c0_s12;
wire [8:0] direct_out_b1000088_c0_s13_use_e0_exclude_c0_s13;
wire direct_out_b1000088_c0_s14_use_e0_exclude_c0_s14 = direct_out_b1000088_c0_s12_use_e0_exclude_c0_s12[0];
wire direct_out_b1000088_c0_s15_use_e0_exclude_c0_s15 = direct_out_b1000088_c0_s13_use_e0_exclude_c0_s13[0];
wire [10:0] direct_out_b1000088_c0_s16_use_e0_exclude_c0_s16;
wire direct_out_b1000088_c0_s17_use_e0_exclude_c0_s17 = (!direct_out_b1000088_c0_s14_use_e0_exclude_c0_s14);
wire direct_out_b1000088_c0_s18_use_e0_exclude_c0_s18 = (!direct_out_b1000088_c0_s15_use_e0_exclude_c0_s15);
wire [13:0] direct_out_b1000088_c0_s19_use_e0_exclude_c0_s19;
wire direct_out_b1000088_c0_s23_use_e0_exclude_c0_s23 = (!(|{{18{(($signed(direct_out_b1000088_c0_s3_use_e0_exclude_c0_s3) < 14'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s3_use_e0_exclude_c0_s3}));
wire direct_out_b1000088_c0_s24_use_e0_exclude_c0_s24 = (!(|{{18{(($signed(direct_out_b1000088_c0_s5_use_e0_exclude_c0_s5) < 14'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s5_use_e0_exclude_c0_s5}));
wire direct_out_b1000088_c0_s25_use_e0_exclude_c0_s25 = (!(|{{18{(($signed(direct_out_b1000088_c0_s4_use_e0_exclude_c0_s4) < 14'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s4_use_e0_exclude_c0_s4}));
wire direct_out_b1000088_c0_s26_use_e0_exclude_c0_s26 = (!(|{{18{(($signed(direct_out_b1000088_c0_s6_use_e0_exclude_c0_s6) < 14'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s6_use_e0_exclude_c0_s6}));
wire [13:0] direct_out_b1000088_c0_s27_use_e0_exclude_c0_s27;
wire direct_out_b1000088_c0_s28_use_e0_exclude_c0_s28 = (direct_out_b1000088_c0_s24_use_e0_exclude_c0_s24 | direct_out_b1000088_c0_s23_use_e0_exclude_c0_s23);
wire direct_out_b1000088_c0_s29_use_e0_exclude_c0_s29 = (direct_out_b1000088_c0_s26_use_e0_exclude_c0_s26 | direct_out_b1000088_c0_s25_use_e0_exclude_c0_s25);
wire direct_out_b1000088_c0_s30_use_e0_exclude_c0_s30;
wire direct_out_b1000088_c0_s31_use_e0_exclude_c0_s31;
wire direct_out_b1000088_c0_s32_use_e0_exclude_c0_s32 = (direct_out_b1000088_c0_s31_use_e0_exclude_c0_s31 | direct_out_b1000088_c0_s30_use_e0_exclude_c0_s30);
wire direct_out_b1000088_c0_s33_use_e0_exclude_c0_s33;
wire direct_out_b1000088_c0_s34_use_e0_exclude_c0_s34;
wire direct_out_b1000088_c0_s35_use_e0_exclude_c0_s35 = (direct_out_b1000088_c0_s34_use_e0_exclude_c0_s34 | direct_out_b1000088_c0_s33_use_e0_exclude_c0_s33);
wire direct_out_b1000088_c0_s36_use_e0_exclude_c0_s36 = (!(|{{18{(($signed(direct_out_b1000088_c0_s8_use_e0_exclude_c0_s8) < 14'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s8_use_e0_exclude_c0_s8}));
wire direct_out_b1000088_c0_s37_use_e0_exclude_c0_s37 = (!(|{{18{(($signed(direct_out_b1000088_c0_s7_use_e0_exclude_c0_s7) < 14'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s7_use_e0_exclude_c0_s7}));
wire direct_out_b1000088_c0_s38_use_e0_exclude_c0_s38 = (!(|{{18{(($signed(direct_out_b1000088_c0_s9_use_e0_exclude_c0_s9) < 14'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s9_use_e0_exclude_c0_s9}));
wire direct_out_b1000088_c0_s39_use_e0_exclude_c0_s39 = (direct_out_b1000088_c0_s36_use_e0_exclude_c0_s36 | direct_out_b1000088_c0_s28_use_e0_exclude_c0_s28);
wire direct_out_b1000088_c0_s40_use_e0_exclude_c0_s40 = (direct_out_b1000088_c0_s38_use_e0_exclude_c0_s38 | direct_out_b1000088_c0_s37_use_e0_exclude_c0_s37);
wire direct_out_b1000088_c0_s41_use_e0_exclude_c0_s41;
wire direct_out_b1000088_c0_s42_use_e0_exclude_c0_s42 = (direct_out_b1000088_c0_s41_use_e0_exclude_c0_s41 | direct_out_b1000088_c0_s32_use_e0_exclude_c0_s32);
wire direct_out_b1000088_c0_s43_use_e0_exclude_c0_s43;
wire direct_out_b1000088_c0_s44_use_e0_exclude_c0_s44;
wire direct_out_b1000088_c0_s45_use_e0_exclude_c0_s45 = (direct_out_b1000088_c0_s44_use_e0_exclude_c0_s44 | direct_out_b1000088_c0_s43_use_e0_exclude_c0_s43);
wire direct_out_b1000088_c0_s46_use_e0_exclude_c0_s46;
wire direct_out_b1000088_c0_s47_use_e0_exclude_c0_s47 = (direct_out_b1000088_c0_s46_use_e0_exclude_c0_s46 | direct_out_b1000088_c0_s35_use_e0_exclude_c0_s35);
wire direct_out_b1000088_c0_s49_use_e0_exclude_c0_s49;
wire direct_out_b1000088_c0_s50_use_e0_exclude_c0_s50 = (direct_out_b1000088_c0_s49_use_e0_exclude_c0_s49 | direct_out_b1000088_c0_s29_use_e0_exclude_c0_s29);
wire direct_out_b1000088_c0_s52_use_e0_exclude_c0_s52;
wire direct_out_b1000088_c0_s53_use_e0_exclude_c0_s53;
wire direct_out_b1000088_c0_s54_use_e0_exclude_c0_s54 = (direct_out_b1000088_c0_s45_use_e0_exclude_c0_s45 | direct_out_b1000088_c0_s42_use_e0_exclude_c0_s42);
wire direct_out_b1000088_c0_s55_use_e0_exclude_c0_s55 = (direct_out_b1000088_c0_s40_use_e0_exclude_c0_s40 | direct_out_b1000088_c0_s39_use_e0_exclude_c0_s39);
wire direct_out_b1000088_c0_s56_use_e0_exclude_c0_s56 = (direct_out_b1000088_c0_s52_use_e0_exclude_c0_s52 | direct_out_b1000088_c0_s47_use_e0_exclude_c0_s47);
wire direct_out_b1000088_c0_s57_use_e0_exclude_c0_s57 = (direct_out_b1000088_c0_s53_use_e0_exclude_c0_s53 | direct_out_b1000088_c0_s50_use_e0_exclude_c0_s50);
wire direct_out_b1000088_c0_s58_use_e0_exclude_c0_s58;
wire direct_out_b1000088_c0_s59_use_e0_exclude_c0_s59 = (direct_out_b1000088_c0_s56_use_e0_exclude_c0_s56 | direct_out_b1000088_c0_s54_use_e0_exclude_c0_s54);
wire direct_out_b1000088_c0_s60_use_e0_exclude_c0_s60 = (direct_out_b1000088_c0_s57_use_e0_exclude_c0_s57 | direct_out_b1000088_c0_s55_use_e0_exclude_c0_s55);
wire direct_out_b1000088_c0_s61_use_e0_exclude_c0_s61;
wire direct_out_b1000088_c0_s62_use_e0_exclude_c0_s62 = (!(|{{18{(($signed(direct_out_b1000088_c0_s19_use_e0_exclude_c0_s19) < 14'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s19_use_e0_exclude_c0_s19}));
wire direct_out_b1000088_c0_s63_use_e0_exclude_c0_s63;
wire direct_out_b1000088_c0_s64_use_e0_exclude_c0_s64 = (direct_out_b1000088_c0_s63_use_e0_exclude_c0_s63 & direct_out_b1000088_c0_s61_use_e0_exclude_c0_s61);
wire direct_out_b1000088_c0_s65_use_e0_exclude_c0_s65;
wire direct_out_b1000088_c0_s66_use_e0_exclude_c0_s66 = (direct_out_b1000088_c0_s65_use_e0_exclude_c0_s65 & direct_out_b1000088_c0_s58_use_e0_exclude_c0_s58);
wire direct_out_b1000088_c0_s69_use_e0_exclude_c0_s69;
wire direct_out_b1000088_c0_s70_use_e0_exclude_c0_s70;
wire direct_out_b1000088_c0_s71_use_e0_exclude_c0_s71 = (direct_out_b1000088_c0_s70_use_e0_exclude_c0_s70 & direct_out_b1000088_c0_s69_use_e0_exclude_c0_s69);
wire direct_out_b1000088_c0_s75_use_e0_exclude_c0_s75;
wire direct_out_b1000088_c0_s76_use_e0_exclude_c0_s76;
wire direct_out_b1000088_c0_s77_use_e0_exclude_c0_s77;
wire direct_out_b1000088_c0_s78_use_e0_exclude_c0_s78;
wire direct_out_b1000088_c0_s79_use_e0_exclude_c0_s79 = (direct_out_b1000088_c0_s77_use_e0_exclude_c0_s77 | direct_out_b1000088_c0_s75_use_e0_exclude_c0_s75);
wire direct_out_b1000088_c0_s80_use_e0_exclude_c0_s80 = (direct_out_b1000088_c0_s78_use_e0_exclude_c0_s78 | direct_out_b1000088_c0_s76_use_e0_exclude_c0_s76);
wire direct_out_b1000088_c0_s82_use_e0_exclude_c0_s82 = (direct_out_b1000088_c0_s71_use_e0_exclude_c0_s71 & direct_out_b1000088_c0_s79_use_e0_exclude_c0_s79);
wire direct_out_b1000088_c0_s83_use_e0_exclude_c0_s83 = (direct_out_b1000088_c0_s71_use_e0_exclude_c0_s71 & direct_out_b1000088_c0_s80_use_e0_exclude_c0_s80);
wire [31:0] direct_out_b1000088_c0_s84_use_e0_exclude_c0_s84;
wire [12:0] direct_out_b1000088_c0_s87_use_e0_exclude_c0_s87;
wire direct_out_b1000088_c0_s88_use_e0_exclude_c0_s88 = (!(|{{18{(($signed(direct_out_b1000088_c0_s27_use_e0_exclude_c0_s27) < 14'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s27_use_e0_exclude_c0_s27}));
wire [12:0] direct_out_b1000088_c0_s90_use_e0_exclude_c0_s90;
wire direct_out_b1000088_c0_s91_use_e0_exclude_c0_s91;
wire direct_out_b1000088_c0_s93_use_e0_exclude_c0_s93;
wire direct_out_b1000088_c0_s94_use_e0_exclude_c0_s94 = (direct_out_b1000088_c0_s93_use_e0_exclude_c0_s93 | direct_out_b1000088_c0_s91_use_e0_exclude_c0_s91);
wire direct_out_b1000088_c0_s95_use_e0_exclude_c0_s95;
wire direct_out_b1000088_c0_s96_use_e0_exclude_c0_s96 = (direct_out_b1000088_c0_s95_use_e0_exclude_c0_s95 | direct_out_b1000088_c0_s88_use_e0_exclude_c0_s88);
wire direct_out_b1000088_c0_s98_use_e0_exclude_c0_s98;
wire direct_out_b1000088_c0_s99_use_e0_exclude_c0_s99;
wire direct_out_b1000088_c0_s100_use_e0_exclude_c0_s100;
wire direct_out_b1000088_c0_s101_use_e0_exclude_c0_s101;
wire direct_out_b1000088_c0_s102_use_e0_exclude_c0_s102 = (direct_out_b1000088_c0_s69_use_e0_exclude_c0_s69 & direct_out_b1000088_c0_s99_use_e0_exclude_c0_s99);
wire direct_out_b1000088_c0_s103_use_e0_exclude_c0_s103 = (direct_out_b1000088_c0_s69_use_e0_exclude_c0_s69 & direct_out_b1000088_c0_s101_use_e0_exclude_c0_s101);
wire direct_out_b1000088_c0_s105_use_e0_exclude_c0_s105;
wire direct_out_b1000088_c0_s106_use_e0_exclude_c0_s106 = (direct_out_b1000088_c0_s105_use_e0_exclude_c0_s105 & direct_out_b1000088_c0_s98_use_e0_exclude_c0_s98);
wire direct_out_b1000088_c0_s107_use_e0_exclude_c0_s107 = (direct_out_b1000088_c0_s105_use_e0_exclude_c0_s105 & direct_out_b1000088_c0_s100_use_e0_exclude_c0_s100);
wire [1:0] direct_out_b1000088_c0_s108_use_e0_exclude_c0_s108;
wire direct_out_b1000088_c0_s109_use_e0_exclude_c0_s109;
wire direct_out_b1000088_c0_s110_use_e0_exclude_c0_s110;
wire direct_out_b1000088_c0_s111_use_e0_exclude_c0_s111;
wire direct_out_b1000088_c0_s112_use_e0_exclude_c0_s112;
wire direct_out_b1000088_c0_s113_use_e0_exclude_c0_s113 = (direct_out_b1000088_c0_s106_use_e0_exclude_c0_s106 | direct_out_b1000088_c0_s109_use_e0_exclude_c0_s109);
wire direct_out_b1000088_c0_s114_use_e0_exclude_c0_s114 = (direct_out_b1000088_c0_s102_use_e0_exclude_c0_s102 | direct_out_b1000088_c0_s110_use_e0_exclude_c0_s110);
wire direct_out_b1000088_c0_s115_use_e0_exclude_c0_s115 = (direct_out_b1000088_c0_s107_use_e0_exclude_c0_s107 | direct_out_b1000088_c0_s111_use_e0_exclude_c0_s111);
wire direct_out_b1000088_c0_s116_use_e0_exclude_c0_s116 = (direct_out_b1000088_c0_s103_use_e0_exclude_c0_s103 | direct_out_b1000088_c0_s112_use_e0_exclude_c0_s112);
wire direct_out_b1000088_c0_s118_use_e0_exclude_c0_s118 = (direct_out_b1000088_c0_s115_use_e0_exclude_c0_s115 | direct_out_b1000088_c0_s113_use_e0_exclude_c0_s113);
wire direct_out_b1000088_c0_s119_use_e0_exclude_c0_s119 = (direct_out_b1000088_c0_s116_use_e0_exclude_c0_s116 | direct_out_b1000088_c0_s114_use_e0_exclude_c0_s114);
wire direct_out_b1000088_c0_s120_use_e0_exclude_c0_s120;
wire direct_out_b1000088_c0_s121_use_e0_exclude_c0_s121;
wire direct_out_b1000088_c0_s122_use_e0_exclude_c0_s122 = (direct_out_b1000088_c0_s121_use_e0_exclude_c0_s121 & direct_out_b1000088_c0_s120_use_e0_exclude_c0_s120);
wire direct_out_b1000088_c0_s123_use_e0_exclude_c0_s123;
wire direct_out_b1000088_c0_s124_use_e0_exclude_c0_s124 = (direct_out_b1000088_c0_s123_use_e0_exclude_c0_s123 & direct_out_b1000088_c0_s120_use_e0_exclude_c0_s120);
wire direct_out_b1000088_c0_s125_use_e0_exclude_c0_s125 = ($unsigned(direct_out_b1000088_c0_s84_use_e0_exclude_c0_s84) < $unsigned(32'd100663295));
wire [26:0] direct_out_b1000088_c0_s126_use_e0_exclude_c0_s126 = (direct_out_b1000088_c0_s125_use_e0_exclude_c0_s125 ? direct_out_b1000088_c0_s84_use_e0_exclude_c0_s84[26:0] : 27'd100663295);
wire direct_out_b1000088_c0_s127_use_e0_exclude_c0_s127;
wire direct_out_b1000088_c0_s128_use_e0_exclude_c0_s128 = (!(|{{30{1'b0}}, direct_out_b1000088_c0_s108_use_e0_exclude_c0_s108}));
wire direct_out_b1000088_c0_s129_use_e0_exclude_c0_s129 = (direct_out_b1000088_c0_s128_use_e0_exclude_c0_s128 & direct_out_b1000088_c0_s127_use_e0_exclude_c0_s127);
wire direct_out_b1000088_c0_s131_use_e0_exclude_c0_s131;
wire direct_out_b1000088_c0_s132_use_e0_exclude_c0_s132;
wire direct_out_b1000088_c0_s133_use_e0_exclude_c0_s133;
wire direct_out_b1000088_c0_s134_use_e0_exclude_c0_s134 = (direct_out_b1000088_c0_s133_use_e0_exclude_c0_s133 | direct_out_b1000088_c0_s131_use_e0_exclude_c0_s131);
wire direct_out_b1000088_c0_s135_use_e0_exclude_c0_s135;
wire direct_out_b1000088_c0_s136_use_e0_exclude_c0_s136 = (direct_out_b1000088_c0_s135_use_e0_exclude_c0_s135 | direct_out_b1000088_c0_s132_use_e0_exclude_c0_s132);
wire direct_out_b1000088_c0_s137_use_e0_exclude_c0_s137;
wire direct_out_b1000088_c0_s138_use_e0_exclude_c0_s138;
wire [26:0] direct_out_b1000088_c0_s139_use_e0_exclude_c0_s139;
wire [16:0] direct_out_b1000088_c0_s140_use_e0_exclude_c0_s140 = (direct_out_b1000088_c0_s139_use_e0_exclude_c0_s139[16:0] & 17'd65536);
wire [16:0] direct_out_b1000088_c0_s141_use_e0_exclude_c0_s141 = (direct_out_b1000088_c0_s126_use_e0_exclude_c0_s126[16:0] & 17'd65536);
wire direct_out_b1000088_c0_s142_use_e0_exclude_c0_s142 = (direct_out_b1000088_c0_s134_use_e0_exclude_c0_s134 & direct_out_b1000088_c0_s137_use_e0_exclude_c0_s137);
wire direct_out_b1000088_c0_s143_use_e0_exclude_c0_s143 = (direct_out_b1000088_c0_s136_use_e0_exclude_c0_s136 & direct_out_b1000088_c0_s137_use_e0_exclude_c0_s137);
wire direct_out_b1000088_c0_s144_use_e0_exclude_c0_s144 = (direct_out_b1000088_c0_s128_use_e0_exclude_c0_s128 & direct_out_b1000088_c0_s138_use_e0_exclude_c0_s138);
wire direct_out_b1000088_c0_s145_use_e0_exclude_c0_s145 = (direct_out_b1000088_c0_s144_use_e0_exclude_c0_s144 | direct_out_b1000088_c0_s142_use_e0_exclude_c0_s142);
wire direct_out_b1000088_c0_s146_use_e0_exclude_c0_s146 = (direct_out_b1000088_c0_s144_use_e0_exclude_c0_s144 | direct_out_b1000088_c0_s143_use_e0_exclude_c0_s143);
wire direct_out_b1000088_c0_s147_use_e0_exclude_c0_s147;
wire direct_out_b1000088_c0_s148_use_e0_exclude_c0_s148 = (!(|{{19{(($signed(direct_out_b1000088_c0_s87_use_e0_exclude_c0_s87) < 13'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s87_use_e0_exclude_c0_s87}));
wire direct_out_b1000088_c0_s149_use_e0_exclude_c0_s149 = (direct_out_b1000088_c0_s148_use_e0_exclude_c0_s148 & direct_out_b1000088_c0_s147_use_e0_exclude_c0_s147);
wire direct_out_b1000088_c0_s150_use_e0_exclude_c0_s150;
wire direct_out_b1000088_c0_s151_use_e0_exclude_c0_s151 = (direct_out_b1000088_c0_s150_use_e0_exclude_c0_s150 & direct_out_b1000088_c0_s147_use_e0_exclude_c0_s147);
wire direct_out_b1000088_c0_s152_use_e0_exclude_c0_s152;
wire direct_out_b1000088_c0_s153_use_e0_exclude_c0_s153 = (!(|{{19{(($signed(direct_out_b1000088_c0_s90_use_e0_exclude_c0_s90) < 13'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s90_use_e0_exclude_c0_s90}));
wire direct_out_b1000088_c0_s154_use_e0_exclude_c0_s154 = (direct_out_b1000088_c0_s153_use_e0_exclude_c0_s153 & direct_out_b1000088_c0_s152_use_e0_exclude_c0_s152);
wire direct_out_b1000088_c0_s155_use_e0_exclude_c0_s155;
wire direct_out_b1000088_c0_s156_use_e0_exclude_c0_s156 = (direct_out_b1000088_c0_s155_use_e0_exclude_c0_s155 & direct_out_b1000088_c0_s152_use_e0_exclude_c0_s152);
wire direct_out_b1000088_c0_s157_use_e0_exclude_c0_s157 = (!(|{{15{1'b0}}, direct_out_b1000088_c0_s140_use_e0_exclude_c0_s140}));
wire direct_out_b1000088_c0_s158_use_e0_exclude_c0_s158 = (!(|{{15{1'b0}}, direct_out_b1000088_c0_s141_use_e0_exclude_c0_s141}));
wire [2:0] direct_out_b1000088_c0_s159_use_e0_exclude_c0_s159 = direct_out_b1000088_c0_s16_use_e0_exclude_c0_s16[2:0];
wire [3:0] direct_out_b1000088_c0_s160_use_e0_exclude_c0_s160 = direct_out_b1000088_c0_s16_use_e0_exclude_c0_s16[3:0];
wire [2:0] direct_out_b1000088_c0_s161_use_e0_exclude_c0_s161;
wire [3:0] direct_out_b1000088_c0_s162_use_e0_exclude_c0_s162;
wire direct_out_b1000088_c0_s164_use_e0_exclude_c0_s164 = ($unsigned({{29{1'b0}}, direct_out_b1000088_c0_s161_use_e0_exclude_c0_s161}) < $unsigned(32'd5));
wire direct_out_b1000088_c0_s165_use_e0_exclude_c0_s165 = ($unsigned({{28{1'b0}}, direct_out_b1000088_c0_s162_use_e0_exclude_c0_s162}) == $unsigned(32'd12));
wire direct_out_b1000088_c0_s166_use_e0_exclude_c0_s166 = ($unsigned({{29{1'b0}}, direct_out_b1000088_c0_s159_use_e0_exclude_c0_s159}) < $unsigned(32'd5));
wire direct_out_b1000088_c0_s167_use_e0_exclude_c0_s167 = ($unsigned({{28{1'b0}}, direct_out_b1000088_c0_s160_use_e0_exclude_c0_s160}) == $unsigned(32'd11));
wire direct_out_b1000088_c0_s168_use_e0_exclude_c0_s168 = ($unsigned({{28{1'b0}}, direct_out_b1000088_c0_s162_use_e0_exclude_c0_s162}) < $unsigned(32'd8));
wire direct_out_b1000088_c0_s169_use_e0_exclude_c0_s169 = ($unsigned({{28{1'b0}}, direct_out_b1000088_c0_s160_use_e0_exclude_c0_s160}) < $unsigned(32'd8));
wire direct_out_b1000088_c0_s170_use_e0_exclude_c0_s170 = (direct_out_b1000088_c0_s168_use_e0_exclude_c0_s168 | direct_out_b1000088_c0_s165_use_e0_exclude_c0_s165);
wire direct_out_b1000088_c0_s171_use_e0_exclude_c0_s171 = (direct_out_b1000088_c0_s169_use_e0_exclude_c0_s169 | direct_out_b1000088_c0_s167_use_e0_exclude_c0_s167);
wire direct_out_b1000088_c0_s172_use_e0_exclude_c0_s172 = (!(|{{29{1'b0}}, direct_out_b1000088_c0_s161_use_e0_exclude_c0_s161}));
wire direct_out_b1000088_c0_s173_use_e0_exclude_c0_s173 = ($unsigned({{29{1'b0}}, direct_out_b1000088_c0_s159_use_e0_exclude_c0_s159}) == $unsigned(32'd1));
wire [31:0] direct_out_b1000088_c0_s195_use_e0_exclude_c0_s195;
wire [31:0] direct_out_b1000088_c0_s196_use_e0_exclude_c0_s196;
wire [31:0] direct_out_b1000088_c0_s197_use_e0_exclude_c0_s197;
wire [31:0] direct_out_b1000088_c0_s198_use_e0_exclude_c0_s198;
wire [31:0] direct_out_b1000088_c0_s199_use_e0_exclude_c0_s199;
wire [31:0] direct_out_b1000088_c0_s200_use_e0_exclude_c0_s200;
wire [31:0] direct_out_b1000088_c0_s201_use_e0_exclude_c0_s201;
wire [31:0] direct_out_b1000088_c0_s202_use_e0_exclude_c0_s202;
wire [31:0] direct_out_b1000088_c0_s203_use_e0_exclude_c0_s203;
wire [31:0] direct_out_b1000088_c0_s204_use_e0_exclude_c0_s204;
wire [31:0] direct_out_b1000088_c0_s205_use_e0_exclude_c0_s205;
wire [31:0] direct_out_b1000088_c0_s206_use_e0_exclude_c0_s206;
wire [31:0] direct_out_b1000088_c0_s208_use_e0_exclude_c0_s208;
wire [31:0] direct_out_b1000088_c0_s213_use_e0_exclude_c0_s213;
wire [31:0] direct_out_b1000088_c0_s214_use_e0_exclude_c0_s214;
wire [31:0] direct_out_b1000088_c0_s217_use_e0_exclude_c0_s217;
wire [31:0] direct_out_b1000088_c0_s218_use_e0_exclude_c0_s218;
wire [31:0] direct_out_b1000088_c0_s219_use_e0_exclude_c0_s219;
wire [31:0] direct_out_b1000088_c0_s220_use_e0_exclude_c0_s220;
wire [31:0] direct_out_b1000088_c0_s221_use_e0_exclude_c0_s221;
wire [31:0] direct_out_b1000088_c0_s223_use_e0_exclude_c0_s223;
wire [31:0] direct_out_b1000088_c0_s224_use_e0_exclude_c0_s224;
wire [31:0] direct_out_b1000088_c0_s225_use_e0_exclude_c0_s225;
wire [31:0] direct_out_b1000088_c0_s226_use_e0_exclude_c0_s226;
wire [2:0] direct_out_b1000088_c0_s229_use_e0_exclude_c0_s229 = (direct_out_b1000088_c0_s161_use_e0_exclude_c0_s161 ^ 3'd6);
wire [1:0] direct_out_b1000088_c0_s231_use_e0_exclude_c0_s231 = (direct_out_b1000088_c0_s229_use_e0_exclude_c0_s229 >> 1);
wire direct_out_b1000088_c0_s232_use_e0_exclude_c0_s232 = direct_out_b1000088_c0_s231_use_e0_exclude_c0_s231[0];
wire [11:0] direct_out_b1000088_c0_s233_use_e0_exclude_c0_s233;
wire [11:0] direct_out_b1000088_c0_s234_use_e0_exclude_c0_s234;
wire [11:0] direct_out_b1000088_c0_s235_use_e0_exclude_c0_s235;
wire [11:0] direct_out_b1000088_c0_s236_use_e0_exclude_c0_s236;
wire direct_out_b1000088_c0_s237_use_e0_exclude_c0_s237 = (!(|direct_out_b1000088_c0_s195_use_e0_exclude_c0_s195));
wire direct_out_b1000088_c0_s238_use_e0_exclude_c0_s238 = (!(|direct_out_b1000088_c0_s198_use_e0_exclude_c0_s198));
wire direct_out_b1000088_c0_s239_use_e0_exclude_c0_s239 = (!(|direct_out_b1000088_c0_s197_use_e0_exclude_c0_s197));
wire direct_out_b1000088_c0_s240_use_e0_exclude_c0_s240 = (!(|direct_out_b1000088_c0_s196_use_e0_exclude_c0_s196));
wire direct_out_b1000088_c0_s242_use_e0_exclude_c0_s242 = (!(|direct_out_b1000088_c0_s201_use_e0_exclude_c0_s201));
wire direct_out_b1000088_c0_s243_use_e0_exclude_c0_s243 = (!(|direct_out_b1000088_c0_s200_use_e0_exclude_c0_s200));
wire direct_out_b1000088_c0_s244_use_e0_exclude_c0_s244 = (!(|direct_out_b1000088_c0_s199_use_e0_exclude_c0_s199));
wire direct_out_b1000088_c0_s245_use_e0_exclude_c0_s245 = (direct_out_b1000088_c0_s240_use_e0_exclude_c0_s240 | direct_out_b1000088_c0_s237_use_e0_exclude_c0_s237);
wire direct_out_b1000088_c0_s246_use_e0_exclude_c0_s246 = (!(|direct_out_b1000088_c0_s202_use_e0_exclude_c0_s202));
wire direct_out_b1000088_c0_s247_use_e0_exclude_c0_s247 = (direct_out_b1000088_c0_s242_use_e0_exclude_c0_s242 | direct_out_b1000088_c0_s238_use_e0_exclude_c0_s238);
wire direct_out_b1000088_c0_s248_use_e0_exclude_c0_s248 = (direct_out_b1000088_c0_s243_use_e0_exclude_c0_s243 | direct_out_b1000088_c0_s239_use_e0_exclude_c0_s239);
wire direct_out_b1000088_c0_s249_use_e0_exclude_c0_s249 = (direct_out_b1000088_c0_s246_use_e0_exclude_c0_s246 | direct_out_b1000088_c0_s244_use_e0_exclude_c0_s244);
wire [12:0] direct_out_b1000088_c0_s250_use_e0_exclude_c0_s250;
wire direct_out_b1000088_c0_s252_use_e0_exclude_c0_s252;
wire [2:0] direct_out_b1000088_c0_s253_use_e0_exclude_c0_s253 = (direct_out_b1000088_c0_s232_use_e0_exclude_c0_s232 ? 3'd4 : 3'd1);
wire [6:0] direct_out_b1000088_c0_s254_use_e0_exclude_c0_s254 = ({{4{1'b0}}, direct_out_b1000088_c0_s253_use_e0_exclude_c0_s253} << 4);
wire direct_out_b1000088_c0_s255_use_e0_exclude_c0_s255;
wire direct_out_b1000088_c0_s256_use_e0_exclude_c0_s256;
wire direct_out_b1000088_c0_s257_use_e0_exclude_c0_s257;
wire direct_out_b1000088_c0_s258_use_e0_exclude_c0_s258 = (direct_out_b1000088_c0_s257_use_e0_exclude_c0_s257 | direct_out_b1000088_c0_s252_use_e0_exclude_c0_s252);
wire direct_out_b1000088_c0_s259_use_e0_exclude_c0_s259;
wire direct_out_b1000088_c0_s260_use_e0_exclude_c0_s260 = (direct_out_b1000088_c0_s259_use_e0_exclude_c0_s259 | direct_out_b1000088_c0_s255_use_e0_exclude_c0_s255);
wire direct_out_b1000088_c0_s261_use_e0_exclude_c0_s261;
wire direct_out_b1000088_c0_s262_use_e0_exclude_c0_s262 = (direct_out_b1000088_c0_s261_use_e0_exclude_c0_s261 | direct_out_b1000088_c0_s256_use_e0_exclude_c0_s256);
wire direct_out_b1000088_c0_s263_use_e0_exclude_c0_s263;
wire [11:0] direct_out_b1000088_c0_s264_use_e0_exclude_c0_s264;
wire [11:0] direct_out_b1000088_c0_s265_use_e0_exclude_c0_s265;
wire [11:0] direct_out_b1000088_c0_s266_use_e0_exclude_c0_s266;
wire [11:0] direct_out_b1000088_c0_s267_use_e0_exclude_c0_s267;
wire [2:0] direct_out_b1000088_c0_s268_use_e0_exclude_c0_s268 = (direct_out_b1000088_c0_s161_use_e0_exclude_c0_s161 ^ 3'd7);
wire [1:0] direct_out_b1000088_c0_s270_use_e0_exclude_c0_s270 = (direct_out_b1000088_c0_s268_use_e0_exclude_c0_s268 >> 1);
wire direct_out_b1000088_c0_s271_use_e0_exclude_c0_s271 = direct_out_b1000088_c0_s270_use_e0_exclude_c0_s270[0];
wire direct_out_b1000088_c0_s272_use_e0_exclude_c0_s272;
wire direct_out_b1000088_c0_s273_use_e0_exclude_c0_s273 = (direct_out_b1000088_c0_s272_use_e0_exclude_c0_s272 | direct_out_b1000088_c0_s263_use_e0_exclude_c0_s263);
wire [11:0] direct_out_b1000088_c0_s274_use_e0_exclude_c0_s274;
wire [11:0] direct_out_b1000088_c0_s275_use_e0_exclude_c0_s275;
wire direct_out_b1000088_c0_s276_use_e0_exclude_c0_s276 = (!(|direct_out_b1000088_c0_s203_use_e0_exclude_c0_s203));
wire direct_out_b1000088_c0_s277_use_e0_exclude_c0_s277 = (!(|direct_out_b1000088_c0_s205_use_e0_exclude_c0_s205));
wire direct_out_b1000088_c0_s278_use_e0_exclude_c0_s278 = (!(|direct_out_b1000088_c0_s204_use_e0_exclude_c0_s204));
wire direct_out_b1000088_c0_s279_use_e0_exclude_c0_s279 = (!(|direct_out_b1000088_c0_s206_use_e0_exclude_c0_s206));
wire direct_out_b1000088_c0_s280_use_e0_exclude_c0_s280 = (direct_out_b1000088_c0_s277_use_e0_exclude_c0_s277 | direct_out_b1000088_c0_s276_use_e0_exclude_c0_s276);
wire direct_out_b1000088_c0_s281_use_e0_exclude_c0_s281 = (direct_out_b1000088_c0_s229_use_e0_exclude_c0_s229 >> 2);
wire [6:0] direct_out_b1000088_c0_s283_use_e0_exclude_c0_s283 = (direct_out_b1000088_c0_s281_use_e0_exclude_c0_s281 ? direct_out_b1000088_c0_s254_use_e0_exclude_c0_s254 : {{4{1'b0}}, direct_out_b1000088_c0_s253_use_e0_exclude_c0_s253});
wire direct_out_b1000088_c0_s284_use_e0_exclude_c0_s284 = (direct_out_b1000088_c0_s279_use_e0_exclude_c0_s279 | direct_out_b1000088_c0_s278_use_e0_exclude_c0_s278);
wire direct_out_b1000088_c0_s286_use_e0_exclude_c0_s286;
wire direct_out_b1000088_c0_s287_use_e0_exclude_c0_s287;
wire direct_out_b1000088_c0_s288_use_e0_exclude_c0_s288 = (direct_out_b1000088_c0_s287_use_e0_exclude_c0_s287 | direct_out_b1000088_c0_s286_use_e0_exclude_c0_s286);
wire direct_out_b1000088_c0_s289_use_e0_exclude_c0_s289;
wire direct_out_b1000088_c0_s290_use_e0_exclude_c0_s290;
wire [3:0] direct_out_b1000088_c0_s291_use_e0_exclude_c0_s291 = (direct_out_b1000088_c0_s271_use_e0_exclude_c0_s271 ? 4'd8 : 4'd2);
wire [7:0] direct_out_b1000088_c0_s292_use_e0_exclude_c0_s292 = ({{4{1'b0}}, direct_out_b1000088_c0_s291_use_e0_exclude_c0_s291} << 4);
wire direct_out_b1000088_c0_s293_use_e0_exclude_c0_s293;
wire direct_out_b1000088_c0_s294_use_e0_exclude_c0_s294;
wire direct_out_b1000088_c0_s295_use_e0_exclude_c0_s295 = (direct_out_b1000088_c0_s294_use_e0_exclude_c0_s294 | direct_out_b1000088_c0_s289_use_e0_exclude_c0_s289);
wire direct_out_b1000088_c0_s296_use_e0_exclude_c0_s296;
wire direct_out_b1000088_c0_s297_use_e0_exclude_c0_s297;
wire direct_out_b1000088_c0_s298_use_e0_exclude_c0_s298;
wire direct_out_b1000088_c0_s299_use_e0_exclude_c0_s299;
wire direct_out_b1000088_c0_s300_use_e0_exclude_c0_s300;
wire direct_out_b1000088_c0_s301_use_e0_exclude_c0_s301;
wire [31:0] direct_out_b1000088_c0_s302_use_e0_exclude_c0_s302;
wire direct_out_b1000088_c0_s303_use_e0_exclude_c0_s303 = (direct_out_b1000088_c0_s297_use_e0_exclude_c0_s297 | direct_out_b1000088_c0_s290_use_e0_exclude_c0_s290);
wire direct_out_b1000088_c0_s304_use_e0_exclude_c0_s304 = (direct_out_b1000088_c0_s299_use_e0_exclude_c0_s299 | direct_out_b1000088_c0_s293_use_e0_exclude_c0_s293);
wire direct_out_b1000088_c0_s305_use_e0_exclude_c0_s305 = (direct_out_b1000088_c0_s300_use_e0_exclude_c0_s300 | direct_out_b1000088_c0_s296_use_e0_exclude_c0_s296);
wire direct_out_b1000088_c0_s306_use_e0_exclude_c0_s306 = (direct_out_b1000088_c0_s301_use_e0_exclude_c0_s301 | direct_out_b1000088_c0_s298_use_e0_exclude_c0_s298);
wire direct_out_b1000088_c0_s307_use_e0_exclude_c0_s307 = (direct_out_b1000088_c0_s268_use_e0_exclude_c0_s268 >> 2);
wire [7:0] direct_out_b1000088_c0_s309_use_e0_exclude_c0_s309 = (direct_out_b1000088_c0_s307_use_e0_exclude_c0_s307 ? direct_out_b1000088_c0_s292_use_e0_exclude_c0_s292 : {{4{1'b0}}, direct_out_b1000088_c0_s291_use_e0_exclude_c0_s291});
wire direct_out_b1000088_c0_s310_use_e0_exclude_c0_s310;
wire direct_out_b1000088_c0_s311_use_e0_exclude_c0_s311;
wire direct_out_b1000088_c0_s312_use_e0_exclude_c0_s312;
wire direct_out_b1000088_c0_s313_use_e0_exclude_c0_s313;
wire direct_out_b1000088_c0_s314_use_e0_exclude_c0_s314 = (direct_out_b1000088_c0_s310_use_e0_exclude_c0_s310 | direct_out_b1000088_c0_s303_use_e0_exclude_c0_s303);
wire direct_out_b1000088_c0_s315_use_e0_exclude_c0_s315 = (direct_out_b1000088_c0_s311_use_e0_exclude_c0_s311 | direct_out_b1000088_c0_s304_use_e0_exclude_c0_s304);
wire direct_out_b1000088_c0_s316_use_e0_exclude_c0_s316 = (direct_out_b1000088_c0_s312_use_e0_exclude_c0_s312 | direct_out_b1000088_c0_s305_use_e0_exclude_c0_s305);
wire direct_out_b1000088_c0_s317_use_e0_exclude_c0_s317 = (direct_out_b1000088_c0_s313_use_e0_exclude_c0_s313 | direct_out_b1000088_c0_s306_use_e0_exclude_c0_s306);
wire direct_out_b1000088_c0_s318_use_e0_exclude_c0_s318 = (!(|direct_out_b1000088_c0_s208_use_e0_exclude_c0_s208));
wire direct_out_b1000088_c0_s319_use_e0_exclude_c0_s319 = (!(|direct_out_b1000088_c0_s214_use_e0_exclude_c0_s214));
wire direct_out_b1000088_c0_s320_use_e0_exclude_c0_s320 = (!(|direct_out_b1000088_c0_s213_use_e0_exclude_c0_s213));
wire direct_out_b1000088_c0_s321_use_e0_exclude_c0_s321 = (!(|direct_out_b1000088_c0_s217_use_e0_exclude_c0_s217));
wire direct_out_b1000088_c0_s322_use_e0_exclude_c0_s322 = (direct_out_b1000088_c0_s320_use_e0_exclude_c0_s320 | direct_out_b1000088_c0_s318_use_e0_exclude_c0_s318);
wire direct_out_b1000088_c0_s323_use_e0_exclude_c0_s323;
wire direct_out_b1000088_c0_s324_use_e0_exclude_c0_s324 = (direct_out_b1000088_c0_s321_use_e0_exclude_c0_s321 | direct_out_b1000088_c0_s319_use_e0_exclude_c0_s319);
wire direct_out_b1000088_c0_s325_use_e0_exclude_c0_s325;
wire direct_out_b1000088_c0_s326_use_e0_exclude_c0_s326 = (direct_out_b1000088_c0_s325_use_e0_exclude_c0_s325 & direct_out_b1000088_c0_s323_use_e0_exclude_c0_s323);
wire direct_out_b1000088_c0_s327_use_e0_exclude_c0_s327 = (direct_out_b1000088_c0_s316_use_e0_exclude_c0_s316 | direct_out_b1000088_c0_s314_use_e0_exclude_c0_s314);
wire direct_out_b1000088_c0_s328_use_e0_exclude_c0_s328;
wire direct_out_b1000088_c0_s329_use_e0_exclude_c0_s329 = (direct_out_b1000088_c0_s317_use_e0_exclude_c0_s317 | direct_out_b1000088_c0_s315_use_e0_exclude_c0_s315);
wire direct_out_b1000088_c0_s330_use_e0_exclude_c0_s330;
wire direct_out_b1000088_c0_s331_use_e0_exclude_c0_s331;
wire direct_out_b1000088_c0_s332_use_e0_exclude_c0_s332 = (direct_out_b1000088_c0_s331_use_e0_exclude_c0_s331 | direct_out_b1000088_c0_s328_use_e0_exclude_c0_s328);
wire direct_out_b1000088_c0_s333_use_e0_exclude_c0_s333;
wire direct_out_b1000088_c0_s334_use_e0_exclude_c0_s334 = (direct_out_b1000088_c0_s333_use_e0_exclude_c0_s333 | direct_out_b1000088_c0_s330_use_e0_exclude_c0_s330);
wire direct_out_b1000088_c0_s335_use_e0_exclude_c0_s335;
wire direct_out_b1000088_c0_s336_use_e0_exclude_c0_s336;
wire direct_out_b1000088_c0_s337_use_e0_exclude_c0_s337 = (direct_out_b1000088_c0_s336_use_e0_exclude_c0_s336 & direct_out_b1000088_c0_s335_use_e0_exclude_c0_s335);
wire direct_out_b1000088_c0_s338_use_e0_exclude_c0_s338 = (!(|direct_out_b1000088_c0_s218_use_e0_exclude_c0_s218));
wire direct_out_b1000088_c0_s339_use_e0_exclude_c0_s339 = (!(|direct_out_b1000088_c0_s220_use_e0_exclude_c0_s220));
wire direct_out_b1000088_c0_s340_use_e0_exclude_c0_s340 = (!(|direct_out_b1000088_c0_s219_use_e0_exclude_c0_s219));
wire direct_out_b1000088_c0_s341_use_e0_exclude_c0_s341 = (!(|direct_out_b1000088_c0_s221_use_e0_exclude_c0_s221));
wire direct_out_b1000088_c0_s342_use_e0_exclude_c0_s342 = (direct_out_b1000088_c0_s340_use_e0_exclude_c0_s340 | direct_out_b1000088_c0_s338_use_e0_exclude_c0_s338);
wire direct_out_b1000088_c0_s343_use_e0_exclude_c0_s343 = (direct_out_b1000088_c0_s341_use_e0_exclude_c0_s341 | direct_out_b1000088_c0_s339_use_e0_exclude_c0_s339);
wire direct_out_b1000088_c0_s344_use_e0_exclude_c0_s344;
wire direct_out_b1000088_c0_s345_use_e0_exclude_c0_s345;
wire direct_out_b1000088_c0_s346_use_e0_exclude_c0_s346;
wire [3:0] direct_out_b1000088_c0_s347_use_e0_exclude_c0_s347 = direct_out_b1000088_c0_s250_use_e0_exclude_c0_s250[3:0];
wire direct_out_b1000088_c0_s348_use_e0_exclude_c0_s348;
wire [12:0] direct_out_b1000088_c0_s349_use_e0_exclude_c0_s349 = (direct_out_b1000088_c0_s250_use_e0_exclude_c0_s250 + 13'd1);
wire [3:0] direct_out_b1000088_c0_s350_use_e0_exclude_c0_s350 = direct_out_b1000088_c0_s349_use_e0_exclude_c0_s349[3:0];
wire direct_out_b1000088_c0_s351_use_e0_exclude_c0_s351 = (direct_out_b1000088_c0_s346_use_e0_exclude_c0_s346 | direct_out_b1000088_c0_s344_use_e0_exclude_c0_s344);
wire direct_out_b1000088_c0_s352_use_e0_exclude_c0_s352;
wire direct_out_b1000088_c0_s353_use_e0_exclude_c0_s353 = (direct_out_b1000088_c0_s348_use_e0_exclude_c0_s348 | direct_out_b1000088_c0_s345_use_e0_exclude_c0_s345);
wire direct_out_b1000088_c0_s354_use_e0_exclude_c0_s354;
wire direct_out_b1000088_c0_s355_use_e0_exclude_c0_s355;
wire direct_out_b1000088_c0_s356_use_e0_exclude_c0_s356;
wire direct_out_b1000088_c0_s357_use_e0_exclude_c0_s357;
wire direct_out_b1000088_c0_s358_use_e0_exclude_c0_s358 = (direct_out_b1000088_c0_s357_use_e0_exclude_c0_s357 | direct_out_b1000088_c0_s352_use_e0_exclude_c0_s352);
wire direct_out_b1000088_c0_s359_use_e0_exclude_c0_s359;
wire direct_out_b1000088_c0_s360_use_e0_exclude_c0_s360 = (direct_out_b1000088_c0_s359_use_e0_exclude_c0_s359 | direct_out_b1000088_c0_s356_use_e0_exclude_c0_s356);
wire [3:0] direct_out_b1000088_c0_s361_use_e0_exclude_c0_s361 = (direct_out_b1000088_c0_s354_use_e0_exclude_c0_s354 ? direct_out_b1000088_c0_s347_use_e0_exclude_c0_s347 : 4'd0);
wire [3:0] direct_out_b1000088_c0_s362_use_e0_exclude_c0_s362 = (direct_out_b1000088_c0_s355_use_e0_exclude_c0_s355 ? direct_out_b1000088_c0_s350_use_e0_exclude_c0_s350 : 4'd0);
wire direct_out_b1000088_c0_s363_use_e0_exclude_c0_s363 = (!(|direct_out_b1000088_c0_s223_use_e0_exclude_c0_s223));
wire direct_out_b1000088_c0_s364_use_e0_exclude_c0_s364 = (!(|direct_out_b1000088_c0_s225_use_e0_exclude_c0_s225));
wire direct_out_b1000088_c0_s365_use_e0_exclude_c0_s365 = (!(|direct_out_b1000088_c0_s224_use_e0_exclude_c0_s224));
wire direct_out_b1000088_c0_s366_use_e0_exclude_c0_s366 = (!(|direct_out_b1000088_c0_s226_use_e0_exclude_c0_s226));
wire direct_out_b1000088_c0_s367_use_e0_exclude_c0_s367 = (direct_out_b1000088_c0_s365_use_e0_exclude_c0_s365 | direct_out_b1000088_c0_s363_use_e0_exclude_c0_s363);
wire direct_out_b1000088_c0_s368_use_e0_exclude_c0_s368 = (direct_out_b1000088_c0_s366_use_e0_exclude_c0_s366 | direct_out_b1000088_c0_s364_use_e0_exclude_c0_s364);
wire direct_out_b1000088_c0_s369_use_e0_exclude_c0_s369;
wire direct_out_b1000088_c0_s370_use_e0_exclude_c0_s370;
wire direct_out_b1000088_c0_s371_use_e0_exclude_c0_s371;
wire direct_out_b1000088_c0_s372_use_e0_exclude_c0_s372;
wire direct_out_b1000088_c0_s373_use_e0_exclude_c0_s373 = (direct_out_b1000088_c0_s371_use_e0_exclude_c0_s371 | direct_out_b1000088_c0_s369_use_e0_exclude_c0_s369);
wire direct_out_b1000088_c0_s374_use_e0_exclude_c0_s374;
wire direct_out_b1000088_c0_s375_use_e0_exclude_c0_s375 = (direct_out_b1000088_c0_s372_use_e0_exclude_c0_s372 | direct_out_b1000088_c0_s370_use_e0_exclude_c0_s370);
wire direct_out_b1000088_c0_s376_use_e0_exclude_c0_s376;
wire direct_out_b1000088_c0_s377_use_e0_exclude_c0_s377;
wire direct_out_b1000088_c0_s378_use_e0_exclude_c0_s378 = (direct_out_b1000088_c0_s377_use_e0_exclude_c0_s377 | direct_out_b1000088_c0_s374_use_e0_exclude_c0_s374);
wire direct_out_b1000088_c0_s379_use_e0_exclude_c0_s379;
wire direct_out_b1000088_c0_s380_use_e0_exclude_c0_s380 = (direct_out_b1000088_c0_s379_use_e0_exclude_c0_s379 | direct_out_b1000088_c0_s376_use_e0_exclude_c0_s376);
wire [3:0] direct_out_b1000088_c0_s381_use_e0_exclude_c0_s381 = (direct_out_b1000088_c0_s361_use_e0_exclude_c0_s361 ^ 4'd15);
wire [3:0] direct_out_b1000088_c0_s382_use_e0_exclude_c0_s382 = (direct_out_b1000088_c0_s362_use_e0_exclude_c0_s362 ^ 4'd15);
wire direct_out_b1000088_c0_s383_use_e0_exclude_c0_s383;
wire direct_out_b1000088_c0_s384_use_e0_exclude_c0_s384;
wire direct_out_b1000088_c0_s385_use_e0_exclude_c0_s385;
wire direct_out_b1000088_c0_s386_use_e0_exclude_c0_s386;
wire direct_out_b1000088_c0_s387_use_e0_exclude_c0_s387 = (direct_out_b1000088_c0_s385_use_e0_exclude_c0_s385 | direct_out_b1000088_c0_s383_use_e0_exclude_c0_s383);
wire direct_out_b1000088_c0_s388_use_e0_exclude_c0_s388 = (direct_out_b1000088_c0_s386_use_e0_exclude_c0_s386 | direct_out_b1000088_c0_s384_use_e0_exclude_c0_s384);
wire direct_out_b1000088_c0_s389_use_e0_exclude_c0_s389 = ($unsigned({{20{(($signed(direct_out_b1000088_c0_s233_use_e0_exclude_c0_s233) < 12'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s233_use_e0_exclude_c0_s233}) < $unsigned(32'd3));
wire direct_out_b1000088_c0_s390_use_e0_exclude_c0_s390 = ($unsigned({{29{1'b0}}, direct_out_b1000088_c0_s161_use_e0_exclude_c0_s161}) == $unsigned(32'd6));
wire direct_out_b1000088_c0_s391_use_e0_exclude_c0_s391 = ($unsigned({{20{(($signed(direct_out_b1000088_c0_s234_use_e0_exclude_c0_s234) < 12'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s234_use_e0_exclude_c0_s234}) < $unsigned(32'd3));
wire direct_out_b1000088_c0_s392_use_e0_exclude_c0_s392 = ($unsigned({{20{(($signed(direct_out_b1000088_c0_s235_use_e0_exclude_c0_s235) < 12'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s235_use_e0_exclude_c0_s235}) < $unsigned(32'd3));
wire direct_out_b1000088_c0_s393_use_e0_exclude_c0_s393 = ($unsigned({{20{(($signed(direct_out_b1000088_c0_s236_use_e0_exclude_c0_s236) < 12'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s236_use_e0_exclude_c0_s236}) < $unsigned(32'd3));
wire direct_out_b1000088_c0_s394_use_e0_exclude_c0_s394;
wire direct_out_b1000088_c0_s395_use_e0_exclude_c0_s395;
wire direct_out_b1000088_c0_s396_use_e0_exclude_c0_s396;
wire direct_out_b1000088_c0_s397_use_e0_exclude_c0_s397 = ($unsigned({{20{(($signed(direct_out_b1000088_c0_s264_use_e0_exclude_c0_s264) < 12'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s264_use_e0_exclude_c0_s264}) < $unsigned(32'd3));
wire direct_out_b1000088_c0_s398_use_e0_exclude_c0_s398 = ($unsigned({{20{(($signed(direct_out_b1000088_c0_s265_use_e0_exclude_c0_s265) < 12'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s265_use_e0_exclude_c0_s265}) < $unsigned(32'd3));
wire direct_out_b1000088_c0_s399_use_e0_exclude_c0_s399;
wire direct_out_b1000088_c0_s400_use_e0_exclude_c0_s400 = ($unsigned({{20{(($signed(direct_out_b1000088_c0_s266_use_e0_exclude_c0_s266) < 12'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s266_use_e0_exclude_c0_s266}) < $unsigned(32'd3));
wire direct_out_b1000088_c0_s401_use_e0_exclude_c0_s401 = ($unsigned({{20{(($signed(direct_out_b1000088_c0_s267_use_e0_exclude_c0_s267) < 12'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s267_use_e0_exclude_c0_s267}) < $unsigned(32'd3));
wire direct_out_b1000088_c0_s402_use_e0_exclude_c0_s402 = ($unsigned({{20{(($signed(direct_out_b1000088_c0_s274_use_e0_exclude_c0_s274) < 12'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s274_use_e0_exclude_c0_s274}) < $unsigned(32'd3));
wire direct_out_b1000088_c0_s403_use_e0_exclude_c0_s403 = ($unsigned({{20{(($signed(direct_out_b1000088_c0_s275_use_e0_exclude_c0_s275) < 12'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s275_use_e0_exclude_c0_s275}) < $unsigned(32'd3));
wire direct_out_b1000088_c0_s404_use_e0_exclude_c0_s404 = (direct_out_b1000088_c0_s396_use_e0_exclude_c0_s396 | direct_out_b1000088_c0_s394_use_e0_exclude_c0_s394);
wire direct_out_b1000088_c0_s405_use_e0_exclude_c0_s405 = (direct_out_b1000088_c0_s399_use_e0_exclude_c0_s399 | direct_out_b1000088_c0_s395_use_e0_exclude_c0_s395);
wire direct_out_b1000088_c0_s407_use_e0_exclude_c0_s407;
wire direct_out_b1000088_c0_s408_use_e0_exclude_c0_s408;
wire direct_out_b1000088_c0_s409_use_e0_exclude_c0_s409;
wire direct_out_b1000088_c0_s410_use_e0_exclude_c0_s410;
wire direct_out_b1000088_c0_s411_use_e0_exclude_c0_s411;
wire direct_out_b1000088_c0_s412_use_e0_exclude_c0_s412;
wire direct_out_b1000088_c0_s413_use_e0_exclude_c0_s413 = (direct_out_b1000088_c0_s407_use_e0_exclude_c0_s407 | direct_out_b1000088_c0_s404_use_e0_exclude_c0_s404);
wire direct_out_b1000088_c0_s414_use_e0_exclude_c0_s414 = (direct_out_b1000088_c0_s409_use_e0_exclude_c0_s409 | direct_out_b1000088_c0_s405_use_e0_exclude_c0_s405);
wire direct_out_b1000088_c0_s415_use_e0_exclude_c0_s415 = (direct_out_b1000088_c0_s411_use_e0_exclude_c0_s411 | direct_out_b1000088_c0_s408_use_e0_exclude_c0_s408);
wire direct_out_b1000088_c0_s416_use_e0_exclude_c0_s416 = (direct_out_b1000088_c0_s412_use_e0_exclude_c0_s412 | direct_out_b1000088_c0_s410_use_e0_exclude_c0_s410);
wire [5:0] direct_out_b1000088_c0_s417_use_e0_exclude_c0_s417;
wire direct_out_b1000088_c0_s418_use_e0_exclude_c0_s418 = (direct_out_b1000088_c0_s415_use_e0_exclude_c0_s415 | direct_out_b1000088_c0_s413_use_e0_exclude_c0_s413);
wire direct_out_b1000088_c0_s419_use_e0_exclude_c0_s419 = (direct_out_b1000088_c0_s416_use_e0_exclude_c0_s416 | direct_out_b1000088_c0_s414_use_e0_exclude_c0_s414);
wire direct_out_b1000088_c0_s420_use_e0_exclude_c0_s420 = ($unsigned({{20{(($signed(direct_out_b1000088_c0_s235_use_e0_exclude_c0_s235) < 12'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s235_use_e0_exclude_c0_s235}) < $unsigned(32'd28));
wire direct_out_b1000088_c0_s421_use_e0_exclude_c0_s421 = ($unsigned({{20{(($signed(direct_out_b1000088_c0_s236_use_e0_exclude_c0_s236) < 12'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000088_c0_s236_use_e0_exclude_c0_s236}) < $unsigned(32'd28));
wire [10:0] direct_out_b1000088_c0_s422_use_e0_exclude_c0_s422 = (direct_out_b1000088_c0_s139_use_e0_exclude_c0_s139 >> 16);
wire direct_out_b1000088_c0_s423_use_e0_exclude_c0_s423 = (direct_out_b1000088_c0_s420_use_e0_exclude_c0_s420 & direct_out_b1000088_c0_s418_use_e0_exclude_c0_s418);
wire direct_out_b1000088_c0_s424_use_e0_exclude_c0_s424 = (direct_out_b1000088_c0_s421_use_e0_exclude_c0_s421 & direct_out_b1000088_c0_s419_use_e0_exclude_c0_s419);
wire [24:0] direct_out_b1000088_c0_s426_use_e0_exclude_c0_s426;
wire [6:0] direct_out_b1000088_c0_s427_use_e0_exclude_c0_s427 = (direct_out_b1000088_c0_s426_use_e0_exclude_c0_s426 >> 18);
wire [8:0] direct_out_b1000088_c0_s429_use_e0_exclude_c0_s429 = (direct_out_b1000088_c0_s426_use_e0_exclude_c0_s426 >> 16);
wire direct_out_b1000088_c0_s430_use_e0_exclude_c0_s430 = direct_out_b1000088_c0_s429_use_e0_exclude_c0_s429[0];
wire direct_out_b1000088_c0_s434_use_e0_exclude_c0_s434;
wire direct_out_b1000088_c0_s436_use_e0_exclude_c0_s436;
wire [9:0] direct_out_b1000088_c0_s437_use_e0_exclude_c0_s437 = ({{1{1'b0}}, direct_out_b1000088_c0_s12_use_e0_exclude_c0_s12} + 10'd1);
wire [8:0] direct_out_b1000088_c0_s438_use_e0_exclude_c0_s438 = (direct_out_b1000088_c0_s437_use_e0_exclude_c0_s437 >> 1);
wire direct_out_b1000088_c0_s439_use_e0_exclude_c0_s439 = (direct_out_b1000088_c0_s354_use_e0_exclude_c0_s354 & direct_out_b1000088_c0_s434_use_e0_exclude_c0_s434);
wire direct_out_b1000088_c0_s440_use_e0_exclude_c0_s440 = (direct_out_b1000088_c0_s355_use_e0_exclude_c0_s355 & direct_out_b1000088_c0_s436_use_e0_exclude_c0_s436);
wire [8:0] direct_out_b1000088_c0_s441_use_e0_exclude_c0_s441;
wire [7:0] direct_out_b1000088_c0_s442_use_e0_exclude_c0_s442 = (direct_out_b1000088_c0_s426_use_e0_exclude_c0_s426 >> 17);
wire direct_out_b1000088_c0_s443_use_e0_exclude_c0_s443 = direct_out_b1000088_c0_s442_use_e0_exclude_c0_s442[0];
wire [31:0] direct_out_b1000088_c0_s444_use_e0_exclude_c0_s444 = (direct_out_b1000088_c0_s302_use_e0_exclude_c0_s302 - {{26{1'b0}}, direct_out_b1000088_c0_s417_use_e0_exclude_c0_s417});
wire [13:0] direct_out_b1000088_c0_s445_use_e0_exclude_c0_s445 = ({{5{1'b0}}, direct_out_b1000088_c0_s12_use_e0_exclude_c0_s12} << 5);
wire [12:0] direct_out_b1000088_c0_s446_use_e0_exclude_c0_s446 = (direct_out_b1000088_c0_s445_use_e0_exclude_c0_s445[12:0] & 13'd8128);
wire [14:0] direct_out_b1000088_c0_s447_use_e0_exclude_c0_s447 = ({{6{1'b0}}, direct_out_b1000088_c0_s441_use_e0_exclude_c0_s441} << 6);
wire [12:0] direct_out_b1000088_c0_s448_use_e0_exclude_c0_s448 = (direct_out_b1000088_c0_s447_use_e0_exclude_c0_s447[12:0] & 13'd8128);
wire [12:0] direct_out_b1000088_c0_s449_use_e0_exclude_c0_s449 = ({{4{1'b0}}, direct_out_b1000088_c0_s12_use_e0_exclude_c0_s12} << 4);
wire [12:0] direct_out_b1000088_c0_s450_use_e0_exclude_c0_s450 = (direct_out_b1000088_c0_s449_use_e0_exclude_c0_s449 & 13'd8160);
wire [13:0] direct_out_b1000088_c0_s451_use_e0_exclude_c0_s451 = ({{5{1'b0}}, direct_out_b1000088_c0_s441_use_e0_exclude_c0_s441} << 5);
wire [12:0] direct_out_b1000088_c0_s452_use_e0_exclude_c0_s452 = (direct_out_b1000088_c0_s451_use_e0_exclude_c0_s451[12:0] & 13'd8160);
wire direct_out_b1000088_c0_s454_use_e0_exclude_c0_s454;
wire direct_out_b1000088_c0_s456_use_e0_exclude_c0_s456;
wire direct_out_b1000088_c0_s459_use_e0_exclude_c0_s459 = (direct_out_b1000088_c0_s354_use_e0_exclude_c0_s354 & direct_out_b1000088_c0_s454_use_e0_exclude_c0_s454);
wire direct_out_b1000088_c0_s460_use_e0_exclude_c0_s460 = (direct_out_b1000088_c0_s355_use_e0_exclude_c0_s355 & direct_out_b1000088_c0_s456_use_e0_exclude_c0_s456);
wire [31:0] direct_out_b1000088_c0_s461_use_e0_exclude_c0_s461;
wire [31:0] direct_out_b1000088_c0_s462_use_e0_exclude_c0_s462;
wire [31:0] direct_out_b1000088_c0_s463_use_e0_exclude_c0_s463;
wire [31:0] direct_out_b1000088_c0_s464_use_e0_exclude_c0_s464 = (direct_out_b1000088_c0_s71_use_e0_exclude_c0_s71 ? direct_out_b1000088_c0_s461_use_e0_exclude_c0_s461 : 32'd0);
wire [31:0] direct_out_b1000088_c0_s465_use_e0_exclude_c0_s465 = (direct_out_b1000088_c0_s71_use_e0_exclude_c0_s71 ? direct_out_b1000088_c0_s462_use_e0_exclude_c0_s462 : 32'd0);
wire [31:0] direct_out_b1000088_c0_s466_use_e0_exclude_c0_s466 = (direct_out_b1000088_c0_s71_use_e0_exclude_c0_s71 ? direct_out_b1000088_c0_s463_use_e0_exclude_c0_s463 : 32'd0);
wire [31:0] direct_out_b1000088_c0_s467_use_e0_exclude_c0_s467 = (direct_out_b1000088_c0_s71_use_e0_exclude_c0_s71 ? direct_out_b1000088_c0_s444_use_e0_exclude_c0_s444 : 32'd0);
wire [10:0] direct_out_b1000088_c0_s469_use_e0_exclude_c0_s469 = (direct_out_b1000088_c0_s422_use_e0_exclude_c0_s422 + 11'd1);
wire [9:0] direct_out_b1000088_c0_s470_use_e0_exclude_c0_s470 = (direct_out_b1000088_c0_s469_use_e0_exclude_c0_s469 >> 1);
wire [9:0] direct_out_b1000088_c0_s471_use_e0_exclude_c0_s471 = (direct_out_b1000088_c0_s139_use_e0_exclude_c0_s139 >> 17);
wire [14:0] direct_out_b1000088_c0_s494_use_e0_exclude_c0_s494;
wire [13:0] direct_out_b1000088_c0_s495_use_e0_exclude_c0_s495 = direct_out_b1000088_c0_s494_use_e0_exclude_c0_s494[13:0];
wire [8:0] direct_out_b1000088_c1_s0_use_e1_exclude_c1_s0;
wire [31:0] direct_out_b1000088_c1_s1_use_e1_exclude_c1_s1;
wire [31:0] direct_out_b1000088_c1_s2_use_e1_exclude_c1_s2;
wire [10:0] direct_out_b1000088_c1_s3_use_e1_exclude_c1_s3 = direct_out_b1000088_c1_s1_use_e1_exclude_c1_s1[10:0];
wire [10:0] direct_out_b1000088_c1_s4_use_e1_exclude_c1_s4 = direct_out_b1000088_c1_s2_use_e1_exclude_c1_s2[10:0];
wire [20:0] direct_out_b1000088_c1_s5_use_e1_exclude_c1_s5 = (direct_out_b1000088_c1_s1_use_e1_exclude_c1_s1 >> 11);
wire [10:0] direct_out_b1000088_c1_s6_use_e1_exclude_c1_s6 = direct_out_b1000088_c1_s5_use_e1_exclude_c1_s5[10:0];
wire [20:0] direct_out_b1000088_c1_s7_use_e1_exclude_c1_s7 = (direct_out_b1000088_c1_s2_use_e1_exclude_c1_s2 >> 11);
wire [10:0] direct_out_b1000088_c1_s8_use_e1_exclude_c1_s8 = direct_out_b1000088_c1_s7_use_e1_exclude_c1_s7[10:0];
wire direct_out_b1000088_c1_s9_use_e1_exclude_c1_s9 = (|{{21{1'b0}}, direct_out_b1000088_c1_s3_use_e1_exclude_c1_s3});
wire direct_out_b1000088_c1_s10_use_e1_exclude_c1_s10 = (|{{21{1'b0}}, direct_out_b1000088_c1_s4_use_e1_exclude_c1_s4});
wire direct_out_b1000088_c1_s11_use_e1_exclude_c1_s11;
wire direct_out_b1000088_c1_s12_use_e1_exclude_c1_s12;
wire [11:0] direct_out_b1000088_c1_s13_use_e1_exclude_c1_s13 = ({{1{1'b0}}, direct_out_b1000088_c1_s3_use_e1_exclude_c1_s3} - {{11{1'b0}}, direct_out_b1000088_c1_s11_use_e1_exclude_c1_s11});
wire [11:0] direct_out_b1000088_c1_s14_use_e1_exclude_c1_s14 = ({{1{1'b0}}, direct_out_b1000088_c1_s4_use_e1_exclude_c1_s4} - {{11{1'b0}}, direct_out_b1000088_c1_s12_use_e1_exclude_c1_s12});
wire direct_out_b1000088_c1_s17_use_e1_exclude_c1_s17 = ($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s3_use_e1_exclude_c1_s3}) < $unsigned(32'd1024));
wire direct_out_b1000088_c1_s19_use_e1_exclude_c1_s19 = ($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s4_use_e1_exclude_c1_s4}) < $unsigned(32'd1024));
wire [31:0] direct_out_b1000088_c1_s23_use_e1_exclude_c1_s23;
wire [31:0] direct_out_b1000088_c1_s24_use_e1_exclude_c1_s24;
wire [10:0] direct_out_b1000088_c1_s25_use_e1_exclude_c1_s25 = direct_out_b1000088_c1_s23_use_e1_exclude_c1_s23[10:0];
wire [10:0] direct_out_b1000088_c1_s26_use_e1_exclude_c1_s26 = direct_out_b1000088_c1_s24_use_e1_exclude_c1_s24[10:0];
wire [20:0] direct_out_b1000088_c1_s27_use_e1_exclude_c1_s27 = (direct_out_b1000088_c1_s23_use_e1_exclude_c1_s23 >> 11);
wire [10:0] direct_out_b1000088_c1_s28_use_e1_exclude_c1_s28 = direct_out_b1000088_c1_s27_use_e1_exclude_c1_s27[10:0];
wire [20:0] direct_out_b1000088_c1_s29_use_e1_exclude_c1_s29 = (direct_out_b1000088_c1_s24_use_e1_exclude_c1_s24 >> 11);
wire [10:0] direct_out_b1000088_c1_s30_use_e1_exclude_c1_s30 = direct_out_b1000088_c1_s29_use_e1_exclude_c1_s29[10:0];
wire direct_out_b1000088_c1_s31_use_e1_exclude_c1_s31 = (|{{21{1'b0}}, direct_out_b1000088_c1_s25_use_e1_exclude_c1_s25});
wire direct_out_b1000088_c1_s32_use_e1_exclude_c1_s32 = (|{{21{1'b0}}, direct_out_b1000088_c1_s26_use_e1_exclude_c1_s26});
wire direct_out_b1000088_c1_s33_use_e1_exclude_c1_s33;
wire direct_out_b1000088_c1_s34_use_e1_exclude_c1_s34;
wire [11:0] direct_out_b1000088_c1_s35_use_e1_exclude_c1_s35 = ({{1{1'b0}}, direct_out_b1000088_c1_s25_use_e1_exclude_c1_s25} - {{11{1'b0}}, direct_out_b1000088_c1_s33_use_e1_exclude_c1_s33});
wire [11:0] direct_out_b1000088_c1_s36_use_e1_exclude_c1_s36 = ({{1{1'b0}}, direct_out_b1000088_c1_s26_use_e1_exclude_c1_s26} - {{11{1'b0}}, direct_out_b1000088_c1_s34_use_e1_exclude_c1_s34});
wire direct_out_b1000088_c1_s39_use_e1_exclude_c1_s39 = ($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s25_use_e1_exclude_c1_s25}) < $unsigned(32'd1024));
wire direct_out_b1000088_c1_s41_use_e1_exclude_c1_s41 = ($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s26_use_e1_exclude_c1_s26}) < $unsigned(32'd1024));
wire [31:0] direct_out_b1000088_c1_s45_use_e1_exclude_c1_s45;
wire [31:0] direct_out_b1000088_c1_s46_use_e1_exclude_c1_s46;
wire [10:0] direct_out_b1000088_c1_s47_use_e1_exclude_c1_s47 = direct_out_b1000088_c1_s45_use_e1_exclude_c1_s45[10:0];
wire [10:0] direct_out_b1000088_c1_s48_use_e1_exclude_c1_s48 = direct_out_b1000088_c1_s46_use_e1_exclude_c1_s46[10:0];
wire [20:0] direct_out_b1000088_c1_s49_use_e1_exclude_c1_s49 = (direct_out_b1000088_c1_s45_use_e1_exclude_c1_s45 >> 11);
wire [10:0] direct_out_b1000088_c1_s50_use_e1_exclude_c1_s50 = direct_out_b1000088_c1_s49_use_e1_exclude_c1_s49[10:0];
wire [20:0] direct_out_b1000088_c1_s51_use_e1_exclude_c1_s51 = (direct_out_b1000088_c1_s46_use_e1_exclude_c1_s46 >> 11);
wire [10:0] direct_out_b1000088_c1_s52_use_e1_exclude_c1_s52 = direct_out_b1000088_c1_s51_use_e1_exclude_c1_s51[10:0];
wire direct_out_b1000088_c1_s53_use_e1_exclude_c1_s53 = (|{{21{1'b0}}, direct_out_b1000088_c1_s47_use_e1_exclude_c1_s47});
wire direct_out_b1000088_c1_s54_use_e1_exclude_c1_s54 = (|{{21{1'b0}}, direct_out_b1000088_c1_s48_use_e1_exclude_c1_s48});
wire direct_out_b1000088_c1_s55_use_e1_exclude_c1_s55;
wire direct_out_b1000088_c1_s56_use_e1_exclude_c1_s56;
wire [11:0] direct_out_b1000088_c1_s57_use_e1_exclude_c1_s57 = ({{1{1'b0}}, direct_out_b1000088_c1_s47_use_e1_exclude_c1_s47} - {{11{1'b0}}, direct_out_b1000088_c1_s55_use_e1_exclude_c1_s55});
wire [11:0] direct_out_b1000088_c1_s58_use_e1_exclude_c1_s58 = ({{1{1'b0}}, direct_out_b1000088_c1_s48_use_e1_exclude_c1_s48} - {{11{1'b0}}, direct_out_b1000088_c1_s56_use_e1_exclude_c1_s56});
wire direct_out_b1000088_c1_s61_use_e1_exclude_c1_s61 = ($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s47_use_e1_exclude_c1_s47}) < $unsigned(32'd1024));
wire direct_out_b1000088_c1_s63_use_e1_exclude_c1_s63 = ($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s48_use_e1_exclude_c1_s48}) < $unsigned(32'd1024));
wire [31:0] direct_out_b1000088_c1_s67_use_e1_exclude_c1_s67;
wire [31:0] direct_out_b1000088_c1_s68_use_e1_exclude_c1_s68;
wire [10:0] direct_out_b1000088_c1_s69_use_e1_exclude_c1_s69 = direct_out_b1000088_c1_s67_use_e1_exclude_c1_s67[10:0];
wire [10:0] direct_out_b1000088_c1_s70_use_e1_exclude_c1_s70 = direct_out_b1000088_c1_s68_use_e1_exclude_c1_s68[10:0];
wire [20:0] direct_out_b1000088_c1_s71_use_e1_exclude_c1_s71 = (direct_out_b1000088_c1_s67_use_e1_exclude_c1_s67 >> 11);
wire [10:0] direct_out_b1000088_c1_s72_use_e1_exclude_c1_s72 = direct_out_b1000088_c1_s71_use_e1_exclude_c1_s71[10:0];
wire [20:0] direct_out_b1000088_c1_s73_use_e1_exclude_c1_s73 = (direct_out_b1000088_c1_s68_use_e1_exclude_c1_s68 >> 11);
wire [10:0] direct_out_b1000088_c1_s74_use_e1_exclude_c1_s74 = direct_out_b1000088_c1_s73_use_e1_exclude_c1_s73[10:0];
wire direct_out_b1000088_c1_s75_use_e1_exclude_c1_s75 = (|{{21{1'b0}}, direct_out_b1000088_c1_s69_use_e1_exclude_c1_s69});
wire direct_out_b1000088_c1_s76_use_e1_exclude_c1_s76 = (|{{21{1'b0}}, direct_out_b1000088_c1_s70_use_e1_exclude_c1_s70});
wire direct_out_b1000088_c1_s77_use_e1_exclude_c1_s77;
wire direct_out_b1000088_c1_s78_use_e1_exclude_c1_s78;
wire [11:0] direct_out_b1000088_c1_s79_use_e1_exclude_c1_s79 = ({{1{1'b0}}, direct_out_b1000088_c1_s69_use_e1_exclude_c1_s69} - {{11{1'b0}}, direct_out_b1000088_c1_s77_use_e1_exclude_c1_s77});
wire [11:0] direct_out_b1000088_c1_s80_use_e1_exclude_c1_s80 = ({{1{1'b0}}, direct_out_b1000088_c1_s70_use_e1_exclude_c1_s70} - {{11{1'b0}}, direct_out_b1000088_c1_s78_use_e1_exclude_c1_s78});
wire direct_out_b1000088_c1_s83_use_e1_exclude_c1_s83 = ($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s69_use_e1_exclude_c1_s69}) < $unsigned(32'd1024));
wire direct_out_b1000088_c1_s85_use_e1_exclude_c1_s85 = ($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s70_use_e1_exclude_c1_s70}) < $unsigned(32'd1024));
wire [31:0] direct_out_b1000088_c1_s89_use_e1_exclude_c1_s89;
wire [31:0] direct_out_b1000088_c1_s90_use_e1_exclude_c1_s90;
wire [20:0] direct_out_b1000088_c1_s91_use_e1_exclude_c1_s91 = (direct_out_b1000088_c1_s89_use_e1_exclude_c1_s89 >> 11);
wire [10:0] direct_out_b1000088_c1_s92_use_e1_exclude_c1_s92 = direct_out_b1000088_c1_s91_use_e1_exclude_c1_s91[10:0];
wire [20:0] direct_out_b1000088_c1_s93_use_e1_exclude_c1_s93 = (direct_out_b1000088_c1_s90_use_e1_exclude_c1_s90 >> 11);
wire [10:0] direct_out_b1000088_c1_s94_use_e1_exclude_c1_s94 = direct_out_b1000088_c1_s93_use_e1_exclude_c1_s93[10:0];
wire [10:0] direct_out_b1000088_c1_s95_use_e1_exclude_c1_s95 = direct_out_b1000088_c1_s89_use_e1_exclude_c1_s89[10:0];
wire [10:0] direct_out_b1000088_c1_s96_use_e1_exclude_c1_s96 = direct_out_b1000088_c1_s90_use_e1_exclude_c1_s90[10:0];
wire direct_out_b1000088_c1_s97_use_e1_exclude_c1_s97;
wire direct_out_b1000088_c1_s98_use_e1_exclude_c1_s98;
wire direct_out_b1000088_c1_s99_use_e1_exclude_c1_s99;
wire direct_out_b1000088_c1_s100_use_e1_exclude_c1_s100;
wire direct_out_b1000088_c1_s101_use_e1_exclude_c1_s101 = (direct_out_b1000088_c1_s99_use_e1_exclude_c1_s99 | direct_out_b1000088_c1_s97_use_e1_exclude_c1_s97);
wire direct_out_b1000088_c1_s102_use_e1_exclude_c1_s102 = (direct_out_b1000088_c1_s100_use_e1_exclude_c1_s100 | direct_out_b1000088_c1_s98_use_e1_exclude_c1_s98);
wire direct_out_b1000088_c1_s103_use_e1_exclude_c1_s103;
wire direct_out_b1000088_c1_s104_use_e1_exclude_c1_s104;
wire direct_out_b1000088_c1_s105_use_e1_exclude_c1_s105 = ($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s95_use_e1_exclude_c1_s95}) < $unsigned(32'd1024));
wire direct_out_b1000088_c1_s106_use_e1_exclude_c1_s106;
wire direct_out_b1000088_c1_s107_use_e1_exclude_c1_s107 = ($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s96_use_e1_exclude_c1_s96}) < $unsigned(32'd1024));
wire direct_out_b1000088_c1_s108_use_e1_exclude_c1_s108;
wire direct_out_b1000088_c1_s109_use_e1_exclude_c1_s109 = (direct_out_b1000088_c1_s106_use_e1_exclude_c1_s106 & direct_out_b1000088_c1_s103_use_e1_exclude_c1_s103);
wire direct_out_b1000088_c1_s110_use_e1_exclude_c1_s110 = (direct_out_b1000088_c1_s108_use_e1_exclude_c1_s108 & direct_out_b1000088_c1_s104_use_e1_exclude_c1_s104);
wire direct_out_b1000088_c1_s111_use_e1_exclude_c1_s111;
wire direct_out_b1000088_c1_s113_use_e1_exclude_c1_s113;
wire direct_out_b1000088_c1_s115_use_e1_exclude_c1_s115 = (direct_out_b1000088_c1_s111_use_e1_exclude_c1_s111 & direct_out_b1000088_c1_s109_use_e1_exclude_c1_s109);
wire direct_out_b1000088_c1_s116_use_e1_exclude_c1_s116 = (direct_out_b1000088_c1_s113_use_e1_exclude_c1_s113 & direct_out_b1000088_c1_s110_use_e1_exclude_c1_s110);
wire [31:0] direct_out_b1000088_c1_s119_use_e1_exclude_c1_s119;
wire [31:0] direct_out_b1000088_c1_s120_use_e1_exclude_c1_s120;
wire [20:0] direct_out_b1000088_c1_s121_use_e1_exclude_c1_s121 = (direct_out_b1000088_c1_s119_use_e1_exclude_c1_s119 >> 11);
wire [10:0] direct_out_b1000088_c1_s122_use_e1_exclude_c1_s122 = direct_out_b1000088_c1_s121_use_e1_exclude_c1_s121[10:0];
wire [20:0] direct_out_b1000088_c1_s123_use_e1_exclude_c1_s123 = (direct_out_b1000088_c1_s120_use_e1_exclude_c1_s120 >> 11);
wire [10:0] direct_out_b1000088_c1_s124_use_e1_exclude_c1_s124 = direct_out_b1000088_c1_s123_use_e1_exclude_c1_s123[10:0];
wire [10:0] direct_out_b1000088_c1_s125_use_e1_exclude_c1_s125 = direct_out_b1000088_c1_s119_use_e1_exclude_c1_s119[10:0];
wire [10:0] direct_out_b1000088_c1_s126_use_e1_exclude_c1_s126 = direct_out_b1000088_c1_s120_use_e1_exclude_c1_s120[10:0];
wire direct_out_b1000088_c1_s127_use_e1_exclude_c1_s127;
wire direct_out_b1000088_c1_s128_use_e1_exclude_c1_s128;
wire direct_out_b1000088_c1_s129_use_e1_exclude_c1_s129;
wire direct_out_b1000088_c1_s130_use_e1_exclude_c1_s130;
wire direct_out_b1000088_c1_s131_use_e1_exclude_c1_s131 = (direct_out_b1000088_c1_s129_use_e1_exclude_c1_s129 | direct_out_b1000088_c1_s127_use_e1_exclude_c1_s127);
wire direct_out_b1000088_c1_s132_use_e1_exclude_c1_s132 = (direct_out_b1000088_c1_s130_use_e1_exclude_c1_s130 | direct_out_b1000088_c1_s128_use_e1_exclude_c1_s128);
wire direct_out_b1000088_c1_s133_use_e1_exclude_c1_s133;
wire direct_out_b1000088_c1_s134_use_e1_exclude_c1_s134;
wire direct_out_b1000088_c1_s135_use_e1_exclude_c1_s135 = ($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s125_use_e1_exclude_c1_s125}) < $unsigned(32'd1024));
wire direct_out_b1000088_c1_s136_use_e1_exclude_c1_s136;
wire direct_out_b1000088_c1_s137_use_e1_exclude_c1_s137 = ($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s126_use_e1_exclude_c1_s126}) < $unsigned(32'd1024));
wire direct_out_b1000088_c1_s138_use_e1_exclude_c1_s138;
wire direct_out_b1000088_c1_s139_use_e1_exclude_c1_s139 = (direct_out_b1000088_c1_s136_use_e1_exclude_c1_s136 & direct_out_b1000088_c1_s133_use_e1_exclude_c1_s133);
wire direct_out_b1000088_c1_s140_use_e1_exclude_c1_s140 = (direct_out_b1000088_c1_s138_use_e1_exclude_c1_s138 & direct_out_b1000088_c1_s134_use_e1_exclude_c1_s134);
wire direct_out_b1000088_c1_s141_use_e1_exclude_c1_s141;
wire direct_out_b1000088_c1_s143_use_e1_exclude_c1_s143;
wire direct_out_b1000088_c1_s145_use_e1_exclude_c1_s145 = (direct_out_b1000088_c1_s141_use_e1_exclude_c1_s141 & direct_out_b1000088_c1_s139_use_e1_exclude_c1_s139);
wire direct_out_b1000088_c1_s146_use_e1_exclude_c1_s146 = (direct_out_b1000088_c1_s143_use_e1_exclude_c1_s143 & direct_out_b1000088_c1_s140_use_e1_exclude_c1_s140);
wire [31:0] direct_out_b1000088_c1_s149_use_e1_exclude_c1_s149;
wire [31:0] direct_out_b1000088_c1_s150_use_e1_exclude_c1_s150;
wire [20:0] direct_out_b1000088_c1_s151_use_e1_exclude_c1_s151 = (direct_out_b1000088_c1_s149_use_e1_exclude_c1_s149 >> 11);
wire [10:0] direct_out_b1000088_c1_s152_use_e1_exclude_c1_s152 = direct_out_b1000088_c1_s151_use_e1_exclude_c1_s151[10:0];
wire [20:0] direct_out_b1000088_c1_s153_use_e1_exclude_c1_s153 = (direct_out_b1000088_c1_s150_use_e1_exclude_c1_s150 >> 11);
wire [10:0] direct_out_b1000088_c1_s154_use_e1_exclude_c1_s154 = direct_out_b1000088_c1_s153_use_e1_exclude_c1_s153[10:0];
wire [10:0] direct_out_b1000088_c1_s155_use_e1_exclude_c1_s155 = direct_out_b1000088_c1_s149_use_e1_exclude_c1_s149[10:0];
wire [10:0] direct_out_b1000088_c1_s156_use_e1_exclude_c1_s156 = direct_out_b1000088_c1_s150_use_e1_exclude_c1_s150[10:0];
wire direct_out_b1000088_c1_s157_use_e1_exclude_c1_s157;
wire direct_out_b1000088_c1_s158_use_e1_exclude_c1_s158;
wire direct_out_b1000088_c1_s159_use_e1_exclude_c1_s159;
wire direct_out_b1000088_c1_s160_use_e1_exclude_c1_s160;
wire direct_out_b1000088_c1_s161_use_e1_exclude_c1_s161 = (direct_out_b1000088_c1_s159_use_e1_exclude_c1_s159 | direct_out_b1000088_c1_s157_use_e1_exclude_c1_s157);
wire direct_out_b1000088_c1_s162_use_e1_exclude_c1_s162 = (direct_out_b1000088_c1_s160_use_e1_exclude_c1_s160 | direct_out_b1000088_c1_s158_use_e1_exclude_c1_s158);
wire direct_out_b1000088_c1_s163_use_e1_exclude_c1_s163;
wire direct_out_b1000088_c1_s164_use_e1_exclude_c1_s164;
wire direct_out_b1000088_c1_s165_use_e1_exclude_c1_s165 = ($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s155_use_e1_exclude_c1_s155}) < $unsigned(32'd1024));
wire direct_out_b1000088_c1_s166_use_e1_exclude_c1_s166;
wire direct_out_b1000088_c1_s167_use_e1_exclude_c1_s167 = ($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s156_use_e1_exclude_c1_s156}) < $unsigned(32'd1024));
wire direct_out_b1000088_c1_s168_use_e1_exclude_c1_s168;
wire direct_out_b1000088_c1_s169_use_e1_exclude_c1_s169 = (direct_out_b1000088_c1_s166_use_e1_exclude_c1_s166 & direct_out_b1000088_c1_s163_use_e1_exclude_c1_s163);
wire direct_out_b1000088_c1_s170_use_e1_exclude_c1_s170 = (direct_out_b1000088_c1_s168_use_e1_exclude_c1_s168 & direct_out_b1000088_c1_s164_use_e1_exclude_c1_s164);
wire direct_out_b1000088_c1_s171_use_e1_exclude_c1_s171;
wire direct_out_b1000088_c1_s173_use_e1_exclude_c1_s173;
wire direct_out_b1000088_c1_s175_use_e1_exclude_c1_s175 = (direct_out_b1000088_c1_s171_use_e1_exclude_c1_s171 & direct_out_b1000088_c1_s169_use_e1_exclude_c1_s169);
wire direct_out_b1000088_c1_s176_use_e1_exclude_c1_s176 = (direct_out_b1000088_c1_s173_use_e1_exclude_c1_s173 & direct_out_b1000088_c1_s170_use_e1_exclude_c1_s170);
wire [31:0] direct_out_b1000088_c1_s179_use_e1_exclude_c1_s179;
wire [31:0] direct_out_b1000088_c1_s180_use_e1_exclude_c1_s180;
wire [20:0] direct_out_b1000088_c1_s181_use_e1_exclude_c1_s181 = (direct_out_b1000088_c1_s179_use_e1_exclude_c1_s179 >> 11);
wire [10:0] direct_out_b1000088_c1_s182_use_e1_exclude_c1_s182 = direct_out_b1000088_c1_s181_use_e1_exclude_c1_s181[10:0];
wire [20:0] direct_out_b1000088_c1_s183_use_e1_exclude_c1_s183 = (direct_out_b1000088_c1_s180_use_e1_exclude_c1_s180 >> 11);
wire [10:0] direct_out_b1000088_c1_s184_use_e1_exclude_c1_s184 = direct_out_b1000088_c1_s183_use_e1_exclude_c1_s183[10:0];
wire [10:0] direct_out_b1000088_c1_s185_use_e1_exclude_c1_s185 = direct_out_b1000088_c1_s179_use_e1_exclude_c1_s179[10:0];
wire [10:0] direct_out_b1000088_c1_s186_use_e1_exclude_c1_s186 = direct_out_b1000088_c1_s180_use_e1_exclude_c1_s180[10:0];
wire direct_out_b1000088_c1_s187_use_e1_exclude_c1_s187;
wire direct_out_b1000088_c1_s188_use_e1_exclude_c1_s188;
wire direct_out_b1000088_c1_s189_use_e1_exclude_c1_s189;
wire direct_out_b1000088_c1_s190_use_e1_exclude_c1_s190;
wire direct_out_b1000088_c1_s191_use_e1_exclude_c1_s191 = (direct_out_b1000088_c1_s189_use_e1_exclude_c1_s189 | direct_out_b1000088_c1_s187_use_e1_exclude_c1_s187);
wire direct_out_b1000088_c1_s192_use_e1_exclude_c1_s192 = (direct_out_b1000088_c1_s190_use_e1_exclude_c1_s190 | direct_out_b1000088_c1_s188_use_e1_exclude_c1_s188);
wire direct_out_b1000088_c1_s193_use_e1_exclude_c1_s193;
wire direct_out_b1000088_c1_s194_use_e1_exclude_c1_s194;
wire direct_out_b1000088_c1_s195_use_e1_exclude_c1_s195 = ($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s185_use_e1_exclude_c1_s185}) < $unsigned(32'd1024));
wire direct_out_b1000088_c1_s196_use_e1_exclude_c1_s196;
wire direct_out_b1000088_c1_s197_use_e1_exclude_c1_s197 = ($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s186_use_e1_exclude_c1_s186}) < $unsigned(32'd1024));
wire direct_out_b1000088_c1_s198_use_e1_exclude_c1_s198;
wire direct_out_b1000088_c1_s199_use_e1_exclude_c1_s199 = (direct_out_b1000088_c1_s196_use_e1_exclude_c1_s196 & direct_out_b1000088_c1_s193_use_e1_exclude_c1_s193);
wire direct_out_b1000088_c1_s200_use_e1_exclude_c1_s200 = (direct_out_b1000088_c1_s198_use_e1_exclude_c1_s198 & direct_out_b1000088_c1_s194_use_e1_exclude_c1_s194);
wire direct_out_b1000088_c1_s201_use_e1_exclude_c1_s201;
wire direct_out_b1000088_c1_s203_use_e1_exclude_c1_s203;
wire direct_out_b1000088_c1_s205_use_e1_exclude_c1_s205 = (direct_out_b1000088_c1_s201_use_e1_exclude_c1_s201 & direct_out_b1000088_c1_s199_use_e1_exclude_c1_s199);
wire direct_out_b1000088_c1_s206_use_e1_exclude_c1_s206 = (direct_out_b1000088_c1_s203_use_e1_exclude_c1_s203 & direct_out_b1000088_c1_s200_use_e1_exclude_c1_s200);
wire [31:0] direct_out_b1000088_c1_s209_use_e1_exclude_c1_s209;
wire [31:0] direct_out_b1000088_c1_s210_use_e1_exclude_c1_s210;
wire [23:0] direct_out_b1000088_c1_s211_use_e1_exclude_c1_s211 = (direct_out_b1000088_c1_s209_use_e1_exclude_c1_s209 >> 8);
wire [23:0] direct_out_b1000088_c1_s212_use_e1_exclude_c1_s212 = (direct_out_b1000088_c1_s210_use_e1_exclude_c1_s210 >> 8);
wire [31:0] direct_out_b1000088_c1_s213_use_e1_exclude_c1_s213;
wire [31:0] direct_out_b1000088_c1_s214_use_e1_exclude_c1_s214;
wire [15:0] direct_out_b1000088_c1_s215_use_e1_exclude_c1_s215 = (direct_out_b1000088_c1_s213_use_e1_exclude_c1_s213 >> 16);
wire [15:0] direct_out_b1000088_c1_s216_use_e1_exclude_c1_s216 = (direct_out_b1000088_c1_s214_use_e1_exclude_c1_s214 >> 16);
wire [31:0] direct_out_b1000088_c1_s217_use_e1_exclude_c1_s217;
wire [31:0] direct_out_b1000088_c1_s218_use_e1_exclude_c1_s218;
wire [7:0] direct_out_b1000088_c1_s219_use_e1_exclude_c1_s219 = direct_out_b1000088_c1_s217_use_e1_exclude_c1_s217[7:0];
wire [7:0] direct_out_b1000088_c1_s220_use_e1_exclude_c1_s220 = direct_out_b1000088_c1_s218_use_e1_exclude_c1_s218[7:0];
wire direct_out_b1000088_c1_s221_use_e1_exclude_c1_s221 = (|{{24{1'b0}}, direct_out_b1000088_c1_s219_use_e1_exclude_c1_s219});
wire direct_out_b1000088_c1_s222_use_e1_exclude_c1_s222 = (|{{24{1'b0}}, direct_out_b1000088_c1_s220_use_e1_exclude_c1_s220});
wire [9:0] direct_out_b1000088_c1_s225_use_e1_exclude_c1_s225 = ({{2{1'b0}}, direct_out_b1000088_c1_s219_use_e1_exclude_c1_s219} << 2);
wire [9:0] direct_out_b1000088_c1_s226_use_e1_exclude_c1_s226 = ({{2{1'b0}}, direct_out_b1000088_c1_s220_use_e1_exclude_c1_s220} << 2);
wire direct_out_b1000088_c1_s227_use_e1_exclude_c1_s227 = ($unsigned({{22{1'b0}}, direct_out_b1000088_c1_s225_use_e1_exclude_c1_s225}) < $unsigned(32'd231));
wire direct_out_b1000088_c1_s228_use_e1_exclude_c1_s228 = ($unsigned({{22{1'b0}}, direct_out_b1000088_c1_s226_use_e1_exclude_c1_s226}) < $unsigned(32'd231));
wire [7:0] direct_out_b1000088_c1_s229_use_e1_exclude_c1_s229 = (direct_out_b1000088_c1_s227_use_e1_exclude_c1_s227 ? direct_out_b1000088_c1_s225_use_e1_exclude_c1_s225[7:0] : 8'd231);
wire [7:0] direct_out_b1000088_c1_s230_use_e1_exclude_c1_s230 = (direct_out_b1000088_c1_s228_use_e1_exclude_c1_s228 ? direct_out_b1000088_c1_s226_use_e1_exclude_c1_s226[7:0] : 8'd231);
wire [7:0] direct_out_b1000088_c1_s231_use_e1_exclude_c1_s231 = (direct_out_b1000088_c1_s229_use_e1_exclude_c1_s229 + 8'd24);
wire [7:0] direct_out_b1000088_c1_s232_use_e1_exclude_c1_s232 = (direct_out_b1000088_c1_s230_use_e1_exclude_c1_s230 + 8'd24);
wire [31:0] direct_out_b1000088_c1_s234_use_e1_exclude_c1_s234;
wire [15:0] direct_out_b1000088_c1_s235_use_e1_exclude_c1_s235 = (direct_out_b1000088_c1_s234_use_e1_exclude_c1_s234 >> 16);
wire [31:0] direct_out_b1000088_c1_s236_use_e1_exclude_c1_s236;
wire [7:0] direct_out_b1000088_c1_s237_use_e1_exclude_c1_s237 = direct_out_b1000088_c1_s236_use_e1_exclude_c1_s236[7:0];
wire [7:0] direct_out_b1000088_c1_s238_use_e1_exclude_c1_s238;
wire [7:0] direct_out_b1000088_c1_s239_use_e1_exclude_c1_s239;
wire [8:0] direct_out_b1000088_c1_s240_use_e1_exclude_c1_s240 = ({{1{1'b0}}, direct_out_b1000088_c1_s238_use_e1_exclude_c1_s238} | direct_out_b1000088_c1_s0_use_e1_exclude_c1_s0);
wire [8:0] direct_out_b1000088_c1_s241_use_e1_exclude_c1_s241 = ({{1{1'b0}}, direct_out_b1000088_c1_s239_use_e1_exclude_c1_s239} | direct_out_b1000088_c1_s0_use_e1_exclude_c1_s0);
wire [26:0] direct_out_b1000088_c1_s242_use_e1_exclude_c1_s242;
wire direct_out_b1000088_c1_s243_use_e1_exclude_c1_s243 = (!(|{{5{1'b0}}, direct_out_b1000088_c1_s242_use_e1_exclude_c1_s242}));
wire [19:0] direct_out_b1000088_c1_s244_use_e1_exclude_c1_s244;
wire [3:0] direct_out_b1000088_c1_s245_use_e1_exclude_c1_s245 = direct_out_b1000088_c1_s244_use_e1_exclude_c1_s244[3:0];
wire [7:0] direct_out_b1000088_c1_s246_use_e1_exclude_c1_s246;
wire [1:0] direct_out_b1000088_c1_s247_use_e1_exclude_c1_s247 = direct_out_b1000088_c1_s246_use_e1_exclude_c1_s246[1:0];
wire [14:0] direct_out_b1000088_c1_s248_use_e1_exclude_c1_s248;
wire direct_out_b1000088_c1_s249_use_e1_exclude_c1_s249 = direct_out_b1000088_c1_s248_use_e1_exclude_c1_s248[0];
wire [15:0] direct_out_b1000088_c1_s250_use_e1_exclude_c1_s250;
wire direct_out_b1000088_c1_s251_use_e1_exclude_c1_s251 = direct_out_b1000088_c1_s250_use_e1_exclude_c1_s250[0];
wire direct_out_b1000088_c1_s252_use_e1_exclude_c1_s252 = ($unsigned({{28{1'b0}}, direct_out_b1000088_c1_s245_use_e1_exclude_c1_s245}) == $unsigned(32'd15));
wire direct_out_b1000088_c1_s253_use_e1_exclude_c1_s253;
wire direct_out_b1000088_c1_s254_use_e1_exclude_c1_s254;
wire [13:0] direct_out_b1000088_c1_s255_use_e1_exclude_c1_s255;
wire direct_out_b1000088_c1_s256_use_e1_exclude_c1_s256 = direct_out_b1000088_c1_s255_use_e1_exclude_c1_s255[0];
wire direct_out_b1000088_c1_s257_use_e1_exclude_c1_s257 = ($unsigned({{30{1'b0}}, direct_out_b1000088_c1_s247_use_e1_exclude_c1_s247}) == $unsigned(32'd1));
wire [12:0] direct_out_b1000088_c1_s258_use_e1_exclude_c1_s258;
wire direct_out_b1000088_c1_s259_use_e1_exclude_c1_s259 = direct_out_b1000088_c1_s258_use_e1_exclude_c1_s258[0];
wire direct_out_b1000088_c1_s260_use_e1_exclude_c1_s260 = ($unsigned({{30{1'b0}}, direct_out_b1000088_c1_s247_use_e1_exclude_c1_s247}) == $unsigned(32'd2));
wire direct_out_b1000088_c1_s261_use_e1_exclude_c1_s261 = (direct_out_b1000088_c1_s254_use_e1_exclude_c1_s254 | direct_out_b1000088_c1_s253_use_e1_exclude_c1_s253);
wire direct_out_b1000088_c1_s262_use_e1_exclude_c1_s262;
wire direct_out_b1000088_c1_s263_use_e1_exclude_c1_s263;
wire direct_out_b1000088_c1_s264_use_e1_exclude_c1_s264;
wire direct_out_b1000088_c1_s265_use_e1_exclude_c1_s265;
wire direct_out_b1000088_c1_s266_use_e1_exclude_c1_s266 = (direct_out_b1000088_c1_s262_use_e1_exclude_c1_s262 | direct_out_b1000088_c1_s261_use_e1_exclude_c1_s261);
wire direct_out_b1000088_c1_s267_use_e1_exclude_c1_s267 = (direct_out_b1000088_c1_s263_use_e1_exclude_c1_s263 | direct_out_b1000088_c1_s261_use_e1_exclude_c1_s261);
wire direct_out_b1000088_c1_s268_use_e1_exclude_c1_s268 = (direct_out_b1000088_c1_s265_use_e1_exclude_c1_s265 | direct_out_b1000088_c1_s264_use_e1_exclude_c1_s264);
wire direct_out_b1000088_c1_s269_use_e1_exclude_c1_s269 = (!(|{{28{1'b0}}, direct_out_b1000088_c1_s245_use_e1_exclude_c1_s245}));
wire direct_out_b1000088_c1_s270_use_e1_exclude_c1_s270 = (direct_out_b1000088_c1_s268_use_e1_exclude_c1_s268 | direct_out_b1000088_c1_s266_use_e1_exclude_c1_s266);
wire direct_out_b1000088_c1_s271_use_e1_exclude_c1_s271 = (direct_out_b1000088_c1_s268_use_e1_exclude_c1_s268 | direct_out_b1000088_c1_s267_use_e1_exclude_c1_s267);
wire [11:0] direct_out_b1000088_c1_s272_use_e1_exclude_c1_s272;
wire [3:0] direct_out_b1000088_c1_s273_use_e1_exclude_c1_s273 = direct_out_b1000088_c1_s272_use_e1_exclude_c1_s272[3:0];
wire [31:0] direct_out_b1000088_c1_s274_use_e1_exclude_c1_s274;
wire [10:0] direct_out_b1000088_c1_s275_use_e1_exclude_c1_s275 = (direct_out_b1000088_c1_s274_use_e1_exclude_c1_s274[10:0] & 11'd2032);
wire [10:0] direct_out_b1000088_c1_s276_use_e1_exclude_c1_s276;
wire [7:0] direct_out_b1000088_c1_s278_use_e1_exclude_c1_s278;
wire [6:0] direct_out_b1000088_c1_s279_use_e1_exclude_c1_s279 = (direct_out_b1000088_c1_s278_use_e1_exclude_c1_s278 >> 1);
wire [6:0] direct_out_b1000088_c1_s280_use_e1_exclude_c1_s280 = (direct_out_b1000088_c1_s243_use_e1_exclude_c1_s243 ? 7'd0 : direct_out_b1000088_c1_s279_use_e1_exclude_c1_s279);
wire [24:0] direct_out_b1000088_c1_s286_use_e1_exclude_c1_s286;
wire [4:0] direct_out_b1000088_c1_s287_use_e1_exclude_c1_s287 = direct_out_b1000088_c1_s286_use_e1_exclude_c1_s286[4:0];
wire [15:0] direct_out_b1000088_c2_s43_use_e2_exclude_c2_s43;
wire [4:0] direct_out_b1000088_c2_s44_use_e2_exclude_c2_s44 = direct_out_b1000088_c2_s43_use_e2_exclude_c2_s43[4:0];
wire [6:0] direct_out_b1000088_c2_s45_use_e2_exclude_c2_s45 = ({{2{1'b0}}, direct_out_b1000088_c2_s44_use_e2_exclude_c2_s44} << 2);
wire [4:0] direct_out_b1000088_c2_s47_use_e2_exclude_c2_s47 = (direct_out_b1000088_c2_s43_use_e2_exclude_c2_s43 >> 11);
wire [6:0] direct_out_b1000088_c2_s48_use_e2_exclude_c2_s48 = ({{2{1'b0}}, direct_out_b1000088_c2_s47_use_e2_exclude_c2_s47} << 2);
wire [10:0] direct_out_b1000088_c2_s49_use_e2_exclude_c2_s49 = (direct_out_b1000088_c2_s43_use_e2_exclude_c2_s43 >> 5);
wire [5:0] direct_out_b1000088_c2_s50_use_e2_exclude_c2_s50 = direct_out_b1000088_c2_s49_use_e2_exclude_c2_s49[5:0];
wire [7:0] direct_out_b1000088_c2_s51_use_e2_exclude_c2_s51 = ({{2{1'b0}}, direct_out_b1000088_c2_s50_use_e2_exclude_c2_s50} << 2);
wire [6:0] direct_out_b1000088_c2_s52_use_e2_exclude_c2_s52 = (direct_out_b1000088_c2_s45_use_e2_exclude_c2_s45 - {{2{1'b0}}, direct_out_b1000088_c2_s44_use_e2_exclude_c2_s44});
wire [6:0] direct_out_b1000088_c2_s53_use_e2_exclude_c2_s53 = (direct_out_b1000088_c2_s48_use_e2_exclude_c2_s48 - {{2{1'b0}}, direct_out_b1000088_c2_s47_use_e2_exclude_c2_s47});
wire [7:0] direct_out_b1000088_c2_s54_use_e2_exclude_c2_s54 = (direct_out_b1000088_c2_s51_use_e2_exclude_c2_s51 - {{2{1'b0}}, direct_out_b1000088_c2_s50_use_e2_exclude_c2_s50});
wire [15:0] direct_out_b1000088_c2_s64_use_e2_exclude_c2_s64;
wire [4:0] direct_out_b1000088_c2_s65_use_e2_exclude_c2_s65 = direct_out_b1000088_c2_s64_use_e2_exclude_c2_s64[4:0];
wire [6:0] direct_out_b1000088_c2_s66_use_e2_exclude_c2_s66 = ({{2{1'b0}}, direct_out_b1000088_c2_s65_use_e2_exclude_c2_s65} << 2);
wire [4:0] direct_out_b1000088_c2_s68_use_e2_exclude_c2_s68 = (direct_out_b1000088_c2_s64_use_e2_exclude_c2_s64 >> 11);
wire [6:0] direct_out_b1000088_c2_s69_use_e2_exclude_c2_s69 = ({{2{1'b0}}, direct_out_b1000088_c2_s68_use_e2_exclude_c2_s68} << 2);
wire [10:0] direct_out_b1000088_c2_s70_use_e2_exclude_c2_s70 = (direct_out_b1000088_c2_s64_use_e2_exclude_c2_s64 >> 5);
wire [5:0] direct_out_b1000088_c2_s71_use_e2_exclude_c2_s71 = direct_out_b1000088_c2_s70_use_e2_exclude_c2_s70[5:0];
wire [7:0] direct_out_b1000088_c2_s72_use_e2_exclude_c2_s72 = ({{2{1'b0}}, direct_out_b1000088_c2_s71_use_e2_exclude_c2_s71} << 2);
wire [6:0] direct_out_b1000088_c2_s73_use_e2_exclude_c2_s73 = (direct_out_b1000088_c2_s66_use_e2_exclude_c2_s66 - {{2{1'b0}}, direct_out_b1000088_c2_s65_use_e2_exclude_c2_s65});
wire [6:0] direct_out_b1000088_c2_s74_use_e2_exclude_c2_s74 = (direct_out_b1000088_c2_s69_use_e2_exclude_c2_s69 - {{2{1'b0}}, direct_out_b1000088_c2_s68_use_e2_exclude_c2_s68});
wire [7:0] direct_out_b1000088_c2_s75_use_e2_exclude_c2_s75 = (direct_out_b1000088_c2_s72_use_e2_exclude_c2_s72 - {{2{1'b0}}, direct_out_b1000088_c2_s71_use_e2_exclude_c2_s71});
wire [7:0] direct_out_b1000088_c3_s0_use_e3_exclude_c3_s0;
wire [6:0] direct_out_b1000088_c3_s1_use_e3_exclude_c3_s1;
wire [4:0] direct_out_b1000088_c3_s3_use_e3_exclude_c3_s3 = (direct_out_b1000088_c3_s1_use_e3_exclude_c3_s1 >> 2);
wire [10:0] direct_out_b1000088_c3_s4_use_e3_exclude_c3_s4 = ({{3{1'b0}}, direct_out_b1000088_c3_s0_use_e3_exclude_c3_s0} << 3);
wire [10:0] direct_out_b1000088_c3_s5_use_e3_exclude_c3_s5 = (direct_out_b1000088_c3_s4_use_e3_exclude_c3_s4 & 11'd2016);
wire [10:0] direct_out_b1000088_c3_s6_use_e3_exclude_c3_s6 = ({{6{1'b0}}, direct_out_b1000088_c3_s3_use_e3_exclude_c3_s3} | direct_out_b1000088_c3_s5_use_e3_exclude_c3_s5);
wire [6:0] direct_out_b1000088_c3_s7_use_e3_exclude_c3_s7;
wire [15:0] direct_out_b1000088_c3_s8_use_e3_exclude_c3_s8 = ({{9{1'b0}}, direct_out_b1000088_c3_s7_use_e3_exclude_c3_s7} << 9);
wire [15:0] direct_out_b1000088_c3_s9_use_e3_exclude_c3_s9 = (direct_out_b1000088_c3_s8_use_e3_exclude_c3_s8 & 16'd63488);
wire [15:0] direct_out_b1000088_c3_s10_use_e3_exclude_c3_s10 = (direct_out_b1000088_c3_s9_use_e3_exclude_c3_s9 | {{5{1'b0}}, direct_out_b1000088_c3_s6_use_e3_exclude_c3_s6});
wire [15:0] direct_out_b1000088_c3_s14_use_e3_exclude_c3_s14;
wire [4:0] direct_out_b1000088_c3_s15_use_e3_exclude_c3_s15 = direct_out_b1000088_c3_s14_use_e3_exclude_c3_s14[4:0];
wire [6:0] direct_out_b1000088_c3_s16_use_e3_exclude_c3_s16 = ({{2{1'b0}}, direct_out_b1000088_c3_s15_use_e3_exclude_c3_s15} << 2);
wire [4:0] direct_out_b1000088_c3_s18_use_e3_exclude_c3_s18 = (direct_out_b1000088_c3_s14_use_e3_exclude_c3_s14 >> 11);
wire [6:0] direct_out_b1000088_c3_s19_use_e3_exclude_c3_s19 = ({{2{1'b0}}, direct_out_b1000088_c3_s18_use_e3_exclude_c3_s18} << 2);
wire [10:0] direct_out_b1000088_c3_s20_use_e3_exclude_c3_s20 = (direct_out_b1000088_c3_s14_use_e3_exclude_c3_s14 >> 5);
wire [5:0] direct_out_b1000088_c3_s21_use_e3_exclude_c3_s21 = direct_out_b1000088_c3_s20_use_e3_exclude_c3_s20[5:0];
wire [7:0] direct_out_b1000088_c3_s22_use_e3_exclude_c3_s22 = ({{2{1'b0}}, direct_out_b1000088_c3_s21_use_e3_exclude_c3_s21} << 2);
wire [6:0] direct_out_b1000088_c3_s23_use_e3_exclude_c3_s23 = (direct_out_b1000088_c3_s16_use_e3_exclude_c3_s16 - {{2{1'b0}}, direct_out_b1000088_c3_s15_use_e3_exclude_c3_s15});
wire [6:0] direct_out_b1000088_c3_s24_use_e3_exclude_c3_s24 = (direct_out_b1000088_c3_s19_use_e3_exclude_c3_s19 - {{2{1'b0}}, direct_out_b1000088_c3_s18_use_e3_exclude_c3_s18});
wire [7:0] direct_out_b1000088_c3_s25_use_e3_exclude_c3_s25 = (direct_out_b1000088_c3_s22_use_e3_exclude_c3_s22 - {{2{1'b0}}, direct_out_b1000088_c3_s21_use_e3_exclude_c3_s21});
wire [7:0] direct_out_b1000088_c3_s26_use_e3_exclude_c3_s26;
wire [6:0] direct_out_b1000088_c3_s27_use_e3_exclude_c3_s27;
wire [4:0] direct_out_b1000088_c3_s29_use_e3_exclude_c3_s29 = (direct_out_b1000088_c3_s27_use_e3_exclude_c3_s27 >> 2);
wire [10:0] direct_out_b1000088_c3_s30_use_e3_exclude_c3_s30 = ({{3{1'b0}}, direct_out_b1000088_c3_s26_use_e3_exclude_c3_s26} << 3);
wire [10:0] direct_out_b1000088_c3_s31_use_e3_exclude_c3_s31 = (direct_out_b1000088_c3_s30_use_e3_exclude_c3_s30 & 11'd2016);
wire [10:0] direct_out_b1000088_c3_s32_use_e3_exclude_c3_s32 = ({{6{1'b0}}, direct_out_b1000088_c3_s29_use_e3_exclude_c3_s29} | direct_out_b1000088_c3_s31_use_e3_exclude_c3_s31);
wire [6:0] direct_out_b1000088_c3_s33_use_e3_exclude_c3_s33;
wire [15:0] direct_out_b1000088_c3_s34_use_e3_exclude_c3_s34 = ({{9{1'b0}}, direct_out_b1000088_c3_s33_use_e3_exclude_c3_s33} << 9);
wire [15:0] direct_out_b1000088_c3_s35_use_e3_exclude_c3_s35 = (direct_out_b1000088_c3_s34_use_e3_exclude_c3_s34 & 16'd63488);
wire [15:0] direct_out_b1000088_c3_s36_use_e3_exclude_c3_s36 = (direct_out_b1000088_c3_s35_use_e3_exclude_c3_s35 | {{5{1'b0}}, direct_out_b1000088_c3_s32_use_e3_exclude_c3_s32});
wire [7:0] direct_out_b1000088_c3_s40_use_e3_exclude_c3_s40;
wire [6:0] direct_out_b1000088_c3_s41_use_e3_exclude_c3_s41;
wire [4:0] direct_out_b1000088_c3_s43_use_e3_exclude_c3_s43 = (direct_out_b1000088_c3_s41_use_e3_exclude_c3_s41 >> 2);
wire [10:0] direct_out_b1000088_c3_s44_use_e3_exclude_c3_s44 = ({{3{1'b0}}, direct_out_b1000088_c3_s40_use_e3_exclude_c3_s40} << 3);
wire [10:0] direct_out_b1000088_c3_s45_use_e3_exclude_c3_s45 = (direct_out_b1000088_c3_s44_use_e3_exclude_c3_s44 & 11'd2016);
wire [10:0] direct_out_b1000088_c3_s46_use_e3_exclude_c3_s46 = ({{6{1'b0}}, direct_out_b1000088_c3_s43_use_e3_exclude_c3_s43} | direct_out_b1000088_c3_s45_use_e3_exclude_c3_s45);
wire [6:0] direct_out_b1000088_c3_s47_use_e3_exclude_c3_s47;
wire [15:0] direct_out_b1000088_c3_s48_use_e3_exclude_c3_s48 = ({{9{1'b0}}, direct_out_b1000088_c3_s47_use_e3_exclude_c3_s47} << 9);
wire [15:0] direct_out_b1000088_c3_s49_use_e3_exclude_c3_s49 = (direct_out_b1000088_c3_s48_use_e3_exclude_c3_s48 & 16'd63488);
wire [15:0] direct_out_b1000088_c3_s50_use_e3_exclude_c3_s50 = (direct_out_b1000088_c3_s49_use_e3_exclude_c3_s49 | {{5{1'b0}}, direct_out_b1000088_c3_s46_use_e3_exclude_c3_s46});
wire [15:0] direct_out_b1000088_c3_s54_use_e3_exclude_c3_s54;
wire [4:0] direct_out_b1000088_c3_s55_use_e3_exclude_c3_s55 = direct_out_b1000088_c3_s54_use_e3_exclude_c3_s54[4:0];
wire [6:0] direct_out_b1000088_c3_s56_use_e3_exclude_c3_s56 = ({{2{1'b0}}, direct_out_b1000088_c3_s55_use_e3_exclude_c3_s55} << 2);
wire [4:0] direct_out_b1000088_c3_s58_use_e3_exclude_c3_s58 = (direct_out_b1000088_c3_s54_use_e3_exclude_c3_s54 >> 11);
wire [6:0] direct_out_b1000088_c3_s59_use_e3_exclude_c3_s59 = ({{2{1'b0}}, direct_out_b1000088_c3_s58_use_e3_exclude_c3_s58} << 2);
wire [10:0] direct_out_b1000088_c3_s60_use_e3_exclude_c3_s60 = (direct_out_b1000088_c3_s54_use_e3_exclude_c3_s54 >> 5);
wire [5:0] direct_out_b1000088_c3_s61_use_e3_exclude_c3_s61 = direct_out_b1000088_c3_s60_use_e3_exclude_c3_s60[5:0];
wire [7:0] direct_out_b1000088_c3_s62_use_e3_exclude_c3_s62 = ({{2{1'b0}}, direct_out_b1000088_c3_s61_use_e3_exclude_c3_s61} << 2);
wire [6:0] direct_out_b1000088_c3_s63_use_e3_exclude_c3_s63 = (direct_out_b1000088_c3_s56_use_e3_exclude_c3_s56 - {{2{1'b0}}, direct_out_b1000088_c3_s55_use_e3_exclude_c3_s55});
wire [6:0] direct_out_b1000088_c3_s64_use_e3_exclude_c3_s64 = (direct_out_b1000088_c3_s59_use_e3_exclude_c3_s59 - {{2{1'b0}}, direct_out_b1000088_c3_s58_use_e3_exclude_c3_s58});
wire [7:0] direct_out_b1000088_c3_s65_use_e3_exclude_c3_s65 = (direct_out_b1000088_c3_s62_use_e3_exclude_c3_s62 - {{2{1'b0}}, direct_out_b1000088_c3_s61_use_e3_exclude_c3_s61});
wire [7:0] direct_out_b1000088_c3_s66_use_e3_exclude_c3_s66;
wire [6:0] direct_out_b1000088_c3_s67_use_e3_exclude_c3_s67;
wire [4:0] direct_out_b1000088_c3_s69_use_e3_exclude_c3_s69 = (direct_out_b1000088_c3_s67_use_e3_exclude_c3_s67 >> 2);
wire [10:0] direct_out_b1000088_c3_s70_use_e3_exclude_c3_s70 = ({{3{1'b0}}, direct_out_b1000088_c3_s66_use_e3_exclude_c3_s66} << 3);
wire [10:0] direct_out_b1000088_c3_s71_use_e3_exclude_c3_s71 = (direct_out_b1000088_c3_s70_use_e3_exclude_c3_s70 & 11'd2016);
wire [10:0] direct_out_b1000088_c3_s72_use_e3_exclude_c3_s72 = ({{6{1'b0}}, direct_out_b1000088_c3_s69_use_e3_exclude_c3_s69} | direct_out_b1000088_c3_s71_use_e3_exclude_c3_s71);
wire [6:0] direct_out_b1000088_c3_s73_use_e3_exclude_c3_s73;
wire [15:0] direct_out_b1000088_c3_s74_use_e3_exclude_c3_s74 = ({{9{1'b0}}, direct_out_b1000088_c3_s73_use_e3_exclude_c3_s73} << 9);
wire [15:0] direct_out_b1000088_c3_s75_use_e3_exclude_c3_s75 = (direct_out_b1000088_c3_s74_use_e3_exclude_c3_s74 & 16'd63488);
wire [15:0] direct_out_b1000088_c3_s76_use_e3_exclude_c3_s76 = (direct_out_b1000088_c3_s75_use_e3_exclude_c3_s75 | {{5{1'b0}}, direct_out_b1000088_c3_s72_use_e3_exclude_c3_s72});
wire [15:0] direct_out_b1000088_c4_s0_use_e4_exclude_c4_s0;
wire [4:0] direct_out_b1000088_c4_s1_use_e4_exclude_c4_s1 = direct_out_b1000088_c4_s0_use_e4_exclude_c4_s0[4:0];
wire [6:0] direct_out_b1000088_c4_s2_use_e4_exclude_c4_s2 = ({{2{1'b0}}, direct_out_b1000088_c4_s1_use_e4_exclude_c4_s1} << 2);
wire [4:0] direct_out_b1000088_c4_s4_use_e4_exclude_c4_s4 = (direct_out_b1000088_c4_s0_use_e4_exclude_c4_s0 >> 11);
wire [6:0] direct_out_b1000088_c4_s5_use_e4_exclude_c4_s5 = ({{2{1'b0}}, direct_out_b1000088_c4_s4_use_e4_exclude_c4_s4} << 2);
wire [10:0] direct_out_b1000088_c4_s6_use_e4_exclude_c4_s6 = (direct_out_b1000088_c4_s0_use_e4_exclude_c4_s0 >> 5);
wire [5:0] direct_out_b1000088_c4_s7_use_e4_exclude_c4_s7 = direct_out_b1000088_c4_s6_use_e4_exclude_c4_s6[5:0];
wire [7:0] direct_out_b1000088_c4_s8_use_e4_exclude_c4_s8 = ({{2{1'b0}}, direct_out_b1000088_c4_s7_use_e4_exclude_c4_s7} << 2);
wire [6:0] direct_out_b1000088_c4_s9_use_e4_exclude_c4_s9 = (direct_out_b1000088_c4_s2_use_e4_exclude_c4_s2 - {{2{1'b0}}, direct_out_b1000088_c4_s1_use_e4_exclude_c4_s1});
wire [6:0] direct_out_b1000088_c4_s10_use_e4_exclude_c4_s10 = (direct_out_b1000088_c4_s5_use_e4_exclude_c4_s5 - {{2{1'b0}}, direct_out_b1000088_c4_s4_use_e4_exclude_c4_s4});
wire [7:0] direct_out_b1000088_c4_s11_use_e4_exclude_c4_s11 = (direct_out_b1000088_c4_s8_use_e4_exclude_c4_s8 - {{2{1'b0}}, direct_out_b1000088_c4_s7_use_e4_exclude_c4_s7});
wire [7:0] direct_out_b1000088_c4_s12_use_e4_exclude_c4_s12;
wire [6:0] direct_out_b1000088_c4_s13_use_e4_exclude_c4_s13;
wire [4:0] direct_out_b1000088_c4_s15_use_e4_exclude_c4_s15 = (direct_out_b1000088_c4_s13_use_e4_exclude_c4_s13 >> 2);
wire [10:0] direct_out_b1000088_c4_s16_use_e4_exclude_c4_s16 = ({{3{1'b0}}, direct_out_b1000088_c4_s12_use_e4_exclude_c4_s12} << 3);
wire [10:0] direct_out_b1000088_c4_s17_use_e4_exclude_c4_s17 = (direct_out_b1000088_c4_s16_use_e4_exclude_c4_s16 & 11'd2016);
wire [10:0] direct_out_b1000088_c4_s18_use_e4_exclude_c4_s18 = ({{6{1'b0}}, direct_out_b1000088_c4_s15_use_e4_exclude_c4_s15} | direct_out_b1000088_c4_s17_use_e4_exclude_c4_s17);
wire [6:0] direct_out_b1000088_c4_s19_use_e4_exclude_c4_s19;
wire [15:0] direct_out_b1000088_c4_s20_use_e4_exclude_c4_s20 = ({{9{1'b0}}, direct_out_b1000088_c4_s19_use_e4_exclude_c4_s19} << 9);
wire [15:0] direct_out_b1000088_c4_s21_use_e4_exclude_c4_s21 = (direct_out_b1000088_c4_s20_use_e4_exclude_c4_s20 & 16'd63488);
wire [15:0] direct_out_b1000088_c4_s22_use_e4_exclude_c4_s22 = (direct_out_b1000088_c4_s21_use_e4_exclude_c4_s21 | {{5{1'b0}}, direct_out_b1000088_c4_s18_use_e4_exclude_c4_s18});
wire [15:0] direct_out_b1000088_c4_s26_use_e4_exclude_c4_s26;
wire [4:0] direct_out_b1000088_c4_s27_use_e4_exclude_c4_s27 = direct_out_b1000088_c4_s26_use_e4_exclude_c4_s26[4:0];
wire [6:0] direct_out_b1000088_c4_s28_use_e4_exclude_c4_s28 = ({{2{1'b0}}, direct_out_b1000088_c4_s27_use_e4_exclude_c4_s27} << 2);
wire [4:0] direct_out_b1000088_c4_s30_use_e4_exclude_c4_s30 = (direct_out_b1000088_c4_s26_use_e4_exclude_c4_s26 >> 11);
wire [6:0] direct_out_b1000088_c4_s31_use_e4_exclude_c4_s31 = ({{2{1'b0}}, direct_out_b1000088_c4_s30_use_e4_exclude_c4_s30} << 2);
wire [10:0] direct_out_b1000088_c4_s32_use_e4_exclude_c4_s32 = (direct_out_b1000088_c4_s26_use_e4_exclude_c4_s26 >> 5);
wire [5:0] direct_out_b1000088_c4_s33_use_e4_exclude_c4_s33 = direct_out_b1000088_c4_s32_use_e4_exclude_c4_s32[5:0];
wire [7:0] direct_out_b1000088_c4_s34_use_e4_exclude_c4_s34 = ({{2{1'b0}}, direct_out_b1000088_c4_s33_use_e4_exclude_c4_s33} << 2);
wire [6:0] direct_out_b1000088_c4_s35_use_e4_exclude_c4_s35 = (direct_out_b1000088_c4_s28_use_e4_exclude_c4_s28 - {{2{1'b0}}, direct_out_b1000088_c4_s27_use_e4_exclude_c4_s27});
wire [6:0] direct_out_b1000088_c4_s36_use_e4_exclude_c4_s36 = (direct_out_b1000088_c4_s31_use_e4_exclude_c4_s31 - {{2{1'b0}}, direct_out_b1000088_c4_s30_use_e4_exclude_c4_s30});
wire [7:0] direct_out_b1000088_c4_s37_use_e4_exclude_c4_s37 = (direct_out_b1000088_c4_s34_use_e4_exclude_c4_s34 - {{2{1'b0}}, direct_out_b1000088_c4_s33_use_e4_exclude_c4_s33});
wire [15:0] direct_out_b1000088_c4_s39_use_e4_exclude_c4_s39;
wire [4:0] direct_out_b1000088_c4_s40_use_e4_exclude_c4_s40 = direct_out_b1000088_c4_s39_use_e4_exclude_c4_s39[4:0];
wire [6:0] direct_out_b1000088_c4_s41_use_e4_exclude_c4_s41 = ({{2{1'b0}}, direct_out_b1000088_c4_s40_use_e4_exclude_c4_s40} << 2);
wire [4:0] direct_out_b1000088_c4_s43_use_e4_exclude_c4_s43 = (direct_out_b1000088_c4_s39_use_e4_exclude_c4_s39 >> 11);
wire [6:0] direct_out_b1000088_c4_s44_use_e4_exclude_c4_s44 = ({{2{1'b0}}, direct_out_b1000088_c4_s43_use_e4_exclude_c4_s43} << 2);
wire [10:0] direct_out_b1000088_c4_s45_use_e4_exclude_c4_s45 = (direct_out_b1000088_c4_s39_use_e4_exclude_c4_s39 >> 5);
wire [5:0] direct_out_b1000088_c4_s46_use_e4_exclude_c4_s46 = direct_out_b1000088_c4_s45_use_e4_exclude_c4_s45[5:0];
wire [7:0] direct_out_b1000088_c4_s47_use_e4_exclude_c4_s47 = ({{2{1'b0}}, direct_out_b1000088_c4_s46_use_e4_exclude_c4_s46} << 2);
wire [6:0] direct_out_b1000088_c4_s48_use_e4_exclude_c4_s48 = (direct_out_b1000088_c4_s41_use_e4_exclude_c4_s41 - {{2{1'b0}}, direct_out_b1000088_c4_s40_use_e4_exclude_c4_s40});
wire [6:0] direct_out_b1000088_c4_s49_use_e4_exclude_c4_s49 = (direct_out_b1000088_c4_s44_use_e4_exclude_c4_s44 - {{2{1'b0}}, direct_out_b1000088_c4_s43_use_e4_exclude_c4_s43});
wire [7:0] direct_out_b1000088_c4_s50_use_e4_exclude_c4_s50 = (direct_out_b1000088_c4_s47_use_e4_exclude_c4_s47 - {{2{1'b0}}, direct_out_b1000088_c4_s46_use_e4_exclude_c4_s46});
wire [7:0] direct_out_b1000088_c4_s51_use_e4_exclude_c4_s51;
wire [6:0] direct_out_b1000088_c4_s52_use_e4_exclude_c4_s52;
wire [4:0] direct_out_b1000088_c4_s54_use_e4_exclude_c4_s54 = (direct_out_b1000088_c4_s52_use_e4_exclude_c4_s52 >> 2);
wire [10:0] direct_out_b1000088_c4_s55_use_e4_exclude_c4_s55 = ({{3{1'b0}}, direct_out_b1000088_c4_s51_use_e4_exclude_c4_s51} << 3);
wire [10:0] direct_out_b1000088_c4_s56_use_e4_exclude_c4_s56 = (direct_out_b1000088_c4_s55_use_e4_exclude_c4_s55 & 11'd2016);
wire [10:0] direct_out_b1000088_c4_s57_use_e4_exclude_c4_s57 = ({{6{1'b0}}, direct_out_b1000088_c4_s54_use_e4_exclude_c4_s54} | direct_out_b1000088_c4_s56_use_e4_exclude_c4_s56);
wire [6:0] direct_out_b1000088_c4_s58_use_e4_exclude_c4_s58;
wire [15:0] direct_out_b1000088_c4_s59_use_e4_exclude_c4_s59 = ({{9{1'b0}}, direct_out_b1000088_c4_s58_use_e4_exclude_c4_s58} << 9);
wire [15:0] direct_out_b1000088_c4_s60_use_e4_exclude_c4_s60 = (direct_out_b1000088_c4_s59_use_e4_exclude_c4_s59 & 16'd63488);
wire [15:0] direct_out_b1000088_c4_s61_use_e4_exclude_c4_s61 = (direct_out_b1000088_c4_s60_use_e4_exclude_c4_s60 | {{5{1'b0}}, direct_out_b1000088_c4_s57_use_e4_exclude_c4_s57});
wire [15:0] direct_out_b1000088_c4_s65_use_e4_exclude_c4_s65;
wire [4:0] direct_out_b1000088_c4_s66_use_e4_exclude_c4_s66 = direct_out_b1000088_c4_s65_use_e4_exclude_c4_s65[4:0];
wire [6:0] direct_out_b1000088_c4_s67_use_e4_exclude_c4_s67 = ({{2{1'b0}}, direct_out_b1000088_c4_s66_use_e4_exclude_c4_s66} << 2);
wire [4:0] direct_out_b1000088_c4_s69_use_e4_exclude_c4_s69 = (direct_out_b1000088_c4_s65_use_e4_exclude_c4_s65 >> 11);
wire [6:0] direct_out_b1000088_c4_s70_use_e4_exclude_c4_s70 = ({{2{1'b0}}, direct_out_b1000088_c4_s69_use_e4_exclude_c4_s69} << 2);
wire [10:0] direct_out_b1000088_c4_s71_use_e4_exclude_c4_s71 = (direct_out_b1000088_c4_s65_use_e4_exclude_c4_s65 >> 5);
wire [5:0] direct_out_b1000088_c4_s72_use_e4_exclude_c4_s72 = direct_out_b1000088_c4_s71_use_e4_exclude_c4_s71[5:0];
wire [7:0] direct_out_b1000088_c4_s73_use_e4_exclude_c4_s73 = ({{2{1'b0}}, direct_out_b1000088_c4_s72_use_e4_exclude_c4_s72} << 2);
wire [6:0] direct_out_b1000088_c4_s74_use_e4_exclude_c4_s74 = (direct_out_b1000088_c4_s67_use_e4_exclude_c4_s67 - {{2{1'b0}}, direct_out_b1000088_c4_s66_use_e4_exclude_c4_s66});
wire [6:0] direct_out_b1000088_c4_s75_use_e4_exclude_c4_s75 = (direct_out_b1000088_c4_s70_use_e4_exclude_c4_s70 - {{2{1'b0}}, direct_out_b1000088_c4_s69_use_e4_exclude_c4_s69});
wire [7:0] direct_out_b1000088_c4_s76_use_e4_exclude_c4_s76 = (direct_out_b1000088_c4_s73_use_e4_exclude_c4_s73 - {{2{1'b0}}, direct_out_b1000088_c4_s72_use_e4_exclude_c4_s72});
wire [6:0] direct_out_b1000088_c5_s0_use_e5_exclude_c5_s0;
wire [4:0] direct_out_b1000088_c5_s2_use_e5_exclude_c5_s2 = (direct_out_b1000088_c5_s0_use_e5_exclude_c5_s0 >> 2);
wire [10:0] direct_out_b1000088_c5_s3_use_e5_exclude_c5_s3;
wire [10:0] direct_out_b1000088_c5_s4_use_e5_exclude_c5_s4 = (direct_out_b1000088_c5_s3_use_e5_exclude_c5_s3 & 11'd2016);
wire [10:0] direct_out_b1000088_c5_s5_use_e5_exclude_c5_s5 = ({{6{1'b0}}, direct_out_b1000088_c5_s2_use_e5_exclude_c5_s2} | direct_out_b1000088_c5_s4_use_e5_exclude_c5_s4);
wire [6:0] direct_out_b1000088_c5_s6_use_e5_exclude_c5_s6;
wire [15:0] direct_out_b1000088_c5_s7_use_e5_exclude_c5_s7 = ({{9{1'b0}}, direct_out_b1000088_c5_s6_use_e5_exclude_c5_s6} << 9);
wire [15:0] direct_out_b1000088_c5_s8_use_e5_exclude_c5_s8 = (direct_out_b1000088_c5_s7_use_e5_exclude_c5_s7 & 16'd63488);
wire [15:0] direct_out_b1000088_c5_s9_use_e5_exclude_c5_s9 = (direct_out_b1000088_c5_s8_use_e5_exclude_c5_s8 | {{5{1'b0}}, direct_out_b1000088_c5_s5_use_e5_exclude_c5_s5});
wire [6:0] direct_out_b1000088_c5_s22_use_e5_exclude_c5_s22;
wire [4:0] direct_out_b1000088_c5_s24_use_e5_exclude_c5_s24 = (direct_out_b1000088_c5_s22_use_e5_exclude_c5_s22 >> 2);
wire [10:0] direct_out_b1000088_c5_s25_use_e5_exclude_c5_s25;
wire [10:0] direct_out_b1000088_c5_s26_use_e5_exclude_c5_s26 = (direct_out_b1000088_c5_s25_use_e5_exclude_c5_s25 & 11'd2016);
wire [10:0] direct_out_b1000088_c5_s27_use_e5_exclude_c5_s27 = ({{6{1'b0}}, direct_out_b1000088_c5_s24_use_e5_exclude_c5_s24} | direct_out_b1000088_c5_s26_use_e5_exclude_c5_s26);
wire [6:0] direct_out_b1000088_c5_s28_use_e5_exclude_c5_s28;
wire [15:0] direct_out_b1000088_c5_s29_use_e5_exclude_c5_s29 = ({{9{1'b0}}, direct_out_b1000088_c5_s28_use_e5_exclude_c5_s28} << 9);
wire [15:0] direct_out_b1000088_c5_s30_use_e5_exclude_c5_s30 = (direct_out_b1000088_c5_s29_use_e5_exclude_c5_s29 & 16'd63488);
wire [15:0] direct_out_b1000088_c5_s31_use_e5_exclude_c5_s31 = (direct_out_b1000088_c5_s30_use_e5_exclude_c5_s30 | {{5{1'b0}}, direct_out_b1000088_c5_s27_use_e5_exclude_c5_s27});
wire [15:0] direct_out_b1000088_c6_s3_use_e6_exclude_c6_s3;
wire [31:0] direct_out_b1000088_c6_s4_use_e6_exclude_c6_s4;
wire [31:0] direct_out_b1000088_c6_s5_use_e6_exclude_c6_s5 = (direct_out_b1000088_c6_s4_use_e6_exclude_c6_s4 | {{16{1'b0}}, direct_out_b1000088_c6_s3_use_e6_exclude_c6_s3});
wire [31:0] direct_out_b1000088_c6_s7_use_e6_exclude_c6_s7;
wire [6:0] blk1000088_valid_next_use_e0 = (((blk1000088_valid_q & (7'd127 ^ ({{6{1'b0}}, blk1000088_r0_c6_selected} << 5))) << 1) | {{6{1'b0}}, blk1000088_r0_admit});
wire blk1000089_r0_live = blk1000089_r0_token_q;
wire [1:0] blk1000089_commit = {1'd0, blk1000089_r0_live};
wire [30:0] direct_out_b1000089_c0_s0_use_e0_exclude_c0_s0 = (initial_r4367_read + 31'd1);
wire [31:0] direct_out_b1000089_c0_s1_use_e0_exclude_c0_s1 = (initial_r4366_read + 32'd1);
wire direct_out_b1000089_c0_s3_use_e0_exclude_c0_s3;
wire [31:0] direct_out_b1000089_c0_s4_use_e0_exclude_c0_s4 = (direct_out_b1000089_c0_s3_use_e0_exclude_c0_s3 ? 32'd0 : initial_r4365_read);
wire direct_out_b1000089_c0_s6_use_e0_exclude_c0_s6;
wire [31:0] direct_out_b1000089_c0_s7_use_e0_exclude_c0_s7 = (direct_out_b1000089_c0_s6_use_e0_exclude_c0_s6 ? direct_out_b1000089_c0_s1_use_e0_exclude_c0_s1 : 32'd0);
wire [31:0] direct_out_b1000089_c0_s9_use_e0_exclude_c0_s9 = (initial_r4364_read + 32'd1);
wire blk1000089_c0_branch_use_e0;
wire blk1000090_r0_live = blk1000090_r0_token_q;
wire blk1000090_r0_c0_commit;
wire [1:0] blk1000090_commit = {1'd0, blk1000090_r0_c0_commit};
wire [8:0] initial_r4481_read;
wire [8:0] direct_out_b1000090_c0_s0_use_e0_exclude_c0_s0 = (initial_r4481_read + 9'd4);
wire [14:0] direct_out_b1000090_c0_s1_use_e0_exclude_c0_s1;
wire [12:0] direct_out_b1000090_c0_s2_use_e0_exclude_c0_s2 = (direct_out_b1000090_c0_s1_use_e0_exclude_c0_s1 >> 2);
wire blk1000090_c0_branch_use_e0 = ($unsigned({{23{1'b0}}, direct_out_b1000090_c0_s0_use_e0_exclude_c0_s0}) == $unsigned(32'd384));
wire blk1000091_r0_live = blk1000091_r0_token_q;
wire blk1000091_c0_branch_use_e0;
wire blk1000092_r0_live = blk1000092_r0_token_q;
wire [1:0] blk1000092_commit = {1'd0, blk1000092_r0_live};
wire blk1000093_r0_live = blk1000093_r0_token_q;
wire blk1000093_r0_c0_commit;
wire [1:0] blk1000093_commit = {1'd0, blk1000093_r0_c0_commit};
wire [13:0] initial_r4484_read;
wire [6:0] direct_out_b1000093_c0_s0_use_e0_exclude_c0_s0 = (initial_r4484_read[6:0] & 7'd64);
wire direct_out_b1000093_c0_s1_use_e0_exclude_c0_s1 = (!(|{{25{1'b0}}, direct_out_b1000093_c0_s0_use_e0_exclude_c0_s0}));
wire [4:0] direct_out_b1000093_c0_s2_use_e0_exclude_c0_s2 = (direct_out_b1000093_c0_s1_use_e0_exclude_c0_s1 ? 5'd18 : 5'd17);
wire [12:0] direct_out_b1000093_c0_s3_use_e0_exclude_c0_s3 = (initial_r4484_read >> 1);
wire [12:0] direct_out_b1000093_c0_s4_use_e0_exclude_c0_s4 = (direct_out_b1000093_c0_s3_use_e0_exclude_c0_s3 & 13'd8128);
wire [5:0] direct_out_b1000093_c0_s5_use_e0_exclude_c0_s5 = initial_r4484_read[5:0];
wire [12:0] direct_out_b1000093_c0_s6_use_e0_exclude_c0_s6 = (direct_out_b1000093_c0_s4_use_e0_exclude_c0_s4 + {{7{1'b0}}, direct_out_b1000093_c0_s5_use_e0_exclude_c0_s5});
wire blk1000093_c0_branch_use_e0 = ($unsigned({{27{1'b0}}, direct_out_b1000093_c0_s2_use_e0_exclude_c0_s2}) != $unsigned(32'd17));
wire blk1000094_r0_live = blk1000094_r0_token_q;
wire [1:0] blk1000094_commit = {1'd0, blk1000094_r0_live};
wire blk1000095_r0_live = blk1000095_r0_token_q;
wire [1:0] blk1000095_commit = {1'd0, blk1000095_r0_live};
wire blk1000096_r0_live = blk1000096_r0_token_q;
wire [14:0] direct_out_b1000096_c0_s0_use_e0_exclude_c0_s0 = ({{1{1'b0}}, initial_r4484_read} + 15'd1);
wire blk1000096_c0_branch_use_e0;
wire blk1000097_r0_live = blk1000097_r0_token_q;
wire blk1000097_r0_c0_commit;
wire [1:0] blk1000097_commit = {1'd0, blk1000097_r0_c0_commit};
wire [13:0] initial_r4489_read;
wire [5:0] direct_out_b1000097_c0_s0_use_e0_exclude_c0_s0 = (initial_r4489_read[5:0] & 6'd32);
wire direct_out_b1000097_c0_s1_use_e0_exclude_c0_s1 = (!(|{{26{1'b0}}, direct_out_b1000097_c0_s0_use_e0_exclude_c0_s0}));
wire [4:0] direct_out_b1000097_c0_s2_use_e0_exclude_c0_s2 = (direct_out_b1000097_c0_s1_use_e0_exclude_c0_s1 ? 5'd18 : 5'd17);
wire [12:0] direct_out_b1000097_c0_s3_use_e0_exclude_c0_s3 = (initial_r4489_read >> 1);
wire [12:0] direct_out_b1000097_c0_s4_use_e0_exclude_c0_s4 = (direct_out_b1000097_c0_s3_use_e0_exclude_c0_s3 & 13'd8160);
wire [4:0] direct_out_b1000097_c0_s5_use_e0_exclude_c0_s5 = initial_r4489_read[4:0];
wire [12:0] direct_out_b1000097_c0_s6_use_e0_exclude_c0_s6 = (direct_out_b1000097_c0_s4_use_e0_exclude_c0_s4 + {{8{1'b0}}, direct_out_b1000097_c0_s5_use_e0_exclude_c0_s5});
wire blk1000097_c0_branch_use_e0 = ($unsigned({{27{1'b0}}, direct_out_b1000097_c0_s2_use_e0_exclude_c0_s2}) != $unsigned(32'd17));
wire blk1000098_r0_live = blk1000098_r0_token_q;
wire [1:0] blk1000098_commit = {1'd0, blk1000098_r0_live};
wire blk1000099_r0_live = blk1000099_r0_token_q;
wire [1:0] blk1000099_commit = {1'd0, blk1000099_r0_live};
wire blk1000100_r0_live = blk1000100_r0_token_q;
wire [14:0] direct_out_b1000100_c0_s0_use_e0_exclude_c0_s0 = ({{1{1'b0}}, initial_r4489_read} + 15'd1);
wire blk1000100_c0_branch_use_e0;
wire blk1000101_r0_live = blk1000101_r0_token_q;
wire blk1000101_r0_c0_commit;
wire [1:0] blk1000101_commit = {1'd0, blk1000101_r0_c0_commit};
wire [31:0] initial_r4494_read;
wire [31:0] direct_out_b1000101_c0_s0_use_e0_exclude_c0_s0 = (initial_r4494_read + 32'd4294967295);
wire [31:0] initial_r4495_read;
wire [29:0] direct_out_b1000101_c0_s1_use_e0_exclude_c0_s1 = (initial_r4495_read >> 2);
wire [31:0] direct_out_b1000101_c0_s3_use_e0_exclude_c0_s3 = (initial_r4495_read + 32'd4);
wire blk1000101_c0_branch_use_e0 = (!(|direct_out_b1000101_c0_s0_use_e0_exclude_c0_s0));
wire blk1000102_r0_live = blk1000102_r0_token_q;
wire blk1000102_r0_c0_commit;
wire [1:0] blk1000102_commit = {1'd0, blk1000102_r0_c0_commit};
wire [10:0] initial_r4498_read;
wire direct_out_b1000102_c0_s0_use_e0_exclude_c0_s0 = initial_r4498_read[0];
wire [9:0] direct_out_b1000102_c0_s1_use_e0_exclude_c0_s1 = (initial_r4498_read >> 1);
wire blk1000102_c0_branch_use_e0 = (!direct_out_b1000102_c0_s0_use_e0_exclude_c0_s0);
wire blk1000103_r0_live = blk1000103_r0_token_q;
wire [1:0] blk1000103_commit = {1'd0, blk1000103_r0_live};
wire blk1000104_r0_live = blk1000104_r0_token_q;
wire [1:0] blk1000104_commit = {1'd0, blk1000104_r0_live};
wire blk1000105_r0_live = blk1000105_r0_token_q;
wire [10:0] direct_out_b1000105_c0_s0_use_e0_exclude_c0_s0 = (initial_r4498_read + 11'd1);
wire blk1000105_c0_branch_use_e0;
wire blk1000106_r0_live = blk1000106_r0_token_q;
wire blk1000106_r0_c0_commit;
wire [1:0] blk1000106_commit = {1'd0, blk1000106_r0_c0_commit};
wire [10:0] initial_r4502_read;
wire direct_out_b1000106_c0_s0_use_e0_exclude_c0_s0 = initial_r4502_read[0];
wire [1:0] direct_out_b1000106_c0_s1_use_e0_exclude_c0_s1 = (direct_out_b1000106_c0_s0_use_e0_exclude_c0_s0 ? 2'd2 : 2'd3);
wire [9:0] direct_out_b1000106_c0_s2_use_e0_exclude_c0_s2 = (initial_r4502_read >> 1);
wire blk1000106_c0_branch_use_e0 = ($unsigned({{30{1'b0}}, direct_out_b1000106_c0_s1_use_e0_exclude_c0_s1}) != $unsigned(32'd2));
wire blk1000107_r0_live = blk1000107_r0_token_q;
wire [1:0] blk1000107_commit = {1'd0, blk1000107_r0_live};
wire blk1000108_r0_live = blk1000108_r0_token_q;
wire [1:0] blk1000108_commit = {1'd0, blk1000108_r0_live};
wire blk1000109_r0_live = blk1000109_r0_token_q;
wire [10:0] direct_out_b1000109_c0_s0_use_e0_exclude_c0_s0 = (initial_r4502_read + 11'd1);
wire blk1000109_c0_branch_use_e0;
wire blk1000110_r0_live = blk1000110_r0_token_q;
wire blk1000110_r0_c0_commit;
wire [1:0] blk1000110_commit = {1'd0, blk1000110_r0_c0_commit};
wire [10:0] initial_r4506_read;
wire direct_out_b1000110_c0_s0_use_e0_exclude_c0_s0 = initial_r4506_read[0];
wire [2:0] direct_out_b1000110_c0_s1_use_e0_exclude_c0_s1 = (direct_out_b1000110_c0_s0_use_e0_exclude_c0_s0 ? 3'd4 : 3'd5);
wire [9:0] direct_out_b1000110_c0_s2_use_e0_exclude_c0_s2 = (initial_r4506_read >> 1);
wire blk1000110_c0_branch_use_e0 = ($unsigned({{29{1'b0}}, direct_out_b1000110_c0_s1_use_e0_exclude_c0_s1}) != $unsigned(32'd4));
wire blk1000111_r0_live = blk1000111_r0_token_q;
wire [1:0] blk1000111_commit = {1'd0, blk1000111_r0_live};
wire blk1000112_r0_live = blk1000112_r0_token_q;
wire [1:0] blk1000112_commit = {1'd0, blk1000112_r0_live};
wire blk1000113_r0_live = blk1000113_r0_token_q;
wire [10:0] direct_out_b1000113_c0_s0_use_e0_exclude_c0_s0 = (initial_r4506_read + 11'd1);
wire blk1000113_c0_branch_use_e0;
wire blk1000114_r0_live = blk1000114_r0_token_q;
wire blk1000114_r0_c0_commit;
wire [1:0] blk1000114_commit = {1'd0, blk1000114_r0_c0_commit};
wire [10:0] initial_r4510_read;
wire direct_out_b1000114_c0_s0_use_e0_exclude_c0_s0 = initial_r4510_read[0];
wire [2:0] direct_out_b1000114_c0_s1_use_e0_exclude_c0_s1 = (direct_out_b1000114_c0_s0_use_e0_exclude_c0_s0 ? 3'd6 : 3'd7);
wire [9:0] direct_out_b1000114_c0_s2_use_e0_exclude_c0_s2 = (initial_r4510_read >> 1);
wire blk1000114_c0_branch_use_e0 = ($unsigned({{29{1'b0}}, direct_out_b1000114_c0_s1_use_e0_exclude_c0_s1}) != $unsigned(32'd6));
wire blk1000115_r0_live = blk1000115_r0_token_q;
wire [1:0] blk1000115_commit = {1'd0, blk1000115_r0_live};
wire blk1000116_r0_live = blk1000116_r0_token_q;
wire [1:0] blk1000116_commit = {1'd0, blk1000116_r0_live};
wire blk1000117_r0_live = blk1000117_r0_token_q;
wire [10:0] direct_out_b1000117_c0_s0_use_e0_exclude_c0_s0 = (initial_r4510_read + 11'd1);
wire blk1000117_c0_branch_use_e0;
wire blk1000118_r0_live = blk1000118_r0_token_q;
wire blk1000118_r0_c0_commit;
wire [1:0] blk1000118_commit = {1'd0, blk1000118_r0_c0_commit};
wire [10:0] initial_r4514_read;
wire direct_out_b1000118_c0_s0_use_e0_exclude_c0_s0 = initial_r4514_read[0];
wire [3:0] direct_out_b1000118_c0_s1_use_e0_exclude_c0_s1 = (direct_out_b1000118_c0_s0_use_e0_exclude_c0_s0 ? 4'd8 : 4'd9);
wire [9:0] direct_out_b1000118_c0_s2_use_e0_exclude_c0_s2 = (initial_r4514_read >> 1);
wire blk1000118_c0_branch_use_e0 = ($unsigned({{28{1'b0}}, direct_out_b1000118_c0_s1_use_e0_exclude_c0_s1}) != $unsigned(32'd8));
wire blk1000119_r0_live = blk1000119_r0_token_q;
wire [1:0] blk1000119_commit = {1'd0, blk1000119_r0_live};
wire blk1000120_r0_live = blk1000120_r0_token_q;
wire [1:0] blk1000120_commit = {1'd0, blk1000120_r0_live};
wire blk1000121_r0_live = blk1000121_r0_token_q;
wire [10:0] direct_out_b1000121_c0_s0_use_e0_exclude_c0_s0 = (initial_r4514_read + 11'd1);
wire blk1000121_c0_branch_use_e0;
wire blk1000122_r0_live = blk1000122_r0_token_q;
wire blk1000122_r0_c0_commit;
wire [1:0] blk1000122_commit = {1'd0, blk1000122_r0_c0_commit};
wire [10:0] initial_r4518_read;
wire direct_out_b1000122_c0_s0_use_e0_exclude_c0_s0 = initial_r4518_read[0];
wire [3:0] direct_out_b1000122_c0_s1_use_e0_exclude_c0_s1 = (direct_out_b1000122_c0_s0_use_e0_exclude_c0_s0 ? 4'd10 : 4'd11);
wire [9:0] direct_out_b1000122_c0_s2_use_e0_exclude_c0_s2 = (initial_r4518_read >> 1);
wire blk1000122_c0_branch_use_e0 = ($unsigned({{28{1'b0}}, direct_out_b1000122_c0_s1_use_e0_exclude_c0_s1}) != $unsigned(32'd10));
wire blk1000123_r0_live = blk1000123_r0_token_q;
wire [1:0] blk1000123_commit = {1'd0, blk1000123_r0_live};
wire blk1000124_r0_live = blk1000124_r0_token_q;
wire [1:0] blk1000124_commit = {1'd0, blk1000124_r0_live};
wire blk1000125_r0_live = blk1000125_r0_token_q;
wire [10:0] direct_out_b1000125_c0_s0_use_e0_exclude_c0_s0 = (initial_r4518_read + 11'd1);
wire blk1000125_c0_branch_use_e0;
wire blk1000126_r0_live = blk1000126_r0_token_q;
wire blk1000126_r0_c0_commit;
wire [1:0] blk1000126_commit = {1'd0, blk1000126_r0_c0_commit};
wire [10:0] initial_r4522_read;
wire direct_out_b1000126_c0_s0_use_e0_exclude_c0_s0 = initial_r4522_read[0];
wire [3:0] direct_out_b1000126_c0_s1_use_e0_exclude_c0_s1 = (direct_out_b1000126_c0_s0_use_e0_exclude_c0_s0 ? 4'd12 : 4'd13);
wire [9:0] direct_out_b1000126_c0_s2_use_e0_exclude_c0_s2 = (initial_r4522_read >> 1);
wire blk1000126_c0_branch_use_e0 = ($unsigned({{28{1'b0}}, direct_out_b1000126_c0_s1_use_e0_exclude_c0_s1}) != $unsigned(32'd12));
wire blk1000127_r0_live = blk1000127_r0_token_q;
wire [1:0] blk1000127_commit = {1'd0, blk1000127_r0_live};
wire blk1000128_r0_live = blk1000128_r0_token_q;
wire [1:0] blk1000128_commit = {1'd0, blk1000128_r0_live};
wire blk1000129_r0_live = blk1000129_r0_token_q;
wire [10:0] direct_out_b1000129_c0_s0_use_e0_exclude_c0_s0 = (initial_r4522_read + 11'd1);
wire blk1000129_c0_branch_use_e0;
wire blk1000130_r0_live = blk1000130_r0_token_q;
wire blk1000130_r0_c0_commit;
wire [1:0] blk1000130_commit = {1'd0, blk1000130_r0_c0_commit};
wire [10:0] initial_r4526_read;
wire direct_out_b1000130_c0_s0_use_e0_exclude_c0_s0 = initial_r4526_read[0];
wire [3:0] direct_out_b1000130_c0_s1_use_e0_exclude_c0_s1 = (direct_out_b1000130_c0_s0_use_e0_exclude_c0_s0 ? 4'd14 : 4'd15);
wire [9:0] direct_out_b1000130_c0_s2_use_e0_exclude_c0_s2 = (initial_r4526_read >> 1);
wire blk1000130_c0_branch_use_e0 = ($unsigned({{28{1'b0}}, direct_out_b1000130_c0_s1_use_e0_exclude_c0_s1}) != $unsigned(32'd14));
wire blk1000131_r0_live = blk1000131_r0_token_q;
wire [1:0] blk1000131_commit = {1'd0, blk1000131_r0_live};
wire blk1000132_r0_live = blk1000132_r0_token_q;
wire [1:0] blk1000132_commit = {1'd0, blk1000132_r0_live};
wire blk1000133_r0_live = blk1000133_r0_token_q;
wire [10:0] direct_out_b1000133_c0_s0_use_e0_exclude_c0_s0 = (initial_r4526_read + 11'd1);
wire blk1000133_c0_branch_use_e0;
wire blk1000134_r0_live = blk1000134_r0_token_q;
wire blk1000134_r0_c0_commit;
wire [1:0] blk1000134_commit = {1'd0, blk1000134_r0_c0_commit};
wire [13:0] initial_r4531_read;
wire [13:0] direct_out_b1000134_c0_s0_use_e0_exclude_c0_s0 = (initial_r4531_read + 14'd16383);
wire [31:0] initial_r4530_read;
wire [31:0] direct_out_b1000134_c0_s1_use_e0_exclude_c0_s1 = (initial_r4530_read + 32'd1);
wire [13:0] direct_out_b1000134_c0_s2_use_e0_exclude_c0_s2 = initial_r4530_read[13:0];
wire blk1000134_c0_branch_use_e0 = (!(|{{18{1'b0}}, direct_out_b1000134_c0_s0_use_e0_exclude_c0_s0}));
wire blk1000135_r0_live = blk1000135_r0_token_q;
wire [1:0] blk1000135_commit = {1'd0, blk1000135_r0_live};
wire [15:0] initial_r4534_read;
wire [15:0] direct_out_b1000135_c0_s0_use_e0_exclude_c0_s0 = (initial_r4534_read + 16'd4);
wire [13:0] direct_out_b1000135_c0_s1_use_e0_exclude_c0_s1 = (initial_r4534_read >> 2);
wire blk1000135_c0_branch_use_e0 = ($unsigned({{16{1'b0}}, direct_out_b1000135_c0_s0_use_e0_exclude_c0_s0}) == $unsigned(32'd65280));
wire blk1000136_r0_live = blk1000136_r0_token_q;
wire [10:0] pipeline_b88_v4465_g0_read_e0_w11u = (blk1000088_admission_first ? 11'd0 : pipeline_b88_v4465_g0_q);
wire [2:0] pipeline_b88_v4465_g0_read_e0_w3u = (blk1000088_admission_first ? 3'd0 : pipeline_b88_v4465_g0_q);
wire [3:0] pipeline_b88_v4465_g0_read_e0_w4u = (blk1000088_admission_first ? 4'd0 : pipeline_b88_v4465_g0_q);
wire [1:0] pipeline_b88_v4466_g0_read_e0_w2u = (blk1000088_admission_first ? 2'd0 : pipeline_b88_v4466_g0_q);
wire [9:0] pipeline_b88_v4466_g0_read_e0_w10u = (blk1000088_admission_first ? 10'd0 : pipeline_b88_v4466_g0_q);
wire [31:0] pipeline_b88_v4467_g0_read_e0_w32s = (blk1000088_admission_first ? 32'd0 : pipeline_b88_v4467_g0_q);
wire [31:0] pipeline_b88_v4468_g0_read_e0_w32s = (blk1000088_admission_first ? 32'd0 : pipeline_b88_v4468_g0_q);
wire [24:0] pipeline_b88_v4468_g0_read_e0_w25s = (blk1000088_admission_first ? 25'd0 : pipeline_b88_v4468_g0_q);
wire [31:0] pipeline_b88_v4469_g0_read_e0_w32s = (blk1000088_admission_first ? 32'd0 : pipeline_b88_v4469_g0_q);
wire [31:0] pipeline_b88_v4470_g0_read_e0_w32s = (blk1000088_admission_first ? 32'd0 : pipeline_b88_v4470_g0_q);
wire [26:0] pipeline_b88_v4470_g0_read_e0_w27s = (blk1000088_admission_first ? 27'd0 : pipeline_b88_v4470_g0_q);
wire blk1000031_r0_take_0 = (blk1000031_r0_c0_commit & direct_out_b1000031_c0_s3_use_e0_exclude_c0_s3);
wire blk1000031_r0_take_1 = (blk1000031_r0_c0_commit & (!direct_out_b1000031_c0_s3_use_e0_exclude_c0_s3));
wire blk1000032_r0_take_0 = (blk1000032_r0_live & direct_out_b1000032_c0_s0_use_e0_exclude_c0_s0);
wire blk1000032_r0_take_1 = (blk1000032_r0_live & (!direct_out_b1000032_c0_s0_use_e0_exclude_c0_s0));
wire blk1000033_r0_take_0 = (blk1000033_r0_live & direct_out_b1000033_c0_s1_use_e0_exclude_c0_s1);
wire blk1000033_r0_take_1 = (blk1000033_r0_live & (!direct_out_b1000033_c0_s1_use_e0_exclude_c0_s1));
wire blk1000034_r0_take_0 = (blk1000034_r0_live & direct_out_b1000034_c0_s0_use_e0_exclude_c0_s0);
wire blk1000034_r0_take_1 = (blk1000034_r0_live & (!direct_out_b1000034_c0_s0_use_e0_exclude_c0_s0));
wire blk1000035_r0_take_0 = (blk1000035_r0_live & direct_out_b1000035_c0_s1_use_e0_exclude_c0_s1);
wire blk1000035_r0_take_1 = (blk1000035_r0_live & (!direct_out_b1000035_c0_s1_use_e0_exclude_c0_s1));
wire blk1000036_r0_take_0 = (blk1000036_r0_live & direct_out_b1000036_c0_s0_use_e0_exclude_c0_s0);
wire blk1000036_r0_take_1 = (blk1000036_r0_live & (!direct_out_b1000036_c0_s0_use_e0_exclude_c0_s0));
wire blk1000037_r0_take_0 = (blk1000037_r0_live & direct_out_b1000037_c0_s0_use_e0_exclude_c0_s0);
wire blk1000037_r0_take_1 = (blk1000037_r0_live & (!direct_out_b1000037_c0_s0_use_e0_exclude_c0_s0));
wire blk1000038_r0_take_0 = (blk1000038_r0_live & direct_out_b1000038_c0_s1_use_e0_exclude_c0_s1);
wire blk1000038_r0_take_1 = (blk1000038_r0_live & (!direct_out_b1000038_c0_s1_use_e0_exclude_c0_s1));
wire blk1000039_r0_take_0 = (blk1000039_r0_live & direct_out_b1000039_c0_s0_use_e0_exclude_c0_s0);
wire blk1000039_r0_take_1 = (blk1000039_r0_live & (!direct_out_b1000039_c0_s0_use_e0_exclude_c0_s0));
wire blk1000040_r0_take_0 = (blk1000040_r0_live & direct_out_b1000040_c0_s1_use_e0_exclude_c0_s1);
wire blk1000040_r0_take_1 = (blk1000040_r0_live & (!direct_out_b1000040_c0_s1_use_e0_exclude_c0_s1));
wire blk1000041_r0_take_0 = (blk1000041_r0_live & direct_out_b1000041_c0_s0_use_e0_exclude_c0_s0);
wire blk1000041_r0_take_1 = (blk1000041_r0_live & (!direct_out_b1000041_c0_s0_use_e0_exclude_c0_s0));
wire blk1000042_r0_take_0 = (blk1000042_r0_live & direct_out_b1000042_c0_s0_use_e0_exclude_c0_s0);
wire blk1000042_r0_take_1 = (blk1000042_r0_live & (!direct_out_b1000042_c0_s0_use_e0_exclude_c0_s0));
wire blk1000047_r0_take_0 = (blk1000047_r0_c1_active & blk1000047_c1_branch_use_e1);
wire blk1000047_r0_take_1 = (blk1000047_r0_c1_active & (!blk1000047_c1_branch_use_e1));
wire blk1000049_r0_take_0 = (blk1000049_r0_live & blk1000049_c0_branch_use_e0);
wire blk1000049_r0_take_1 = (blk1000049_r0_live & (!blk1000049_c0_branch_use_e0));
wire blk1000050_r0_take_0 = (blk1000050_r0_live & blk1000050_c0_branch_use_e0);
wire blk1000050_r0_take_1 = (blk1000050_r0_live & (!blk1000050_c0_branch_use_e0));
wire blk1000052_r0_take_0 = (blk1000052_r0_live & blk1000052_c0_branch_use_e0);
wire blk1000052_r0_take_1 = (blk1000052_r0_live & (!blk1000052_c0_branch_use_e0));
wire blk1000054_r0_take_0 = (blk1000054_r0_live & blk1000054_c0_branch_use_e0);
wire blk1000054_r0_take_1 = (blk1000054_r0_live & (!blk1000054_c0_branch_use_e0));
wire blk1000056_r0_take_0 = (blk1000056_r0_live & blk1000056_c0_branch_use_e0);
wire blk1000056_r0_take_1 = (blk1000056_r0_live & (!blk1000056_c0_branch_use_e0));
wire blk1000058_r0_take_0 = (blk1000058_r0_live & blk1000058_c0_branch_use_e0);
wire blk1000058_r0_take_1 = (blk1000058_r0_live & (!blk1000058_c0_branch_use_e0));
wire blk1000060_r0_take_0 = (blk1000060_r0_live & blk1000060_c0_branch_use_e0);
wire blk1000060_r0_take_1 = (blk1000060_r0_live & (!blk1000060_c0_branch_use_e0));
wire blk1000062_r0_take_0 = (blk1000062_r0_live & blk1000062_c0_branch_use_e0);
wire blk1000062_r0_take_1 = (blk1000062_r0_live & (!blk1000062_c0_branch_use_e0));
wire blk1000063_r0_take_0 = (blk1000063_r0_live & blk1000063_c0_branch_use_e0);
wire blk1000063_r0_take_1 = (blk1000063_r0_live & (!blk1000063_c0_branch_use_e0));
wire blk1000065_r0_take_0 = (blk1000065_r0_live & blk1000065_c0_branch_use_e0);
wire blk1000065_r0_take_1 = (blk1000065_r0_live & (!blk1000065_c0_branch_use_e0));
wire blk1000067_r0_take_0 = (blk1000067_r0_live & blk1000067_c0_branch_use_e0);
wire blk1000067_r0_take_1 = (blk1000067_r0_live & (!blk1000067_c0_branch_use_e0));
wire blk1000069_r0_take_0 = (blk1000069_r0_live & blk1000069_c0_branch_use_e0);
wire blk1000069_r0_take_1 = (blk1000069_r0_live & (!blk1000069_c0_branch_use_e0));
wire blk1000071_r0_take_0 = (blk1000071_r0_live & blk1000071_c0_branch_use_e0);
wire blk1000071_r0_take_1 = (blk1000071_r0_live & (!blk1000071_c0_branch_use_e0));
wire blk1000073_r0_take_0 = (blk1000073_r0_live & blk1000073_c0_branch_use_e0);
wire blk1000073_r0_take_1 = (blk1000073_r0_live & (!blk1000073_c0_branch_use_e0));
wire blk1000075_r0_take_0 = (blk1000075_r0_live & blk1000075_c0_branch_use_e0);
wire blk1000075_r0_take_1 = (blk1000075_r0_live & (!blk1000075_c0_branch_use_e0));
wire blk1000076_r0_take_0 = (blk1000076_r0_live & blk1000076_c0_branch_use_e0);
wire blk1000076_r0_take_1 = (blk1000076_r0_live & (!blk1000076_c0_branch_use_e0));
wire blk1000077_r0_take_0 = (blk1000077_r0_live & blk1000077_c0_branch_use_e0);
wire blk1000077_r0_take_1 = (blk1000077_r0_live & (!blk1000077_c0_branch_use_e0));
wire blk1000079_r0_take_0 = (blk1000079_r0_live & blk1000079_c0_branch_use_e0);
wire blk1000079_r0_take_1 = (blk1000079_r0_live & (!blk1000079_c0_branch_use_e0));
wire blk1000083_r0_take_0 = (blk1000083_r0_c0_commit & direct_out_b1000083_c0_s7_use_e0_exclude_c0_s7);
wire blk1000083_r0_take_1 = (blk1000083_r0_c0_commit & (!direct_out_b1000083_c0_s7_use_e0_exclude_c0_s7));
wire blk1000085_r0_take_0 = (blk1000085_r0_live & blk1000085_c0_branch_use_e0);
wire blk1000085_r0_take_1 = (blk1000085_r0_live & (!blk1000085_c0_branch_use_e0));
wire blk1000088_r0_take_0 = (blk1000088_r0_c6_selected & blk1000088_r0_drain_last);
wire blk1000089_r0_take_0 = (blk1000089_r0_live & blk1000089_c0_branch_use_e0);
wire blk1000089_r0_take_1 = (blk1000089_r0_live & (!blk1000089_c0_branch_use_e0));
wire blk1000090_r0_take_0 = (blk1000090_r0_c0_commit & blk1000090_c0_branch_use_e0);
wire blk1000090_r0_take_1 = (blk1000090_r0_c0_commit & (!blk1000090_c0_branch_use_e0));
wire blk1000091_r0_take_0 = (blk1000091_r0_live & blk1000091_c0_branch_use_e0);
wire blk1000091_r0_take_1 = (blk1000091_r0_live & (!blk1000091_c0_branch_use_e0));
wire blk1000093_r0_take_0 = (blk1000093_r0_c0_commit & blk1000093_c0_branch_use_e0);
wire blk1000093_r0_take_1 = (blk1000093_r0_c0_commit & (!blk1000093_c0_branch_use_e0));
wire blk1000096_r0_take_0 = (blk1000096_r0_live & blk1000096_c0_branch_use_e0);
wire blk1000096_r0_take_1 = (blk1000096_r0_live & (!blk1000096_c0_branch_use_e0));
wire blk1000097_r0_take_0 = (blk1000097_r0_c0_commit & blk1000097_c0_branch_use_e0);
wire blk1000097_r0_take_1 = (blk1000097_r0_c0_commit & (!blk1000097_c0_branch_use_e0));
wire blk1000100_r0_take_0 = (blk1000100_r0_live & blk1000100_c0_branch_use_e0);
wire blk1000100_r0_take_1 = (blk1000100_r0_live & (!blk1000100_c0_branch_use_e0));
wire blk1000101_r0_take_0 = (blk1000101_r0_c0_commit & blk1000101_c0_branch_use_e0);
wire blk1000101_r0_take_1 = (blk1000101_r0_c0_commit & (!blk1000101_c0_branch_use_e0));
wire blk1000102_r0_take_0 = (blk1000102_r0_c0_commit & blk1000102_c0_branch_use_e0);
wire blk1000102_r0_take_1 = (blk1000102_r0_c0_commit & (!blk1000102_c0_branch_use_e0));
wire blk1000105_r0_take_0 = (blk1000105_r0_live & blk1000105_c0_branch_use_e0);
wire blk1000105_r0_take_1 = (blk1000105_r0_live & (!blk1000105_c0_branch_use_e0));
wire blk1000106_r0_take_0 = (blk1000106_r0_c0_commit & blk1000106_c0_branch_use_e0);
wire blk1000106_r0_take_1 = (blk1000106_r0_c0_commit & (!blk1000106_c0_branch_use_e0));
wire blk1000109_r0_take_0 = (blk1000109_r0_live & blk1000109_c0_branch_use_e0);
wire blk1000109_r0_take_1 = (blk1000109_r0_live & (!blk1000109_c0_branch_use_e0));
wire blk1000110_r0_take_0 = (blk1000110_r0_c0_commit & blk1000110_c0_branch_use_e0);
wire blk1000110_r0_take_1 = (blk1000110_r0_c0_commit & (!blk1000110_c0_branch_use_e0));
wire blk1000113_r0_take_0 = (blk1000113_r0_live & blk1000113_c0_branch_use_e0);
wire blk1000113_r0_take_1 = (blk1000113_r0_live & (!blk1000113_c0_branch_use_e0));
wire blk1000114_r0_take_0 = (blk1000114_r0_c0_commit & blk1000114_c0_branch_use_e0);
wire blk1000114_r0_take_1 = (blk1000114_r0_c0_commit & (!blk1000114_c0_branch_use_e0));
wire blk1000117_r0_take_0 = (blk1000117_r0_live & blk1000117_c0_branch_use_e0);
wire blk1000117_r0_take_1 = (blk1000117_r0_live & (!blk1000117_c0_branch_use_e0));
wire blk1000118_r0_take_0 = (blk1000118_r0_c0_commit & blk1000118_c0_branch_use_e0);
wire blk1000118_r0_take_1 = (blk1000118_r0_c0_commit & (!blk1000118_c0_branch_use_e0));
wire blk1000121_r0_take_0 = (blk1000121_r0_live & blk1000121_c0_branch_use_e0);
wire blk1000121_r0_take_1 = (blk1000121_r0_live & (!blk1000121_c0_branch_use_e0));
wire blk1000122_r0_take_0 = (blk1000122_r0_c0_commit & blk1000122_c0_branch_use_e0);
wire blk1000122_r0_take_1 = (blk1000122_r0_c0_commit & (!blk1000122_c0_branch_use_e0));
wire blk1000125_r0_take_0 = (blk1000125_r0_live & blk1000125_c0_branch_use_e0);
wire blk1000125_r0_take_1 = (blk1000125_r0_live & (!blk1000125_c0_branch_use_e0));
wire blk1000126_r0_take_0 = (blk1000126_r0_c0_commit & blk1000126_c0_branch_use_e0);
wire blk1000126_r0_take_1 = (blk1000126_r0_c0_commit & (!blk1000126_c0_branch_use_e0));
wire blk1000129_r0_take_0 = (blk1000129_r0_live & blk1000129_c0_branch_use_e0);
wire blk1000129_r0_take_1 = (blk1000129_r0_live & (!blk1000129_c0_branch_use_e0));
wire blk1000130_r0_take_0 = (blk1000130_r0_c0_commit & blk1000130_c0_branch_use_e0);
wire blk1000130_r0_take_1 = (blk1000130_r0_c0_commit & (!blk1000130_c0_branch_use_e0));
wire blk1000133_r0_take_0 = (blk1000133_r0_live & blk1000133_c0_branch_use_e0);
wire blk1000133_r0_take_1 = (blk1000133_r0_live & (!blk1000133_c0_branch_use_e0));
wire blk1000134_r0_take_0 = (blk1000134_r0_c0_commit & blk1000134_c0_branch_use_e0);
wire blk1000134_r0_take_1 = (blk1000134_r0_c0_commit & (!blk1000134_c0_branch_use_e0));
wire blk1000135_r0_take_0 = (blk1000135_r0_live & blk1000135_c0_branch_use_e0);
wire blk1000135_r0_take_1 = (blk1000135_r0_live & (!blk1000135_c0_branch_use_e0));
wire blk1000045_r0_reset = (blk1000033_r0_take_0 | blk1000045_r0_c24_active);
wire blk1000047_r0_reset = (blk1000035_r0_take_0 | (blk1000047_r0_take_0 | blk1000047_r0_take_1));
wire blk1000086_r0_first = blk1000086_r0_first_q;
wire blk1000087_r0_first = blk1000087_r0_first_q;
wire blk1000087_r0_arrive = (blk1000086_r0_c0_commit | blk1000089_r0_take_1);
wire blk1000087_r0_reset = ((blk1000086_r0_c0_commit | blk1000089_r0_take_1) | blk1000087_r0_c1_active);
wire blk1000088_r0_reset = (blk1000087_r0_c1_active | blk1000088_r0_take_0);
wire blk1000090_r0_first = (blk1000090_r0_first_q | blk1000082_r0_live);
wire blk1000093_r0_first = (blk1000093_r0_first_q | blk1000079_r0_take_1);
wire blk1000097_r0_first = (blk1000097_r0_first_q | blk1000077_r0_take_1);
wire blk1000101_r0_first = (blk1000101_r0_first_q | blk1000092_r0_live);
wire blk1000102_r0_first = (blk1000102_r0_first_q | blk1000067_r0_take_1);
wire blk1000106_r0_first = (blk1000106_r0_first_q | blk1000069_r0_take_1);
wire blk1000110_r0_first = (blk1000110_r0_first_q | blk1000071_r0_take_1);
wire blk1000114_r0_first = (blk1000114_r0_first_q | blk1000073_r0_take_1);
wire blk1000118_r0_first = (blk1000118_r0_first_q | blk1000054_r0_take_1);
wire blk1000122_r0_first = (blk1000122_r0_first_q | blk1000056_r0_take_1);
wire blk1000126_r0_first = (blk1000126_r0_first_q | blk1000058_r0_take_1);
wire blk1000130_r0_first = (blk1000130_r0_first_q | blk1000060_r0_take_1);
wire blk1000134_r0_first = (blk1000134_r0_first_q | blk1000047_r0_take_1);
wire blk1000135_r0_first = blk1000135_r0_first_q;
wire input_home_p0_pop = (((((((((((((((((((((((((((((((((((((((blk1000031_r0_c0_commit | blk1000045_r0_c0_commit) | blk1000045_r0_c1_commit) | blk1000045_r0_c2_commit) | blk1000045_r0_c3_commit) | blk1000045_r0_c4_commit) | blk1000045_r0_c5_commit) | blk1000045_r0_c6_commit) | blk1000045_r0_c7_commit) | blk1000045_r0_c8_commit) | blk1000045_r0_c9_commit) | blk1000045_r0_c10_commit) | blk1000045_r0_c11_commit) | blk1000045_r0_c12_commit) | blk1000045_r0_c13_commit) | blk1000045_r0_c14_commit) | blk1000045_r0_c15_commit) | blk1000045_r0_c16_commit) | blk1000045_r0_c17_commit) | blk1000045_r0_c18_commit) | blk1000045_r0_c19_commit) | blk1000045_r0_c20_commit) | blk1000045_r0_c21_commit) | blk1000045_r0_c22_commit) | blk1000045_r0_c23_commit) | blk1000046_r0_c0_commit) | blk1000047_r0_c0_commit) | blk1000090_r0_c0_commit) | blk1000093_r0_c0_commit) | blk1000097_r0_c0_commit) | blk1000101_r0_c0_commit) | blk1000102_r0_c0_commit) | blk1000106_r0_c0_commit) | blk1000110_r0_c0_commit) | blk1000114_r0_c0_commit) | blk1000118_r0_c0_commit) | blk1000122_r0_c0_commit) | blk1000126_r0_c0_commit) | blk1000130_r0_c0_commit) | blk1000134_r0_c0_commit);
wire input_home_p0_present = (|input_home_p0_count);
wire [1:0] input_home_p0_remaining = (input_home_p0_count - {{1{1'b0}}, input_home_p0_pop});
wire [31:0] input_home_p0_head0 = input_home_p0_f0_r0;
wire endpoint0_ready = endpoint0_ready_q;
wire endpoint0_valid = (input_home_p0_present | stream_pin_endpoint0_peer);
wire endpoint0_handshake = (stream_pin_endpoint0_peer & endpoint0_ready);
wire [2:0] stream_reserved_p2_next = ((stream_reserved_p2 + {{2{1'b0}}, blk1000088_r0_admit}) - {{2{1'b0}}, blk1000088_r0_c6_selected});
wire [2:0] endpoint2_reserved = stream_reserved_p2;
wire capture_b88_c0_s59_enable_source_issue = blk1000088_commit[0];
wire capture_b88_c0_s59_enable_source_r0_next = capture_b88_c0_s59_enable_source_r0_next_q;
wire capture_b88_c0_s59_row_read_e2_age2_r0 = capture_b88_c0_s59_enable_source_r0_age1_q;
wire capture_b88_c0_s59_enable_source_allocated = (capture_b88_c0_s59_enable_source_issue ? capture_b88_c0_s59_enable_source_r0_next : 1'd0);
wire capture_b88_c0_s60_enable_source_issue = blk1000088_commit[0];
wire capture_b88_c0_s60_enable_source_r0_next = capture_b88_c0_s60_enable_source_r0_next_q;
wire capture_b88_c0_s60_row_read_e2_age2_r0 = capture_b88_c0_s60_enable_source_r0_age1_q;
wire capture_b88_c0_s60_enable_source_allocated = (capture_b88_c0_s60_enable_source_issue ? capture_b88_c0_s60_enable_source_r0_next : 1'd0);
wire capture_b88_c0_s72_enable_source_issue = blk1000088_commit[0];
wire capture_b88_c0_s72_enable_source_r0_next = capture_b88_c0_s72_enable_source_r0_next_q;
wire capture_b88_c0_s72_row_read_e2_age2_r0 = capture_b88_c0_s72_enable_source_r0_age1_q;
wire capture_b88_c0_s72_enable_source_allocated = (capture_b88_c0_s72_enable_source_issue ? capture_b88_c0_s72_enable_source_r0_next : 1'd0);
wire capture_b88_c0_s73_enable_source_issue = blk1000088_commit[0];
wire capture_b88_c0_s73_enable_source_r0_next = capture_b88_c0_s73_enable_source_r0_next_q;
wire capture_b88_c0_s73_row_read_e2_age2_r0 = capture_b88_c0_s73_enable_source_r0_age1_q;
wire capture_b88_c0_s73_enable_source_allocated = (capture_b88_c0_s73_enable_source_issue ? capture_b88_c0_s73_enable_source_r0_next : 1'd0);
wire capture_b88_c0_s81_enable_source_issue = blk1000088_commit[0];
wire capture_b88_c0_s81_enable_source_r0_next = capture_b88_c0_s81_enable_source_r0_next_q;
wire capture_b88_c0_s81_row_read_e2_age2_r0 = capture_b88_c0_s81_enable_source_r0_age1_q;
wire capture_b88_c0_s81_enable_source_allocated = (capture_b88_c0_s81_enable_source_issue ? capture_b88_c0_s81_enable_source_r0_next : 1'd0);
wire capture_b88_c0_s82_enable_source_issue = blk1000088_commit[0];
wire capture_b88_c0_s82_enable_source_r0_next = capture_b88_c0_s82_enable_source_r0_next_q;
wire capture_b88_c0_s82_row_read_e2_age2_r0 = capture_b88_c0_s82_enable_source_r0_age1_q;
wire capture_b88_c0_s82_enable_source_allocated = (capture_b88_c0_s82_enable_source_issue ? capture_b88_c0_s82_enable_source_r0_next : 1'd0);
wire capture_b88_c0_s83_enable_source_issue = blk1000088_commit[0];
wire capture_b88_c0_s83_enable_source_r0_next = capture_b88_c0_s83_enable_source_r0_next_q;
wire capture_b88_c0_s83_row_read_e2_age2_r0 = capture_b88_c0_s83_enable_source_r0_age1_q;
wire capture_b88_c0_s83_enable_source_allocated = (capture_b88_c0_s83_enable_source_issue ? capture_b88_c0_s83_enable_source_r0_next : 1'd0);
wire capture_b88_c0_s85_enable_source_issue = blk1000088_commit[0];
wire capture_b88_c0_s85_enable_source_r0_next = capture_b88_c0_s85_enable_source_r0_next_q;
wire capture_b88_c0_s85_row_read_e2_age2_r0 = capture_b88_c0_s85_enable_source_r0_age1_q;
wire capture_b88_c0_s85_enable_source_allocated = (capture_b88_c0_s85_enable_source_issue ? capture_b88_c0_s85_enable_source_r0_next : 1'd0);
wire capture_b88_c0_s97_enable_source_issue = blk1000088_commit[0];
wire capture_b88_c0_s97_enable_source_r0_next = capture_b88_c0_s97_enable_source_r0_next_q;
wire capture_b88_c0_s97_row_read_e2_age2_r0 = capture_b88_c0_s97_enable_source_r0_age1_q;
wire capture_b88_c0_s97_enable_source_allocated = (capture_b88_c0_s97_enable_source_issue ? capture_b88_c0_s97_enable_source_r0_next : 1'd0);
wire capture_b88_c0_s117_enable_source_issue = blk1000088_commit[0];
wire capture_b88_c0_s117_enable_source_r0_next = capture_b88_c0_s117_enable_source_r0_next_q;
wire capture_b88_c0_s117_row_read_e2_age2_r0 = capture_b88_c0_s117_enable_source_r0_age1_q;
wire capture_b88_c0_s117_enable_source_allocated = (capture_b88_c0_s117_enable_source_issue ? capture_b88_c0_s117_enable_source_r0_next : 1'd0);
wire capture_b88_c0_s118_enable_source_issue = blk1000088_commit[0];
wire capture_b88_c0_s118_enable_source_r0_next = capture_b88_c0_s118_enable_source_r0_next_q;
wire capture_b88_c0_s118_row_read_e2_age2_r0 = capture_b88_c0_s118_enable_source_r0_age1_q;
wire capture_b88_c0_s118_enable_source_allocated = (capture_b88_c0_s118_enable_source_issue ? capture_b88_c0_s118_enable_source_r0_next : 1'd0);
wire capture_b88_c0_s119_enable_source_issue = blk1000088_commit[0];
wire capture_b88_c0_s119_enable_source_r0_next = capture_b88_c0_s119_enable_source_r0_next_q;
wire capture_b88_c0_s119_row_read_e2_age2_r0 = capture_b88_c0_s119_enable_source_r0_age1_q;
wire capture_b88_c0_s119_enable_source_allocated = (capture_b88_c0_s119_enable_source_issue ? capture_b88_c0_s119_enable_source_r0_next : 1'd0);
wire capture_b88_c0_s122_enable_source_issue = blk1000088_commit[0];
wire capture_b88_c0_s122_enable_source_r0_next = capture_b88_c0_s122_enable_source_r0_next_q;
wire capture_b88_c0_s122_row_read_e2_age2_r0 = capture_b88_c0_s122_enable_source_r0_age1_q;
wire capture_b88_c0_s122_enable_source_allocated = (capture_b88_c0_s122_enable_source_issue ? capture_b88_c0_s122_enable_source_r0_next : 1'd0);
wire capture_b88_c0_s124_enable_source_issue = blk1000088_commit[0];
wire capture_b88_c0_s124_enable_source_r0_next = capture_b88_c0_s124_enable_source_r0_next_q;
wire capture_b88_c0_s124_row_read_e2_age2_r0 = capture_b88_c0_s124_enable_source_r0_age1_q;
wire capture_b88_c0_s124_enable_source_allocated = (capture_b88_c0_s124_enable_source_issue ? capture_b88_c0_s124_enable_source_r0_next : 1'd0);
wire capture_b88_c0_s129_enable_source_issue = blk1000088_commit[0];
wire capture_b88_c0_s129_enable_source_r0_next = capture_b88_c0_s129_enable_source_r0_next_q;
wire capture_b88_c0_s129_row_read_e2_age2_r0 = capture_b88_c0_s129_enable_source_r0_age1_q;
wire capture_b88_c0_s129_enable_source_allocated = (capture_b88_c0_s129_enable_source_issue ? capture_b88_c0_s129_enable_source_r0_next : 1'd0);
wire capture_b88_c0_s145_enable_source_issue = blk1000088_commit[0];
wire capture_b88_c0_s145_enable_source_r0_next = capture_b88_c0_s145_enable_source_r0_next_q;
wire capture_b88_c0_s145_row_read_e2_age2_r0 = capture_b88_c0_s145_enable_source_r0_age1_q;
wire capture_b88_c0_s145_enable_source_allocated = (capture_b88_c0_s145_enable_source_issue ? capture_b88_c0_s145_enable_source_r0_next : 1'd0);
wire capture_b88_c0_s146_enable_source_issue = blk1000088_commit[0];
wire capture_b88_c0_s146_enable_source_r0_next = capture_b88_c0_s146_enable_source_r0_next_q;
wire capture_b88_c0_s146_row_read_e2_age2_r0 = capture_b88_c0_s146_enable_source_r0_age1_q;
wire capture_b88_c0_s146_enable_source_allocated = (capture_b88_c0_s146_enable_source_issue ? capture_b88_c0_s146_enable_source_r0_next : 1'd0);
wire capture_b88_c0_s149_enable_source_issue = blk1000088_commit[0];
wire capture_b88_c0_s149_enable_source_r0_next = capture_b88_c0_s149_enable_source_r0_next_q;
wire capture_b88_c0_s149_row_read_e2_age2_r0 = capture_b88_c0_s149_enable_source_r0_age1_q;
wire capture_b88_c0_s149_enable_source_allocated = (capture_b88_c0_s149_enable_source_issue ? capture_b88_c0_s149_enable_source_r0_next : 1'd0);
wire capture_b88_c0_s151_enable_source_issue = blk1000088_commit[0];
wire capture_b88_c0_s151_enable_source_r0_next = capture_b88_c0_s151_enable_source_r0_next_q;
wire capture_b88_c0_s151_row_read_e2_age2_r0 = capture_b88_c0_s151_enable_source_r0_age1_q;
wire capture_b88_c0_s151_enable_source_allocated = (capture_b88_c0_s151_enable_source_issue ? capture_b88_c0_s151_enable_source_r0_next : 1'd0);
wire capture_b88_c0_s154_enable_source_issue = blk1000088_commit[0];
wire capture_b88_c0_s154_enable_source_r0_next = capture_b88_c0_s154_enable_source_r0_next_q;
wire capture_b88_c0_s154_row_read_e2_age2_r0 = capture_b88_c0_s154_enable_source_r0_age1_q;
wire capture_b88_c0_s154_enable_source_allocated = (capture_b88_c0_s154_enable_source_issue ? capture_b88_c0_s154_enable_source_r0_next : 1'd0);
wire capture_b88_c0_s156_enable_source_issue = blk1000088_commit[0];
wire capture_b88_c0_s156_enable_source_r0_next = capture_b88_c0_s156_enable_source_r0_next_q;
wire capture_b88_c0_s156_row_read_e2_age2_r0 = capture_b88_c0_s156_enable_source_r0_age1_q;
wire capture_b88_c0_s156_enable_source_allocated = (capture_b88_c0_s156_enable_source_issue ? capture_b88_c0_s156_enable_source_r0_next : 1'd0);
wire capture_b88_c0_s327_enable_source_issue = blk1000088_commit[0];
wire [2:0] capture_b88_c0_s327_enable_source_r0_next = capture_b88_c0_s327_enable_source_r0_next_q;
wire [2:0] capture_b88_c0_s327_row_read_e5_age5_r0 = capture_b88_c0_s327_enable_source_r0_age4_q;
wire [2:0] capture_b88_c0_s327_enable_source_allocated = (capture_b88_c0_s327_enable_source_issue ? capture_b88_c0_s327_enable_source_r0_next : 3'd0);
wire capture_b88_c0_s329_enable_source_issue = blk1000088_commit[0];
wire [2:0] capture_b88_c0_s329_enable_source_r0_next = capture_b88_c0_s329_enable_source_r0_next_q;
wire [2:0] capture_b88_c0_s329_row_read_e5_age5_r0 = capture_b88_c0_s329_enable_source_r0_age4_q;
wire [2:0] capture_b88_c0_s329_enable_source_allocated = (capture_b88_c0_s329_enable_source_issue ? capture_b88_c0_s329_enable_source_r0_next : 3'd0);
wire capture_b88_c0_s351_enable_source_issue = blk1000088_commit[0];
wire [2:0] capture_b88_c0_s351_enable_source_r0_next = capture_b88_c0_s351_enable_source_r0_next_q;
wire [2:0] capture_b88_c0_s351_row_read_e5_age5_r0 = capture_b88_c0_s351_enable_source_r0_age4_q;
wire [2:0] capture_b88_c0_s351_enable_source_allocated = (capture_b88_c0_s351_enable_source_issue ? capture_b88_c0_s351_enable_source_r0_next : 3'd0);
wire capture_b88_c0_s353_enable_source_issue = blk1000088_commit[0];
wire [2:0] capture_b88_c0_s353_enable_source_r0_next = capture_b88_c0_s353_enable_source_r0_next_q;
wire [2:0] capture_b88_c0_s353_row_read_e5_age5_r0 = capture_b88_c0_s353_enable_source_r0_age4_q;
wire [2:0] capture_b88_c0_s353_enable_source_allocated = (capture_b88_c0_s353_enable_source_issue ? capture_b88_c0_s353_enable_source_r0_next : 3'd0);
wire capture_b88_c0_s373_enable_source_issue = blk1000088_commit[0];
wire [2:0] capture_b88_c0_s373_enable_source_r0_next = capture_b88_c0_s373_enable_source_r0_next_q;
wire [2:0] capture_b88_c0_s373_row_read_e5_age5_r0 = capture_b88_c0_s373_enable_source_r0_age4_q;
wire [2:0] capture_b88_c0_s373_enable_source_allocated = (capture_b88_c0_s373_enable_source_issue ? capture_b88_c0_s373_enable_source_r0_next : 3'd0);
wire capture_b88_c0_s375_enable_source_issue = blk1000088_commit[0];
wire [2:0] capture_b88_c0_s375_enable_source_r0_next = capture_b88_c0_s375_enable_source_r0_next_q;
wire [2:0] capture_b88_c0_s375_row_read_e5_age5_r0 = capture_b88_c0_s375_enable_source_r0_age4_q;
wire [2:0] capture_b88_c0_s375_enable_source_allocated = (capture_b88_c0_s375_enable_source_issue ? capture_b88_c0_s375_enable_source_r0_next : 3'd0);
wire capture_b88_c0_s387_enable_source_issue = blk1000088_commit[0];
wire [2:0] capture_b88_c0_s387_enable_source_r0_next = capture_b88_c0_s387_enable_source_r0_next_q;
wire [2:0] capture_b88_c0_s387_row_read_e5_age5_r0 = capture_b88_c0_s387_enable_source_r0_age4_q;
wire [2:0] capture_b88_c0_s387_enable_source_allocated = (capture_b88_c0_s387_enable_source_issue ? capture_b88_c0_s387_enable_source_r0_next : 3'd0);
wire capture_b88_c0_s388_enable_source_issue = blk1000088_commit[0];
wire [2:0] capture_b88_c0_s388_enable_source_r0_next = capture_b88_c0_s388_enable_source_r0_next_q;
wire [2:0] capture_b88_c0_s388_row_read_e5_age5_r0 = capture_b88_c0_s388_enable_source_r0_age4_q;
wire [2:0] capture_b88_c0_s388_enable_source_allocated = (capture_b88_c0_s388_enable_source_issue ? capture_b88_c0_s388_enable_source_r0_next : 3'd0);
wire capture_b88_c0_s431_enable_source_issue = blk1000088_commit[0];
wire [2:0] capture_b88_c0_s431_enable_source_r0_next = capture_b88_c0_s431_enable_source_r0_next_q;
wire [2:0] capture_b88_c0_s431_row_read_e5_age5_r0 = capture_b88_c0_s431_enable_source_r0_age4_q;
wire [2:0] capture_b88_c0_s431_enable_source_allocated = (capture_b88_c0_s431_enable_source_issue ? capture_b88_c0_s431_enable_source_r0_next : 3'd0);
wire capture_b88_c0_s432_enable_source_issue = blk1000088_commit[0];
wire [2:0] capture_b88_c0_s432_enable_source_r0_next = capture_b88_c0_s432_enable_source_r0_next_q;
wire [2:0] capture_b88_c0_s432_row_read_e6_age6_r0 = capture_b88_c0_s432_enable_source_r0_age5_q;
wire [2:0] capture_b88_c0_s432_enable_source_allocated = (capture_b88_c0_s432_enable_source_issue ? capture_b88_c0_s432_enable_source_r0_next : 3'd0);
wire capture_b88_c0_s439_enable_source_issue = blk1000088_commit[0];
wire [2:0] capture_b88_c0_s439_enable_source_r0_next = capture_b88_c0_s439_enable_source_r0_next_q;
wire [2:0] capture_b88_c0_s439_row_read_e5_age5_r0 = capture_b88_c0_s439_enable_source_r0_age4_q;
wire [2:0] capture_b88_c0_s439_enable_source_allocated = (capture_b88_c0_s439_enable_source_issue ? capture_b88_c0_s439_enable_source_r0_next : 3'd0);
wire capture_b88_c0_s440_enable_source_issue = blk1000088_commit[0];
wire [2:0] capture_b88_c0_s440_enable_source_r0_next = capture_b88_c0_s440_enable_source_r0_next_q;
wire [2:0] capture_b88_c0_s440_row_read_e6_age6_r0 = capture_b88_c0_s440_enable_source_r0_age5_q;
wire [2:0] capture_b88_c0_s440_enable_source_allocated = (capture_b88_c0_s440_enable_source_issue ? capture_b88_c0_s440_enable_source_r0_next : 3'd0);
wire capture_b88_c0_s459_enable_source_issue = blk1000088_commit[0];
wire [2:0] capture_b88_c0_s459_enable_source_r0_next = capture_b88_c0_s459_enable_source_r0_next_q;
wire [2:0] capture_b88_c0_s459_row_read_e6_age6_r0 = capture_b88_c0_s459_enable_source_r0_age5_q;
wire [2:0] capture_b88_c0_s459_enable_source_allocated = (capture_b88_c0_s459_enable_source_issue ? capture_b88_c0_s459_enable_source_r0_next : 3'd0);
wire capture_b88_c0_s460_enable_source_issue = blk1000088_commit[0];
wire [2:0] capture_b88_c0_s460_enable_source_r0_next = capture_b88_c0_s460_enable_source_r0_next_q;
wire [2:0] capture_b88_c0_s460_row_read_e6_age6_r0 = capture_b88_c0_s460_enable_source_r0_age5_q;
wire [2:0] capture_b88_c0_s460_enable_source_allocated = (capture_b88_c0_s460_enable_source_issue ? capture_b88_c0_s460_enable_source_r0_next : 3'd0);
wire capture_b88_c0_s497_enable_source_issue = blk1000088_commit[0];
wire [2:0] capture_b88_c0_s497_enable_source_r0_next = capture_b88_c0_s497_enable_source_r0_next_q;
wire [2:0] capture_b88_c0_s497_row_read_e6_age6_r0 = capture_b88_c0_s497_enable_source_r0_age5_q;
wire [2:0] capture_b88_c0_s497_enable_source_allocated = (capture_b88_c0_s497_enable_source_issue ? capture_b88_c0_s497_enable_source_r0_next : 3'd0);
wire capture_b88_c1_s112_enable_source_issue = blk1000088_commit[1];
wire [1:0] capture_b88_c1_s112_enable_source_r0_next = capture_b88_c1_s112_enable_source_r0_next_q;
wire [1:0] capture_b88_c1_s112_row_read_e5_age4_r0 = capture_b88_c1_s112_enable_source_r0_age3_q;
wire [1:0] capture_b88_c1_s112_enable_source_allocated = (capture_b88_c1_s112_enable_source_issue ? capture_b88_c1_s112_enable_source_r0_next : 2'd0);
wire capture_b88_c1_s114_enable_source_issue = blk1000088_commit[1];
wire [1:0] capture_b88_c1_s114_enable_source_r0_next = capture_b88_c1_s114_enable_source_r0_next_q;
wire [1:0] capture_b88_c1_s114_row_read_e5_age4_r0 = capture_b88_c1_s114_enable_source_r0_age3_q;
wire [1:0] capture_b88_c1_s114_enable_source_allocated = (capture_b88_c1_s114_enable_source_issue ? capture_b88_c1_s114_enable_source_r0_next : 2'd0);
wire capture_b88_c1_s115_enable_source_issue = blk1000088_commit[1];
wire [1:0] capture_b88_c1_s115_enable_source_r0_next = capture_b88_c1_s115_enable_source_r0_next_q;
wire [1:0] capture_b88_c1_s115_row_read_e5_age4_r0 = capture_b88_c1_s115_enable_source_r0_age3_q;
wire [1:0] capture_b88_c1_s115_enable_source_allocated = (capture_b88_c1_s115_enable_source_issue ? capture_b88_c1_s115_enable_source_r0_next : 2'd0);
wire capture_b88_c1_s116_enable_source_issue = blk1000088_commit[1];
wire [1:0] capture_b88_c1_s116_enable_source_r0_next = capture_b88_c1_s116_enable_source_r0_next_q;
wire [1:0] capture_b88_c1_s116_row_read_e5_age4_r0 = capture_b88_c1_s116_enable_source_r0_age3_q;
wire [1:0] capture_b88_c1_s116_enable_source_allocated = (capture_b88_c1_s116_enable_source_issue ? capture_b88_c1_s116_enable_source_r0_next : 2'd0);
wire capture_b88_c1_s117_enable_source_issue = blk1000088_commit[1];
wire [1:0] capture_b88_c1_s117_enable_source_r0_next = capture_b88_c1_s117_enable_source_r0_next_q;
wire [1:0] capture_b88_c1_s117_row_read_e5_age4_r0 = capture_b88_c1_s117_enable_source_r0_age3_q;
wire [1:0] capture_b88_c1_s117_enable_source_allocated = (capture_b88_c1_s117_enable_source_issue ? capture_b88_c1_s117_enable_source_r0_next : 2'd0);
wire capture_b88_c1_s118_enable_source_issue = blk1000088_commit[1];
wire [1:0] capture_b88_c1_s118_enable_source_r0_next = capture_b88_c1_s118_enable_source_r0_next_q;
wire [1:0] capture_b88_c1_s118_row_read_e5_age4_r0 = capture_b88_c1_s118_enable_source_r0_age3_q;
wire [1:0] capture_b88_c1_s118_enable_source_allocated = (capture_b88_c1_s118_enable_source_issue ? capture_b88_c1_s118_enable_source_r0_next : 2'd0);
wire capture_b88_c1_s142_enable_source_issue = blk1000088_commit[1];
wire [1:0] capture_b88_c1_s142_enable_source_r0_next = capture_b88_c1_s142_enable_source_r0_next_q;
wire [1:0] capture_b88_c1_s142_row_read_e4_age3_r0 = capture_b88_c1_s142_enable_source_r0_age2_q;
wire [1:0] capture_b88_c1_s142_enable_source_allocated = (capture_b88_c1_s142_enable_source_issue ? capture_b88_c1_s142_enable_source_r0_next : 2'd0);
wire capture_b88_c1_s144_enable_source_issue = blk1000088_commit[1];
wire [1:0] capture_b88_c1_s144_enable_source_r0_next = capture_b88_c1_s144_enable_source_r0_next_q;
wire [1:0] capture_b88_c1_s144_row_read_e4_age3_r0 = capture_b88_c1_s144_enable_source_r0_age2_q;
wire [1:0] capture_b88_c1_s144_enable_source_allocated = (capture_b88_c1_s144_enable_source_issue ? capture_b88_c1_s144_enable_source_r0_next : 2'd0);
wire capture_b88_c1_s145_enable_source_issue = blk1000088_commit[1];
wire [1:0] capture_b88_c1_s145_enable_source_r0_next = capture_b88_c1_s145_enable_source_r0_next_q;
wire [1:0] capture_b88_c1_s145_row_read_e4_age3_r0 = capture_b88_c1_s145_enable_source_r0_age2_q;
wire [1:0] capture_b88_c1_s145_enable_source_allocated = (capture_b88_c1_s145_enable_source_issue ? capture_b88_c1_s145_enable_source_r0_next : 2'd0);
wire capture_b88_c1_s146_enable_source_issue = blk1000088_commit[1];
wire [1:0] capture_b88_c1_s146_enable_source_r0_next = capture_b88_c1_s146_enable_source_r0_next_q;
wire [1:0] capture_b88_c1_s146_row_read_e4_age3_r0 = capture_b88_c1_s146_enable_source_r0_age2_q;
wire [1:0] capture_b88_c1_s146_enable_source_allocated = (capture_b88_c1_s146_enable_source_issue ? capture_b88_c1_s146_enable_source_r0_next : 2'd0);
wire capture_b88_c1_s147_enable_source_issue = blk1000088_commit[1];
wire [1:0] capture_b88_c1_s147_enable_source_r0_next = capture_b88_c1_s147_enable_source_r0_next_q;
wire [1:0] capture_b88_c1_s147_row_read_e4_age3_r0 = capture_b88_c1_s147_enable_source_r0_age2_q;
wire [1:0] capture_b88_c1_s147_enable_source_allocated = (capture_b88_c1_s147_enable_source_issue ? capture_b88_c1_s147_enable_source_r0_next : 2'd0);
wire capture_b88_c1_s148_enable_source_issue = blk1000088_commit[1];
wire [1:0] capture_b88_c1_s148_enable_source_r0_next = capture_b88_c1_s148_enable_source_r0_next_q;
wire [1:0] capture_b88_c1_s148_row_read_e4_age3_r0 = capture_b88_c1_s148_enable_source_r0_age2_q;
wire [1:0] capture_b88_c1_s148_enable_source_allocated = (capture_b88_c1_s148_enable_source_issue ? capture_b88_c1_s148_enable_source_r0_next : 2'd0);
wire capture_b88_c1_s172_enable_source_issue = blk1000088_commit[1];
wire capture_b88_c1_s172_enable_source_r0_next = capture_b88_c1_s172_enable_source_r0_next_q;
wire capture_b88_c1_s172_row_read_e3_age2_r0 = capture_b88_c1_s172_enable_source_r0_age1_q;
wire capture_b88_c1_s172_enable_source_allocated = (capture_b88_c1_s172_enable_source_issue ? capture_b88_c1_s172_enable_source_r0_next : 1'd0);
wire capture_b88_c1_s174_enable_source_issue = blk1000088_commit[1];
wire capture_b88_c1_s174_enable_source_r0_next = capture_b88_c1_s174_enable_source_r0_next_q;
wire capture_b88_c1_s174_row_read_e3_age2_r0 = capture_b88_c1_s174_enable_source_r0_age1_q;
wire capture_b88_c1_s174_enable_source_allocated = (capture_b88_c1_s174_enable_source_issue ? capture_b88_c1_s174_enable_source_r0_next : 1'd0);
wire capture_b88_c1_s175_enable_source_issue = blk1000088_commit[1];
wire capture_b88_c1_s175_enable_source_r0_next = capture_b88_c1_s175_enable_source_r0_next_q;
wire capture_b88_c1_s175_row_read_e3_age2_r0 = capture_b88_c1_s175_enable_source_r0_age1_q;
wire capture_b88_c1_s175_enable_source_allocated = (capture_b88_c1_s175_enable_source_issue ? capture_b88_c1_s175_enable_source_r0_next : 1'd0);
wire capture_b88_c1_s176_enable_source_issue = blk1000088_commit[1];
wire capture_b88_c1_s176_enable_source_r0_next = capture_b88_c1_s176_enable_source_r0_next_q;
wire capture_b88_c1_s176_row_read_e3_age2_r0 = capture_b88_c1_s176_enable_source_r0_age1_q;
wire capture_b88_c1_s176_enable_source_allocated = (capture_b88_c1_s176_enable_source_issue ? capture_b88_c1_s176_enable_source_r0_next : 1'd0);
wire capture_b88_c1_s177_enable_source_issue = blk1000088_commit[1];
wire capture_b88_c1_s177_enable_source_r0_next = capture_b88_c1_s177_enable_source_r0_next_q;
wire capture_b88_c1_s177_row_read_e3_age2_r0 = capture_b88_c1_s177_enable_source_r0_age1_q;
wire capture_b88_c1_s177_enable_source_allocated = (capture_b88_c1_s177_enable_source_issue ? capture_b88_c1_s177_enable_source_r0_next : 1'd0);
wire capture_b88_c1_s178_enable_source_issue = blk1000088_commit[1];
wire capture_b88_c1_s178_enable_source_r0_next = capture_b88_c1_s178_enable_source_r0_next_q;
wire capture_b88_c1_s178_row_read_e3_age2_r0 = capture_b88_c1_s178_enable_source_r0_age1_q;
wire capture_b88_c1_s178_enable_source_allocated = (capture_b88_c1_s178_enable_source_issue ? capture_b88_c1_s178_enable_source_r0_next : 1'd0);
wire capture_b88_c1_s202_enable_source_issue = blk1000088_commit[1];
wire capture_b88_c1_s202_enable_source_r0_next = capture_b88_c1_s202_enable_source_r0_next_q;
wire capture_b88_c1_s202_row_read_e3_age2_r0 = capture_b88_c1_s202_enable_source_r0_age1_q;
wire capture_b88_c1_s202_enable_source_allocated = (capture_b88_c1_s202_enable_source_issue ? capture_b88_c1_s202_enable_source_r0_next : 1'd0);
wire capture_b88_c1_s204_enable_source_issue = blk1000088_commit[1];
wire capture_b88_c1_s204_enable_source_r0_next = capture_b88_c1_s204_enable_source_r0_next_q;
wire capture_b88_c1_s204_row_read_e3_age2_r0 = capture_b88_c1_s204_enable_source_r0_age1_q;
wire capture_b88_c1_s204_enable_source_allocated = (capture_b88_c1_s204_enable_source_issue ? capture_b88_c1_s204_enable_source_r0_next : 1'd0);
wire capture_b88_c1_s205_enable_source_issue = blk1000088_commit[1];
wire capture_b88_c1_s205_enable_source_r0_next = capture_b88_c1_s205_enable_source_r0_next_q;
wire capture_b88_c1_s205_row_read_e3_age2_r0 = capture_b88_c1_s205_enable_source_r0_age1_q;
wire capture_b88_c1_s205_enable_source_allocated = (capture_b88_c1_s205_enable_source_issue ? capture_b88_c1_s205_enable_source_r0_next : 1'd0);
wire capture_b88_c1_s206_enable_source_issue = blk1000088_commit[1];
wire capture_b88_c1_s206_enable_source_r0_next = capture_b88_c1_s206_enable_source_r0_next_q;
wire capture_b88_c1_s206_row_read_e3_age2_r0 = capture_b88_c1_s206_enable_source_r0_age1_q;
wire capture_b88_c1_s206_enable_source_allocated = (capture_b88_c1_s206_enable_source_issue ? capture_b88_c1_s206_enable_source_r0_next : 1'd0);
wire capture_b88_c1_s207_enable_source_issue = blk1000088_commit[1];
wire capture_b88_c1_s207_enable_source_r0_next = capture_b88_c1_s207_enable_source_r0_next_q;
wire capture_b88_c1_s207_row_read_e3_age2_r0 = capture_b88_c1_s207_enable_source_r0_age1_q;
wire capture_b88_c1_s207_enable_source_allocated = (capture_b88_c1_s207_enable_source_issue ? capture_b88_c1_s207_enable_source_r0_next : 1'd0);
wire capture_b88_c1_s208_enable_source_issue = blk1000088_commit[1];
wire capture_b88_c1_s208_enable_source_r0_next = capture_b88_c1_s208_enable_source_r0_next_q;
wire capture_b88_c1_s208_row_read_e3_age2_r0 = capture_b88_c1_s208_enable_source_r0_age1_q;
wire capture_b88_c1_s208_enable_source_allocated = (capture_b88_c1_s208_enable_source_issue ? capture_b88_c1_s208_enable_source_r0_next : 1'd0);
wire capture_b88_c1_s269_enable_source_issue = blk1000088_commit[1];
wire [1:0] capture_b88_c1_s269_enable_source_r0_next = capture_b88_c1_s269_enable_source_r0_next_q;
wire [1:0] capture_b88_c1_s269_row_read_e5_age4_r0 = capture_b88_c1_s269_enable_source_r0_age3_q;
wire [1:0] capture_b88_c1_s269_enable_source_allocated = (capture_b88_c1_s269_enable_source_issue ? capture_b88_c1_s269_enable_source_r0_next : 2'd0);
wire capture_b88_c1_s270_enable_source_issue = blk1000088_commit[1];
wire [1:0] capture_b88_c1_s270_enable_source_r0_next = capture_b88_c1_s270_enable_source_r0_next_q;
wire [1:0] capture_b88_c1_s270_row_read_e5_age4_r0 = capture_b88_c1_s270_enable_source_r0_age3_q;
wire [1:0] capture_b88_c1_s270_enable_source_allocated = (capture_b88_c1_s270_enable_source_issue ? capture_b88_c1_s270_enable_source_r0_next : 2'd0);
wire capture_b88_c1_s271_enable_source_issue = blk1000088_commit[1];
wire [1:0] capture_b88_c1_s271_enable_source_r0_next = capture_b88_c1_s271_enable_source_r0_next_q;
wire [1:0] capture_b88_c1_s271_row_read_e5_age4_r0 = capture_b88_c1_s271_enable_source_r0_age3_q;
wire [1:0] capture_b88_c1_s271_enable_source_allocated = (capture_b88_c1_s271_enable_source_issue ? capture_b88_c1_s271_enable_source_r0_next : 2'd0);
wire capture_b88_c1_s273_enable_source_issue = blk1000088_commit[1];
wire [1:0] capture_b88_c1_s273_enable_source_r0_next = capture_b88_c1_s273_enable_source_r0_next_q;
wire [1:0] capture_b88_c1_s273_row_read_e5_age4_r0 = capture_b88_c1_s273_enable_source_r0_age3_q;
wire [1:0] capture_b88_c1_s273_enable_source_allocated = (capture_b88_c1_s273_enable_source_issue ? capture_b88_c1_s273_enable_source_r0_next : 2'd0);
wire capture_b88_c1_s289_enable_source_issue = blk1000088_commit[1];
wire [1:0] capture_b88_c1_s289_enable_source_r0_next = capture_b88_c1_s289_enable_source_r0_next_q;
wire [1:0] capture_b88_c1_s289_row_read_e5_age4_r0 = capture_b88_c1_s289_enable_source_r0_age3_q;
wire [1:0] capture_b88_c1_s289_enable_source_allocated = (capture_b88_c1_s289_enable_source_issue ? capture_b88_c1_s289_enable_source_r0_next : 2'd0);
wire capture_b88_c1_s291_enable_source_issue = blk1000088_commit[1];
wire [1:0] capture_b88_c1_s291_enable_source_r0_next = capture_b88_c1_s291_enable_source_r0_next_q;
wire [1:0] capture_b88_c1_s291_row_read_e5_age4_r0 = capture_b88_c1_s291_enable_source_r0_age3_q;
wire [1:0] capture_b88_c1_s291_enable_source_allocated = (capture_b88_c1_s291_enable_source_issue ? capture_b88_c1_s291_enable_source_r0_next : 2'd0);
wire capture_b88_c2_s14_enable_source_issue = blk1000088_commit[2];
wire [1:0] capture_b88_c2_s14_enable_source_r0_next = capture_b88_c2_s14_enable_source_r0_next_q;
wire [1:0] capture_b88_c2_s14_row_read_e5_age3_r0 = capture_b88_c2_s14_enable_source_r0_age2_q;
wire [1:0] capture_b88_c2_s14_enable_source_allocated = (capture_b88_c2_s14_enable_source_issue ? capture_b88_c2_s14_enable_source_r0_next : 2'd0);
wire capture_b88_c2_s15_enable_source_issue = blk1000088_commit[2];
wire [1:0] capture_b88_c2_s15_enable_source_r0_next = capture_b88_c2_s15_enable_source_r0_next_q;
wire [1:0] capture_b88_c2_s15_row_read_e5_age3_r0 = capture_b88_c2_s15_enable_source_r0_age2_q;
wire [1:0] capture_b88_c2_s15_enable_source_allocated = (capture_b88_c2_s15_enable_source_issue ? capture_b88_c2_s15_enable_source_r0_next : 2'd0);
wire capture_b88_c2_s20_enable_source_issue = blk1000088_commit[2];
wire [1:0] capture_b88_c2_s20_enable_source_r0_next = capture_b88_c2_s20_enable_source_r0_next_q;
wire [1:0] capture_b88_c2_s20_row_read_e5_age3_r0 = capture_b88_c2_s20_enable_source_r0_age2_q;
wire [1:0] capture_b88_c2_s20_enable_source_allocated = (capture_b88_c2_s20_enable_source_issue ? capture_b88_c2_s20_enable_source_r0_next : 2'd0);
wire capture_b88_c2_s21_enable_source_issue = blk1000088_commit[2];
wire [1:0] capture_b88_c2_s21_enable_source_r0_next = capture_b88_c2_s21_enable_source_r0_next_q;
wire [1:0] capture_b88_c2_s21_row_read_e5_age3_r0 = capture_b88_c2_s21_enable_source_r0_age2_q;
wire [1:0] capture_b88_c2_s21_enable_source_allocated = (capture_b88_c2_s21_enable_source_issue ? capture_b88_c2_s21_enable_source_r0_next : 2'd0);
wire capture_b88_c2_s26_enable_source_issue = blk1000088_commit[2];
wire [1:0] capture_b88_c2_s26_enable_source_r0_next = capture_b88_c2_s26_enable_source_r0_next_q;
wire [1:0] capture_b88_c2_s26_row_read_e5_age3_r0 = capture_b88_c2_s26_enable_source_r0_age2_q;
wire [1:0] capture_b88_c2_s26_enable_source_allocated = (capture_b88_c2_s26_enable_source_issue ? capture_b88_c2_s26_enable_source_r0_next : 2'd0);
wire capture_b88_c2_s27_enable_source_issue = blk1000088_commit[2];
wire [1:0] capture_b88_c2_s27_enable_source_r0_next = capture_b88_c2_s27_enable_source_r0_next_q;
wire [1:0] capture_b88_c2_s27_row_read_e5_age3_r0 = capture_b88_c2_s27_enable_source_r0_age2_q;
wire [1:0] capture_b88_c2_s27_enable_source_allocated = (capture_b88_c2_s27_enable_source_issue ? capture_b88_c2_s27_enable_source_r0_next : 2'd0);
wire capture_b88_c2_s32_enable_source_issue = blk1000088_commit[2];
wire [1:0] capture_b88_c2_s32_enable_source_r0_next = capture_b88_c2_s32_enable_source_r0_next_q;
wire [1:0] capture_b88_c2_s32_row_read_e5_age3_r0 = capture_b88_c2_s32_enable_source_r0_age2_q;
wire [1:0] capture_b88_c2_s32_enable_source_allocated = (capture_b88_c2_s32_enable_source_issue ? capture_b88_c2_s32_enable_source_r0_next : 2'd0);
wire capture_b88_c2_s33_enable_source_issue = blk1000088_commit[2];
wire [1:0] capture_b88_c2_s33_enable_source_r0_next = capture_b88_c2_s33_enable_source_r0_next_q;
wire [1:0] capture_b88_c2_s33_row_read_e5_age3_r0 = capture_b88_c2_s33_enable_source_r0_age2_q;
wire [1:0] capture_b88_c2_s33_enable_source_allocated = (capture_b88_c2_s33_enable_source_issue ? capture_b88_c2_s33_enable_source_r0_next : 2'd0);
wire capture_b88_c2_s76_enable_source_issue = blk1000088_commit[2];
wire [1:0] capture_b88_c2_s76_enable_source_r0_next = capture_b88_c2_s76_enable_source_r0_next_q;
wire [1:0] capture_b88_c2_s76_row_read_e5_age3_r0 = capture_b88_c2_s76_enable_source_r0_age2_q;
wire [1:0] capture_b88_c2_s76_enable_source_allocated = (capture_b88_c2_s76_enable_source_issue ? capture_b88_c2_s76_enable_source_r0_next : 2'd0);
wire capture_b88_c2_s77_enable_source_issue = blk1000088_commit[2];
wire [1:0] capture_b88_c2_s77_enable_source_r0_next = capture_b88_c2_s77_enable_source_r0_next_q;
wire [1:0] capture_b88_c2_s77_row_read_e5_age3_r0 = capture_b88_c2_s77_enable_source_r0_age2_q;
wire [1:0] capture_b88_c2_s77_enable_source_allocated = (capture_b88_c2_s77_enable_source_issue ? capture_b88_c2_s77_enable_source_r0_next : 2'd0);
wire operator0_request = (blk1000087_r0_live & blk1000087_commit[0]);
wire operator0_body_slot0_live = (operator0_request | operator0_body_slot0_live_q);
wire [1:0] operator0_body_slot0_age = (operator0_request ? 2'd0 : operator0_body_slot0_age_q);
wire [1:0] operator0_body_slot0_age_saved = operator0_body_slot0_age_q;
wire [11:0] operator0_body_slot0_scalar1_owner0;
wire [12:0] operator0_body_slot0_scalar2_owner0;
wire operator0_body_slot0_scalar3_owner0;
wire operator0_body_operator0_event1_s0 = (operator0_body_slot0_live_q & ($unsigned({{62{1'b0}}, operator0_body_slot0_age_saved}) == $unsigned(64'd1)));
wire [31:0] blk1000031_write_1_0_4139_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_0_4184_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_1_4185_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_2_4186_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_3_6096_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_4_6098_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_5_6100_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_6_4193_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_7_4194_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_8_4195_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_9_4196_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_10_6102_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_11_6104_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_12_6106_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_13_6108_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_14_6110_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_15_6112_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_16_6114_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_17_6116_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_18_6118_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_19_6120_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_20_6122_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_21_6124_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_22_6126_data = input_home_p0_head0[31:0];
wire [31:0] blk1000045_write_1_23_4223_data = input_home_p0_head0[31:0];
wire [31:0] blk1000046_write_1_0_4224_data = input_home_p0_head0[31:0];
wire [31:0] blk1000047_write_1_0_4225_data = input_home_p0_head0[31:0];
wire [31:0] blk1000090_write_1_0_5996_data = input_home_p0_head0[31:0];
wire [31:0] blk1000093_write_1_0_4485_data = input_home_p0_head0[31:0];
wire [31:0] blk1000097_write_1_0_4490_data = input_home_p0_head0[31:0];
wire [31:0] blk1000101_write_1_0_6018_data = input_home_p0_head0[31:0];
wire [31:0] blk1000102_write_1_0_4499_data = input_home_p0_head0[31:0];
wire [31:0] blk1000106_write_1_0_4503_data = input_home_p0_head0[31:0];
wire [31:0] blk1000110_write_1_0_4507_data = input_home_p0_head0[31:0];
wire [31:0] blk1000114_write_1_0_4511_data = input_home_p0_head0[31:0];
wire [31:0] blk1000118_write_1_0_4515_data = input_home_p0_head0[31:0];
wire [31:0] blk1000122_write_1_0_4519_data = input_home_p0_head0[31:0];
wire [31:0] blk1000126_write_1_0_4523_data = input_home_p0_head0[31:0];
wire [31:0] blk1000130_write_1_0_4527_data = input_home_p0_head0[31:0];
wire [31:0] blk1000134_write_1_0_6088_data = input_home_p0_head0[31:0];
wire [15:0] fu_c0_int_shift__w16__s16__u4__VLUT29_0_p0_arm0;
wire [15:0] fu_c0_int_shift__w16__s16__u4__VLUT29_1_p0_arm0;
wire [15:0] fu_c0_int_shift__w16__s16__u4__VLUT29_2_p0_arm0;
wire [15:0] fu_c0_int_shift__w16__s16__u4__VLUT29_3_p0_arm0;
// Stationary architectural register homes (one per
// register x invocation context; never per block).
reg [31:0] arch_r4096;
initial arch_r4096 = 0;
reg [15:0] arch_r4097;
initial arch_r4097 = 16'hbfba;
reg [15:0] arch_r4098;
initial arch_r4098 = 16'hfe7d;
reg [15:0] arch_r4099;
initial arch_r4099 = 16'ha79f;
reg [15:0] arch_r4100;
initial arch_r4100 = 16'hff95;
reg [15:0] arch_r4101;
initial arch_r4101 = 16'h4ef0;
reg [15:0] arch_r4102;
initial arch_r4102 = 16'hf396;
reg [15:0] arch_r4103;
initial arch_r4103 = 16'h269d;
reg [15:0] arch_r4104;
initial arch_r4104 = 16'hfea7;
reg [11:0] arch_r4105;
initial arch_r4105 = 0;
reg [11:0] arch_r4106;
initial arch_r4106 = 0;
reg [11:0] arch_r4107;
initial arch_r4107 = 0;
reg [11:0] arch_r4108;
initial arch_r4108 = 0;
reg [11:0] arch_r4109;
initial arch_r4109 = 0;
reg [11:0] arch_r4110;
initial arch_r4110 = 0;
reg [11:0] arch_r4111;
initial arch_r4111 = 0;
reg [11:0] arch_r4112;
initial arch_r4112 = 0;
reg [11:0] arch_r4113;
initial arch_r4113 = 0;
reg [11:0] arch_r4114;
initial arch_r4114 = 0;
reg [11:0] arch_r4115;
initial arch_r4115 = 0;
reg [11:0] arch_r4116;
initial arch_r4116 = 0;
reg [11:0] arch_r4117;
initial arch_r4117 = 12'h2b5;
reg [11:0] arch_r4118;
initial arch_r4118 = 12'h113;
reg [11:0] arch_r4119;
initial arch_r4119 = 12'h519;
reg [11:0] arch_r4120;
initial arch_r4120 = 12'h17f;
reg [11:0] arch_r4121;
initial arch_r4121 = 12'h1e4;
reg [11:0] arch_r4122;
initial arch_r4122 = 12'h34c;
reg [31:0] arch_r4123;
initial arch_r4123 = 32'h4000;
reg [31:0] arch_r4124;
initial arch_r4124 = 32'h3c38;
reg [31:0] arch_r4125;
initial arch_r4125 = 32'h2aab;
reg [31:0] arch_r4126;
initial arch_r4126 = 32'h10000;
reg [11:0] arch_r4127;
initial arch_r4127 = 12'h344;
reg [11:0] arch_r4128;
initial arch_r4128 = 12'h600;
reg [11:0] arch_r4129;
initial arch_r4129 = 12'h42;
reg [11:0] arch_r4130;
initial arch_r4130 = 12'h4c;
reg [11:0] arch_r4131;
initial arch_r4131 = 12'h21c;
reg [11:0] arch_r4132;
initial arch_r4132 = 12'h3c0;
reg [31:0] arch_r4133;
initial arch_r4133 = 0;
reg [31:0] arch_r4134;
initial arch_r4134 = 0;
reg [31:0] arch_r4135;
initial arch_r4135 = 0;
reg [7:0] arch_r4136;
initial arch_r4136 = 0;
reg [31:0] arch_r4137;
initial arch_r4137 = 0;
reg [5:0] arch_r4138;
initial arch_r4138 = 0;
reg [31:0] arch_r4139;
initial arch_r4139 = 0;
reg [31:0] arch_r4224;
initial arch_r4224 = 0;
reg [31:0] arch_r4225;
initial arch_r4225 = 0;
reg [13:0] arch_r4226;
initial arch_r4226 = 0;
reg [10:0] arch_r4227;
initial arch_r4227 = 0;
reg arch_r4228;
initial arch_r4228 = 0;
reg [10:0] arch_r4229;
initial arch_r4229 = 0;
reg arch_r4230;
initial arch_r4230 = 0;
reg [14:0] arch_r4231;
initial arch_r4231 = 0;
reg [14:0] arch_r4233;
initial arch_r4233 = 0;
reg arch_r4234;
initial arch_r4234 = 0;
reg arch_r4235;
initial arch_r4235 = 0;
reg [8:0] arch_r4236;
initial arch_r4236 = 0;
reg arch_r4237;
initial arch_r4237 = 0;
reg arch_r4238;
initial arch_r4238 = 0;
reg arch_r4239;
initial arch_r4239 = 0;
reg arch_r4240;
initial arch_r4240 = 0;
reg arch_r4241;
initial arch_r4241 = 0;
reg arch_r4242;
initial arch_r4242 = 0;
reg arch_r4243;
initial arch_r4243 = 0;
reg arch_r4244;
initial arch_r4244 = 0;
reg arch_r4245;
initial arch_r4245 = 0;
reg arch_r4246;
initial arch_r4246 = 0;
reg arch_r4247;
initial arch_r4247 = 0;
reg arch_r4248;
initial arch_r4248 = 0;
reg arch_r4249;
initial arch_r4249 = 0;
reg arch_r4250;
initial arch_r4250 = 0;
reg arch_r4251;
initial arch_r4251 = 0;
reg arch_r4252;
initial arch_r4252 = 0;
reg arch_r4253;
initial arch_r4253 = 0;
reg arch_r4254;
initial arch_r4254 = 0;
reg arch_r4255;
initial arch_r4255 = 0;
reg arch_r4256;
initial arch_r4256 = 0;
reg arch_r4257;
initial arch_r4257 = 0;
reg [12:0] arch_r4258;
initial arch_r4258 = 0;
reg [12:0] arch_r4259;
initial arch_r4259 = 0;
reg arch_r4260;
initial arch_r4260 = 0;
reg [4:0] arch_r4261;
initial arch_r4261 = 0;
reg [12:0] arch_r4262;
initial arch_r4262 = 0;
reg [12:0] arch_r4263;
initial arch_r4263 = 0;
reg [15:0] arch_r4264;
initial arch_r4264 = 0;
reg [15:0] arch_r4265;
initial arch_r4265 = 0;
reg [12:0] arch_r4266;
initial arch_r4266 = 0;
reg [5:0] arch_r4267;
initial arch_r4267 = 0;
reg [12:0] arch_r4268;
initial arch_r4268 = 0;
reg [12:0] arch_r4269;
initial arch_r4269 = 0;
reg [12:0] arch_r4270;
initial arch_r4270 = 0;
reg [12:0] arch_r4271;
initial arch_r4271 = 0;
reg [12:0] arch_r4272;
initial arch_r4272 = 0;
reg [12:0] arch_r4273;
initial arch_r4273 = 0;
reg [12:0] arch_r4274;
initial arch_r4274 = 0;
reg [12:0] arch_r4275;
initial arch_r4275 = 0;
reg [12:0] arch_r4276;
initial arch_r4276 = 0;
reg [12:0] arch_r4277;
initial arch_r4277 = 0;
reg [12:0] arch_r4278;
initial arch_r4278 = 0;
reg [12:0] arch_r4279;
initial arch_r4279 = 0;
reg [12:0] arch_r4280;
initial arch_r4280 = 0;
reg [12:0] arch_r4281;
initial arch_r4281 = 0;
reg [12:0] arch_r4282;
initial arch_r4282 = 0;
reg [12:0] arch_r4283;
initial arch_r4283 = 0;
reg arch_r4284;
initial arch_r4284 = 0;
reg [7:0] arch_r4285;
initial arch_r4285 = 0;
reg [12:0] arch_r4286;
initial arch_r4286 = 0;
reg [31:0] arch_r4287;
initial arch_r4287 = 0;
reg [31:0] arch_r4288;
initial arch_r4288 = 0;
reg [31:0] arch_r4289;
initial arch_r4289 = 0;
reg [8:0] arch_r4290;
initial arch_r4290 = 0;
reg arch_r4291;
initial arch_r4291 = 0;
reg [12:0] arch_r4292;
initial arch_r4292 = 0;
reg [12:0] arch_r4293;
initial arch_r4293 = 0;
reg [12:0] arch_r4294;
initial arch_r4294 = 0;
reg arch_r4295;
initial arch_r4295 = 0;
reg [4:0] arch_r4296;
initial arch_r4296 = 0;
reg [5:0] arch_r4297;
initial arch_r4297 = 0;
reg [4:0] arch_r4298;
initial arch_r4298 = 0;
reg arch_r4299;
initial arch_r4299 = 0;
reg arch_r4300;
initial arch_r4300 = 0;
reg arch_r4301;
initial arch_r4301 = 0;
reg arch_r4302;
initial arch_r4302 = 0;
reg [4:0] arch_r4303;
initial arch_r4303 = 0;
reg [5:0] arch_r4304;
initial arch_r4304 = 0;
reg [4:0] arch_r4305;
initial arch_r4305 = 0;
reg arch_r4306;
initial arch_r4306 = 0;
reg arch_r4307;
initial arch_r4307 = 0;
reg arch_r4308;
initial arch_r4308 = 0;
reg arch_r4309;
initial arch_r4309 = 0;
reg [4:0] arch_r4310;
initial arch_r4310 = 0;
reg [5:0] arch_r4311;
initial arch_r4311 = 0;
reg [4:0] arch_r4312;
initial arch_r4312 = 0;
reg arch_r4313;
initial arch_r4313 = 0;
reg arch_r4314;
initial arch_r4314 = 0;
reg arch_r4315;
initial arch_r4315 = 0;
reg arch_r4316;
initial arch_r4316 = 0;
reg [4:0] arch_r4317;
initial arch_r4317 = 0;
reg [5:0] arch_r4318;
initial arch_r4318 = 0;
reg [4:0] arch_r4319;
initial arch_r4319 = 0;
reg arch_r4320;
initial arch_r4320 = 0;
reg arch_r4321;
initial arch_r4321 = 0;
reg arch_r4322;
initial arch_r4322 = 0;
reg [12:0] arch_r4327;
initial arch_r4327 = 0;
reg [12:0] arch_r4328;
initial arch_r4328 = 0;
reg [12:0] arch_r4329;
initial arch_r4329 = 0;
reg [12:0] arch_r4330;
initial arch_r4330 = 0;
reg [13:0] arch_r4331;
initial arch_r4331 = 0;
reg [12:0] arch_r4332;
initial arch_r4332 = 0;
reg [12:0] arch_r4333;
initial arch_r4333 = 0;
reg [12:0] arch_r4334;
initial arch_r4334 = 0;
reg [12:0] arch_r4335;
initial arch_r4335 = 0;
reg [12:0] arch_r4336;
initial arch_r4336 = 0;
reg [12:0] arch_r4337;
initial arch_r4337 = 0;
reg [12:0] arch_r4338;
initial arch_r4338 = 0;
reg [12:0] arch_r4339;
initial arch_r4339 = 0;
reg [12:0] arch_r4340;
initial arch_r4340 = 0;
reg [12:0] arch_r4341;
initial arch_r4341 = 0;
reg [13:0] arch_r4342;
initial arch_r4342 = 0;
reg [15:0] arch_r4343;
initial arch_r4343 = 0;
reg [15:0] arch_r4344;
initial arch_r4344 = 0;
reg [13:0] arch_r4345;
initial arch_r4345 = 0;
reg [13:0] arch_r4346;
initial arch_r4346 = 0;
reg [13:0] arch_r4347;
initial arch_r4347 = 0;
reg [13:0] arch_r4348;
initial arch_r4348 = 0;
reg [13:0] arch_r4349;
initial arch_r4349 = 0;
reg [13:0] arch_r4350;
initial arch_r4350 = 0;
reg [13:0] arch_r4351;
initial arch_r4351 = 0;
reg [31:0] arch_r4355;
initial arch_r4355 = 0;
reg [31:0] arch_r4356;
initial arch_r4356 = 0;
reg [31:0] arch_r4357;
initial arch_r4357 = 0;
reg [31:0] arch_r4358;
initial arch_r4358 = 0;
reg [31:0] arch_r4359;
initial arch_r4359 = 0;
reg [6:0] arch_r4360;
initial arch_r4360 = 0;
reg [4:0] arch_r4361;
initial arch_r4361 = 0;
reg [15:0] arch_r4362;
initial arch_r4362 = 0;
reg [3:0] arch_r4363;
initial arch_r4363 = 0;
reg [31:0] arch_r4364;
initial arch_r4364 = 0;
reg [31:0] arch_r4365;
initial arch_r4365 = 0;
reg [31:0] arch_r4366;
initial arch_r4366 = 0;
reg [30:0] arch_r4367;
initial arch_r4367 = 0;
reg arch_r4368;
initial arch_r4368 = 0;
reg [3:0] arch_r4369;
initial arch_r4369 = 0;
reg [14:0] arch_r4370;
initial arch_r4370 = 0;
reg arch_r4371;
initial arch_r4371 = 0;
reg arch_r4372;
initial arch_r4372 = 0;
reg [31:0] arch_r4373;
initial arch_r4373 = 0;
reg arch_r4374;
initial arch_r4374 = 0;
reg arch_r4375;
initial arch_r4375 = 0;
reg arch_r4376;
initial arch_r4376 = 0;
reg arch_r4377;
initial arch_r4377 = 0;
reg arch_r4378;
initial arch_r4378 = 0;
reg [5:0] arch_r4379;
initial arch_r4379 = 0;
reg arch_r4380;
initial arch_r4380 = 0;
reg arch_r4381;
initial arch_r4381 = 0;
reg arch_r4382;
initial arch_r4382 = 0;
reg arch_r4383;
initial arch_r4383 = 0;
reg [12:0] arch_r4384;
initial arch_r4384 = 0;
reg arch_r4385;
initial arch_r4385 = 0;
reg arch_r4386;
initial arch_r4386 = 0;
reg arch_r4387;
initial arch_r4387 = 0;
reg [31:0] arch_r4388;
initial arch_r4388 = 0;
reg [31:0] arch_r4389;
initial arch_r4389 = 0;
reg [31:0] arch_r4390;
initial arch_r4390 = 0;
reg [31:0] arch_r4391;
initial arch_r4391 = 0;
reg arch_r4392;
initial arch_r4392 = 0;
reg arch_r4393;
initial arch_r4393 = 0;
reg [31:0] arch_r4394;
initial arch_r4394 = 0;
reg [31:0] arch_r4395;
initial arch_r4395 = 0;
reg [31:0] arch_r4396;
initial arch_r4396 = 0;
reg [31:0] arch_r4397;
initial arch_r4397 = 0;
reg arch_r4398;
initial arch_r4398 = 0;
reg arch_r4399;
initial arch_r4399 = 0;
reg [31:0] arch_r4400;
initial arch_r4400 = 0;
reg [31:0] arch_r4401;
initial arch_r4401 = 0;
reg [31:0] arch_r4402;
initial arch_r4402 = 0;
reg [31:0] arch_r4403;
initial arch_r4403 = 0;
reg arch_r4404;
initial arch_r4404 = 0;
reg arch_r4405;
initial arch_r4405 = 0;
reg [31:0] arch_r4406;
initial arch_r4406 = 0;
reg [31:0] arch_r4407;
initial arch_r4407 = 0;
reg [31:0] arch_r4408;
initial arch_r4408 = 0;
reg [31:0] arch_r4409;
initial arch_r4409 = 0;
reg arch_r4410;
initial arch_r4410 = 0;
reg arch_r4411;
initial arch_r4411 = 0;
reg [31:0] arch_r4412;
initial arch_r4412 = 0;
reg [31:0] arch_r4413;
initial arch_r4413 = 0;
reg [31:0] arch_r4414;
initial arch_r4414 = 0;
reg [31:0] arch_r4415;
initial arch_r4415 = 0;
reg arch_r4416;
initial arch_r4416 = 0;
reg arch_r4417;
initial arch_r4417 = 0;
reg [31:0] arch_r4418;
initial arch_r4418 = 0;
reg [31:0] arch_r4419;
initial arch_r4419 = 0;
reg [31:0] arch_r4420;
initial arch_r4420 = 0;
reg [31:0] arch_r4421;
initial arch_r4421 = 0;
reg arch_r4422;
initial arch_r4422 = 0;
reg arch_r4423;
initial arch_r4423 = 0;
reg arch_r4424;
initial arch_r4424 = 0;
reg arch_r4425;
initial arch_r4425 = 0;
reg arch_r4426;
initial arch_r4426 = 0;
reg arch_r4427;
initial arch_r4427 = 0;
reg arch_r4431;
initial arch_r4431 = 0;
reg arch_r4432;
initial arch_r4432 = 0;
reg arch_r4433;
initial arch_r4433 = 0;
reg arch_r4434;
initial arch_r4434 = 0;
reg arch_r4435;
initial arch_r4435 = 0;
reg arch_r4436;
initial arch_r4436 = 0;
reg arch_r4437;
initial arch_r4437 = 0;
reg arch_r4438;
initial arch_r4438 = 0;
reg arch_r4439;
initial arch_r4439 = 0;
reg arch_r4440;
initial arch_r4440 = 0;
reg [31:0] arch_r4441;
initial arch_r4441 = 0;
reg [31:0] arch_r4442;
initial arch_r4442 = 0;
reg [31:0] arch_r4443;
initial arch_r4443 = 0;
reg [31:0] arch_r4444;
initial arch_r4444 = 0;
reg [31:0] arch_r4445;
initial arch_r4445 = 0;
reg [31:0] arch_r4446;
initial arch_r4446 = 0;
reg [31:0] arch_r4447;
initial arch_r4447 = 0;
reg [31:0] arch_r4448;
initial arch_r4448 = 0;
reg [31:0] arch_r4449;
initial arch_r4449 = 0;
reg [31:0] arch_r4450;
initial arch_r4450 = 0;
reg [31:0] arch_r4451;
initial arch_r4451 = 0;
reg [31:0] arch_r4452;
initial arch_r4452 = 0;
reg [31:0] arch_r4453;
initial arch_r4453 = 0;
reg [31:0] arch_r4454;
initial arch_r4454 = 0;
reg [31:0] arch_r4455;
initial arch_r4455 = 0;
reg [31:0] arch_r4456;
initial arch_r4456 = 0;
reg [31:0] arch_r4457;
initial arch_r4457 = 0;
reg [31:0] arch_r4458;
initial arch_r4458 = 0;
reg [31:0] arch_r4459;
initial arch_r4459 = 0;
reg [31:0] arch_r4460;
initial arch_r4460 = 0;
reg [31:0] arch_r4461;
initial arch_r4461 = 0;
reg [31:0] arch_r4462;
initial arch_r4462 = 0;
reg [31:0] arch_r4463;
initial arch_r4463 = 0;
reg [31:0] arch_r4464;
initial arch_r4464 = 0;
reg [8:0] arch_r4481;
initial arch_r4481 = 0;
reg [13:0] arch_r4483;
initial arch_r4483 = 0;
reg [13:0] arch_r4484;
initial arch_r4484 = 0;
reg [31:0] arch_r4485;
initial arch_r4485 = 0;
reg [13:0] arch_r4489;
initial arch_r4489 = 0;
reg [31:0] arch_r4490;
initial arch_r4490 = 0;
reg [31:0] arch_r4494;
initial arch_r4494 = 0;
reg [31:0] arch_r4495;
initial arch_r4495 = 0;
reg [10:0] arch_r4498;
initial arch_r4498 = 0;
reg [31:0] arch_r4499;
initial arch_r4499 = 0;
reg [9:0] arch_r4500;
initial arch_r4500 = 0;
reg [10:0] arch_r4502;
initial arch_r4502 = 0;
reg [31:0] arch_r4503;
initial arch_r4503 = 0;
reg [9:0] arch_r4504;
initial arch_r4504 = 0;
reg [10:0] arch_r4506;
initial arch_r4506 = 0;
reg [31:0] arch_r4507;
initial arch_r4507 = 0;
reg [9:0] arch_r4508;
initial arch_r4508 = 0;
reg [10:0] arch_r4510;
initial arch_r4510 = 0;
reg [31:0] arch_r4511;
initial arch_r4511 = 0;
reg [9:0] arch_r4512;
initial arch_r4512 = 0;
reg [10:0] arch_r4514;
initial arch_r4514 = 0;
reg [31:0] arch_r4515;
initial arch_r4515 = 0;
reg [9:0] arch_r4516;
initial arch_r4516 = 0;
reg [10:0] arch_r4518;
initial arch_r4518 = 0;
reg [31:0] arch_r4519;
initial arch_r4519 = 0;
reg [9:0] arch_r4520;
initial arch_r4520 = 0;
reg [10:0] arch_r4522;
initial arch_r4522 = 0;
reg [31:0] arch_r4523;
initial arch_r4523 = 0;
reg [9:0] arch_r4524;
initial arch_r4524 = 0;
reg [10:0] arch_r4526;
initial arch_r4526 = 0;
reg [31:0] arch_r4527;
initial arch_r4527 = 0;
reg [9:0] arch_r4528;
initial arch_r4528 = 0;
reg [31:0] arch_r4530;
initial arch_r4530 = 0;
reg [13:0] arch_r4531;
initial arch_r4531 = 0;
reg [15:0] arch_r4534;
initial arch_r4534 = 0;
reg [7:0] arch_r4568;
initial arch_r4568 = 0;
reg [7:0] arch_r4570;
initial arch_r4570 = 0;
reg [7:0] arch_r4577;
initial arch_r4577 = 0;
reg [7:0] arch_r4586;
initial arch_r4586 = 0;
reg [7:0] arch_r4596;
initial arch_r4596 = 0;
reg [7:0] arch_r4602;
initial arch_r4602 = 0;
reg [4:0] arch_r4846;
initial arch_r4846 = 0;
reg arch_r4979;
initial arch_r4979 = 0;
reg arch_r4983;
initial arch_r4983 = 0;
reg [15:0] arch_r5527;
initial arch_r5527 = 0;
reg [15:0] arch_r5531;
initial arch_r5531 = 0;
reg [31:0] arch_r5996;
initial arch_r5996 = 0;
reg [1:0] arch_r6004;
initial arch_r6004 = 0;
reg [31:0] arch_r6018;
initial arch_r6018 = 0;
reg [1:0] arch_r6029;
initial arch_r6029 = 0;
reg [1:0] arch_r6057;
initial arch_r6057 = 0;
reg [31:0] arch_r6088;
initial arch_r6088 = 0;
reg [31:0] arch_r6096;
initial arch_r6096 = 0;
reg [31:0] arch_r6098;
initial arch_r6098 = 0;
reg [31:0] arch_r6100;
initial arch_r6100 = 0;
reg [31:0] arch_r6102;
initial arch_r6102 = 0;
reg [31:0] arch_r6104;
initial arch_r6104 = 0;
reg [31:0] arch_r6106;
initial arch_r6106 = 0;
reg [31:0] arch_r6108;
initial arch_r6108 = 0;
reg [31:0] arch_r6110;
initial arch_r6110 = 0;
reg [31:0] arch_r6112;
initial arch_r6112 = 0;
reg [31:0] arch_r6114;
initial arch_r6114 = 0;
reg [31:0] arch_r6116;
initial arch_r6116 = 0;
reg [31:0] arch_r6118;
initial arch_r6118 = 0;
reg [31:0] arch_r6120;
initial arch_r6120 = 0;
reg [31:0] arch_r6122;
initial arch_r6122 = 0;
reg [31:0] arch_r6124;
initial arch_r6124 = 0;
reg [31:0] arch_r6126;
initial arch_r6126 = 0;
reg [12:0] arch_r6128;
initial arch_r6128 = 0;
reg [12:0] arch_r6129;
initial arch_r6129 = 0;
wire [31:0] arch_r4480 = arch_r4364;
wire [31:0] arch_r4479 = arch_r4365;
wire [31:0] arch_r4478 = arch_r4366;

// FU c0.int_shift__w16__s16__u4__VLUT29[0]
wire [15:0] fu_c0_int_shift__w16__s16__u4__VLUT29_0_y;
siderix_kernel__siderix_alu_shift #(
    .WIDTH(16),
    .SHIFT_W(4),
    .OUT_WIDTH(16),
    .OUTPUT_LATENCY(0),
    .FUNCTIONS(2),
    .POISON_IDLE(1)
) u_fu_c0_int_shift__w16__s16__u4__VLUT29_0 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1000088_r0_live),
    .sel(2'd1),
    .a(fu_c0_int_shift__w16__s16__u4__VLUT29_0_p0_arm0),
    .shamt(direct_out_b1000088_c0_s381_use_e0_exclude_c0_s381),
    .y(fu_c0_int_shift__w16__s16__u4__VLUT29_0_y)
);

// FU c0.int_shift__w16__s16__u4__VLUT29[1]
wire [15:0] fu_c0_int_shift__w16__s16__u4__VLUT29_1_y;
siderix_kernel__siderix_alu_shift #(
    .WIDTH(16),
    .SHIFT_W(4),
    .OUT_WIDTH(16),
    .OUTPUT_LATENCY(0),
    .FUNCTIONS(2),
    .POISON_IDLE(1)
) u_fu_c0_int_shift__w16__s16__u4__VLUT29_1 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1000088_r0_live),
    .sel(2'd1),
    .a(fu_c0_int_shift__w16__s16__u4__VLUT29_1_p0_arm0),
    .shamt(direct_out_b1000088_c0_s382_use_e0_exclude_c0_s382),
    .y(fu_c0_int_shift__w16__s16__u4__VLUT29_1_y)
);

// FU c0.int_shift__w16__s16__u4__VLUT29[2]
wire [15:0] fu_c0_int_shift__w16__s16__u4__VLUT29_2_y;
siderix_kernel__siderix_alu_shift #(
    .WIDTH(16),
    .SHIFT_W(4),
    .OUT_WIDTH(16),
    .OUTPUT_LATENCY(0),
    .FUNCTIONS(2),
    .POISON_IDLE(1)
) u_fu_c0_int_shift__w16__s16__u4__VLUT29_2 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1000088_r0_live),
    .sel(2'd1),
    .a(fu_c0_int_shift__w16__s16__u4__VLUT29_2_p0_arm0),
    .shamt(direct_out_b1000088_c0_s381_use_e0_exclude_c0_s381),
    .y(fu_c0_int_shift__w16__s16__u4__VLUT29_2_y)
);

// FU c0.int_shift__w16__s16__u4__VLUT29[3]
wire [15:0] fu_c0_int_shift__w16__s16__u4__VLUT29_3_y;
siderix_kernel__siderix_alu_shift #(
    .WIDTH(16),
    .SHIFT_W(4),
    .OUT_WIDTH(16),
    .OUTPUT_LATENCY(0),
    .FUNCTIONS(2),
    .POISON_IDLE(1)
) u_fu_c0_int_shift__w16__s16__u4__VLUT29_3 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1000088_r0_live),
    .sel(2'd1),
    .a(fu_c0_int_shift__w16__s16__u4__VLUT29_3_p0_arm0),
    .shamt(direct_out_b1000088_c0_s382_use_e0_exclude_c0_s382),
    .y(fu_c0_int_shift__w16__s16__u4__VLUT29_3_y)
);

// bank_2 (32 words × 16 bits)
wire [4:0] bank_2_p0_addr = 5'd0;
wire signed [15:0] bank_2_p0_wdata = 16'd0;
wire bank_2_p1_en;
wire signed [15:0] bank_2_p1_rdata;
wire signed [15:0] bank_2_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(16), .ADDR_W(5), .DEPTH(32), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(16), .CLEAR_ON_RESET(0), .READ_ONLY(1), .INIT_ENABLE(1), .INIT_WORDS({16'h0, 16'h0, 16'h0, 16'h0, 16'h0, 16'h0, 16'h0, 16'h0, 16'h0, 16'h0, 16'hc0, 16'h120, 16'h120, 16'h8240, 16'hc240, 16'ha480, 16'h9480, 16'h8900, 16'h81f8, 16'h8008, 16'h8010, 16'h8020, 16'h8040, 16'h8080, 16'h8100, 16'h8200, 16'h8400, 16'h8800, 16'h9000, 16'ha000, 16'hc000, 16'h8000})) bank_2 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(1'd0),
    .w_addr(bank_2_p0_addr[4:0]),
    .w_data(bank_2_p0_wdata[15:0]),
    .w_be(1'd1),
    .r_en(bank_2_p1_en),
    .r_addr(captured_output_b87_child0_out1_e1_w5[4:0]),
    .r_data(bank_2_p1_rdata), .r_data_native(bank_2_p1_rdata_native)
);

// bank_6 (32 words × 16 bits)
wire [4:0] bank_6_p0_addr = 5'd0;
wire signed [15:0] bank_6_p0_wdata = 16'd0;
wire bank_6_p1_en;
wire signed [15:0] bank_6_p1_rdata;
wire signed [15:0] bank_6_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(16), .ADDR_W(5), .DEPTH(32), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(16), .CLEAR_ON_RESET(0), .READ_ONLY(1), .INIT_ENABLE(1), .INIT_WORDS({16'h0, 16'h0, 16'h0, 16'h0, 16'h0, 16'h0, 16'h0, 16'h0, 16'h0, 16'h0, 16'h0, 16'hc0, 16'hc0, 16'h180, 16'h180, 16'h4300, 16'h6300, 16'h7600, 16'h7e00, 16'h7ff0, 16'h7fe0, 16'h7fc0, 16'h7f80, 16'h7f00, 16'h7e00, 16'h7c00, 16'h7800, 16'h7000, 16'h6000, 16'h4000, 16'h0, 16'h0})) bank_6 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(1'd0),
    .w_addr(bank_6_p0_addr[4:0]),
    .w_data(bank_6_p0_wdata[15:0]),
    .w_be(1'd1),
    .r_en(bank_6_p1_en),
    .r_addr(captured_output_b87_child0_out1_e1_w5[4:0]),
    .r_data(bank_6_p1_rdata), .r_data_native(bank_6_p1_rdata_native)
);

// bank_9 (1024 words × 32 bits)
wire bank_9_p0_en;
wire [9:0] bank_9_p0_addr;
wire signed [31:0] bank_9_p0_wdata;
wire bank_9_p1_en;
wire signed [31:0] bank_9_p1_rdata;
wire signed [31:0] bank_9_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(10), .DEPTH(1024), .RAM_STYLE("block"), .READ_LATENCY(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_9 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_9_p0_en),
    .w_addr(bank_9_p0_addr[9:0]),
    .w_data(bank_9_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_9_p1_en),
    .r_addr(direct_out_b1000088_c0_s470_use_e0_exclude_c0_s470[9:0]),
    .r_data(bank_9_p1_rdata), .r_data_native(bank_9_p1_rdata_native)
);

// bank_13 (1024 words × 32 bits)
wire bank_13_p0_en;
wire [9:0] bank_13_p0_addr;
wire signed [31:0] bank_13_p0_wdata;
wire bank_13_p1_en;
wire signed [31:0] bank_13_p1_rdata;
wire signed [31:0] bank_13_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(10), .DEPTH(1024), .RAM_STYLE("block"), .READ_LATENCY(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_13 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_13_p0_en),
    .w_addr(bank_13_p0_addr[9:0]),
    .w_data(bank_13_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_13_p1_en),
    .r_addr(direct_out_b1000088_c0_s471_use_e0_exclude_c0_s471[9:0]),
    .r_data(bank_13_p1_rdata), .r_data_native(bank_13_p1_rdata_native)
);

// bank_17 (1024 words × 32 bits)
wire bank_17_p0_en;
wire [9:0] bank_17_p0_addr;
wire signed [31:0] bank_17_p0_wdata;
wire bank_17_p1_en;
wire signed [31:0] bank_17_p1_rdata;
wire signed [31:0] bank_17_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(10), .DEPTH(1024), .RAM_STYLE("block"), .READ_LATENCY(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_17 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_17_p0_en),
    .w_addr(bank_17_p0_addr[9:0]),
    .w_data(bank_17_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_17_p1_en),
    .r_addr(direct_out_b1000088_c0_s470_use_e0_exclude_c0_s470[9:0]),
    .r_data(bank_17_p1_rdata), .r_data_native(bank_17_p1_rdata_native)
);

// bank_21 (1024 words × 32 bits)
wire bank_21_p0_en;
wire [9:0] bank_21_p0_addr;
wire signed [31:0] bank_21_p0_wdata;
wire bank_21_p1_en;
wire signed [31:0] bank_21_p1_rdata;
wire signed [31:0] bank_21_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(10), .DEPTH(1024), .RAM_STYLE("block"), .READ_LATENCY(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_21 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_21_p0_en),
    .w_addr(bank_21_p0_addr[9:0]),
    .w_data(bank_21_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_21_p1_en),
    .r_addr(direct_out_b1000088_c0_s471_use_e0_exclude_c0_s471[9:0]),
    .r_data(bank_21_p1_rdata), .r_data_native(bank_21_p1_rdata_native)
);

// bank_25 (1024 words × 32 bits)
wire bank_25_p0_en;
wire [9:0] bank_25_p0_addr;
wire signed [31:0] bank_25_p0_wdata;
wire bank_25_p1_en;
wire signed [31:0] bank_25_p1_rdata;
wire signed [31:0] bank_25_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(10), .DEPTH(1024), .RAM_STYLE("block"), .READ_LATENCY(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_25 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_25_p0_en),
    .w_addr(bank_25_p0_addr[9:0]),
    .w_data(bank_25_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_25_p1_en),
    .r_addr(direct_out_b1000088_c0_s470_use_e0_exclude_c0_s470[9:0]),
    .r_data(bank_25_p1_rdata), .r_data_native(bank_25_p1_rdata_native)
);

// bank_29 (1024 words × 32 bits)
wire bank_29_p0_en;
wire [9:0] bank_29_p0_addr;
wire signed [31:0] bank_29_p0_wdata;
wire bank_29_p1_en;
wire signed [31:0] bank_29_p1_rdata;
wire signed [31:0] bank_29_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(10), .DEPTH(1024), .RAM_STYLE("block"), .READ_LATENCY(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_29 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_29_p0_en),
    .w_addr(bank_29_p0_addr[9:0]),
    .w_data(bank_29_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_29_p1_en),
    .r_addr(direct_out_b1000088_c0_s471_use_e0_exclude_c0_s471[9:0]),
    .r_data(bank_29_p1_rdata), .r_data_native(bank_29_p1_rdata_native)
);

// bank_33 (1024 words × 32 bits)
wire bank_33_p0_en;
wire [9:0] bank_33_p0_addr;
wire signed [31:0] bank_33_p0_wdata;
wire bank_33_p1_en;
wire signed [31:0] bank_33_p1_rdata;
wire signed [31:0] bank_33_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(10), .DEPTH(1024), .RAM_STYLE("block"), .READ_LATENCY(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_33 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_33_p0_en),
    .w_addr(bank_33_p0_addr[9:0]),
    .w_data(bank_33_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_33_p1_en),
    .r_addr(direct_out_b1000088_c0_s470_use_e0_exclude_c0_s470[9:0]),
    .r_data(bank_33_p1_rdata), .r_data_native(bank_33_p1_rdata_native)
);

// bank_37 (1024 words × 32 bits)
wire bank_37_p0_en;
wire [9:0] bank_37_p0_addr;
wire signed [31:0] bank_37_p0_wdata;
wire bank_37_p1_en;
wire signed [31:0] bank_37_p1_rdata;
wire signed [31:0] bank_37_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(10), .DEPTH(1024), .RAM_STYLE("block"), .READ_LATENCY(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_37 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_37_p0_en),
    .w_addr(bank_37_p0_addr[9:0]),
    .w_data(bank_37_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_37_p1_en),
    .r_addr(direct_out_b1000088_c0_s471_use_e0_exclude_c0_s471[9:0]),
    .r_data(bank_37_p1_rdata), .r_data_native(bank_37_p1_rdata_native)
);

// bank_41 (1024 words × 32 bits)
wire bank_41_p0_en;
wire [9:0] bank_41_p0_addr;
wire signed [31:0] bank_41_p0_wdata;
wire bank_41_p1_en;
wire signed [31:0] bank_41_p1_rdata;
wire signed [31:0] bank_41_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(10), .DEPTH(1024), .RAM_STYLE("block"), .READ_LATENCY(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_41 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_41_p0_en),
    .w_addr(bank_41_p0_addr[9:0]),
    .w_data(bank_41_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_41_p1_en),
    .r_addr(direct_out_b1000088_c0_s470_use_e0_exclude_c0_s470[9:0]),
    .r_data(bank_41_p1_rdata), .r_data_native(bank_41_p1_rdata_native)
);

// bank_45 (1024 words × 32 bits)
wire bank_45_p0_en;
wire [9:0] bank_45_p0_addr;
wire signed [31:0] bank_45_p0_wdata;
wire bank_45_p1_en;
wire signed [31:0] bank_45_p1_rdata;
wire signed [31:0] bank_45_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(10), .DEPTH(1024), .RAM_STYLE("block"), .READ_LATENCY(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_45 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_45_p0_en),
    .w_addr(bank_45_p0_addr[9:0]),
    .w_data(bank_45_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_45_p1_en),
    .r_addr(direct_out_b1000088_c0_s471_use_e0_exclude_c0_s471[9:0]),
    .r_data(bank_45_p1_rdata), .r_data_native(bank_45_p1_rdata_native)
);

// bank_49 (1024 words × 32 bits)
wire bank_49_p0_en;
wire [9:0] bank_49_p0_addr;
wire signed [31:0] bank_49_p0_wdata;
wire bank_49_p1_en;
wire signed [31:0] bank_49_p1_rdata;
wire signed [31:0] bank_49_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(10), .DEPTH(1024), .RAM_STYLE("block"), .READ_LATENCY(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_49 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_49_p0_en),
    .w_addr(bank_49_p0_addr[9:0]),
    .w_data(bank_49_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_49_p1_en),
    .r_addr(direct_out_b1000088_c0_s470_use_e0_exclude_c0_s470[9:0]),
    .r_data(bank_49_p1_rdata), .r_data_native(bank_49_p1_rdata_native)
);

// bank_53 (1024 words × 32 bits)
wire bank_53_p0_en;
wire [9:0] bank_53_p0_addr;
wire signed [31:0] bank_53_p0_wdata;
wire bank_53_p1_en;
wire signed [31:0] bank_53_p1_rdata;
wire signed [31:0] bank_53_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(10), .DEPTH(1024), .RAM_STYLE("block"), .READ_LATENCY(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_53 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_53_p0_en),
    .w_addr(bank_53_p0_addr[9:0]),
    .w_data(bank_53_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_53_p1_en),
    .r_addr(direct_out_b1000088_c0_s471_use_e0_exclude_c0_s471[9:0]),
    .r_data(bank_53_p1_rdata), .r_data_native(bank_53_p1_rdata_native)
);

// bank_57 (1024 words × 32 bits)
wire bank_57_p0_en;
wire [9:0] bank_57_p0_addr;
wire signed [31:0] bank_57_p0_wdata;
wire bank_57_p1_en;
wire signed [31:0] bank_57_p1_rdata;
wire signed [31:0] bank_57_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(10), .DEPTH(1024), .RAM_STYLE("block"), .READ_LATENCY(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_57 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_57_p0_en),
    .w_addr(bank_57_p0_addr[9:0]),
    .w_data(bank_57_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_57_p1_en),
    .r_addr(direct_out_b1000088_c0_s470_use_e0_exclude_c0_s470[9:0]),
    .r_data(bank_57_p1_rdata), .r_data_native(bank_57_p1_rdata_native)
);

// bank_61 (1024 words × 32 bits)
wire bank_61_p0_en;
wire [9:0] bank_61_p0_addr;
wire signed [31:0] bank_61_p0_wdata;
wire bank_61_p1_en;
wire signed [31:0] bank_61_p1_rdata;
wire signed [31:0] bank_61_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(10), .DEPTH(1024), .RAM_STYLE("block"), .READ_LATENCY(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_61 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_61_p0_en),
    .w_addr(bank_61_p0_addr[9:0]),
    .w_data(bank_61_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_61_p1_en),
    .r_addr(direct_out_b1000088_c0_s471_use_e0_exclude_c0_s471[9:0]),
    .r_data(bank_61_p1_rdata), .r_data_native(bank_61_p1_rdata_native)
);

// bank_65 (1024 words × 32 bits)
wire bank_65_p0_en;
wire [9:0] bank_65_p0_addr;
wire signed [31:0] bank_65_p0_wdata;
wire bank_65_p1_en;
wire signed [31:0] bank_65_p1_rdata;
wire signed [31:0] bank_65_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(10), .DEPTH(1024), .RAM_STYLE("block"), .READ_LATENCY(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_65 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_65_p0_en),
    .w_addr(bank_65_p0_addr[9:0]),
    .w_data(bank_65_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_65_p1_en),
    .r_addr(direct_out_b1000088_c0_s470_use_e0_exclude_c0_s470[9:0]),
    .r_data(bank_65_p1_rdata), .r_data_native(bank_65_p1_rdata_native)
);

// bank_69 (1024 words × 32 bits)
wire bank_69_p0_en;
wire [9:0] bank_69_p0_addr;
wire signed [31:0] bank_69_p0_wdata;
wire bank_69_p1_en;
wire signed [31:0] bank_69_p1_rdata;
wire signed [31:0] bank_69_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(10), .DEPTH(1024), .RAM_STYLE("block"), .READ_LATENCY(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_69 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_69_p0_en),
    .w_addr(bank_69_p0_addr[9:0]),
    .w_data(bank_69_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_69_p1_en),
    .r_addr(direct_out_b1000088_c0_s471_use_e0_exclude_c0_s471[9:0]),
    .r_data(bank_69_p1_rdata), .r_data_native(bank_69_p1_rdata_native)
);

// bank_72 (8192 words × 32 bits)
wire bank_72_p0_en;
wire bank_72_p0_we;
wire [12:0] bank_72_p0_addr;
wire signed [31:0] bank_72_p0_wdata;
wire signed [31:0] bank_72_p0_rdata;
wire signed [31:0] bank_72_p1_wdata = 32'd0;
wire signed [31:0] bank_72_p1_rdata;
siderix_kernel__siderix_bram_tdp #(.WORD_W(32), .ADDR_W(13), .DEPTH(8192), .READ_LATENCY(1), .USE_XPM(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0), .WRITE_MODE_A("read_first"), .WRITE_MODE_B("read_first")) bank_72 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .p0_en(bank_72_p0_en),
    .p0_we(bank_72_p0_we),
    .p0_addr(bank_72_p0_addr[12:0]),
    .p0_be(1'd1),
    .p0_wdata(bank_72_p0_wdata[31:0]),
    .p0_rdata(bank_72_p0_rdata),
    .p1_en(bank72_reset_p0_en),
    .p1_we(bank72_reset_p0_en),
    .p1_addr(bank72_reset_p1_addr[12:0]),
    .p1_be(1'd1),
    .p1_wdata(bank_72_p1_wdata[31:0]),
    .p1_rdata(bank_72_p1_rdata)
);

// bank_76 (8192 words × 32 bits)
wire bank_76_p0_en;
wire bank_76_p0_we;
wire [12:0] bank_76_p0_addr;
wire signed [31:0] bank_76_p0_wdata;
wire signed [31:0] bank_76_p0_rdata;
wire signed [31:0] bank_76_p1_wdata = 32'd0;
wire signed [31:0] bank_76_p1_rdata;
siderix_kernel__siderix_bram_tdp #(.WORD_W(32), .ADDR_W(13), .DEPTH(8192), .READ_LATENCY(1), .USE_XPM(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0), .WRITE_MODE_A("read_first"), .WRITE_MODE_B("read_first")) bank_76 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .p0_en(bank_76_p0_en),
    .p0_we(bank_76_p0_we),
    .p0_addr(bank_76_p0_addr[12:0]),
    .p0_be(1'd1),
    .p0_wdata(bank_76_p0_wdata[31:0]),
    .p0_rdata(bank_76_p0_rdata),
    .p1_en(bank76_reset_p0_en),
    .p1_we(bank76_reset_p0_en),
    .p1_addr(bank76_reset_p1_addr[12:0]),
    .p1_be(1'd1),
    .p1_wdata(bank_76_p1_wdata[31:0]),
    .p1_rdata(bank_76_p1_rdata)
);

// bank_80 (8192 words × 32 bits)
wire bank_80_p0_en;
wire bank_80_p0_we;
wire [12:0] bank_80_p0_addr;
wire signed [31:0] bank_80_p0_wdata;
wire signed [31:0] bank_80_p0_rdata;
wire signed [31:0] bank_80_p1_wdata = 32'd0;
wire signed [31:0] bank_80_p1_rdata;
siderix_kernel__siderix_bram_tdp #(.WORD_W(32), .ADDR_W(13), .DEPTH(8192), .READ_LATENCY(1), .USE_XPM(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0), .WRITE_MODE_A("read_first"), .WRITE_MODE_B("read_first")) bank_80 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .p0_en(bank_80_p0_en),
    .p0_we(bank_80_p0_we),
    .p0_addr(bank_80_p0_addr[12:0]),
    .p0_be(1'd1),
    .p0_wdata(bank_80_p0_wdata[31:0]),
    .p0_rdata(bank_80_p0_rdata),
    .p1_en(bank80_reset_p0_en),
    .p1_we(bank80_reset_p0_en),
    .p1_addr(bank80_reset_p1_addr[12:0]),
    .p1_be(1'd1),
    .p1_wdata(bank_80_p1_wdata[31:0]),
    .p1_rdata(bank_80_p1_rdata)
);

// bank_87 (512 words × 16 bits)
wire bank_87_p0_en;
wire [8:0] bank_87_p0_addr;
wire signed [15:0] bank_87_p0_wdata = 16'd0;
wire signed [15:0] bank_87_p0_rdata;
wire bank_87_p1_en;
wire [8:0] bank_87_p1_addr;
wire signed [15:0] bank_87_p1_wdata = 16'd0;
wire signed [15:0] bank_87_p1_rdata;
siderix_kernel__siderix_regfile #(.WORD_W(16), .ADDR_W(9), .DEPTH(512), .PORTS(2), .READ_LATENCY(0), .WRITE_GRANULE_W(16), .READ_FULL({1'd1, 1'd1}), .READ_CONNECTIONS(0), .READ_OFFSETS({32'd0, 32'd0, 32'd0}), .READ_ROWS(1'b0), .WRITE_FULL({1'd0, 1'd0}), .WRITE_CONNECTIONS(0), .WRITE_OFFSETS({32'd0, 32'd0, 32'd0}), .WRITE_ROWS(1'b0), .READ_ONLY(1), .INIT_ENABLE(1), .INIT_WORDS({16'hfffd, 16'hffdc, 16'hffdc, 16'hffdc, 16'hffdb, 16'hffdb, 16'hffdb, 16'hffba, 16'hffba, 16'hffba, 16'hffb9, 16'hffb9, 16'hffb9, 16'hffb8, 16'hff98, 16'hf797, 16'hf797, 16'hf797, 16'hf796, 16'hf796, 16'hf776, 16'hf775, 16'hf775, 16'hf775, 16'hf774, 16'hf774, 16'hf754, 16'hf753, 16'hf753, 16'hf753, 16'hf752, 16'hef52, 16'hef32, 16'hef31, 16'hef31, 16'hef31, 16'hef30, 16'hef30, 16'hef10, 16'hef0f, 16'hef0f, 16'hef0f, 16'hef0e, 16'hef0e, 16'heeee, 16'heeed, 16'heeed, 16'he6ed, 16'he6ee, 16'hdeee, 16'hdeee, 16'hd6ee, 16'hd6ef, 16'hceef, 16'hceef, 16'hcecf, 16'hc6d0, 16'hc6d0, 16'hbed0, 16'hbed1, 16'hb6d1, 16'hb6d1, 16'hb6d1, 16'haed2, 16'haed2, 16'ha6d2, 16'ha6d2, 16'h9ed3, 16'h9ed3, 16'h9eb3, 16'h96b4, 16'h96b4, 16'h8eb4, 16'h8eb4, 16'h86b5, 16'h86b5, 16'h86b5, 16'h7eb5, 16'h7eb6, 16'h76b6, 16'h76b6, 16'h6eb6, 16'h6eb7, 16'h6e97, 16'h6697, 16'h6698, 16'h5e98, 16'h5e98, 16'h5698, 16'h5699, 16'h4e99, 16'h4e99, 16'h4e99, 16'h469a, 16'h469a, 16'h3e9a, 16'h3e9a, 16'h367b, 16'h367b, 16'h367b, 16'h2e7c, 16'h2e7c, 16'h267c, 16'h267c, 16'h265c, 16'h265c, 16'h265b, 16'h263b, 16'h263b, 16'h263b, 16'h261b, 16'h261b, 16'h261b, 16'h25fa, 16'h25fa, 16'h25fa, 16'h25da, 16'h25da, 16'h25da, 16'h25ba, 16'h1db9, 16'h1db9, 16'h1d99, 16'h1d99, 16'h1d99, 16'h1d79, 16'h1d78, 16'h1d58, 16'h1d58, 16'h1d58, 16'h1d38, 16'h1d38, 16'h1d38, 16'h1d17, 16'h1d17, 16'h1d17, 16'h1cf7, 16'h1cf7, 16'h1cf7, 16'h1cd7, 16'h1cd6, 16'h14d6, 16'h14b6, 16'h14b6, 16'h14b6, 16'h1496, 16'h1496, 16'h1495, 16'h1475, 16'h1475, 16'h1475, 16'h1455, 16'h1455, 16'h1454, 16'h1434, 16'h1434, 16'h1414, 16'h1414, 16'h1414, 16'h13f4, 16'h13f3, 16'h13f3, 16'hbd3, 16'hbd3, 16'hbd3, 16'hbb3, 16'hbb3, 16'hbb2, 16'hb92, 16'hb92, 16'hb72, 16'hb71, 16'hb71, 16'hb51, 16'hb51, 16'hb30, 16'hb30, 16'hb30, 16'hb10, 16'hb10, 16'hb0f, 16'haef, 16'haef, 16'hacf, 16'hace, 16'hace, 16'haae, 16'haae, 16'ha8d, 16'ha8d, 16'ha8d, 16'ha6d, 16'ha6d, 16'ha4c, 16'ha4c, 16'ha4c, 16'ha2c, 16'ha2b, 16'ha0b, 16'ha0b, 16'ha0b, 16'h9ea, 16'h9ea, 16'h9ea, 16'h9ca, 16'h9ca, 16'h9a9, 16'h9a9, 16'h9a9, 16'h989, 16'h988, 16'h968, 16'h968, 16'h968, 16'h947, 16'h947, 16'h927, 16'h927, 16'h927, 16'h926, 16'h926, 16'h906, 16'h906, 16'h906, 16'h106, 16'h106, 16'he6, 16'he5, 16'he5, 16'he5, 16'he5, 16'hc5, 16'hc5, 16'hc5, 16'hc4, 16'hc4, 16'ha4, 16'ha4, 16'ha4, 16'ha4, 16'ha4, 16'ha3, 16'h83, 16'h83, 16'h83, 16'h83, 16'h83, 16'h63, 16'h62, 16'h62, 16'h62, 16'h62, 16'h42, 16'h42, 16'h42, 16'h41, 16'hfa6a, 16'hfa8a, 16'hfaaa, 16'hfaa9, 16'hfac9, 16'hfae9, 16'hfae9, 16'hfb09, 16'hfb28, 16'hfb28, 16'hfb48, 16'hfb68, 16'hfb88, 16'hfb87, 16'hfba7, 16'hfbc7, 16'hfbc7, 16'hfbe6, 16'hfc06, 16'hfc06, 16'hfc26, 16'hfc46, 16'hfc65, 16'hfc65, 16'hfc85, 16'hfca5, 16'hfca5, 16'hfcc4, 16'hfce4, 16'hfd04, 16'hfd04, 16'hfd24, 16'hf524, 16'hf544, 16'hf544, 16'hf544, 16'hed64, 16'hed64, 16'hed64, 16'hed84, 16'he585, 16'he585, 16'he5a5, 16'he5a5, 16'hddc5, 16'hddc5, 16'hddc5, 16'hdde5, 16'hd5e5, 16'hd5e6, 16'hd606, 16'hd606, 16'hce06, 16'hce26, 16'hce26, 16'hce46, 16'hc646, 16'hc646, 16'hc667, 16'hc667, 16'hbe67, 16'hbe87, 16'hbe87, 16'hbea7, 16'hb6a7, 16'hb6a7, 16'hb6c7, 16'hb6c8, 16'haec8, 16'haee8, 16'haee8, 16'haee8, 16'ha6e8, 16'ha6e8, 16'ha6e9, 16'h9ee9, 16'h9ec9, 16'h96c9, 16'h96ca, 16'h96ca, 16'h8eaa, 16'h8eab, 16'h86ab, 16'h86ab, 16'h868b, 16'h7e8c, 16'h7e8c, 16'h768c, 16'h766c, 16'h766d, 16'h6e6d, 16'h6e6d, 16'h664d, 16'h664e, 16'h664e, 16'h5e4e, 16'h5e2e, 16'h5e2f, 16'h562f, 16'h562f, 16'h4e0f, 16'h4e10, 16'h4e10, 16'h4610, 16'h45f0, 16'h3df1, 16'h3df1, 16'h3df1, 16'h35d1, 16'h35d2, 16'h2dd2, 16'h2dd2, 16'h2db2, 16'h25b3, 16'h25b3, 16'h1db3, 16'h1d93, 16'h1d94, 16'h1d94, 16'h1d74, 16'h1574, 16'h1554, 16'h1554, 16'h1534, 16'h1534, 16'h1534, 16'h1513, 16'h1513, 16'h14f3, 16'h14f3, 16'h14d3, 16'h14d3, 16'h14b3, 16'h14b3, 16'h1493, 16'h1493, 16'h1473, 16'h1473, 16'h1453, 16'h1453, 16'h1433, 16'h1433, 16'h1433, 16'h1413, 16'h1413, 16'h13f3, 16'h13f3, 16'h13d3, 16'h13d3, 16'h13b3, 16'hbb3, 16'hb93, 16'hb92, 16'hb72, 16'hb72, 16'hb52, 16'hb52, 16'hb52, 16'hb32, 16'hb32, 16'hb12, 16'hb12, 16'haf2, 16'haf2, 16'had2, 16'had2, 16'had1, 16'hab1, 16'hab1, 16'hab1, 16'ha91, 16'ha90, 16'ha90, 16'ha70, 16'ha70, 16'ha70, 16'ha4f, 16'ha4f, 16'ha2f, 16'ha2f, 16'ha2f, 16'ha0e, 16'ha0e, 16'ha0e, 16'h9ee, 16'h9ee, 16'h9ed, 16'h9cd, 16'h9cd, 16'h9cd, 16'h9ad, 16'h9ac, 16'h9ac, 16'h98c, 16'h98c, 16'h98b, 16'h96b, 16'h96b, 16'h94b, 16'h94b, 16'h94a, 16'h92a, 16'h92a, 16'h92a, 16'h90a, 16'h909, 16'h909, 16'h8e9, 16'h8e9, 16'h8e9, 16'h8e8, 16'h8c8, 16'h8c8, 16'h8c8, 16'h8c8, 16'h8c8, 16'h8c7, 16'h8c7, 16'h8c7, 16'h8c7, 16'h8a7, 16'h8a7, 16'h8a7, 16'h8a6, 16'h8a6, 16'h8a6, 16'h8a6, 16'h8a6, 16'h8a6, 16'h8a5, 16'h885, 16'h885, 16'h885, 16'h885, 16'h885, 16'h885, 16'h884, 16'h884, 16'h884, 16'h84, 16'h64, 16'h64, 16'h63, 16'h63, 16'h63, 16'h63, 16'h63, 16'h63, 16'h63, 16'h42, 16'h42, 16'h42, 16'h42, 16'h42, 16'h42, 16'h41})) bank_87 (
    .clk(clk),
    .reset(1'b0),
    .en({bank_87_p1_en, bank_87_p0_en}),
    .we({1'd0, 1'd0}),
    .addr({bank_87_p1_addr[8:0], bank_87_p0_addr[8:0]}),
    .read_index({9'd0, 9'd0}),
    .be({1'd1, 1'd1}),
    .wdata({bank_87_p1_wdata[15:0], bank_87_p0_wdata[15:0]}),
    .rdata({bank_87_p1_rdata, bank_87_p0_rdata})
);

// bank_88 (16384 words × 32 bits)
wire bank_88_p0_en;
wire bank_88_p0_we;
wire [13:0] bank_88_p0_addr;
wire signed [31:0] bank_88_p0_wdata;
wire signed [31:0] bank_88_p0_rdata;
wire signed [31:0] bank_88_p1_wdata = 32'd0;
wire signed [31:0] bank_88_p1_rdata;
siderix_kernel__siderix_bram_tdp #(.WORD_W(32), .ADDR_W(14), .DEPTH(16384), .READ_LATENCY(1), .USE_XPM(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0), .WRITE_MODE_A("read_first"), .WRITE_MODE_B("read_first")) bank_88 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .p0_en(bank_88_p0_en),
    .p0_we(bank_88_p0_we),
    .p0_addr(bank_88_p0_addr[13:0]),
    .p0_be(1'd1),
    .p0_wdata(bank_88_p0_wdata[31:0]),
    .p0_rdata(bank_88_p0_rdata),
    .p1_en(bank88_reset_p0_en),
    .p1_we(bank88_reset_p0_en),
    .p1_addr(bank88_reset_p1_addr[13:0]),
    .p1_be(1'd1),
    .p1_wdata(bank_88_p1_wdata[31:0]),
    .p1_rdata(bank_88_p1_rdata)
);

// bank_95 (2048 words × 8 bits)
wire bank_95_p0_en;
wire signed [7:0] bank_95_p0_wdata = 8'd0;
wire signed [7:0] bank_95_p0_rdata;
siderix_kernel__siderix_regfile #(.WORD_W(8), .ADDR_W(11), .DEPTH(2048), .PORTS(1), .READ_LATENCY(0), .WRITE_GRANULE_W(8), .READ_FULL({1'd1}), .READ_CONNECTIONS(0), .READ_OFFSETS({32'd0, 32'd0}), .READ_ROWS(1'b0), .WRITE_FULL({1'd0}), .WRITE_CONNECTIONS(0), .WRITE_OFFSETS({32'd0, 32'd0}), .WRITE_ROWS(1'b0), .READ_ONLY(1), .INIT_ENABLE(1), .INIT_WORDS({8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h24, 8'hb4, 8'h48, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h30, 8'h8, 8'h8, 8'h8, 8'h8, 8'h4, 8'h8, 8'h8, 8'h8, 8'h30, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h18, 8'h20, 8'h20, 8'h20, 8'h20, 8'h40, 8'h20, 8'h20, 8'h20, 8'h18, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'hfc, 8'h80, 8'h40, 8'h20, 8'h10, 8'h8, 8'hfc, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h38, 8'h44, 8'h4, 8'h74, 8'h8c, 8'h84, 8'h84, 8'h84, 8'h84, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h84, 8'h84, 8'h48, 8'h30, 8'h30, 8'h48, 8'h84, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h44, 8'h54, 8'haa, 8'h92, 8'h92, 8'h82, 8'h82, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h10, 8'h28, 8'h28, 8'h44, 8'h44, 8'h82, 8'h82, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h74, 8'h8c, 8'h84, 8'h84, 8'h84, 8'h84, 8'h84, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h18, 8'h24, 8'h20, 8'h20, 8'h20, 8'h20, 8'h7c, 8'h20, 8'h20, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h78, 8'h84, 8'h4, 8'h4, 8'h78, 8'h80, 8'h7c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h80, 8'h80, 8'h80, 8'h80, 8'h80, 8'hc4, 8'hb8, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h4, 8'h4, 8'h4, 8'h7c, 8'h84, 8'h84, 8'h84, 8'h84, 8'h7c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h80, 8'h80, 8'h80, 8'hf8, 8'h84, 8'h84, 8'h84, 8'h84, 8'hf8, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h7c, 8'h82, 8'h82, 8'h82, 8'h82, 8'h82, 8'h7c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h84, 8'h84, 8'h84, 8'h84, 8'h84, 8'h84, 8'hf8, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'haa, 8'haa, 8'haa, 8'haa, 8'haa, 8'haa, 8'hd8, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h7c, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h30, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h88, 8'h90, 8'ha0, 8'hc0, 8'ha0, 8'h90, 8'h88, 8'h80, 8'h80, 8'h80, 8'h0, 8'h0, 8'h0, 8'h0, 8'h30, 8'h48, 8'h8, 8'h8, 8'h8, 8'h8, 8'h8, 8'h8, 8'h18, 8'h0, 8'h8, 8'h8, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h7c, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h30, 8'h0, 8'h10, 8'h10, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h84, 8'h84, 8'h84, 8'h84, 8'h84, 8'h84, 8'hf8, 8'h80, 8'h80, 8'h80, 8'h0, 8'h0, 8'h0, 8'h0, 8'h78, 8'h4, 8'h4, 8'h7c, 8'h84, 8'h84, 8'h84, 8'h84, 8'h7c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h20, 8'h20, 8'h20, 8'h20, 8'h20, 8'h20, 8'h78, 8'h20, 8'h22, 8'h1c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h7c, 8'h82, 8'h80, 8'h80, 8'hfe, 8'h82, 8'h7c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h7c, 8'h84, 8'h84, 8'h84, 8'h84, 8'h84, 8'h7c, 8'h4, 8'h4, 8'h4, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h7c, 8'h82, 8'h80, 8'h80, 8'h80, 8'h82, 8'h7c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'hf8, 8'h84, 8'h84, 8'h84, 8'h84, 8'h84, 8'hf8, 8'h80, 8'h80, 8'h80, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h74, 8'h8c, 8'h84, 8'h84, 8'h7c, 8'h4, 8'h78, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h10, 8'h20, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'hfe, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h44, 8'h28, 8'h10, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h3c, 8'h4, 8'h4, 8'h4, 8'h4, 8'h4, 8'h4, 8'h4, 8'h4, 8'h3c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h4, 8'h4, 8'h8, 8'h8, 8'h10, 8'h10, 8'h20, 8'h20, 8'h40, 8'h40, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h3c, 8'h20, 8'h20, 8'h20, 8'h20, 8'h20, 8'h20, 8'h20, 8'h20, 8'h3c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'hfe, 8'h80, 8'h80, 8'h40, 8'h20, 8'h10, 8'h8, 8'h4, 8'h2, 8'hfe, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h28, 8'h44, 8'h82, 8'h82, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h82, 8'h82, 8'h44, 8'h28, 8'h10, 8'h10, 8'h28, 8'h44, 8'h82, 8'h82, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h82, 8'hc6, 8'haa, 8'h92, 8'h92, 8'h82, 8'h82, 8'h82, 8'h82, 8'h82, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h10, 8'h28, 8'h44, 8'h44, 8'h82, 8'h82, 8'h82, 8'h82, 8'h82, 8'h82, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h7c, 8'h82, 8'h82, 8'h82, 8'h82, 8'h82, 8'h82, 8'h82, 8'h82, 8'h82, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'hfe, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h7c, 8'h82, 8'h2, 8'h2, 8'h2, 8'h7c, 8'h80, 8'h80, 8'h82, 8'h7c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h82, 8'h82, 8'h84, 8'h84, 8'h88, 8'hfc, 8'h82, 8'h82, 8'h82, 8'hfc, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h3a, 8'h44, 8'h8a, 8'h92, 8'h82, 8'h82, 8'h82, 8'h82, 8'h82, 8'h7c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h80, 8'h80, 8'h80, 8'h80, 8'h80, 8'hfc, 8'h82, 8'h82, 8'h82, 8'hfc, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h7c, 8'h82, 8'h82, 8'h82, 8'h82, 8'h82, 8'h82, 8'h82, 8'h82, 8'h7c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h82, 8'h86, 8'h8a, 8'h8a, 8'h92, 8'h92, 8'ha2, 8'ha2, 8'hc2, 8'h82, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h82, 8'h82, 8'h82, 8'h82, 8'h82, 8'h92, 8'haa, 8'haa, 8'hc6, 8'h82, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'hfe, 8'h80, 8'h80, 8'h80, 8'h80, 8'h80, 8'h80, 8'h80, 8'h80, 8'h80, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h82, 8'h84, 8'h88, 8'h90, 8'ha0, 8'hc0, 8'ha0, 8'h90, 8'h88, 8'h84, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h78, 8'h84, 8'h84, 8'h4, 8'h4, 8'h4, 8'h4, 8'h4, 8'h4, 8'h3e, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h7c, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h7c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h82, 8'h82, 8'h82, 8'h82, 8'h82, 8'hfe, 8'h82, 8'h82, 8'h82, 8'h82, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h3e, 8'h42, 8'h82, 8'h82, 8'h82, 8'h8e, 8'h80, 8'h80, 8'h42, 8'h3c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h80, 8'h80, 8'h80, 8'h80, 8'h80, 8'hf8, 8'h80, 8'h80, 8'h80, 8'hfe, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'hfe, 8'h80, 8'h80, 8'h80, 8'h80, 8'hf8, 8'h80, 8'h80, 8'h80, 8'hfe, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'hf8, 8'h84, 8'h82, 8'h82, 8'h82, 8'h82, 8'h82, 8'h82, 8'h84, 8'hf8, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h3c, 8'h42, 8'h80, 8'h80, 8'h80, 8'h80, 8'h80, 8'h80, 8'h42, 8'h3c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'hfc, 8'h82, 8'h82, 8'h82, 8'h82, 8'hfc, 8'h82, 8'h82, 8'h82, 8'hfc, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h82, 8'h82, 8'h82, 8'h82, 8'hfe, 8'h82, 8'h82, 8'h82, 8'h44, 8'h38, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h3c, 8'h42, 8'h80, 8'h9e, 8'ha5, 8'ha5, 8'h9d, 8'h82, 8'h7c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h10, 8'h10, 8'h0, 8'h10, 8'h10, 8'h18, 8'h4, 8'h2, 8'h82, 8'h7c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h20, 8'h10, 8'h8, 8'h4, 8'h8, 8'h10, 8'h20, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h7c, 8'h0, 8'h7c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h8, 8'h10, 8'h20, 8'h40, 8'h20, 8'h10, 8'h8, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h40, 8'h30, 8'h30, 8'h0, 8'h0, 8'h0, 8'h30, 8'h30, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h30, 8'h30, 8'h0, 8'h0, 8'h0, 8'h30, 8'h30, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h78, 8'h4, 8'h2, 8'h2, 8'h2, 8'h7e, 8'h82, 8'h82, 8'h82, 8'h7c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h7c, 8'h82, 8'h82, 8'h82, 8'h82, 8'h7c, 8'h82, 8'h82, 8'h82, 8'h7c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h20, 8'h20, 8'h20, 8'h10, 8'h10, 8'h8, 8'h8, 8'h4, 8'h2, 8'hfe, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h7c, 8'h82, 8'h82, 8'h82, 8'h82, 8'h7c, 8'h80, 8'h80, 8'h40, 8'h3c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h7c, 8'h82, 8'h2, 8'h2, 8'h2, 8'h2, 8'h7c, 8'h80, 8'h80, 8'hfe, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h4, 8'h4, 8'h4, 8'hfe, 8'h84, 8'h84, 8'h44, 8'h24, 8'h14, 8'hc, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h7c, 8'h82, 8'h2, 8'h2, 8'h2, 8'h3c, 8'h2, 8'h2, 8'h82, 8'h7c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'hfe, 8'h80, 8'h80, 8'h40, 8'h30, 8'hc, 8'h2, 8'h2, 8'h82, 8'h7c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h7c, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h50, 8'h30, 8'h10, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h38, 8'h44, 8'h82, 8'hc2, 8'ha2, 8'h92, 8'h8a, 8'h86, 8'h44, 8'h38, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h40, 8'h40, 8'h20, 8'h20, 8'h10, 8'h10, 8'h8, 8'h8, 8'h4, 8'h4, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h30, 8'h30, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h7c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h20, 8'h18, 8'h18, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h10, 8'h10, 8'h7c, 8'h10, 8'h10, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h10, 8'h54, 8'h38, 8'h54, 8'h10, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h20, 8'h10, 8'h8, 8'h8, 8'h8, 8'h8, 8'h8, 8'h8, 8'h10, 8'h20, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h8, 8'h10, 8'h20, 8'h20, 8'h20, 8'h20, 8'h20, 8'h20, 8'h10, 8'h8, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h20, 8'h10, 8'h10, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h24, 8'h58, 8'h88, 8'h88, 8'h54, 8'h30, 8'h48, 8'h48, 8'h30, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h46, 8'h26, 8'h20, 8'h10, 8'h10, 8'h8, 8'h64, 8'h64, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h10, 8'h78, 8'h14, 8'h14, 8'h38, 8'h50, 8'h50, 8'h3c, 8'h10, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h28, 8'h28, 8'h7c, 8'h28, 8'h28, 8'h28, 8'h7c, 8'h28, 8'h28, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h28, 8'h28, 8'h28, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h10, 8'h10, 8'h0, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h3c, 8'h3c, 8'h3c, 8'h3c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'hff, 8'hff, 8'hff, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'hdb, 8'hdb, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'he7, 8'he7, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'hff, 8'hff, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h10, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h7c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h8, 8'h18, 8'h38, 8'h78, 8'h38, 8'h18, 8'h8, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h20, 8'h30, 8'h38, 8'h3c, 8'h38, 8'h30, 8'h20, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h40, 8'h70, 8'h7c, 8'h7e, 8'h7c, 8'h70, 8'h40, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h4, 8'h1c, 8'h7c, 8'hfc, 8'h7c, 8'h1c, 8'h4, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h10, 8'h38, 8'h38, 8'h7c, 8'h7c, 8'hfe, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'hfe, 8'h7c, 8'h7c, 8'h38, 8'h38, 8'h10, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h7c, 8'h7c, 8'h7c, 8'h7c, 8'h7c, 8'h7c, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h38, 8'h7c, 8'h7c, 8'h7c, 8'h7c, 8'h38, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h18, 8'h18, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h44, 8'h28, 8'h10, 8'h28, 8'h44, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h38, 8'h44, 8'h44, 8'h38, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'hee, 8'h28, 8'h28, 8'h44, 8'h82, 8'h82, 8'h82, 8'h82, 8'h44, 8'h38, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h7c, 8'h0, 8'h10, 8'h10, 8'h7c, 8'h10, 8'h10, 8'h0, 8'h0, 8'h0, 8'h0, 8'h40, 8'h40, 8'h40, 8'h74, 8'h4c, 8'h44, 8'h44, 8'h44, 8'h44, 8'h44, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'hfe, 8'h82, 8'h44, 8'h44, 8'h44, 8'h28, 8'h28, 8'h28, 8'h10, 8'h10, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0, 8'h0})) bank_95 (
    .clk(clk),
    .reset(1'b0),
    .en({bank_95_p0_en}),
    .we({1'd0}),
    .addr({direct_out_b1000088_c1_s276_use_e1_exclude_c1_s276[10:0]}),
    .read_index({11'd0}),
    .be({1'd1}),
    .wdata({bank_95_p0_wdata[7:0]}),
    .rdata({bank_95_p0_rdata})
);

// bank_99 (32 words × 16 bits)
wire bank_99_p0_en;
wire signed [15:0] bank_99_p0_wdata = 16'd0;
wire signed [15:0] bank_99_p0_rdata;
siderix_kernel__siderix_regfile #(.WORD_W(16), .ADDR_W(5), .DEPTH(32), .PORTS(1), .READ_LATENCY(0), .WRITE_GRANULE_W(16), .READ_FULL({1'd1}), .READ_CONNECTIONS(0), .READ_OFFSETS({32'd0, 32'd0}), .READ_ROWS(1'b0), .WRITE_FULL({1'd0}), .WRITE_CONNECTIONS(0), .WRITE_OFFSETS({32'd0, 32'd0}), .WRITE_ROWS(1'b0), .READ_ONLY(1), .INIT_ENABLE(1), .INIT_WORDS({16'h41, 16'hffff, 16'hff08, 16'hcebc, 16'hf7bf, 16'h1b47, 16'h796b, 16'h134f, 16'h8b84, 16'h8653, 16'hd4b7, 16'h7e5b, 16'hde2f, 16'h8775, 16'hfd5a, 16'h675f, 16'hff4f, 16'hbfba, 16'hfe7d, 16'ha79f, 16'hff95, 16'h4ef0, 16'hf396, 16'h269d, 16'hfea7, 16'hea28, 16'h262b, 16'hfde4, 16'h3dff, 16'h5350, 16'h7cb6, 16'hef9f})) bank_99 (
    .clk(clk),
    .reset(1'b0),
    .en({bank_99_p0_en}),
    .we({1'd0}),
    .addr({direct_out_b1000088_c1_s287_use_e1_exclude_c1_s287[4:0]}),
    .read_index({5'd0}),
    .be({1'd1}),
    .wdata({bank_99_p0_wdata[15:0]}),
    .rdata({bank_99_p0_rdata})
);

// bank_103 (16 words × 16 bits)
wire bank_103_p0_en;
wire signed [15:0] bank_103_p0_wdata = 16'd0;
wire signed [15:0] bank_103_p0_rdata;
siderix_kernel__siderix_regfile #(.WORD_W(16), .ADDR_W(4), .DEPTH(16), .PORTS(1), .READ_LATENCY(0), .WRITE_GRANULE_W(16), .READ_FULL({1'd1}), .READ_CONNECTIONS(0), .READ_OFFSETS({32'd0, 32'd0}), .READ_ROWS(1'b0), .WRITE_FULL({1'd0}), .WRITE_CONNECTIONS(0), .WRITE_OFFSETS({32'd0, 32'd0}), .WRITE_ROWS(1'b0), .READ_ONLY(1), .INIT_ENABLE(1), .INIT_WORDS({16'hfde4, 16'h1168, 16'h883, 16'h3121, 16'h38a3, 16'h11a4, 16'h21a9, 16'h19cb, 16'h1106, 16'h1127, 16'h10c4, 16'h8a4, 16'h42, 16'h883, 16'h862, 16'h41})) bank_103 (
    .clk(clk),
    .reset(1'b0),
    .en({bank_103_p0_en}),
    .we({1'd0}),
    .addr({direct_out_b1000088_c1_s245_use_e1_exclude_c1_s245[3:0]}),
    .read_index({4'd0}),
    .be({1'd1}),
    .wdata({bank_103_p0_wdata[15:0]}),
    .rdata({bank_103_p0_rdata})
);

// bank_107 (16 words × 16 bits)
wire bank_107_p0_en;
wire [3:0] bank_107_p0_addr;
wire signed [15:0] bank_107_p0_wdata = 16'd0;
wire signed [15:0] bank_107_p0_rdata;
siderix_kernel__siderix_regfile #(.WORD_W(16), .ADDR_W(4), .DEPTH(16), .PORTS(1), .READ_LATENCY(0), .WRITE_GRANULE_W(16), .READ_FULL({1'd1}), .READ_CONNECTIONS(0), .READ_OFFSETS({32'd0, 32'd0}), .READ_ROWS(1'b0), .WRITE_FULL({1'd0}), .WRITE_CONNECTIONS(0), .WRITE_OFFSETS({32'd0, 32'd0}), .WRITE_ROWS(1'b0), .READ_ONLY(1), .INIT_ENABLE(1), .INIT_WORDS({16'hff95, 16'h7cb6, 16'h1906, 16'h49c2, 16'hff08, 16'hf7bf, 16'h4ef0, 16'hf396, 16'h269d, 16'hfea7, 16'hea28, 16'h262b, 16'hfde4, 16'h3dff, 16'h2a2c, 16'h1947})) bank_107 (
    .clk(clk),
    .reset(1'b0),
    .en({bank_107_p0_en}),
    .we({1'd0}),
    .addr({bank_107_p0_addr[3:0]}),
    .read_index({4'd0}),
    .be({1'd1}),
    .wdata({bank_107_p0_wdata[15:0]}),
    .rdata({bank_107_p0_rdata})
);

// Registered-read memory load pipeline

// Producer-qualified local completion-value registers
reg [31:0] lreg_b1000087_c0_s94_94;
reg [31:0] lreg_b1000087_c0_s96_96;
reg [31:0] lreg_b1000087_c0_s98_98;
reg [31:0] lreg_b1000087_c0_s100_100;
reg [31:0] lreg_b1000087_c0_s102_102;
reg [31:0] lreg_b1000087_c0_s104_104;
reg [31:0] lreg_b1000087_c0_s106_106;
reg [31:0] lreg_b1000087_c0_s108_108;
reg [31:0] lreg_b1000087_c0_s110_110;
reg [31:0] lreg_b1000087_c0_s112_112;
reg [31:0] lreg_b1000087_c0_s114_114;
reg [31:0] lreg_b1000087_c0_s116_116;
reg lreg_b1000088_c0_s20_20;
reg lreg_b1000088_c0_s21_21;
reg lreg_b1000088_c0_s59_59 [0:1];
reg lreg_b1000088_c0_s60_60 [0:1];
reg lreg_b1000088_c0_s72_72 [0:1];
reg lreg_b1000088_c0_s73_73 [0:1];
reg lreg_b1000088_c0_s81_81 [0:1];
reg lreg_b1000088_c0_s82_82 [0:1];
reg lreg_b1000088_c0_s83_83 [0:1];
reg lreg_b1000088_c0_s85_85 [0:1];
reg lreg_b1000088_c0_s86_86;
reg lreg_b1000088_c0_s97_97 [0:1];
reg lreg_b1000088_c0_s104_104;
reg lreg_b1000088_c0_s117_117 [0:1];
reg lreg_b1000088_c0_s118_118 [0:1];
reg lreg_b1000088_c0_s119_119 [0:1];
reg lreg_b1000088_c0_s122_122 [0:1];
reg lreg_b1000088_c0_s124_124 [0:1];
reg lreg_b1000088_c0_s129_129 [0:1];
reg lreg_b1000088_c0_s145_145 [0:1];
reg lreg_b1000088_c0_s146_146 [0:1];
reg lreg_b1000088_c0_s149_149 [0:1];
reg lreg_b1000088_c0_s151_151 [0:1];
reg lreg_b1000088_c0_s154_154 [0:1];
reg lreg_b1000088_c0_s156_156 [0:1];
reg lreg_b1000088_c0_s157_157;
reg lreg_b1000088_c0_s158_158;
reg lreg_b1000088_c0_s163_163;
reg lreg_b1000088_c0_s164_164;
reg lreg_b1000088_c0_s166_166;
reg lreg_b1000088_c0_s172_172;
reg lreg_b1000088_c0_s178_178;
reg lreg_b1000088_c0_s179_179;
reg lreg_b1000088_c0_s180_180;
reg lreg_b1000088_c0_s185_185;
reg lreg_b1000088_c0_s186_186;
reg lreg_b1000088_c0_s187_187;
reg lreg_b1000088_c0_s192_192;
reg lreg_b1000088_c0_s193_193;
reg lreg_b1000088_c0_s207_207;
reg lreg_b1000088_c0_s215_215;
reg lreg_b1000088_c0_s216_216;
reg lreg_b1000088_c0_s222_222;
reg lreg_b1000088_c0_s227_227;
reg lreg_b1000088_c0_s241_241;
reg [6:0] lreg_b1000088_c0_s283_283;
reg lreg_b1000088_c0_s285_285;
reg [7:0] lreg_b1000088_c0_s309_309;
reg lreg_b1000088_c0_s327_327 [0:4];
reg lreg_b1000088_c0_s329_329 [0:4];
reg lreg_b1000088_c0_s351_351 [0:4];
reg lreg_b1000088_c0_s353_353 [0:4];
reg lreg_b1000088_c0_s373_373 [0:4];
reg lreg_b1000088_c0_s375_375 [0:4];
reg lreg_b1000088_c0_s387_387 [0:4];
reg lreg_b1000088_c0_s388_388 [0:4];
reg lreg_b1000088_c0_s390_390;
reg lreg_b1000088_c0_s430_430;
reg lreg_b1000088_c0_s431_431 [0:4];
reg lreg_b1000088_c0_s432_432 [0:5];
reg lreg_b1000088_c0_s439_439 [0:4];
reg lreg_b1000088_c0_s440_440 [0:5];
reg lreg_b1000088_c0_s443_443;
reg lreg_b1000088_c0_s459_459 [0:5];
reg lreg_b1000088_c0_s460_460 [0:5];
reg lreg_b1000088_c0_s497_497 [0:5];
reg [11:0] lreg_b1000088_c1_s13_13;
reg [11:0] lreg_b1000088_c1_s14_14;
reg lreg_b1000088_c1_s17_17;
reg lreg_b1000088_c1_s19_19;
reg lreg_b1000088_c1_s21_21;
reg lreg_b1000088_c1_s22_22;
reg [11:0] lreg_b1000088_c1_s35_35;
reg [11:0] lreg_b1000088_c1_s36_36;
reg lreg_b1000088_c1_s39_39;
reg lreg_b1000088_c1_s41_41;
reg lreg_b1000088_c1_s43_43;
reg lreg_b1000088_c1_s44_44;
reg [11:0] lreg_b1000088_c1_s57_57;
reg [11:0] lreg_b1000088_c1_s58_58;
reg lreg_b1000088_c1_s61_61;
reg lreg_b1000088_c1_s63_63;
reg lreg_b1000088_c1_s65_65;
reg lreg_b1000088_c1_s66_66;
reg [11:0] lreg_b1000088_c1_s79_79;
reg [11:0] lreg_b1000088_c1_s80_80;
reg lreg_b1000088_c1_s83_83;
reg lreg_b1000088_c1_s85_85;
reg lreg_b1000088_c1_s87_87;
reg lreg_b1000088_c1_s88_88;
reg lreg_b1000088_c1_s112_112 [0:3];
reg lreg_b1000088_c1_s114_114 [0:3];
reg lreg_b1000088_c1_s115_115 [0:3];
reg lreg_b1000088_c1_s116_116 [0:3];
reg lreg_b1000088_c1_s117_117 [0:3];
reg lreg_b1000088_c1_s118_118 [0:3];
reg lreg_b1000088_c1_s142_142 [0:2];
reg lreg_b1000088_c1_s144_144 [0:2];
reg lreg_b1000088_c1_s145_145 [0:2];
reg lreg_b1000088_c1_s146_146 [0:2];
reg lreg_b1000088_c1_s147_147 [0:2];
reg lreg_b1000088_c1_s148_148 [0:2];
reg lreg_b1000088_c1_s172_172 [0:1];
reg lreg_b1000088_c1_s174_174 [0:1];
reg lreg_b1000088_c1_s175_175 [0:1];
reg lreg_b1000088_c1_s176_176 [0:1];
reg lreg_b1000088_c1_s177_177 [0:1];
reg lreg_b1000088_c1_s178_178 [0:1];
reg lreg_b1000088_c1_s202_202 [0:1];
reg lreg_b1000088_c1_s204_204 [0:1];
reg lreg_b1000088_c1_s205_205 [0:1];
reg lreg_b1000088_c1_s206_206 [0:1];
reg lreg_b1000088_c1_s207_207 [0:1];
reg lreg_b1000088_c1_s208_208 [0:1];
reg lreg_b1000088_c1_s223_223;
reg lreg_b1000088_c1_s224_224;
reg [8:0] lreg_b1000088_c1_s240_240;
reg [8:0] lreg_b1000088_c1_s241_241;
reg lreg_b1000088_c1_s269_269 [0:3];
reg lreg_b1000088_c1_s270_270 [0:3];
reg lreg_b1000088_c1_s271_271 [0:3];
reg [3:0] lreg_b1000088_c1_s273_273 [0:3];
reg [6:0] lreg_b1000088_c1_s284_284;
reg [7:0] lreg_b1000088_c1_s285_285;
reg [15:0] lreg_b1000088_c1_s289_289 [0:3];
reg [15:0] lreg_b1000088_c1_s291_291 [0:3];
reg lreg_b1000088_c2_s14_14 [0:2];
reg lreg_b1000088_c2_s15_15 [0:2];
reg lreg_b1000088_c2_s20_20 [0:2];
reg lreg_b1000088_c2_s21_21 [0:2];
reg lreg_b1000088_c2_s26_26 [0:2];
reg lreg_b1000088_c2_s27_27 [0:2];
reg lreg_b1000088_c2_s32_32 [0:2];
reg lreg_b1000088_c2_s33_33 [0:2];
reg [15:0] lreg_b1000088_c2_s43_43;
reg [6:0] lreg_b1000088_c2_s52_52;
reg [6:0] lreg_b1000088_c2_s53_53;
reg [7:0] lreg_b1000088_c2_s54_54;
reg [15:0] lreg_b1000088_c2_s64_64;
reg [6:0] lreg_b1000088_c2_s73_73;
reg [6:0] lreg_b1000088_c2_s74_74;
reg [7:0] lreg_b1000088_c2_s75_75;
reg lreg_b1000088_c2_s76_76 [0:2];
reg lreg_b1000088_c2_s77_77 [0:2];
reg [15:0] lreg_b1000088_c3_s38_38;
reg [15:0] lreg_b1000088_c3_s39_39;
reg [15:0] lreg_b1000088_c3_s78_78;
reg [15:0] lreg_b1000088_c3_s79_79;
reg [15:0] lreg_b1000088_c4_s26_26;
reg [6:0] lreg_b1000088_c4_s35_35;
reg [6:0] lreg_b1000088_c4_s36_36;
reg [7:0] lreg_b1000088_c4_s38_38;
reg [15:0] lreg_b1000088_c4_s65_65;
reg [6:0] lreg_b1000088_c4_s74_74;
reg [6:0] lreg_b1000088_c4_s75_75;
reg [7:0] lreg_b1000088_c4_s77_77;
reg [15:0] lreg_b1000088_c5_s52_52;
reg [15:0] lreg_b1000088_c5_s54_54;

wire rr_f2_i0_done;
wire rr_f2_i0_ret;
wire rr_f2_i0_out_scalar_0;
wire [4:0] rr_f2_i0_out_scalar_1;
`ifdef SIDERIX_OBSERVE
assign u_rr_f2_i0.siderix_observe = siderix_observe;
assign u_rr_f2_i0.siderix_clock = siderix_clock;
assign u_rr_f2_i0.siderix_transcript = siderix_transcript;
always_comb u_rr_f2_i0.siderix_process = siderix_process;
always_comb u_rr_f2_i0.siderix_input_0 = "";
always_comb u_rr_f2_i0.siderix_input_1 = "";
always_comb u_rr_f2_i0.siderix_input_2 = "";
always_comb u_rr_f2_i0.siderix_input_3 = "";
`endif
assign stream_pin_endpoint0_available = endpoint0_valid;
assign stream_pin_endpoint0_handshake = endpoint0_handshake;
assign stream_pin_endpoint0_consume = endpoint0_handshake;
assign stream_pin_endpoint0_drained = 1'd1;
assign stream_pin_endpoint0_valid = endpoint0_valid;
assign stream_pin_endpoint0_ready = endpoint0_ready;
assign stream_pin_endpoint0_field0 = input_home_p0_head0;
assign stream_pin_endpoint1_consume = 1'd0;
assign stream_pin_endpoint1_ready = 1'd0;
assign stream_pin_endpoint1_reserved = 1'd0;
assign stream_pin_endpoint1_quota = blk1000086_r0_live;
assign stream_pin_endpoint1_enqueue = blk1000086_r0_c0_commit;
assign stream_pin_endpoint1_release = 1'd0;
assign stream_pin_endpoint1_publication = 1'd1;
assign stream_pin_endpoint1_field0 = direct_out_b1000086_c0_s4_use_e0_exclude_c0_s4;
assign stream_pin_endpoint1_field1 = initial_r4355_read;
assign stream_pin_endpoint1_field2 = initial_r4356_read;
assign stream_pin_endpoint1_field3 = direct_out_b1000086_c0_s9_use_e0_exclude_c0_s9;
assign stream_pin_endpoint2_consume = 1'd0;
assign stream_pin_endpoint2_ready = 1'd0;
assign stream_pin_endpoint2_reserved = endpoint2_reserved;
assign stream_pin_endpoint2_quota = blk1000088_r0_preparation;
assign stream_pin_endpoint2_enqueue = blk1000088_r0_c6_selected;
assign stream_pin_endpoint2_release = 3'd0;
assign stream_pin_endpoint2_publication = 1'd1;
assign stream_pin_endpoint2_reserved_next = stream_reserved_p2_next;
assign stream_pin_endpoint2_field0 = direct_out_b1000088_c6_s5_use_e6_exclude_c6_s5;
assign stream_pin_endpoint2_field1 = direct_out_b1000088_c6_s7_use_e6_exclude_c6_s7;
assign stream_pin_endpoint3_consume = 1'd0;
assign stream_pin_endpoint3_ready = 1'd0;
assign stream_pin_endpoint3_reserved = 1'd0;
assign stream_pin_endpoint3_quota = blk1000083_r0_live;
assign stream_pin_endpoint3_enqueue = blk1000083_r0_c0_commit;
assign stream_pin_endpoint3_release = 1'd0;
assign stream_pin_endpoint3_publication = 1'd1;
assign stream_pin_endpoint3_field0 = direct_out_b1000083_c0_s10_use_e0_exclude_c0_s10;
siderix_kernel__siderix_operator_f2_d21 u_rr_f2_i0 (
    .clk(clk),
    .rst_n(rst_n),
    .start(operator0_request),
    .done(rr_f2_i0_done),
    .ret(rr_f2_i0_ret),
    .out_scalar_0(rr_f2_i0_out_scalar_0),
    .out_scalar_1(rr_f2_i0_out_scalar_1),
    .in_param_0(initial_r4364_read),
    .in_param_1(operator0_body_slot0_scalar1_owner0),
    .in_param_2(operator0_body_slot0_scalar2_owner0),
    .in_param_3(operator0_body_slot0_scalar3_owner0)
);
assign blk1000031_r0_c0_commit = (blk1000031_r0_live & input_home_p0_present);
assign direct_out_b1000031_c0_s0_use_e0_exclude_c0_s0 = blk1000031_write_1_0_4139_data[7:0];
assign direct_out_b1000032_c0_s0_use_e0_exclude_c0_s0 = ($signed(32'd2) < $signed({{24{arch_r4570[7]}}, arch_r4570}));
assign direct_out_b1000033_c0_s0_use_e0_exclude_c0_s0 = arch_r4568;
assign direct_out_b1000034_c0_s0_use_e0_exclude_c0_s0 = ($unsigned({{24{1'b0}}, arch_r4602}) == $unsigned(32'd2));
assign direct_out_b1000035_c0_s0_use_e0_exclude_c0_s0 = arch_r4568;
assign direct_out_b1000036_c0_s0_use_e0_exclude_c0_s0 = ($unsigned({{24{1'b0}}, arch_r4596}) == $unsigned(32'd4));
assign direct_out_b1000037_c0_s0_use_e0_exclude_c0_s0 = ($signed(32'd6) < $signed({{24{arch_r4570[7]}}, arch_r4570}));
assign direct_out_b1000038_c0_s0_use_e0_exclude_c0_s0 = arch_r4568;
assign direct_out_b1000039_c0_s0_use_e0_exclude_c0_s0 = ($unsigned({{24{1'b0}}, arch_r4586}) == $unsigned(32'd6));
assign direct_out_b1000040_c0_s0_use_e0_exclude_c0_s0 = arch_r4568;
assign direct_out_b1000041_c0_s0_use_e0_exclude_c0_s0 = ($unsigned({{24{1'b0}}, arch_r4577}) == $unsigned(32'd8));
assign direct_out_b1000042_c0_s0_use_e0_exclude_c0_s0 = ($unsigned({{24{1'b0}}, arch_r4577}) == $unsigned(32'd9));
assign blk1000045_r0_c0_commit = (blk1000045_r0_c0_active & input_home_p0_present);
assign blk1000045_r0_c1_commit = (blk1000045_r0_c1_active & input_home_p0_present);
assign blk1000045_r0_c2_commit = (blk1000045_r0_c2_active & input_home_p0_present);
assign blk1000045_r0_c3_commit = (blk1000045_r0_c3_active & input_home_p0_present);
assign blk1000045_r0_c4_commit = (blk1000045_r0_c4_active & input_home_p0_present);
assign blk1000045_r0_c5_commit = (blk1000045_r0_c5_active & input_home_p0_present);
assign blk1000045_r0_c6_commit = (blk1000045_r0_c6_active & input_home_p0_present);
assign blk1000045_r0_c7_commit = (blk1000045_r0_c7_active & input_home_p0_present);
assign blk1000045_r0_c8_commit = (blk1000045_r0_c8_active & input_home_p0_present);
assign blk1000045_r0_c9_commit = (blk1000045_r0_c9_active & input_home_p0_present);
assign blk1000045_r0_c10_commit = (blk1000045_r0_c10_active & input_home_p0_present);
assign blk1000045_r0_c11_commit = (blk1000045_r0_c11_active & input_home_p0_present);
assign blk1000045_r0_c12_commit = (blk1000045_r0_c12_active & input_home_p0_present);
assign blk1000045_r0_c13_commit = (blk1000045_r0_c13_active & input_home_p0_present);
assign blk1000045_r0_c14_commit = (blk1000045_r0_c14_active & input_home_p0_present);
assign blk1000045_r0_c15_commit = (blk1000045_r0_c15_active & input_home_p0_present);
assign blk1000045_r0_c16_commit = (blk1000045_r0_c16_active & input_home_p0_present);
assign blk1000045_r0_c17_commit = (blk1000045_r0_c17_active & input_home_p0_present);
assign blk1000045_r0_c18_commit = (blk1000045_r0_c18_active & input_home_p0_present);
assign blk1000045_r0_c19_commit = (blk1000045_r0_c19_active & input_home_p0_present);
assign blk1000045_r0_c20_commit = (blk1000045_r0_c20_active & input_home_p0_present);
assign blk1000045_r0_c21_commit = (blk1000045_r0_c21_active & input_home_p0_present);
assign blk1000045_r0_c22_commit = (blk1000045_r0_c22_active & input_home_p0_present);
assign blk1000045_r0_c23_commit = (blk1000045_r0_c23_active & input_home_p0_present);
wire blk1000045_r0_step = ((((((((((((((((((((((((blk1000045_r0_live & ((!blk1000045_r0_c0_active) | input_home_p0_present)) & ((!blk1000045_r0_c1_active) | input_home_p0_present)) & ((!blk1000045_r0_c2_active) | input_home_p0_present)) & ((!blk1000045_r0_c3_active) | input_home_p0_present)) & ((!blk1000045_r0_c4_active) | input_home_p0_present)) & ((!blk1000045_r0_c5_active) | input_home_p0_present)) & ((!blk1000045_r0_c6_active) | input_home_p0_present)) & ((!blk1000045_r0_c7_active) | input_home_p0_present)) & ((!blk1000045_r0_c8_active) | input_home_p0_present)) & ((!blk1000045_r0_c9_active) | input_home_p0_present)) & ((!blk1000045_r0_c10_active) | input_home_p0_present)) & ((!blk1000045_r0_c11_active) | input_home_p0_present)) & ((!blk1000045_r0_c12_active) | input_home_p0_present)) & ((!blk1000045_r0_c13_active) | input_home_p0_present)) & ((!blk1000045_r0_c14_active) | input_home_p0_present)) & ((!blk1000045_r0_c15_active) | input_home_p0_present)) & ((!blk1000045_r0_c16_active) | input_home_p0_present)) & ((!blk1000045_r0_c17_active) | input_home_p0_present)) & ((!blk1000045_r0_c18_active) | input_home_p0_present)) & ((!blk1000045_r0_c19_active) | input_home_p0_present)) & ((!blk1000045_r0_c20_active) | input_home_p0_present)) & ((!blk1000045_r0_c21_active) | input_home_p0_present)) & ((!blk1000045_r0_c22_active) | input_home_p0_present)) & ((!blk1000045_r0_c23_active) | input_home_p0_present));
assign direct_out_b1000045_c0_s0_use_e0_exclude_c0_s0 = (arch_r4139 >> 8);
wire [11:0] direct_out_b1000045_c3_s0_use_e3_exclude_c3_s0 = blk1000045_write_1_3_6096_data[11:0];
assign direct_out_b1000045_c3_s1_use_e3_exclude_c3_s1 = (blk1000045_write_1_3_6096_data >> 16);
wire [11:0] direct_out_b1000045_c4_s0_use_e4_exclude_c4_s0 = blk1000045_write_1_4_6098_data[11:0];
assign direct_out_b1000045_c4_s1_use_e4_exclude_c4_s1 = (blk1000045_write_1_4_6098_data >> 16);
wire [11:0] direct_out_b1000045_c5_s0_use_e5_exclude_c5_s0 = blk1000045_write_1_5_6100_data[11:0];
assign direct_out_b1000045_c5_s1_use_e5_exclude_c5_s1 = (blk1000045_write_1_5_6100_data >> 16);
wire [11:0] direct_out_b1000045_c10_s0_use_e10_exclude_c10_s0 = blk1000045_write_1_10_6102_data[11:0];
assign direct_out_b1000045_c10_s1_use_e10_exclude_c10_s1 = (blk1000045_write_1_10_6102_data >> 16);
wire [11:0] direct_out_b1000045_c11_s0_use_e11_exclude_c11_s0 = blk1000045_write_1_11_6104_data[11:0];
assign direct_out_b1000045_c11_s1_use_e11_exclude_c11_s1 = (blk1000045_write_1_11_6104_data >> 16);
wire [11:0] direct_out_b1000045_c12_s0_use_e12_exclude_c12_s0 = blk1000045_write_1_12_6106_data[11:0];
assign direct_out_b1000045_c12_s1_use_e12_exclude_c12_s1 = (blk1000045_write_1_12_6106_data >> 16);
wire [11:0] direct_out_b1000045_c13_s0_use_e13_exclude_c13_s0 = blk1000045_write_1_13_6108_data[11:0];
assign direct_out_b1000045_c13_s1_use_e13_exclude_c13_s1 = (blk1000045_write_1_13_6108_data >> 16);
wire [11:0] direct_out_b1000045_c14_s0_use_e14_exclude_c14_s0 = blk1000045_write_1_14_6110_data[11:0];
assign direct_out_b1000045_c14_s1_use_e14_exclude_c14_s1 = (blk1000045_write_1_14_6110_data >> 16);
wire [11:0] direct_out_b1000045_c15_s0_use_e15_exclude_c15_s0 = blk1000045_write_1_15_6112_data[11:0];
assign direct_out_b1000045_c15_s1_use_e15_exclude_c15_s1 = (blk1000045_write_1_15_6112_data >> 16);
wire [11:0] direct_out_b1000045_c16_s0_use_e16_exclude_c16_s0 = blk1000045_write_1_16_6114_data[11:0];
assign direct_out_b1000045_c16_s1_use_e16_exclude_c16_s1 = (blk1000045_write_1_16_6114_data >> 16);
wire [11:0] direct_out_b1000045_c17_s0_use_e17_exclude_c17_s0 = blk1000045_write_1_17_6116_data[11:0];
assign direct_out_b1000045_c17_s1_use_e17_exclude_c17_s1 = (blk1000045_write_1_17_6116_data >> 16);
wire [11:0] direct_out_b1000045_c18_s0_use_e18_exclude_c18_s0 = blk1000045_write_1_18_6118_data[11:0];
assign direct_out_b1000045_c18_s1_use_e18_exclude_c18_s1 = (blk1000045_write_1_18_6118_data >> 16);
wire [15:0] direct_out_b1000045_c19_s0_use_e19_exclude_c19_s0 = blk1000045_write_1_19_6120_data[15:0];
wire [15:0] direct_out_b1000045_c19_s1_use_e19_exclude_c19_s1 = (blk1000045_write_1_19_6120_data >> 16);
wire [15:0] direct_out_b1000045_c20_s0_use_e20_exclude_c20_s0 = blk1000045_write_1_20_6122_data[15:0];
wire [15:0] direct_out_b1000045_c20_s1_use_e20_exclude_c20_s1 = (blk1000045_write_1_20_6122_data >> 16);
wire [15:0] direct_out_b1000045_c21_s0_use_e21_exclude_c21_s0 = blk1000045_write_1_21_6124_data[15:0];
wire [15:0] direct_out_b1000045_c21_s1_use_e21_exclude_c21_s1 = (blk1000045_write_1_21_6124_data >> 16);
wire [15:0] direct_out_b1000045_c22_s0_use_e22_exclude_c22_s0 = blk1000045_write_1_22_6126_data[15:0];
wire [15:0] direct_out_b1000045_c22_s1_use_e22_exclude_c22_s1 = (blk1000045_write_1_22_6126_data >> 16);
assign blk1000046_r0_c0_commit = (blk1000046_r0_live & input_home_p0_present);
assign blk1000047_r0_c0_commit = (blk1000047_r0_c0_active & input_home_p0_present);
wire blk1000047_r0_step = (blk1000047_r0_live & ((!blk1000047_r0_c0_active) | input_home_p0_present));
wire direct_out_b1000047_c0_s0_use_e0_exclude_c0_s0 = ($unsigned(blk1000047_write_1_0_4225_data) < $unsigned(32'd1069613055));
assign direct_out_b1000047_c0_s1_use_e0_exclude_c0_s1 = (direct_out_b1000047_c0_s0_use_e0_exclude_c0_s0 ? blk1000047_write_1_0_4225_data[29:0] : 30'd1069613055);
assign blk1000047_c1_branch_use_e1 = (!(|{{18{1'b0}}, arch_r4226}));
assign direct_out_b1000049_c0_s0_use_e0_exclude_c0_s0 = (arch_r4139 >> 8);
assign direct_out_b1000049_c0_s2_use_e0_exclude_c0_s2 = (arch_r4139 >> 16);
assign blk1000050_c0_branch_use_e0 = (!(|{{30{1'b0}}, arch_r6057}));
assign blk1000052_c0_branch_use_e0 = ($unsigned({{30{1'b0}}, arch_r6057}) == $unsigned(32'd2));
assign blk1000054_c0_branch_use_e0 = arch_r4228;
assign blk1000056_c0_branch_use_e0 = arch_r4228;
assign blk1000058_c0_branch_use_e0 = arch_r4228;
assign blk1000060_c0_branch_use_e0 = arch_r4228;
assign direct_out_b1000062_c0_s0_use_e0_exclude_c0_s0 = (arch_r4139 >> 8);
assign direct_out_b1000062_c0_s2_use_e0_exclude_c0_s2 = (arch_r4139 >> 16);
assign blk1000063_c0_branch_use_e0 = (!(|{{30{1'b0}}, arch_r6029}));
assign blk1000065_c0_branch_use_e0 = ($unsigned({{30{1'b0}}, arch_r6029}) == $unsigned(32'd2));
assign blk1000067_c0_branch_use_e0 = arch_r4230;
assign blk1000069_c0_branch_use_e0 = arch_r4230;
assign blk1000071_c0_branch_use_e0 = arch_r4230;
assign blk1000073_c0_branch_use_e0 = arch_r4230;
assign direct_out_b1000075_c0_s0_use_e0_exclude_c0_s0 = (arch_r4139 >> 8);
wire direct_out_b1000075_c0_s2_use_e0_exclude_c0_s2 = ($unsigned(arch_r4139) < $unsigned(32'd1073807359));
assign direct_out_b1000075_c0_s3_use_e0_exclude_c0_s3 = (direct_out_b1000075_c0_s2_use_e0_exclude_c0_s2 ? arch_r4139[30:0] : 31'd1073807359);
assign blk1000076_c0_branch_use_e0 = ($unsigned({{30{1'b0}}, arch_r6004}) != $unsigned(32'd1));
assign blk1000077_c0_branch_use_e0 = (!(|{{17{1'b0}}, arch_r4231}));
assign blk1000079_c0_branch_use_e0 = (!(|{{17{1'b0}}, arch_r4231}));
assign direct_out_b1000082_c0_s1_use_e0_exclude_c0_s1 = ({{1{1'b0}}, arch_r4138} + 7'd127);
assign direct_out_b1000083_c0_s0_use_e0_exclude_c0_s0 = arch_r4134[11:0];
assign direct_out_b1000083_c0_s1_use_e0_exclude_c0_s1 = ($unsigned(32'd16777215) < $unsigned(arch_r4134));
assign direct_out_b1000083_c0_s3_use_e0_exclude_c0_s3 = (!(|arch_r4135));
assign direct_out_b1000083_c0_s4_use_e0_exclude_c0_s4 = (|arch_r4135);
assign direct_out_b1000083_c0_s9_use_e0_exclude_c0_s9 = (direct_out_b1000083_c0_s8_use_e0_exclude_c0_s8 | {{1{1'b0}}, arch_r4136});
assign direct_out_b1000084_c0_s0_use_e0_exclude_c0_s0 = (arch_r4133[3:0] & 4'd8);
assign direct_out_b1000084_c0_s1_use_e0_exclude_c0_s1 = arch_r4133[2:0];
assign direct_out_b1000084_c0_s2_use_e0_exclude_c0_s2 = arch_r4133[1:0];
assign direct_out_b1000084_c0_s26_use_e0_exclude_c0_s26 = ({{2{1'b0}}, direct_out_b1000084_c0_s4_use_e0_exclude_c0_s4} + {{1{1'b0}}, arch_r4130});
assign direct_out_b1000084_c0_s27_use_e0_exclude_c0_s27 = ({{2{1'b0}}, direct_out_b1000084_c0_s5_use_e0_exclude_c0_s5} + {{1{1'b0}}, arch_r4130});
assign direct_out_b1000084_c0_s46_use_e0_exclude_c0_s46 = ({{3{1'b0}}, direct_out_b1000084_c0_s12_use_e0_exclude_c0_s12} + {{1{1'b0}}, arch_r4130});
assign direct_out_b1000084_c0_s47_use_e0_exclude_c0_s47 = ({{4{1'b0}}, direct_out_b1000084_c0_s11_use_e0_exclude_c0_s11} + {{1{1'b0}}, arch_r4129});
assign direct_out_b1000084_c0_s48_use_e0_exclude_c0_s48 = (arch_r4133 >> 28);
assign direct_out_b1000084_c0_s51_use_e0_exclude_c0_s51 = ({{3{1'b0}}, direct_out_b1000084_c0_s22_use_e0_exclude_c0_s22} + {{1{1'b0}}, arch_r4130});
assign direct_out_b1000084_c0_s52_use_e0_exclude_c0_s52 = ({{3{1'b0}}, direct_out_b1000084_c0_s23_use_e0_exclude_c0_s23} + {{1{1'b0}}, arch_r4130});
assign direct_out_b1000084_c0_s53_use_e0_exclude_c0_s53 = ({{2{1'b0}}, direct_out_b1000084_c0_s25_use_e0_exclude_c0_s25} + {{1{1'b0}}, arch_r4130});
assign direct_out_b1000084_c0_s54_use_e0_exclude_c0_s54 = ({{2{1'b0}}, direct_out_b1000084_c0_s24_use_e0_exclude_c0_s24} + {{1{1'b0}}, arch_r4130});
assign direct_out_b1000084_c0_s55_use_e0_exclude_c0_s55 = ({{3{1'b0}}, direct_out_b1000084_c0_s21_use_e0_exclude_c0_s21} + {{1{1'b0}}, arch_r4130});
assign direct_out_b1000084_c0_s56_use_e0_exclude_c0_s56 = ({{4{1'b0}}, direct_out_b1000084_c0_s20_use_e0_exclude_c0_s20} + {{1{1'b0}}, arch_r4130});
assign direct_out_b1000084_c0_s57_use_e0_exclude_c0_s57 = ({{5{1'b0}}, direct_out_b1000084_c0_s19_use_e0_exclude_c0_s19} + {{1{1'b0}}, arch_r4130});
assign direct_out_b1000084_c0_s58_use_e0_exclude_c0_s58 = arch_r4096[3:0];
assign direct_out_b1000084_c0_s59_use_e0_exclude_c0_s59 = (arch_r4096 >> 4);
assign direct_out_b1000084_c0_s61_use_e0_exclude_c0_s61 = (arch_r4096 >> 8);
assign direct_out_b1000084_c0_s63_use_e0_exclude_c0_s63 = (arch_r4096 >> 12);
assign direct_out_b1000084_c0_s65_use_e0_exclude_c0_s65 = ({{1{1'b0}}, arch_r4130} + {{1{1'b0}}, arch_r4128});
wire [12:0] direct_out_b1000084_c0_s72_use_e0_exclude_c0_s72 = ({{6{1'b0}}, direct_out_b1000084_c0_s45_use_e0_exclude_c0_s45} + {{1{1'b0}}, arch_r4129});
wire [12:0] direct_out_b1000084_c0_s73_use_e0_exclude_c0_s73 = ({{5{1'b0}}, direct_out_b1000084_c0_s36_use_e0_exclude_c0_s36} + {{1{1'b0}}, arch_r4129});
wire [12:0] direct_out_b1000084_c0_s74_use_e0_exclude_c0_s74 = ({{4{1'b0}}, direct_out_b1000084_c0_s38_use_e0_exclude_c0_s38} + {{1{1'b0}}, arch_r4129});
wire [12:0] direct_out_b1000084_c0_s75_use_e0_exclude_c0_s75 = ({{3{1'b0}}, direct_out_b1000084_c0_s40_use_e0_exclude_c0_s40} + {{1{1'b0}}, arch_r4129});
wire [12:0] direct_out_b1000084_c0_s76_use_e0_exclude_c0_s76 = ({{3{1'b0}}, direct_out_b1000084_c0_s42_use_e0_exclude_c0_s42} + {{1{1'b0}}, arch_r4129});
wire [12:0] direct_out_b1000084_c0_s77_use_e0_exclude_c0_s77 = ({{3{1'b0}}, direct_out_b1000084_c0_s44_use_e0_exclude_c0_s44} + {{1{1'b0}}, arch_r4129});
wire [12:0] direct_out_b1000084_c0_s102_use_e0_exclude_c0_s102 = (13'd0 - {{1{1'b0}}, arch_r4132});
wire [12:0] direct_out_b1000084_c0_s103_use_e0_exclude_c0_s103 = (13'd0 - {{1{1'b0}}, arch_r4114});
wire [12:0] direct_out_b1000084_c0_s104_use_e0_exclude_c0_s104 = (13'd0 - {{1{1'b0}}, arch_r4116});
wire [12:0] direct_out_b1000084_c0_s106_use_e0_exclude_c0_s106 = (13'd0 - {{1{1'b0}}, arch_r4112});
wire [12:0] direct_out_b1000084_c0_s107_use_e0_exclude_c0_s107 = (13'd0 - {{1{1'b0}}, arch_r4110});
wire [12:0] direct_out_b1000084_c0_s108_use_e0_exclude_c0_s108 = (13'd0 - {{1{1'b0}}, arch_r4108});
wire [12:0] direct_out_b1000084_c0_s109_use_e0_exclude_c0_s109 = (13'd0 - {{1{1'b0}}, arch_r4106});
assign direct_out_b1000084_c0_s120_use_e0_exclude_c0_s120 = (arch_r4133 >> 4);
assign direct_out_b1000084_c0_s122_use_e0_exclude_c0_s122 = ({{3{arch_r4133[28]}}, arch_r4133[28:0]} << 3);
assign direct_out_b1000084_c0_s124_use_e0_exclude_c0_s124 = (arch_r4133 >> 7);
assign direct_out_b1000084_c0_s126_use_e0_exclude_c0_s126 = (arch_r4133 >> 8);
assign direct_out_b1000084_c0_s128_use_e0_exclude_c0_s128 = (arch_r4133 >> 9);
assign direct_out_b1000084_c0_s130_use_e0_exclude_c0_s130 = (arch_r4133 >> 10);
assign direct_out_b1000084_c0_s132_use_e0_exclude_c0_s132 = (arch_r4133 >> 11);
assign direct_out_b1000084_c0_s134_use_e0_exclude_c0_s134 = (arch_r4133 >> 12);
assign direct_out_b1000084_c0_s136_use_e0_exclude_c0_s136 = (arch_r4133 >> 13);
assign direct_out_b1000084_c0_s138_use_e0_exclude_c0_s138 = (arch_r4133 >> 14);
assign direct_out_b1000084_c0_s140_use_e0_exclude_c0_s140 = (arch_r4133 >> 15);
assign direct_out_b1000084_c0_s142_use_e0_exclude_c0_s142 = (arch_r4133 >> 16);
assign direct_out_b1000084_c0_s144_use_e0_exclude_c0_s144 = (arch_r4133 >> 17);
assign direct_out_b1000084_c0_s146_use_e0_exclude_c0_s146 = (arch_r4133 >> 18);
assign direct_out_b1000084_c0_s148_use_e0_exclude_c0_s148 = (arch_r4133 >> 19);
assign direct_out_b1000084_c0_s150_use_e0_exclude_c0_s150 = (arch_r4133 >> 20);
assign direct_out_b1000084_c0_s152_use_e0_exclude_c0_s152 = (arch_r4133 >> 21);
assign direct_out_b1000084_c0_s154_use_e0_exclude_c0_s154 = (arch_r4133 >> 22);
assign direct_out_b1000084_c0_s156_use_e0_exclude_c0_s156 = (arch_r4133 >> 23);
assign direct_out_b1000084_c0_s158_use_e0_exclude_c0_s158 = (arch_r4133 >> 24);
assign direct_out_b1000084_c0_s160_use_e0_exclude_c0_s160 = (arch_r4133 >> 25);
assign direct_out_b1000084_c0_s162_use_e0_exclude_c0_s162 = (arch_r4133 >> 26);
assign direct_out_b1000084_c0_s164_use_e0_exclude_c0_s164 = (arch_r4133 >> 27);
wire [12:0] direct_out_b1000084_c0_s166_use_e0_exclude_c0_s166 = ({{1{1'b0}}, arch_r4129} + {{1{1'b0}}, arch_r4127});
wire [12:0] direct_out_b1000084_c0_s167_use_e0_exclude_c0_s167 = ({{1{1'b0}}, arch_r4129} + 13'd8191);
wire [12:0] direct_out_b1000084_c0_s168_use_e0_exclude_c0_s168 = ({{1{1'b0}}, arch_r4131} + 13'd22);
wire [31:0] direct_out_b1000084_c0_s169_use_e0_exclude_c0_s169 = ({{1{arch_r4126[30]}}, arch_r4126[30:0]} << 1);
wire [31:0] direct_out_b1000084_c0_s170_use_e0_exclude_c0_s170 = ({{1{arch_r4125[30]}}, arch_r4125[30:0]} << 1);
wire [31:0] direct_out_b1000084_c0_s171_use_e0_exclude_c0_s171 = ({{1{arch_r4123[30]}}, arch_r4123[30:0]} << 1);
wire [12:0] direct_out_b1000084_c0_s172_use_e0_exclude_c0_s172 = ({{1{1'b0}}, arch_r4130} + 13'd8191);
assign direct_out_b1000084_c0_s173_use_e0_exclude_c0_s173 = arch_r4097;
wire [4:0] direct_out_b1000084_c0_s177_use_e0_exclude_c0_s177 = arch_r4097[4:0];
assign direct_out_b1000084_c0_s178_use_e0_exclude_c0_s178 = arch_r4098;
wire [4:0] direct_out_b1000084_c0_s182_use_e0_exclude_c0_s182 = arch_r4098[4:0];
assign direct_out_b1000084_c0_s183_use_e0_exclude_c0_s183 = arch_r4099;
wire [4:0] direct_out_b1000084_c0_s187_use_e0_exclude_c0_s187 = arch_r4099[4:0];
assign direct_out_b1000084_c0_s188_use_e0_exclude_c0_s188 = arch_r4100;
wire [4:0] direct_out_b1000084_c0_s192_use_e0_exclude_c0_s192 = arch_r4100[4:0];
wire [12:0] direct_out_b1000084_c0_s193_use_e0_exclude_c0_s193 = ({{1{1'b0}}, arch_r4132} + 13'd16);
wire [12:0] direct_out_b1000084_c0_s194_use_e0_exclude_c0_s194 = ({{1{1'b0}}, arch_r4130} + 13'd8190);
wire [12:0] direct_out_b1000084_c0_s195_use_e0_exclude_c0_s195 = ({{1{1'b0}}, arch_r4114} + 13'd8191);
wire [12:0] direct_out_b1000084_c0_s196_use_e0_exclude_c0_s196 = ({{1{1'b0}}, arch_r4116} + 13'd8191);
wire [12:0] direct_out_b1000084_c0_s197_use_e0_exclude_c0_s197 = ({{1{1'b0}}, arch_r4119} + 13'd8191);
wire [12:0] direct_out_b1000084_c0_s198_use_e0_exclude_c0_s198 = ({{1{1'b0}}, arch_r4120} + 13'd8191);
wire [12:0] direct_out_b1000084_c0_s199_use_e0_exclude_c0_s199 = ({{1{1'b0}}, arch_r4122} + 13'd8191);
assign initial_r4360_read = (blk1000086_r0_first ? 7'd0 : arch_r4360);
assign initial_r4355_read = (blk1000086_r0_first ? arch_r4134 : arch_r4355);
assign direct_out_b1000085_c0_s1_use_e0_exclude_c0_s1 = (initial_r4355_read + {{16{1'b0}}, arch_r4362});
assign initial_r4356_read = (blk1000086_r0_first ? arch_r4135 : arch_r4356);
wire [31:0] initial_r4357_read = (blk1000086_r0_first ? 32'd0 : arch_r4357);
assign initial_r4364_read = (blk1000087_r0_first ? initial_r4357_read : arch_r4364);
assign direct_out_b1000087_c0_s0_use_e0_exclude_c0_s0 = (initial_r4364_read - {{20{1'b0}}, arch_r4111});
assign direct_out_b1000087_c0_s1_use_e0_exclude_c0_s1 = (initial_r4364_read - {{20{1'b0}}, arch_r4109});
assign direct_out_b1000087_c0_s2_use_e0_exclude_c0_s2 = (initial_r4364_read - {{20{1'b0}}, arch_r4107});
assign direct_out_b1000087_c0_s3_use_e0_exclude_c0_s3 = (initial_r4364_read - {{20{1'b0}}, arch_r4105});
assign direct_out_b1000087_c0_s4_use_e0_exclude_c0_s4 = (initial_r4364_read - {{20{1'b0}}, arch_r4115});
assign direct_out_b1000087_c0_s5_use_e0_exclude_c0_s5 = (initial_r4364_read - {{20{1'b0}}, arch_r4113});
assign direct_out_b1000087_c0_s6_use_e0_exclude_c0_s6 = ({{20{1'b0}}, arch_r4111} - initial_r4364_read);
assign direct_out_b1000087_c0_s7_use_e0_exclude_c0_s7 = ({{20{1'b0}}, arch_r4109} - initial_r4364_read);
assign direct_out_b1000087_c0_s8_use_e0_exclude_c0_s8 = ({{20{1'b0}}, arch_r4107} - initial_r4364_read);
assign direct_out_b1000087_c0_s9_use_e0_exclude_c0_s9 = ({{20{1'b0}}, arch_r4105} - initial_r4364_read);
assign direct_out_b1000087_c0_s10_use_e0_exclude_c0_s10 = ({{20{1'b0}}, arch_r4115} - initial_r4364_read);
assign direct_out_b1000087_c0_s11_use_e0_exclude_c0_s11 = ({{20{1'b0}}, arch_r4113} - initial_r4364_read);
assign direct_out_b1000087_c0_s12_use_e0_exclude_c0_s12 = ($unsigned({{20{1'b0}}, arch_r4111}) < $unsigned(initial_r4364_read));
assign direct_out_b1000087_c0_s14_use_e0_exclude_c0_s14 = ($unsigned({{20{1'b0}}, arch_r4109}) < $unsigned(initial_r4364_read));
assign direct_out_b1000087_c0_s16_use_e0_exclude_c0_s16 = ($unsigned({{20{1'b0}}, arch_r4107}) < $unsigned(initial_r4364_read));
assign direct_out_b1000087_c0_s18_use_e0_exclude_c0_s18 = ($unsigned({{20{1'b0}}, arch_r4105}) < $unsigned(initial_r4364_read));
assign direct_out_b1000087_c0_s20_use_e0_exclude_c0_s20 = ($unsigned({{20{1'b0}}, arch_r4115}) < $unsigned(initial_r4364_read));
assign direct_out_b1000087_c0_s22_use_e0_exclude_c0_s22 = ($unsigned({{20{1'b0}}, arch_r4113}) < $unsigned(initial_r4364_read));
assign direct_out_b1000087_c0_s25_use_e0_exclude_c0_s25 = ($unsigned(initial_r4364_read) < $unsigned({{19{1'b0}}, arch_r4259}));
assign direct_out_b1000087_c0_s26_use_e0_exclude_c0_s26 = (!($unsigned(initial_r4364_read) < $unsigned({{20{1'b0}}, arch_r4129})));
assign direct_out_b1000087_c0_s40_use_e0_exclude_c0_s40 = (arch_r4254 & direct_out_b1000087_c0_s27_use_e0_exclude_c0_s27);
assign direct_out_b1000087_c0_s43_use_e0_exclude_c0_s43 = (arch_r4255 & direct_out_b1000087_c0_s27_use_e0_exclude_c0_s27);
assign direct_out_b1000087_c0_s46_use_e0_exclude_c0_s46 = (arch_r4256 & direct_out_b1000087_c0_s27_use_e0_exclude_c0_s27);
assign direct_out_b1000087_c0_s49_use_e0_exclude_c0_s49 = (arch_r4257 & direct_out_b1000087_c0_s27_use_e0_exclude_c0_s27);
assign direct_out_b1000087_c0_s52_use_e0_exclude_c0_s52 = (arch_r4240 & direct_out_b1000087_c0_s27_use_e0_exclude_c0_s27);
assign direct_out_b1000087_c0_s55_use_e0_exclude_c0_s55 = (arch_r4241 & direct_out_b1000087_c0_s27_use_e0_exclude_c0_s27);
assign direct_out_b1000087_c0_s83_use_e0_exclude_c0_s83 = (arch_r4234 & direct_out_b1000087_c0_s82_use_e0_exclude_c0_s82);
wire [31:0] initial_r4358_read = (blk1000086_r0_first ? 32'd0 : arch_r4358);
assign initial_r4365_read = (blk1000087_r0_first ? initial_r4358_read : arch_r4365);
assign direct_out_b1000087_c0_s93_use_e0_exclude_c0_s93 = ({{19{arch_r4330[12]}}, arch_r4330} - direct_out_b1000087_c0_s79_use_e0_exclude_c0_s79);
wire [31:0] direct_out_b1000087_c0_s94_use_e0_exclude_c0_s94 = (direct_out_b1000087_c0_s79_use_e0_exclude_c0_s79 + {{19{arch_r4330[12]}}, arch_r4330});
assign direct_out_b1000087_c0_s95_use_e0_exclude_c0_s95 = ({{19{arch_r4330[12]}}, arch_r4330} - direct_out_b1000087_c0_s78_use_e0_exclude_c0_s78);
wire [31:0] direct_out_b1000087_c0_s96_use_e0_exclude_c0_s96 = (direct_out_b1000087_c0_s78_use_e0_exclude_c0_s78 + {{19{arch_r4330[12]}}, arch_r4330});
assign direct_out_b1000087_c0_s97_use_e0_exclude_c0_s97 = ({{19{arch_r4329[12]}}, arch_r4329} - direct_out_b1000087_c0_s81_use_e0_exclude_c0_s81);
wire [31:0] direct_out_b1000087_c0_s98_use_e0_exclude_c0_s98 = (direct_out_b1000087_c0_s81_use_e0_exclude_c0_s81 + {{19{arch_r4329[12]}}, arch_r4329});
assign direct_out_b1000087_c0_s99_use_e0_exclude_c0_s99 = ({{19{arch_r4329[12]}}, arch_r4329} - direct_out_b1000087_c0_s80_use_e0_exclude_c0_s80);
wire [31:0] direct_out_b1000087_c0_s100_use_e0_exclude_c0_s100 = (direct_out_b1000087_c0_s80_use_e0_exclude_c0_s80 + {{19{arch_r4329[12]}}, arch_r4329});
assign direct_out_b1000087_c0_s101_use_e0_exclude_c0_s101 = ({{19{arch_r4333[12]}}, arch_r4333} - direct_out_b1000087_c0_s71_use_e0_exclude_c0_s71);
wire [31:0] direct_out_b1000087_c0_s102_use_e0_exclude_c0_s102 = (direct_out_b1000087_c0_s71_use_e0_exclude_c0_s71 + {{19{arch_r4333[12]}}, arch_r4333});
assign direct_out_b1000087_c0_s103_use_e0_exclude_c0_s103 = ({{19{arch_r4333[12]}}, arch_r4333} - direct_out_b1000087_c0_s70_use_e0_exclude_c0_s70);
wire [31:0] direct_out_b1000087_c0_s104_use_e0_exclude_c0_s104 = (direct_out_b1000087_c0_s70_use_e0_exclude_c0_s70 + {{19{arch_r4333[12]}}, arch_r4333});
assign direct_out_b1000087_c0_s105_use_e0_exclude_c0_s105 = ({{19{arch_r4334[12]}}, arch_r4334} - direct_out_b1000087_c0_s73_use_e0_exclude_c0_s73);
wire [31:0] direct_out_b1000087_c0_s106_use_e0_exclude_c0_s106 = (direct_out_b1000087_c0_s73_use_e0_exclude_c0_s73 + {{19{arch_r4334[12]}}, arch_r4334});
assign direct_out_b1000087_c0_s107_use_e0_exclude_c0_s107 = ({{19{arch_r4334[12]}}, arch_r4334} - direct_out_b1000087_c0_s72_use_e0_exclude_c0_s72);
wire [31:0] direct_out_b1000087_c0_s108_use_e0_exclude_c0_s108 = (direct_out_b1000087_c0_s72_use_e0_exclude_c0_s72 + {{19{arch_r4334[12]}}, arch_r4334});
assign direct_out_b1000087_c0_s109_use_e0_exclude_c0_s109 = ({{19{arch_r4335[12]}}, arch_r4335} - direct_out_b1000087_c0_s75_use_e0_exclude_c0_s75);
wire [31:0] direct_out_b1000087_c0_s110_use_e0_exclude_c0_s110 = (direct_out_b1000087_c0_s75_use_e0_exclude_c0_s75 + {{19{arch_r4335[12]}}, arch_r4335});
assign direct_out_b1000087_c0_s111_use_e0_exclude_c0_s111 = ({{19{arch_r4335[12]}}, arch_r4335} - direct_out_b1000087_c0_s74_use_e0_exclude_c0_s74);
wire [31:0] direct_out_b1000087_c0_s112_use_e0_exclude_c0_s112 = (direct_out_b1000087_c0_s74_use_e0_exclude_c0_s74 + {{19{arch_r4335[12]}}, arch_r4335});
assign direct_out_b1000087_c0_s113_use_e0_exclude_c0_s113 = ({{19{arch_r4336[12]}}, arch_r4336} - direct_out_b1000087_c0_s77_use_e0_exclude_c0_s77);
wire [31:0] direct_out_b1000087_c0_s114_use_e0_exclude_c0_s114 = (direct_out_b1000087_c0_s77_use_e0_exclude_c0_s77 + {{19{arch_r4336[12]}}, arch_r4336});
assign direct_out_b1000087_c0_s115_use_e0_exclude_c0_s115 = ({{19{arch_r4336[12]}}, arch_r4336} - direct_out_b1000087_c0_s76_use_e0_exclude_c0_s76);
wire [31:0] direct_out_b1000087_c0_s116_use_e0_exclude_c0_s116 = (direct_out_b1000087_c0_s76_use_e0_exclude_c0_s76 + {{19{arch_r4336[12]}}, arch_r4336});
assign direct_out_b1000087_c0_s119_use_e0_exclude_c0_s119 = ($unsigned(initial_r4364_read) == $unsigned({{19{1'b0}}, arch_r4274}));
assign direct_out_b1000087_c0_s121_use_e0_exclude_c0_s121 = ($unsigned(initial_r4364_read) == $unsigned({{19{1'b0}}, arch_r4273}));
assign direct_out_b1000087_c0_s123_use_e0_exclude_c0_s123 = ($unsigned(initial_r4364_read) == $unsigned({{19{1'b0}}, arch_r4275}));
assign direct_out_b1000087_c0_s124_use_e0_exclude_c0_s124 = ($unsigned(initial_r4364_read) == $unsigned({{19{1'b0}}, arch_r4278}));
assign direct_out_b1000087_c0_s125_use_e0_exclude_c0_s125 = ($unsigned(initial_r4364_read) == $unsigned({{19{1'b0}}, arch_r4277}));
assign direct_out_b1000087_c0_s127_use_e0_exclude_c0_s127 = ($unsigned(initial_r4364_read) == $unsigned({{19{1'b0}}, arch_r4279}));
assign direct_out_b1000087_c0_s132_use_e0_exclude_c0_s132 = ($unsigned(initial_r4364_read) == $unsigned({{19{1'b0}}, arch_r4276}));
assign direct_out_b1000087_c0_s135_use_e0_exclude_c0_s135 = ($unsigned(initial_r4364_read) == $unsigned({{19{1'b0}}, arch_r4283}));
assign direct_out_b1000087_c0_s137_use_e0_exclude_c0_s137 = ($unsigned(initial_r4364_read) == $unsigned({{20{1'b0}}, arch_r4117}));
assign direct_out_b1000087_c0_s138_use_e0_exclude_c0_s138 = ($unsigned(initial_r4364_read) == $unsigned({{20{1'b0}}, arch_r4118}));
assign direct_out_b1000087_c0_s143_use_e0_exclude_c0_s143 = (!($unsigned({{19{1'b0}}, arch_r4282}) < $unsigned(initial_r4364_read)));
wire [31:0] initial_r4359_read = (blk1000086_r0_first ? 32'd0 : arch_r4359);
assign initial_r4366_read = (blk1000087_r0_first ? initial_r4359_read : arch_r4366);
assign direct_out_b1000087_c0_s149_use_e0_exclude_c0_s149 = ($unsigned(initial_r4364_read) == $unsigned({{20{1'b0}}, arch_r4121}));
assign direct_out_b1000087_c0_s151_use_e0_exclude_c0_s151 = (arch_r4260 & direct_out_b1000087_c0_s136_use_e0_exclude_c0_s136);
assign direct_out_b1000087_c0_s154_use_e0_exclude_c0_s154 = (initial_r4364_read - {{20{1'b0}}, arch_r4129});
wire direct_out_b1000087_c0_s155_use_e0_exclude_c0_s155 = ($unsigned({{16{1'b0}}, direct_out_b1000087_c0_s87_use_e0_exclude_c0_s87}) < $unsigned({{24{1'b0}}, arch_r4285}));
assign direct_out_b1000087_c0_s162_use_e0_exclude_c0_s162 = (direct_out_b1000087_c0_s155_use_e0_exclude_c0_s155 ? direct_out_b1000087_c0_s87_use_e0_exclude_c0_s87[7:0] : arch_r4285);
assign direct_out_b1000087_c0_s163_use_e0_exclude_c0_s163 = ($unsigned(initial_r4364_read) == $unsigned({{19{1'b0}}, arch_r4259}));
assign direct_out_b1000087_c0_s164_use_e0_exclude_c0_s164 = ($unsigned(initial_r4364_read) == $unsigned({{19{arch_r4280[12]}}, arch_r4280}));
assign direct_out_b1000087_c0_s166_use_e0_exclude_c0_s166 = (!($unsigned(initial_r4364_read) < $unsigned({{19{1'b0}}, arch_r4281})));
wire direct_out_b1000087_c0_s169_use_e0_exclude_c0_s169 = (arch_r4234 & direct_out_b1000087_c0_s152_use_e0_exclude_c0_s152);
wire direct_out_b1000087_c0_s170_use_e0_exclude_c0_s170 = (arch_r4234 & direct_out_b1000087_c0_s148_use_e0_exclude_c0_s148);
wire direct_out_b1000087_c0_s171_use_e0_exclude_c0_s171 = ($unsigned({{2{1'b0}}, direct_out_b1000087_c0_s85_use_e0_exclude_c0_s85}) < $unsigned(arch_r4137));
assign direct_out_b1000087_c0_s172_use_e0_exclude_c0_s172 = ({{1{1'b0}}, direct_out_b1000087_c0_s85_use_e0_exclude_c0_s85} + {{25{1'b0}}, arch_r4138});
wire direct_out_b1000087_c0_s175_use_e0_exclude_c0_s175 = (arch_r4238 & direct_out_b1000087_c0_s150_use_e0_exclude_c0_s150);
wire [31:0] direct_out_b1000087_c0_s176_use_e0_exclude_c0_s176 = ({{20{1'b0}}, arch_r4112} - direct_out_b1000087_c0_s70_use_e0_exclude_c0_s70);
wire [31:0] direct_out_b1000087_c0_s177_use_e0_exclude_c0_s177 = (direct_out_b1000087_c0_s70_use_e0_exclude_c0_s70 + {{20{1'b0}}, arch_r4112});
wire [31:0] direct_out_b1000087_c0_s178_use_e0_exclude_c0_s178 = ({{20{1'b0}}, arch_r4112} - direct_out_b1000087_c0_s71_use_e0_exclude_c0_s71);
wire [31:0] direct_out_b1000087_c0_s179_use_e0_exclude_c0_s179 = (direct_out_b1000087_c0_s71_use_e0_exclude_c0_s71 + {{20{1'b0}}, arch_r4112});
wire [31:0] direct_out_b1000087_c0_s180_use_e0_exclude_c0_s180 = ({{20{1'b0}}, arch_r4110} - direct_out_b1000087_c0_s72_use_e0_exclude_c0_s72);
wire [31:0] direct_out_b1000087_c0_s181_use_e0_exclude_c0_s181 = (direct_out_b1000087_c0_s72_use_e0_exclude_c0_s72 + {{20{1'b0}}, arch_r4110});
wire [31:0] direct_out_b1000087_c0_s182_use_e0_exclude_c0_s182 = ({{20{1'b0}}, arch_r4110} - direct_out_b1000087_c0_s73_use_e0_exclude_c0_s73);
wire [31:0] direct_out_b1000087_c0_s183_use_e0_exclude_c0_s183 = (direct_out_b1000087_c0_s73_use_e0_exclude_c0_s73 + {{20{1'b0}}, arch_r4110});
wire [31:0] direct_out_b1000087_c0_s184_use_e0_exclude_c0_s184 = ({{20{1'b0}}, arch_r4108} - direct_out_b1000087_c0_s74_use_e0_exclude_c0_s74);
wire [31:0] direct_out_b1000087_c0_s185_use_e0_exclude_c0_s185 = (direct_out_b1000087_c0_s74_use_e0_exclude_c0_s74 + {{20{1'b0}}, arch_r4108});
wire [31:0] direct_out_b1000087_c0_s186_use_e0_exclude_c0_s186 = ({{20{1'b0}}, arch_r4108} - direct_out_b1000087_c0_s75_use_e0_exclude_c0_s75);
wire [31:0] direct_out_b1000087_c0_s187_use_e0_exclude_c0_s187 = (direct_out_b1000087_c0_s75_use_e0_exclude_c0_s75 + {{20{1'b0}}, arch_r4108});
wire [31:0] direct_out_b1000087_c0_s188_use_e0_exclude_c0_s188 = ({{20{1'b0}}, arch_r4106} - direct_out_b1000087_c0_s76_use_e0_exclude_c0_s76);
wire [31:0] direct_out_b1000087_c0_s189_use_e0_exclude_c0_s189 = (direct_out_b1000087_c0_s76_use_e0_exclude_c0_s76 + {{20{1'b0}}, arch_r4106});
wire [31:0] direct_out_b1000087_c0_s190_use_e0_exclude_c0_s190 = ({{20{1'b0}}, arch_r4106} - direct_out_b1000087_c0_s77_use_e0_exclude_c0_s77);
wire [31:0] direct_out_b1000087_c0_s191_use_e0_exclude_c0_s191 = (direct_out_b1000087_c0_s77_use_e0_exclude_c0_s77 + {{20{1'b0}}, arch_r4106});
wire [31:0] direct_out_b1000087_c0_s192_use_e0_exclude_c0_s192 = ({{20{1'b0}}, arch_r4116} - direct_out_b1000087_c0_s78_use_e0_exclude_c0_s78);
wire [31:0] direct_out_b1000087_c0_s193_use_e0_exclude_c0_s193 = (direct_out_b1000087_c0_s78_use_e0_exclude_c0_s78 + {{20{1'b0}}, arch_r4116});
wire [31:0] direct_out_b1000087_c0_s194_use_e0_exclude_c0_s194 = ({{20{1'b0}}, arch_r4116} - direct_out_b1000087_c0_s79_use_e0_exclude_c0_s79);
wire [31:0] direct_out_b1000087_c0_s195_use_e0_exclude_c0_s195 = (direct_out_b1000087_c0_s79_use_e0_exclude_c0_s79 + {{20{1'b0}}, arch_r4116});
wire [31:0] direct_out_b1000087_c0_s196_use_e0_exclude_c0_s196 = ({{20{1'b0}}, arch_r4114} - direct_out_b1000087_c0_s80_use_e0_exclude_c0_s80);
wire [31:0] direct_out_b1000087_c0_s197_use_e0_exclude_c0_s197 = (direct_out_b1000087_c0_s80_use_e0_exclude_c0_s80 + {{20{1'b0}}, arch_r4114});
wire [31:0] direct_out_b1000087_c0_s198_use_e0_exclude_c0_s198 = ({{20{1'b0}}, arch_r4114} - direct_out_b1000087_c0_s81_use_e0_exclude_c0_s81);
wire [31:0] direct_out_b1000087_c0_s199_use_e0_exclude_c0_s199 = (direct_out_b1000087_c0_s81_use_e0_exclude_c0_s81 + {{20{1'b0}}, arch_r4114});
wire direct_out_b1000087_c0_s207_use_e0_exclude_c0_s207 = (arch_r4238 & direct_out_b1000087_c0_s153_use_e0_exclude_c0_s153);
wire direct_out_b1000087_c0_s208_use_e0_exclude_c0_s208 = (arch_r4237 & direct_out_b1000087_c0_s153_use_e0_exclude_c0_s153);
wire direct_out_b1000087_c0_s209_use_e0_exclude_c0_s209 = (arch_r4237 & direct_out_b1000087_c0_s141_use_e0_exclude_c0_s141);
wire direct_out_b1000087_c0_s210_use_e0_exclude_c0_s210 = (arch_r4240 & direct_out_b1000087_c0_s153_use_e0_exclude_c0_s153);
wire direct_out_b1000087_c0_s211_use_e0_exclude_c0_s211 = (arch_r4241 & direct_out_b1000087_c0_s153_use_e0_exclude_c0_s153);
assign initial_r4367_read = (blk1000087_r0_first ? 31'd0 : arch_r4367);
wire direct_out_b1000087_c0_s232_use_e0_exclude_c0_s232 = ($unsigned({{1{1'b0}}, initial_r4367_read}) == $unsigned({{28{1'b0}}, arch_r4363}));
assign captured_output_b87_child0_out1_e1_w5 = (operator0_body_operator0_event1_s0 ? rr_f2_i0_out_scalar_1 : arch_r4846);
wire captured_output_b87_child0_out0_e1_w1 = (operator0_body_operator0_event1_s0 ? rr_f2_i0_out_scalar_0 : arch_r4427);
wire [15:0] direct_out_b1000087_c1_s1_use_e1_exclude_c1_s1 = (captured_output_b87_child0_out0_e1_w1 ? bank_2_p1_rdata : 16'd0);
wire [15:0] direct_out_b1000087_c1_s3_use_e1_exclude_c1_s3 = (captured_output_b87_child0_out0_e1_w1 ? bank_6_p1_rdata : 16'd0);
wire [31:0] direct_out_b1000087_c1_s4_use_e1_exclude_c1_s4 = (lreg_b1000087_c0_s94_94 + 32'd1);
wire [31:0] direct_out_b1000087_c1_s5_use_e1_exclude_c1_s5 = (lreg_b1000087_c0_s96_96 + 32'd1);
wire [31:0] direct_out_b1000087_c1_s6_use_e1_exclude_c1_s6 = (lreg_b1000087_c0_s98_98 + 32'd1);
wire [31:0] direct_out_b1000087_c1_s7_use_e1_exclude_c1_s7 = (lreg_b1000087_c0_s100_100 + 32'd1);
wire [31:0] direct_out_b1000087_c1_s8_use_e1_exclude_c1_s8 = (lreg_b1000087_c0_s102_102 + 32'd1);
wire [31:0] direct_out_b1000087_c1_s9_use_e1_exclude_c1_s9 = (lreg_b1000087_c0_s104_104 + 32'd1);
wire [31:0] direct_out_b1000087_c1_s10_use_e1_exclude_c1_s10 = (lreg_b1000087_c0_s106_106 + 32'd1);
wire [31:0] direct_out_b1000087_c1_s11_use_e1_exclude_c1_s11 = (lreg_b1000087_c0_s108_108 + 32'd1);
wire [31:0] direct_out_b1000087_c1_s12_use_e1_exclude_c1_s12 = (lreg_b1000087_c0_s110_110 + 32'd1);
wire [31:0] direct_out_b1000087_c1_s13_use_e1_exclude_c1_s13 = (lreg_b1000087_c0_s112_112 + 32'd1);
wire [31:0] direct_out_b1000087_c1_s14_use_e1_exclude_c1_s14 = (lreg_b1000087_c0_s114_114 + 32'd1);
wire [31:0] direct_out_b1000087_c1_s15_use_e1_exclude_c1_s15 = (lreg_b1000087_c0_s116_116 + 32'd1);
wire blk1000088_admission_last_token = (blk1000088_r0_admit & blk1000088_admission_last_use_e0);
assign blk1000088_r0_preparation = (blk1000088_r0_live & blk1000088_r0_pending_q);
assign blk1000088_r0_admit = ((blk1000088_r0_live & blk1000088_r0_pending_q) & stream_pin_endpoint2_available);
wire [15:0] direct_out_b1000088_c0_s0_use_e0_exclude_c0_s0 = (pipeline_b88_v4469_g0_read_e0_w32s >> 16);
assign direct_out_b1000088_c0_s1_use_e0_exclude_c0_s1 = (pipeline_b88_v4469_g0_read_e0_w32s + arch_r4125);
assign direct_out_b1000088_c0_s3_use_e0_exclude_c0_s3 = (arch_r4350 + {{3{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s4_use_e0_exclude_c0_s4 = (arch_r4346 + {{3{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s5_use_e0_exclude_c0_s5 = (arch_r4351 + {{3{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s6_use_e0_exclude_c0_s6 = (arch_r4345 + {{3{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s7_use_e0_exclude_c0_s7 = (arch_r4348 + {{3{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s8_use_e0_exclude_c0_s8 = (arch_r4349 + {{3{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s9_use_e0_exclude_c0_s9 = (arch_r4347 + {{3{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
wire direct_out_b1000088_c0_s10_use_e0_exclude_c0_s10 = ($unsigned({{16{1'b0}}, direct_out_b1000088_c0_s0_use_e0_exclude_c0_s0}) < $unsigned({{23{1'b0}}, arch_r4290}));
wire direct_out_b1000088_c0_s11_use_e0_exclude_c0_s11 = ($unsigned({{16{1'b0}}, direct_out_b1000088_c0_s2_use_e0_exclude_c0_s2}) < $unsigned({{23{1'b0}}, arch_r4290}));
assign direct_out_b1000088_c0_s12_use_e0_exclude_c0_s12 = (direct_out_b1000088_c0_s10_use_e0_exclude_c0_s10 ? direct_out_b1000088_c0_s0_use_e0_exclude_c0_s0[8:0] : arch_r4290);
assign direct_out_b1000088_c0_s13_use_e0_exclude_c0_s13 = (direct_out_b1000088_c0_s11_use_e0_exclude_c0_s11 ? direct_out_b1000088_c0_s2_use_e0_exclude_c0_s2[8:0] : arch_r4290);
assign direct_out_b1000088_c0_s16_use_e0_exclude_c0_s16 = (pipeline_b88_v4465_g0_read_e0_w11u + 11'd1);
assign direct_out_b1000088_c0_s19_use_e0_exclude_c0_s19 = (arch_r4342 + {{3{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
wire direct_out_b1000088_c0_s20_use_e0_exclude_c0_s20 = (arch_r4291 | direct_out_b1000088_c0_s17_use_e0_exclude_c0_s17);
wire direct_out_b1000088_c0_s21_use_e0_exclude_c0_s21 = (arch_r4291 | direct_out_b1000088_c0_s18_use_e0_exclude_c0_s18);
wire [31:0] direct_out_b1000088_c0_s22_use_e0_exclude_c0_s22 = (pipeline_b88_v4467_g0_read_e0_w32s + 32'd1);
assign direct_out_b1000088_c0_s27_use_e0_exclude_c0_s27 = (arch_r4331 + {{3{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s30_use_e0_exclude_c0_s30 = ($unsigned({{19{1'b0}}, arch_r4271}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s31_use_e0_exclude_c0_s31 = ($unsigned({{19{1'b0}}, arch_r4272}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s33_use_e0_exclude_c0_s33 = ($unsigned({{19{1'b0}}, arch_r4269}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s34_use_e0_exclude_c0_s34 = ($unsigned({{19{1'b0}}, arch_r4268}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s41_use_e0_exclude_c0_s41 = ($unsigned({{19{1'b0}}, arch_r4270}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s43_use_e0_exclude_c0_s43 = ($unsigned({{19{1'b0}}, arch_r4262}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s44_use_e0_exclude_c0_s44 = ($unsigned({{19{1'b0}}, arch_r4263}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s46_use_e0_exclude_c0_s46 = ($unsigned({{16{1'b0}}, arch_r4264}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
wire direct_out_b1000088_c0_s48_use_e0_exclude_c0_s48 = ($unsigned({{16{1'b0}}, arch_r4265}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s49_use_e0_exclude_c0_s49 = ($unsigned({{16{1'b0}}, arch_r4344}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
wire direct_out_b1000088_c0_s51_use_e0_exclude_c0_s51 = ($unsigned({{16{1'b0}}, arch_r4343}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s52_use_e0_exclude_c0_s52 = (arch_r4374 | direct_out_b1000088_c0_s48_use_e0_exclude_c0_s48);
assign direct_out_b1000088_c0_s53_use_e0_exclude_c0_s53 = (arch_r4374 | direct_out_b1000088_c0_s51_use_e0_exclude_c0_s51);
assign direct_out_b1000088_c0_s58_use_e0_exclude_c0_s58 = (!($unsigned({{21{1'b0}}, direct_out_b1000088_c0_s16_use_e0_exclude_c0_s16}) < $unsigned({{19{1'b0}}, arch_r4292})));
assign direct_out_b1000088_c0_s61_use_e0_exclude_c0_s61 = (!($unsigned({{19{1'b0}}, arch_r4293}) < $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u})));
assign direct_out_b1000088_c0_s63_use_e0_exclude_c0_s63 = (!($unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}) < $unsigned({{19{1'b0}}, arch_r4292})));
assign direct_out_b1000088_c0_s65_use_e0_exclude_c0_s65 = ($unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}) < $unsigned({{19{1'b0}}, arch_r4293}));
wire direct_out_b1000088_c0_s67_use_e0_exclude_c0_s67 = ($unsigned(direct_out_b1000088_c0_s22_use_e0_exclude_c0_s22) == $unsigned({{26{1'b0}}, arch_r4267}));
wire direct_out_b1000088_c0_s68_use_e0_exclude_c0_s68 = ($unsigned({{19{1'b0}}, arch_r4266}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s69_use_e0_exclude_c0_s69 = ($unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}) < $unsigned({{19{1'b0}}, arch_r4258}));
assign direct_out_b1000088_c0_s70_use_e0_exclude_c0_s70 = (!($unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}) < $unsigned({{20{1'b0}}, arch_r4130})));
wire direct_out_b1000088_c0_s72_use_e0_exclude_c0_s72 = (arch_r4375 | direct_out_b1000088_c0_s68_use_e0_exclude_c0_s68);
wire direct_out_b1000088_c0_s73_use_e0_exclude_c0_s73 = (arch_r4375 | direct_out_b1000088_c0_s62_use_e0_exclude_c0_s62);
wire direct_out_b1000088_c0_s74_use_e0_exclude_c0_s74 = (!(|pipeline_b88_v4467_g0_read_e0_w32s));
assign direct_out_b1000088_c0_s75_use_e0_exclude_c0_s75 = (arch_r4378 & direct_out_b1000088_c0_s64_use_e0_exclude_c0_s64);
assign direct_out_b1000088_c0_s76_use_e0_exclude_c0_s76 = (arch_r4378 & direct_out_b1000088_c0_s66_use_e0_exclude_c0_s66);
assign direct_out_b1000088_c0_s77_use_e0_exclude_c0_s77 = (arch_r4376 & direct_out_b1000088_c0_s74_use_e0_exclude_c0_s74);
assign direct_out_b1000088_c0_s78_use_e0_exclude_c0_s78 = (arch_r4376 & direct_out_b1000088_c0_s67_use_e0_exclude_c0_s67);
wire direct_out_b1000088_c0_s81_use_e0_exclude_c0_s81 = (arch_r4371 & direct_out_b1000088_c0_s71_use_e0_exclude_c0_s71);
assign direct_out_b1000088_c0_s84_use_e0_exclude_c0_s84 = (pipeline_b88_v4470_g0_read_e0_w32s + arch_r4126);
wire direct_out_b1000088_c0_s85_use_e0_exclude_c0_s85 = (arch_r4377 & direct_out_b1000088_c0_s71_use_e0_exclude_c0_s71);
wire direct_out_b1000088_c0_s86_use_e0_exclude_c0_s86 = (arch_r4235 & direct_out_b1000088_c0_s81_use_e0_exclude_c0_s81);
assign direct_out_b1000088_c0_s87_use_e0_exclude_c0_s87 = (arch_r4330 + {{2{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
wire direct_out_b1000088_c0_s89_use_e0_exclude_c0_s89 = (!($unsigned({{21{1'b0}}, direct_out_b1000088_c0_s16_use_e0_exclude_c0_s16}) < $unsigned({{19{arch_r4294[12]}}, arch_r4294})));
assign direct_out_b1000088_c0_s90_use_e0_exclude_c0_s90 = (arch_r4329 + {{2{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s91_use_e0_exclude_c0_s91 = ($unsigned({{19{1'b0}}, arch_r4258}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
wire direct_out_b1000088_c0_s92_use_e0_exclude_c0_s92 = (!($unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}) < $unsigned({{19{arch_r4294[12]}}, arch_r4294})));
assign direct_out_b1000088_c0_s93_use_e0_exclude_c0_s93 = ($unsigned({{19{arch_r4294[12]}}, arch_r4294}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s95_use_e0_exclude_c0_s95 = ($unsigned({{19{arch_r4332[12]}}, arch_r4332}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
wire direct_out_b1000088_c0_s97_use_e0_exclude_c0_s97 = (arch_r4380 & direct_out_b1000088_c0_s71_use_e0_exclude_c0_s71);
assign direct_out_b1000088_c0_s98_use_e0_exclude_c0_s98 = (arch_r4381 & direct_out_b1000088_c0_s92_use_e0_exclude_c0_s92);
assign direct_out_b1000088_c0_s99_use_e0_exclude_c0_s99 = (arch_r4381 & direct_out_b1000088_c0_s89_use_e0_exclude_c0_s89);
assign direct_out_b1000088_c0_s100_use_e0_exclude_c0_s100 = (arch_r4372 & direct_out_b1000088_c0_s92_use_e0_exclude_c0_s92);
assign direct_out_b1000088_c0_s101_use_e0_exclude_c0_s101 = (arch_r4372 & direct_out_b1000088_c0_s89_use_e0_exclude_c0_s89);
wire direct_out_b1000088_c0_s104_use_e0_exclude_c0_s104 = (arch_r4382 & direct_out_b1000088_c0_s71_use_e0_exclude_c0_s71);
assign direct_out_b1000088_c0_s105_use_e0_exclude_c0_s105 = (!($unsigned({{19{1'b0}}, arch_r4258}) < $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u})));
assign direct_out_b1000088_c0_s108_use_e0_exclude_c0_s108 = (pipeline_b88_v4466_g0_read_e0_w2u & 2'd2);
assign direct_out_b1000088_c0_s109_use_e0_exclude_c0_s109 = (arch_r4380 & direct_out_b1000088_c0_s94_use_e0_exclude_c0_s94);
assign direct_out_b1000088_c0_s110_use_e0_exclude_c0_s110 = (arch_r4380 & direct_out_b1000088_c0_s96_use_e0_exclude_c0_s96);
assign direct_out_b1000088_c0_s111_use_e0_exclude_c0_s111 = (arch_r4371 & direct_out_b1000088_c0_s94_use_e0_exclude_c0_s94);
assign direct_out_b1000088_c0_s112_use_e0_exclude_c0_s112 = (arch_r4371 & direct_out_b1000088_c0_s96_use_e0_exclude_c0_s96);
wire direct_out_b1000088_c0_s117_use_e0_exclude_c0_s117 = (arch_r4383 & direct_out_b1000088_c0_s104_use_e0_exclude_c0_s104);
assign direct_out_b1000088_c0_s120_use_e0_exclude_c0_s120 = (arch_r4431 & direct_out_b1000088_c0_s81_use_e0_exclude_c0_s81);
assign direct_out_b1000088_c0_s121_use_e0_exclude_c0_s121 = ($unsigned({{20{1'b0}}, arch_r4122}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s123_use_e0_exclude_c0_s123 = ($unsigned({{19{arch_r4341[12]}}, arch_r4341}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s127_use_e0_exclude_c0_s127 = (arch_r4385 & direct_out_b1000088_c0_s71_use_e0_exclude_c0_s71);
wire direct_out_b1000088_c0_s130_use_e0_exclude_c0_s130 = ($unsigned(pipeline_b88_v4470_g0_read_e0_w32s) < $unsigned(32'd100663295));
assign direct_out_b1000088_c0_s131_use_e0_exclude_c0_s131 = ($unsigned({{20{1'b0}}, arch_r4119}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s132_use_e0_exclude_c0_s132 = ($unsigned({{19{arch_r4339[12]}}, arch_r4339}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s133_use_e0_exclude_c0_s133 = ($unsigned({{20{1'b0}}, arch_r4120}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s135_use_e0_exclude_c0_s135 = ($unsigned({{19{arch_r4340[12]}}, arch_r4340}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s137_use_e0_exclude_c0_s137 = (arch_r4432 & direct_out_b1000088_c0_s81_use_e0_exclude_c0_s81);
assign direct_out_b1000088_c0_s138_use_e0_exclude_c0_s138 = (arch_r4433 & direct_out_b1000088_c0_s71_use_e0_exclude_c0_s71);
assign direct_out_b1000088_c0_s139_use_e0_exclude_c0_s139 = (direct_out_b1000088_c0_s130_use_e0_exclude_c0_s130 ? pipeline_b88_v4470_g0_read_e0_w27s : 27'd100663295);
assign direct_out_b1000088_c0_s147_use_e0_exclude_c0_s147 = (arch_r4434 & direct_out_b1000088_c0_s81_use_e0_exclude_c0_s81);
assign direct_out_b1000088_c0_s150_use_e0_exclude_c0_s150 = ($unsigned({{19{arch_r4338[12]}}, arch_r4338}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s152_use_e0_exclude_c0_s152 = (arch_r4435 & direct_out_b1000088_c0_s81_use_e0_exclude_c0_s81);
assign direct_out_b1000088_c0_s155_use_e0_exclude_c0_s155 = ($unsigned({{19{arch_r4337[12]}}, arch_r4337}) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s161_use_e0_exclude_c0_s161 = (pipeline_b88_v4465_g0_read_e0_w3u & 3'd6);
assign direct_out_b1000088_c0_s162_use_e0_exclude_c0_s162 = (pipeline_b88_v4465_g0_read_e0_w4u & 4'd14);
wire direct_out_b1000088_c0_s163_use_e0_exclude_c0_s163 = (arch_r4249 & direct_out_b1000088_c0_s81_use_e0_exclude_c0_s81);
wire direct_out_b1000088_c0_s174_use_e0_exclude_c0_s174 = (arch_r4299 | direct_out_b1000088_c0_s164_use_e0_exclude_c0_s164);
wire direct_out_b1000088_c0_s175_use_e0_exclude_c0_s175 = (arch_r4300 ? direct_out_b1000088_c0_s172_use_e0_exclude_c0_s172 : direct_out_b1000088_c0_s174_use_e0_exclude_c0_s174);
wire direct_out_b1000088_c0_s176_use_e0_exclude_c0_s176 = (arch_r4299 | direct_out_b1000088_c0_s166_use_e0_exclude_c0_s166);
wire direct_out_b1000088_c0_s177_use_e0_exclude_c0_s177 = (arch_r4300 ? direct_out_b1000088_c0_s173_use_e0_exclude_c0_s173 : direct_out_b1000088_c0_s176_use_e0_exclude_c0_s176);
wire direct_out_b1000088_c0_s178_use_e0_exclude_c0_s178 = (arch_r4301 ? direct_out_b1000088_c0_s170_use_e0_exclude_c0_s170 : direct_out_b1000088_c0_s175_use_e0_exclude_c0_s175);
wire direct_out_b1000088_c0_s179_use_e0_exclude_c0_s179 = (arch_r4301 ? direct_out_b1000088_c0_s171_use_e0_exclude_c0_s171 : direct_out_b1000088_c0_s177_use_e0_exclude_c0_s177);
wire direct_out_b1000088_c0_s180_use_e0_exclude_c0_s180 = (arch_r4248 & direct_out_b1000088_c0_s81_use_e0_exclude_c0_s81);
wire direct_out_b1000088_c0_s181_use_e0_exclude_c0_s181 = (arch_r4306 | direct_out_b1000088_c0_s164_use_e0_exclude_c0_s164);
wire direct_out_b1000088_c0_s182_use_e0_exclude_c0_s182 = (arch_r4307 ? direct_out_b1000088_c0_s172_use_e0_exclude_c0_s172 : direct_out_b1000088_c0_s181_use_e0_exclude_c0_s181);
wire direct_out_b1000088_c0_s183_use_e0_exclude_c0_s183 = (arch_r4306 | direct_out_b1000088_c0_s166_use_e0_exclude_c0_s166);
wire direct_out_b1000088_c0_s184_use_e0_exclude_c0_s184 = (arch_r4307 ? direct_out_b1000088_c0_s173_use_e0_exclude_c0_s173 : direct_out_b1000088_c0_s183_use_e0_exclude_c0_s183);
wire direct_out_b1000088_c0_s185_use_e0_exclude_c0_s185 = (arch_r4308 ? direct_out_b1000088_c0_s170_use_e0_exclude_c0_s170 : direct_out_b1000088_c0_s182_use_e0_exclude_c0_s182);
wire direct_out_b1000088_c0_s186_use_e0_exclude_c0_s186 = (arch_r4308 ? direct_out_b1000088_c0_s171_use_e0_exclude_c0_s171 : direct_out_b1000088_c0_s184_use_e0_exclude_c0_s184);
wire direct_out_b1000088_c0_s187_use_e0_exclude_c0_s187 = (arch_r4247 & direct_out_b1000088_c0_s81_use_e0_exclude_c0_s81);
wire direct_out_b1000088_c0_s188_use_e0_exclude_c0_s188 = (arch_r4313 | direct_out_b1000088_c0_s164_use_e0_exclude_c0_s164);
wire direct_out_b1000088_c0_s189_use_e0_exclude_c0_s189 = (arch_r4314 ? direct_out_b1000088_c0_s172_use_e0_exclude_c0_s172 : direct_out_b1000088_c0_s188_use_e0_exclude_c0_s188);
wire direct_out_b1000088_c0_s190_use_e0_exclude_c0_s190 = (arch_r4313 | direct_out_b1000088_c0_s166_use_e0_exclude_c0_s166);
wire direct_out_b1000088_c0_s191_use_e0_exclude_c0_s191 = (arch_r4314 ? direct_out_b1000088_c0_s173_use_e0_exclude_c0_s173 : direct_out_b1000088_c0_s190_use_e0_exclude_c0_s190);
wire direct_out_b1000088_c0_s192_use_e0_exclude_c0_s192 = (arch_r4315 ? direct_out_b1000088_c0_s170_use_e0_exclude_c0_s170 : direct_out_b1000088_c0_s189_use_e0_exclude_c0_s189);
wire direct_out_b1000088_c0_s193_use_e0_exclude_c0_s193 = (arch_r4315 ? direct_out_b1000088_c0_s171_use_e0_exclude_c0_s171 : direct_out_b1000088_c0_s191_use_e0_exclude_c0_s191);
wire [10:0] direct_out_b1000088_c0_s194_use_e0_exclude_c0_s194 = (pipeline_b88_v4465_g0_read_e0_w11u + 11'd2);
assign direct_out_b1000088_c0_s195_use_e0_exclude_c0_s195 = (arch_r4457 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s196_use_e0_exclude_c0_s196 = (arch_r4458 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s197_use_e0_exclude_c0_s197 = (arch_r4459 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s198_use_e0_exclude_c0_s198 = (arch_r4463 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s199_use_e0_exclude_c0_s199 = (arch_r4453 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s200_use_e0_exclude_c0_s200 = (arch_r4460 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s201_use_e0_exclude_c0_s201 = (arch_r4464 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s202_use_e0_exclude_c0_s202 = (arch_r4454 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s203_use_e0_exclude_c0_s203 = (arch_r4461 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s204_use_e0_exclude_c0_s204 = (arch_r4455 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s205_use_e0_exclude_c0_s205 = (arch_r4462 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s206_use_e0_exclude_c0_s206 = (arch_r4456 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
wire direct_out_b1000088_c0_s207_use_e0_exclude_c0_s207 = (arch_r4246 & direct_out_b1000088_c0_s81_use_e0_exclude_c0_s81);
assign direct_out_b1000088_c0_s208_use_e0_exclude_c0_s208 = (arch_r4449 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
wire direct_out_b1000088_c0_s209_use_e0_exclude_c0_s209 = (arch_r4320 | direct_out_b1000088_c0_s164_use_e0_exclude_c0_s164);
wire direct_out_b1000088_c0_s210_use_e0_exclude_c0_s210 = (arch_r4321 ? direct_out_b1000088_c0_s172_use_e0_exclude_c0_s172 : direct_out_b1000088_c0_s209_use_e0_exclude_c0_s209);
wire direct_out_b1000088_c0_s211_use_e0_exclude_c0_s211 = (arch_r4320 | direct_out_b1000088_c0_s166_use_e0_exclude_c0_s166);
wire direct_out_b1000088_c0_s212_use_e0_exclude_c0_s212 = (arch_r4321 ? direct_out_b1000088_c0_s173_use_e0_exclude_c0_s173 : direct_out_b1000088_c0_s211_use_e0_exclude_c0_s211);
assign direct_out_b1000088_c0_s213_use_e0_exclude_c0_s213 = (arch_r4450 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s214_use_e0_exclude_c0_s214 = (arch_r4451 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
wire direct_out_b1000088_c0_s215_use_e0_exclude_c0_s215 = (arch_r4322 ? direct_out_b1000088_c0_s170_use_e0_exclude_c0_s170 : direct_out_b1000088_c0_s210_use_e0_exclude_c0_s210);
wire direct_out_b1000088_c0_s216_use_e0_exclude_c0_s216 = (arch_r4322 ? direct_out_b1000088_c0_s171_use_e0_exclude_c0_s171 : direct_out_b1000088_c0_s212_use_e0_exclude_c0_s212);
assign direct_out_b1000088_c0_s217_use_e0_exclude_c0_s217 = (arch_r4452 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s218_use_e0_exclude_c0_s218 = (arch_r4445 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s219_use_e0_exclude_c0_s219 = (arch_r4446 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s220_use_e0_exclude_c0_s220 = (arch_r4447 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s221_use_e0_exclude_c0_s221 = (arch_r4448 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
wire direct_out_b1000088_c0_s222_use_e0_exclude_c0_s222 = (arch_r4245 & direct_out_b1000088_c0_s81_use_e0_exclude_c0_s81);
assign direct_out_b1000088_c0_s223_use_e0_exclude_c0_s223 = (arch_r4441 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s224_use_e0_exclude_c0_s224 = (arch_r4442 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s225_use_e0_exclude_c0_s225 = (arch_r4443 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s226_use_e0_exclude_c0_s226 = (arch_r4444 + {{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
wire direct_out_b1000088_c0_s227_use_e0_exclude_c0_s227 = (arch_r4244 & direct_out_b1000088_c0_s81_use_e0_exclude_c0_s81);
assign direct_out_b1000088_c0_s233_use_e0_exclude_c0_s233 = ({{1{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u} + 12'd4076);
assign direct_out_b1000088_c0_s234_use_e0_exclude_c0_s234 = ({{1{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u} + 12'd4077);
assign direct_out_b1000088_c0_s235_use_e0_exclude_c0_s235 = ({{1{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u} + 12'd4082);
assign direct_out_b1000088_c0_s236_use_e0_exclude_c0_s236 = ({{1{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u} + 12'd4083);
wire direct_out_b1000088_c0_s241_use_e0_exclude_c0_s241 = (arch_r4243 & direct_out_b1000088_c0_s81_use_e0_exclude_c0_s81);
assign direct_out_b1000088_c0_s250_use_e0_exclude_c0_s250 = (arch_r4328 + {{2{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u});
assign direct_out_b1000088_c0_s252_use_e0_exclude_c0_s252 = ($unsigned(arch_r4403) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s255_use_e0_exclude_c0_s255 = ($unsigned(arch_r4407) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s256_use_e0_exclude_c0_s256 = ($unsigned(arch_r4401) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s257_use_e0_exclude_c0_s257 = ($unsigned(arch_r4402) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s259_use_e0_exclude_c0_s259 = ($unsigned(arch_r4406) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s261_use_e0_exclude_c0_s261 = ($unsigned(arch_r4400) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s263_use_e0_exclude_c0_s263 = ($unsigned(arch_r4397) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s264_use_e0_exclude_c0_s264 = ({{1{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u} + 12'd4070);
assign direct_out_b1000088_c0_s265_use_e0_exclude_c0_s265 = ({{1{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u} + 12'd4064);
assign direct_out_b1000088_c0_s266_use_e0_exclude_c0_s266 = ({{1{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u} + 12'd4071);
assign direct_out_b1000088_c0_s267_use_e0_exclude_c0_s267 = ({{1{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u} + 12'd4065);
assign direct_out_b1000088_c0_s272_use_e0_exclude_c0_s272 = ($unsigned(arch_r4396) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s274_use_e0_exclude_c0_s274 = ({{1{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u} + 12'd4058);
assign direct_out_b1000088_c0_s275_use_e0_exclude_c0_s275 = ({{1{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u} + 12'd4059);
wire direct_out_b1000088_c0_s285_use_e0_exclude_c0_s285 = (arch_r4242 & direct_out_b1000088_c0_s81_use_e0_exclude_c0_s81);
assign direct_out_b1000088_c0_s286_use_e0_exclude_c0_s286 = ($unsigned(arch_r4409) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s287_use_e0_exclude_c0_s287 = ($unsigned(arch_r4408) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s289_use_e0_exclude_c0_s289 = ($unsigned(arch_r4395) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s290_use_e0_exclude_c0_s290 = (arch_r4399 & direct_out_b1000088_c0_s258_use_e0_exclude_c0_s258);
assign direct_out_b1000088_c0_s293_use_e0_exclude_c0_s293 = (arch_r4399 & direct_out_b1000088_c0_s245_use_e0_exclude_c0_s245);
assign direct_out_b1000088_c0_s294_use_e0_exclude_c0_s294 = ($unsigned(arch_r4394) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s296_use_e0_exclude_c0_s296 = (arch_r4404 & direct_out_b1000088_c0_s260_use_e0_exclude_c0_s260);
assign direct_out_b1000088_c0_s297_use_e0_exclude_c0_s297 = (arch_r4398 & direct_out_b1000088_c0_s262_use_e0_exclude_c0_s262);
assign direct_out_b1000088_c0_s298_use_e0_exclude_c0_s298 = (arch_r4404 & direct_out_b1000088_c0_s247_use_e0_exclude_c0_s247);
assign direct_out_b1000088_c0_s299_use_e0_exclude_c0_s299 = (arch_r4398 & direct_out_b1000088_c0_s248_use_e0_exclude_c0_s248);
assign direct_out_b1000088_c0_s300_use_e0_exclude_c0_s300 = (arch_r4393 & direct_out_b1000088_c0_s273_use_e0_exclude_c0_s273);
assign direct_out_b1000088_c0_s301_use_e0_exclude_c0_s301 = (arch_r4393 & direct_out_b1000088_c0_s249_use_e0_exclude_c0_s249);
assign direct_out_b1000088_c0_s302_use_e0_exclude_c0_s302 = (pipeline_b88_v4467_g0_read_e0_w32s + 32'd2);
assign direct_out_b1000088_c0_s310_use_e0_exclude_c0_s310 = (arch_r4405 & direct_out_b1000088_c0_s288_use_e0_exclude_c0_s288);
assign direct_out_b1000088_c0_s311_use_e0_exclude_c0_s311 = (arch_r4405 & direct_out_b1000088_c0_s280_use_e0_exclude_c0_s280);
assign direct_out_b1000088_c0_s312_use_e0_exclude_c0_s312 = (arch_r4392 & direct_out_b1000088_c0_s295_use_e0_exclude_c0_s295);
assign direct_out_b1000088_c0_s313_use_e0_exclude_c0_s313 = (arch_r4392 & direct_out_b1000088_c0_s284_use_e0_exclude_c0_s284);
assign direct_out_b1000088_c0_s323_use_e0_exclude_c0_s323 = ($unsigned({{21{1'b0}}, direct_out_b1000088_c0_s16_use_e0_exclude_c0_s16}) < $unsigned({{19{1'b0}}, arch_r4327}));
assign direct_out_b1000088_c0_s325_use_e0_exclude_c0_s325 = (!($unsigned({{21{1'b0}}, direct_out_b1000088_c0_s16_use_e0_exclude_c0_s16}) < $unsigned({{20{1'b0}}, arch_r4132})));
assign direct_out_b1000088_c0_s328_use_e0_exclude_c0_s328 = ($unsigned(arch_r4391) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s330_use_e0_exclude_c0_s330 = ($unsigned(arch_r4389) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s331_use_e0_exclude_c0_s331 = ($unsigned(arch_r4390) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s333_use_e0_exclude_c0_s333 = ($unsigned(arch_r4388) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s335_use_e0_exclude_c0_s335 = ($unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}) < $unsigned({{19{1'b0}}, arch_r4327}));
assign direct_out_b1000088_c0_s336_use_e0_exclude_c0_s336 = (!($unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}) < $unsigned({{20{1'b0}}, arch_r4132})));
assign direct_out_b1000088_c0_s344_use_e0_exclude_c0_s344 = (arch_r4387 & direct_out_b1000088_c0_s332_use_e0_exclude_c0_s332);
assign direct_out_b1000088_c0_s345_use_e0_exclude_c0_s345 = (arch_r4387 & direct_out_b1000088_c0_s322_use_e0_exclude_c0_s322);
assign direct_out_b1000088_c0_s346_use_e0_exclude_c0_s346 = (arch_r4386 & direct_out_b1000088_c0_s334_use_e0_exclude_c0_s334);
assign direct_out_b1000088_c0_s348_use_e0_exclude_c0_s348 = (arch_r4386 & direct_out_b1000088_c0_s324_use_e0_exclude_c0_s324);
assign direct_out_b1000088_c0_s352_use_e0_exclude_c0_s352 = ($unsigned(arch_r4421) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s354_use_e0_exclude_c0_s354 = (arch_r4427 & direct_out_b1000088_c0_s337_use_e0_exclude_c0_s337);
assign direct_out_b1000088_c0_s355_use_e0_exclude_c0_s355 = (arch_r4427 & direct_out_b1000088_c0_s326_use_e0_exclude_c0_s326);
assign direct_out_b1000088_c0_s356_use_e0_exclude_c0_s356 = ($unsigned(arch_r4419) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s357_use_e0_exclude_c0_s357 = ($unsigned(arch_r4420) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s359_use_e0_exclude_c0_s359 = ($unsigned(arch_r4418) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s369_use_e0_exclude_c0_s369 = (arch_r4417 & direct_out_b1000088_c0_s358_use_e0_exclude_c0_s358);
assign direct_out_b1000088_c0_s370_use_e0_exclude_c0_s370 = (arch_r4417 & direct_out_b1000088_c0_s342_use_e0_exclude_c0_s342);
assign direct_out_b1000088_c0_s371_use_e0_exclude_c0_s371 = (arch_r4416 & direct_out_b1000088_c0_s360_use_e0_exclude_c0_s360);
assign direct_out_b1000088_c0_s372_use_e0_exclude_c0_s372 = (arch_r4416 & direct_out_b1000088_c0_s343_use_e0_exclude_c0_s343);
assign direct_out_b1000088_c0_s374_use_e0_exclude_c0_s374 = ($unsigned(arch_r4415) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s376_use_e0_exclude_c0_s376 = ($unsigned(arch_r4413) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s377_use_e0_exclude_c0_s377 = ($unsigned(arch_r4414) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s379_use_e0_exclude_c0_s379 = ($unsigned(arch_r4412) == $unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}));
assign direct_out_b1000088_c0_s383_use_e0_exclude_c0_s383 = (arch_r4411 & direct_out_b1000088_c0_s378_use_e0_exclude_c0_s378);
assign direct_out_b1000088_c0_s384_use_e0_exclude_c0_s384 = (arch_r4411 & direct_out_b1000088_c0_s367_use_e0_exclude_c0_s367);
assign direct_out_b1000088_c0_s385_use_e0_exclude_c0_s385 = (arch_r4410 & direct_out_b1000088_c0_s380_use_e0_exclude_c0_s380);
assign direct_out_b1000088_c0_s386_use_e0_exclude_c0_s386 = (arch_r4410 & direct_out_b1000088_c0_s368_use_e0_exclude_c0_s368);
assign direct_out_b1000088_c0_s394_use_e0_exclude_c0_s394 = (arch_r4423 & direct_out_b1000088_c0_s389_use_e0_exclude_c0_s389);
assign direct_out_b1000088_c0_s395_use_e0_exclude_c0_s395 = (arch_r4423 & direct_out_b1000088_c0_s391_use_e0_exclude_c0_s391);
assign direct_out_b1000088_c0_s396_use_e0_exclude_c0_s396 = (arch_r4422 & direct_out_b1000088_c0_s392_use_e0_exclude_c0_s392);
assign direct_out_b1000088_c0_s399_use_e0_exclude_c0_s399 = (arch_r4422 & direct_out_b1000088_c0_s393_use_e0_exclude_c0_s393);
wire direct_out_b1000088_c0_s406_use_e0_exclude_c0_s406 = ($unsigned(direct_out_b1000088_c0_s302_use_e0_exclude_c0_s302) < $unsigned({{26{1'b0}}, arch_r4267}));
assign direct_out_b1000088_c0_s407_use_e0_exclude_c0_s407 = (arch_r4424 & direct_out_b1000088_c0_s397_use_e0_exclude_c0_s397);
assign direct_out_b1000088_c0_s408_use_e0_exclude_c0_s408 = (arch_r4425 & direct_out_b1000088_c0_s398_use_e0_exclude_c0_s398);
assign direct_out_b1000088_c0_s409_use_e0_exclude_c0_s409 = (arch_r4424 & direct_out_b1000088_c0_s400_use_e0_exclude_c0_s400);
assign direct_out_b1000088_c0_s410_use_e0_exclude_c0_s410 = (arch_r4425 & direct_out_b1000088_c0_s401_use_e0_exclude_c0_s401);
assign direct_out_b1000088_c0_s411_use_e0_exclude_c0_s411 = (arch_r4426 & direct_out_b1000088_c0_s402_use_e0_exclude_c0_s402);
assign direct_out_b1000088_c0_s412_use_e0_exclude_c0_s412 = (arch_r4426 & direct_out_b1000088_c0_s403_use_e0_exclude_c0_s403);
assign direct_out_b1000088_c0_s417_use_e0_exclude_c0_s417 = (direct_out_b1000088_c0_s406_use_e0_exclude_c0_s406 ? 6'd0 : arch_r4267);
wire direct_out_b1000088_c0_s425_use_e0_exclude_c0_s425 = ($unsigned(pipeline_b88_v4468_g0_read_e0_w32s) < $unsigned(32'd25165823));
assign direct_out_b1000088_c0_s426_use_e0_exclude_c0_s426 = (direct_out_b1000088_c0_s425_use_e0_exclude_c0_s425 ? pipeline_b88_v4468_g0_read_e0_w25s : 25'd25165823);
wire [7:0] direct_out_b1000088_c0_s428_use_e0_exclude_c0_s428 = (pipeline_b88_v4466_g0_read_e0_w10u >> 2);
wire direct_out_b1000088_c0_s431_use_e0_exclude_c0_s431 = (arch_r4440 & direct_out_b1000088_c0_s423_use_e0_exclude_c0_s423);
wire direct_out_b1000088_c0_s432_use_e0_exclude_c0_s432 = (arch_r4440 & direct_out_b1000088_c0_s424_use_e0_exclude_c0_s424);
assign direct_out_b1000088_c0_s434_use_e0_exclude_c0_s434 = fu_c0_int_shift__w16__s16__u4__VLUT29_0_y[0];
assign direct_out_b1000088_c0_s436_use_e0_exclude_c0_s436 = fu_c0_int_shift__w16__s16__u4__VLUT29_1_y[0];
assign direct_out_b1000088_c0_s441_use_e0_exclude_c0_s441 = (arch_r4291 ? direct_out_b1000088_c0_s12_use_e0_exclude_c0_s12 : direct_out_b1000088_c0_s438_use_e0_exclude_c0_s438);
assign direct_out_b1000088_c0_s454_use_e0_exclude_c0_s454 = fu_c0_int_shift__w16__s16__u4__VLUT29_2_y[0];
assign direct_out_b1000088_c0_s456_use_e0_exclude_c0_s456 = fu_c0_int_shift__w16__s16__u4__VLUT29_3_y[0];
wire [12:0] direct_out_b1000088_c0_s457_use_e0_exclude_c0_s457 = (arch_r4284 ? direct_out_b1000088_c0_s446_use_e0_exclude_c0_s446 : direct_out_b1000088_c0_s450_use_e0_exclude_c0_s450);
wire [12:0] direct_out_b1000088_c0_s458_use_e0_exclude_c0_s458 = (arch_r4284 ? direct_out_b1000088_c0_s448_use_e0_exclude_c0_s448 : direct_out_b1000088_c0_s452_use_e0_exclude_c0_s452);
assign direct_out_b1000088_c0_s461_use_e0_exclude_c0_s461 = (pipeline_b88_v4470_g0_read_e0_w32s + arch_r4287);
assign direct_out_b1000088_c0_s462_use_e0_exclude_c0_s462 = (pipeline_b88_v4469_g0_read_e0_w32s + arch_r4288);
assign direct_out_b1000088_c0_s463_use_e0_exclude_c0_s463 = (pipeline_b88_v4468_g0_read_e0_w32s + arch_r4289);
wire direct_out_b1000088_c0_s468_use_e0_exclude_c0_s468 = ($unsigned({{21{1'b0}}, pipeline_b88_v4465_g0_read_e0_w11u}) == $unsigned(32'd1918));
wire [12:0] direct_out_b1000088_c0_s488_use_e0_exclude_c0_s488 = (direct_out_b1000088_c0_s457_use_e0_exclude_c0_s457 | {{7{1'b0}}, arch_r4379});
wire [12:0] direct_out_b1000088_c0_s489_use_e0_exclude_c0_s489 = (direct_out_b1000088_c0_s458_use_e0_exclude_c0_s458 | {{7{1'b0}}, arch_r4379});
wire [12:0] direct_out_b1000088_c0_s492_use_e0_exclude_c0_s492 = (arch_r4384 + {{6{1'b0}}, direct_out_b1000088_c0_s427_use_e0_exclude_c0_s427});
assign direct_out_b1000088_c0_s494_use_e0_exclude_c0_s494 = (arch_r4370 + {{7{1'b0}}, direct_out_b1000088_c0_s428_use_e0_exclude_c0_s428});
wire direct_out_b1000088_c0_s497_use_e0_exclude_c0_s497 = (arch_r4368 & direct_out_b1000088_c0_s468_use_e0_exclude_c0_s468);
wire [9:0] direct_out_b1000088_c0_s498_use_e0_exclude_c0_s498 = (pipeline_b88_v4466_g0_read_e0_w10u + 10'd1);
assign direct_out_b1000088_c1_s0_use_e1_exclude_c1_s0 = (lreg_b1000088_c0_s104_104 ? 9'd0 : arch_r4236);
assign direct_out_b1000088_c1_s1_use_e1_exclude_c1_s1 = (lreg_b1000088_c0_s157_157 ? bank_9_p1_rdata : bank_13_p1_rdata);
assign direct_out_b1000088_c1_s2_use_e1_exclude_c1_s2 = (lreg_b1000088_c0_s158_158 ? bank_9_p1_rdata : bank_13_p1_rdata);
assign direct_out_b1000088_c1_s11_use_e1_exclude_c1_s11 = (arch_r4250 & direct_out_b1000088_c1_s9_use_e1_exclude_c1_s9);
assign direct_out_b1000088_c1_s12_use_e1_exclude_c1_s12 = (arch_r4250 & direct_out_b1000088_c1_s10_use_e1_exclude_c1_s10);
wire [11:0] direct_out_b1000088_c1_s15_use_e1_exclude_c1_s15 = ({{1{1'b0}}, direct_out_b1000088_c1_s6_use_e1_exclude_c1_s6} + {{11{1'b0}}, arch_r4250});
wire [11:0] direct_out_b1000088_c1_s16_use_e1_exclude_c1_s16 = ({{1{1'b0}}, direct_out_b1000088_c1_s8_use_e1_exclude_c1_s8} + {{11{1'b0}}, arch_r4250});
wire direct_out_b1000088_c1_s18_use_e1_exclude_c1_s18 = (!($unsigned({{20{1'b0}}, direct_out_b1000088_c1_s15_use_e1_exclude_c1_s15}) < $unsigned(arch_r4373)));
wire direct_out_b1000088_c1_s20_use_e1_exclude_c1_s20 = (!($unsigned({{20{1'b0}}, direct_out_b1000088_c1_s16_use_e1_exclude_c1_s16}) < $unsigned(arch_r4373)));
wire direct_out_b1000088_c1_s21_use_e1_exclude_c1_s21 = (lreg_b1000088_c0_s285_285 & direct_out_b1000088_c1_s18_use_e1_exclude_c1_s18);
wire direct_out_b1000088_c1_s22_use_e1_exclude_c1_s22 = (lreg_b1000088_c0_s285_285 & direct_out_b1000088_c1_s20_use_e1_exclude_c1_s20);
assign direct_out_b1000088_c1_s23_use_e1_exclude_c1_s23 = (lreg_b1000088_c0_s157_157 ? bank_17_p1_rdata : bank_21_p1_rdata);
assign direct_out_b1000088_c1_s24_use_e1_exclude_c1_s24 = (lreg_b1000088_c0_s158_158 ? bank_17_p1_rdata : bank_21_p1_rdata);
assign direct_out_b1000088_c1_s33_use_e1_exclude_c1_s33 = (arch_r4251 & direct_out_b1000088_c1_s31_use_e1_exclude_c1_s31);
assign direct_out_b1000088_c1_s34_use_e1_exclude_c1_s34 = (arch_r4251 & direct_out_b1000088_c1_s32_use_e1_exclude_c1_s32);
wire [11:0] direct_out_b1000088_c1_s37_use_e1_exclude_c1_s37 = ({{1{1'b0}}, direct_out_b1000088_c1_s28_use_e1_exclude_c1_s28} + {{11{1'b0}}, arch_r4251});
wire [11:0] direct_out_b1000088_c1_s38_use_e1_exclude_c1_s38 = ({{1{1'b0}}, direct_out_b1000088_c1_s30_use_e1_exclude_c1_s30} + {{11{1'b0}}, arch_r4251});
wire direct_out_b1000088_c1_s40_use_e1_exclude_c1_s40 = (!($unsigned({{20{1'b0}}, direct_out_b1000088_c1_s37_use_e1_exclude_c1_s37}) < $unsigned(arch_r4373)));
wire direct_out_b1000088_c1_s42_use_e1_exclude_c1_s42 = (!($unsigned({{20{1'b0}}, direct_out_b1000088_c1_s38_use_e1_exclude_c1_s38}) < $unsigned(arch_r4373)));
wire direct_out_b1000088_c1_s43_use_e1_exclude_c1_s43 = (lreg_b1000088_c0_s241_241 & direct_out_b1000088_c1_s40_use_e1_exclude_c1_s40);
wire direct_out_b1000088_c1_s44_use_e1_exclude_c1_s44 = (lreg_b1000088_c0_s241_241 & direct_out_b1000088_c1_s42_use_e1_exclude_c1_s42);
assign direct_out_b1000088_c1_s45_use_e1_exclude_c1_s45 = (lreg_b1000088_c0_s157_157 ? bank_25_p1_rdata : bank_29_p1_rdata);
assign direct_out_b1000088_c1_s46_use_e1_exclude_c1_s46 = (lreg_b1000088_c0_s158_158 ? bank_25_p1_rdata : bank_29_p1_rdata);
assign direct_out_b1000088_c1_s55_use_e1_exclude_c1_s55 = (arch_r4252 & direct_out_b1000088_c1_s53_use_e1_exclude_c1_s53);
assign direct_out_b1000088_c1_s56_use_e1_exclude_c1_s56 = (arch_r4252 & direct_out_b1000088_c1_s54_use_e1_exclude_c1_s54);
wire [11:0] direct_out_b1000088_c1_s59_use_e1_exclude_c1_s59 = ({{1{1'b0}}, direct_out_b1000088_c1_s50_use_e1_exclude_c1_s50} + {{11{1'b0}}, arch_r4252});
wire [11:0] direct_out_b1000088_c1_s60_use_e1_exclude_c1_s60 = ({{1{1'b0}}, direct_out_b1000088_c1_s52_use_e1_exclude_c1_s52} + {{11{1'b0}}, arch_r4252});
wire direct_out_b1000088_c1_s62_use_e1_exclude_c1_s62 = (!($unsigned({{20{1'b0}}, direct_out_b1000088_c1_s59_use_e1_exclude_c1_s59}) < $unsigned(arch_r4373)));
wire direct_out_b1000088_c1_s64_use_e1_exclude_c1_s64 = (!($unsigned({{20{1'b0}}, direct_out_b1000088_c1_s60_use_e1_exclude_c1_s60}) < $unsigned(arch_r4373)));
wire direct_out_b1000088_c1_s65_use_e1_exclude_c1_s65 = (lreg_b1000088_c0_s227_227 & direct_out_b1000088_c1_s62_use_e1_exclude_c1_s62);
wire direct_out_b1000088_c1_s66_use_e1_exclude_c1_s66 = (lreg_b1000088_c0_s227_227 & direct_out_b1000088_c1_s64_use_e1_exclude_c1_s64);
assign direct_out_b1000088_c1_s67_use_e1_exclude_c1_s67 = (lreg_b1000088_c0_s157_157 ? bank_33_p1_rdata : bank_37_p1_rdata);
assign direct_out_b1000088_c1_s68_use_e1_exclude_c1_s68 = (lreg_b1000088_c0_s158_158 ? bank_33_p1_rdata : bank_37_p1_rdata);
assign direct_out_b1000088_c1_s77_use_e1_exclude_c1_s77 = (arch_r4253 & direct_out_b1000088_c1_s75_use_e1_exclude_c1_s75);
assign direct_out_b1000088_c1_s78_use_e1_exclude_c1_s78 = (arch_r4253 & direct_out_b1000088_c1_s76_use_e1_exclude_c1_s76);
wire [11:0] direct_out_b1000088_c1_s81_use_e1_exclude_c1_s81 = ({{1{1'b0}}, direct_out_b1000088_c1_s72_use_e1_exclude_c1_s72} + {{11{1'b0}}, arch_r4253});
wire [11:0] direct_out_b1000088_c1_s82_use_e1_exclude_c1_s82 = ({{1{1'b0}}, direct_out_b1000088_c1_s74_use_e1_exclude_c1_s74} + {{11{1'b0}}, arch_r4253});
wire direct_out_b1000088_c1_s84_use_e1_exclude_c1_s84 = (!($unsigned({{20{1'b0}}, direct_out_b1000088_c1_s81_use_e1_exclude_c1_s81}) < $unsigned(arch_r4373)));
wire direct_out_b1000088_c1_s86_use_e1_exclude_c1_s86 = (!($unsigned({{20{1'b0}}, direct_out_b1000088_c1_s82_use_e1_exclude_c1_s82}) < $unsigned(arch_r4373)));
wire direct_out_b1000088_c1_s87_use_e1_exclude_c1_s87 = (lreg_b1000088_c0_s222_222 & direct_out_b1000088_c1_s84_use_e1_exclude_c1_s84);
wire direct_out_b1000088_c1_s88_use_e1_exclude_c1_s88 = (lreg_b1000088_c0_s222_222 & direct_out_b1000088_c1_s86_use_e1_exclude_c1_s86);
assign direct_out_b1000088_c1_s89_use_e1_exclude_c1_s89 = (lreg_b1000088_c0_s157_157 ? bank_41_p1_rdata : bank_45_p1_rdata);
assign direct_out_b1000088_c1_s90_use_e1_exclude_c1_s90 = (lreg_b1000088_c0_s158_158 ? bank_41_p1_rdata : bank_45_p1_rdata);
assign direct_out_b1000088_c1_s97_use_e1_exclude_c1_s97 = ($unsigned(arch_r4373) == $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s92_use_e1_exclude_c1_s92}));
assign direct_out_b1000088_c1_s98_use_e1_exclude_c1_s98 = ($unsigned(arch_r4373) == $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s94_use_e1_exclude_c1_s94}));
assign direct_out_b1000088_c1_s99_use_e1_exclude_c1_s99 = ($unsigned(arch_r4373) == $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s95_use_e1_exclude_c1_s95}));
assign direct_out_b1000088_c1_s100_use_e1_exclude_c1_s100 = ($unsigned(arch_r4373) == $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s96_use_e1_exclude_c1_s96}));
assign direct_out_b1000088_c1_s103_use_e1_exclude_c1_s103 = (!($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s92_use_e1_exclude_c1_s92}) < $unsigned(arch_r4373)));
assign direct_out_b1000088_c1_s104_use_e1_exclude_c1_s104 = (!($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s94_use_e1_exclude_c1_s94}) < $unsigned(arch_r4373)));
assign direct_out_b1000088_c1_s106_use_e1_exclude_c1_s106 = (!($unsigned(arch_r4373) < $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s95_use_e1_exclude_c1_s95})));
assign direct_out_b1000088_c1_s108_use_e1_exclude_c1_s108 = (!($unsigned(arch_r4373) < $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s96_use_e1_exclude_c1_s96})));
assign direct_out_b1000088_c1_s111_use_e1_exclude_c1_s111 = (lreg_b1000088_c0_s207_207 & direct_out_b1000088_c1_s105_use_e1_exclude_c1_s105);
wire direct_out_b1000088_c1_s112_use_e1_exclude_c1_s112 = (lreg_b1000088_c0_s164_164 & direct_out_b1000088_c1_s101_use_e1_exclude_c1_s101);
assign direct_out_b1000088_c1_s113_use_e1_exclude_c1_s113 = (lreg_b1000088_c0_s207_207 & direct_out_b1000088_c1_s107_use_e1_exclude_c1_s107);
wire direct_out_b1000088_c1_s114_use_e1_exclude_c1_s114 = (lreg_b1000088_c0_s166_166 & direct_out_b1000088_c1_s102_use_e1_exclude_c1_s102);
wire direct_out_b1000088_c1_s117_use_e1_exclude_c1_s117 = (lreg_b1000088_c0_s215_215 & direct_out_b1000088_c1_s115_use_e1_exclude_c1_s115);
wire direct_out_b1000088_c1_s118_use_e1_exclude_c1_s118 = (lreg_b1000088_c0_s216_216 & direct_out_b1000088_c1_s116_use_e1_exclude_c1_s116);
assign direct_out_b1000088_c1_s119_use_e1_exclude_c1_s119 = (lreg_b1000088_c0_s157_157 ? bank_49_p1_rdata : bank_53_p1_rdata);
assign direct_out_b1000088_c1_s120_use_e1_exclude_c1_s120 = (lreg_b1000088_c0_s158_158 ? bank_49_p1_rdata : bank_53_p1_rdata);
assign direct_out_b1000088_c1_s127_use_e1_exclude_c1_s127 = ($unsigned(arch_r4373) == $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s122_use_e1_exclude_c1_s122}));
assign direct_out_b1000088_c1_s128_use_e1_exclude_c1_s128 = ($unsigned(arch_r4373) == $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s124_use_e1_exclude_c1_s124}));
assign direct_out_b1000088_c1_s129_use_e1_exclude_c1_s129 = ($unsigned(arch_r4373) == $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s125_use_e1_exclude_c1_s125}));
assign direct_out_b1000088_c1_s130_use_e1_exclude_c1_s130 = ($unsigned(arch_r4373) == $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s126_use_e1_exclude_c1_s126}));
assign direct_out_b1000088_c1_s133_use_e1_exclude_c1_s133 = (!($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s122_use_e1_exclude_c1_s122}) < $unsigned(arch_r4373)));
assign direct_out_b1000088_c1_s134_use_e1_exclude_c1_s134 = (!($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s124_use_e1_exclude_c1_s124}) < $unsigned(arch_r4373)));
assign direct_out_b1000088_c1_s136_use_e1_exclude_c1_s136 = (!($unsigned(arch_r4373) < $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s125_use_e1_exclude_c1_s125})));
assign direct_out_b1000088_c1_s138_use_e1_exclude_c1_s138 = (!($unsigned(arch_r4373) < $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s126_use_e1_exclude_c1_s126})));
assign direct_out_b1000088_c1_s141_use_e1_exclude_c1_s141 = (lreg_b1000088_c0_s187_187 & direct_out_b1000088_c1_s135_use_e1_exclude_c1_s135);
wire direct_out_b1000088_c1_s142_use_e1_exclude_c1_s142 = (lreg_b1000088_c0_s164_164 & direct_out_b1000088_c1_s131_use_e1_exclude_c1_s131);
assign direct_out_b1000088_c1_s143_use_e1_exclude_c1_s143 = (lreg_b1000088_c0_s187_187 & direct_out_b1000088_c1_s137_use_e1_exclude_c1_s137);
wire direct_out_b1000088_c1_s144_use_e1_exclude_c1_s144 = (lreg_b1000088_c0_s166_166 & direct_out_b1000088_c1_s132_use_e1_exclude_c1_s132);
wire direct_out_b1000088_c1_s147_use_e1_exclude_c1_s147 = (lreg_b1000088_c0_s192_192 & direct_out_b1000088_c1_s145_use_e1_exclude_c1_s145);
wire direct_out_b1000088_c1_s148_use_e1_exclude_c1_s148 = (lreg_b1000088_c0_s193_193 & direct_out_b1000088_c1_s146_use_e1_exclude_c1_s146);
assign direct_out_b1000088_c1_s149_use_e1_exclude_c1_s149 = (lreg_b1000088_c0_s157_157 ? bank_57_p1_rdata : bank_61_p1_rdata);
assign direct_out_b1000088_c1_s150_use_e1_exclude_c1_s150 = (lreg_b1000088_c0_s158_158 ? bank_57_p1_rdata : bank_61_p1_rdata);
assign direct_out_b1000088_c1_s157_use_e1_exclude_c1_s157 = ($unsigned(arch_r4373) == $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s152_use_e1_exclude_c1_s152}));
assign direct_out_b1000088_c1_s158_use_e1_exclude_c1_s158 = ($unsigned(arch_r4373) == $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s154_use_e1_exclude_c1_s154}));
assign direct_out_b1000088_c1_s159_use_e1_exclude_c1_s159 = ($unsigned(arch_r4373) == $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s155_use_e1_exclude_c1_s155}));
assign direct_out_b1000088_c1_s160_use_e1_exclude_c1_s160 = ($unsigned(arch_r4373) == $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s156_use_e1_exclude_c1_s156}));
assign direct_out_b1000088_c1_s163_use_e1_exclude_c1_s163 = (!($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s152_use_e1_exclude_c1_s152}) < $unsigned(arch_r4373)));
assign direct_out_b1000088_c1_s164_use_e1_exclude_c1_s164 = (!($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s154_use_e1_exclude_c1_s154}) < $unsigned(arch_r4373)));
assign direct_out_b1000088_c1_s166_use_e1_exclude_c1_s166 = (!($unsigned(arch_r4373) < $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s155_use_e1_exclude_c1_s155})));
assign direct_out_b1000088_c1_s168_use_e1_exclude_c1_s168 = (!($unsigned(arch_r4373) < $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s156_use_e1_exclude_c1_s156})));
assign direct_out_b1000088_c1_s171_use_e1_exclude_c1_s171 = (lreg_b1000088_c0_s180_180 & direct_out_b1000088_c1_s165_use_e1_exclude_c1_s165);
wire direct_out_b1000088_c1_s172_use_e1_exclude_c1_s172 = (lreg_b1000088_c0_s164_164 & direct_out_b1000088_c1_s161_use_e1_exclude_c1_s161);
assign direct_out_b1000088_c1_s173_use_e1_exclude_c1_s173 = (lreg_b1000088_c0_s180_180 & direct_out_b1000088_c1_s167_use_e1_exclude_c1_s167);
wire direct_out_b1000088_c1_s174_use_e1_exclude_c1_s174 = (lreg_b1000088_c0_s166_166 & direct_out_b1000088_c1_s162_use_e1_exclude_c1_s162);
wire direct_out_b1000088_c1_s177_use_e1_exclude_c1_s177 = (lreg_b1000088_c0_s185_185 & direct_out_b1000088_c1_s175_use_e1_exclude_c1_s175);
wire direct_out_b1000088_c1_s178_use_e1_exclude_c1_s178 = (lreg_b1000088_c0_s186_186 & direct_out_b1000088_c1_s176_use_e1_exclude_c1_s176);
assign direct_out_b1000088_c1_s179_use_e1_exclude_c1_s179 = (lreg_b1000088_c0_s157_157 ? bank_65_p1_rdata : bank_69_p1_rdata);
assign direct_out_b1000088_c1_s180_use_e1_exclude_c1_s180 = (lreg_b1000088_c0_s158_158 ? bank_65_p1_rdata : bank_69_p1_rdata);
assign direct_out_b1000088_c1_s187_use_e1_exclude_c1_s187 = ($unsigned(arch_r4373) == $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s182_use_e1_exclude_c1_s182}));
assign direct_out_b1000088_c1_s188_use_e1_exclude_c1_s188 = ($unsigned(arch_r4373) == $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s184_use_e1_exclude_c1_s184}));
assign direct_out_b1000088_c1_s189_use_e1_exclude_c1_s189 = ($unsigned(arch_r4373) == $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s185_use_e1_exclude_c1_s185}));
assign direct_out_b1000088_c1_s190_use_e1_exclude_c1_s190 = ($unsigned(arch_r4373) == $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s186_use_e1_exclude_c1_s186}));
assign direct_out_b1000088_c1_s193_use_e1_exclude_c1_s193 = (!($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s182_use_e1_exclude_c1_s182}) < $unsigned(arch_r4373)));
assign direct_out_b1000088_c1_s194_use_e1_exclude_c1_s194 = (!($unsigned({{21{1'b0}}, direct_out_b1000088_c1_s184_use_e1_exclude_c1_s184}) < $unsigned(arch_r4373)));
assign direct_out_b1000088_c1_s196_use_e1_exclude_c1_s196 = (!($unsigned(arch_r4373) < $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s185_use_e1_exclude_c1_s185})));
assign direct_out_b1000088_c1_s198_use_e1_exclude_c1_s198 = (!($unsigned(arch_r4373) < $unsigned({{21{1'b0}}, direct_out_b1000088_c1_s186_use_e1_exclude_c1_s186})));
assign direct_out_b1000088_c1_s201_use_e1_exclude_c1_s201 = (lreg_b1000088_c0_s163_163 & direct_out_b1000088_c1_s195_use_e1_exclude_c1_s195);
wire direct_out_b1000088_c1_s202_use_e1_exclude_c1_s202 = (lreg_b1000088_c0_s164_164 & direct_out_b1000088_c1_s191_use_e1_exclude_c1_s191);
assign direct_out_b1000088_c1_s203_use_e1_exclude_c1_s203 = (lreg_b1000088_c0_s163_163 & direct_out_b1000088_c1_s197_use_e1_exclude_c1_s197);
wire direct_out_b1000088_c1_s204_use_e1_exclude_c1_s204 = (lreg_b1000088_c0_s166_166 & direct_out_b1000088_c1_s192_use_e1_exclude_c1_s192);
wire direct_out_b1000088_c1_s207_use_e1_exclude_c1_s207 = (lreg_b1000088_c0_s178_178 & direct_out_b1000088_c1_s205_use_e1_exclude_c1_s205);
wire direct_out_b1000088_c1_s208_use_e1_exclude_c1_s208 = (lreg_b1000088_c0_s179_179 & direct_out_b1000088_c1_s206_use_e1_exclude_c1_s206);
assign direct_out_b1000088_c1_s209_use_e1_exclude_c1_s209 = (lreg_b1000088_c0_s20_20 ? bank_72_p0_rdata : bank_76_p0_rdata);
assign direct_out_b1000088_c1_s210_use_e1_exclude_c1_s210 = (lreg_b1000088_c0_s21_21 ? bank_72_p0_rdata : bank_76_p0_rdata);
assign direct_out_b1000088_c1_s213_use_e1_exclude_c1_s213 = (arch_r4979 ? {{8{1'b0}}, direct_out_b1000088_c1_s211_use_e1_exclude_c1_s211} : direct_out_b1000088_c1_s209_use_e1_exclude_c1_s209);
assign direct_out_b1000088_c1_s214_use_e1_exclude_c1_s214 = (arch_r4979 ? {{8{1'b0}}, direct_out_b1000088_c1_s212_use_e1_exclude_c1_s212} : direct_out_b1000088_c1_s210_use_e1_exclude_c1_s210);
assign direct_out_b1000088_c1_s217_use_e1_exclude_c1_s217 = (arch_r4983 ? {{16{1'b0}}, direct_out_b1000088_c1_s215_use_e1_exclude_c1_s215} : direct_out_b1000088_c1_s213_use_e1_exclude_c1_s213);
assign direct_out_b1000088_c1_s218_use_e1_exclude_c1_s218 = (arch_r4983 ? {{16{1'b0}}, direct_out_b1000088_c1_s216_use_e1_exclude_c1_s216} : direct_out_b1000088_c1_s214_use_e1_exclude_c1_s214);
wire direct_out_b1000088_c1_s223_use_e1_exclude_c1_s223 = (lreg_b1000088_c0_s86_86 & direct_out_b1000088_c1_s221_use_e1_exclude_c1_s221);
wire direct_out_b1000088_c1_s224_use_e1_exclude_c1_s224 = (lreg_b1000088_c0_s86_86 & direct_out_b1000088_c1_s222_use_e1_exclude_c1_s222);
wire [23:0] direct_out_b1000088_c1_s233_use_e1_exclude_c1_s233 = (bank_80_p0_rdata >> 8);
assign direct_out_b1000088_c1_s234_use_e1_exclude_c1_s234 = (lreg_b1000088_c0_s430_430 ? {{8{1'b0}}, direct_out_b1000088_c1_s233_use_e1_exclude_c1_s233} : bank_80_p0_rdata);
assign direct_out_b1000088_c1_s236_use_e1_exclude_c1_s236 = (lreg_b1000088_c0_s443_443 ? {{16{1'b0}}, direct_out_b1000088_c1_s235_use_e1_exclude_c1_s235} : direct_out_b1000088_c1_s234_use_e1_exclude_c1_s234);
assign direct_out_b1000088_c1_s238_use_e1_exclude_c1_s238 = (lreg_b1000088_c0_s104_104 ? direct_out_b1000088_c1_s237_use_e1_exclude_c1_s237 : direct_out_b1000088_c1_s231_use_e1_exclude_c1_s231);
assign direct_out_b1000088_c1_s239_use_e1_exclude_c1_s239 = (lreg_b1000088_c0_s104_104 ? direct_out_b1000088_c1_s237_use_e1_exclude_c1_s237 : direct_out_b1000088_c1_s232_use_e1_exclude_c1_s232);
assign direct_out_b1000088_c1_s242_use_e1_exclude_c1_s242 = (bank_88_p0_rdata[26:0] & 27'd67108864);
assign direct_out_b1000088_c1_s244_use_e1_exclude_c1_s244 = (bank_88_p0_rdata >> 12);
assign direct_out_b1000088_c1_s246_use_e1_exclude_c1_s246 = (bank_88_p0_rdata >> 24);
assign direct_out_b1000088_c1_s248_use_e1_exclude_c1_s248 = (bank_88_p0_rdata >> 17);
assign direct_out_b1000088_c1_s250_use_e1_exclude_c1_s250 = (bank_88_p0_rdata >> 16);
assign direct_out_b1000088_c1_s253_use_e1_exclude_c1_s253 = (arch_r4437 & direct_out_b1000088_c1_s249_use_e1_exclude_c1_s249);
assign direct_out_b1000088_c1_s254_use_e1_exclude_c1_s254 = (arch_r4436 & direct_out_b1000088_c1_s251_use_e1_exclude_c1_s251);
assign direct_out_b1000088_c1_s255_use_e1_exclude_c1_s255 = (bank_88_p0_rdata >> 18);
assign direct_out_b1000088_c1_s258_use_e1_exclude_c1_s258 = (bank_88_p0_rdata >> 19);
assign direct_out_b1000088_c1_s262_use_e1_exclude_c1_s262 = (lreg_b1000088_c0_s172_172 & direct_out_b1000088_c1_s256_use_e1_exclude_c1_s256);
assign direct_out_b1000088_c1_s263_use_e1_exclude_c1_s263 = (lreg_b1000088_c0_s390_390 & direct_out_b1000088_c1_s259_use_e1_exclude_c1_s259);
assign direct_out_b1000088_c1_s264_use_e1_exclude_c1_s264 = (arch_r4438 & direct_out_b1000088_c1_s257_use_e1_exclude_c1_s257);
assign direct_out_b1000088_c1_s265_use_e1_exclude_c1_s265 = (arch_r4439 & direct_out_b1000088_c1_s260_use_e1_exclude_c1_s260);
assign direct_out_b1000088_c1_s272_use_e1_exclude_c1_s272 = (bank_88_p0_rdata >> 20);
assign direct_out_b1000088_c1_s274_use_e1_exclude_c1_s274 = ({{4{bank_88_p0_rdata[27]}}, bank_88_p0_rdata[27:0]} << 4);
assign direct_out_b1000088_c1_s276_use_e1_exclude_c1_s276 = ({{7{1'b0}}, arch_r4369} | direct_out_b1000088_c1_s275_use_e1_exclude_c1_s275);
assign direct_out_b1000088_c1_s278_use_e1_exclude_c1_s278 = (bank_95_p0_rdata & 8'd255);
wire [7:0] direct_out_b1000088_c1_s281_use_e1_exclude_c1_s281 = ({{1{1'b0}}, direct_out_b1000088_c1_s280_use_e1_exclude_c1_s280} | bank_95_p0_rdata);
wire [6:0] direct_out_b1000088_c1_s282_use_e1_exclude_c1_s282 = (direct_out_b1000088_c1_s281_use_e1_exclude_c1_s281[6:0] & lreg_b1000088_c0_s283_283);
wire [7:0] direct_out_b1000088_c1_s283_use_e1_exclude_c1_s283 = (direct_out_b1000088_c1_s281_use_e1_exclude_c1_s281 & lreg_b1000088_c0_s309_309);
assign direct_out_b1000088_c1_s286_use_e1_exclude_c1_s286 = (bank_88_p0_rdata >> 7);
wire [15:0] direct_out_b1000088_c1_s289_use_e1_exclude_c1_s289 = (direct_out_b1000088_c1_s252_use_e1_exclude_c1_s252 ? 16'd65 : bank_99_p0_rdata);
wire [15:0] direct_out_b1000088_c1_s291_use_e1_exclude_c1_s291 = (direct_out_b1000088_c1_s252_use_e1_exclude_c1_s252 ? bank_99_p0_rdata : bank_103_p0_rdata);
wire [12:0] direct_out_b1000088_c2_s0_use_e2_exclude_c2_s0 = (lreg_b1000088_c0_s59_59[capture_b88_c0_s59_row_read_e2_age2_r0] ? 13'd4358 : 13'd65);
wire [12:0] direct_out_b1000088_c2_s1_use_e2_exclude_c2_s1 = (lreg_b1000088_c0_s60_60[capture_b88_c0_s60_row_read_e2_age2_r0] ? 13'd4358 : 13'd65);
wire [13:0] direct_out_b1000088_c2_s2_use_e2_exclude_c2_s2 = (lreg_b1000088_c0_s72_72[capture_b88_c0_s72_row_read_e2_age2_r0] ? 14'd8617 : {{1{1'b0}}, direct_out_b1000088_c2_s0_use_e2_exclude_c2_s0});
wire [13:0] direct_out_b1000088_c2_s3_use_e2_exclude_c2_s3 = (lreg_b1000088_c0_s73_73[capture_b88_c0_s73_row_read_e2_age2_r0] ? 14'd8617 : {{1{1'b0}}, direct_out_b1000088_c2_s1_use_e2_exclude_c2_s1});
wire [13:0] direct_out_b1000088_c2_s4_use_e2_exclude_c2_s4 = (lreg_b1000088_c0_s81_81[capture_b88_c0_s81_row_read_e2_age2_r0] ? direct_out_b1000088_c2_s2_use_e2_exclude_c2_s2 : 14'd2146);
wire [13:0] direct_out_b1000088_c2_s5_use_e2_exclude_c2_s5 = (lreg_b1000088_c0_s81_81[capture_b88_c0_s81_row_read_e2_age2_r0] ? direct_out_b1000088_c2_s3_use_e2_exclude_c2_s3 : 14'd2146);
wire [13:0] direct_out_b1000088_c2_s6_use_e2_exclude_c2_s6 = (lreg_b1000088_c0_s82_82[capture_b88_c0_s82_row_read_e2_age2_r0] ? 14'd10796 : direct_out_b1000088_c2_s4_use_e2_exclude_c2_s4);
wire [13:0] direct_out_b1000088_c2_s7_use_e2_exclude_c2_s7 = (lreg_b1000088_c0_s83_83[capture_b88_c0_s83_row_read_e2_age2_r0] ? 14'd10796 : direct_out_b1000088_c2_s5_use_e2_exclude_c2_s5);
wire [14:0] direct_out_b1000088_c2_s8_use_e2_exclude_c2_s8 = (lreg_b1000088_c0_s85_85[capture_b88_c0_s85_row_read_e2_age2_r0] ? 15'd31926 : {{1{1'b0}}, direct_out_b1000088_c2_s6_use_e2_exclude_c2_s6});
wire [14:0] direct_out_b1000088_c2_s9_use_e2_exclude_c2_s9 = (lreg_b1000088_c0_s85_85[capture_b88_c0_s85_row_read_e2_age2_r0] ? 15'd31926 : {{1{1'b0}}, direct_out_b1000088_c2_s7_use_e2_exclude_c2_s7});
wire direct_out_b1000088_c2_s10_use_e2_exclude_c2_s10 = (!($unsigned(arch_r4373) < $unsigned({{20{lreg_b1000088_c1_s13_13[11]}}, lreg_b1000088_c1_s13_13})));
wire direct_out_b1000088_c2_s11_use_e2_exclude_c2_s11 = (!($unsigned(arch_r4373) < $unsigned({{20{lreg_b1000088_c1_s14_14[11]}}, lreg_b1000088_c1_s14_14})));
wire direct_out_b1000088_c2_s12_use_e2_exclude_c2_s12 = (lreg_b1000088_c1_s17_17 & direct_out_b1000088_c2_s10_use_e2_exclude_c2_s10);
wire direct_out_b1000088_c2_s13_use_e2_exclude_c2_s13 = (lreg_b1000088_c1_s19_19 & direct_out_b1000088_c2_s11_use_e2_exclude_c2_s11);
wire direct_out_b1000088_c2_s14_use_e2_exclude_c2_s14 = (lreg_b1000088_c1_s21_21 & direct_out_b1000088_c2_s12_use_e2_exclude_c2_s12);
wire direct_out_b1000088_c2_s15_use_e2_exclude_c2_s15 = (lreg_b1000088_c1_s22_22 & direct_out_b1000088_c2_s13_use_e2_exclude_c2_s13);
wire direct_out_b1000088_c2_s16_use_e2_exclude_c2_s16 = (!($unsigned(arch_r4373) < $unsigned({{20{lreg_b1000088_c1_s35_35[11]}}, lreg_b1000088_c1_s35_35})));
wire direct_out_b1000088_c2_s17_use_e2_exclude_c2_s17 = (!($unsigned(arch_r4373) < $unsigned({{20{lreg_b1000088_c1_s36_36[11]}}, lreg_b1000088_c1_s36_36})));
wire direct_out_b1000088_c2_s18_use_e2_exclude_c2_s18 = (lreg_b1000088_c1_s39_39 & direct_out_b1000088_c2_s16_use_e2_exclude_c2_s16);
wire direct_out_b1000088_c2_s19_use_e2_exclude_c2_s19 = (lreg_b1000088_c1_s41_41 & direct_out_b1000088_c2_s17_use_e2_exclude_c2_s17);
wire direct_out_b1000088_c2_s20_use_e2_exclude_c2_s20 = (lreg_b1000088_c1_s43_43 & direct_out_b1000088_c2_s18_use_e2_exclude_c2_s18);
wire direct_out_b1000088_c2_s21_use_e2_exclude_c2_s21 = (lreg_b1000088_c1_s44_44 & direct_out_b1000088_c2_s19_use_e2_exclude_c2_s19);
wire direct_out_b1000088_c2_s22_use_e2_exclude_c2_s22 = (!($unsigned(arch_r4373) < $unsigned({{20{lreg_b1000088_c1_s57_57[11]}}, lreg_b1000088_c1_s57_57})));
wire direct_out_b1000088_c2_s23_use_e2_exclude_c2_s23 = (!($unsigned(arch_r4373) < $unsigned({{20{lreg_b1000088_c1_s58_58[11]}}, lreg_b1000088_c1_s58_58})));
wire direct_out_b1000088_c2_s24_use_e2_exclude_c2_s24 = (lreg_b1000088_c1_s61_61 & direct_out_b1000088_c2_s22_use_e2_exclude_c2_s22);
wire direct_out_b1000088_c2_s25_use_e2_exclude_c2_s25 = (lreg_b1000088_c1_s63_63 & direct_out_b1000088_c2_s23_use_e2_exclude_c2_s23);
wire direct_out_b1000088_c2_s26_use_e2_exclude_c2_s26 = (lreg_b1000088_c1_s65_65 & direct_out_b1000088_c2_s24_use_e2_exclude_c2_s24);
wire direct_out_b1000088_c2_s27_use_e2_exclude_c2_s27 = (lreg_b1000088_c1_s66_66 & direct_out_b1000088_c2_s25_use_e2_exclude_c2_s25);
wire direct_out_b1000088_c2_s28_use_e2_exclude_c2_s28 = (!($unsigned(arch_r4373) < $unsigned({{20{lreg_b1000088_c1_s79_79[11]}}, lreg_b1000088_c1_s79_79})));
wire direct_out_b1000088_c2_s29_use_e2_exclude_c2_s29 = (!($unsigned(arch_r4373) < $unsigned({{20{lreg_b1000088_c1_s80_80[11]}}, lreg_b1000088_c1_s80_80})));
wire direct_out_b1000088_c2_s30_use_e2_exclude_c2_s30 = (lreg_b1000088_c1_s83_83 & direct_out_b1000088_c2_s28_use_e2_exclude_c2_s28);
wire direct_out_b1000088_c2_s31_use_e2_exclude_c2_s31 = (lreg_b1000088_c1_s85_85 & direct_out_b1000088_c2_s29_use_e2_exclude_c2_s29);
wire direct_out_b1000088_c2_s32_use_e2_exclude_c2_s32 = (lreg_b1000088_c1_s87_87 & direct_out_b1000088_c2_s30_use_e2_exclude_c2_s30);
wire direct_out_b1000088_c2_s33_use_e2_exclude_c2_s33 = (lreg_b1000088_c1_s88_88 & direct_out_b1000088_c2_s31_use_e2_exclude_c2_s31);
wire [15:0] direct_out_b1000088_c2_s35_use_e2_exclude_c2_s35 = (lreg_b1000088_c1_s223_223 ? bank_87_p0_rdata : {{1{1'b0}}, direct_out_b1000088_c2_s8_use_e2_exclude_c2_s8});
wire [15:0] direct_out_b1000088_c2_s36_use_e2_exclude_c2_s36 = (lreg_b1000088_c0_s97_97[capture_b88_c0_s97_row_read_e2_age2_r0] ? 16'd65 : direct_out_b1000088_c2_s35_use_e2_exclude_c2_s35);
wire [15:0] direct_out_b1000088_c2_s37_use_e2_exclude_c2_s37 = (lreg_b1000088_c0_s117_117[capture_b88_c0_s117_row_read_e2_age2_r0] ? bank_87_p0_rdata : direct_out_b1000088_c2_s36_use_e2_exclude_c2_s36);
wire [15:0] direct_out_b1000088_c2_s38_use_e2_exclude_c2_s38 = (lreg_b1000088_c0_s118_118[capture_b88_c0_s118_row_read_e2_age2_r0] ? 16'd10796 : direct_out_b1000088_c2_s37_use_e2_exclude_c2_s37);
wire [15:0] direct_out_b1000088_c2_s39_use_e2_exclude_c2_s39 = (lreg_b1000088_c0_s122_122[capture_b88_c0_s122_row_read_e2_age2_r0] ? 16'd12876 : direct_out_b1000088_c2_s38_use_e2_exclude_c2_s38);
wire [15:0] direct_out_b1000088_c2_s40_use_e2_exclude_c2_s40 = (lreg_b1000088_c0_s129_129[capture_b88_c0_s129_row_read_e2_age2_r0] ? 16'd64996 : direct_out_b1000088_c2_s39_use_e2_exclude_c2_s39);
wire [15:0] direct_out_b1000088_c2_s41_use_e2_exclude_c2_s41 = (lreg_b1000088_c0_s145_145[capture_b88_c0_s145_row_read_e2_age2_r0] ? 16'd52924 : direct_out_b1000088_c2_s40_use_e2_exclude_c2_s40);
wire [15:0] direct_out_b1000088_c2_s42_use_e2_exclude_c2_s42 = (lreg_b1000088_c0_s149_149[capture_b88_c0_s149_row_read_e2_age2_r0] ? 16'd65288 : direct_out_b1000088_c2_s41_use_e2_exclude_c2_s41);
assign direct_out_b1000088_c2_s43_use_e2_exclude_c2_s43 = (lreg_b1000088_c0_s154_154[capture_b88_c0_s154_row_read_e2_age2_r0] ? 16'd15871 : direct_out_b1000088_c2_s42_use_e2_exclude_c2_s42);
wire [15:0] direct_out_b1000088_c2_s56_use_e2_exclude_c2_s56 = (lreg_b1000088_c1_s224_224 ? bank_87_p1_rdata : {{1{1'b0}}, direct_out_b1000088_c2_s9_use_e2_exclude_c2_s9});
wire [15:0] direct_out_b1000088_c2_s57_use_e2_exclude_c2_s57 = (lreg_b1000088_c0_s97_97[capture_b88_c0_s97_row_read_e2_age2_r0] ? 16'd65 : direct_out_b1000088_c2_s56_use_e2_exclude_c2_s56);
wire [15:0] direct_out_b1000088_c2_s58_use_e2_exclude_c2_s58 = (lreg_b1000088_c0_s117_117[capture_b88_c0_s117_row_read_e2_age2_r0] ? bank_87_p1_rdata : direct_out_b1000088_c2_s57_use_e2_exclude_c2_s57);
wire [15:0] direct_out_b1000088_c2_s59_use_e2_exclude_c2_s59 = (lreg_b1000088_c0_s119_119[capture_b88_c0_s119_row_read_e2_age2_r0] ? 16'd10796 : direct_out_b1000088_c2_s58_use_e2_exclude_c2_s58);
wire [15:0] direct_out_b1000088_c2_s60_use_e2_exclude_c2_s60 = (lreg_b1000088_c0_s124_124[capture_b88_c0_s124_row_read_e2_age2_r0] ? 16'd12876 : direct_out_b1000088_c2_s59_use_e2_exclude_c2_s59);
wire [15:0] direct_out_b1000088_c2_s61_use_e2_exclude_c2_s61 = (lreg_b1000088_c0_s129_129[capture_b88_c0_s129_row_read_e2_age2_r0] ? 16'd64996 : direct_out_b1000088_c2_s60_use_e2_exclude_c2_s60);
wire [15:0] direct_out_b1000088_c2_s62_use_e2_exclude_c2_s62 = (lreg_b1000088_c0_s146_146[capture_b88_c0_s146_row_read_e2_age2_r0] ? 16'd52924 : direct_out_b1000088_c2_s61_use_e2_exclude_c2_s61);
wire [15:0] direct_out_b1000088_c2_s63_use_e2_exclude_c2_s63 = (lreg_b1000088_c0_s151_151[capture_b88_c0_s151_row_read_e2_age2_r0] ? 16'd65288 : direct_out_b1000088_c2_s62_use_e2_exclude_c2_s62);
assign direct_out_b1000088_c2_s64_use_e2_exclude_c2_s64 = (lreg_b1000088_c0_s156_156[capture_b88_c0_s156_row_read_e2_age2_r0] ? 16'd15871 : direct_out_b1000088_c2_s63_use_e2_exclude_c2_s63);
wire direct_out_b1000088_c2_s76_use_e2_exclude_c2_s76 = (!(|{{24{lreg_b1000088_c1_s285_285[7]}}, lreg_b1000088_c1_s285_285}));
wire direct_out_b1000088_c2_s77_use_e2_exclude_c2_s77 = (!(|{{25{1'b0}}, lreg_b1000088_c1_s284_284}));
assign direct_out_b1000088_c3_s0_use_e3_exclude_c3_s0 = (lreg_b1000088_c2_s54_54 + {{2{1'b0}}, arch_r4297});
assign direct_out_b1000088_c3_s1_use_e3_exclude_c3_s1 = (lreg_b1000088_c2_s52_52 + {{2{1'b0}}, arch_r4298});
assign direct_out_b1000088_c3_s7_use_e3_exclude_c3_s7 = (lreg_b1000088_c2_s53_53 + {{2{1'b0}}, arch_r4296});
wire [15:0] direct_out_b1000088_c3_s11_use_e3_exclude_c3_s11 = (lreg_b1000088_c1_s202_202[capture_b88_c1_s202_row_read_e3_age2_r0] ? arch_r4097 : direct_out_b1000088_c3_s10_use_e3_exclude_c3_s10);
wire [15:0] direct_out_b1000088_c3_s12_use_e3_exclude_c3_s12 = (lreg_b1000088_c1_s205_205[capture_b88_c1_s205_row_read_e3_age2_r0] ? direct_out_b1000088_c3_s11_use_e3_exclude_c3_s11 : lreg_b1000088_c2_s43_43);
wire [15:0] direct_out_b1000088_c3_s13_use_e3_exclude_c3_s13 = (lreg_b1000088_c1_s207_207[capture_b88_c1_s207_row_read_e3_age2_r0] ? arch_r4097 : lreg_b1000088_c2_s43_43);
assign direct_out_b1000088_c3_s14_use_e3_exclude_c3_s14 = (arch_r4295 ? direct_out_b1000088_c3_s12_use_e3_exclude_c3_s12 : direct_out_b1000088_c3_s13_use_e3_exclude_c3_s13);
assign direct_out_b1000088_c3_s26_use_e3_exclude_c3_s26 = (direct_out_b1000088_c3_s25_use_e3_exclude_c3_s25 + {{2{1'b0}}, arch_r4304});
assign direct_out_b1000088_c3_s27_use_e3_exclude_c3_s27 = (direct_out_b1000088_c3_s23_use_e3_exclude_c3_s23 + {{2{1'b0}}, arch_r4305});
assign direct_out_b1000088_c3_s33_use_e3_exclude_c3_s33 = (direct_out_b1000088_c3_s24_use_e3_exclude_c3_s24 + {{2{1'b0}}, arch_r4303});
wire [15:0] direct_out_b1000088_c3_s37_use_e3_exclude_c3_s37 = (lreg_b1000088_c1_s172_172[capture_b88_c1_s172_row_read_e3_age2_r0] ? arch_r4098 : direct_out_b1000088_c3_s36_use_e3_exclude_c3_s36);
wire [15:0] direct_out_b1000088_c3_s38_use_e3_exclude_c3_s38 = (lreg_b1000088_c1_s175_175[capture_b88_c1_s175_row_read_e3_age2_r0] ? direct_out_b1000088_c3_s37_use_e3_exclude_c3_s37 : direct_out_b1000088_c3_s14_use_e3_exclude_c3_s14);
wire [15:0] direct_out_b1000088_c3_s39_use_e3_exclude_c3_s39 = (lreg_b1000088_c1_s177_177[capture_b88_c1_s177_row_read_e3_age2_r0] ? arch_r4098 : direct_out_b1000088_c3_s14_use_e3_exclude_c3_s14);
assign direct_out_b1000088_c3_s40_use_e3_exclude_c3_s40 = (lreg_b1000088_c2_s75_75 + {{2{1'b0}}, arch_r4297});
assign direct_out_b1000088_c3_s41_use_e3_exclude_c3_s41 = (lreg_b1000088_c2_s73_73 + {{2{1'b0}}, arch_r4298});
assign direct_out_b1000088_c3_s47_use_e3_exclude_c3_s47 = (lreg_b1000088_c2_s74_74 + {{2{1'b0}}, arch_r4296});
wire [15:0] direct_out_b1000088_c3_s51_use_e3_exclude_c3_s51 = (lreg_b1000088_c1_s204_204[capture_b88_c1_s204_row_read_e3_age2_r0] ? arch_r4097 : direct_out_b1000088_c3_s50_use_e3_exclude_c3_s50);
wire [15:0] direct_out_b1000088_c3_s52_use_e3_exclude_c3_s52 = (lreg_b1000088_c1_s206_206[capture_b88_c1_s206_row_read_e3_age2_r0] ? direct_out_b1000088_c3_s51_use_e3_exclude_c3_s51 : lreg_b1000088_c2_s64_64);
wire [15:0] direct_out_b1000088_c3_s53_use_e3_exclude_c3_s53 = (lreg_b1000088_c1_s208_208[capture_b88_c1_s208_row_read_e3_age2_r0] ? arch_r4097 : lreg_b1000088_c2_s64_64);
assign direct_out_b1000088_c3_s54_use_e3_exclude_c3_s54 = (arch_r4295 ? direct_out_b1000088_c3_s52_use_e3_exclude_c3_s52 : direct_out_b1000088_c3_s53_use_e3_exclude_c3_s53);
assign direct_out_b1000088_c3_s66_use_e3_exclude_c3_s66 = (direct_out_b1000088_c3_s65_use_e3_exclude_c3_s65 + {{2{1'b0}}, arch_r4304});
assign direct_out_b1000088_c3_s67_use_e3_exclude_c3_s67 = (direct_out_b1000088_c3_s63_use_e3_exclude_c3_s63 + {{2{1'b0}}, arch_r4305});
assign direct_out_b1000088_c3_s73_use_e3_exclude_c3_s73 = (direct_out_b1000088_c3_s64_use_e3_exclude_c3_s64 + {{2{1'b0}}, arch_r4303});
wire [15:0] direct_out_b1000088_c3_s77_use_e3_exclude_c3_s77 = (lreg_b1000088_c1_s174_174[capture_b88_c1_s174_row_read_e3_age2_r0] ? arch_r4098 : direct_out_b1000088_c3_s76_use_e3_exclude_c3_s76);
wire [15:0] direct_out_b1000088_c3_s78_use_e3_exclude_c3_s78 = (lreg_b1000088_c1_s176_176[capture_b88_c1_s176_row_read_e3_age2_r0] ? direct_out_b1000088_c3_s77_use_e3_exclude_c3_s77 : direct_out_b1000088_c3_s54_use_e3_exclude_c3_s54);
wire [15:0] direct_out_b1000088_c3_s79_use_e3_exclude_c3_s79 = (lreg_b1000088_c1_s178_178[capture_b88_c1_s178_row_read_e3_age2_r0] ? arch_r4098 : direct_out_b1000088_c3_s54_use_e3_exclude_c3_s54);
assign direct_out_b1000088_c4_s0_use_e4_exclude_c4_s0 = (arch_r4302 ? lreg_b1000088_c3_s38_38 : lreg_b1000088_c3_s39_39);
assign direct_out_b1000088_c4_s12_use_e4_exclude_c4_s12 = (direct_out_b1000088_c4_s11_use_e4_exclude_c4_s11 + {{2{1'b0}}, arch_r4311});
assign direct_out_b1000088_c4_s13_use_e4_exclude_c4_s13 = (direct_out_b1000088_c4_s9_use_e4_exclude_c4_s9 + {{2{1'b0}}, arch_r4312});
assign direct_out_b1000088_c4_s19_use_e4_exclude_c4_s19 = (direct_out_b1000088_c4_s10_use_e4_exclude_c4_s10 + {{2{1'b0}}, arch_r4310});
wire [15:0] direct_out_b1000088_c4_s23_use_e4_exclude_c4_s23 = (lreg_b1000088_c1_s142_142[capture_b88_c1_s142_row_read_e4_age3_r0] ? arch_r4099 : direct_out_b1000088_c4_s22_use_e4_exclude_c4_s22);
wire [15:0] direct_out_b1000088_c4_s24_use_e4_exclude_c4_s24 = (lreg_b1000088_c1_s145_145[capture_b88_c1_s145_row_read_e4_age3_r0] ? direct_out_b1000088_c4_s23_use_e4_exclude_c4_s23 : direct_out_b1000088_c4_s0_use_e4_exclude_c4_s0);
wire [15:0] direct_out_b1000088_c4_s25_use_e4_exclude_c4_s25 = (lreg_b1000088_c1_s147_147[capture_b88_c1_s147_row_read_e4_age3_r0] ? arch_r4099 : direct_out_b1000088_c4_s0_use_e4_exclude_c4_s0);
assign direct_out_b1000088_c4_s26_use_e4_exclude_c4_s26 = (arch_r4309 ? direct_out_b1000088_c4_s24_use_e4_exclude_c4_s24 : direct_out_b1000088_c4_s25_use_e4_exclude_c4_s25);
wire [7:0] direct_out_b1000088_c4_s38_use_e4_exclude_c4_s38 = (direct_out_b1000088_c4_s37_use_e4_exclude_c4_s37 + {{2{1'b0}}, arch_r4318});
assign direct_out_b1000088_c4_s39_use_e4_exclude_c4_s39 = (arch_r4302 ? lreg_b1000088_c3_s78_78 : lreg_b1000088_c3_s79_79);
assign direct_out_b1000088_c4_s51_use_e4_exclude_c4_s51 = (direct_out_b1000088_c4_s50_use_e4_exclude_c4_s50 + {{2{1'b0}}, arch_r4311});
assign direct_out_b1000088_c4_s52_use_e4_exclude_c4_s52 = (direct_out_b1000088_c4_s48_use_e4_exclude_c4_s48 + {{2{1'b0}}, arch_r4312});
assign direct_out_b1000088_c4_s58_use_e4_exclude_c4_s58 = (direct_out_b1000088_c4_s49_use_e4_exclude_c4_s49 + {{2{1'b0}}, arch_r4310});
wire [15:0] direct_out_b1000088_c4_s62_use_e4_exclude_c4_s62 = (lreg_b1000088_c1_s144_144[capture_b88_c1_s144_row_read_e4_age3_r0] ? arch_r4099 : direct_out_b1000088_c4_s61_use_e4_exclude_c4_s61);
wire [15:0] direct_out_b1000088_c4_s63_use_e4_exclude_c4_s63 = (lreg_b1000088_c1_s146_146[capture_b88_c1_s146_row_read_e4_age3_r0] ? direct_out_b1000088_c4_s62_use_e4_exclude_c4_s62 : direct_out_b1000088_c4_s39_use_e4_exclude_c4_s39);
wire [15:0] direct_out_b1000088_c4_s64_use_e4_exclude_c4_s64 = (lreg_b1000088_c1_s148_148[capture_b88_c1_s148_row_read_e4_age3_r0] ? arch_r4099 : direct_out_b1000088_c4_s39_use_e4_exclude_c4_s39);
assign direct_out_b1000088_c4_s65_use_e4_exclude_c4_s65 = (arch_r4309 ? direct_out_b1000088_c4_s63_use_e4_exclude_c4_s63 : direct_out_b1000088_c4_s64_use_e4_exclude_c4_s64);
wire [7:0] direct_out_b1000088_c4_s77_use_e4_exclude_c4_s77 = (direct_out_b1000088_c4_s76_use_e4_exclude_c4_s76 + {{2{1'b0}}, arch_r4318});
assign direct_out_b1000088_c5_s0_use_e5_exclude_c5_s0 = (lreg_b1000088_c4_s35_35 + {{2{1'b0}}, arch_r4319});
assign direct_out_b1000088_c5_s3_use_e5_exclude_c5_s3 = ({{3{1'b0}}, lreg_b1000088_c4_s38_38} << 3);
assign direct_out_b1000088_c5_s6_use_e5_exclude_c5_s6 = (lreg_b1000088_c4_s36_36 + {{2{1'b0}}, arch_r4317});
wire [15:0] direct_out_b1000088_c5_s10_use_e5_exclude_c5_s10 = (lreg_b1000088_c1_s112_112[capture_b88_c1_s112_row_read_e5_age4_r0] ? arch_r4100 : direct_out_b1000088_c5_s9_use_e5_exclude_c5_s9);
wire [15:0] direct_out_b1000088_c5_s11_use_e5_exclude_c5_s11 = (lreg_b1000088_c1_s115_115[capture_b88_c1_s115_row_read_e5_age4_r0] ? direct_out_b1000088_c5_s10_use_e5_exclude_c5_s10 : lreg_b1000088_c4_s26_26);
wire [15:0] direct_out_b1000088_c5_s12_use_e5_exclude_c5_s12 = (lreg_b1000088_c1_s117_117[capture_b88_c1_s117_row_read_e5_age4_r0] ? arch_r4100 : lreg_b1000088_c4_s26_26);
wire [15:0] direct_out_b1000088_c5_s13_use_e5_exclude_c5_s13 = (arch_r4316 ? direct_out_b1000088_c5_s11_use_e5_exclude_c5_s11 : direct_out_b1000088_c5_s12_use_e5_exclude_c5_s12);
wire [15:0] direct_out_b1000088_c5_s14_use_e5_exclude_c5_s14 = (lreg_b1000088_c2_s32_32[capture_b88_c2_s32_row_read_e5_age3_r0] ? arch_r4101 : direct_out_b1000088_c5_s13_use_e5_exclude_c5_s13);
wire [15:0] direct_out_b1000088_c5_s15_use_e5_exclude_c5_s15 = (lreg_b1000088_c2_s26_26[capture_b88_c2_s26_row_read_e5_age3_r0] ? arch_r4102 : direct_out_b1000088_c5_s14_use_e5_exclude_c5_s14);
wire [15:0] direct_out_b1000088_c5_s16_use_e5_exclude_c5_s16 = (lreg_b1000088_c2_s20_20[capture_b88_c2_s20_row_read_e5_age3_r0] ? arch_r4103 : direct_out_b1000088_c5_s15_use_e5_exclude_c5_s15);
wire [15:0] direct_out_b1000088_c5_s17_use_e5_exclude_c5_s17 = (lreg_b1000088_c2_s14_14[capture_b88_c2_s14_row_read_e5_age3_r0] ? arch_r4104 : direct_out_b1000088_c5_s16_use_e5_exclude_c5_s16);
wire [15:0] direct_out_b1000088_c5_s18_use_e5_exclude_c5_s18 = (lreg_b1000088_c0_s327_327[capture_b88_c0_s327_row_read_e5_age5_r0] ? 16'd15871 : direct_out_b1000088_c5_s17_use_e5_exclude_c5_s17);
wire [15:0] direct_out_b1000088_c5_s19_use_e5_exclude_c5_s19 = (lreg_b1000088_c0_s351_351[capture_b88_c0_s351_row_read_e5_age5_r0] ? 16'd65288 : direct_out_b1000088_c5_s18_use_e5_exclude_c5_s18);
wire [15:0] direct_out_b1000088_c5_s20_use_e5_exclude_c5_s20 = (lreg_b1000088_c0_s373_373[capture_b88_c0_s373_row_read_e5_age5_r0] ? 16'd15871 : direct_out_b1000088_c5_s19_use_e5_exclude_c5_s19);
wire [15:0] direct_out_b1000088_c5_s21_use_e5_exclude_c5_s21 = (lreg_b1000088_c0_s387_387[capture_b88_c0_s387_row_read_e5_age5_r0] ? 16'd65288 : direct_out_b1000088_c5_s20_use_e5_exclude_c5_s20);
assign direct_out_b1000088_c5_s22_use_e5_exclude_c5_s22 = (lreg_b1000088_c4_s74_74 + {{2{1'b0}}, arch_r4319});
assign direct_out_b1000088_c5_s25_use_e5_exclude_c5_s25 = ({{3{1'b0}}, lreg_b1000088_c4_s77_77} << 3);
assign direct_out_b1000088_c5_s28_use_e5_exclude_c5_s28 = (lreg_b1000088_c4_s75_75 + {{2{1'b0}}, arch_r4317});
wire [15:0] direct_out_b1000088_c5_s32_use_e5_exclude_c5_s32 = (lreg_b1000088_c1_s114_114[capture_b88_c1_s114_row_read_e5_age4_r0] ? arch_r4100 : direct_out_b1000088_c5_s31_use_e5_exclude_c5_s31);
wire [15:0] direct_out_b1000088_c5_s33_use_e5_exclude_c5_s33 = (lreg_b1000088_c1_s116_116[capture_b88_c1_s116_row_read_e5_age4_r0] ? direct_out_b1000088_c5_s32_use_e5_exclude_c5_s32 : lreg_b1000088_c4_s65_65);
wire [15:0] direct_out_b1000088_c5_s34_use_e5_exclude_c5_s34 = (lreg_b1000088_c1_s118_118[capture_b88_c1_s118_row_read_e5_age4_r0] ? arch_r4100 : lreg_b1000088_c4_s65_65);
wire [15:0] direct_out_b1000088_c5_s35_use_e5_exclude_c5_s35 = (arch_r4316 ? direct_out_b1000088_c5_s33_use_e5_exclude_c5_s33 : direct_out_b1000088_c5_s34_use_e5_exclude_c5_s34);
wire [15:0] direct_out_b1000088_c5_s36_use_e5_exclude_c5_s36 = (lreg_b1000088_c2_s33_33[capture_b88_c2_s33_row_read_e5_age3_r0] ? arch_r4101 : direct_out_b1000088_c5_s35_use_e5_exclude_c5_s35);
wire [15:0] direct_out_b1000088_c5_s37_use_e5_exclude_c5_s37 = (lreg_b1000088_c2_s27_27[capture_b88_c2_s27_row_read_e5_age3_r0] ? arch_r4102 : direct_out_b1000088_c5_s36_use_e5_exclude_c5_s36);
wire [15:0] direct_out_b1000088_c5_s38_use_e5_exclude_c5_s38 = (lreg_b1000088_c2_s21_21[capture_b88_c2_s21_row_read_e5_age3_r0] ? arch_r4103 : direct_out_b1000088_c5_s37_use_e5_exclude_c5_s37);
wire [15:0] direct_out_b1000088_c5_s39_use_e5_exclude_c5_s39 = (lreg_b1000088_c2_s15_15[capture_b88_c2_s15_row_read_e5_age3_r0] ? arch_r4104 : direct_out_b1000088_c5_s38_use_e5_exclude_c5_s38);
wire [15:0] direct_out_b1000088_c5_s40_use_e5_exclude_c5_s40 = (lreg_b1000088_c0_s329_329[capture_b88_c0_s329_row_read_e5_age5_r0] ? 16'd15871 : direct_out_b1000088_c5_s39_use_e5_exclude_c5_s39);
wire [15:0] direct_out_b1000088_c5_s41_use_e5_exclude_c5_s41 = (lreg_b1000088_c0_s353_353[capture_b88_c0_s353_row_read_e5_age5_r0] ? 16'd65288 : direct_out_b1000088_c5_s40_use_e5_exclude_c5_s40);
wire [15:0] direct_out_b1000088_c5_s42_use_e5_exclude_c5_s42 = (lreg_b1000088_c0_s375_375[capture_b88_c0_s375_row_read_e5_age5_r0] ? 16'd15871 : direct_out_b1000088_c5_s41_use_e5_exclude_c5_s41);
wire [15:0] direct_out_b1000088_c5_s43_use_e5_exclude_c5_s43 = (lreg_b1000088_c0_s388_388[capture_b88_c0_s388_row_read_e5_age5_r0] ? 16'd65288 : direct_out_b1000088_c5_s42_use_e5_exclude_c5_s42);
wire [15:0] direct_out_b1000088_c5_s44_use_e5_exclude_c5_s44 = (lreg_b1000088_c1_s269_269[capture_b88_c1_s269_row_read_e5_age4_r0] ? direct_out_b1000088_c5_s21_use_e5_exclude_c5_s21 : lreg_b1000088_c1_s291_291[capture_b88_c1_s291_row_read_e5_age4_r0]);
wire [15:0] direct_out_b1000088_c5_s45_use_e5_exclude_c5_s45 = (lreg_b1000088_c1_s269_269[capture_b88_c1_s269_row_read_e5_age4_r0] ? direct_out_b1000088_c5_s43_use_e5_exclude_c5_s43 : lreg_b1000088_c1_s291_291[capture_b88_c1_s291_row_read_e5_age4_r0]);
wire [15:0] direct_out_b1000088_c5_s47_use_e5_exclude_c5_s47 = (lreg_b1000088_c1_s270_270[capture_b88_c1_s270_row_read_e5_age4_r0] ? bank_107_p0_rdata : direct_out_b1000088_c5_s44_use_e5_exclude_c5_s44);
wire [15:0] direct_out_b1000088_c5_s48_use_e5_exclude_c5_s48 = (lreg_b1000088_c1_s271_271[capture_b88_c1_s271_row_read_e5_age4_r0] ? bank_107_p0_rdata : direct_out_b1000088_c5_s45_use_e5_exclude_c5_s45);
wire [15:0] direct_out_b1000088_c5_s49_use_e5_exclude_c5_s49 = (lreg_b1000088_c2_s76_76[capture_b88_c2_s76_row_read_e5_age3_r0] ? direct_out_b1000088_c5_s47_use_e5_exclude_c5_s47 : lreg_b1000088_c1_s289_289[capture_b88_c1_s289_row_read_e5_age4_r0]);
wire [15:0] direct_out_b1000088_c5_s50_use_e5_exclude_c5_s50 = (lreg_b1000088_c2_s77_77[capture_b88_c2_s77_row_read_e5_age3_r0] ? direct_out_b1000088_c5_s48_use_e5_exclude_c5_s48 : lreg_b1000088_c1_s289_289[capture_b88_c1_s289_row_read_e5_age4_r0]);
wire [15:0] direct_out_b1000088_c5_s53_use_e5_exclude_c5_s53 = (lreg_b1000088_c0_s431_431[capture_b88_c0_s431_row_read_e5_age5_r0] ? 16'd15871 : direct_out_b1000088_c5_s49_use_e5_exclude_c5_s49);
wire [15:0] direct_out_b1000088_c5_s54_use_e5_exclude_c5_s54 = (lreg_b1000088_c0_s439_439[capture_b88_c0_s439_row_read_e5_age5_r0] ? 16'd0 : direct_out_b1000088_c5_s53_use_e5_exclude_c5_s53);
wire [31:0] direct_out_b1000088_c6_s0_use_e6_exclude_c6_s0 = ({{16{1'b0}}, lreg_b1000088_c5_s52_52} << 16);
wire [31:0] direct_out_b1000088_c6_s1_use_e6_exclude_c6_s1 = (lreg_b1000088_c0_s432_432[capture_b88_c0_s432_row_read_e6_age6_r0] ? 32'd1040121856 : direct_out_b1000088_c6_s0_use_e6_exclude_c6_s0);
wire [31:0] direct_out_b1000088_c6_s2_use_e6_exclude_c6_s2 = (lreg_b1000088_c0_s440_440[capture_b88_c0_s440_row_read_e6_age6_r0] ? 32'd0 : direct_out_b1000088_c6_s1_use_e6_exclude_c6_s1);
assign direct_out_b1000088_c6_s3_use_e6_exclude_c6_s3 = (lreg_b1000088_c0_s459_459[capture_b88_c0_s459_row_read_e6_age6_r0] ? 16'd65535 : lreg_b1000088_c5_s54_54);
assign direct_out_b1000088_c6_s4_use_e6_exclude_c6_s4 = (lreg_b1000088_c0_s460_460[capture_b88_c0_s460_row_read_e6_age6_r0] ? 32'd4294901760 : direct_out_b1000088_c6_s2_use_e6_exclude_c6_s2);
assign direct_out_b1000088_c6_s7_use_e6_exclude_c6_s7 = {{31{1'b0}}, lreg_b1000088_c0_s497_497[capture_b88_c0_s497_row_read_e6_age6_r0]};
wire direct_out_b1000089_c0_s2_use_e0_exclude_c0_s2 = ($unsigned(direct_out_b1000089_c0_s1_use_e0_exclude_c0_s1) < $unsigned({{27{1'b0}}, arch_r4261}));
assign direct_out_b1000089_c0_s3_use_e0_exclude_c0_s3 = ($unsigned(initial_r4364_read) < $unsigned({{20{1'b0}}, arch_r4129}));
wire [31:0] direct_out_b1000089_c0_s5_use_e0_exclude_c0_s5 = (initial_r4365_read + arch_r4124);
assign direct_out_b1000089_c0_s6_use_e0_exclude_c0_s6 = (arch_r4371 & direct_out_b1000089_c0_s2_use_e0_exclude_c0_s2);
wire [31:0] direct_out_b1000089_c0_s8_use_e0_exclude_c0_s8 = (arch_r4371 ? direct_out_b1000089_c0_s5_use_e0_exclude_c0_s5 : direct_out_b1000089_c0_s4_use_e0_exclude_c0_s4);
assign blk1000089_c0_branch_use_e0 = ($unsigned({{1{1'b0}}, direct_out_b1000089_c0_s0_use_e0_exclude_c0_s0}) == $unsigned({{27{1'b0}}, arch_r4361}));
assign blk1000090_r0_c0_commit = (blk1000090_r0_live & input_home_p0_present);
assign initial_r4481_read = (blk1000090_r0_first ? 9'd0 : arch_r4481);
assign direct_out_b1000090_c0_s1_use_e0_exclude_c0_s1 = (arch_r4233 + {{6{1'b0}}, initial_r4481_read});
assign blk1000091_c0_branch_use_e0 = (!(|{{17{1'b0}}, arch_r4231}));
wire direct_out_b1000092_c0_s0_use_e0_exclude_c0_s0 = ($unsigned({{17{1'b0}}, arch_r4231}) < $unsigned(32'd8192));
wire [13:0] direct_out_b1000092_c0_s1_use_e0_exclude_c0_s1 = (direct_out_b1000092_c0_s0_use_e0_exclude_c0_s0 ? arch_r4231[13:0] : 14'd8192);
assign blk1000093_r0_c0_commit = (blk1000093_r0_live & input_home_p0_present);
assign initial_r4484_read = (blk1000093_r0_first ? 14'd0 : arch_r4484);
wire [31:0] store_b94_c0_s0_payload_use_e0 = arch_r4485;
wire [31:0] store_b95_c0_s0_payload_use_e0 = arch_r4485;
assign blk1000096_c0_branch_use_e0 = ($unsigned({{17{1'b0}}, arch_r4231}) == $unsigned({{17{1'b0}}, direct_out_b1000096_c0_s0_use_e0_exclude_c0_s0}));
assign blk1000097_r0_c0_commit = (blk1000097_r0_live & input_home_p0_present);
assign initial_r4489_read = (blk1000097_r0_first ? 14'd0 : arch_r4489);
wire [31:0] store_b98_c0_s0_payload_use_e0 = arch_r4490;
wire [31:0] store_b99_c0_s0_payload_use_e0 = arch_r4490;
assign blk1000100_c0_branch_use_e0 = ($unsigned({{17{1'b0}}, arch_r4231}) == $unsigned({{17{1'b0}}, direct_out_b1000100_c0_s0_use_e0_exclude_c0_s0}));
assign blk1000101_r0_c0_commit = (blk1000101_r0_live & input_home_p0_present);
assign initial_r4494_read = (blk1000101_r0_first ? {{18{1'b0}}, arch_r4483} : arch_r4494);
assign initial_r4495_read = (blk1000101_r0_first ? 32'd0 : arch_r4495);
assign blk1000102_r0_c0_commit = (blk1000102_r0_live & input_home_p0_present);
assign initial_r4498_read = (blk1000102_r0_first ? 11'd0 : arch_r4498);
wire [31:0] store_b103_c0_s0_payload_use_e0 = arch_r4499;
wire [31:0] store_b104_c0_s0_payload_use_e0 = arch_r4499;
assign blk1000105_c0_branch_use_e0 = ($unsigned({{21{1'b0}}, arch_r4229}) == $unsigned({{21{1'b0}}, direct_out_b1000105_c0_s0_use_e0_exclude_c0_s0}));
assign blk1000106_r0_c0_commit = (blk1000106_r0_live & input_home_p0_present);
assign initial_r4502_read = (blk1000106_r0_first ? 11'd0 : arch_r4502);
wire [31:0] store_b107_c0_s0_payload_use_e0 = arch_r4503;
wire [31:0] store_b108_c0_s0_payload_use_e0 = arch_r4503;
assign blk1000109_c0_branch_use_e0 = ($unsigned({{21{1'b0}}, arch_r4229}) == $unsigned({{21{1'b0}}, direct_out_b1000109_c0_s0_use_e0_exclude_c0_s0}));
assign blk1000110_r0_c0_commit = (blk1000110_r0_live & input_home_p0_present);
assign initial_r4506_read = (blk1000110_r0_first ? 11'd0 : arch_r4506);
wire [31:0] store_b111_c0_s0_payload_use_e0 = arch_r4507;
wire [31:0] store_b112_c0_s0_payload_use_e0 = arch_r4507;
assign blk1000113_c0_branch_use_e0 = ($unsigned({{21{1'b0}}, arch_r4229}) == $unsigned({{21{1'b0}}, direct_out_b1000113_c0_s0_use_e0_exclude_c0_s0}));
assign blk1000114_r0_c0_commit = (blk1000114_r0_live & input_home_p0_present);
assign initial_r4510_read = (blk1000114_r0_first ? 11'd0 : arch_r4510);
wire [31:0] store_b115_c0_s0_payload_use_e0 = arch_r4511;
wire [31:0] store_b116_c0_s0_payload_use_e0 = arch_r4511;
assign blk1000117_c0_branch_use_e0 = ($unsigned({{21{1'b0}}, arch_r4229}) == $unsigned({{21{1'b0}}, direct_out_b1000117_c0_s0_use_e0_exclude_c0_s0}));
assign blk1000118_r0_c0_commit = (blk1000118_r0_live & input_home_p0_present);
assign initial_r4514_read = (blk1000118_r0_first ? 11'd0 : arch_r4514);
wire [31:0] store_b119_c0_s0_payload_use_e0 = arch_r4515;
wire [31:0] store_b120_c0_s0_payload_use_e0 = arch_r4515;
assign blk1000121_c0_branch_use_e0 = ($unsigned({{21{1'b0}}, arch_r4227}) == $unsigned({{21{1'b0}}, direct_out_b1000121_c0_s0_use_e0_exclude_c0_s0}));
assign blk1000122_r0_c0_commit = (blk1000122_r0_live & input_home_p0_present);
assign initial_r4518_read = (blk1000122_r0_first ? 11'd0 : arch_r4518);
wire [31:0] store_b123_c0_s0_payload_use_e0 = arch_r4519;
wire [31:0] store_b124_c0_s0_payload_use_e0 = arch_r4519;
assign blk1000125_c0_branch_use_e0 = ($unsigned({{21{1'b0}}, arch_r4227}) == $unsigned({{21{1'b0}}, direct_out_b1000125_c0_s0_use_e0_exclude_c0_s0}));
assign blk1000126_r0_c0_commit = (blk1000126_r0_live & input_home_p0_present);
assign initial_r4522_read = (blk1000126_r0_first ? 11'd0 : arch_r4522);
wire [31:0] store_b127_c0_s0_payload_use_e0 = arch_r4523;
wire [31:0] store_b128_c0_s0_payload_use_e0 = arch_r4523;
assign blk1000129_c0_branch_use_e0 = ($unsigned({{21{1'b0}}, arch_r4227}) == $unsigned({{21{1'b0}}, direct_out_b1000129_c0_s0_use_e0_exclude_c0_s0}));
assign blk1000130_r0_c0_commit = (blk1000130_r0_live & input_home_p0_present);
assign initial_r4526_read = (blk1000130_r0_first ? 11'd0 : arch_r4526);
wire [31:0] store_b131_c0_s0_payload_use_e0 = arch_r4527;
wire [31:0] store_b132_c0_s0_payload_use_e0 = arch_r4527;
assign blk1000133_c0_branch_use_e0 = ($unsigned({{21{1'b0}}, arch_r4227}) == $unsigned({{21{1'b0}}, direct_out_b1000133_c0_s0_use_e0_exclude_c0_s0}));
assign blk1000134_r0_c0_commit = (blk1000134_r0_live & input_home_p0_present);
assign initial_r4531_read = (blk1000134_r0_first ? arch_r4226 : arch_r4531);
assign initial_r4530_read = (blk1000134_r0_first ? arch_r4225 : arch_r4530);
assign initial_r4534_read = (blk1000135_r0_first ? 16'd0 : arch_r4534);
wire [31:0] store_b135_c0_s2_payload_use_e0 = arch_r4224;
wire direct_out_b1000136_c0_s0_use_e0_exclude_c0_s0 = ($unsigned(arch_r4137) < $unsigned(32'd64));
wire [31:0] direct_out_b1000136_c0_s1_use_e0_exclude_c0_s1 = (arch_r4137 + {{31{1'b0}}, direct_out_b1000136_c0_s0_use_e0_exclude_c0_s0});
wire [1:0] input_home_p0_next = ((input_home_p0_count - {{1{1'b0}}, input_home_p0_pop}) + {{1{1'b0}}, endpoint0_handshake});
wire operator0_body_slot0_done = (operator0_body_slot0_live & ($unsigned({{1{1'b0}}, operator0_body_slot0_age}) == $unsigned(2'd1)));
assign operator0_body_slot0_scalar1_owner0 = arch_r4131;
assign operator0_body_slot0_scalar2_owner0 = arch_r4286;
assign operator0_body_slot0_scalar3_owner0 = arch_r4239;
assign fu_c0_int_shift__w16__s16__u4__VLUT29_0_p0_arm0 = arch_r5531;
assign fu_c0_int_shift__w16__s16__u4__VLUT29_1_p0_arm0 = arch_r5531;
assign fu_c0_int_shift__w16__s16__u4__VLUT29_2_p0_arm0 = arch_r5527;
assign fu_c0_int_shift__w16__s16__u4__VLUT29_3_p0_arm0 = arch_r5527;
always @(posedge clk) begin
    if (!rst_n) scope_reset_n_q <= 1'd0;
    else scope_reset_n_q <= rst_n;
    if (!scope_reset_n_q) bank9_reset_ready_q <= 1'd0;
    else bank9_reset_ready_q <= (bank9_reset_ready_q | ($unsigned(bank9_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank9_reset_cycle_q <= 11'd0;
    else bank9_reset_cycle_q <= (bank9_reset_ready_q ? bank9_reset_cycle_q : (bank9_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank13_reset_ready_q <= 1'd0;
    else bank13_reset_ready_q <= (bank13_reset_ready_q | ($unsigned(bank13_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank13_reset_cycle_q <= 11'd0;
    else bank13_reset_cycle_q <= (bank13_reset_ready_q ? bank13_reset_cycle_q : (bank13_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank17_reset_ready_q <= 1'd0;
    else bank17_reset_ready_q <= (bank17_reset_ready_q | ($unsigned(bank17_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank17_reset_cycle_q <= 11'd0;
    else bank17_reset_cycle_q <= (bank17_reset_ready_q ? bank17_reset_cycle_q : (bank17_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank21_reset_ready_q <= 1'd0;
    else bank21_reset_ready_q <= (bank21_reset_ready_q | ($unsigned(bank21_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank21_reset_cycle_q <= 11'd0;
    else bank21_reset_cycle_q <= (bank21_reset_ready_q ? bank21_reset_cycle_q : (bank21_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank25_reset_ready_q <= 1'd0;
    else bank25_reset_ready_q <= (bank25_reset_ready_q | ($unsigned(bank25_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank25_reset_cycle_q <= 11'd0;
    else bank25_reset_cycle_q <= (bank25_reset_ready_q ? bank25_reset_cycle_q : (bank25_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank29_reset_ready_q <= 1'd0;
    else bank29_reset_ready_q <= (bank29_reset_ready_q | ($unsigned(bank29_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank29_reset_cycle_q <= 11'd0;
    else bank29_reset_cycle_q <= (bank29_reset_ready_q ? bank29_reset_cycle_q : (bank29_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank33_reset_ready_q <= 1'd0;
    else bank33_reset_ready_q <= (bank33_reset_ready_q | ($unsigned(bank33_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank33_reset_cycle_q <= 11'd0;
    else bank33_reset_cycle_q <= (bank33_reset_ready_q ? bank33_reset_cycle_q : (bank33_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank37_reset_ready_q <= 1'd0;
    else bank37_reset_ready_q <= (bank37_reset_ready_q | ($unsigned(bank37_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank37_reset_cycle_q <= 11'd0;
    else bank37_reset_cycle_q <= (bank37_reset_ready_q ? bank37_reset_cycle_q : (bank37_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank41_reset_ready_q <= 1'd0;
    else bank41_reset_ready_q <= (bank41_reset_ready_q | ($unsigned(bank41_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank41_reset_cycle_q <= 11'd0;
    else bank41_reset_cycle_q <= (bank41_reset_ready_q ? bank41_reset_cycle_q : (bank41_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank45_reset_ready_q <= 1'd0;
    else bank45_reset_ready_q <= (bank45_reset_ready_q | ($unsigned(bank45_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank45_reset_cycle_q <= 11'd0;
    else bank45_reset_cycle_q <= (bank45_reset_ready_q ? bank45_reset_cycle_q : (bank45_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank49_reset_ready_q <= 1'd0;
    else bank49_reset_ready_q <= (bank49_reset_ready_q | ($unsigned(bank49_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank49_reset_cycle_q <= 11'd0;
    else bank49_reset_cycle_q <= (bank49_reset_ready_q ? bank49_reset_cycle_q : (bank49_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank53_reset_ready_q <= 1'd0;
    else bank53_reset_ready_q <= (bank53_reset_ready_q | ($unsigned(bank53_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank53_reset_cycle_q <= 11'd0;
    else bank53_reset_cycle_q <= (bank53_reset_ready_q ? bank53_reset_cycle_q : (bank53_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank57_reset_ready_q <= 1'd0;
    else bank57_reset_ready_q <= (bank57_reset_ready_q | ($unsigned(bank57_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank57_reset_cycle_q <= 11'd0;
    else bank57_reset_cycle_q <= (bank57_reset_ready_q ? bank57_reset_cycle_q : (bank57_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank61_reset_ready_q <= 1'd0;
    else bank61_reset_ready_q <= (bank61_reset_ready_q | ($unsigned(bank61_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank61_reset_cycle_q <= 11'd0;
    else bank61_reset_cycle_q <= (bank61_reset_ready_q ? bank61_reset_cycle_q : (bank61_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank65_reset_ready_q <= 1'd0;
    else bank65_reset_ready_q <= (bank65_reset_ready_q | ($unsigned(bank65_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank65_reset_cycle_q <= 11'd0;
    else bank65_reset_cycle_q <= (bank65_reset_ready_q ? bank65_reset_cycle_q : (bank65_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank69_reset_ready_q <= 1'd0;
    else bank69_reset_ready_q <= (bank69_reset_ready_q | ($unsigned(bank69_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank69_reset_cycle_q <= 11'd0;
    else bank69_reset_cycle_q <= (bank69_reset_ready_q ? bank69_reset_cycle_q : (bank69_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank72_reset_ready_q <= 1'd0;
    else bank72_reset_ready_q <= (bank72_reset_ready_q | ($unsigned(bank72_reset_cycle_q) == $unsigned(13'd4095)));
    if (!scope_reset_n_q) bank72_reset_cycle_q <= 13'd0;
    else bank72_reset_cycle_q <= (bank72_reset_ready_q ? bank72_reset_cycle_q : (bank72_reset_cycle_q + 13'd1));
    if (!scope_reset_n_q) bank76_reset_ready_q <= 1'd0;
    else bank76_reset_ready_q <= (bank76_reset_ready_q | ($unsigned(bank76_reset_cycle_q) == $unsigned(13'd4095)));
    if (!scope_reset_n_q) bank76_reset_cycle_q <= 13'd0;
    else bank76_reset_cycle_q <= (bank76_reset_ready_q ? bank76_reset_cycle_q : (bank76_reset_cycle_q + 13'd1));
    if (!scope_reset_n_q) bank80_reset_ready_q <= 1'd0;
    else bank80_reset_ready_q <= (bank80_reset_ready_q | ($unsigned(bank80_reset_cycle_q) == $unsigned(13'd4095)));
    if (!scope_reset_n_q) bank80_reset_cycle_q <= 13'd0;
    else bank80_reset_cycle_q <= (bank80_reset_ready_q ? bank80_reset_cycle_q : (bank80_reset_cycle_q + 13'd1));
    if (!scope_reset_n_q) bank88_reset_ready_q <= 1'd0;
    else bank88_reset_ready_q <= (bank88_reset_ready_q | ($unsigned(bank88_reset_cycle_q) == $unsigned(14'd8191)));
    if (!scope_reset_n_q) bank88_reset_cycle_q <= 14'd0;
    else bank88_reset_cycle_q <= (bank88_reset_ready_q ? bank88_reset_cycle_q : (bank88_reset_cycle_q + 14'd1));
    if (!scope_reset_n_q) blk1000088_admission_first_q <= 1'd1;
    else blk1000088_admission_first_q <= (blk1000088_r0_admit ? blk1000088_admission_last_token : blk1000088_admission_first_q);
    if (!scope_reset_n_q) blk1000088_token_first_s0 <= 1'd0;
    else blk1000088_token_first_s0 <= blk1000088_admission_first;
    if (!scope_reset_n_q) blk1000088_token_first_s1 <= 1'd0;
    else blk1000088_token_first_s1 <= blk1000088_token_first_s0;
    if (!scope_reset_n_q) blk1000088_token_first_s2 <= 1'd0;
    else blk1000088_token_first_s2 <= blk1000088_token_first_s1;
    if (!scope_reset_n_q) blk1000088_token_first_s3 <= 1'd0;
    else blk1000088_token_first_s3 <= blk1000088_token_first_s2;
    if (!scope_reset_n_q) blk1000088_token_first_s4 <= 1'd0;
    else blk1000088_token_first_s4 <= blk1000088_token_first_s3;
    if (!scope_reset_n_q) blk1000088_token_first_s5 <= 1'd0;
    else blk1000088_token_first_s5 <= blk1000088_token_first_s4;
    if (!scope_reset_n_q) blk1000088_token_first_s6 <= 1'd0;
    else blk1000088_token_first_s6 <= blk1000088_token_first_s5;
    if (!scope_reset_n_q) blk1000088_token_last_token_s0 <= 1'd0;
    else blk1000088_token_last_token_s0 <= blk1000088_admission_last_token;
    if (!scope_reset_n_q) blk1000088_token_last_token_s1 <= 1'd0;
    else blk1000088_token_last_token_s1 <= blk1000088_token_last_token_s0;
    if (!scope_reset_n_q) blk1000088_token_last_token_s2 <= 1'd0;
    else blk1000088_token_last_token_s2 <= blk1000088_token_last_token_s1;
    if (!scope_reset_n_q) blk1000088_token_last_token_s3 <= 1'd0;
    else blk1000088_token_last_token_s3 <= blk1000088_token_last_token_s2;
    if (!scope_reset_n_q) blk1000088_token_last_token_s4 <= 1'd0;
    else blk1000088_token_last_token_s4 <= blk1000088_token_last_token_s3;
    if (!scope_reset_n_q) blk1000088_token_last_token_s5 <= 1'd0;
    else blk1000088_token_last_token_s5 <= blk1000088_token_last_token_s4;
    if (!scope_reset_n_q) blk1000088_token_last_token_s6 <= 1'd0;
    else blk1000088_token_last_token_s6 <= blk1000088_token_last_token_s5;
    if (!scope_reset_n_q) blk1000088_r0_pending_q <= 1'd1;
    else blk1000088_r0_pending_q <= (blk1000088_r0_reset ? 1'd1 : (blk1000088_r0_pending_q & (!(blk1000088_r0_admit & blk1000088_admission_last_use_e0))));
    if (!scope_reset_n_q) launch_seen_q <= 1'd0;
    else launch_seen_q <= (launch_seen_q | control_pin_launch_level);
    if (!scope_reset_n_q) blk1000001_r0_token_q <= 1'd0;
    else blk1000001_r0_token_q <= ((blk1000001_r0_token_q & (!blk1000001_r0_live)) | (control_pin_launch_level & (!launch_seen_q)));
    if (!scope_reset_n_q) blk1000016_r0_token_q <= 1'd0;
    else blk1000016_r0_token_q <= (blk1000001_r0_live | (blk1000016_r0_token_q & (!blk1000016_r0_live)));
    if (!scope_reset_n_q) blk1000017_r0_token_q <= 1'd0;
    else blk1000017_r0_token_q <= (blk1000135_r0_take_0 | (blk1000017_r0_token_q & (!blk1000017_r0_live)));
    if (!scope_reset_n_q) blk1000018_r0_token_q <= 1'd0;
    else blk1000018_r0_token_q <= (blk1000134_r0_take_0 | (blk1000018_r0_token_q & (!blk1000018_r0_live)));
    if (!scope_reset_n_q) blk1000019_r0_token_q <= 1'd0;
    else blk1000019_r0_token_q <= (blk1000133_r0_take_0 | (blk1000019_r0_token_q & (!blk1000019_r0_live)));
    if (!scope_reset_n_q) blk1000020_r0_token_q <= 1'd0;
    else blk1000020_r0_token_q <= (blk1000129_r0_take_0 | (blk1000020_r0_token_q & (!blk1000020_r0_live)));
    if (!scope_reset_n_q) blk1000021_r0_token_q <= 1'd0;
    else blk1000021_r0_token_q <= (blk1000125_r0_take_0 | (blk1000021_r0_token_q & (!blk1000021_r0_live)));
    if (!scope_reset_n_q) blk1000022_r0_token_q <= 1'd0;
    else blk1000022_r0_token_q <= (blk1000121_r0_take_0 | (blk1000022_r0_token_q & (!blk1000022_r0_live)));
    if (!scope_reset_n_q) blk1000023_r0_token_q <= 1'd0;
    else blk1000023_r0_token_q <= (blk1000117_r0_take_0 | (blk1000023_r0_token_q & (!blk1000023_r0_live)));
    if (!scope_reset_n_q) blk1000024_r0_token_q <= 1'd0;
    else blk1000024_r0_token_q <= (blk1000113_r0_take_0 | (blk1000024_r0_token_q & (!blk1000024_r0_live)));
    if (!scope_reset_n_q) blk1000025_r0_token_q <= 1'd0;
    else blk1000025_r0_token_q <= (blk1000109_r0_take_0 | (blk1000025_r0_token_q & (!blk1000025_r0_live)));
    if (!scope_reset_n_q) blk1000026_r0_token_q <= 1'd0;
    else blk1000026_r0_token_q <= (blk1000105_r0_take_0 | (blk1000026_r0_token_q & (!blk1000026_r0_live)));
    if (!scope_reset_n_q) blk1000027_r0_token_q <= 1'd0;
    else blk1000027_r0_token_q <= (blk1000096_r0_take_0 | (blk1000027_r0_token_q & (!blk1000027_r0_live)));
    if (!scope_reset_n_q) blk1000028_r0_token_q <= 1'd0;
    else blk1000028_r0_token_q <= (blk1000101_r0_take_0 | (blk1000028_r0_token_q & (!blk1000028_r0_live)));
    if (!scope_reset_n_q) blk1000029_r0_token_q <= 1'd0;
    else blk1000029_r0_token_q <= (blk1000100_r0_take_0 | (blk1000029_r0_token_q & (!blk1000029_r0_live)));
    if (!scope_reset_n_q) blk1000030_r0_token_q <= 1'd0;
    else blk1000030_r0_token_q <= (blk1000085_r0_take_0 | (blk1000030_r0_token_q & (!blk1000030_r0_live)));
    if (!scope_reset_n_q) blk1000031_r0_token_q <= 1'd0;
    else blk1000031_r0_token_q <= ((blk1000016_r0_live | blk1000044_r0_live) | (blk1000031_r0_token_q & (!(blk1000031_r0_take_0 | blk1000031_r0_take_1))));
    if (!scope_reset_n_q) blk1000032_r0_token_q <= 1'd0;
    else blk1000032_r0_token_q <= (blk1000031_r0_take_1 | (blk1000032_r0_token_q & (!(blk1000032_r0_take_0 | blk1000032_r0_take_1))));
    if (!scope_reset_n_q) blk1000033_r0_token_q <= 1'd0;
    else blk1000033_r0_token_q <= (blk1000032_r0_take_1 | (blk1000033_r0_token_q & (!(blk1000033_r0_take_0 | blk1000033_r0_take_1))));
    if (!scope_reset_n_q) blk1000034_r0_token_q <= 1'd0;
    else blk1000034_r0_token_q <= (blk1000033_r0_take_1 | (blk1000034_r0_token_q & (!(blk1000034_r0_take_0 | blk1000034_r0_take_1))));
    if (!scope_reset_n_q) blk1000035_r0_token_q <= 1'd0;
    else blk1000035_r0_token_q <= (blk1000032_r0_take_0 | (blk1000035_r0_token_q & (!(blk1000035_r0_take_0 | blk1000035_r0_take_1))));
    if (!scope_reset_n_q) blk1000036_r0_token_q <= 1'd0;
    else blk1000036_r0_token_q <= (blk1000035_r0_take_1 | (blk1000036_r0_token_q & (!(blk1000036_r0_take_0 | blk1000036_r0_take_1))));
    if (!scope_reset_n_q) blk1000037_r0_token_q <= 1'd0;
    else blk1000037_r0_token_q <= (blk1000031_r0_take_0 | (blk1000037_r0_token_q & (!(blk1000037_r0_take_0 | blk1000037_r0_take_1))));
    if (!scope_reset_n_q) blk1000038_r0_token_q <= 1'd0;
    else blk1000038_r0_token_q <= (blk1000037_r0_take_1 | (blk1000038_r0_token_q & (!(blk1000038_r0_take_0 | blk1000038_r0_take_1))));
    if (!scope_reset_n_q) blk1000039_r0_token_q <= 1'd0;
    else blk1000039_r0_token_q <= (blk1000038_r0_take_1 | (blk1000039_r0_token_q & (!(blk1000039_r0_take_0 | blk1000039_r0_take_1))));
    if (!scope_reset_n_q) blk1000040_r0_token_q <= 1'd0;
    else blk1000040_r0_token_q <= (blk1000037_r0_take_0 | (blk1000040_r0_token_q & (!(blk1000040_r0_take_0 | blk1000040_r0_take_1))));
    if (!scope_reset_n_q) blk1000041_r0_token_q <= 1'd0;
    else blk1000041_r0_token_q <= (blk1000040_r0_take_1 | (blk1000041_r0_token_q & (!(blk1000041_r0_take_0 | blk1000041_r0_take_1))));
    if (!scope_reset_n_q) blk1000042_r0_token_q <= 1'd0;
    else blk1000042_r0_token_q <= (blk1000041_r0_take_1 | (blk1000042_r0_token_q & (!(blk1000042_r0_take_0 | blk1000042_r0_take_1))));
    if (!scope_reset_n_q) blk1000044_r0_token_q <= 1'd0;
    else blk1000044_r0_token_q <= ((((((((((((((((((((((((((((((((((blk1000017_r0_live | blk1000018_r0_live) | blk1000019_r0_live) | blk1000020_r0_live) | blk1000021_r0_live) | blk1000022_r0_live) | blk1000023_r0_live) | blk1000024_r0_live) | blk1000025_r0_live) | blk1000026_r0_live) | blk1000027_r0_live) | blk1000028_r0_live) | blk1000029_r0_live) | blk1000030_r0_live) | blk1000034_r0_take_1) | blk1000036_r0_take_1) | blk1000039_r0_take_1) | blk1000040_r0_take_0) | blk1000042_r0_take_1) | blk1000045_r0_c24_active) | blk1000047_r0_take_0) | blk1000054_r0_take_0) | blk1000056_r0_take_0) | blk1000058_r0_take_0) | blk1000060_r0_take_0) | blk1000067_r0_take_0) | blk1000069_r0_take_0) | blk1000071_r0_take_0) | blk1000073_r0_take_0) | blk1000077_r0_take_0) | blk1000079_r0_take_0) | blk1000083_r0_take_0) | blk1000091_r0_take_0) | blk1000136_r0_live) | (blk1000044_r0_token_q & (!blk1000044_r0_live)));
    if (!scope_reset_n_q) blk1000045_r0_token_q <= 1'd0;
    else blk1000045_r0_token_q <= (blk1000033_r0_take_0 | (blk1000045_r0_token_q & (!blk1000045_r0_c24_active)));
    if (!scope_reset_n_q) blk1000046_r0_token_q <= 1'd0;
    else blk1000046_r0_token_q <= (blk1000034_r0_take_0 | (blk1000046_r0_token_q & (!blk1000046_r0_c0_commit)));
    if (!scope_reset_n_q) blk1000047_r0_token_q <= 1'd0;
    else blk1000047_r0_token_q <= (blk1000035_r0_take_0 | (blk1000047_r0_token_q & (!(blk1000047_r0_take_0 | blk1000047_r0_take_1))));
    if (!scope_reset_n_q) blk1000049_r0_token_q <= 1'd0;
    else blk1000049_r0_token_q <= (blk1000036_r0_take_0 | (blk1000049_r0_token_q & (!(blk1000049_r0_take_0 | blk1000049_r0_take_1))));
    if (!scope_reset_n_q) blk1000050_r0_token_q <= 1'd0;
    else blk1000050_r0_token_q <= (blk1000049_r0_take_1 | (blk1000050_r0_token_q & (!(blk1000050_r0_take_0 | blk1000050_r0_take_1))));
    if (!scope_reset_n_q) blk1000052_r0_token_q <= 1'd0;
    else blk1000052_r0_token_q <= (blk1000049_r0_take_0 | (blk1000052_r0_token_q & (!(blk1000052_r0_take_0 | blk1000052_r0_take_1))));
    if (!scope_reset_n_q) blk1000054_r0_token_q <= 1'd0;
    else blk1000054_r0_token_q <= (blk1000052_r0_take_1 | (blk1000054_r0_token_q & (!(blk1000054_r0_take_0 | blk1000054_r0_take_1))));
    if (!scope_reset_n_q) blk1000056_r0_token_q <= 1'd0;
    else blk1000056_r0_token_q <= (blk1000052_r0_take_0 | (blk1000056_r0_token_q & (!(blk1000056_r0_take_0 | blk1000056_r0_take_1))));
    if (!scope_reset_n_q) blk1000058_r0_token_q <= 1'd0;
    else blk1000058_r0_token_q <= (blk1000050_r0_take_1 | (blk1000058_r0_token_q & (!(blk1000058_r0_take_0 | blk1000058_r0_take_1))));
    if (!scope_reset_n_q) blk1000060_r0_token_q <= 1'd0;
    else blk1000060_r0_token_q <= (blk1000050_r0_take_0 | (blk1000060_r0_token_q & (!(blk1000060_r0_take_0 | blk1000060_r0_take_1))));
    if (!scope_reset_n_q) blk1000062_r0_token_q <= 1'd0;
    else blk1000062_r0_token_q <= (blk1000038_r0_take_0 | (blk1000062_r0_token_q & (!(blk1000062_r0_take_0 | blk1000062_r0_take_1))));
    if (!scope_reset_n_q) blk1000063_r0_token_q <= 1'd0;
    else blk1000063_r0_token_q <= (blk1000062_r0_take_1 | (blk1000063_r0_token_q & (!(blk1000063_r0_take_0 | blk1000063_r0_take_1))));
    if (!scope_reset_n_q) blk1000065_r0_token_q <= 1'd0;
    else blk1000065_r0_token_q <= (blk1000062_r0_take_0 | (blk1000065_r0_token_q & (!(blk1000065_r0_take_0 | blk1000065_r0_take_1))));
    if (!scope_reset_n_q) blk1000067_r0_token_q <= 1'd0;
    else blk1000067_r0_token_q <= (blk1000065_r0_take_1 | (blk1000067_r0_token_q & (!(blk1000067_r0_take_0 | blk1000067_r0_take_1))));
    if (!scope_reset_n_q) blk1000069_r0_token_q <= 1'd0;
    else blk1000069_r0_token_q <= (blk1000065_r0_take_0 | (blk1000069_r0_token_q & (!(blk1000069_r0_take_0 | blk1000069_r0_take_1))));
    if (!scope_reset_n_q) blk1000071_r0_token_q <= 1'd0;
    else blk1000071_r0_token_q <= (blk1000063_r0_take_1 | (blk1000071_r0_token_q & (!(blk1000071_r0_take_0 | blk1000071_r0_take_1))));
    if (!scope_reset_n_q) blk1000073_r0_token_q <= 1'd0;
    else blk1000073_r0_token_q <= (blk1000063_r0_take_0 | (blk1000073_r0_token_q & (!(blk1000073_r0_take_0 | blk1000073_r0_take_1))));
    if (!scope_reset_n_q) blk1000075_r0_token_q <= 1'd0;
    else blk1000075_r0_token_q <= (blk1000039_r0_take_0 | (blk1000075_r0_token_q & (!(blk1000075_r0_take_0 | blk1000075_r0_take_1))));
    if (!scope_reset_n_q) blk1000076_r0_token_q <= 1'd0;
    else blk1000076_r0_token_q <= (blk1000075_r0_take_1 | (blk1000076_r0_token_q & (!(blk1000076_r0_take_0 | blk1000076_r0_take_1))));
    if (!scope_reset_n_q) blk1000077_r0_token_q <= 1'd0;
    else blk1000077_r0_token_q <= (blk1000076_r0_take_1 | (blk1000077_r0_token_q & (!(blk1000077_r0_take_0 | blk1000077_r0_take_1))));
    if (!scope_reset_n_q) blk1000079_r0_token_q <= 1'd0;
    else blk1000079_r0_token_q <= (blk1000076_r0_take_0 | (blk1000079_r0_token_q & (!(blk1000079_r0_take_0 | blk1000079_r0_take_1))));
    if (!scope_reset_n_q) blk1000082_r0_token_q <= 1'd0;
    else blk1000082_r0_token_q <= (blk1000041_r0_take_0 | (blk1000082_r0_token_q & (!blk1000082_r0_live)));
    if (!scope_reset_n_q) blk1000083_r0_token_q <= 1'd0;
    else blk1000083_r0_token_q <= (blk1000042_r0_take_0 | (blk1000083_r0_token_q & (!(blk1000083_r0_take_0 | blk1000083_r0_take_1))));
    if (!scope_reset_n_q) blk1000084_r0_token_q <= 1'd0;
    else blk1000084_r0_token_q <= (blk1000083_r0_take_1 | (blk1000084_r0_token_q & (!blk1000084_r0_live)));
    if (!scope_reset_n_q) blk1000085_r0_token_q <= 1'd0;
    else blk1000085_r0_token_q <= (blk1000089_r0_take_0 | (blk1000085_r0_token_q & (!(blk1000085_r0_take_0 | blk1000085_r0_take_1))));
    if (!scope_reset_n_q) blk1000086_r0_first_q <= 1'd1;
    else blk1000086_r0_first_q <= ((blk1000086_r0_first_q | blk1000084_r0_live) & (!blk1000085_r0_take_1));
    if (!scope_reset_n_q) blk1000086_r0_token_q <= 1'd0;
    else blk1000086_r0_token_q <= ((blk1000084_r0_live | blk1000085_r0_take_1) | (blk1000086_r0_token_q & (!blk1000086_r0_c0_commit)));
    if (!scope_reset_n_q) blk1000087_r0_first_q <= 1'd1;
    else blk1000087_r0_first_q <= ((blk1000087_r0_first_q | blk1000086_r0_c0_commit) & (!blk1000089_r0_take_1));
    if (!scope_reset_n_q) blk1000087_r0_token_q <= 1'd0;
    else blk1000087_r0_token_q <= ((blk1000086_r0_c0_commit | blk1000089_r0_take_1) | (blk1000087_r0_token_q & (!blk1000087_r0_c1_active)));
    if (!scope_reset_n_q) blk1000088_r0_token_q <= 1'd0;
    else blk1000088_r0_token_q <= (blk1000087_r0_c1_active | (blk1000088_r0_token_q & (!blk1000088_r0_take_0)));
    if (!scope_reset_n_q) blk1000088_valid_q <= 7'd0;
    else blk1000088_valid_q <= blk1000088_valid_next_use_e0;
    if (!scope_reset_n_q) blk1000088_admission_index_q <= 11'd0;
    else blk1000088_admission_index_q <= (blk1000088_r0_admit ? blk1000088_admission_next_use_e0 : blk1000088_admission_index_q);
    if (!scope_reset_n_q) blk1000088_admission_started_q <= 1'd0;
    else blk1000088_admission_started_q <= (blk1000088_r0_admit ? (!blk1000088_admission_last_use_e0) : blk1000088_admission_started_q);
    if (!scope_reset_n_q) blk1000089_r0_token_q <= 1'd0;
    else blk1000089_r0_token_q <= (blk1000088_r0_take_0 | (blk1000089_r0_token_q & (!(blk1000089_r0_take_0 | blk1000089_r0_take_1))));
    if (!scope_reset_n_q) blk1000090_r0_first_q <= 1'd1;
    else blk1000090_r0_first_q <= ((blk1000090_r0_first_q | blk1000082_r0_live) & (!blk1000090_r0_take_1));
    if (!scope_reset_n_q) blk1000090_r0_token_q <= 1'd0;
    else blk1000090_r0_token_q <= ((blk1000082_r0_live | blk1000090_r0_take_1) | (blk1000090_r0_token_q & (!(blk1000090_r0_take_0 | blk1000090_r0_take_1))));
    if (!scope_reset_n_q) blk1000091_r0_token_q <= 1'd0;
    else blk1000091_r0_token_q <= (blk1000075_r0_take_0 | (blk1000091_r0_token_q & (!(blk1000091_r0_take_0 | blk1000091_r0_take_1))));
    if (!scope_reset_n_q) blk1000092_r0_token_q <= 1'd0;
    else blk1000092_r0_token_q <= (blk1000091_r0_take_1 | (blk1000092_r0_token_q & (!blk1000092_r0_live)));
    if (!scope_reset_n_q) blk1000093_r0_first_q <= 1'd1;
    else blk1000093_r0_first_q <= ((blk1000093_r0_first_q | blk1000079_r0_take_1) & (!blk1000096_r0_take_1));
    if (!scope_reset_n_q) blk1000093_r0_token_q <= 1'd0;
    else blk1000093_r0_token_q <= ((blk1000079_r0_take_1 | blk1000096_r0_take_1) | (blk1000093_r0_token_q & (!(blk1000093_r0_take_0 | blk1000093_r0_take_1))));
    if (!scope_reset_n_q) blk1000094_r0_token_q <= 1'd0;
    else blk1000094_r0_token_q <= (blk1000093_r0_take_1 | (blk1000094_r0_token_q & (!blk1000094_r0_live)));
    if (!scope_reset_n_q) blk1000095_r0_token_q <= 1'd0;
    else blk1000095_r0_token_q <= (blk1000093_r0_take_0 | (blk1000095_r0_token_q & (!blk1000095_r0_live)));
    if (!scope_reset_n_q) blk1000096_r0_token_q <= 1'd0;
    else blk1000096_r0_token_q <= ((blk1000094_r0_live | blk1000095_r0_live) | (blk1000096_r0_token_q & (!(blk1000096_r0_take_0 | blk1000096_r0_take_1))));
    if (!scope_reset_n_q) blk1000097_r0_first_q <= 1'd1;
    else blk1000097_r0_first_q <= ((blk1000097_r0_first_q | blk1000077_r0_take_1) & (!blk1000100_r0_take_1));
    if (!scope_reset_n_q) blk1000097_r0_token_q <= 1'd0;
    else blk1000097_r0_token_q <= ((blk1000077_r0_take_1 | blk1000100_r0_take_1) | (blk1000097_r0_token_q & (!(blk1000097_r0_take_0 | blk1000097_r0_take_1))));
    if (!scope_reset_n_q) blk1000098_r0_token_q <= 1'd0;
    else blk1000098_r0_token_q <= (blk1000097_r0_take_1 | (blk1000098_r0_token_q & (!blk1000098_r0_live)));
    if (!scope_reset_n_q) blk1000099_r0_token_q <= 1'd0;
    else blk1000099_r0_token_q <= (blk1000097_r0_take_0 | (blk1000099_r0_token_q & (!blk1000099_r0_live)));
    if (!scope_reset_n_q) blk1000100_r0_token_q <= 1'd0;
    else blk1000100_r0_token_q <= ((blk1000098_r0_live | blk1000099_r0_live) | (blk1000100_r0_token_q & (!(blk1000100_r0_take_0 | blk1000100_r0_take_1))));
    if (!scope_reset_n_q) blk1000101_r0_first_q <= 1'd1;
    else blk1000101_r0_first_q <= ((blk1000101_r0_first_q | blk1000092_r0_live) & (!blk1000101_r0_take_1));
    if (!scope_reset_n_q) blk1000101_r0_token_q <= 1'd0;
    else blk1000101_r0_token_q <= ((blk1000092_r0_live | blk1000101_r0_take_1) | (blk1000101_r0_token_q & (!(blk1000101_r0_take_0 | blk1000101_r0_take_1))));
    if (!scope_reset_n_q) blk1000102_r0_first_q <= 1'd1;
    else blk1000102_r0_first_q <= ((blk1000102_r0_first_q | blk1000067_r0_take_1) & (!blk1000105_r0_take_1));
    if (!scope_reset_n_q) blk1000102_r0_token_q <= 1'd0;
    else blk1000102_r0_token_q <= ((blk1000067_r0_take_1 | blk1000105_r0_take_1) | (blk1000102_r0_token_q & (!(blk1000102_r0_take_0 | blk1000102_r0_take_1))));
    if (!scope_reset_n_q) blk1000103_r0_token_q <= 1'd0;
    else blk1000103_r0_token_q <= (blk1000102_r0_take_1 | (blk1000103_r0_token_q & (!blk1000103_r0_live)));
    if (!scope_reset_n_q) blk1000104_r0_token_q <= 1'd0;
    else blk1000104_r0_token_q <= (blk1000102_r0_take_0 | (blk1000104_r0_token_q & (!blk1000104_r0_live)));
    if (!scope_reset_n_q) blk1000105_r0_token_q <= 1'd0;
    else blk1000105_r0_token_q <= ((blk1000103_r0_live | blk1000104_r0_live) | (blk1000105_r0_token_q & (!(blk1000105_r0_take_0 | blk1000105_r0_take_1))));
    if (!scope_reset_n_q) blk1000106_r0_first_q <= 1'd1;
    else blk1000106_r0_first_q <= ((blk1000106_r0_first_q | blk1000069_r0_take_1) & (!blk1000109_r0_take_1));
    if (!scope_reset_n_q) blk1000106_r0_token_q <= 1'd0;
    else blk1000106_r0_token_q <= ((blk1000069_r0_take_1 | blk1000109_r0_take_1) | (blk1000106_r0_token_q & (!(blk1000106_r0_take_0 | blk1000106_r0_take_1))));
    if (!scope_reset_n_q) blk1000107_r0_token_q <= 1'd0;
    else blk1000107_r0_token_q <= (blk1000106_r0_take_1 | (blk1000107_r0_token_q & (!blk1000107_r0_live)));
    if (!scope_reset_n_q) blk1000108_r0_token_q <= 1'd0;
    else blk1000108_r0_token_q <= (blk1000106_r0_take_0 | (blk1000108_r0_token_q & (!blk1000108_r0_live)));
    if (!scope_reset_n_q) blk1000109_r0_token_q <= 1'd0;
    else blk1000109_r0_token_q <= ((blk1000107_r0_live | blk1000108_r0_live) | (blk1000109_r0_token_q & (!(blk1000109_r0_take_0 | blk1000109_r0_take_1))));
    if (!scope_reset_n_q) blk1000110_r0_first_q <= 1'd1;
    else blk1000110_r0_first_q <= ((blk1000110_r0_first_q | blk1000071_r0_take_1) & (!blk1000113_r0_take_1));
    if (!scope_reset_n_q) blk1000110_r0_token_q <= 1'd0;
    else blk1000110_r0_token_q <= ((blk1000071_r0_take_1 | blk1000113_r0_take_1) | (blk1000110_r0_token_q & (!(blk1000110_r0_take_0 | blk1000110_r0_take_1))));
    if (!scope_reset_n_q) blk1000111_r0_token_q <= 1'd0;
    else blk1000111_r0_token_q <= (blk1000110_r0_take_1 | (blk1000111_r0_token_q & (!blk1000111_r0_live)));
    if (!scope_reset_n_q) blk1000112_r0_token_q <= 1'd0;
    else blk1000112_r0_token_q <= (blk1000110_r0_take_0 | (blk1000112_r0_token_q & (!blk1000112_r0_live)));
    if (!scope_reset_n_q) blk1000113_r0_token_q <= 1'd0;
    else blk1000113_r0_token_q <= ((blk1000111_r0_live | blk1000112_r0_live) | (blk1000113_r0_token_q & (!(blk1000113_r0_take_0 | blk1000113_r0_take_1))));
    if (!scope_reset_n_q) blk1000114_r0_first_q <= 1'd1;
    else blk1000114_r0_first_q <= ((blk1000114_r0_first_q | blk1000073_r0_take_1) & (!blk1000117_r0_take_1));
    if (!scope_reset_n_q) blk1000114_r0_token_q <= 1'd0;
    else blk1000114_r0_token_q <= ((blk1000073_r0_take_1 | blk1000117_r0_take_1) | (blk1000114_r0_token_q & (!(blk1000114_r0_take_0 | blk1000114_r0_take_1))));
    if (!scope_reset_n_q) blk1000115_r0_token_q <= 1'd0;
    else blk1000115_r0_token_q <= (blk1000114_r0_take_1 | (blk1000115_r0_token_q & (!blk1000115_r0_live)));
    if (!scope_reset_n_q) blk1000116_r0_token_q <= 1'd0;
    else blk1000116_r0_token_q <= (blk1000114_r0_take_0 | (blk1000116_r0_token_q & (!blk1000116_r0_live)));
    if (!scope_reset_n_q) blk1000117_r0_token_q <= 1'd0;
    else blk1000117_r0_token_q <= ((blk1000115_r0_live | blk1000116_r0_live) | (blk1000117_r0_token_q & (!(blk1000117_r0_take_0 | blk1000117_r0_take_1))));
    if (!scope_reset_n_q) blk1000118_r0_first_q <= 1'd1;
    else blk1000118_r0_first_q <= ((blk1000118_r0_first_q | blk1000054_r0_take_1) & (!blk1000121_r0_take_1));
    if (!scope_reset_n_q) blk1000118_r0_token_q <= 1'd0;
    else blk1000118_r0_token_q <= ((blk1000054_r0_take_1 | blk1000121_r0_take_1) | (blk1000118_r0_token_q & (!(blk1000118_r0_take_0 | blk1000118_r0_take_1))));
    if (!scope_reset_n_q) blk1000119_r0_token_q <= 1'd0;
    else blk1000119_r0_token_q <= (blk1000118_r0_take_1 | (blk1000119_r0_token_q & (!blk1000119_r0_live)));
    if (!scope_reset_n_q) blk1000120_r0_token_q <= 1'd0;
    else blk1000120_r0_token_q <= (blk1000118_r0_take_0 | (blk1000120_r0_token_q & (!blk1000120_r0_live)));
    if (!scope_reset_n_q) blk1000121_r0_token_q <= 1'd0;
    else blk1000121_r0_token_q <= ((blk1000119_r0_live | blk1000120_r0_live) | (blk1000121_r0_token_q & (!(blk1000121_r0_take_0 | blk1000121_r0_take_1))));
    if (!scope_reset_n_q) blk1000122_r0_first_q <= 1'd1;
    else blk1000122_r0_first_q <= ((blk1000122_r0_first_q | blk1000056_r0_take_1) & (!blk1000125_r0_take_1));
    if (!scope_reset_n_q) blk1000122_r0_token_q <= 1'd0;
    else blk1000122_r0_token_q <= ((blk1000056_r0_take_1 | blk1000125_r0_take_1) | (blk1000122_r0_token_q & (!(blk1000122_r0_take_0 | blk1000122_r0_take_1))));
    if (!scope_reset_n_q) blk1000123_r0_token_q <= 1'd0;
    else blk1000123_r0_token_q <= (blk1000122_r0_take_1 | (blk1000123_r0_token_q & (!blk1000123_r0_live)));
    if (!scope_reset_n_q) blk1000124_r0_token_q <= 1'd0;
    else blk1000124_r0_token_q <= (blk1000122_r0_take_0 | (blk1000124_r0_token_q & (!blk1000124_r0_live)));
    if (!scope_reset_n_q) blk1000125_r0_token_q <= 1'd0;
    else blk1000125_r0_token_q <= ((blk1000123_r0_live | blk1000124_r0_live) | (blk1000125_r0_token_q & (!(blk1000125_r0_take_0 | blk1000125_r0_take_1))));
    if (!scope_reset_n_q) blk1000126_r0_first_q <= 1'd1;
    else blk1000126_r0_first_q <= ((blk1000126_r0_first_q | blk1000058_r0_take_1) & (!blk1000129_r0_take_1));
    if (!scope_reset_n_q) blk1000126_r0_token_q <= 1'd0;
    else blk1000126_r0_token_q <= ((blk1000058_r0_take_1 | blk1000129_r0_take_1) | (blk1000126_r0_token_q & (!(blk1000126_r0_take_0 | blk1000126_r0_take_1))));
    if (!scope_reset_n_q) blk1000127_r0_token_q <= 1'd0;
    else blk1000127_r0_token_q <= (blk1000126_r0_take_1 | (blk1000127_r0_token_q & (!blk1000127_r0_live)));
    if (!scope_reset_n_q) blk1000128_r0_token_q <= 1'd0;
    else blk1000128_r0_token_q <= (blk1000126_r0_take_0 | (blk1000128_r0_token_q & (!blk1000128_r0_live)));
    if (!scope_reset_n_q) blk1000129_r0_token_q <= 1'd0;
    else blk1000129_r0_token_q <= ((blk1000127_r0_live | blk1000128_r0_live) | (blk1000129_r0_token_q & (!(blk1000129_r0_take_0 | blk1000129_r0_take_1))));
    if (!scope_reset_n_q) blk1000130_r0_first_q <= 1'd1;
    else blk1000130_r0_first_q <= ((blk1000130_r0_first_q | blk1000060_r0_take_1) & (!blk1000133_r0_take_1));
    if (!scope_reset_n_q) blk1000130_r0_token_q <= 1'd0;
    else blk1000130_r0_token_q <= ((blk1000060_r0_take_1 | blk1000133_r0_take_1) | (blk1000130_r0_token_q & (!(blk1000130_r0_take_0 | blk1000130_r0_take_1))));
    if (!scope_reset_n_q) blk1000131_r0_token_q <= 1'd0;
    else blk1000131_r0_token_q <= (blk1000130_r0_take_1 | (blk1000131_r0_token_q & (!blk1000131_r0_live)));
    if (!scope_reset_n_q) blk1000132_r0_token_q <= 1'd0;
    else blk1000132_r0_token_q <= (blk1000130_r0_take_0 | (blk1000132_r0_token_q & (!blk1000132_r0_live)));
    if (!scope_reset_n_q) blk1000133_r0_token_q <= 1'd0;
    else blk1000133_r0_token_q <= ((blk1000131_r0_live | blk1000132_r0_live) | (blk1000133_r0_token_q & (!(blk1000133_r0_take_0 | blk1000133_r0_take_1))));
    if (!scope_reset_n_q) blk1000134_r0_first_q <= 1'd1;
    else blk1000134_r0_first_q <= ((blk1000134_r0_first_q | blk1000047_r0_take_1) & (!blk1000134_r0_take_1));
    if (!scope_reset_n_q) blk1000134_r0_token_q <= 1'd0;
    else blk1000134_r0_token_q <= ((blk1000047_r0_take_1 | blk1000134_r0_take_1) | (blk1000134_r0_token_q & (!(blk1000134_r0_take_0 | blk1000134_r0_take_1))));
    if (!scope_reset_n_q) blk1000135_r0_first_q <= 1'd1;
    else blk1000135_r0_first_q <= ((blk1000135_r0_first_q | blk1000046_r0_c0_commit) & (!blk1000135_r0_take_1));
    if (!scope_reset_n_q) blk1000135_r0_token_q <= 1'd0;
    else blk1000135_r0_token_q <= ((blk1000046_r0_c0_commit | blk1000135_r0_take_1) | (blk1000135_r0_token_q & (!(blk1000135_r0_take_0 | blk1000135_r0_take_1))));
    if (!scope_reset_n_q) blk1000136_r0_token_q <= 1'd0;
    else blk1000136_r0_token_q <= (blk1000090_r0_take_0 | (blk1000136_r0_token_q & (!blk1000136_r0_live)));
    if (!scope_reset_n_q) input_home_p0_count <= 2'd0;
    else input_home_p0_count <= ((input_home_p0_count - {{1{1'b0}}, input_home_p0_pop}) + {{1{1'b0}}, endpoint0_handshake});
    input_home_p0_f0_r0 <= ((endpoint0_handshake & (!(|input_home_p0_remaining))) ? stream_pin_endpoint0_ingress0 : (input_home_p0_pop ? input_home_p0_f0_r1 : input_home_p0_f0_r0));
    input_home_p0_f0_r1 <= ((endpoint0_handshake & ($unsigned(input_home_p0_remaining) == $unsigned(2'd1))) ? stream_pin_endpoint0_ingress0 : input_home_p0_f0_r1);
    if (!scope_reset_n_q) endpoint0_ready_q <= 1'd0;
    else endpoint0_ready_q <= ($unsigned(input_home_p0_next) < $unsigned(2'd2));
    if (!scope_reset_n_q) stream_reserved_p2 <= 3'd0;
    else stream_reserved_p2 <= stream_reserved_p2_next;
    if (!scope_reset_n_q) scalar_stage_r0 <= 5'd0;
    else scalar_stage_r0 <= (((blk1000045_r0_reset | blk1000047_r0_reset) | blk1000087_r0_reset) ? 5'd0 : ((((blk1000045_r0_live & (blk1000045_r0_step & (!blk1000045_r0_c24_active))) | (blk1000047_r0_live & (blk1000047_r0_step & (!blk1000047_r0_c1_active)))) | (blk1000087_r0_live & (blk1000087_r0_live & (!blk1000087_r0_c1_active)))) ? (scalar_stage_r0 + 5'd1) : scalar_stage_r0));
    if (!scope_reset_n_q) capture_b88_c0_s59_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c0_s59_enable_source_r0_next_q <= (capture_b88_c0_s59_enable_source_issue ? (($unsigned(capture_b88_c0_s59_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c0_s59_enable_source_r0_next_q + 1'd1)) : capture_b88_c0_s59_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s59_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c0_s59_enable_source_r0_age0_q <= capture_b88_c0_s59_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s59_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c0_s59_enable_source_r0_age1_q <= capture_b88_c0_s59_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s60_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c0_s60_enable_source_r0_next_q <= (capture_b88_c0_s60_enable_source_issue ? (($unsigned(capture_b88_c0_s60_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c0_s60_enable_source_r0_next_q + 1'd1)) : capture_b88_c0_s60_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s60_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c0_s60_enable_source_r0_age0_q <= capture_b88_c0_s60_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s60_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c0_s60_enable_source_r0_age1_q <= capture_b88_c0_s60_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s72_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c0_s72_enable_source_r0_next_q <= (capture_b88_c0_s72_enable_source_issue ? (($unsigned(capture_b88_c0_s72_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c0_s72_enable_source_r0_next_q + 1'd1)) : capture_b88_c0_s72_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s72_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c0_s72_enable_source_r0_age0_q <= capture_b88_c0_s72_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s72_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c0_s72_enable_source_r0_age1_q <= capture_b88_c0_s72_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s73_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c0_s73_enable_source_r0_next_q <= (capture_b88_c0_s73_enable_source_issue ? (($unsigned(capture_b88_c0_s73_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c0_s73_enable_source_r0_next_q + 1'd1)) : capture_b88_c0_s73_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s73_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c0_s73_enable_source_r0_age0_q <= capture_b88_c0_s73_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s73_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c0_s73_enable_source_r0_age1_q <= capture_b88_c0_s73_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s81_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c0_s81_enable_source_r0_next_q <= (capture_b88_c0_s81_enable_source_issue ? (($unsigned(capture_b88_c0_s81_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c0_s81_enable_source_r0_next_q + 1'd1)) : capture_b88_c0_s81_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s81_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c0_s81_enable_source_r0_age0_q <= capture_b88_c0_s81_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s81_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c0_s81_enable_source_r0_age1_q <= capture_b88_c0_s81_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s82_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c0_s82_enable_source_r0_next_q <= (capture_b88_c0_s82_enable_source_issue ? (($unsigned(capture_b88_c0_s82_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c0_s82_enable_source_r0_next_q + 1'd1)) : capture_b88_c0_s82_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s82_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c0_s82_enable_source_r0_age0_q <= capture_b88_c0_s82_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s82_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c0_s82_enable_source_r0_age1_q <= capture_b88_c0_s82_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s83_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c0_s83_enable_source_r0_next_q <= (capture_b88_c0_s83_enable_source_issue ? (($unsigned(capture_b88_c0_s83_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c0_s83_enable_source_r0_next_q + 1'd1)) : capture_b88_c0_s83_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s83_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c0_s83_enable_source_r0_age0_q <= capture_b88_c0_s83_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s83_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c0_s83_enable_source_r0_age1_q <= capture_b88_c0_s83_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s85_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c0_s85_enable_source_r0_next_q <= (capture_b88_c0_s85_enable_source_issue ? (($unsigned(capture_b88_c0_s85_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c0_s85_enable_source_r0_next_q + 1'd1)) : capture_b88_c0_s85_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s85_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c0_s85_enable_source_r0_age0_q <= capture_b88_c0_s85_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s85_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c0_s85_enable_source_r0_age1_q <= capture_b88_c0_s85_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s97_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c0_s97_enable_source_r0_next_q <= (capture_b88_c0_s97_enable_source_issue ? (($unsigned(capture_b88_c0_s97_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c0_s97_enable_source_r0_next_q + 1'd1)) : capture_b88_c0_s97_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s97_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c0_s97_enable_source_r0_age0_q <= capture_b88_c0_s97_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s97_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c0_s97_enable_source_r0_age1_q <= capture_b88_c0_s97_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s117_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c0_s117_enable_source_r0_next_q <= (capture_b88_c0_s117_enable_source_issue ? (($unsigned(capture_b88_c0_s117_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c0_s117_enable_source_r0_next_q + 1'd1)) : capture_b88_c0_s117_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s117_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c0_s117_enable_source_r0_age0_q <= capture_b88_c0_s117_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s117_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c0_s117_enable_source_r0_age1_q <= capture_b88_c0_s117_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s118_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c0_s118_enable_source_r0_next_q <= (capture_b88_c0_s118_enable_source_issue ? (($unsigned(capture_b88_c0_s118_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c0_s118_enable_source_r0_next_q + 1'd1)) : capture_b88_c0_s118_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s118_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c0_s118_enable_source_r0_age0_q <= capture_b88_c0_s118_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s118_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c0_s118_enable_source_r0_age1_q <= capture_b88_c0_s118_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s119_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c0_s119_enable_source_r0_next_q <= (capture_b88_c0_s119_enable_source_issue ? (($unsigned(capture_b88_c0_s119_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c0_s119_enable_source_r0_next_q + 1'd1)) : capture_b88_c0_s119_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s119_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c0_s119_enable_source_r0_age0_q <= capture_b88_c0_s119_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s119_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c0_s119_enable_source_r0_age1_q <= capture_b88_c0_s119_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s122_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c0_s122_enable_source_r0_next_q <= (capture_b88_c0_s122_enable_source_issue ? (($unsigned(capture_b88_c0_s122_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c0_s122_enable_source_r0_next_q + 1'd1)) : capture_b88_c0_s122_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s122_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c0_s122_enable_source_r0_age0_q <= capture_b88_c0_s122_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s122_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c0_s122_enable_source_r0_age1_q <= capture_b88_c0_s122_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s124_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c0_s124_enable_source_r0_next_q <= (capture_b88_c0_s124_enable_source_issue ? (($unsigned(capture_b88_c0_s124_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c0_s124_enable_source_r0_next_q + 1'd1)) : capture_b88_c0_s124_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s124_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c0_s124_enable_source_r0_age0_q <= capture_b88_c0_s124_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s124_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c0_s124_enable_source_r0_age1_q <= capture_b88_c0_s124_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s129_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c0_s129_enable_source_r0_next_q <= (capture_b88_c0_s129_enable_source_issue ? (($unsigned(capture_b88_c0_s129_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c0_s129_enable_source_r0_next_q + 1'd1)) : capture_b88_c0_s129_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s129_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c0_s129_enable_source_r0_age0_q <= capture_b88_c0_s129_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s129_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c0_s129_enable_source_r0_age1_q <= capture_b88_c0_s129_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s145_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c0_s145_enable_source_r0_next_q <= (capture_b88_c0_s145_enable_source_issue ? (($unsigned(capture_b88_c0_s145_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c0_s145_enable_source_r0_next_q + 1'd1)) : capture_b88_c0_s145_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s145_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c0_s145_enable_source_r0_age0_q <= capture_b88_c0_s145_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s145_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c0_s145_enable_source_r0_age1_q <= capture_b88_c0_s145_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s146_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c0_s146_enable_source_r0_next_q <= (capture_b88_c0_s146_enable_source_issue ? (($unsigned(capture_b88_c0_s146_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c0_s146_enable_source_r0_next_q + 1'd1)) : capture_b88_c0_s146_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s146_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c0_s146_enable_source_r0_age0_q <= capture_b88_c0_s146_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s146_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c0_s146_enable_source_r0_age1_q <= capture_b88_c0_s146_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s149_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c0_s149_enable_source_r0_next_q <= (capture_b88_c0_s149_enable_source_issue ? (($unsigned(capture_b88_c0_s149_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c0_s149_enable_source_r0_next_q + 1'd1)) : capture_b88_c0_s149_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s149_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c0_s149_enable_source_r0_age0_q <= capture_b88_c0_s149_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s149_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c0_s149_enable_source_r0_age1_q <= capture_b88_c0_s149_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s151_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c0_s151_enable_source_r0_next_q <= (capture_b88_c0_s151_enable_source_issue ? (($unsigned(capture_b88_c0_s151_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c0_s151_enable_source_r0_next_q + 1'd1)) : capture_b88_c0_s151_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s151_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c0_s151_enable_source_r0_age0_q <= capture_b88_c0_s151_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s151_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c0_s151_enable_source_r0_age1_q <= capture_b88_c0_s151_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s154_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c0_s154_enable_source_r0_next_q <= (capture_b88_c0_s154_enable_source_issue ? (($unsigned(capture_b88_c0_s154_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c0_s154_enable_source_r0_next_q + 1'd1)) : capture_b88_c0_s154_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s154_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c0_s154_enable_source_r0_age0_q <= capture_b88_c0_s154_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s154_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c0_s154_enable_source_r0_age1_q <= capture_b88_c0_s154_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s156_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c0_s156_enable_source_r0_next_q <= (capture_b88_c0_s156_enable_source_issue ? (($unsigned(capture_b88_c0_s156_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c0_s156_enable_source_r0_next_q + 1'd1)) : capture_b88_c0_s156_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s156_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c0_s156_enable_source_r0_age0_q <= capture_b88_c0_s156_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s156_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c0_s156_enable_source_r0_age1_q <= capture_b88_c0_s156_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s327_enable_source_r0_next_q <= 3'd0;
    else capture_b88_c0_s327_enable_source_r0_next_q <= (capture_b88_c0_s327_enable_source_issue ? (($unsigned(capture_b88_c0_s327_enable_source_r0_next_q) == $unsigned(3'd4)) ? 3'd0 : (capture_b88_c0_s327_enable_source_r0_next_q + 3'd1)) : capture_b88_c0_s327_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s327_enable_source_r0_age0_q <= 3'd0;
    else capture_b88_c0_s327_enable_source_r0_age0_q <= capture_b88_c0_s327_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s327_enable_source_r0_age1_q <= 3'd0;
    else capture_b88_c0_s327_enable_source_r0_age1_q <= capture_b88_c0_s327_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s327_enable_source_r0_age2_q <= 3'd0;
    else capture_b88_c0_s327_enable_source_r0_age2_q <= capture_b88_c0_s327_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c0_s327_enable_source_r0_age3_q <= 3'd0;
    else capture_b88_c0_s327_enable_source_r0_age3_q <= capture_b88_c0_s327_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c0_s327_enable_source_r0_age4_q <= 3'd0;
    else capture_b88_c0_s327_enable_source_r0_age4_q <= capture_b88_c0_s327_enable_source_r0_age3_q;
    if (!scope_reset_n_q) capture_b88_c0_s329_enable_source_r0_next_q <= 3'd0;
    else capture_b88_c0_s329_enable_source_r0_next_q <= (capture_b88_c0_s329_enable_source_issue ? (($unsigned(capture_b88_c0_s329_enable_source_r0_next_q) == $unsigned(3'd4)) ? 3'd0 : (capture_b88_c0_s329_enable_source_r0_next_q + 3'd1)) : capture_b88_c0_s329_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s329_enable_source_r0_age0_q <= 3'd0;
    else capture_b88_c0_s329_enable_source_r0_age0_q <= capture_b88_c0_s329_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s329_enable_source_r0_age1_q <= 3'd0;
    else capture_b88_c0_s329_enable_source_r0_age1_q <= capture_b88_c0_s329_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s329_enable_source_r0_age2_q <= 3'd0;
    else capture_b88_c0_s329_enable_source_r0_age2_q <= capture_b88_c0_s329_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c0_s329_enable_source_r0_age3_q <= 3'd0;
    else capture_b88_c0_s329_enable_source_r0_age3_q <= capture_b88_c0_s329_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c0_s329_enable_source_r0_age4_q <= 3'd0;
    else capture_b88_c0_s329_enable_source_r0_age4_q <= capture_b88_c0_s329_enable_source_r0_age3_q;
    if (!scope_reset_n_q) capture_b88_c0_s351_enable_source_r0_next_q <= 3'd0;
    else capture_b88_c0_s351_enable_source_r0_next_q <= (capture_b88_c0_s351_enable_source_issue ? (($unsigned(capture_b88_c0_s351_enable_source_r0_next_q) == $unsigned(3'd4)) ? 3'd0 : (capture_b88_c0_s351_enable_source_r0_next_q + 3'd1)) : capture_b88_c0_s351_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s351_enable_source_r0_age0_q <= 3'd0;
    else capture_b88_c0_s351_enable_source_r0_age0_q <= capture_b88_c0_s351_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s351_enable_source_r0_age1_q <= 3'd0;
    else capture_b88_c0_s351_enable_source_r0_age1_q <= capture_b88_c0_s351_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s351_enable_source_r0_age2_q <= 3'd0;
    else capture_b88_c0_s351_enable_source_r0_age2_q <= capture_b88_c0_s351_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c0_s351_enable_source_r0_age3_q <= 3'd0;
    else capture_b88_c0_s351_enable_source_r0_age3_q <= capture_b88_c0_s351_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c0_s351_enable_source_r0_age4_q <= 3'd0;
    else capture_b88_c0_s351_enable_source_r0_age4_q <= capture_b88_c0_s351_enable_source_r0_age3_q;
    if (!scope_reset_n_q) capture_b88_c0_s353_enable_source_r0_next_q <= 3'd0;
    else capture_b88_c0_s353_enable_source_r0_next_q <= (capture_b88_c0_s353_enable_source_issue ? (($unsigned(capture_b88_c0_s353_enable_source_r0_next_q) == $unsigned(3'd4)) ? 3'd0 : (capture_b88_c0_s353_enable_source_r0_next_q + 3'd1)) : capture_b88_c0_s353_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s353_enable_source_r0_age0_q <= 3'd0;
    else capture_b88_c0_s353_enable_source_r0_age0_q <= capture_b88_c0_s353_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s353_enable_source_r0_age1_q <= 3'd0;
    else capture_b88_c0_s353_enable_source_r0_age1_q <= capture_b88_c0_s353_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s353_enable_source_r0_age2_q <= 3'd0;
    else capture_b88_c0_s353_enable_source_r0_age2_q <= capture_b88_c0_s353_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c0_s353_enable_source_r0_age3_q <= 3'd0;
    else capture_b88_c0_s353_enable_source_r0_age3_q <= capture_b88_c0_s353_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c0_s353_enable_source_r0_age4_q <= 3'd0;
    else capture_b88_c0_s353_enable_source_r0_age4_q <= capture_b88_c0_s353_enable_source_r0_age3_q;
    if (!scope_reset_n_q) capture_b88_c0_s373_enable_source_r0_next_q <= 3'd0;
    else capture_b88_c0_s373_enable_source_r0_next_q <= (capture_b88_c0_s373_enable_source_issue ? (($unsigned(capture_b88_c0_s373_enable_source_r0_next_q) == $unsigned(3'd4)) ? 3'd0 : (capture_b88_c0_s373_enable_source_r0_next_q + 3'd1)) : capture_b88_c0_s373_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s373_enable_source_r0_age0_q <= 3'd0;
    else capture_b88_c0_s373_enable_source_r0_age0_q <= capture_b88_c0_s373_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s373_enable_source_r0_age1_q <= 3'd0;
    else capture_b88_c0_s373_enable_source_r0_age1_q <= capture_b88_c0_s373_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s373_enable_source_r0_age2_q <= 3'd0;
    else capture_b88_c0_s373_enable_source_r0_age2_q <= capture_b88_c0_s373_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c0_s373_enable_source_r0_age3_q <= 3'd0;
    else capture_b88_c0_s373_enable_source_r0_age3_q <= capture_b88_c0_s373_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c0_s373_enable_source_r0_age4_q <= 3'd0;
    else capture_b88_c0_s373_enable_source_r0_age4_q <= capture_b88_c0_s373_enable_source_r0_age3_q;
    if (!scope_reset_n_q) capture_b88_c0_s375_enable_source_r0_next_q <= 3'd0;
    else capture_b88_c0_s375_enable_source_r0_next_q <= (capture_b88_c0_s375_enable_source_issue ? (($unsigned(capture_b88_c0_s375_enable_source_r0_next_q) == $unsigned(3'd4)) ? 3'd0 : (capture_b88_c0_s375_enable_source_r0_next_q + 3'd1)) : capture_b88_c0_s375_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s375_enable_source_r0_age0_q <= 3'd0;
    else capture_b88_c0_s375_enable_source_r0_age0_q <= capture_b88_c0_s375_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s375_enable_source_r0_age1_q <= 3'd0;
    else capture_b88_c0_s375_enable_source_r0_age1_q <= capture_b88_c0_s375_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s375_enable_source_r0_age2_q <= 3'd0;
    else capture_b88_c0_s375_enable_source_r0_age2_q <= capture_b88_c0_s375_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c0_s375_enable_source_r0_age3_q <= 3'd0;
    else capture_b88_c0_s375_enable_source_r0_age3_q <= capture_b88_c0_s375_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c0_s375_enable_source_r0_age4_q <= 3'd0;
    else capture_b88_c0_s375_enable_source_r0_age4_q <= capture_b88_c0_s375_enable_source_r0_age3_q;
    if (!scope_reset_n_q) capture_b88_c0_s387_enable_source_r0_next_q <= 3'd0;
    else capture_b88_c0_s387_enable_source_r0_next_q <= (capture_b88_c0_s387_enable_source_issue ? (($unsigned(capture_b88_c0_s387_enable_source_r0_next_q) == $unsigned(3'd4)) ? 3'd0 : (capture_b88_c0_s387_enable_source_r0_next_q + 3'd1)) : capture_b88_c0_s387_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s387_enable_source_r0_age0_q <= 3'd0;
    else capture_b88_c0_s387_enable_source_r0_age0_q <= capture_b88_c0_s387_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s387_enable_source_r0_age1_q <= 3'd0;
    else capture_b88_c0_s387_enable_source_r0_age1_q <= capture_b88_c0_s387_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s387_enable_source_r0_age2_q <= 3'd0;
    else capture_b88_c0_s387_enable_source_r0_age2_q <= capture_b88_c0_s387_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c0_s387_enable_source_r0_age3_q <= 3'd0;
    else capture_b88_c0_s387_enable_source_r0_age3_q <= capture_b88_c0_s387_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c0_s387_enable_source_r0_age4_q <= 3'd0;
    else capture_b88_c0_s387_enable_source_r0_age4_q <= capture_b88_c0_s387_enable_source_r0_age3_q;
    if (!scope_reset_n_q) capture_b88_c0_s388_enable_source_r0_next_q <= 3'd0;
    else capture_b88_c0_s388_enable_source_r0_next_q <= (capture_b88_c0_s388_enable_source_issue ? (($unsigned(capture_b88_c0_s388_enable_source_r0_next_q) == $unsigned(3'd4)) ? 3'd0 : (capture_b88_c0_s388_enable_source_r0_next_q + 3'd1)) : capture_b88_c0_s388_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s388_enable_source_r0_age0_q <= 3'd0;
    else capture_b88_c0_s388_enable_source_r0_age0_q <= capture_b88_c0_s388_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s388_enable_source_r0_age1_q <= 3'd0;
    else capture_b88_c0_s388_enable_source_r0_age1_q <= capture_b88_c0_s388_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s388_enable_source_r0_age2_q <= 3'd0;
    else capture_b88_c0_s388_enable_source_r0_age2_q <= capture_b88_c0_s388_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c0_s388_enable_source_r0_age3_q <= 3'd0;
    else capture_b88_c0_s388_enable_source_r0_age3_q <= capture_b88_c0_s388_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c0_s388_enable_source_r0_age4_q <= 3'd0;
    else capture_b88_c0_s388_enable_source_r0_age4_q <= capture_b88_c0_s388_enable_source_r0_age3_q;
    if (!scope_reset_n_q) capture_b88_c0_s431_enable_source_r0_next_q <= 3'd0;
    else capture_b88_c0_s431_enable_source_r0_next_q <= (capture_b88_c0_s431_enable_source_issue ? (($unsigned(capture_b88_c0_s431_enable_source_r0_next_q) == $unsigned(3'd4)) ? 3'd0 : (capture_b88_c0_s431_enable_source_r0_next_q + 3'd1)) : capture_b88_c0_s431_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s431_enable_source_r0_age0_q <= 3'd0;
    else capture_b88_c0_s431_enable_source_r0_age0_q <= capture_b88_c0_s431_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s431_enable_source_r0_age1_q <= 3'd0;
    else capture_b88_c0_s431_enable_source_r0_age1_q <= capture_b88_c0_s431_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s431_enable_source_r0_age2_q <= 3'd0;
    else capture_b88_c0_s431_enable_source_r0_age2_q <= capture_b88_c0_s431_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c0_s431_enable_source_r0_age3_q <= 3'd0;
    else capture_b88_c0_s431_enable_source_r0_age3_q <= capture_b88_c0_s431_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c0_s431_enable_source_r0_age4_q <= 3'd0;
    else capture_b88_c0_s431_enable_source_r0_age4_q <= capture_b88_c0_s431_enable_source_r0_age3_q;
    if (!scope_reset_n_q) capture_b88_c0_s432_enable_source_r0_next_q <= 3'd0;
    else capture_b88_c0_s432_enable_source_r0_next_q <= (capture_b88_c0_s432_enable_source_issue ? (($unsigned(capture_b88_c0_s432_enable_source_r0_next_q) == $unsigned(3'd5)) ? 3'd0 : (capture_b88_c0_s432_enable_source_r0_next_q + 3'd1)) : capture_b88_c0_s432_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s432_enable_source_r0_age0_q <= 3'd0;
    else capture_b88_c0_s432_enable_source_r0_age0_q <= capture_b88_c0_s432_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s432_enable_source_r0_age1_q <= 3'd0;
    else capture_b88_c0_s432_enable_source_r0_age1_q <= capture_b88_c0_s432_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s432_enable_source_r0_age2_q <= 3'd0;
    else capture_b88_c0_s432_enable_source_r0_age2_q <= capture_b88_c0_s432_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c0_s432_enable_source_r0_age3_q <= 3'd0;
    else capture_b88_c0_s432_enable_source_r0_age3_q <= capture_b88_c0_s432_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c0_s432_enable_source_r0_age4_q <= 3'd0;
    else capture_b88_c0_s432_enable_source_r0_age4_q <= capture_b88_c0_s432_enable_source_r0_age3_q;
    if (!scope_reset_n_q) capture_b88_c0_s432_enable_source_r0_age5_q <= 3'd0;
    else capture_b88_c0_s432_enable_source_r0_age5_q <= capture_b88_c0_s432_enable_source_r0_age4_q;
    if (!scope_reset_n_q) capture_b88_c0_s439_enable_source_r0_next_q <= 3'd0;
    else capture_b88_c0_s439_enable_source_r0_next_q <= (capture_b88_c0_s439_enable_source_issue ? (($unsigned(capture_b88_c0_s439_enable_source_r0_next_q) == $unsigned(3'd4)) ? 3'd0 : (capture_b88_c0_s439_enable_source_r0_next_q + 3'd1)) : capture_b88_c0_s439_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s439_enable_source_r0_age0_q <= 3'd0;
    else capture_b88_c0_s439_enable_source_r0_age0_q <= capture_b88_c0_s439_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s439_enable_source_r0_age1_q <= 3'd0;
    else capture_b88_c0_s439_enable_source_r0_age1_q <= capture_b88_c0_s439_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s439_enable_source_r0_age2_q <= 3'd0;
    else capture_b88_c0_s439_enable_source_r0_age2_q <= capture_b88_c0_s439_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c0_s439_enable_source_r0_age3_q <= 3'd0;
    else capture_b88_c0_s439_enable_source_r0_age3_q <= capture_b88_c0_s439_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c0_s439_enable_source_r0_age4_q <= 3'd0;
    else capture_b88_c0_s439_enable_source_r0_age4_q <= capture_b88_c0_s439_enable_source_r0_age3_q;
    if (!scope_reset_n_q) capture_b88_c0_s440_enable_source_r0_next_q <= 3'd0;
    else capture_b88_c0_s440_enable_source_r0_next_q <= (capture_b88_c0_s440_enable_source_issue ? (($unsigned(capture_b88_c0_s440_enable_source_r0_next_q) == $unsigned(3'd5)) ? 3'd0 : (capture_b88_c0_s440_enable_source_r0_next_q + 3'd1)) : capture_b88_c0_s440_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s440_enable_source_r0_age0_q <= 3'd0;
    else capture_b88_c0_s440_enable_source_r0_age0_q <= capture_b88_c0_s440_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s440_enable_source_r0_age1_q <= 3'd0;
    else capture_b88_c0_s440_enable_source_r0_age1_q <= capture_b88_c0_s440_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s440_enable_source_r0_age2_q <= 3'd0;
    else capture_b88_c0_s440_enable_source_r0_age2_q <= capture_b88_c0_s440_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c0_s440_enable_source_r0_age3_q <= 3'd0;
    else capture_b88_c0_s440_enable_source_r0_age3_q <= capture_b88_c0_s440_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c0_s440_enable_source_r0_age4_q <= 3'd0;
    else capture_b88_c0_s440_enable_source_r0_age4_q <= capture_b88_c0_s440_enable_source_r0_age3_q;
    if (!scope_reset_n_q) capture_b88_c0_s440_enable_source_r0_age5_q <= 3'd0;
    else capture_b88_c0_s440_enable_source_r0_age5_q <= capture_b88_c0_s440_enable_source_r0_age4_q;
    if (!scope_reset_n_q) capture_b88_c0_s459_enable_source_r0_next_q <= 3'd0;
    else capture_b88_c0_s459_enable_source_r0_next_q <= (capture_b88_c0_s459_enable_source_issue ? (($unsigned(capture_b88_c0_s459_enable_source_r0_next_q) == $unsigned(3'd5)) ? 3'd0 : (capture_b88_c0_s459_enable_source_r0_next_q + 3'd1)) : capture_b88_c0_s459_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s459_enable_source_r0_age0_q <= 3'd0;
    else capture_b88_c0_s459_enable_source_r0_age0_q <= capture_b88_c0_s459_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s459_enable_source_r0_age1_q <= 3'd0;
    else capture_b88_c0_s459_enable_source_r0_age1_q <= capture_b88_c0_s459_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s459_enable_source_r0_age2_q <= 3'd0;
    else capture_b88_c0_s459_enable_source_r0_age2_q <= capture_b88_c0_s459_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c0_s459_enable_source_r0_age3_q <= 3'd0;
    else capture_b88_c0_s459_enable_source_r0_age3_q <= capture_b88_c0_s459_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c0_s459_enable_source_r0_age4_q <= 3'd0;
    else capture_b88_c0_s459_enable_source_r0_age4_q <= capture_b88_c0_s459_enable_source_r0_age3_q;
    if (!scope_reset_n_q) capture_b88_c0_s459_enable_source_r0_age5_q <= 3'd0;
    else capture_b88_c0_s459_enable_source_r0_age5_q <= capture_b88_c0_s459_enable_source_r0_age4_q;
    if (!scope_reset_n_q) capture_b88_c0_s460_enable_source_r0_next_q <= 3'd0;
    else capture_b88_c0_s460_enable_source_r0_next_q <= (capture_b88_c0_s460_enable_source_issue ? (($unsigned(capture_b88_c0_s460_enable_source_r0_next_q) == $unsigned(3'd5)) ? 3'd0 : (capture_b88_c0_s460_enable_source_r0_next_q + 3'd1)) : capture_b88_c0_s460_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s460_enable_source_r0_age0_q <= 3'd0;
    else capture_b88_c0_s460_enable_source_r0_age0_q <= capture_b88_c0_s460_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s460_enable_source_r0_age1_q <= 3'd0;
    else capture_b88_c0_s460_enable_source_r0_age1_q <= capture_b88_c0_s460_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s460_enable_source_r0_age2_q <= 3'd0;
    else capture_b88_c0_s460_enable_source_r0_age2_q <= capture_b88_c0_s460_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c0_s460_enable_source_r0_age3_q <= 3'd0;
    else capture_b88_c0_s460_enable_source_r0_age3_q <= capture_b88_c0_s460_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c0_s460_enable_source_r0_age4_q <= 3'd0;
    else capture_b88_c0_s460_enable_source_r0_age4_q <= capture_b88_c0_s460_enable_source_r0_age3_q;
    if (!scope_reset_n_q) capture_b88_c0_s460_enable_source_r0_age5_q <= 3'd0;
    else capture_b88_c0_s460_enable_source_r0_age5_q <= capture_b88_c0_s460_enable_source_r0_age4_q;
    if (!scope_reset_n_q) capture_b88_c0_s497_enable_source_r0_next_q <= 3'd0;
    else capture_b88_c0_s497_enable_source_r0_next_q <= (capture_b88_c0_s497_enable_source_issue ? (($unsigned(capture_b88_c0_s497_enable_source_r0_next_q) == $unsigned(3'd5)) ? 3'd0 : (capture_b88_c0_s497_enable_source_r0_next_q + 3'd1)) : capture_b88_c0_s497_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c0_s497_enable_source_r0_age0_q <= 3'd0;
    else capture_b88_c0_s497_enable_source_r0_age0_q <= capture_b88_c0_s497_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c0_s497_enable_source_r0_age1_q <= 3'd0;
    else capture_b88_c0_s497_enable_source_r0_age1_q <= capture_b88_c0_s497_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c0_s497_enable_source_r0_age2_q <= 3'd0;
    else capture_b88_c0_s497_enable_source_r0_age2_q <= capture_b88_c0_s497_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c0_s497_enable_source_r0_age3_q <= 3'd0;
    else capture_b88_c0_s497_enable_source_r0_age3_q <= capture_b88_c0_s497_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c0_s497_enable_source_r0_age4_q <= 3'd0;
    else capture_b88_c0_s497_enable_source_r0_age4_q <= capture_b88_c0_s497_enable_source_r0_age3_q;
    if (!scope_reset_n_q) capture_b88_c0_s497_enable_source_r0_age5_q <= 3'd0;
    else capture_b88_c0_s497_enable_source_r0_age5_q <= capture_b88_c0_s497_enable_source_r0_age4_q;
    if (!scope_reset_n_q) capture_b88_c1_s112_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c1_s112_enable_source_r0_next_q <= (capture_b88_c1_s112_enable_source_issue ? (($unsigned(capture_b88_c1_s112_enable_source_r0_next_q) == $unsigned(2'd3)) ? 2'd0 : (capture_b88_c1_s112_enable_source_r0_next_q + 2'd1)) : capture_b88_c1_s112_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s112_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c1_s112_enable_source_r0_age0_q <= capture_b88_c1_s112_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s112_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c1_s112_enable_source_r0_age1_q <= capture_b88_c1_s112_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s112_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c1_s112_enable_source_r0_age2_q <= capture_b88_c1_s112_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c1_s112_enable_source_r0_age3_q <= 2'd0;
    else capture_b88_c1_s112_enable_source_r0_age3_q <= capture_b88_c1_s112_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c1_s114_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c1_s114_enable_source_r0_next_q <= (capture_b88_c1_s114_enable_source_issue ? (($unsigned(capture_b88_c1_s114_enable_source_r0_next_q) == $unsigned(2'd3)) ? 2'd0 : (capture_b88_c1_s114_enable_source_r0_next_q + 2'd1)) : capture_b88_c1_s114_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s114_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c1_s114_enable_source_r0_age0_q <= capture_b88_c1_s114_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s114_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c1_s114_enable_source_r0_age1_q <= capture_b88_c1_s114_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s114_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c1_s114_enable_source_r0_age2_q <= capture_b88_c1_s114_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c1_s114_enable_source_r0_age3_q <= 2'd0;
    else capture_b88_c1_s114_enable_source_r0_age3_q <= capture_b88_c1_s114_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c1_s115_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c1_s115_enable_source_r0_next_q <= (capture_b88_c1_s115_enable_source_issue ? (($unsigned(capture_b88_c1_s115_enable_source_r0_next_q) == $unsigned(2'd3)) ? 2'd0 : (capture_b88_c1_s115_enable_source_r0_next_q + 2'd1)) : capture_b88_c1_s115_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s115_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c1_s115_enable_source_r0_age0_q <= capture_b88_c1_s115_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s115_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c1_s115_enable_source_r0_age1_q <= capture_b88_c1_s115_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s115_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c1_s115_enable_source_r0_age2_q <= capture_b88_c1_s115_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c1_s115_enable_source_r0_age3_q <= 2'd0;
    else capture_b88_c1_s115_enable_source_r0_age3_q <= capture_b88_c1_s115_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c1_s116_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c1_s116_enable_source_r0_next_q <= (capture_b88_c1_s116_enable_source_issue ? (($unsigned(capture_b88_c1_s116_enable_source_r0_next_q) == $unsigned(2'd3)) ? 2'd0 : (capture_b88_c1_s116_enable_source_r0_next_q + 2'd1)) : capture_b88_c1_s116_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s116_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c1_s116_enable_source_r0_age0_q <= capture_b88_c1_s116_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s116_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c1_s116_enable_source_r0_age1_q <= capture_b88_c1_s116_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s116_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c1_s116_enable_source_r0_age2_q <= capture_b88_c1_s116_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c1_s116_enable_source_r0_age3_q <= 2'd0;
    else capture_b88_c1_s116_enable_source_r0_age3_q <= capture_b88_c1_s116_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c1_s117_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c1_s117_enable_source_r0_next_q <= (capture_b88_c1_s117_enable_source_issue ? (($unsigned(capture_b88_c1_s117_enable_source_r0_next_q) == $unsigned(2'd3)) ? 2'd0 : (capture_b88_c1_s117_enable_source_r0_next_q + 2'd1)) : capture_b88_c1_s117_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s117_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c1_s117_enable_source_r0_age0_q <= capture_b88_c1_s117_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s117_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c1_s117_enable_source_r0_age1_q <= capture_b88_c1_s117_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s117_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c1_s117_enable_source_r0_age2_q <= capture_b88_c1_s117_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c1_s117_enable_source_r0_age3_q <= 2'd0;
    else capture_b88_c1_s117_enable_source_r0_age3_q <= capture_b88_c1_s117_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c1_s118_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c1_s118_enable_source_r0_next_q <= (capture_b88_c1_s118_enable_source_issue ? (($unsigned(capture_b88_c1_s118_enable_source_r0_next_q) == $unsigned(2'd3)) ? 2'd0 : (capture_b88_c1_s118_enable_source_r0_next_q + 2'd1)) : capture_b88_c1_s118_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s118_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c1_s118_enable_source_r0_age0_q <= capture_b88_c1_s118_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s118_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c1_s118_enable_source_r0_age1_q <= capture_b88_c1_s118_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s118_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c1_s118_enable_source_r0_age2_q <= capture_b88_c1_s118_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c1_s118_enable_source_r0_age3_q <= 2'd0;
    else capture_b88_c1_s118_enable_source_r0_age3_q <= capture_b88_c1_s118_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c1_s142_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c1_s142_enable_source_r0_next_q <= (capture_b88_c1_s142_enable_source_issue ? (($unsigned(capture_b88_c1_s142_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b88_c1_s142_enable_source_r0_next_q + 2'd1)) : capture_b88_c1_s142_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s142_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c1_s142_enable_source_r0_age0_q <= capture_b88_c1_s142_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s142_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c1_s142_enable_source_r0_age1_q <= capture_b88_c1_s142_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s142_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c1_s142_enable_source_r0_age2_q <= capture_b88_c1_s142_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c1_s144_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c1_s144_enable_source_r0_next_q <= (capture_b88_c1_s144_enable_source_issue ? (($unsigned(capture_b88_c1_s144_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b88_c1_s144_enable_source_r0_next_q + 2'd1)) : capture_b88_c1_s144_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s144_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c1_s144_enable_source_r0_age0_q <= capture_b88_c1_s144_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s144_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c1_s144_enable_source_r0_age1_q <= capture_b88_c1_s144_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s144_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c1_s144_enable_source_r0_age2_q <= capture_b88_c1_s144_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c1_s145_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c1_s145_enable_source_r0_next_q <= (capture_b88_c1_s145_enable_source_issue ? (($unsigned(capture_b88_c1_s145_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b88_c1_s145_enable_source_r0_next_q + 2'd1)) : capture_b88_c1_s145_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s145_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c1_s145_enable_source_r0_age0_q <= capture_b88_c1_s145_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s145_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c1_s145_enable_source_r0_age1_q <= capture_b88_c1_s145_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s145_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c1_s145_enable_source_r0_age2_q <= capture_b88_c1_s145_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c1_s146_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c1_s146_enable_source_r0_next_q <= (capture_b88_c1_s146_enable_source_issue ? (($unsigned(capture_b88_c1_s146_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b88_c1_s146_enable_source_r0_next_q + 2'd1)) : capture_b88_c1_s146_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s146_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c1_s146_enable_source_r0_age0_q <= capture_b88_c1_s146_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s146_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c1_s146_enable_source_r0_age1_q <= capture_b88_c1_s146_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s146_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c1_s146_enable_source_r0_age2_q <= capture_b88_c1_s146_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c1_s147_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c1_s147_enable_source_r0_next_q <= (capture_b88_c1_s147_enable_source_issue ? (($unsigned(capture_b88_c1_s147_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b88_c1_s147_enable_source_r0_next_q + 2'd1)) : capture_b88_c1_s147_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s147_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c1_s147_enable_source_r0_age0_q <= capture_b88_c1_s147_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s147_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c1_s147_enable_source_r0_age1_q <= capture_b88_c1_s147_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s147_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c1_s147_enable_source_r0_age2_q <= capture_b88_c1_s147_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c1_s148_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c1_s148_enable_source_r0_next_q <= (capture_b88_c1_s148_enable_source_issue ? (($unsigned(capture_b88_c1_s148_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b88_c1_s148_enable_source_r0_next_q + 2'd1)) : capture_b88_c1_s148_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s148_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c1_s148_enable_source_r0_age0_q <= capture_b88_c1_s148_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s148_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c1_s148_enable_source_r0_age1_q <= capture_b88_c1_s148_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s148_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c1_s148_enable_source_r0_age2_q <= capture_b88_c1_s148_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c1_s172_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c1_s172_enable_source_r0_next_q <= (capture_b88_c1_s172_enable_source_issue ? (($unsigned(capture_b88_c1_s172_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c1_s172_enable_source_r0_next_q + 1'd1)) : capture_b88_c1_s172_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s172_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c1_s172_enable_source_r0_age0_q <= capture_b88_c1_s172_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s172_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c1_s172_enable_source_r0_age1_q <= capture_b88_c1_s172_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s174_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c1_s174_enable_source_r0_next_q <= (capture_b88_c1_s174_enable_source_issue ? (($unsigned(capture_b88_c1_s174_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c1_s174_enable_source_r0_next_q + 1'd1)) : capture_b88_c1_s174_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s174_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c1_s174_enable_source_r0_age0_q <= capture_b88_c1_s174_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s174_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c1_s174_enable_source_r0_age1_q <= capture_b88_c1_s174_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s175_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c1_s175_enable_source_r0_next_q <= (capture_b88_c1_s175_enable_source_issue ? (($unsigned(capture_b88_c1_s175_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c1_s175_enable_source_r0_next_q + 1'd1)) : capture_b88_c1_s175_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s175_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c1_s175_enable_source_r0_age0_q <= capture_b88_c1_s175_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s175_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c1_s175_enable_source_r0_age1_q <= capture_b88_c1_s175_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s176_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c1_s176_enable_source_r0_next_q <= (capture_b88_c1_s176_enable_source_issue ? (($unsigned(capture_b88_c1_s176_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c1_s176_enable_source_r0_next_q + 1'd1)) : capture_b88_c1_s176_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s176_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c1_s176_enable_source_r0_age0_q <= capture_b88_c1_s176_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s176_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c1_s176_enable_source_r0_age1_q <= capture_b88_c1_s176_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s177_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c1_s177_enable_source_r0_next_q <= (capture_b88_c1_s177_enable_source_issue ? (($unsigned(capture_b88_c1_s177_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c1_s177_enable_source_r0_next_q + 1'd1)) : capture_b88_c1_s177_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s177_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c1_s177_enable_source_r0_age0_q <= capture_b88_c1_s177_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s177_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c1_s177_enable_source_r0_age1_q <= capture_b88_c1_s177_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s178_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c1_s178_enable_source_r0_next_q <= (capture_b88_c1_s178_enable_source_issue ? (($unsigned(capture_b88_c1_s178_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c1_s178_enable_source_r0_next_q + 1'd1)) : capture_b88_c1_s178_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s178_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c1_s178_enable_source_r0_age0_q <= capture_b88_c1_s178_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s178_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c1_s178_enable_source_r0_age1_q <= capture_b88_c1_s178_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s202_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c1_s202_enable_source_r0_next_q <= (capture_b88_c1_s202_enable_source_issue ? (($unsigned(capture_b88_c1_s202_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c1_s202_enable_source_r0_next_q + 1'd1)) : capture_b88_c1_s202_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s202_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c1_s202_enable_source_r0_age0_q <= capture_b88_c1_s202_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s202_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c1_s202_enable_source_r0_age1_q <= capture_b88_c1_s202_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s204_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c1_s204_enable_source_r0_next_q <= (capture_b88_c1_s204_enable_source_issue ? (($unsigned(capture_b88_c1_s204_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c1_s204_enable_source_r0_next_q + 1'd1)) : capture_b88_c1_s204_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s204_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c1_s204_enable_source_r0_age0_q <= capture_b88_c1_s204_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s204_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c1_s204_enable_source_r0_age1_q <= capture_b88_c1_s204_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s205_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c1_s205_enable_source_r0_next_q <= (capture_b88_c1_s205_enable_source_issue ? (($unsigned(capture_b88_c1_s205_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c1_s205_enable_source_r0_next_q + 1'd1)) : capture_b88_c1_s205_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s205_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c1_s205_enable_source_r0_age0_q <= capture_b88_c1_s205_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s205_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c1_s205_enable_source_r0_age1_q <= capture_b88_c1_s205_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s206_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c1_s206_enable_source_r0_next_q <= (capture_b88_c1_s206_enable_source_issue ? (($unsigned(capture_b88_c1_s206_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c1_s206_enable_source_r0_next_q + 1'd1)) : capture_b88_c1_s206_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s206_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c1_s206_enable_source_r0_age0_q <= capture_b88_c1_s206_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s206_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c1_s206_enable_source_r0_age1_q <= capture_b88_c1_s206_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s207_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c1_s207_enable_source_r0_next_q <= (capture_b88_c1_s207_enable_source_issue ? (($unsigned(capture_b88_c1_s207_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c1_s207_enable_source_r0_next_q + 1'd1)) : capture_b88_c1_s207_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s207_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c1_s207_enable_source_r0_age0_q <= capture_b88_c1_s207_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s207_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c1_s207_enable_source_r0_age1_q <= capture_b88_c1_s207_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s208_enable_source_r0_next_q <= 1'd0;
    else capture_b88_c1_s208_enable_source_r0_next_q <= (capture_b88_c1_s208_enable_source_issue ? (($unsigned(capture_b88_c1_s208_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b88_c1_s208_enable_source_r0_next_q + 1'd1)) : capture_b88_c1_s208_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s208_enable_source_r0_age0_q <= 1'd0;
    else capture_b88_c1_s208_enable_source_r0_age0_q <= capture_b88_c1_s208_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s208_enable_source_r0_age1_q <= 1'd0;
    else capture_b88_c1_s208_enable_source_r0_age1_q <= capture_b88_c1_s208_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s269_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c1_s269_enable_source_r0_next_q <= (capture_b88_c1_s269_enable_source_issue ? (($unsigned(capture_b88_c1_s269_enable_source_r0_next_q) == $unsigned(2'd3)) ? 2'd0 : (capture_b88_c1_s269_enable_source_r0_next_q + 2'd1)) : capture_b88_c1_s269_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s269_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c1_s269_enable_source_r0_age0_q <= capture_b88_c1_s269_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s269_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c1_s269_enable_source_r0_age1_q <= capture_b88_c1_s269_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s269_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c1_s269_enable_source_r0_age2_q <= capture_b88_c1_s269_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c1_s269_enable_source_r0_age3_q <= 2'd0;
    else capture_b88_c1_s269_enable_source_r0_age3_q <= capture_b88_c1_s269_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c1_s270_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c1_s270_enable_source_r0_next_q <= (capture_b88_c1_s270_enable_source_issue ? (($unsigned(capture_b88_c1_s270_enable_source_r0_next_q) == $unsigned(2'd3)) ? 2'd0 : (capture_b88_c1_s270_enable_source_r0_next_q + 2'd1)) : capture_b88_c1_s270_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s270_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c1_s270_enable_source_r0_age0_q <= capture_b88_c1_s270_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s270_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c1_s270_enable_source_r0_age1_q <= capture_b88_c1_s270_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s270_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c1_s270_enable_source_r0_age2_q <= capture_b88_c1_s270_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c1_s270_enable_source_r0_age3_q <= 2'd0;
    else capture_b88_c1_s270_enable_source_r0_age3_q <= capture_b88_c1_s270_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c1_s271_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c1_s271_enable_source_r0_next_q <= (capture_b88_c1_s271_enable_source_issue ? (($unsigned(capture_b88_c1_s271_enable_source_r0_next_q) == $unsigned(2'd3)) ? 2'd0 : (capture_b88_c1_s271_enable_source_r0_next_q + 2'd1)) : capture_b88_c1_s271_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s271_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c1_s271_enable_source_r0_age0_q <= capture_b88_c1_s271_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s271_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c1_s271_enable_source_r0_age1_q <= capture_b88_c1_s271_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s271_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c1_s271_enable_source_r0_age2_q <= capture_b88_c1_s271_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c1_s271_enable_source_r0_age3_q <= 2'd0;
    else capture_b88_c1_s271_enable_source_r0_age3_q <= capture_b88_c1_s271_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c1_s273_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c1_s273_enable_source_r0_next_q <= (capture_b88_c1_s273_enable_source_issue ? (($unsigned(capture_b88_c1_s273_enable_source_r0_next_q) == $unsigned(2'd3)) ? 2'd0 : (capture_b88_c1_s273_enable_source_r0_next_q + 2'd1)) : capture_b88_c1_s273_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s273_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c1_s273_enable_source_r0_age0_q <= capture_b88_c1_s273_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s273_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c1_s273_enable_source_r0_age1_q <= capture_b88_c1_s273_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s273_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c1_s273_enable_source_r0_age2_q <= capture_b88_c1_s273_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c1_s273_enable_source_r0_age3_q <= 2'd0;
    else capture_b88_c1_s273_enable_source_r0_age3_q <= capture_b88_c1_s273_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c1_s289_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c1_s289_enable_source_r0_next_q <= (capture_b88_c1_s289_enable_source_issue ? (($unsigned(capture_b88_c1_s289_enable_source_r0_next_q) == $unsigned(2'd3)) ? 2'd0 : (capture_b88_c1_s289_enable_source_r0_next_q + 2'd1)) : capture_b88_c1_s289_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s289_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c1_s289_enable_source_r0_age0_q <= capture_b88_c1_s289_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s289_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c1_s289_enable_source_r0_age1_q <= capture_b88_c1_s289_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s289_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c1_s289_enable_source_r0_age2_q <= capture_b88_c1_s289_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c1_s289_enable_source_r0_age3_q <= 2'd0;
    else capture_b88_c1_s289_enable_source_r0_age3_q <= capture_b88_c1_s289_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c1_s291_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c1_s291_enable_source_r0_next_q <= (capture_b88_c1_s291_enable_source_issue ? (($unsigned(capture_b88_c1_s291_enable_source_r0_next_q) == $unsigned(2'd3)) ? 2'd0 : (capture_b88_c1_s291_enable_source_r0_next_q + 2'd1)) : capture_b88_c1_s291_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c1_s291_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c1_s291_enable_source_r0_age0_q <= capture_b88_c1_s291_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c1_s291_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c1_s291_enable_source_r0_age1_q <= capture_b88_c1_s291_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c1_s291_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c1_s291_enable_source_r0_age2_q <= capture_b88_c1_s291_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c1_s291_enable_source_r0_age3_q <= 2'd0;
    else capture_b88_c1_s291_enable_source_r0_age3_q <= capture_b88_c1_s291_enable_source_r0_age2_q;
    if (!scope_reset_n_q) capture_b88_c2_s14_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c2_s14_enable_source_r0_next_q <= (capture_b88_c2_s14_enable_source_issue ? (($unsigned(capture_b88_c2_s14_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b88_c2_s14_enable_source_r0_next_q + 2'd1)) : capture_b88_c2_s14_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c2_s14_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c2_s14_enable_source_r0_age0_q <= capture_b88_c2_s14_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c2_s14_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c2_s14_enable_source_r0_age1_q <= capture_b88_c2_s14_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c2_s14_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c2_s14_enable_source_r0_age2_q <= capture_b88_c2_s14_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c2_s15_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c2_s15_enable_source_r0_next_q <= (capture_b88_c2_s15_enable_source_issue ? (($unsigned(capture_b88_c2_s15_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b88_c2_s15_enable_source_r0_next_q + 2'd1)) : capture_b88_c2_s15_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c2_s15_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c2_s15_enable_source_r0_age0_q <= capture_b88_c2_s15_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c2_s15_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c2_s15_enable_source_r0_age1_q <= capture_b88_c2_s15_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c2_s15_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c2_s15_enable_source_r0_age2_q <= capture_b88_c2_s15_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c2_s20_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c2_s20_enable_source_r0_next_q <= (capture_b88_c2_s20_enable_source_issue ? (($unsigned(capture_b88_c2_s20_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b88_c2_s20_enable_source_r0_next_q + 2'd1)) : capture_b88_c2_s20_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c2_s20_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c2_s20_enable_source_r0_age0_q <= capture_b88_c2_s20_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c2_s20_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c2_s20_enable_source_r0_age1_q <= capture_b88_c2_s20_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c2_s20_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c2_s20_enable_source_r0_age2_q <= capture_b88_c2_s20_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c2_s21_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c2_s21_enable_source_r0_next_q <= (capture_b88_c2_s21_enable_source_issue ? (($unsigned(capture_b88_c2_s21_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b88_c2_s21_enable_source_r0_next_q + 2'd1)) : capture_b88_c2_s21_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c2_s21_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c2_s21_enable_source_r0_age0_q <= capture_b88_c2_s21_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c2_s21_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c2_s21_enable_source_r0_age1_q <= capture_b88_c2_s21_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c2_s21_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c2_s21_enable_source_r0_age2_q <= capture_b88_c2_s21_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c2_s26_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c2_s26_enable_source_r0_next_q <= (capture_b88_c2_s26_enable_source_issue ? (($unsigned(capture_b88_c2_s26_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b88_c2_s26_enable_source_r0_next_q + 2'd1)) : capture_b88_c2_s26_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c2_s26_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c2_s26_enable_source_r0_age0_q <= capture_b88_c2_s26_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c2_s26_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c2_s26_enable_source_r0_age1_q <= capture_b88_c2_s26_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c2_s26_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c2_s26_enable_source_r0_age2_q <= capture_b88_c2_s26_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c2_s27_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c2_s27_enable_source_r0_next_q <= (capture_b88_c2_s27_enable_source_issue ? (($unsigned(capture_b88_c2_s27_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b88_c2_s27_enable_source_r0_next_q + 2'd1)) : capture_b88_c2_s27_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c2_s27_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c2_s27_enable_source_r0_age0_q <= capture_b88_c2_s27_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c2_s27_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c2_s27_enable_source_r0_age1_q <= capture_b88_c2_s27_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c2_s27_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c2_s27_enable_source_r0_age2_q <= capture_b88_c2_s27_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c2_s32_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c2_s32_enable_source_r0_next_q <= (capture_b88_c2_s32_enable_source_issue ? (($unsigned(capture_b88_c2_s32_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b88_c2_s32_enable_source_r0_next_q + 2'd1)) : capture_b88_c2_s32_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c2_s32_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c2_s32_enable_source_r0_age0_q <= capture_b88_c2_s32_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c2_s32_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c2_s32_enable_source_r0_age1_q <= capture_b88_c2_s32_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c2_s32_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c2_s32_enable_source_r0_age2_q <= capture_b88_c2_s32_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c2_s33_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c2_s33_enable_source_r0_next_q <= (capture_b88_c2_s33_enable_source_issue ? (($unsigned(capture_b88_c2_s33_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b88_c2_s33_enable_source_r0_next_q + 2'd1)) : capture_b88_c2_s33_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c2_s33_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c2_s33_enable_source_r0_age0_q <= capture_b88_c2_s33_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c2_s33_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c2_s33_enable_source_r0_age1_q <= capture_b88_c2_s33_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c2_s33_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c2_s33_enable_source_r0_age2_q <= capture_b88_c2_s33_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c2_s76_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c2_s76_enable_source_r0_next_q <= (capture_b88_c2_s76_enable_source_issue ? (($unsigned(capture_b88_c2_s76_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b88_c2_s76_enable_source_r0_next_q + 2'd1)) : capture_b88_c2_s76_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c2_s76_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c2_s76_enable_source_r0_age0_q <= capture_b88_c2_s76_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c2_s76_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c2_s76_enable_source_r0_age1_q <= capture_b88_c2_s76_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c2_s76_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c2_s76_enable_source_r0_age2_q <= capture_b88_c2_s76_enable_source_r0_age1_q;
    if (!scope_reset_n_q) capture_b88_c2_s77_enable_source_r0_next_q <= 2'd0;
    else capture_b88_c2_s77_enable_source_r0_next_q <= (capture_b88_c2_s77_enable_source_issue ? (($unsigned(capture_b88_c2_s77_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b88_c2_s77_enable_source_r0_next_q + 2'd1)) : capture_b88_c2_s77_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b88_c2_s77_enable_source_r0_age0_q <= 2'd0;
    else capture_b88_c2_s77_enable_source_r0_age0_q <= capture_b88_c2_s77_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b88_c2_s77_enable_source_r0_age1_q <= 2'd0;
    else capture_b88_c2_s77_enable_source_r0_age1_q <= capture_b88_c2_s77_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b88_c2_s77_enable_source_r0_age2_q <= 2'd0;
    else capture_b88_c2_s77_enable_source_r0_age2_q <= capture_b88_c2_s77_enable_source_r0_age1_q;
    if (!scope_reset_n_q) operator0_body_slot0_live_q <= 1'd0;
    else operator0_body_slot0_live_q <= ((operator0_request | operator0_body_slot0_live_q) & (!operator0_body_slot0_done));
    if (!scope_reset_n_q) operator0_body_slot0_age_q <= 2'd0;
    else operator0_body_slot0_age_q <= (operator0_request ? 2'd1 : ((operator0_body_slot0_live_q & ($unsigned(operator0_body_slot0_age_q) < $unsigned(2'd2))) ? (operator0_body_slot0_age_q + 2'd1) : operator0_body_slot0_age_q));
    if (!scope_reset_n_q) operator0_r0_complete_q <= 1'd0;
    else operator0_r0_complete_q <= (blk1000087_r0_arrive ? (operator0_request & rr_f2_i0_done) : (rr_f2_i0_done | (operator0_r0_complete_q & (!operator0_request))));
    pipeline_b88_v4465_g0_q <= (blk1000088_r0_c0_selected ? direct_out_b1000088_c0_s194_use_e0_exclude_c0_s194 : pipeline_b88_v4465_g0_q);
    pipeline_b88_v4466_g0_q <= (blk1000088_r0_c0_selected ? direct_out_b1000088_c0_s498_use_e0_exclude_c0_s498 : pipeline_b88_v4466_g0_q);
    pipeline_b88_v4467_g0_q <= (blk1000088_r0_c0_selected ? direct_out_b1000088_c0_s467_use_e0_exclude_c0_s467 : pipeline_b88_v4467_g0_q);
    pipeline_b88_v4468_g0_q <= (blk1000088_r0_c0_selected ? direct_out_b1000088_c0_s466_use_e0_exclude_c0_s466 : pipeline_b88_v4468_g0_q);
    pipeline_b88_v4469_g0_q <= (blk1000088_r0_c0_selected ? direct_out_b1000088_c0_s465_use_e0_exclude_c0_s465 : pipeline_b88_v4469_g0_q);
    pipeline_b88_v4470_g0_q <= (blk1000088_r0_c0_selected ? direct_out_b1000088_c0_s464_use_e0_exclude_c0_s464 : pipeline_b88_v4470_g0_q);
end
// Asynchronous local-memory load data

// Local-memory commands (compiler-authored balanced port networks)
wire [0:0] memory_commands_blk1000087_c1_s0_bank2_en = (blk1000087_r0_live && blk1000087_commit[1]);
wire [0:0] memory_commands_blk1000087_c1_s2_bank6_en = (blk1000087_r0_live && blk1000087_commit[1]);
wire [0:0] memory_commands_blk1000088_c0_s472_bank9_en = (blk1000088_r0_live && blk1000088_commit[0]);
wire [0:0] memory_commands_blk1000088_c0_s473_bank13_en = (blk1000088_r0_live && blk1000088_commit[0]);
wire [0:0] memory_commands_blk1000088_c0_s474_bank17_en = (blk1000088_r0_live && blk1000088_commit[0]);
wire [0:0] memory_commands_blk1000088_c0_s475_bank21_en = (blk1000088_r0_live && blk1000088_commit[0]);
wire [0:0] memory_commands_blk1000088_c0_s476_bank25_en = (blk1000088_r0_live && blk1000088_commit[0]);
wire [0:0] memory_commands_blk1000088_c0_s477_bank29_en = (blk1000088_r0_live && blk1000088_commit[0]);
wire [0:0] memory_commands_blk1000088_c0_s478_bank33_en = (blk1000088_r0_live && blk1000088_commit[0]);
wire [0:0] memory_commands_blk1000088_c0_s479_bank37_en = (blk1000088_r0_live && blk1000088_commit[0]);
wire [0:0] memory_commands_blk1000088_c0_s480_bank41_en = (blk1000088_r0_live && blk1000088_commit[0]);
wire [0:0] memory_commands_blk1000088_c0_s481_bank45_en = (blk1000088_r0_live && blk1000088_commit[0]);
wire [0:0] memory_commands_blk1000088_c0_s482_bank49_en = (blk1000088_r0_live && blk1000088_commit[0]);
wire [0:0] memory_commands_blk1000088_c0_s483_bank53_en = (blk1000088_r0_live && blk1000088_commit[0]);
wire [0:0] memory_commands_blk1000088_c0_s484_bank57_en = (blk1000088_r0_live && blk1000088_commit[0]);
wire [0:0] memory_commands_blk1000088_c0_s485_bank61_en = (blk1000088_r0_live && blk1000088_commit[0]);
wire [0:0] memory_commands_blk1000088_c0_s486_bank65_en = (blk1000088_r0_live && blk1000088_commit[0]);
wire [0:0] memory_commands_blk1000088_c0_s487_bank69_en = (blk1000088_r0_live && blk1000088_commit[0]);
wire [0:0] memory_commands_blk1000088_c0_s490_bank72_en = (blk1000088_r0_live && blk1000088_commit[0]);
wire [0:0] memory_commands_blk1000088_c0_s491_bank76_en = (blk1000088_r0_live && blk1000088_commit[0]);
wire [0:0] memory_commands_blk1000088_c0_s493_bank80_en = (blk1000088_r0_live && blk1000088_commit[0]);
wire [0:0] memory_commands_blk1000088_c0_s496_bank88_en = (blk1000088_r0_live && blk1000088_commit[0]);
wire [0:0] memory_commands_blk1000088_c1_s277_bank95_en = (blk1000088_r0_live && blk1000088_commit[1]);
wire [0:0] memory_commands_blk1000088_c1_s288_bank99_en = (blk1000088_r0_live && blk1000088_commit[1]);
wire [0:0] memory_commands_blk1000088_c1_s290_bank103_en = (blk1000088_r0_live && blk1000088_commit[1]);
wire [0:0] memory_commands_blk1000088_c2_s34_bank87_en = (blk1000088_r0_live && blk1000088_commit[2]);
wire [8:0] memory_commands_blk1000088_c2_s34_bank87_addr = lreg_b1000088_c1_s240_240;
wire [0:0] memory_commands_blk1000088_c2_s55_bank87_en = (blk1000088_r0_live && blk1000088_commit[2]);
wire [8:0] memory_commands_blk1000088_c2_s55_bank87_addr = lreg_b1000088_c1_s241_241;
wire [0:0] memory_commands_blk1000088_c5_s46_bank107_en = (blk1000088_r0_live && blk1000088_commit[5]);
wire [3:0] memory_commands_blk1000088_c5_s46_bank107_addr = (lreg_b1000088_c1_s273_273[capture_b88_c1_s273_row_read_e5_age4_r0]) & 4'hf;
wire [0:0] memory_commands_blk1000090_c0_s3_bank80_en = (blk1000090_r0_live && blk1000090_commit[0]);
wire [0:0] memory_commands_blk1000094_c0_s0_bank76_en = (blk1000094_r0_live && blk1000094_commit[0]);
wire [12:0] memory_commands_blk1000094_c0_s0_bank76_addr = arch_r6128;
wire [0:0] memory_commands_blk1000095_c0_s0_bank72_en = (blk1000095_r0_live && blk1000095_commit[0]);
wire [12:0] memory_commands_blk1000095_c0_s0_bank72_addr = arch_r6128;
wire [0:0] memory_commands_blk1000098_c0_s0_bank76_en = (blk1000098_r0_live && blk1000098_commit[0]);
wire [12:0] memory_commands_blk1000098_c0_s0_bank76_addr = arch_r6129;
wire [0:0] memory_commands_blk1000099_c0_s0_bank72_en = (blk1000099_r0_live && blk1000099_commit[0]);
wire [12:0] memory_commands_blk1000099_c0_s0_bank72_addr = arch_r6129;
wire [0:0] memory_commands_blk1000101_c0_s2_bank72_en = (blk1000101_r0_live && blk1000101_commit[0]);
wire [12:0] memory_commands_blk1000101_c0_s2_bank72_addr = (direct_out_b1000101_c0_s1_use_e0_exclude_c0_s1 & 13'h1fff);
wire [0:0] memory_commands_blk1000103_c0_s0_bank69_en = (blk1000103_r0_live && blk1000103_commit[0]);
wire [9:0] memory_commands_blk1000103_c0_s0_bank69_addr = arch_r4500;
wire [0:0] memory_commands_blk1000104_c0_s0_bank65_en = (blk1000104_r0_live && blk1000104_commit[0]);
wire [9:0] memory_commands_blk1000104_c0_s0_bank65_addr = arch_r4500;
wire [0:0] memory_commands_blk1000107_c0_s0_bank61_en = (blk1000107_r0_live && blk1000107_commit[0]);
wire [9:0] memory_commands_blk1000107_c0_s0_bank61_addr = arch_r4504;
wire [0:0] memory_commands_blk1000108_c0_s0_bank57_en = (blk1000108_r0_live && blk1000108_commit[0]);
wire [9:0] memory_commands_blk1000108_c0_s0_bank57_addr = arch_r4504;
wire [0:0] memory_commands_blk1000111_c0_s0_bank53_en = (blk1000111_r0_live && blk1000111_commit[0]);
wire [9:0] memory_commands_blk1000111_c0_s0_bank53_addr = arch_r4508;
wire [0:0] memory_commands_blk1000112_c0_s0_bank49_en = (blk1000112_r0_live && blk1000112_commit[0]);
wire [9:0] memory_commands_blk1000112_c0_s0_bank49_addr = arch_r4508;
wire [0:0] memory_commands_blk1000115_c0_s0_bank45_en = (blk1000115_r0_live && blk1000115_commit[0]);
wire [9:0] memory_commands_blk1000115_c0_s0_bank45_addr = arch_r4512;
wire [0:0] memory_commands_blk1000116_c0_s0_bank41_en = (blk1000116_r0_live && blk1000116_commit[0]);
wire [9:0] memory_commands_blk1000116_c0_s0_bank41_addr = arch_r4512;
wire [0:0] memory_commands_blk1000119_c0_s0_bank37_en = (blk1000119_r0_live && blk1000119_commit[0]);
wire [9:0] memory_commands_blk1000119_c0_s0_bank37_addr = arch_r4516;
wire [0:0] memory_commands_blk1000120_c0_s0_bank33_en = (blk1000120_r0_live && blk1000120_commit[0]);
wire [9:0] memory_commands_blk1000120_c0_s0_bank33_addr = arch_r4516;
wire [0:0] memory_commands_blk1000123_c0_s0_bank29_en = (blk1000123_r0_live && blk1000123_commit[0]);
wire [9:0] memory_commands_blk1000123_c0_s0_bank29_addr = arch_r4520;
wire [0:0] memory_commands_blk1000124_c0_s0_bank25_en = (blk1000124_r0_live && blk1000124_commit[0]);
wire [9:0] memory_commands_blk1000124_c0_s0_bank25_addr = arch_r4520;
wire [0:0] memory_commands_blk1000127_c0_s0_bank21_en = (blk1000127_r0_live && blk1000127_commit[0]);
wire [9:0] memory_commands_blk1000127_c0_s0_bank21_addr = arch_r4524;
wire [0:0] memory_commands_blk1000128_c0_s0_bank17_en = (blk1000128_r0_live && blk1000128_commit[0]);
wire [9:0] memory_commands_blk1000128_c0_s0_bank17_addr = arch_r4524;
wire [0:0] memory_commands_blk1000131_c0_s0_bank13_en = (blk1000131_r0_live && blk1000131_commit[0]);
wire [9:0] memory_commands_blk1000131_c0_s0_bank13_addr = arch_r4528;
wire [0:0] memory_commands_blk1000132_c0_s0_bank9_en = (blk1000132_r0_live && blk1000132_commit[0]);
wire [9:0] memory_commands_blk1000132_c0_s0_bank9_addr = arch_r4528;
wire [0:0] memory_commands_blk1000134_c0_s3_bank88_en = (blk1000134_r0_live && blk1000134_commit[0]);
wire [0:0] memory_commands_blk1000135_c0_s2_bank88_en = (blk1000135_r0_live && blk1000135_commit[0]);
wire [9:0] memory_commands_bank9_p0_address_0_value = (blk1000132_r0_live ? memory_commands_blk1000132_c0_s0_bank9_addr : bank9_reset_p0_addr);
wire [31:0] memory_commands_bank9_p0_data_0_value = (blk1000132_r0_live ? store_b132_c0_s0_payload_use_e0 : 32'd2047);
wire [0:0] memory_commands_bank9_p0_en = (memory_commands_blk1000132_c0_s0_bank9_en | bank9_reset_p0_en);
wire [9:0] memory_commands_bank13_p0_address_0_value = (blk1000131_r0_live ? memory_commands_blk1000131_c0_s0_bank13_addr : bank13_reset_p0_addr);
wire [31:0] memory_commands_bank13_p0_data_0_value = (blk1000131_r0_live ? store_b131_c0_s0_payload_use_e0 : 32'd2047);
wire [0:0] memory_commands_bank13_p0_en = (memory_commands_blk1000131_c0_s0_bank13_en | bank13_reset_p0_en);
wire [9:0] memory_commands_bank17_p0_address_0_value = (blk1000128_r0_live ? memory_commands_blk1000128_c0_s0_bank17_addr : bank17_reset_p0_addr);
wire [31:0] memory_commands_bank17_p0_data_0_value = (blk1000128_r0_live ? store_b128_c0_s0_payload_use_e0 : 32'd2047);
wire [0:0] memory_commands_bank17_p0_en = (memory_commands_blk1000128_c0_s0_bank17_en | bank17_reset_p0_en);
wire [9:0] memory_commands_bank21_p0_address_0_value = (blk1000127_r0_live ? memory_commands_blk1000127_c0_s0_bank21_addr : bank21_reset_p0_addr);
wire [31:0] memory_commands_bank21_p0_data_0_value = (blk1000127_r0_live ? store_b127_c0_s0_payload_use_e0 : 32'd2047);
wire [0:0] memory_commands_bank21_p0_en = (memory_commands_blk1000127_c0_s0_bank21_en | bank21_reset_p0_en);
wire [9:0] memory_commands_bank25_p0_address_0_value = (blk1000124_r0_live ? memory_commands_blk1000124_c0_s0_bank25_addr : bank25_reset_p0_addr);
wire [31:0] memory_commands_bank25_p0_data_0_value = (blk1000124_r0_live ? store_b124_c0_s0_payload_use_e0 : 32'd2047);
wire [0:0] memory_commands_bank25_p0_en = (memory_commands_blk1000124_c0_s0_bank25_en | bank25_reset_p0_en);
wire [9:0] memory_commands_bank29_p0_address_0_value = (blk1000123_r0_live ? memory_commands_blk1000123_c0_s0_bank29_addr : bank29_reset_p0_addr);
wire [31:0] memory_commands_bank29_p0_data_0_value = (blk1000123_r0_live ? store_b123_c0_s0_payload_use_e0 : 32'd2047);
wire [0:0] memory_commands_bank29_p0_en = (memory_commands_blk1000123_c0_s0_bank29_en | bank29_reset_p0_en);
wire [9:0] memory_commands_bank33_p0_address_0_value = (blk1000120_r0_live ? memory_commands_blk1000120_c0_s0_bank33_addr : bank33_reset_p0_addr);
wire [31:0] memory_commands_bank33_p0_data_0_value = (blk1000120_r0_live ? store_b120_c0_s0_payload_use_e0 : 32'd2047);
wire [0:0] memory_commands_bank33_p0_en = (memory_commands_blk1000120_c0_s0_bank33_en | bank33_reset_p0_en);
wire [9:0] memory_commands_bank37_p0_address_0_value = (blk1000119_r0_live ? memory_commands_blk1000119_c0_s0_bank37_addr : bank37_reset_p0_addr);
wire [31:0] memory_commands_bank37_p0_data_0_value = (blk1000119_r0_live ? store_b119_c0_s0_payload_use_e0 : 32'd2047);
wire [0:0] memory_commands_bank37_p0_en = (memory_commands_blk1000119_c0_s0_bank37_en | bank37_reset_p0_en);
wire [9:0] memory_commands_bank41_p0_address_0_value = (blk1000116_r0_live ? memory_commands_blk1000116_c0_s0_bank41_addr : bank41_reset_p0_addr);
wire [31:0] memory_commands_bank41_p0_data_0_value = (blk1000116_r0_live ? store_b116_c0_s0_payload_use_e0 : 32'd2047);
wire [0:0] memory_commands_bank41_p0_en = (memory_commands_blk1000116_c0_s0_bank41_en | bank41_reset_p0_en);
wire [9:0] memory_commands_bank45_p0_address_0_value = (blk1000115_r0_live ? memory_commands_blk1000115_c0_s0_bank45_addr : bank45_reset_p0_addr);
wire [31:0] memory_commands_bank45_p0_data_0_value = (blk1000115_r0_live ? store_b115_c0_s0_payload_use_e0 : 32'd2047);
wire [0:0] memory_commands_bank45_p0_en = (memory_commands_blk1000115_c0_s0_bank45_en | bank45_reset_p0_en);
wire [9:0] memory_commands_bank49_p0_address_0_value = (blk1000112_r0_live ? memory_commands_blk1000112_c0_s0_bank49_addr : bank49_reset_p0_addr);
wire [31:0] memory_commands_bank49_p0_data_0_value = (blk1000112_r0_live ? store_b112_c0_s0_payload_use_e0 : 32'd2047);
wire [0:0] memory_commands_bank49_p0_en = (memory_commands_blk1000112_c0_s0_bank49_en | bank49_reset_p0_en);
wire [9:0] memory_commands_bank53_p0_address_0_value = (blk1000111_r0_live ? memory_commands_blk1000111_c0_s0_bank53_addr : bank53_reset_p0_addr);
wire [31:0] memory_commands_bank53_p0_data_0_value = (blk1000111_r0_live ? store_b111_c0_s0_payload_use_e0 : 32'd2047);
wire [0:0] memory_commands_bank53_p0_en = (memory_commands_blk1000111_c0_s0_bank53_en | bank53_reset_p0_en);
wire [9:0] memory_commands_bank57_p0_address_0_value = (blk1000108_r0_live ? memory_commands_blk1000108_c0_s0_bank57_addr : bank57_reset_p0_addr);
wire [31:0] memory_commands_bank57_p0_data_0_value = (blk1000108_r0_live ? store_b108_c0_s0_payload_use_e0 : 32'd2047);
wire [0:0] memory_commands_bank57_p0_en = (memory_commands_blk1000108_c0_s0_bank57_en | bank57_reset_p0_en);
wire [9:0] memory_commands_bank61_p0_address_0_value = (blk1000107_r0_live ? memory_commands_blk1000107_c0_s0_bank61_addr : bank61_reset_p0_addr);
wire [31:0] memory_commands_bank61_p0_data_0_value = (blk1000107_r0_live ? store_b107_c0_s0_payload_use_e0 : 32'd2047);
wire [0:0] memory_commands_bank61_p0_en = (memory_commands_blk1000107_c0_s0_bank61_en | bank61_reset_p0_en);
wire [9:0] memory_commands_bank65_p0_address_0_value = (blk1000104_r0_live ? memory_commands_blk1000104_c0_s0_bank65_addr : bank65_reset_p0_addr);
wire [31:0] memory_commands_bank65_p0_data_0_value = (blk1000104_r0_live ? store_b104_c0_s0_payload_use_e0 : 32'd2047);
wire [0:0] memory_commands_bank65_p0_en = (memory_commands_blk1000104_c0_s0_bank65_en | bank65_reset_p0_en);
wire [9:0] memory_commands_bank69_p0_address_0_value = (blk1000103_r0_live ? memory_commands_blk1000103_c0_s0_bank69_addr : bank69_reset_p0_addr);
wire [31:0] memory_commands_bank69_p0_data_0_value = (blk1000103_r0_live ? store_b103_c0_s0_payload_use_e0 : 32'd2047);
wire [0:0] memory_commands_bank69_p0_en = (memory_commands_blk1000103_c0_s0_bank69_en | bank69_reset_p0_en);
wire [12:0] memory_commands_bank72_p0_address_0_value = (blk1000088_r0_c0_selected ? direct_out_b1000088_c0_s489_use_e0_exclude_c0_s489 : memory_commands_blk1000095_c0_s0_bank72_addr);
wire [0:0] memory_commands_bank72_p0_address_0_valid = (blk1000088_r0_c0_selected | blk1000095_r0_live);
wire [12:0] memory_commands_bank72_p0_address_1_value = (blk1000099_r0_live ? memory_commands_blk1000099_c0_s0_bank72_addr : memory_commands_blk1000101_c0_s2_bank72_addr);
wire [0:0] memory_commands_bank72_p0_address_1_valid = (blk1000099_r0_live | blk1000101_r0_live);
wire [12:0] memory_commands_bank72_p0_address_2_value = (memory_commands_bank72_p0_address_0_valid ? memory_commands_bank72_p0_address_0_value : memory_commands_bank72_p0_address_1_value);
wire [0:0] memory_commands_bank72_p0_address_2_valid = (memory_commands_bank72_p0_address_0_valid | memory_commands_bank72_p0_address_1_valid);
wire [12:0] memory_commands_bank72_p0_address_3_value = (memory_commands_bank72_p0_address_2_valid ? memory_commands_bank72_p0_address_2_value : bank72_reset_p0_addr);
wire [31:0] memory_commands_bank72_p0_data_0_value = (blk1000095_r0_live ? store_b95_c0_s0_payload_use_e0 : store_b99_c0_s0_payload_use_e0);
wire [0:0] memory_commands_bank72_p0_data_0_valid = (blk1000095_r0_live | blk1000099_r0_live);
wire [31:0] memory_commands_bank72_p0_data_1_value = (blk1000101_r0_live ? blk1000101_write_1_0_6018_data : 32'd0);
wire [31:0] memory_commands_bank72_p0_data_2_value = (memory_commands_bank72_p0_data_0_valid ? memory_commands_bank72_p0_data_0_value : memory_commands_bank72_p0_data_1_value);
wire [0:0] memory_commands_bank72_p0_en = ((((memory_commands_blk1000088_c0_s490_bank72_en | memory_commands_blk1000095_c0_s0_bank72_en) | memory_commands_blk1000099_c0_s0_bank72_en) | memory_commands_blk1000101_c0_s2_bank72_en) | bank72_reset_p0_en);
wire [0:0] memory_commands_bank72_p0_we = (((memory_commands_blk1000095_c0_s0_bank72_en | memory_commands_blk1000099_c0_s0_bank72_en) | memory_commands_blk1000101_c0_s2_bank72_en) | bank72_reset_p0_en);
wire [12:0] memory_commands_bank76_p0_address_0_value = (blk1000088_r0_c0_selected ? direct_out_b1000088_c0_s488_use_e0_exclude_c0_s488 : memory_commands_blk1000094_c0_s0_bank76_addr);
wire [0:0] memory_commands_bank76_p0_address_0_valid = (blk1000088_r0_c0_selected | blk1000094_r0_live);
wire [12:0] memory_commands_bank76_p0_address_1_value = (blk1000098_r0_live ? memory_commands_blk1000098_c0_s0_bank76_addr : bank76_reset_p0_addr);
wire [12:0] memory_commands_bank76_p0_address_2_value = (memory_commands_bank76_p0_address_0_valid ? memory_commands_bank76_p0_address_0_value : memory_commands_bank76_p0_address_1_value);
wire [31:0] memory_commands_bank76_p0_data_0_value = (blk1000094_r0_live ? store_b94_c0_s0_payload_use_e0 : store_b98_c0_s0_payload_use_e0);
wire [0:0] memory_commands_bank76_p0_data_0_valid = (blk1000094_r0_live | blk1000098_r0_live);
wire [31:0] memory_commands_bank76_p0_data_1_value = (memory_commands_bank76_p0_data_0_valid ? memory_commands_bank76_p0_data_0_value : 32'd0);
wire [0:0] memory_commands_bank76_p0_en = (((memory_commands_blk1000088_c0_s491_bank76_en | memory_commands_blk1000094_c0_s0_bank76_en) | memory_commands_blk1000098_c0_s0_bank76_en) | bank76_reset_p0_en);
wire [0:0] memory_commands_bank76_p0_we = ((memory_commands_blk1000094_c0_s0_bank76_en | memory_commands_blk1000098_c0_s0_bank76_en) | bank76_reset_p0_en);
wire [12:0] memory_commands_bank80_p0_address_0_value = (blk1000088_r0_c0_selected ? direct_out_b1000088_c0_s492_use_e0_exclude_c0_s492 : direct_out_b1000090_c0_s2_use_e0_exclude_c0_s2);
wire [0:0] memory_commands_bank80_p0_address_0_valid = (blk1000088_r0_c0_selected | blk1000090_r0_live);
wire [12:0] memory_commands_bank80_p0_address_1_value = (memory_commands_bank80_p0_address_0_valid ? memory_commands_bank80_p0_address_0_value : bank80_reset_p0_addr);
wire [31:0] memory_commands_bank80_p0_data_0_value = (blk1000090_r0_live ? blk1000090_write_1_0_5996_data : 32'd0);
wire [0:0] memory_commands_bank80_p0_en = ((memory_commands_blk1000088_c0_s493_bank80_en | memory_commands_blk1000090_c0_s3_bank80_en) | bank80_reset_p0_en);
wire [0:0] memory_commands_bank80_p0_we = (memory_commands_blk1000090_c0_s3_bank80_en | bank80_reset_p0_en);
wire [13:0] memory_commands_bank88_p0_address_0_value = (blk1000088_r0_c0_selected ? direct_out_b1000088_c0_s495_use_e0_exclude_c0_s495 : direct_out_b1000134_c0_s2_use_e0_exclude_c0_s2);
wire [0:0] memory_commands_bank88_p0_address_0_valid = (blk1000088_r0_c0_selected | blk1000134_r0_live);
wire [13:0] memory_commands_bank88_p0_address_1_value = (blk1000135_r0_live ? direct_out_b1000135_c0_s1_use_e0_exclude_c0_s1 : bank88_reset_p0_addr);
wire [13:0] memory_commands_bank88_p0_address_2_value = (memory_commands_bank88_p0_address_0_valid ? memory_commands_bank88_p0_address_0_value : memory_commands_bank88_p0_address_1_value);
wire [31:0] memory_commands_bank88_p0_data_0_value = (blk1000134_r0_live ? blk1000134_write_1_0_6088_data : store_b135_c0_s2_payload_use_e0);
wire [0:0] memory_commands_bank88_p0_data_0_valid = (blk1000134_r0_live | blk1000135_r0_live);
wire [31:0] memory_commands_bank88_p0_data_1_value = (memory_commands_bank88_p0_data_0_valid ? memory_commands_bank88_p0_data_0_value : 32'd0);
wire [0:0] memory_commands_bank88_p0_en = (((memory_commands_blk1000088_c0_s496_bank88_en | memory_commands_blk1000134_c0_s3_bank88_en) | memory_commands_blk1000135_c0_s2_bank88_en) | bank88_reset_p0_en);
wire [0:0] memory_commands_bank88_p0_we = ((memory_commands_blk1000134_c0_s3_bank88_en | memory_commands_blk1000135_c0_s2_bank88_en) | bank88_reset_p0_en);
assign bank_2_p1_en = memory_commands_blk1000087_c1_s0_bank2_en;
assign bank_6_p1_en = memory_commands_blk1000087_c1_s2_bank6_en;
assign bank_9_p0_en = memory_commands_bank9_p0_en;
assign bank_9_p0_addr = memory_commands_bank9_p0_address_0_value;
assign bank_9_p0_wdata = memory_commands_bank9_p0_data_0_value;
assign bank_9_p1_en = memory_commands_blk1000088_c0_s472_bank9_en;
assign bank_13_p0_en = memory_commands_bank13_p0_en;
assign bank_13_p0_addr = memory_commands_bank13_p0_address_0_value;
assign bank_13_p0_wdata = memory_commands_bank13_p0_data_0_value;
assign bank_13_p1_en = memory_commands_blk1000088_c0_s473_bank13_en;
assign bank_17_p0_en = memory_commands_bank17_p0_en;
assign bank_17_p0_addr = memory_commands_bank17_p0_address_0_value;
assign bank_17_p0_wdata = memory_commands_bank17_p0_data_0_value;
assign bank_17_p1_en = memory_commands_blk1000088_c0_s474_bank17_en;
assign bank_21_p0_en = memory_commands_bank21_p0_en;
assign bank_21_p0_addr = memory_commands_bank21_p0_address_0_value;
assign bank_21_p0_wdata = memory_commands_bank21_p0_data_0_value;
assign bank_21_p1_en = memory_commands_blk1000088_c0_s475_bank21_en;
assign bank_25_p0_en = memory_commands_bank25_p0_en;
assign bank_25_p0_addr = memory_commands_bank25_p0_address_0_value;
assign bank_25_p0_wdata = memory_commands_bank25_p0_data_0_value;
assign bank_25_p1_en = memory_commands_blk1000088_c0_s476_bank25_en;
assign bank_29_p0_en = memory_commands_bank29_p0_en;
assign bank_29_p0_addr = memory_commands_bank29_p0_address_0_value;
assign bank_29_p0_wdata = memory_commands_bank29_p0_data_0_value;
assign bank_29_p1_en = memory_commands_blk1000088_c0_s477_bank29_en;
assign bank_33_p0_en = memory_commands_bank33_p0_en;
assign bank_33_p0_addr = memory_commands_bank33_p0_address_0_value;
assign bank_33_p0_wdata = memory_commands_bank33_p0_data_0_value;
assign bank_33_p1_en = memory_commands_blk1000088_c0_s478_bank33_en;
assign bank_37_p0_en = memory_commands_bank37_p0_en;
assign bank_37_p0_addr = memory_commands_bank37_p0_address_0_value;
assign bank_37_p0_wdata = memory_commands_bank37_p0_data_0_value;
assign bank_37_p1_en = memory_commands_blk1000088_c0_s479_bank37_en;
assign bank_41_p0_en = memory_commands_bank41_p0_en;
assign bank_41_p0_addr = memory_commands_bank41_p0_address_0_value;
assign bank_41_p0_wdata = memory_commands_bank41_p0_data_0_value;
assign bank_41_p1_en = memory_commands_blk1000088_c0_s480_bank41_en;
assign bank_45_p0_en = memory_commands_bank45_p0_en;
assign bank_45_p0_addr = memory_commands_bank45_p0_address_0_value;
assign bank_45_p0_wdata = memory_commands_bank45_p0_data_0_value;
assign bank_45_p1_en = memory_commands_blk1000088_c0_s481_bank45_en;
assign bank_49_p0_en = memory_commands_bank49_p0_en;
assign bank_49_p0_addr = memory_commands_bank49_p0_address_0_value;
assign bank_49_p0_wdata = memory_commands_bank49_p0_data_0_value;
assign bank_49_p1_en = memory_commands_blk1000088_c0_s482_bank49_en;
assign bank_53_p0_en = memory_commands_bank53_p0_en;
assign bank_53_p0_addr = memory_commands_bank53_p0_address_0_value;
assign bank_53_p0_wdata = memory_commands_bank53_p0_data_0_value;
assign bank_53_p1_en = memory_commands_blk1000088_c0_s483_bank53_en;
assign bank_57_p0_en = memory_commands_bank57_p0_en;
assign bank_57_p0_addr = memory_commands_bank57_p0_address_0_value;
assign bank_57_p0_wdata = memory_commands_bank57_p0_data_0_value;
assign bank_57_p1_en = memory_commands_blk1000088_c0_s484_bank57_en;
assign bank_61_p0_en = memory_commands_bank61_p0_en;
assign bank_61_p0_addr = memory_commands_bank61_p0_address_0_value;
assign bank_61_p0_wdata = memory_commands_bank61_p0_data_0_value;
assign bank_61_p1_en = memory_commands_blk1000088_c0_s485_bank61_en;
assign bank_65_p0_en = memory_commands_bank65_p0_en;
assign bank_65_p0_addr = memory_commands_bank65_p0_address_0_value;
assign bank_65_p0_wdata = memory_commands_bank65_p0_data_0_value;
assign bank_65_p1_en = memory_commands_blk1000088_c0_s486_bank65_en;
assign bank_69_p0_en = memory_commands_bank69_p0_en;
assign bank_69_p0_addr = memory_commands_bank69_p0_address_0_value;
assign bank_69_p0_wdata = memory_commands_bank69_p0_data_0_value;
assign bank_69_p1_en = memory_commands_blk1000088_c0_s487_bank69_en;
assign bank_72_p0_en = memory_commands_bank72_p0_en;
assign bank_72_p0_we = memory_commands_bank72_p0_we;
assign bank_72_p0_addr = memory_commands_bank72_p0_address_3_value;
assign bank_72_p0_wdata = memory_commands_bank72_p0_data_2_value;
assign bank_76_p0_en = memory_commands_bank76_p0_en;
assign bank_76_p0_we = memory_commands_bank76_p0_we;
assign bank_76_p0_addr = memory_commands_bank76_p0_address_2_value;
assign bank_76_p0_wdata = memory_commands_bank76_p0_data_1_value;
assign bank_80_p0_en = memory_commands_bank80_p0_en;
assign bank_80_p0_we = memory_commands_bank80_p0_we;
assign bank_80_p0_addr = memory_commands_bank80_p0_address_1_value;
assign bank_80_p0_wdata = memory_commands_bank80_p0_data_0_value;
assign bank_87_p0_en = memory_commands_blk1000088_c2_s34_bank87_en;
assign bank_87_p0_addr = memory_commands_blk1000088_c2_s34_bank87_addr;
assign bank_87_p1_en = memory_commands_blk1000088_c2_s55_bank87_en;
assign bank_87_p1_addr = memory_commands_blk1000088_c2_s55_bank87_addr;
assign bank_88_p0_en = memory_commands_bank88_p0_en;
assign bank_88_p0_we = memory_commands_bank88_p0_we;
assign bank_88_p0_addr = memory_commands_bank88_p0_address_2_value;
assign bank_88_p0_wdata = memory_commands_bank88_p0_data_1_value;
assign bank_95_p0_en = memory_commands_blk1000088_c1_s277_bank95_en;
assign bank_99_p0_en = memory_commands_blk1000088_c1_s288_bank99_en;
assign bank_103_p0_en = memory_commands_blk1000088_c1_s290_bank103_en;
assign bank_107_p0_en = memory_commands_blk1000088_c5_s46_bank107_en;
assign bank_107_p0_addr = memory_commands_blk1000088_c5_s46_bank107_addr;
`ifndef SYNTHESIS
`ifndef SIDERIX_DISABLE_SCHEDULE_ASSERTIONS
always @(posedge clk) begin
    if (rst_n && (((bank9_reset_p0_en) && (((bank9_reset_p0_addr) !== bank_9_p0_addr) || ((1'b1) !== memory_commands_bank9_p0_en) || ((1'b1) && (((32'd2047) !== bank_9_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000132_c0_s0_bank9_en) && (((memory_commands_blk1000132_c0_s0_bank9_addr) !== bank_9_p0_addr) || ((1'b1) !== memory_commands_bank9_p0_en) || ((1'b1) && (((store_b132_c0_s0_payload_use_e0) !== bank_9_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 9 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank13_reset_p0_en) && (((bank13_reset_p0_addr) !== bank_13_p0_addr) || ((1'b1) !== memory_commands_bank13_p0_en) || ((1'b1) && (((32'd2047) !== bank_13_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000131_c0_s0_bank13_en) && (((memory_commands_blk1000131_c0_s0_bank13_addr) !== bank_13_p0_addr) || ((1'b1) !== memory_commands_bank13_p0_en) || ((1'b1) && (((store_b131_c0_s0_payload_use_e0) !== bank_13_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 13 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank17_reset_p0_en) && (((bank17_reset_p0_addr) !== bank_17_p0_addr) || ((1'b1) !== memory_commands_bank17_p0_en) || ((1'b1) && (((32'd2047) !== bank_17_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000128_c0_s0_bank17_en) && (((memory_commands_blk1000128_c0_s0_bank17_addr) !== bank_17_p0_addr) || ((1'b1) !== memory_commands_bank17_p0_en) || ((1'b1) && (((store_b128_c0_s0_payload_use_e0) !== bank_17_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 17 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank21_reset_p0_en) && (((bank21_reset_p0_addr) !== bank_21_p0_addr) || ((1'b1) !== memory_commands_bank21_p0_en) || ((1'b1) && (((32'd2047) !== bank_21_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000127_c0_s0_bank21_en) && (((memory_commands_blk1000127_c0_s0_bank21_addr) !== bank_21_p0_addr) || ((1'b1) !== memory_commands_bank21_p0_en) || ((1'b1) && (((store_b127_c0_s0_payload_use_e0) !== bank_21_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 21 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank25_reset_p0_en) && (((bank25_reset_p0_addr) !== bank_25_p0_addr) || ((1'b1) !== memory_commands_bank25_p0_en) || ((1'b1) && (((32'd2047) !== bank_25_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000124_c0_s0_bank25_en) && (((memory_commands_blk1000124_c0_s0_bank25_addr) !== bank_25_p0_addr) || ((1'b1) !== memory_commands_bank25_p0_en) || ((1'b1) && (((store_b124_c0_s0_payload_use_e0) !== bank_25_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 25 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank29_reset_p0_en) && (((bank29_reset_p0_addr) !== bank_29_p0_addr) || ((1'b1) !== memory_commands_bank29_p0_en) || ((1'b1) && (((32'd2047) !== bank_29_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000123_c0_s0_bank29_en) && (((memory_commands_blk1000123_c0_s0_bank29_addr) !== bank_29_p0_addr) || ((1'b1) !== memory_commands_bank29_p0_en) || ((1'b1) && (((store_b123_c0_s0_payload_use_e0) !== bank_29_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 29 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank33_reset_p0_en) && (((bank33_reset_p0_addr) !== bank_33_p0_addr) || ((1'b1) !== memory_commands_bank33_p0_en) || ((1'b1) && (((32'd2047) !== bank_33_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000120_c0_s0_bank33_en) && (((memory_commands_blk1000120_c0_s0_bank33_addr) !== bank_33_p0_addr) || ((1'b1) !== memory_commands_bank33_p0_en) || ((1'b1) && (((store_b120_c0_s0_payload_use_e0) !== bank_33_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 33 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank37_reset_p0_en) && (((bank37_reset_p0_addr) !== bank_37_p0_addr) || ((1'b1) !== memory_commands_bank37_p0_en) || ((1'b1) && (((32'd2047) !== bank_37_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000119_c0_s0_bank37_en) && (((memory_commands_blk1000119_c0_s0_bank37_addr) !== bank_37_p0_addr) || ((1'b1) !== memory_commands_bank37_p0_en) || ((1'b1) && (((store_b119_c0_s0_payload_use_e0) !== bank_37_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 37 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank41_reset_p0_en) && (((bank41_reset_p0_addr) !== bank_41_p0_addr) || ((1'b1) !== memory_commands_bank41_p0_en) || ((1'b1) && (((32'd2047) !== bank_41_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000116_c0_s0_bank41_en) && (((memory_commands_blk1000116_c0_s0_bank41_addr) !== bank_41_p0_addr) || ((1'b1) !== memory_commands_bank41_p0_en) || ((1'b1) && (((store_b116_c0_s0_payload_use_e0) !== bank_41_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 41 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank45_reset_p0_en) && (((bank45_reset_p0_addr) !== bank_45_p0_addr) || ((1'b1) !== memory_commands_bank45_p0_en) || ((1'b1) && (((32'd2047) !== bank_45_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000115_c0_s0_bank45_en) && (((memory_commands_blk1000115_c0_s0_bank45_addr) !== bank_45_p0_addr) || ((1'b1) !== memory_commands_bank45_p0_en) || ((1'b1) && (((store_b115_c0_s0_payload_use_e0) !== bank_45_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 45 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank49_reset_p0_en) && (((bank49_reset_p0_addr) !== bank_49_p0_addr) || ((1'b1) !== memory_commands_bank49_p0_en) || ((1'b1) && (((32'd2047) !== bank_49_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000112_c0_s0_bank49_en) && (((memory_commands_blk1000112_c0_s0_bank49_addr) !== bank_49_p0_addr) || ((1'b1) !== memory_commands_bank49_p0_en) || ((1'b1) && (((store_b112_c0_s0_payload_use_e0) !== bank_49_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 49 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank53_reset_p0_en) && (((bank53_reset_p0_addr) !== bank_53_p0_addr) || ((1'b1) !== memory_commands_bank53_p0_en) || ((1'b1) && (((32'd2047) !== bank_53_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000111_c0_s0_bank53_en) && (((memory_commands_blk1000111_c0_s0_bank53_addr) !== bank_53_p0_addr) || ((1'b1) !== memory_commands_bank53_p0_en) || ((1'b1) && (((store_b111_c0_s0_payload_use_e0) !== bank_53_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 53 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank57_reset_p0_en) && (((bank57_reset_p0_addr) !== bank_57_p0_addr) || ((1'b1) !== memory_commands_bank57_p0_en) || ((1'b1) && (((32'd2047) !== bank_57_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000108_c0_s0_bank57_en) && (((memory_commands_blk1000108_c0_s0_bank57_addr) !== bank_57_p0_addr) || ((1'b1) !== memory_commands_bank57_p0_en) || ((1'b1) && (((store_b108_c0_s0_payload_use_e0) !== bank_57_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 57 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank61_reset_p0_en) && (((bank61_reset_p0_addr) !== bank_61_p0_addr) || ((1'b1) !== memory_commands_bank61_p0_en) || ((1'b1) && (((32'd2047) !== bank_61_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000107_c0_s0_bank61_en) && (((memory_commands_blk1000107_c0_s0_bank61_addr) !== bank_61_p0_addr) || ((1'b1) !== memory_commands_bank61_p0_en) || ((1'b1) && (((store_b107_c0_s0_payload_use_e0) !== bank_61_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 61 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank65_reset_p0_en) && (((bank65_reset_p0_addr) !== bank_65_p0_addr) || ((1'b1) !== memory_commands_bank65_p0_en) || ((1'b1) && (((32'd2047) !== bank_65_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000104_c0_s0_bank65_en) && (((memory_commands_blk1000104_c0_s0_bank65_addr) !== bank_65_p0_addr) || ((1'b1) !== memory_commands_bank65_p0_en) || ((1'b1) && (((store_b104_c0_s0_payload_use_e0) !== bank_65_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 65 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank69_reset_p0_en) && (((bank69_reset_p0_addr) !== bank_69_p0_addr) || ((1'b1) !== memory_commands_bank69_p0_en) || ((1'b1) && (((32'd2047) !== bank_69_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000103_c0_s0_bank69_en) && (((memory_commands_blk1000103_c0_s0_bank69_addr) !== bank_69_p0_addr) || ((1'b1) !== memory_commands_bank69_p0_en) || ((1'b1) && (((store_b103_c0_s0_payload_use_e0) !== bank_69_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 69 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((((blk1000088_r0_live) && (blk1000088_commit[0])) && ((((direct_out_b1000088_c0_s489_use_e0_exclude_c0_s489) & 13'h1fff) !== bank_72_p0_addr) || ((1'b0) !== bank_72_p0_we) || ((1'b0) && (((32'sd0) !== bank_72_p0_wdata))))) | ((bank72_reset_p0_en) && (((bank72_reset_p0_addr) !== bank_72_p0_addr) || ((1'b1) !== bank_72_p0_we) || ((1'b1) && (((32'd0) !== bank_72_p0_wdata) || (('1) !== 1'd1))))))) | ((((memory_commands_blk1000095_c0_s0_bank72_en) && (((memory_commands_blk1000095_c0_s0_bank72_addr) !== bank_72_p0_addr) || ((1'b1) !== bank_72_p0_we) || ((1'b1) && (((store_b95_c0_s0_payload_use_e0) !== bank_72_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk1000099_c0_s0_bank72_en) && (((memory_commands_blk1000099_c0_s0_bank72_addr) !== bank_72_p0_addr) || ((1'b1) !== bank_72_p0_we) || ((1'b1) && (((store_b99_c0_s0_payload_use_e0) !== bank_72_p0_wdata) || ((1'd1) !== 1'd1))))))))) | ((memory_commands_blk1000101_c0_s2_bank72_en) && (((memory_commands_blk1000101_c0_s2_bank72_addr) !== bank_72_p0_addr) || ((1'b1) !== bank_72_p0_we) || ((1'b1) && (((blk1000101_write_1_0_6018_data) !== bank_72_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 72 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((blk1000088_r0_live) && (blk1000088_commit[0])) && ((((direct_out_b1000088_c0_s488_use_e0_exclude_c0_s488) & 13'h1fff) !== bank_76_p0_addr) || ((1'b0) !== bank_76_p0_we) || ((1'b0) && (((32'sd0) !== bank_76_p0_wdata))))) | ((bank76_reset_p0_en) && (((bank76_reset_p0_addr) !== bank_76_p0_addr) || ((1'b1) !== bank_76_p0_we) || ((1'b1) && (((32'd0) !== bank_76_p0_wdata) || (('1) !== 1'd1))))))) | ((((memory_commands_blk1000094_c0_s0_bank76_en) && (((memory_commands_blk1000094_c0_s0_bank76_addr) !== bank_76_p0_addr) || ((1'b1) !== bank_76_p0_we) || ((1'b1) && (((store_b94_c0_s0_payload_use_e0) !== bank_76_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk1000098_c0_s0_bank76_en) && (((memory_commands_blk1000098_c0_s0_bank76_addr) !== bank_76_p0_addr) || ((1'b1) !== bank_76_p0_we) || ((1'b1) && (((store_b98_c0_s0_payload_use_e0) !== bank_76_p0_wdata) || ((1'd1) !== 1'd1)))))))))
        $fatal(1, "local-memory bank 76 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((blk1000088_r0_live) && (blk1000088_commit[0])) && ((((direct_out_b1000088_c0_s492_use_e0_exclude_c0_s492) & 13'h1fff) !== bank_80_p0_addr) || ((1'b0) !== bank_80_p0_we) || ((1'b0) && (((32'sd0) !== bank_80_p0_wdata))))) | ((bank80_reset_p0_en) && (((bank80_reset_p0_addr) !== bank_80_p0_addr) || ((1'b1) !== bank_80_p0_we) || ((1'b1) && (((32'd0) !== bank_80_p0_wdata) || (('1) !== 1'd1))))))) | ((memory_commands_blk1000090_c0_s3_bank80_en) && (((direct_out_b1000090_c0_s2_use_e0_exclude_c0_s2) !== bank_80_p0_addr) || ((1'b1) !== bank_80_p0_we) || ((1'b1) && (((blk1000090_write_1_0_5996_data) !== bank_80_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 80 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((blk1000088_r0_live) && (blk1000088_commit[0])) && ((((direct_out_b1000088_c0_s495_use_e0_exclude_c0_s495) & 14'h3fff) !== bank_88_p0_addr) || ((1'b0) !== bank_88_p0_we) || ((1'b0) && (((32'sd0) !== bank_88_p0_wdata))))) | ((bank88_reset_p0_en) && (((bank88_reset_p0_addr) !== bank_88_p0_addr) || ((1'b1) !== bank_88_p0_we) || ((1'b1) && (((32'd0) !== bank_88_p0_wdata) || (('1) !== 1'd1))))))) | ((((memory_commands_blk1000134_c0_s3_bank88_en) && (((direct_out_b1000134_c0_s2_use_e0_exclude_c0_s2) !== bank_88_p0_addr) || ((1'b1) !== bank_88_p0_we) || ((1'b1) && (((blk1000134_write_1_0_6088_data) !== bank_88_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk1000135_c0_s2_bank88_en) && (((direct_out_b1000135_c0_s1_use_e0_exclude_c0_s1) !== bank_88_p0_addr) || ((1'b1) !== bank_88_p0_we) || ((1'b1) && (((store_b135_c0_s2_payload_use_e0) !== bank_88_p0_wdata) || ((1'd1) !== 1'd1)))))))))
        $fatal(1, "local-memory bank 88 port 0 received conflicting scheduled commands");
end
`endif
`endif

// Architectural write networks (one-hot per context row)
wire arch_r4097_c0_we = (blk1000045_r0_live && blk1000045_commit[22]);
wire arch_r4098_c0_we = (blk1000045_r0_live && blk1000045_commit[22]);
wire arch_r4099_c0_we = (blk1000045_r0_live && blk1000045_commit[21]);
wire arch_r4100_c0_we = (blk1000045_r0_live && blk1000045_commit[21]);
wire arch_r4101_c0_we = (blk1000045_r0_live && blk1000045_commit[20]);
wire arch_r4102_c0_we = (blk1000045_r0_live && blk1000045_commit[20]);
wire arch_r4103_c0_we = (blk1000045_r0_live && blk1000045_commit[19]);
wire arch_r4104_c0_we = (blk1000045_r0_live && blk1000045_commit[19]);
wire arch_r4105_c0_we = (blk1000045_r0_live && blk1000045_commit[18]);
wire arch_r4106_c0_we = (blk1000045_r0_live && blk1000045_commit[18]);
wire arch_r4107_c0_we = (blk1000045_r0_live && blk1000045_commit[17]);
wire arch_r4108_c0_we = (blk1000045_r0_live && blk1000045_commit[17]);
wire arch_r4109_c0_we = (blk1000045_r0_live && blk1000045_commit[16]);
wire arch_r4110_c0_we = (blk1000045_r0_live && blk1000045_commit[16]);
wire arch_r4111_c0_we = (blk1000045_r0_live && blk1000045_commit[15]);
wire arch_r4112_c0_we = (blk1000045_r0_live && blk1000045_commit[15]);
wire arch_r4113_c0_we = (blk1000045_r0_live && blk1000045_commit[14]);
wire arch_r4114_c0_we = (blk1000045_r0_live && blk1000045_commit[14]);
wire arch_r4115_c0_we = (blk1000045_r0_live && blk1000045_commit[13]);
wire arch_r4116_c0_we = (blk1000045_r0_live && blk1000045_commit[13]);
wire arch_r4117_c0_we = (blk1000045_r0_live && blk1000045_commit[12]);
wire arch_r4118_c0_we = (blk1000045_r0_live && blk1000045_commit[12]);
wire arch_r4119_c0_we = (blk1000045_r0_live && blk1000045_commit[11]);
wire arch_r4120_c0_we = (blk1000045_r0_live && blk1000045_commit[11]);
wire arch_r4121_c0_we = (blk1000045_r0_live && blk1000045_commit[10]);
wire arch_r4122_c0_we = (blk1000045_r0_live && blk1000045_commit[10]);
wire arch_r4127_c0_we = (blk1000045_r0_live && blk1000045_commit[5]);
wire arch_r4128_c0_we = (blk1000045_r0_live && blk1000045_commit[5]);
wire arch_r4129_c0_we = (blk1000045_r0_live && blk1000045_commit[4]);
wire arch_r4130_c0_we = (blk1000045_r0_live && blk1000045_commit[4]);
wire arch_r4131_c0_we = (blk1000045_r0_live && blk1000045_commit[3]);
wire arch_r4132_c0_we = (blk1000045_r0_live && blk1000045_commit[3]);
wire arch_r4136_c0_we = (blk1000045_r0_live && blk1000045_commit[0]);
wire arch_r4137_c0_we = ((blk1000040_r0_live && blk1000040_r0_take_0) || blk1000136_r0_live);
reg [31:0] arch_wd_r4137_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000040_r0_live && (blk1000040_r0_take_0))): arch_wd_r4137_c0 = (32'sd0);
        ((blk1000136_r0_live && (blk1000136_r0_live))): arch_wd_r4137_c0 = (direct_out_b1000136_c0_s1_use_e0_exclude_c0_s1);
        default: arch_wd_r4137_c0 = 'bx;
    endcase
end
wire arch_r4138_c0_we = ((blk1000040_r0_live && blk1000040_r0_take_0) || (blk1000082_r0_live && blk1000082_commit[0]));
reg [5:0] arch_wd_r4138_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000040_r0_live && (blk1000040_r0_take_0))): arch_wd_r4138_c0 = (6'd0);
        ((blk1000082_r0_live && (blk1000082_commit[0]))): arch_wd_r4138_c0 = (direct_out_b1000082_c0_s2_use_e0_exclude_c0_s2);
        default: arch_wd_r4138_c0 = 'bx;
    endcase
end
wire arch_r4226_c0_we = (blk1000047_r0_live && blk1000047_commit[0]);
wire arch_r4227_c0_we = (blk1000049_r0_live && blk1000049_commit[0]);
wire arch_r4228_c0_we = (blk1000049_r0_live && blk1000049_commit[0]);
wire arch_r4229_c0_we = (blk1000062_r0_live && blk1000062_commit[0]);
wire arch_r4230_c0_we = (blk1000062_r0_live && blk1000062_commit[0]);
wire arch_r4231_c0_we = (blk1000075_r0_live && blk1000075_commit[0]);
wire arch_r4233_c0_we = (blk1000082_r0_live && blk1000082_commit[0]);
wire arch_r4234_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4235_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4236_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4237_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4238_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4239_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4240_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4241_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4242_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4243_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4244_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4245_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4246_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4247_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4248_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4249_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4250_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4251_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4252_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4253_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4254_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4255_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4256_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4257_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4258_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4259_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4260_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4261_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4262_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4263_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4264_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4265_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4266_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4267_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4268_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4269_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4270_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4271_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4272_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4273_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4274_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4275_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4276_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4277_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4278_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4279_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4280_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4281_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4282_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4283_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4284_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4285_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4286_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4287_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4288_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4289_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4290_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4291_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4292_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4293_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4294_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4295_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4296_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4297_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4298_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4299_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4300_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4301_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4302_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4303_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4304_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4305_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4306_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4307_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4308_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4309_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4310_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4311_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4312_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4313_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4314_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4315_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4316_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4317_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4318_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4319_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4320_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4321_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4322_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4327_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4328_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4329_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4330_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4331_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4332_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4333_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4334_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4335_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4336_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4337_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4338_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4339_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4340_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4341_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4342_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4343_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4344_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4345_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4346_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4347_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4348_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4349_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4350_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4351_c0_we = (blk1000084_r0_live && blk1000084_commit[0]);
wire arch_r4355_c0_we = (blk1000085_r0_live && blk1000085_r0_take_1);
wire arch_r4356_c0_we = (blk1000085_r0_live && blk1000085_r0_take_1);
wire arch_r4357_c0_we = (blk1000085_r0_live && blk1000085_r0_take_1);
wire arch_r4358_c0_we = (blk1000085_r0_live && blk1000085_r0_take_1);
wire arch_r4359_c0_we = (blk1000085_r0_live && blk1000085_r0_take_1);
wire arch_r4360_c0_we = (blk1000085_r0_live && blk1000085_r0_take_1);
wire arch_r4361_c0_we = (blk1000086_r0_live && blk1000086_commit[0]);
wire arch_r4362_c0_we = (blk1000086_r0_live && blk1000086_commit[0]);
wire arch_r4363_c0_we = (blk1000086_r0_live && blk1000086_commit[0]);
wire arch_r4364_c0_we = (blk1000089_r0_live && blk1000089_commit[0]);
wire arch_r4365_c0_we = (blk1000089_r0_live && blk1000089_commit[0]);
wire arch_r4366_c0_we = (blk1000089_r0_live && blk1000089_commit[0]);
wire arch_r4367_c0_we = (blk1000089_r0_live && blk1000089_r0_take_1);
wire arch_r4368_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4369_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4370_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4371_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4372_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4373_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4374_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4375_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4376_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4377_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4378_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4379_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4380_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4381_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4382_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4383_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4384_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4385_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4386_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4387_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4388_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4389_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4390_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4391_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4392_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4393_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4394_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4395_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4396_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4397_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4398_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4399_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4400_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4401_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4402_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4403_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4404_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4405_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4406_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4407_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4408_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4409_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4410_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4411_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4412_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4413_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4414_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4415_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4416_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4417_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4418_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4419_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4420_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4421_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4422_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4423_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4424_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4425_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4426_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4431_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4432_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4433_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4434_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4435_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4436_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4437_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4438_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4439_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4440_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4441_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4442_c0_we = (blk1000087_r0_live && blk1000087_commit[1]);
wire arch_r4443_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4444_c0_we = (blk1000087_r0_live && blk1000087_commit[1]);
wire arch_r4445_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4446_c0_we = (blk1000087_r0_live && blk1000087_commit[1]);
wire arch_r4447_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4448_c0_we = (blk1000087_r0_live && blk1000087_commit[1]);
wire arch_r4449_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4450_c0_we = (blk1000087_r0_live && blk1000087_commit[1]);
wire arch_r4451_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4452_c0_we = (blk1000087_r0_live && blk1000087_commit[1]);
wire arch_r4453_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4454_c0_we = (blk1000087_r0_live && blk1000087_commit[1]);
wire arch_r4455_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4456_c0_we = (blk1000087_r0_live && blk1000087_commit[1]);
wire arch_r4457_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4458_c0_we = (blk1000087_r0_live && blk1000087_commit[1]);
wire arch_r4459_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4460_c0_we = (blk1000087_r0_live && blk1000087_commit[1]);
wire arch_r4461_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4462_c0_we = (blk1000087_r0_live && blk1000087_commit[1]);
wire arch_r4463_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4464_c0_we = (blk1000087_r0_live && blk1000087_commit[1]);
wire arch_r4481_c0_we = (blk1000090_r0_live && blk1000090_r0_take_1);
wire arch_r4483_c0_we = (blk1000092_r0_live && blk1000092_commit[0]);
wire arch_r4484_c0_we = (blk1000096_r0_live && blk1000096_r0_take_1);
wire [13:0] arch_wd_r4484_c0 = direct_out_b1000096_c0_s0_use_e0_exclude_c0_s0[13:0];
wire arch_r4489_c0_we = (blk1000100_r0_live && blk1000100_r0_take_1);
wire [13:0] arch_wd_r4489_c0 = direct_out_b1000100_c0_s0_use_e0_exclude_c0_s0[13:0];
wire arch_r4494_c0_we = (blk1000101_r0_live && blk1000101_r0_take_1);
wire arch_r4495_c0_we = (blk1000101_r0_live && blk1000101_r0_take_1);
wire arch_r4498_c0_we = (blk1000105_r0_live && blk1000105_r0_take_1);
wire arch_r4500_c0_we = (blk1000102_r0_live && blk1000102_commit[0]);
wire arch_r4502_c0_we = (blk1000109_r0_live && blk1000109_r0_take_1);
wire arch_r4504_c0_we = (blk1000106_r0_live && blk1000106_commit[0]);
wire arch_r4506_c0_we = (blk1000113_r0_live && blk1000113_r0_take_1);
wire arch_r4508_c0_we = (blk1000110_r0_live && blk1000110_commit[0]);
wire arch_r4510_c0_we = (blk1000117_r0_live && blk1000117_r0_take_1);
wire arch_r4512_c0_we = (blk1000114_r0_live && blk1000114_commit[0]);
wire arch_r4514_c0_we = (blk1000121_r0_live && blk1000121_r0_take_1);
wire arch_r4516_c0_we = (blk1000118_r0_live && blk1000118_commit[0]);
wire arch_r4518_c0_we = (blk1000125_r0_live && blk1000125_r0_take_1);
wire arch_r4520_c0_we = (blk1000122_r0_live && blk1000122_commit[0]);
wire arch_r4522_c0_we = (blk1000129_r0_live && blk1000129_r0_take_1);
wire arch_r4524_c0_we = (blk1000126_r0_live && blk1000126_commit[0]);
wire arch_r4526_c0_we = (blk1000133_r0_live && blk1000133_r0_take_1);
wire arch_r4528_c0_we = (blk1000130_r0_live && blk1000130_commit[0]);
wire arch_r4530_c0_we = (blk1000134_r0_live && blk1000134_r0_take_1);
wire arch_r4531_c0_we = (blk1000134_r0_live && blk1000134_r0_take_1);
wire arch_r4534_c0_we = (blk1000135_r0_live && blk1000135_r0_take_1);
wire arch_r4568_c0_we = (blk1000031_r0_live && blk1000031_commit[0]);
wire arch_r4570_c0_we = (blk1000031_r0_live && blk1000031_commit[0]);
wire arch_r4577_c0_we = (blk1000040_r0_live && blk1000040_commit[0]);
wire arch_r4586_c0_we = (blk1000038_r0_live && blk1000038_commit[0]);
wire arch_r4596_c0_we = (blk1000035_r0_live && blk1000035_commit[0]);
wire arch_r4602_c0_we = (blk1000033_r0_live && blk1000033_commit[0]);
wire arch_r4979_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r4983_c0_we = (blk1000087_r0_live && blk1000087_commit[0]);
wire arch_r5527_c0_we = (blk1000087_r0_live && blk1000087_commit[1]);
wire arch_r5531_c0_we = (blk1000087_r0_live && blk1000087_commit[1]);
wire arch_r6004_c0_we = (blk1000075_r0_live && blk1000075_commit[0]);
wire arch_r6029_c0_we = (blk1000062_r0_live && blk1000062_commit[0]);
wire arch_r6057_c0_we = (blk1000049_r0_live && blk1000049_commit[0]);
wire arch_r6128_c0_we = (blk1000093_r0_live && blk1000093_commit[0]);
wire arch_r6129_c0_we = (blk1000097_r0_live && blk1000097_commit[0]);

// Local completion-value write enables

always @(posedge clk) begin
    if (!scope_reset_n_q) begin
        arch_r4096 <= 0;
        arch_r4097 <= 16'hbfba;
        arch_r4098 <= 16'hfe7d;
        arch_r4099 <= 16'ha79f;
        arch_r4100 <= 16'hff95;
        arch_r4101 <= 16'h4ef0;
        arch_r4102 <= 16'hf396;
        arch_r4103 <= 16'h269d;
        arch_r4104 <= 16'hfea7;
        arch_r4105 <= 0;
        arch_r4106 <= 0;
        arch_r4107 <= 0;
        arch_r4108 <= 0;
        arch_r4109 <= 0;
        arch_r4110 <= 0;
        arch_r4111 <= 0;
        arch_r4112 <= 0;
        arch_r4113 <= 0;
        arch_r4114 <= 0;
        arch_r4115 <= 0;
        arch_r4116 <= 0;
        arch_r4117 <= 12'h2b5;
        arch_r4118 <= 12'h113;
        arch_r4119 <= 12'h519;
        arch_r4120 <= 12'h17f;
        arch_r4121 <= 12'h1e4;
        arch_r4122 <= 12'h34c;
        arch_r4123 <= 32'h4000;
        arch_r4124 <= 32'h3c38;
        arch_r4125 <= 32'h2aab;
        arch_r4126 <= 32'h10000;
        arch_r4127 <= 12'h344;
        arch_r4128 <= 12'h600;
        arch_r4129 <= 12'h42;
        arch_r4130 <= 12'h4c;
        arch_r4131 <= 12'h21c;
        arch_r4132 <= 12'h3c0;
        arch_r4133 <= 0;
        arch_r4134 <= 0;
        arch_r4135 <= 0;
        arch_r4136 <= 0;
        arch_r4137 <= 0;
        arch_r4138 <= 0;
    end else begin
        if (blk1000001_r0_live) begin
        end
        if (blk1000016_r0_live) begin
        end
        if (blk1000017_r0_live) begin
        end
        if (blk1000018_r0_live) begin
        end
        if (blk1000019_r0_live) begin
        end
        if (blk1000020_r0_live) begin
        end
        if (blk1000021_r0_live) begin
        end
        if (blk1000022_r0_live) begin
        end
        if (blk1000023_r0_live) begin
        end
        if (blk1000024_r0_live) begin
        end
        if (blk1000025_r0_live) begin
        end
        if (blk1000026_r0_live) begin
        end
        if (blk1000027_r0_live) begin
        end
        if (blk1000028_r0_live) begin
        end
        if (blk1000029_r0_live) begin
        end
        if (blk1000030_r0_live) begin
        end
        if (blk1000031_r0_live) begin
        end
        if (blk1000032_r0_live) begin
        end
        if (blk1000033_r0_live) begin
        end
        if (blk1000034_r0_live) begin
        end
        if (blk1000035_r0_live) begin
        end
        if (blk1000036_r0_live) begin
        end
        if (blk1000037_r0_live) begin
        end
        if (blk1000038_r0_live) begin
        end
        if (blk1000039_r0_live) begin
        end
        if (blk1000040_r0_live) begin
        end
        if (blk1000041_r0_live) begin
        end
        if (blk1000042_r0_live) begin
        end
        if (blk1000044_r0_live) begin
        end
        if (blk1000045_r0_live) begin
        end
        if (blk1000046_r0_live) begin
        end
        if (blk1000047_r0_live) begin
        end
        if (blk1000049_r0_live) begin
        end
        if (blk1000050_r0_live) begin
        end
        if (blk1000052_r0_live) begin
        end
        if (blk1000054_r0_live) begin
        end
        if (blk1000056_r0_live) begin
        end
        if (blk1000058_r0_live) begin
        end
        if (blk1000060_r0_live) begin
        end
        if (blk1000062_r0_live) begin
        end
        if (blk1000063_r0_live) begin
        end
        if (blk1000065_r0_live) begin
        end
        if (blk1000067_r0_live) begin
        end
        if (blk1000069_r0_live) begin
        end
        if (blk1000071_r0_live) begin
        end
        if (blk1000073_r0_live) begin
        end
        if (blk1000075_r0_live) begin
        end
        if (blk1000076_r0_live) begin
        end
        if (blk1000077_r0_live) begin
        end
        if (blk1000079_r0_live) begin
        end
        if (blk1000082_r0_live) begin
        end
        if (blk1000083_r0_live) begin
        end
        if (blk1000084_r0_live) begin
        end
        if (blk1000085_r0_live) begin
        end
        if (blk1000086_r0_live) begin
        end
        if (blk1000087_r0_live) begin
        end
        if (blk1000088_r0_live) begin
        end
        if (blk1000089_r0_live) begin
        end
        if (blk1000090_r0_live) begin
        end
        if (blk1000091_r0_live) begin
        end
        if (blk1000092_r0_live) begin
        end
        if (blk1000093_r0_live) begin
        end
        if (blk1000094_r0_live) begin
        end
        if (blk1000095_r0_live) begin
        end
        if (blk1000096_r0_live) begin
        end
        if (blk1000097_r0_live) begin
        end
        if (blk1000098_r0_live) begin
        end
        if (blk1000099_r0_live) begin
        end
        if (blk1000100_r0_live) begin
        end
        if (blk1000101_r0_live) begin
        end
        if (blk1000102_r0_live) begin
        end
        if (blk1000103_r0_live) begin
        end
        if (blk1000104_r0_live) begin
        end
        if (blk1000105_r0_live) begin
        end
        if (blk1000106_r0_live) begin
        end
        if (blk1000107_r0_live) begin
        end
        if (blk1000108_r0_live) begin
        end
        if (blk1000109_r0_live) begin
        end
        if (blk1000110_r0_live) begin
        end
        if (blk1000111_r0_live) begin
        end
        if (blk1000112_r0_live) begin
        end
        if (blk1000113_r0_live) begin
        end
        if (blk1000114_r0_live) begin
        end
        if (blk1000115_r0_live) begin
        end
        if (blk1000116_r0_live) begin
        end
        if (blk1000117_r0_live) begin
        end
        if (blk1000118_r0_live) begin
        end
        if (blk1000119_r0_live) begin
        end
        if (blk1000120_r0_live) begin
        end
        if (blk1000121_r0_live) begin
        end
        if (blk1000122_r0_live) begin
        end
        if (blk1000123_r0_live) begin
        end
        if (blk1000124_r0_live) begin
        end
        if (blk1000125_r0_live) begin
        end
        if (blk1000126_r0_live) begin
        end
        if (blk1000127_r0_live) begin
        end
        if (blk1000128_r0_live) begin
        end
        if (blk1000129_r0_live) begin
        end
        if (blk1000130_r0_live) begin
        end
        if (blk1000131_r0_live) begin
        end
        if (blk1000132_r0_live) begin
        end
        if (blk1000133_r0_live) begin
        end
        if (blk1000134_r0_live) begin
        end
        if (blk1000135_r0_live) begin
        end
        if (blk1000136_r0_live) begin
        end
        if (blk1000045_r0_c23_commit) arch_r4096 <= blk1000045_write_1_23_4223_data;
        if (arch_r4097_c0_we) arch_r4097 <= direct_out_b1000045_c22_s1_use_e22_exclude_c22_s1;
        if (arch_r4098_c0_we) arch_r4098 <= direct_out_b1000045_c22_s0_use_e22_exclude_c22_s0;
        if (arch_r4099_c0_we) arch_r4099 <= direct_out_b1000045_c21_s1_use_e21_exclude_c21_s1;
        if (arch_r4100_c0_we) arch_r4100 <= direct_out_b1000045_c21_s0_use_e21_exclude_c21_s0;
        if (arch_r4101_c0_we) arch_r4101 <= direct_out_b1000045_c20_s1_use_e20_exclude_c20_s1;
        if (arch_r4102_c0_we) arch_r4102 <= direct_out_b1000045_c20_s0_use_e20_exclude_c20_s0;
        if (arch_r4103_c0_we) arch_r4103 <= direct_out_b1000045_c19_s1_use_e19_exclude_c19_s1;
        if (arch_r4104_c0_we) arch_r4104 <= direct_out_b1000045_c19_s0_use_e19_exclude_c19_s0;
        if (arch_r4105_c0_we) arch_r4105 <= direct_out_b1000045_c18_s2_use_e18_exclude_c18_s2;
        if (arch_r4106_c0_we) arch_r4106 <= direct_out_b1000045_c18_s0_use_e18_exclude_c18_s0;
        if (arch_r4107_c0_we) arch_r4107 <= direct_out_b1000045_c17_s2_use_e17_exclude_c17_s2;
        if (arch_r4108_c0_we) arch_r4108 <= direct_out_b1000045_c17_s0_use_e17_exclude_c17_s0;
        if (arch_r4109_c0_we) arch_r4109 <= direct_out_b1000045_c16_s2_use_e16_exclude_c16_s2;
        if (arch_r4110_c0_we) arch_r4110 <= direct_out_b1000045_c16_s0_use_e16_exclude_c16_s0;
        if (arch_r4111_c0_we) arch_r4111 <= direct_out_b1000045_c15_s2_use_e15_exclude_c15_s2;
        if (arch_r4112_c0_we) arch_r4112 <= direct_out_b1000045_c15_s0_use_e15_exclude_c15_s0;
        if (arch_r4113_c0_we) arch_r4113 <= direct_out_b1000045_c14_s2_use_e14_exclude_c14_s2;
        if (arch_r4114_c0_we) arch_r4114 <= direct_out_b1000045_c14_s0_use_e14_exclude_c14_s0;
        if (arch_r4115_c0_we) arch_r4115 <= direct_out_b1000045_c13_s2_use_e13_exclude_c13_s2;
        if (arch_r4116_c0_we) arch_r4116 <= direct_out_b1000045_c13_s0_use_e13_exclude_c13_s0;
        if (arch_r4117_c0_we) arch_r4117 <= direct_out_b1000045_c12_s2_use_e12_exclude_c12_s2;
        if (arch_r4118_c0_we) arch_r4118 <= direct_out_b1000045_c12_s0_use_e12_exclude_c12_s0;
        if (arch_r4119_c0_we) arch_r4119 <= direct_out_b1000045_c11_s2_use_e11_exclude_c11_s2;
        if (arch_r4120_c0_we) arch_r4120 <= direct_out_b1000045_c11_s0_use_e11_exclude_c11_s0;
        if (arch_r4121_c0_we) arch_r4121 <= direct_out_b1000045_c10_s2_use_e10_exclude_c10_s2;
        if (arch_r4122_c0_we) arch_r4122 <= direct_out_b1000045_c10_s0_use_e10_exclude_c10_s0;
        if (blk1000045_r0_c9_commit) arch_r4123 <= blk1000045_write_1_9_4196_data;
        if (blk1000045_r0_c8_commit) arch_r4124 <= blk1000045_write_1_8_4195_data;
        if (blk1000045_r0_c7_commit) arch_r4125 <= blk1000045_write_1_7_4194_data;
        if (blk1000045_r0_c6_commit) arch_r4126 <= blk1000045_write_1_6_4193_data;
        if (arch_r4127_c0_we) arch_r4127 <= direct_out_b1000045_c5_s2_use_e5_exclude_c5_s2;
        if (arch_r4128_c0_we) arch_r4128 <= direct_out_b1000045_c5_s0_use_e5_exclude_c5_s0;
        if (arch_r4129_c0_we) arch_r4129 <= direct_out_b1000045_c4_s2_use_e4_exclude_c4_s2;
        if (arch_r4130_c0_we) arch_r4130 <= direct_out_b1000045_c4_s0_use_e4_exclude_c4_s0;
        if (arch_r4131_c0_we) arch_r4131 <= direct_out_b1000045_c3_s2_use_e3_exclude_c3_s2;
        if (arch_r4132_c0_we) arch_r4132 <= direct_out_b1000045_c3_s0_use_e3_exclude_c3_s0;
        if (blk1000045_r0_c2_commit) arch_r4133 <= blk1000045_write_1_2_4186_data;
        if (blk1000045_r0_c0_commit) arch_r4134 <= blk1000045_write_1_0_4184_data;
        if (blk1000045_r0_c1_commit) arch_r4135 <= blk1000045_write_1_1_4185_data;
        if (arch_r4136_c0_we) arch_r4136 <= direct_out_b1000045_c0_s1_use_e0_exclude_c0_s1;
        if (arch_r4137_c0_we) arch_r4137 <= arch_wd_r4137_c0;
        if (arch_r4138_c0_we) arch_r4138 <= arch_wd_r4138_c0;
        if (blk1000001_r0_live) begin
        end
        if (blk1000016_r0_live) begin
        end
        if (blk1000017_r0_live) begin
        end
        if (blk1000018_r0_live) begin
        end
        if (blk1000019_r0_live) begin
        end
        if (blk1000020_r0_live) begin
        end
        if (blk1000021_r0_live) begin
        end
        if (blk1000022_r0_live) begin
        end
        if (blk1000023_r0_live) begin
        end
        if (blk1000024_r0_live) begin
        end
        if (blk1000025_r0_live) begin
        end
        if (blk1000026_r0_live) begin
        end
        if (blk1000027_r0_live) begin
        end
        if (blk1000028_r0_live) begin
        end
        if (blk1000029_r0_live) begin
        end
        if (blk1000030_r0_live) begin
        end
        if (blk1000031_r0_take_0) begin
        end
        if (blk1000031_r0_take_1) begin
        end
        if (blk1000032_r0_take_0) begin
        end
        if (blk1000032_r0_take_1) begin
        end
        if (blk1000033_r0_take_0) begin
        end
        if (blk1000033_r0_take_1) begin
        end
        if (blk1000034_r0_take_0) begin
        end
        if (blk1000034_r0_take_1) begin
        end
        if (blk1000035_r0_take_0) begin
        end
        if (blk1000035_r0_take_1) begin
        end
        if (blk1000036_r0_take_0) begin
        end
        if (blk1000036_r0_take_1) begin
        end
        if (blk1000037_r0_take_0) begin
        end
        if (blk1000037_r0_take_1) begin
        end
        if (blk1000038_r0_take_0) begin
        end
        if (blk1000038_r0_take_1) begin
        end
        if (blk1000039_r0_take_0) begin
        end
        if (blk1000039_r0_take_1) begin
        end
        if (blk1000040_r0_take_0) begin
        end
        if (blk1000040_r0_take_1) begin
        end
        if (blk1000041_r0_take_0) begin
        end
        if (blk1000041_r0_take_1) begin
        end
        if (blk1000042_r0_take_0) begin
        end
        if (blk1000042_r0_take_1) begin
        end
        if (blk1000044_r0_live) begin
        end
        if (blk1000045_r0_c24_active) begin
        end
        if (blk1000046_r0_c0_commit) begin
        end
        if (blk1000047_r0_take_0) begin
        end
        if (blk1000047_r0_take_1) begin
        end
        if (blk1000049_r0_take_0) begin
        end
        if (blk1000049_r0_take_1) begin
        end
        if (blk1000050_r0_take_0) begin
        end
        if (blk1000050_r0_take_1) begin
        end
        if (blk1000052_r0_take_0) begin
        end
        if (blk1000052_r0_take_1) begin
        end
        if (blk1000054_r0_take_0) begin
        end
        if (blk1000054_r0_take_1) begin
        end
        if (blk1000056_r0_take_0) begin
        end
        if (blk1000056_r0_take_1) begin
        end
        if (blk1000058_r0_take_0) begin
        end
        if (blk1000058_r0_take_1) begin
        end
        if (blk1000060_r0_take_0) begin
        end
        if (blk1000060_r0_take_1) begin
        end
        if (blk1000062_r0_take_0) begin
        end
        if (blk1000062_r0_take_1) begin
        end
        if (blk1000063_r0_take_0) begin
        end
        if (blk1000063_r0_take_1) begin
        end
        if (blk1000065_r0_take_0) begin
        end
        if (blk1000065_r0_take_1) begin
        end
        if (blk1000067_r0_take_0) begin
        end
        if (blk1000067_r0_take_1) begin
        end
        if (blk1000069_r0_take_0) begin
        end
        if (blk1000069_r0_take_1) begin
        end
        if (blk1000071_r0_take_0) begin
        end
        if (blk1000071_r0_take_1) begin
        end
        if (blk1000073_r0_take_0) begin
        end
        if (blk1000073_r0_take_1) begin
        end
        if (blk1000075_r0_take_0) begin
        end
        if (blk1000075_r0_take_1) begin
        end
        if (blk1000076_r0_take_0) begin
        end
        if (blk1000076_r0_take_1) begin
        end
        if (blk1000077_r0_take_0) begin
        end
        if (blk1000077_r0_take_1) begin
        end
        if (blk1000079_r0_take_0) begin
        end
        if (blk1000079_r0_take_1) begin
        end
        if (blk1000082_r0_live) begin
        end
        if (blk1000083_r0_take_0) begin
        end
        if (blk1000083_r0_take_1) begin
        end
        if (blk1000084_r0_live) begin
        end
        if (blk1000085_r0_take_0) begin
        end
        if (blk1000085_r0_take_1) begin
        end
        if (blk1000086_r0_c0_commit) begin
        end
        if (blk1000087_r0_c1_active) begin
        end
        if (blk1000088_r0_take_0) begin
        end
        if (blk1000089_r0_take_0) begin
        end
        if (blk1000089_r0_take_1) begin
        end
        if (blk1000090_r0_take_0) begin
        end
        if (blk1000090_r0_take_1) begin
        end
        if (blk1000091_r0_take_0) begin
        end
        if (blk1000091_r0_take_1) begin
        end
        if (blk1000092_r0_live) begin
        end
        if (blk1000093_r0_take_0) begin
        end
        if (blk1000093_r0_take_1) begin
        end
        if (blk1000094_r0_live) begin
        end
        if (blk1000095_r0_live) begin
        end
        if (blk1000096_r0_take_0) begin
        end
        if (blk1000096_r0_take_1) begin
        end
        if (blk1000097_r0_take_0) begin
        end
        if (blk1000097_r0_take_1) begin
        end
        if (blk1000098_r0_live) begin
        end
        if (blk1000099_r0_live) begin
        end
        if (blk1000100_r0_take_0) begin
        end
        if (blk1000100_r0_take_1) begin
        end
        if (blk1000101_r0_take_0) begin
        end
        if (blk1000101_r0_take_1) begin
        end
        if (blk1000102_r0_take_0) begin
        end
        if (blk1000102_r0_take_1) begin
        end
        if (blk1000103_r0_live) begin
        end
        if (blk1000104_r0_live) begin
        end
        if (blk1000105_r0_take_0) begin
        end
        if (blk1000105_r0_take_1) begin
        end
        if (blk1000106_r0_take_0) begin
        end
        if (blk1000106_r0_take_1) begin
        end
        if (blk1000107_r0_live) begin
        end
        if (blk1000108_r0_live) begin
        end
        if (blk1000109_r0_take_0) begin
        end
        if (blk1000109_r0_take_1) begin
        end
        if (blk1000110_r0_take_0) begin
        end
        if (blk1000110_r0_take_1) begin
        end
        if (blk1000111_r0_live) begin
        end
        if (blk1000112_r0_live) begin
        end
        if (blk1000113_r0_take_0) begin
        end
        if (blk1000113_r0_take_1) begin
        end
        if (blk1000114_r0_take_0) begin
        end
        if (blk1000114_r0_take_1) begin
        end
        if (blk1000115_r0_live) begin
        end
        if (blk1000116_r0_live) begin
        end
        if (blk1000117_r0_take_0) begin
        end
        if (blk1000117_r0_take_1) begin
        end
        if (blk1000118_r0_take_0) begin
        end
        if (blk1000118_r0_take_1) begin
        end
        if (blk1000119_r0_live) begin
        end
        if (blk1000120_r0_live) begin
        end
        if (blk1000121_r0_take_0) begin
        end
        if (blk1000121_r0_take_1) begin
        end
        if (blk1000122_r0_take_0) begin
        end
        if (blk1000122_r0_take_1) begin
        end
        if (blk1000123_r0_live) begin
        end
        if (blk1000124_r0_live) begin
        end
        if (blk1000125_r0_take_0) begin
        end
        if (blk1000125_r0_take_1) begin
        end
        if (blk1000126_r0_take_0) begin
        end
        if (blk1000126_r0_take_1) begin
        end
        if (blk1000127_r0_live) begin
        end
        if (blk1000128_r0_live) begin
        end
        if (blk1000129_r0_take_0) begin
        end
        if (blk1000129_r0_take_1) begin
        end
        if (blk1000130_r0_take_0) begin
        end
        if (blk1000130_r0_take_1) begin
        end
        if (blk1000131_r0_live) begin
        end
        if (blk1000132_r0_live) begin
        end
        if (blk1000133_r0_take_0) begin
        end
        if (blk1000133_r0_take_1) begin
        end
        if (blk1000134_r0_take_0) begin
        end
        if (blk1000134_r0_take_1) begin
        end
        if (blk1000135_r0_take_0) begin
        end
        if (blk1000135_r0_take_1) begin
        end
        if (blk1000136_r0_live) begin
        end
    end
    if (blk1000031_r0_c0_commit) arch_r4139 <= blk1000031_write_1_0_4139_data;
    if (blk1000046_r0_c0_commit) arch_r4224 <= blk1000046_write_1_0_4224_data;
    if (blk1000047_r0_c0_commit) arch_r4225 <= blk1000047_write_1_0_4225_data;
    if (arch_r4226_c0_we) arch_r4226 <= direct_out_b1000047_c0_s2_use_e0_exclude_c0_s2;
    if (arch_r4227_c0_we) arch_r4227 <= direct_out_b1000049_c0_s5_use_e0_exclude_c0_s5;
    if (arch_r4228_c0_we) arch_r4228 <= direct_out_b1000049_c0_s6_use_e0_exclude_c0_s6;
    if (arch_r4229_c0_we) arch_r4229 <= direct_out_b1000062_c0_s5_use_e0_exclude_c0_s5;
    if (arch_r4230_c0_we) arch_r4230 <= direct_out_b1000062_c0_s6_use_e0_exclude_c0_s6;
    if (arch_r4231_c0_we) arch_r4231 <= direct_out_b1000075_c0_s4_use_e0_exclude_c0_s4;
    if (arch_r4233_c0_we) arch_r4233 <= direct_out_b1000082_c0_s3_use_e0_exclude_c0_s3;
    if (arch_r4234_c0_we) arch_r4234 <= direct_out_b1000084_c0_s6_use_e0_exclude_c0_s6;
    if (arch_r4235_c0_we) arch_r4235 <= direct_out_b1000084_c0_s121_use_e0_exclude_c0_s121;
    if (arch_r4236_c0_we) arch_r4236 <= direct_out_b1000084_c0_s123_use_e0_exclude_c0_s123;
    if (arch_r4237_c0_we) arch_r4237 <= direct_out_b1000084_c0_s125_use_e0_exclude_c0_s125;
    if (arch_r4238_c0_we) arch_r4238 <= direct_out_b1000084_c0_s127_use_e0_exclude_c0_s127;
    if (arch_r4239_c0_we) arch_r4239 <= direct_out_b1000084_c0_s129_use_e0_exclude_c0_s129;
    if (arch_r4240_c0_we) arch_r4240 <= direct_out_b1000084_c0_s131_use_e0_exclude_c0_s131;
    if (arch_r4241_c0_we) arch_r4241 <= direct_out_b1000084_c0_s133_use_e0_exclude_c0_s133;
    if (arch_r4242_c0_we) arch_r4242 <= direct_out_b1000084_c0_s135_use_e0_exclude_c0_s135;
    if (arch_r4243_c0_we) arch_r4243 <= direct_out_b1000084_c0_s137_use_e0_exclude_c0_s137;
    if (arch_r4244_c0_we) arch_r4244 <= direct_out_b1000084_c0_s139_use_e0_exclude_c0_s139;
    if (arch_r4245_c0_we) arch_r4245 <= direct_out_b1000084_c0_s141_use_e0_exclude_c0_s141;
    if (arch_r4246_c0_we) arch_r4246 <= direct_out_b1000084_c0_s143_use_e0_exclude_c0_s143;
    if (arch_r4247_c0_we) arch_r4247 <= direct_out_b1000084_c0_s145_use_e0_exclude_c0_s145;
    if (arch_r4248_c0_we) arch_r4248 <= direct_out_b1000084_c0_s147_use_e0_exclude_c0_s147;
    if (arch_r4249_c0_we) arch_r4249 <= direct_out_b1000084_c0_s149_use_e0_exclude_c0_s149;
    if (arch_r4250_c0_we) arch_r4250 <= direct_out_b1000084_c0_s151_use_e0_exclude_c0_s151;
    if (arch_r4251_c0_we) arch_r4251 <= direct_out_b1000084_c0_s153_use_e0_exclude_c0_s153;
    if (arch_r4252_c0_we) arch_r4252 <= direct_out_b1000084_c0_s155_use_e0_exclude_c0_s155;
    if (arch_r4253_c0_we) arch_r4253 <= direct_out_b1000084_c0_s157_use_e0_exclude_c0_s157;
    if (arch_r4254_c0_we) arch_r4254 <= direct_out_b1000084_c0_s159_use_e0_exclude_c0_s159;
    if (arch_r4255_c0_we) arch_r4255 <= direct_out_b1000084_c0_s161_use_e0_exclude_c0_s161;
    if (arch_r4256_c0_we) arch_r4256 <= direct_out_b1000084_c0_s163_use_e0_exclude_c0_s163;
    if (arch_r4257_c0_we) arch_r4257 <= direct_out_b1000084_c0_s165_use_e0_exclude_c0_s165;
    if (arch_r4258_c0_we) arch_r4258 <= direct_out_b1000084_c0_s65_use_e0_exclude_c0_s65;
    if (arch_r4259_c0_we) arch_r4259 <= direct_out_b1000084_c0_s166_use_e0_exclude_c0_s166;
    if (arch_r4260_c0_we) arch_r4260 <= direct_out_b1000084_c0_s70_use_e0_exclude_c0_s70;
    if (arch_r4261_c0_we) arch_r4261 <= direct_out_b1000084_c0_s71_use_e0_exclude_c0_s71;
    if (arch_r4262_c0_we) arch_r4262 <= direct_out_b1000084_c0_s51_use_e0_exclude_c0_s51;
    if (arch_r4263_c0_we) arch_r4263 <= direct_out_b1000084_c0_s52_use_e0_exclude_c0_s52;
    if (arch_r4264_c0_we) arch_r4264 <= direct_out_b1000084_c0_s28_use_e0_exclude_c0_s28;
    if (arch_r4265_c0_we) arch_r4265 <= direct_out_b1000084_c0_s29_use_e0_exclude_c0_s29;
    if (arch_r4266_c0_we) arch_r4266 <= direct_out_b1000084_c0_s46_use_e0_exclude_c0_s46;
    if (arch_r4267_c0_we) arch_r4267 <= direct_out_b1000084_c0_s69_use_e0_exclude_c0_s69;
    if (arch_r4268_c0_we) arch_r4268 <= direct_out_b1000084_c0_s53_use_e0_exclude_c0_s53;
    if (arch_r4269_c0_we) arch_r4269 <= direct_out_b1000084_c0_s54_use_e0_exclude_c0_s54;
    if (arch_r4270_c0_we) arch_r4270 <= direct_out_b1000084_c0_s55_use_e0_exclude_c0_s55;
    if (arch_r4271_c0_we) arch_r4271 <= direct_out_b1000084_c0_s56_use_e0_exclude_c0_s56;
    if (arch_r4272_c0_we) arch_r4272 <= direct_out_b1000084_c0_s57_use_e0_exclude_c0_s57;
    if (arch_r4273_c0_we) arch_r4273 <= direct_out_b1000084_c0_s72_use_e0_exclude_c0_s72;
    if (arch_r4274_c0_we) arch_r4274 <= direct_out_b1000084_c0_s73_use_e0_exclude_c0_s73;
    if (arch_r4275_c0_we) arch_r4275 <= direct_out_b1000084_c0_s74_use_e0_exclude_c0_s74;
    if (arch_r4276_c0_we) arch_r4276 <= direct_out_b1000084_c0_s47_use_e0_exclude_c0_s47;
    if (arch_r4277_c0_we) arch_r4277 <= direct_out_b1000084_c0_s75_use_e0_exclude_c0_s75;
    if (arch_r4278_c0_we) arch_r4278 <= direct_out_b1000084_c0_s76_use_e0_exclude_c0_s76;
    if (arch_r4279_c0_we) arch_r4279 <= direct_out_b1000084_c0_s77_use_e0_exclude_c0_s77;
    if (arch_r4280_c0_we) arch_r4280 <= direct_out_b1000084_c0_s167_use_e0_exclude_c0_s167;
    if (arch_r4281_c0_we) arch_r4281 <= direct_out_b1000084_c0_s78_use_e0_exclude_c0_s78;
    if (arch_r4282_c0_we) arch_r4282 <= direct_out_b1000084_c0_s79_use_e0_exclude_c0_s79;
    if (arch_r4283_c0_we) arch_r4283 <= direct_out_b1000084_c0_s80_use_e0_exclude_c0_s80;
    if (arch_r4284_c0_we) arch_r4284 <= direct_out_b1000084_c0_s67_use_e0_exclude_c0_s67;
    if (arch_r4285_c0_we) arch_r4285 <= direct_out_b1000084_c0_s81_use_e0_exclude_c0_s81;
    if (arch_r4286_c0_we) arch_r4286 <= direct_out_b1000084_c0_s168_use_e0_exclude_c0_s168;
    if (arch_r4287_c0_we) arch_r4287 <= direct_out_b1000084_c0_s169_use_e0_exclude_c0_s169;
    if (arch_r4288_c0_we) arch_r4288 <= direct_out_b1000084_c0_s170_use_e0_exclude_c0_s170;
    if (arch_r4289_c0_we) arch_r4289 <= direct_out_b1000084_c0_s171_use_e0_exclude_c0_s171;
    if (arch_r4290_c0_we) arch_r4290 <= direct_out_b1000084_c0_s82_use_e0_exclude_c0_s82;
    if (arch_r4291_c0_we) arch_r4291 <= direct_out_b1000084_c0_s83_use_e0_exclude_c0_s83;
    if (arch_r4292_c0_we) arch_r4292 <= direct_out_b1000084_c0_s84_use_e0_exclude_c0_s84;
    if (arch_r4293_c0_we) arch_r4293 <= direct_out_b1000084_c0_s85_use_e0_exclude_c0_s85;
    if (arch_r4294_c0_we) arch_r4294 <= direct_out_b1000084_c0_s172_use_e0_exclude_c0_s172;
    if (arch_r4295_c0_we) arch_r4295 <= direct_out_b1000084_c0_s86_use_e0_exclude_c0_s86;
    if (arch_r4296_c0_we) arch_r4296 <= direct_out_b1000084_c0_s174_use_e0_exclude_c0_s174;
    if (arch_r4297_c0_we) arch_r4297 <= direct_out_b1000084_c0_s176_use_e0_exclude_c0_s176;
    if (arch_r4298_c0_we) arch_r4298 <= direct_out_b1000084_c0_s177_use_e0_exclude_c0_s177;
    if (arch_r4299_c0_we) arch_r4299 <= direct_out_b1000084_c0_s87_use_e0_exclude_c0_s87;
    if (arch_r4300_c0_we) arch_r4300 <= direct_out_b1000084_c0_s88_use_e0_exclude_c0_s88;
    if (arch_r4301_c0_we) arch_r4301 <= direct_out_b1000084_c0_s89_use_e0_exclude_c0_s89;
    if (arch_r4302_c0_we) arch_r4302 <= direct_out_b1000084_c0_s90_use_e0_exclude_c0_s90;
    if (arch_r4303_c0_we) arch_r4303 <= direct_out_b1000084_c0_s179_use_e0_exclude_c0_s179;
    if (arch_r4304_c0_we) arch_r4304 <= direct_out_b1000084_c0_s181_use_e0_exclude_c0_s181;
    if (arch_r4305_c0_we) arch_r4305 <= direct_out_b1000084_c0_s182_use_e0_exclude_c0_s182;
    if (arch_r4306_c0_we) arch_r4306 <= direct_out_b1000084_c0_s91_use_e0_exclude_c0_s91;
    if (arch_r4307_c0_we) arch_r4307 <= direct_out_b1000084_c0_s92_use_e0_exclude_c0_s92;
    if (arch_r4308_c0_we) arch_r4308 <= direct_out_b1000084_c0_s93_use_e0_exclude_c0_s93;
    if (arch_r4309_c0_we) arch_r4309 <= direct_out_b1000084_c0_s94_use_e0_exclude_c0_s94;
    if (arch_r4310_c0_we) arch_r4310 <= direct_out_b1000084_c0_s184_use_e0_exclude_c0_s184;
    if (arch_r4311_c0_we) arch_r4311 <= direct_out_b1000084_c0_s186_use_e0_exclude_c0_s186;
    if (arch_r4312_c0_we) arch_r4312 <= direct_out_b1000084_c0_s187_use_e0_exclude_c0_s187;
    if (arch_r4313_c0_we) arch_r4313 <= direct_out_b1000084_c0_s95_use_e0_exclude_c0_s95;
    if (arch_r4314_c0_we) arch_r4314 <= direct_out_b1000084_c0_s96_use_e0_exclude_c0_s96;
    if (arch_r4315_c0_we) arch_r4315 <= direct_out_b1000084_c0_s97_use_e0_exclude_c0_s97;
    if (arch_r4316_c0_we) arch_r4316 <= direct_out_b1000084_c0_s98_use_e0_exclude_c0_s98;
    if (arch_r4317_c0_we) arch_r4317 <= direct_out_b1000084_c0_s189_use_e0_exclude_c0_s189;
    if (arch_r4318_c0_we) arch_r4318 <= direct_out_b1000084_c0_s191_use_e0_exclude_c0_s191;
    if (arch_r4319_c0_we) arch_r4319 <= direct_out_b1000084_c0_s192_use_e0_exclude_c0_s192;
    if (arch_r4320_c0_we) arch_r4320 <= direct_out_b1000084_c0_s99_use_e0_exclude_c0_s99;
    if (arch_r4321_c0_we) arch_r4321 <= direct_out_b1000084_c0_s100_use_e0_exclude_c0_s100;
    if (arch_r4322_c0_we) arch_r4322 <= direct_out_b1000084_c0_s101_use_e0_exclude_c0_s101;
    if (arch_r4327_c0_we) arch_r4327 <= direct_out_b1000084_c0_s193_use_e0_exclude_c0_s193;
    if (arch_r4328_c0_we) arch_r4328 <= direct_out_b1000084_c0_s102_use_e0_exclude_c0_s102;
    if (arch_r4329_c0_we) arch_r4329 <= direct_out_b1000084_c0_s103_use_e0_exclude_c0_s103;
    if (arch_r4330_c0_we) arch_r4330 <= direct_out_b1000084_c0_s104_use_e0_exclude_c0_s104;
    if (arch_r4331_c0_we) arch_r4331 <= direct_out_b1000084_c0_s105_use_e0_exclude_c0_s105;
    if (arch_r4332_c0_we) arch_r4332 <= direct_out_b1000084_c0_s194_use_e0_exclude_c0_s194;
    if (arch_r4333_c0_we) arch_r4333 <= direct_out_b1000084_c0_s106_use_e0_exclude_c0_s106;
    if (arch_r4334_c0_we) arch_r4334 <= direct_out_b1000084_c0_s107_use_e0_exclude_c0_s107;
    if (arch_r4335_c0_we) arch_r4335 <= direct_out_b1000084_c0_s108_use_e0_exclude_c0_s108;
    if (arch_r4336_c0_we) arch_r4336 <= direct_out_b1000084_c0_s109_use_e0_exclude_c0_s109;
    if (arch_r4337_c0_we) arch_r4337 <= direct_out_b1000084_c0_s195_use_e0_exclude_c0_s195;
    if (arch_r4338_c0_we) arch_r4338 <= direct_out_b1000084_c0_s196_use_e0_exclude_c0_s196;
    if (arch_r4339_c0_we) arch_r4339 <= direct_out_b1000084_c0_s197_use_e0_exclude_c0_s197;
    if (arch_r4340_c0_we) arch_r4340 <= direct_out_b1000084_c0_s198_use_e0_exclude_c0_s198;
    if (arch_r4341_c0_we) arch_r4341 <= direct_out_b1000084_c0_s199_use_e0_exclude_c0_s199;
    if (arch_r4342_c0_we) arch_r4342 <= direct_out_b1000084_c0_s110_use_e0_exclude_c0_s110;
    if (arch_r4343_c0_we) arch_r4343 <= direct_out_b1000084_c0_s111_use_e0_exclude_c0_s111;
    if (arch_r4344_c0_we) arch_r4344 <= direct_out_b1000084_c0_s112_use_e0_exclude_c0_s112;
    if (arch_r4345_c0_we) arch_r4345 <= direct_out_b1000084_c0_s113_use_e0_exclude_c0_s113;
    if (arch_r4346_c0_we) arch_r4346 <= direct_out_b1000084_c0_s114_use_e0_exclude_c0_s114;
    if (arch_r4347_c0_we) arch_r4347 <= direct_out_b1000084_c0_s115_use_e0_exclude_c0_s115;
    if (arch_r4348_c0_we) arch_r4348 <= direct_out_b1000084_c0_s116_use_e0_exclude_c0_s116;
    if (arch_r4349_c0_we) arch_r4349 <= direct_out_b1000084_c0_s117_use_e0_exclude_c0_s117;
    if (arch_r4350_c0_we) arch_r4350 <= direct_out_b1000084_c0_s118_use_e0_exclude_c0_s118;
    if (arch_r4351_c0_we) arch_r4351 <= direct_out_b1000084_c0_s119_use_e0_exclude_c0_s119;
    if (arch_r4355_c0_we) arch_r4355 <= direct_out_b1000085_c0_s1_use_e0_exclude_c0_s1;
    if (arch_r4356_c0_we) arch_r4356 <= direct_out_b1000085_c0_s3_use_e0_exclude_c0_s3;
    if (arch_r4357_c0_we) arch_r4357 <= arch_r4480;
    if (arch_r4358_c0_we) arch_r4358 <= arch_r4479;
    if (arch_r4359_c0_we) arch_r4359 <= arch_r4478;
    if (arch_r4360_c0_we) arch_r4360 <= direct_out_b1000085_c0_s0_use_e0_exclude_c0_s0;
    if (arch_r4361_c0_we) arch_r4361 <= direct_out_b1000086_c0_s1_use_e0_exclude_c0_s1;
    if (arch_r4362_c0_we) arch_r4362 <= direct_out_b1000086_c0_s2_use_e0_exclude_c0_s2;
    if (arch_r4363_c0_we) arch_r4363 <= direct_out_b1000086_c0_s5_use_e0_exclude_c0_s5;
    if (arch_r4364_c0_we) arch_r4364 <= direct_out_b1000089_c0_s9_use_e0_exclude_c0_s9;
    if (arch_r4365_c0_we) arch_r4365 <= direct_out_b1000089_c0_s8_use_e0_exclude_c0_s8;
    if (arch_r4366_c0_we) arch_r4366 <= direct_out_b1000089_c0_s7_use_e0_exclude_c0_s7;
    if (arch_r4367_c0_we) arch_r4367 <= direct_out_b1000089_c0_s0_use_e0_exclude_c0_s0;
    if (arch_r4368_c0_we) arch_r4368 <= direct_out_b1000087_c0_s232_use_e0_exclude_c0_s232;
    if (arch_r4369_c0_we) arch_r4369 <= direct_out_b1000087_c0_s131_use_e0_exclude_c0_s131;
    if (arch_r4370_c0_we) arch_r4370 <= direct_out_b1000087_c0_s156_use_e0_exclude_c0_s156;
    if (arch_r4371_c0_we) arch_r4371 <= direct_out_b1000087_c0_s27_use_e0_exclude_c0_s27;
    if (arch_r4372_c0_we) arch_r4372 <= direct_out_b1000087_c0_s165_use_e0_exclude_c0_s165;
    if (arch_r4373_c0_we) arch_r4373 <= direct_out_b1000087_c0_s157_use_e0_exclude_c0_s157;
    if (arch_r4374_c0_we) arch_r4374 <= direct_out_b1000087_c0_s158_use_e0_exclude_c0_s158;
    if (arch_r4375_c0_we) arch_r4375 <= direct_out_b1000087_c0_s159_use_e0_exclude_c0_s159;
    if (arch_r4376_c0_we) arch_r4376 <= direct_out_b1000087_c0_s167_use_e0_exclude_c0_s167;
    if (arch_r4377_c0_we) arch_r4377 <= direct_out_b1000087_c0_s160_use_e0_exclude_c0_s160;
    if (arch_r4378_c0_we) arch_r4378 <= direct_out_b1000087_c0_s161_use_e0_exclude_c0_s161;
    if (arch_r4379_c0_we) arch_r4379 <= direct_out_b1000087_c0_s168_use_e0_exclude_c0_s168;
    if (arch_r4380_c0_we) arch_r4380 <= direct_out_b1000087_c0_s169_use_e0_exclude_c0_s169;
    if (arch_r4381_c0_we) arch_r4381 <= direct_out_b1000087_c0_s170_use_e0_exclude_c0_s170;
    if (arch_r4382_c0_we) arch_r4382 <= direct_out_b1000087_c0_s83_use_e0_exclude_c0_s83;
    if (arch_r4383_c0_we) arch_r4383 <= direct_out_b1000087_c0_s171_use_e0_exclude_c0_s171;
    if (arch_r4384_c0_we) arch_r4384 <= direct_out_b1000087_c0_s174_use_e0_exclude_c0_s174;
    if (arch_r4385_c0_we) arch_r4385 <= direct_out_b1000087_c0_s175_use_e0_exclude_c0_s175;
    if (arch_r4386_c0_we) arch_r4386 <= direct_out_b1000087_c0_s58_use_e0_exclude_c0_s58;
    if (arch_r4387_c0_we) arch_r4387 <= direct_out_b1000087_c0_s59_use_e0_exclude_c0_s59;
    if (arch_r4388_c0_we) arch_r4388 <= direct_out_b1000087_c0_s176_use_e0_exclude_c0_s176;
    if (arch_r4389_c0_we) arch_r4389 <= direct_out_b1000087_c0_s177_use_e0_exclude_c0_s177;
    if (arch_r4390_c0_we) arch_r4390 <= direct_out_b1000087_c0_s178_use_e0_exclude_c0_s178;
    if (arch_r4391_c0_we) arch_r4391 <= direct_out_b1000087_c0_s179_use_e0_exclude_c0_s179;
    if (arch_r4392_c0_we) arch_r4392 <= direct_out_b1000087_c0_s60_use_e0_exclude_c0_s60;
    if (arch_r4393_c0_we) arch_r4393 <= direct_out_b1000087_c0_s61_use_e0_exclude_c0_s61;
    if (arch_r4394_c0_we) arch_r4394 <= direct_out_b1000087_c0_s180_use_e0_exclude_c0_s180;
    if (arch_r4395_c0_we) arch_r4395 <= direct_out_b1000087_c0_s181_use_e0_exclude_c0_s181;
    if (arch_r4396_c0_we) arch_r4396 <= direct_out_b1000087_c0_s182_use_e0_exclude_c0_s182;
    if (arch_r4397_c0_we) arch_r4397 <= direct_out_b1000087_c0_s183_use_e0_exclude_c0_s183;
    if (arch_r4398_c0_we) arch_r4398 <= direct_out_b1000087_c0_s62_use_e0_exclude_c0_s62;
    if (arch_r4399_c0_we) arch_r4399 <= direct_out_b1000087_c0_s63_use_e0_exclude_c0_s63;
    if (arch_r4400_c0_we) arch_r4400 <= direct_out_b1000087_c0_s184_use_e0_exclude_c0_s184;
    if (arch_r4401_c0_we) arch_r4401 <= direct_out_b1000087_c0_s185_use_e0_exclude_c0_s185;
    if (arch_r4402_c0_we) arch_r4402 <= direct_out_b1000087_c0_s186_use_e0_exclude_c0_s186;
    if (arch_r4403_c0_we) arch_r4403 <= direct_out_b1000087_c0_s187_use_e0_exclude_c0_s187;
    if (arch_r4404_c0_we) arch_r4404 <= direct_out_b1000087_c0_s64_use_e0_exclude_c0_s64;
    if (arch_r4405_c0_we) arch_r4405 <= direct_out_b1000087_c0_s65_use_e0_exclude_c0_s65;
    if (arch_r4406_c0_we) arch_r4406 <= direct_out_b1000087_c0_s188_use_e0_exclude_c0_s188;
    if (arch_r4407_c0_we) arch_r4407 <= direct_out_b1000087_c0_s189_use_e0_exclude_c0_s189;
    if (arch_r4408_c0_we) arch_r4408 <= direct_out_b1000087_c0_s190_use_e0_exclude_c0_s190;
    if (arch_r4409_c0_we) arch_r4409 <= direct_out_b1000087_c0_s191_use_e0_exclude_c0_s191;
    if (arch_r4410_c0_we) arch_r4410 <= direct_out_b1000087_c0_s66_use_e0_exclude_c0_s66;
    if (arch_r4411_c0_we) arch_r4411 <= direct_out_b1000087_c0_s67_use_e0_exclude_c0_s67;
    if (arch_r4412_c0_we) arch_r4412 <= direct_out_b1000087_c0_s192_use_e0_exclude_c0_s192;
    if (arch_r4413_c0_we) arch_r4413 <= direct_out_b1000087_c0_s193_use_e0_exclude_c0_s193;
    if (arch_r4414_c0_we) arch_r4414 <= direct_out_b1000087_c0_s194_use_e0_exclude_c0_s194;
    if (arch_r4415_c0_we) arch_r4415 <= direct_out_b1000087_c0_s195_use_e0_exclude_c0_s195;
    if (arch_r4416_c0_we) arch_r4416 <= direct_out_b1000087_c0_s68_use_e0_exclude_c0_s68;
    if (arch_r4417_c0_we) arch_r4417 <= direct_out_b1000087_c0_s69_use_e0_exclude_c0_s69;
    if (arch_r4418_c0_we) arch_r4418 <= direct_out_b1000087_c0_s196_use_e0_exclude_c0_s196;
    if (arch_r4419_c0_we) arch_r4419 <= direct_out_b1000087_c0_s197_use_e0_exclude_c0_s197;
    if (arch_r4420_c0_we) arch_r4420 <= direct_out_b1000087_c0_s198_use_e0_exclude_c0_s198;
    if (arch_r4421_c0_we) arch_r4421 <= direct_out_b1000087_c0_s199_use_e0_exclude_c0_s199;
    if (arch_r4422_c0_we) arch_r4422 <= direct_out_b1000087_c0_s200_use_e0_exclude_c0_s200;
    if (arch_r4423_c0_we) arch_r4423 <= direct_out_b1000087_c0_s201_use_e0_exclude_c0_s201;
    if (arch_r4424_c0_we) arch_r4424 <= direct_out_b1000087_c0_s202_use_e0_exclude_c0_s202;
    if (arch_r4425_c0_we) arch_r4425 <= direct_out_b1000087_c0_s203_use_e0_exclude_c0_s203;
    if (arch_r4426_c0_we) arch_r4426 <= direct_out_b1000087_c0_s204_use_e0_exclude_c0_s204;
    if (operator0_body_operator0_event1_s0) arch_r4427 <= rr_f2_i0_out_scalar_0;
    if (arch_r4431_c0_we) arch_r4431 <= direct_out_b1000087_c0_s207_use_e0_exclude_c0_s207;
    if (arch_r4432_c0_we) arch_r4432 <= direct_out_b1000087_c0_s208_use_e0_exclude_c0_s208;
    if (arch_r4433_c0_we) arch_r4433 <= direct_out_b1000087_c0_s209_use_e0_exclude_c0_s209;
    if (arch_r4434_c0_we) arch_r4434 <= direct_out_b1000087_c0_s210_use_e0_exclude_c0_s210;
    if (arch_r4435_c0_we) arch_r4435 <= direct_out_b1000087_c0_s211_use_e0_exclude_c0_s211;
    if (arch_r4436_c0_we) arch_r4436 <= direct_out_b1000087_c0_s212_use_e0_exclude_c0_s212;
    if (arch_r4437_c0_we) arch_r4437 <= direct_out_b1000087_c0_s213_use_e0_exclude_c0_s213;
    if (arch_r4438_c0_we) arch_r4438 <= direct_out_b1000087_c0_s214_use_e0_exclude_c0_s214;
    if (arch_r4439_c0_we) arch_r4439 <= direct_out_b1000087_c0_s215_use_e0_exclude_c0_s215;
    if (arch_r4440_c0_we) arch_r4440 <= direct_out_b1000087_c0_s233_use_e0_exclude_c0_s233;
    if (arch_r4441_c0_we) arch_r4441 <= direct_out_b1000087_c0_s216_use_e0_exclude_c0_s216;
    if (arch_r4442_c0_we) arch_r4442 <= direct_out_b1000087_c1_s4_use_e1_exclude_c1_s4;
    if (arch_r4443_c0_we) arch_r4443 <= direct_out_b1000087_c0_s217_use_e0_exclude_c0_s217;
    if (arch_r4444_c0_we) arch_r4444 <= direct_out_b1000087_c1_s5_use_e1_exclude_c1_s5;
    if (arch_r4445_c0_we) arch_r4445 <= direct_out_b1000087_c0_s218_use_e0_exclude_c0_s218;
    if (arch_r4446_c0_we) arch_r4446 <= direct_out_b1000087_c1_s6_use_e1_exclude_c1_s6;
    if (arch_r4447_c0_we) arch_r4447 <= direct_out_b1000087_c0_s219_use_e0_exclude_c0_s219;
    if (arch_r4448_c0_we) arch_r4448 <= direct_out_b1000087_c1_s7_use_e1_exclude_c1_s7;
    if (arch_r4449_c0_we) arch_r4449 <= direct_out_b1000087_c0_s220_use_e0_exclude_c0_s220;
    if (arch_r4450_c0_we) arch_r4450 <= direct_out_b1000087_c1_s8_use_e1_exclude_c1_s8;
    if (arch_r4451_c0_we) arch_r4451 <= direct_out_b1000087_c0_s221_use_e0_exclude_c0_s221;
    if (arch_r4452_c0_we) arch_r4452 <= direct_out_b1000087_c1_s9_use_e1_exclude_c1_s9;
    if (arch_r4453_c0_we) arch_r4453 <= direct_out_b1000087_c0_s222_use_e0_exclude_c0_s222;
    if (arch_r4454_c0_we) arch_r4454 <= direct_out_b1000087_c1_s10_use_e1_exclude_c1_s10;
    if (arch_r4455_c0_we) arch_r4455 <= direct_out_b1000087_c0_s223_use_e0_exclude_c0_s223;
    if (arch_r4456_c0_we) arch_r4456 <= direct_out_b1000087_c1_s11_use_e1_exclude_c1_s11;
    if (arch_r4457_c0_we) arch_r4457 <= direct_out_b1000087_c0_s224_use_e0_exclude_c0_s224;
    if (arch_r4458_c0_we) arch_r4458 <= direct_out_b1000087_c1_s12_use_e1_exclude_c1_s12;
    if (arch_r4459_c0_we) arch_r4459 <= direct_out_b1000087_c0_s225_use_e0_exclude_c0_s225;
    if (arch_r4460_c0_we) arch_r4460 <= direct_out_b1000087_c1_s13_use_e1_exclude_c1_s13;
    if (arch_r4461_c0_we) arch_r4461 <= direct_out_b1000087_c0_s226_use_e0_exclude_c0_s226;
    if (arch_r4462_c0_we) arch_r4462 <= direct_out_b1000087_c1_s14_use_e1_exclude_c1_s14;
    if (arch_r4463_c0_we) arch_r4463 <= direct_out_b1000087_c0_s227_use_e0_exclude_c0_s227;
    if (arch_r4464_c0_we) arch_r4464 <= direct_out_b1000087_c1_s15_use_e1_exclude_c1_s15;
    if (arch_r4481_c0_we) arch_r4481 <= direct_out_b1000090_c0_s0_use_e0_exclude_c0_s0;
    if (arch_r4483_c0_we) arch_r4483 <= direct_out_b1000092_c0_s1_use_e0_exclude_c0_s1;
    if (arch_r4484_c0_we) arch_r4484 <= arch_wd_r4484_c0;
    if (blk1000093_r0_c0_commit) arch_r4485 <= blk1000093_write_1_0_4485_data;
    if (arch_r4489_c0_we) arch_r4489 <= arch_wd_r4489_c0;
    if (blk1000097_r0_c0_commit) arch_r4490 <= blk1000097_write_1_0_4490_data;
    if (arch_r4494_c0_we) arch_r4494 <= direct_out_b1000101_c0_s0_use_e0_exclude_c0_s0;
    if (arch_r4495_c0_we) arch_r4495 <= direct_out_b1000101_c0_s3_use_e0_exclude_c0_s3;
    if (arch_r4498_c0_we) arch_r4498 <= direct_out_b1000105_c0_s0_use_e0_exclude_c0_s0;
    if (blk1000102_r0_c0_commit) arch_r4499 <= blk1000102_write_1_0_4499_data;
    if (arch_r4500_c0_we) arch_r4500 <= direct_out_b1000102_c0_s1_use_e0_exclude_c0_s1;
    if (arch_r4502_c0_we) arch_r4502 <= direct_out_b1000109_c0_s0_use_e0_exclude_c0_s0;
    if (blk1000106_r0_c0_commit) arch_r4503 <= blk1000106_write_1_0_4503_data;
    if (arch_r4504_c0_we) arch_r4504 <= direct_out_b1000106_c0_s2_use_e0_exclude_c0_s2;
    if (arch_r4506_c0_we) arch_r4506 <= direct_out_b1000113_c0_s0_use_e0_exclude_c0_s0;
    if (blk1000110_r0_c0_commit) arch_r4507 <= blk1000110_write_1_0_4507_data;
    if (arch_r4508_c0_we) arch_r4508 <= direct_out_b1000110_c0_s2_use_e0_exclude_c0_s2;
    if (arch_r4510_c0_we) arch_r4510 <= direct_out_b1000117_c0_s0_use_e0_exclude_c0_s0;
    if (blk1000114_r0_c0_commit) arch_r4511 <= blk1000114_write_1_0_4511_data;
    if (arch_r4512_c0_we) arch_r4512 <= direct_out_b1000114_c0_s2_use_e0_exclude_c0_s2;
    if (arch_r4514_c0_we) arch_r4514 <= direct_out_b1000121_c0_s0_use_e0_exclude_c0_s0;
    if (blk1000118_r0_c0_commit) arch_r4515 <= blk1000118_write_1_0_4515_data;
    if (arch_r4516_c0_we) arch_r4516 <= direct_out_b1000118_c0_s2_use_e0_exclude_c0_s2;
    if (arch_r4518_c0_we) arch_r4518 <= direct_out_b1000125_c0_s0_use_e0_exclude_c0_s0;
    if (blk1000122_r0_c0_commit) arch_r4519 <= blk1000122_write_1_0_4519_data;
    if (arch_r4520_c0_we) arch_r4520 <= direct_out_b1000122_c0_s2_use_e0_exclude_c0_s2;
    if (arch_r4522_c0_we) arch_r4522 <= direct_out_b1000129_c0_s0_use_e0_exclude_c0_s0;
    if (blk1000126_r0_c0_commit) arch_r4523 <= blk1000126_write_1_0_4523_data;
    if (arch_r4524_c0_we) arch_r4524 <= direct_out_b1000126_c0_s2_use_e0_exclude_c0_s2;
    if (arch_r4526_c0_we) arch_r4526 <= direct_out_b1000133_c0_s0_use_e0_exclude_c0_s0;
    if (blk1000130_r0_c0_commit) arch_r4527 <= blk1000130_write_1_0_4527_data;
    if (arch_r4528_c0_we) arch_r4528 <= direct_out_b1000130_c0_s2_use_e0_exclude_c0_s2;
    if (arch_r4530_c0_we) arch_r4530 <= direct_out_b1000134_c0_s1_use_e0_exclude_c0_s1;
    if (arch_r4531_c0_we) arch_r4531 <= direct_out_b1000134_c0_s0_use_e0_exclude_c0_s0;
    if (arch_r4534_c0_we) arch_r4534 <= direct_out_b1000135_c0_s0_use_e0_exclude_c0_s0;
    if (arch_r4568_c0_we) arch_r4568 <= direct_out_b1000031_c0_s0_use_e0_exclude_c0_s0;
    if (arch_r4570_c0_we) arch_r4570 <= direct_out_b1000031_c0_s2_use_e0_exclude_c0_s2;
    if (arch_r4577_c0_we) arch_r4577 <= direct_out_b1000040_c0_s0_use_e0_exclude_c0_s0;
    if (arch_r4586_c0_we) arch_r4586 <= direct_out_b1000038_c0_s0_use_e0_exclude_c0_s0;
    if (arch_r4596_c0_we) arch_r4596 <= direct_out_b1000035_c0_s0_use_e0_exclude_c0_s0;
    if (arch_r4602_c0_we) arch_r4602 <= direct_out_b1000033_c0_s0_use_e0_exclude_c0_s0;
    if (operator0_body_operator0_event1_s0) arch_r4846 <= rr_f2_i0_out_scalar_1;
    if (arch_r4979_c0_we) arch_r4979 <= direct_out_b1000087_c0_s229_use_e0_exclude_c0_s229;
    if (arch_r4983_c0_we) arch_r4983 <= direct_out_b1000087_c0_s230_use_e0_exclude_c0_s230;
    if (arch_r5527_c0_we) arch_r5527 <= direct_out_b1000087_c1_s3_use_e1_exclude_c1_s3;
    if (arch_r5531_c0_we) arch_r5531 <= direct_out_b1000087_c1_s1_use_e1_exclude_c1_s1;
    if (blk1000090_r0_c0_commit) arch_r5996 <= blk1000090_write_1_0_5996_data;
    if (arch_r6004_c0_we) arch_r6004 <= direct_out_b1000075_c0_s1_use_e0_exclude_c0_s1;
    if (blk1000101_r0_c0_commit) arch_r6018 <= blk1000101_write_1_0_6018_data;
    if (arch_r6029_c0_we) arch_r6029 <= direct_out_b1000062_c0_s1_use_e0_exclude_c0_s1;
    if (arch_r6057_c0_we) arch_r6057 <= direct_out_b1000049_c0_s1_use_e0_exclude_c0_s1;
    if (blk1000134_r0_c0_commit) arch_r6088 <= blk1000134_write_1_0_6088_data;
    if (blk1000045_r0_c3_commit) arch_r6096 <= blk1000045_write_1_3_6096_data;
    if (blk1000045_r0_c4_commit) arch_r6098 <= blk1000045_write_1_4_6098_data;
    if (blk1000045_r0_c5_commit) arch_r6100 <= blk1000045_write_1_5_6100_data;
    if (blk1000045_r0_c10_commit) arch_r6102 <= blk1000045_write_1_10_6102_data;
    if (blk1000045_r0_c11_commit) arch_r6104 <= blk1000045_write_1_11_6104_data;
    if (blk1000045_r0_c12_commit) arch_r6106 <= blk1000045_write_1_12_6106_data;
    if (blk1000045_r0_c13_commit) arch_r6108 <= blk1000045_write_1_13_6108_data;
    if (blk1000045_r0_c14_commit) arch_r6110 <= blk1000045_write_1_14_6110_data;
    if (blk1000045_r0_c15_commit) arch_r6112 <= blk1000045_write_1_15_6112_data;
    if (blk1000045_r0_c16_commit) arch_r6114 <= blk1000045_write_1_16_6114_data;
    if (blk1000045_r0_c17_commit) arch_r6116 <= blk1000045_write_1_17_6116_data;
    if (blk1000045_r0_c18_commit) arch_r6118 <= blk1000045_write_1_18_6118_data;
    if (blk1000045_r0_c19_commit) arch_r6120 <= blk1000045_write_1_19_6120_data;
    if (blk1000045_r0_c20_commit) arch_r6122 <= blk1000045_write_1_20_6122_data;
    if (blk1000045_r0_c21_commit) arch_r6124 <= blk1000045_write_1_21_6124_data;
    if (blk1000045_r0_c22_commit) arch_r6126 <= blk1000045_write_1_22_6126_data;
    if (arch_r6128_c0_we) arch_r6128 <= direct_out_b1000093_c0_s6_use_e0_exclude_c0_s6;
    if (arch_r6129_c0_we) arch_r6129 <= direct_out_b1000097_c0_s6_use_e0_exclude_c0_s6;
end

always @(posedge clk) begin
    lreg_b1000087_c0_s94_94 <= direct_out_b1000087_c0_s94_use_e0_exclude_c0_s94;
    lreg_b1000087_c0_s96_96 <= direct_out_b1000087_c0_s96_use_e0_exclude_c0_s96;
    lreg_b1000087_c0_s98_98 <= direct_out_b1000087_c0_s98_use_e0_exclude_c0_s98;
    lreg_b1000087_c0_s100_100 <= direct_out_b1000087_c0_s100_use_e0_exclude_c0_s100;
    lreg_b1000087_c0_s102_102 <= direct_out_b1000087_c0_s102_use_e0_exclude_c0_s102;
    lreg_b1000087_c0_s104_104 <= direct_out_b1000087_c0_s104_use_e0_exclude_c0_s104;
    lreg_b1000087_c0_s106_106 <= direct_out_b1000087_c0_s106_use_e0_exclude_c0_s106;
    lreg_b1000087_c0_s108_108 <= direct_out_b1000087_c0_s108_use_e0_exclude_c0_s108;
    lreg_b1000087_c0_s110_110 <= direct_out_b1000087_c0_s110_use_e0_exclude_c0_s110;
    lreg_b1000087_c0_s112_112 <= direct_out_b1000087_c0_s112_use_e0_exclude_c0_s112;
    lreg_b1000087_c0_s114_114 <= direct_out_b1000087_c0_s114_use_e0_exclude_c0_s114;
    lreg_b1000087_c0_s116_116 <= direct_out_b1000087_c0_s116_use_e0_exclude_c0_s116;
    lreg_b1000088_c0_s20_20 <= direct_out_b1000088_c0_s20_use_e0_exclude_c0_s20;
    lreg_b1000088_c0_s21_21 <= direct_out_b1000088_c0_s21_use_e0_exclude_c0_s21;
    if (capture_b88_c0_s59_enable_source_issue) lreg_b1000088_c0_s59_59[capture_b88_c0_s59_enable_source_allocated] <= direct_out_b1000088_c0_s59_use_e0_exclude_c0_s59;
    if (capture_b88_c0_s60_enable_source_issue) lreg_b1000088_c0_s60_60[capture_b88_c0_s60_enable_source_allocated] <= direct_out_b1000088_c0_s60_use_e0_exclude_c0_s60;
    if (capture_b88_c0_s72_enable_source_issue) lreg_b1000088_c0_s72_72[capture_b88_c0_s72_enable_source_allocated] <= direct_out_b1000088_c0_s72_use_e0_exclude_c0_s72;
    if (capture_b88_c0_s73_enable_source_issue) lreg_b1000088_c0_s73_73[capture_b88_c0_s73_enable_source_allocated] <= direct_out_b1000088_c0_s73_use_e0_exclude_c0_s73;
    if (capture_b88_c0_s81_enable_source_issue) lreg_b1000088_c0_s81_81[capture_b88_c0_s81_enable_source_allocated] <= direct_out_b1000088_c0_s81_use_e0_exclude_c0_s81;
    if (capture_b88_c0_s82_enable_source_issue) lreg_b1000088_c0_s82_82[capture_b88_c0_s82_enable_source_allocated] <= direct_out_b1000088_c0_s82_use_e0_exclude_c0_s82;
    if (capture_b88_c0_s83_enable_source_issue) lreg_b1000088_c0_s83_83[capture_b88_c0_s83_enable_source_allocated] <= direct_out_b1000088_c0_s83_use_e0_exclude_c0_s83;
    if (capture_b88_c0_s85_enable_source_issue) lreg_b1000088_c0_s85_85[capture_b88_c0_s85_enable_source_allocated] <= direct_out_b1000088_c0_s85_use_e0_exclude_c0_s85;
    lreg_b1000088_c0_s86_86 <= direct_out_b1000088_c0_s86_use_e0_exclude_c0_s86;
    if (capture_b88_c0_s97_enable_source_issue) lreg_b1000088_c0_s97_97[capture_b88_c0_s97_enable_source_allocated] <= direct_out_b1000088_c0_s97_use_e0_exclude_c0_s97;
    lreg_b1000088_c0_s104_104 <= direct_out_b1000088_c0_s104_use_e0_exclude_c0_s104;
    if (capture_b88_c0_s117_enable_source_issue) lreg_b1000088_c0_s117_117[capture_b88_c0_s117_enable_source_allocated] <= direct_out_b1000088_c0_s117_use_e0_exclude_c0_s117;
    if (capture_b88_c0_s118_enable_source_issue) lreg_b1000088_c0_s118_118[capture_b88_c0_s118_enable_source_allocated] <= direct_out_b1000088_c0_s118_use_e0_exclude_c0_s118;
    if (capture_b88_c0_s119_enable_source_issue) lreg_b1000088_c0_s119_119[capture_b88_c0_s119_enable_source_allocated] <= direct_out_b1000088_c0_s119_use_e0_exclude_c0_s119;
    if (capture_b88_c0_s122_enable_source_issue) lreg_b1000088_c0_s122_122[capture_b88_c0_s122_enable_source_allocated] <= direct_out_b1000088_c0_s122_use_e0_exclude_c0_s122;
    if (capture_b88_c0_s124_enable_source_issue) lreg_b1000088_c0_s124_124[capture_b88_c0_s124_enable_source_allocated] <= direct_out_b1000088_c0_s124_use_e0_exclude_c0_s124;
    if (capture_b88_c0_s129_enable_source_issue) lreg_b1000088_c0_s129_129[capture_b88_c0_s129_enable_source_allocated] <= direct_out_b1000088_c0_s129_use_e0_exclude_c0_s129;
    if (capture_b88_c0_s145_enable_source_issue) lreg_b1000088_c0_s145_145[capture_b88_c0_s145_enable_source_allocated] <= direct_out_b1000088_c0_s145_use_e0_exclude_c0_s145;
    if (capture_b88_c0_s146_enable_source_issue) lreg_b1000088_c0_s146_146[capture_b88_c0_s146_enable_source_allocated] <= direct_out_b1000088_c0_s146_use_e0_exclude_c0_s146;
    if (capture_b88_c0_s149_enable_source_issue) lreg_b1000088_c0_s149_149[capture_b88_c0_s149_enable_source_allocated] <= direct_out_b1000088_c0_s149_use_e0_exclude_c0_s149;
    if (capture_b88_c0_s151_enable_source_issue) lreg_b1000088_c0_s151_151[capture_b88_c0_s151_enable_source_allocated] <= direct_out_b1000088_c0_s151_use_e0_exclude_c0_s151;
    if (capture_b88_c0_s154_enable_source_issue) lreg_b1000088_c0_s154_154[capture_b88_c0_s154_enable_source_allocated] <= direct_out_b1000088_c0_s154_use_e0_exclude_c0_s154;
    if (capture_b88_c0_s156_enable_source_issue) lreg_b1000088_c0_s156_156[capture_b88_c0_s156_enable_source_allocated] <= direct_out_b1000088_c0_s156_use_e0_exclude_c0_s156;
    lreg_b1000088_c0_s157_157 <= direct_out_b1000088_c0_s157_use_e0_exclude_c0_s157;
    lreg_b1000088_c0_s158_158 <= direct_out_b1000088_c0_s158_use_e0_exclude_c0_s158;
    lreg_b1000088_c0_s163_163 <= direct_out_b1000088_c0_s163_use_e0_exclude_c0_s163;
    lreg_b1000088_c0_s164_164 <= direct_out_b1000088_c0_s164_use_e0_exclude_c0_s164;
    lreg_b1000088_c0_s166_166 <= direct_out_b1000088_c0_s166_use_e0_exclude_c0_s166;
    lreg_b1000088_c0_s172_172 <= direct_out_b1000088_c0_s172_use_e0_exclude_c0_s172;
    lreg_b1000088_c0_s178_178 <= direct_out_b1000088_c0_s178_use_e0_exclude_c0_s178;
    lreg_b1000088_c0_s179_179 <= direct_out_b1000088_c0_s179_use_e0_exclude_c0_s179;
    lreg_b1000088_c0_s180_180 <= direct_out_b1000088_c0_s180_use_e0_exclude_c0_s180;
    lreg_b1000088_c0_s185_185 <= direct_out_b1000088_c0_s185_use_e0_exclude_c0_s185;
    lreg_b1000088_c0_s186_186 <= direct_out_b1000088_c0_s186_use_e0_exclude_c0_s186;
    lreg_b1000088_c0_s187_187 <= direct_out_b1000088_c0_s187_use_e0_exclude_c0_s187;
    lreg_b1000088_c0_s192_192 <= direct_out_b1000088_c0_s192_use_e0_exclude_c0_s192;
    lreg_b1000088_c0_s193_193 <= direct_out_b1000088_c0_s193_use_e0_exclude_c0_s193;
    lreg_b1000088_c0_s207_207 <= direct_out_b1000088_c0_s207_use_e0_exclude_c0_s207;
    lreg_b1000088_c0_s215_215 <= direct_out_b1000088_c0_s215_use_e0_exclude_c0_s215;
    lreg_b1000088_c0_s216_216 <= direct_out_b1000088_c0_s216_use_e0_exclude_c0_s216;
    lreg_b1000088_c0_s222_222 <= direct_out_b1000088_c0_s222_use_e0_exclude_c0_s222;
    lreg_b1000088_c0_s227_227 <= direct_out_b1000088_c0_s227_use_e0_exclude_c0_s227;
    lreg_b1000088_c0_s241_241 <= direct_out_b1000088_c0_s241_use_e0_exclude_c0_s241;
    lreg_b1000088_c0_s283_283 <= direct_out_b1000088_c0_s283_use_e0_exclude_c0_s283;
    lreg_b1000088_c0_s285_285 <= direct_out_b1000088_c0_s285_use_e0_exclude_c0_s285;
    lreg_b1000088_c0_s309_309 <= direct_out_b1000088_c0_s309_use_e0_exclude_c0_s309;
    if (capture_b88_c0_s327_enable_source_issue) lreg_b1000088_c0_s327_327[capture_b88_c0_s327_enable_source_allocated] <= direct_out_b1000088_c0_s327_use_e0_exclude_c0_s327;
    if (capture_b88_c0_s329_enable_source_issue) lreg_b1000088_c0_s329_329[capture_b88_c0_s329_enable_source_allocated] <= direct_out_b1000088_c0_s329_use_e0_exclude_c0_s329;
    if (capture_b88_c0_s351_enable_source_issue) lreg_b1000088_c0_s351_351[capture_b88_c0_s351_enable_source_allocated] <= direct_out_b1000088_c0_s351_use_e0_exclude_c0_s351;
    if (capture_b88_c0_s353_enable_source_issue) lreg_b1000088_c0_s353_353[capture_b88_c0_s353_enable_source_allocated] <= direct_out_b1000088_c0_s353_use_e0_exclude_c0_s353;
    if (capture_b88_c0_s373_enable_source_issue) lreg_b1000088_c0_s373_373[capture_b88_c0_s373_enable_source_allocated] <= direct_out_b1000088_c0_s373_use_e0_exclude_c0_s373;
    if (capture_b88_c0_s375_enable_source_issue) lreg_b1000088_c0_s375_375[capture_b88_c0_s375_enable_source_allocated] <= direct_out_b1000088_c0_s375_use_e0_exclude_c0_s375;
    if (capture_b88_c0_s387_enable_source_issue) lreg_b1000088_c0_s387_387[capture_b88_c0_s387_enable_source_allocated] <= direct_out_b1000088_c0_s387_use_e0_exclude_c0_s387;
    if (capture_b88_c0_s388_enable_source_issue) lreg_b1000088_c0_s388_388[capture_b88_c0_s388_enable_source_allocated] <= direct_out_b1000088_c0_s388_use_e0_exclude_c0_s388;
    lreg_b1000088_c0_s390_390 <= direct_out_b1000088_c0_s390_use_e0_exclude_c0_s390;
    lreg_b1000088_c0_s430_430 <= direct_out_b1000088_c0_s430_use_e0_exclude_c0_s430;
    if (capture_b88_c0_s431_enable_source_issue) lreg_b1000088_c0_s431_431[capture_b88_c0_s431_enable_source_allocated] <= direct_out_b1000088_c0_s431_use_e0_exclude_c0_s431;
    if (capture_b88_c0_s432_enable_source_issue) lreg_b1000088_c0_s432_432[capture_b88_c0_s432_enable_source_allocated] <= direct_out_b1000088_c0_s432_use_e0_exclude_c0_s432;
    if (capture_b88_c0_s439_enable_source_issue) lreg_b1000088_c0_s439_439[capture_b88_c0_s439_enable_source_allocated] <= direct_out_b1000088_c0_s439_use_e0_exclude_c0_s439;
    if (capture_b88_c0_s440_enable_source_issue) lreg_b1000088_c0_s440_440[capture_b88_c0_s440_enable_source_allocated] <= direct_out_b1000088_c0_s440_use_e0_exclude_c0_s440;
    lreg_b1000088_c0_s443_443 <= direct_out_b1000088_c0_s443_use_e0_exclude_c0_s443;
    if (capture_b88_c0_s459_enable_source_issue) lreg_b1000088_c0_s459_459[capture_b88_c0_s459_enable_source_allocated] <= direct_out_b1000088_c0_s459_use_e0_exclude_c0_s459;
    if (capture_b88_c0_s460_enable_source_issue) lreg_b1000088_c0_s460_460[capture_b88_c0_s460_enable_source_allocated] <= direct_out_b1000088_c0_s460_use_e0_exclude_c0_s460;
    if (capture_b88_c0_s497_enable_source_issue) lreg_b1000088_c0_s497_497[capture_b88_c0_s497_enable_source_allocated] <= direct_out_b1000088_c0_s497_use_e0_exclude_c0_s497;
    lreg_b1000088_c1_s13_13 <= direct_out_b1000088_c1_s13_use_e1_exclude_c1_s13;
    lreg_b1000088_c1_s14_14 <= direct_out_b1000088_c1_s14_use_e1_exclude_c1_s14;
    lreg_b1000088_c1_s17_17 <= direct_out_b1000088_c1_s17_use_e1_exclude_c1_s17;
    lreg_b1000088_c1_s19_19 <= direct_out_b1000088_c1_s19_use_e1_exclude_c1_s19;
    lreg_b1000088_c1_s21_21 <= direct_out_b1000088_c1_s21_use_e1_exclude_c1_s21;
    lreg_b1000088_c1_s22_22 <= direct_out_b1000088_c1_s22_use_e1_exclude_c1_s22;
    lreg_b1000088_c1_s35_35 <= direct_out_b1000088_c1_s35_use_e1_exclude_c1_s35;
    lreg_b1000088_c1_s36_36 <= direct_out_b1000088_c1_s36_use_e1_exclude_c1_s36;
    lreg_b1000088_c1_s39_39 <= direct_out_b1000088_c1_s39_use_e1_exclude_c1_s39;
    lreg_b1000088_c1_s41_41 <= direct_out_b1000088_c1_s41_use_e1_exclude_c1_s41;
    lreg_b1000088_c1_s43_43 <= direct_out_b1000088_c1_s43_use_e1_exclude_c1_s43;
    lreg_b1000088_c1_s44_44 <= direct_out_b1000088_c1_s44_use_e1_exclude_c1_s44;
    lreg_b1000088_c1_s57_57 <= direct_out_b1000088_c1_s57_use_e1_exclude_c1_s57;
    lreg_b1000088_c1_s58_58 <= direct_out_b1000088_c1_s58_use_e1_exclude_c1_s58;
    lreg_b1000088_c1_s61_61 <= direct_out_b1000088_c1_s61_use_e1_exclude_c1_s61;
    lreg_b1000088_c1_s63_63 <= direct_out_b1000088_c1_s63_use_e1_exclude_c1_s63;
    lreg_b1000088_c1_s65_65 <= direct_out_b1000088_c1_s65_use_e1_exclude_c1_s65;
    lreg_b1000088_c1_s66_66 <= direct_out_b1000088_c1_s66_use_e1_exclude_c1_s66;
    lreg_b1000088_c1_s79_79 <= direct_out_b1000088_c1_s79_use_e1_exclude_c1_s79;
    lreg_b1000088_c1_s80_80 <= direct_out_b1000088_c1_s80_use_e1_exclude_c1_s80;
    lreg_b1000088_c1_s83_83 <= direct_out_b1000088_c1_s83_use_e1_exclude_c1_s83;
    lreg_b1000088_c1_s85_85 <= direct_out_b1000088_c1_s85_use_e1_exclude_c1_s85;
    lreg_b1000088_c1_s87_87 <= direct_out_b1000088_c1_s87_use_e1_exclude_c1_s87;
    lreg_b1000088_c1_s88_88 <= direct_out_b1000088_c1_s88_use_e1_exclude_c1_s88;
    if (capture_b88_c1_s112_enable_source_issue) lreg_b1000088_c1_s112_112[capture_b88_c1_s112_enable_source_allocated] <= direct_out_b1000088_c1_s112_use_e1_exclude_c1_s112;
    if (capture_b88_c1_s114_enable_source_issue) lreg_b1000088_c1_s114_114[capture_b88_c1_s114_enable_source_allocated] <= direct_out_b1000088_c1_s114_use_e1_exclude_c1_s114;
    if (capture_b88_c1_s115_enable_source_issue) lreg_b1000088_c1_s115_115[capture_b88_c1_s115_enable_source_allocated] <= direct_out_b1000088_c1_s115_use_e1_exclude_c1_s115;
    if (capture_b88_c1_s116_enable_source_issue) lreg_b1000088_c1_s116_116[capture_b88_c1_s116_enable_source_allocated] <= direct_out_b1000088_c1_s116_use_e1_exclude_c1_s116;
    if (capture_b88_c1_s117_enable_source_issue) lreg_b1000088_c1_s117_117[capture_b88_c1_s117_enable_source_allocated] <= direct_out_b1000088_c1_s117_use_e1_exclude_c1_s117;
    if (capture_b88_c1_s118_enable_source_issue) lreg_b1000088_c1_s118_118[capture_b88_c1_s118_enable_source_allocated] <= direct_out_b1000088_c1_s118_use_e1_exclude_c1_s118;
    if (capture_b88_c1_s142_enable_source_issue) lreg_b1000088_c1_s142_142[capture_b88_c1_s142_enable_source_allocated] <= direct_out_b1000088_c1_s142_use_e1_exclude_c1_s142;
    if (capture_b88_c1_s144_enable_source_issue) lreg_b1000088_c1_s144_144[capture_b88_c1_s144_enable_source_allocated] <= direct_out_b1000088_c1_s144_use_e1_exclude_c1_s144;
    if (capture_b88_c1_s145_enable_source_issue) lreg_b1000088_c1_s145_145[capture_b88_c1_s145_enable_source_allocated] <= direct_out_b1000088_c1_s145_use_e1_exclude_c1_s145;
    if (capture_b88_c1_s146_enable_source_issue) lreg_b1000088_c1_s146_146[capture_b88_c1_s146_enable_source_allocated] <= direct_out_b1000088_c1_s146_use_e1_exclude_c1_s146;
    if (capture_b88_c1_s147_enable_source_issue) lreg_b1000088_c1_s147_147[capture_b88_c1_s147_enable_source_allocated] <= direct_out_b1000088_c1_s147_use_e1_exclude_c1_s147;
    if (capture_b88_c1_s148_enable_source_issue) lreg_b1000088_c1_s148_148[capture_b88_c1_s148_enable_source_allocated] <= direct_out_b1000088_c1_s148_use_e1_exclude_c1_s148;
    if (capture_b88_c1_s172_enable_source_issue) lreg_b1000088_c1_s172_172[capture_b88_c1_s172_enable_source_allocated] <= direct_out_b1000088_c1_s172_use_e1_exclude_c1_s172;
    if (capture_b88_c1_s174_enable_source_issue) lreg_b1000088_c1_s174_174[capture_b88_c1_s174_enable_source_allocated] <= direct_out_b1000088_c1_s174_use_e1_exclude_c1_s174;
    if (capture_b88_c1_s175_enable_source_issue) lreg_b1000088_c1_s175_175[capture_b88_c1_s175_enable_source_allocated] <= direct_out_b1000088_c1_s175_use_e1_exclude_c1_s175;
    if (capture_b88_c1_s176_enable_source_issue) lreg_b1000088_c1_s176_176[capture_b88_c1_s176_enable_source_allocated] <= direct_out_b1000088_c1_s176_use_e1_exclude_c1_s176;
    if (capture_b88_c1_s177_enable_source_issue) lreg_b1000088_c1_s177_177[capture_b88_c1_s177_enable_source_allocated] <= direct_out_b1000088_c1_s177_use_e1_exclude_c1_s177;
    if (capture_b88_c1_s178_enable_source_issue) lreg_b1000088_c1_s178_178[capture_b88_c1_s178_enable_source_allocated] <= direct_out_b1000088_c1_s178_use_e1_exclude_c1_s178;
    if (capture_b88_c1_s202_enable_source_issue) lreg_b1000088_c1_s202_202[capture_b88_c1_s202_enable_source_allocated] <= direct_out_b1000088_c1_s202_use_e1_exclude_c1_s202;
    if (capture_b88_c1_s204_enable_source_issue) lreg_b1000088_c1_s204_204[capture_b88_c1_s204_enable_source_allocated] <= direct_out_b1000088_c1_s204_use_e1_exclude_c1_s204;
    if (capture_b88_c1_s205_enable_source_issue) lreg_b1000088_c1_s205_205[capture_b88_c1_s205_enable_source_allocated] <= direct_out_b1000088_c1_s205_use_e1_exclude_c1_s205;
    if (capture_b88_c1_s206_enable_source_issue) lreg_b1000088_c1_s206_206[capture_b88_c1_s206_enable_source_allocated] <= direct_out_b1000088_c1_s206_use_e1_exclude_c1_s206;
    if (capture_b88_c1_s207_enable_source_issue) lreg_b1000088_c1_s207_207[capture_b88_c1_s207_enable_source_allocated] <= direct_out_b1000088_c1_s207_use_e1_exclude_c1_s207;
    if (capture_b88_c1_s208_enable_source_issue) lreg_b1000088_c1_s208_208[capture_b88_c1_s208_enable_source_allocated] <= direct_out_b1000088_c1_s208_use_e1_exclude_c1_s208;
    lreg_b1000088_c1_s223_223 <= direct_out_b1000088_c1_s223_use_e1_exclude_c1_s223;
    lreg_b1000088_c1_s224_224 <= direct_out_b1000088_c1_s224_use_e1_exclude_c1_s224;
    lreg_b1000088_c1_s240_240 <= direct_out_b1000088_c1_s240_use_e1_exclude_c1_s240;
    lreg_b1000088_c1_s241_241 <= direct_out_b1000088_c1_s241_use_e1_exclude_c1_s241;
    if (capture_b88_c1_s269_enable_source_issue) lreg_b1000088_c1_s269_269[capture_b88_c1_s269_enable_source_allocated] <= direct_out_b1000088_c1_s269_use_e1_exclude_c1_s269;
    if (capture_b88_c1_s270_enable_source_issue) lreg_b1000088_c1_s270_270[capture_b88_c1_s270_enable_source_allocated] <= direct_out_b1000088_c1_s270_use_e1_exclude_c1_s270;
    if (capture_b88_c1_s271_enable_source_issue) lreg_b1000088_c1_s271_271[capture_b88_c1_s271_enable_source_allocated] <= direct_out_b1000088_c1_s271_use_e1_exclude_c1_s271;
    if (capture_b88_c1_s273_enable_source_issue) lreg_b1000088_c1_s273_273[capture_b88_c1_s273_enable_source_allocated] <= direct_out_b1000088_c1_s273_use_e1_exclude_c1_s273;
    lreg_b1000088_c1_s284_284 <= direct_out_b1000088_c1_s282_use_e1_exclude_c1_s282;
    lreg_b1000088_c1_s285_285 <= direct_out_b1000088_c1_s283_use_e1_exclude_c1_s283;
    if (capture_b88_c1_s289_enable_source_issue) lreg_b1000088_c1_s289_289[capture_b88_c1_s289_enable_source_allocated] <= direct_out_b1000088_c1_s289_use_e1_exclude_c1_s289;
    if (capture_b88_c1_s291_enable_source_issue) lreg_b1000088_c1_s291_291[capture_b88_c1_s291_enable_source_allocated] <= direct_out_b1000088_c1_s291_use_e1_exclude_c1_s291;
    if (capture_b88_c2_s14_enable_source_issue) lreg_b1000088_c2_s14_14[capture_b88_c2_s14_enable_source_allocated] <= direct_out_b1000088_c2_s14_use_e2_exclude_c2_s14;
    if (capture_b88_c2_s15_enable_source_issue) lreg_b1000088_c2_s15_15[capture_b88_c2_s15_enable_source_allocated] <= direct_out_b1000088_c2_s15_use_e2_exclude_c2_s15;
    if (capture_b88_c2_s20_enable_source_issue) lreg_b1000088_c2_s20_20[capture_b88_c2_s20_enable_source_allocated] <= direct_out_b1000088_c2_s20_use_e2_exclude_c2_s20;
    if (capture_b88_c2_s21_enable_source_issue) lreg_b1000088_c2_s21_21[capture_b88_c2_s21_enable_source_allocated] <= direct_out_b1000088_c2_s21_use_e2_exclude_c2_s21;
    if (capture_b88_c2_s26_enable_source_issue) lreg_b1000088_c2_s26_26[capture_b88_c2_s26_enable_source_allocated] <= direct_out_b1000088_c2_s26_use_e2_exclude_c2_s26;
    if (capture_b88_c2_s27_enable_source_issue) lreg_b1000088_c2_s27_27[capture_b88_c2_s27_enable_source_allocated] <= direct_out_b1000088_c2_s27_use_e2_exclude_c2_s27;
    if (capture_b88_c2_s32_enable_source_issue) lreg_b1000088_c2_s32_32[capture_b88_c2_s32_enable_source_allocated] <= direct_out_b1000088_c2_s32_use_e2_exclude_c2_s32;
    if (capture_b88_c2_s33_enable_source_issue) lreg_b1000088_c2_s33_33[capture_b88_c2_s33_enable_source_allocated] <= direct_out_b1000088_c2_s33_use_e2_exclude_c2_s33;
    lreg_b1000088_c2_s43_43 <= direct_out_b1000088_c2_s43_use_e2_exclude_c2_s43;
    lreg_b1000088_c2_s52_52 <= direct_out_b1000088_c2_s52_use_e2_exclude_c2_s52;
    lreg_b1000088_c2_s53_53 <= direct_out_b1000088_c2_s53_use_e2_exclude_c2_s53;
    lreg_b1000088_c2_s54_54 <= direct_out_b1000088_c2_s54_use_e2_exclude_c2_s54;
    lreg_b1000088_c2_s64_64 <= direct_out_b1000088_c2_s64_use_e2_exclude_c2_s64;
    lreg_b1000088_c2_s73_73 <= direct_out_b1000088_c2_s73_use_e2_exclude_c2_s73;
    lreg_b1000088_c2_s74_74 <= direct_out_b1000088_c2_s74_use_e2_exclude_c2_s74;
    lreg_b1000088_c2_s75_75 <= direct_out_b1000088_c2_s75_use_e2_exclude_c2_s75;
    if (capture_b88_c2_s76_enable_source_issue) lreg_b1000088_c2_s76_76[capture_b88_c2_s76_enable_source_allocated] <= direct_out_b1000088_c2_s76_use_e2_exclude_c2_s76;
    if (capture_b88_c2_s77_enable_source_issue) lreg_b1000088_c2_s77_77[capture_b88_c2_s77_enable_source_allocated] <= direct_out_b1000088_c2_s77_use_e2_exclude_c2_s77;
    lreg_b1000088_c3_s38_38 <= direct_out_b1000088_c3_s38_use_e3_exclude_c3_s38;
    lreg_b1000088_c3_s39_39 <= direct_out_b1000088_c3_s39_use_e3_exclude_c3_s39;
    lreg_b1000088_c3_s78_78 <= direct_out_b1000088_c3_s78_use_e3_exclude_c3_s78;
    lreg_b1000088_c3_s79_79 <= direct_out_b1000088_c3_s79_use_e3_exclude_c3_s79;
    lreg_b1000088_c4_s26_26 <= direct_out_b1000088_c4_s26_use_e4_exclude_c4_s26;
    lreg_b1000088_c4_s35_35 <= direct_out_b1000088_c4_s35_use_e4_exclude_c4_s35;
    lreg_b1000088_c4_s36_36 <= direct_out_b1000088_c4_s36_use_e4_exclude_c4_s36;
    lreg_b1000088_c4_s38_38 <= direct_out_b1000088_c4_s38_use_e4_exclude_c4_s38;
    lreg_b1000088_c4_s65_65 <= direct_out_b1000088_c4_s65_use_e4_exclude_c4_s65;
    lreg_b1000088_c4_s74_74 <= direct_out_b1000088_c4_s74_use_e4_exclude_c4_s74;
    lreg_b1000088_c4_s75_75 <= direct_out_b1000088_c4_s75_use_e4_exclude_c4_s75;
    lreg_b1000088_c4_s77_77 <= direct_out_b1000088_c4_s77_use_e4_exclude_c4_s77;
    lreg_b1000088_c5_s52_52 <= direct_out_b1000088_c5_s50_use_e5_exclude_c5_s50;
    lreg_b1000088_c5_s54_54 <= direct_out_b1000088_c5_s54_use_e5_exclude_c5_s54;
end

    assign control_pin_reset_ready = reset_ready;
endmodule

module siderix_kernel__siderix_operator_f0_d1000000001_service1_start (
    input clk,
    input rst_n,
    input control_pin_launch_level,
    output stream_pin_endpoint0_available,
    output stream_pin_endpoint0_handshake,
    output stream_pin_endpoint0_consume,
    output stream_pin_endpoint0_drained,
    output stream_pin_endpoint0_valid,
    output stream_pin_endpoint0_ready,
    input stream_pin_endpoint0_peer,
    output [31:0] stream_pin_endpoint0_field0,
    output [31:0] stream_pin_endpoint0_field1,
    input [31:0] stream_pin_endpoint0_ingress0,
    input [31:0] stream_pin_endpoint0_ingress1,
    input stream_pin_endpoint1_available,
    input stream_pin_endpoint1_handshake,
    output stream_pin_endpoint1_consume,
    input stream_pin_endpoint1_drained,
    input stream_pin_endpoint1_valid,
    output stream_pin_endpoint1_ready,
    output stream_pin_endpoint1_reserved,
    output stream_pin_endpoint1_quota,
    output stream_pin_endpoint1_enqueue,
    output stream_pin_endpoint1_release,
    output stream_pin_endpoint1_publication,
    input stream_pin_endpoint1_available_next,
    output stream_pin_endpoint1_reserved_next,
    output stream_pin_endpoint1_quota_next,
    output [31:0] stream_pin_endpoint1_field0,
    output [31:0] stream_pin_endpoint1_field1,
    output stream_pin_endpoint1_field2
);
    `ifdef SIDERIX_OBSERVE
    wire siderix_observe;
    wire [64:0] siderix_clock;
    wire [31:0] siderix_transcript;
    string siderix_process;
    function automatic string siderix_channel_origin(input string root, input string owner);
        if (owner == "-") return root;
        return {root, owner.substr(1, owner.len() - 1)};
    endfunction
    `endif
    `ifdef SIDERIX_OBSERVE
    string siderix_stream_pix_pair_in;
    string siderix_stream_m_s2mm_data;
    `endif
    // M14 kernel interface contract:
//   param `pix_pair_in` (in, stream [64b, 2 field(s), 8B storage], axis, data=64b) → stream `pix_pair_in`
//   param `m_s2mm_data` (out, stream [64b, 2 field(s), 8B storage], axis, data=64b, TLAST) → stream `m_s2mm_data`
//   control: ap_ctrl on axilite_subordinate (M14 stub: direct ports)

reg blk1_admission_first_q = 1'd1;
reg blk1_token_first_s0 = 1'd0;
reg blk1_token_first_s1 = 1'd0;
reg blk1_token_first_s2 = 1'd0;
reg blk1_token_last_token_s0 = 1'd0;
reg blk1_token_last_token_s1 = 1'd0;
reg blk1_token_last_token_s2 = 1'd0;
reg blk1_r0_pending_q = 1'd1;
reg pipeline_b1_v4096_g1_q = 1'd0;
reg launch_seen_q = 1'd0;
reg blk1_r0_token_q = 1'd0;
reg [2:0] blk1_valid_q = 3'd0;
reg stream_capture_b1_c0_p0_full_r0 = 1'd0;
reg input_capture_p0_owner_q = 1'd0;
reg endpoint0_ready_q = 1'd0;
reg stream_reserved_p1 = 1'd0;
reg pipeline_b1_v4096_g0_q = 1'd0;
reg [31:0] pipeline_b1_v4097_g0_q = 32'd0;
reg [31:0] pipeline_b1_v4104_g0_q = 32'd0;
reg [31:0] pipeline_b1_v4105_g0_q = 32'd0;
wire blk1_admission_first = blk1_admission_first_q;
wire blk1_r0_preparation;
wire blk1_r0_admit;
wire blk1_r0_preparation_next;
wire blk1_r0_live = blk1_r0_token_q;
wire blk1_r0_c1_active = (blk1_r0_live & (((blk1_valid_q >> 2'd0) & 1'b1) != 1'b0));
wire blk1_r0_c2_active = (blk1_r0_live & (((blk1_valid_q >> 2'd1) & 1'b1) != 1'b0));
wire blk1_r0_c0_selected = (blk1_r0_admit & blk1_r0_live);
wire blk1_r0_c1_selected = (blk1_r0_c1_active & blk1_r0_live);
wire blk1_r0_c2_selected = (blk1_r0_c2_active & blk1_r0_live);
wire direct_out_b1_c1_s0_use_e1_exclude_c1_s0;
wire [2:0] blk1_valid_next_use_e0 = (((blk1_valid_q & (3'd7 ^ ({{2{1'b0}}, blk1_r0_c2_selected} << 1))) << 1) | {{2{1'b0}}, blk1_r0_admit});
wire pipeline_b1_v4096_g0_read_e0_w1u = pipeline_b1_v4096_g0_q;
wire pipeline_b1_v4096_g1_read_e1_w1u = pipeline_b1_v4096_g1_q;
wire [31:0] pipeline_b1_v4097_g0_read_e1_w32s = pipeline_b1_v4097_g0_q;
wire [31:0] pipeline_b1_v4104_g0_read_e1_w32s = pipeline_b1_v4104_g0_q;
wire [31:0] pipeline_b1_v4105_g0_read_e1_w32u = pipeline_b1_v4105_g0_q;
wire [31:0] pipeline_b1_v4105_g0_read_e1_w32s = pipeline_b1_v4105_g0_q;
wire blk1_r0_live_next = (blk1_r0_token_q | (control_pin_launch_level & (!launch_seen_q)));
wire stream_capture_b1_c0_p0_take_r0;
wire stream_capture_b1_c0_p0_admission_ready_r0 = (stream_capture_b1_c0_p0_full_r0 | stream_capture_b1_c0_p0_take_r0);
wire input_capture_p0_next_owner = (((blk1_r0_preparation_next & stream_pin_endpoint1_available_next) & (!((stream_capture_b1_c0_p0_full_r0 | stream_capture_b1_c0_p0_take_r0) & (!blk1_r0_admit)))) ? 1'd0 : input_capture_p0_owner_q);
wire endpoint0_ready = endpoint0_ready_q;
wire endpoint0_handshake = (stream_pin_endpoint0_peer & endpoint0_ready);
wire stream_offer_b1_c1_p1 = (blk1_r0_c1_selected & pipeline_b1_v4096_g1_read_e1_w1u);
wire stream_reserved_p1_next = ((stream_reserved_p1 + blk1_r0_admit) - blk1_r0_c1_selected);
wire endpoint1_reserved = stream_reserved_p1;
wire endpoint1_release = (blk1_r0_c1_selected & (!pipeline_b1_v4096_g1_read_e1_w1u));
wire [31:0] blk1_write_1_0_4105_data = stream_pin_endpoint0_ingress0[31:0];
wire [31:0] blk1_write_1_0_4104_data = stream_pin_endpoint0_ingress1[31:0];
// Stationary architectural register homes (one per
// register x invocation context; never per block).

assign stream_pin_endpoint0_available = stream_pin_endpoint0_peer;
assign stream_pin_endpoint0_handshake = endpoint0_handshake;
assign stream_pin_endpoint0_consume = endpoint0_handshake;
assign stream_pin_endpoint0_drained = 1'd1;
assign stream_pin_endpoint0_valid = stream_pin_endpoint0_peer;
assign stream_pin_endpoint0_ready = endpoint0_ready;
assign stream_pin_endpoint0_field0 = stream_pin_endpoint0_ingress0;
assign stream_pin_endpoint0_field1 = stream_pin_endpoint0_ingress1;
assign stream_pin_endpoint1_consume = 1'd0;
assign stream_pin_endpoint1_ready = 1'd0;
assign stream_pin_endpoint1_reserved = endpoint1_reserved;
assign stream_pin_endpoint1_quota = blk1_r0_preparation;
assign stream_pin_endpoint1_enqueue = stream_offer_b1_c1_p1;
assign stream_pin_endpoint1_release = endpoint1_release;
assign stream_pin_endpoint1_publication = 1'd1;
assign stream_pin_endpoint1_reserved_next = stream_reserved_p1_next;
assign stream_pin_endpoint1_quota_next = blk1_r0_preparation_next;
assign stream_pin_endpoint1_field0 = pipeline_b1_v4097_g0_read_e1_w32s;
assign stream_pin_endpoint1_field1 = pipeline_b1_v4105_g0_read_e1_w32s;
assign stream_pin_endpoint1_field2 = direct_out_b1_c1_s0_use_e1_exclude_c1_s0;
assign blk1_r0_preparation = (blk1_r0_live & blk1_r0_pending_q);
assign blk1_r0_admit = (((blk1_r0_live & blk1_r0_pending_q) & stream_pin_endpoint1_available) & stream_capture_b1_c0_p0_admission_ready_r0);
assign blk1_r0_preparation_next = (blk1_r0_live_next & blk1_r0_pending_q);
wire direct_out_b1_c0_s0_use_e0_exclude_c0_s0 = (!pipeline_b1_v4096_g0_read_e0_w1u);
assign direct_out_b1_c1_s0_use_e1_exclude_c1_s0 = (|pipeline_b1_v4104_g0_read_e1_w32s);
wire [31:0] direct_out_b1_c1_s1_use_e1_exclude_c1_s1 = (pipeline_b1_v4096_g1_read_e1_w1u ? pipeline_b1_v4097_g0_read_e1_w32s : pipeline_b1_v4105_g0_read_e1_w32u);
assign stream_capture_b1_c0_p0_take_r0 = (endpoint0_handshake & (!input_capture_p0_owner_q));
always @(posedge clk) begin
    if (!rst_n) blk1_admission_first_q <= 1'd1;
    else blk1_admission_first_q <= (blk1_r0_admit ? 1'd0 : blk1_admission_first_q);
    if (!rst_n) blk1_token_first_s0 <= 1'd0;
    else blk1_token_first_s0 <= blk1_admission_first;
    if (!rst_n) blk1_token_first_s1 <= 1'd0;
    else blk1_token_first_s1 <= blk1_token_first_s0;
    if (!rst_n) blk1_token_first_s2 <= 1'd0;
    else blk1_token_first_s2 <= blk1_token_first_s1;
    if (!rst_n) blk1_token_last_token_s0 <= 1'd0;
    else blk1_token_last_token_s0 <= 1'd0;
    if (!rst_n) blk1_token_last_token_s1 <= 1'd0;
    else blk1_token_last_token_s1 <= blk1_token_last_token_s0;
    if (!rst_n) blk1_token_last_token_s2 <= 1'd0;
    else blk1_token_last_token_s2 <= blk1_token_last_token_s1;
    if (!rst_n) blk1_r0_pending_q <= 1'd1;
    else blk1_r0_pending_q <= (1'd0 ? 1'd1 : blk1_r0_pending_q);
    if (!rst_n) pipeline_b1_v4096_g1_q <= 1'd0;
    else pipeline_b1_v4096_g1_q <= (blk1_r0_c1_selected ? pipeline_b1_v4096_g0_q : pipeline_b1_v4096_g1_q);
    if (!rst_n) launch_seen_q <= 1'd0;
    else launch_seen_q <= (launch_seen_q | control_pin_launch_level);
    if (!rst_n) blk1_r0_token_q <= 1'd0;
    else blk1_r0_token_q <= (blk1_r0_token_q | (control_pin_launch_level & (!launch_seen_q)));
    if (!rst_n) blk1_valid_q <= 3'd0;
    else blk1_valid_q <= blk1_valid_next_use_e0;
    if (!rst_n) stream_capture_b1_c0_p0_full_r0 <= 1'd0;
    else stream_capture_b1_c0_p0_full_r0 <= ((stream_capture_b1_c0_p0_full_r0 | stream_capture_b1_c0_p0_take_r0) & (!blk1_r0_admit));
    if (!rst_n) input_capture_p0_owner_q <= 1'd0;
    else input_capture_p0_owner_q <= input_capture_p0_next_owner;
    if (!rst_n) endpoint0_ready_q <= 1'd0;
    else endpoint0_ready_q <= ((blk1_r0_preparation_next & stream_pin_endpoint1_available_next) & (!((stream_capture_b1_c0_p0_full_r0 | stream_capture_b1_c0_p0_take_r0) & (!blk1_r0_admit))));
    if (!rst_n) stream_reserved_p1 <= 1'd0;
    else stream_reserved_p1 <= stream_reserved_p1_next;
    if (!rst_n) pipeline_b1_v4096_g0_q <= 1'd0;
    else pipeline_b1_v4096_g0_q <= (blk1_r0_c0_selected ? direct_out_b1_c0_s0_use_e0_exclude_c0_s0 : pipeline_b1_v4096_g0_q);
    if (!rst_n) pipeline_b1_v4097_g0_q <= 32'd0;
    else pipeline_b1_v4097_g0_q <= (blk1_r0_c1_selected ? direct_out_b1_c1_s1_use_e1_exclude_c1_s1 : pipeline_b1_v4097_g0_q);
    pipeline_b1_v4104_g0_q <= (stream_capture_b1_c0_p0_take_r0 ? blk1_write_1_0_4104_data : pipeline_b1_v4104_g0_q);
    pipeline_b1_v4105_g0_q <= (stream_capture_b1_c0_p0_take_r0 ? blk1_write_1_0_4105_data : pipeline_b1_v4105_g0_q);
end

// Architectural write networks (one-hot per context row)

always @(posedge clk) begin
    if (!rst_n) begin
    end else begin
        if (blk1_r0_live) begin
        end
    end
end

endmodule

module siderix_kernel__siderix_operator_f0_d1000000003_service2_start (
    input clk,
    input rst_n,
    input control_pin_launch_level,
    output stream_pin_endpoint0_available,
    output stream_pin_endpoint0_handshake,
    output stream_pin_endpoint0_consume,
    output stream_pin_endpoint0_drained,
    output stream_pin_endpoint0_valid,
    output stream_pin_endpoint0_ready,
    input stream_pin_endpoint0_peer,
    output [31:0] stream_pin_endpoint0_field0,
    input [31:0] stream_pin_endpoint0_ingress0,
    output stream_pin_endpoint1_available,
    output stream_pin_endpoint1_handshake,
    output stream_pin_endpoint1_consume,
    output stream_pin_endpoint1_drained,
    output stream_pin_endpoint1_valid,
    output stream_pin_endpoint1_ready,
    input stream_pin_endpoint1_peer,
    output [7:0] stream_pin_endpoint1_field0,
    input [7:0] stream_pin_endpoint1_ingress0,
    input stream_pin_endpoint2_available,
    input stream_pin_endpoint2_handshake,
    output stream_pin_endpoint2_consume,
    input stream_pin_endpoint2_drained,
    input stream_pin_endpoint2_valid,
    output stream_pin_endpoint2_ready,
    output stream_pin_endpoint2_reserved,
    output stream_pin_endpoint2_quota,
    output stream_pin_endpoint2_enqueue,
    output stream_pin_endpoint2_release,
    output stream_pin_endpoint2_publication,
    output [31:0] stream_pin_endpoint2_field0,
    output stream_pin_endpoint2_field1
);
    `ifdef SIDERIX_OBSERVE
    wire siderix_observe;
    wire [64:0] siderix_clock;
    wire [31:0] siderix_transcript;
    string siderix_process;
    function automatic string siderix_channel_origin(input string root, input string owner);
        if (owner == "-") return root;
        return {root, owner.substr(1, owner.len() - 1)};
    endfunction
    `endif
    `ifdef SIDERIX_OBSERVE
    string siderix_stream_frame_req_in;
    string siderix_stream_s_s2mm_sts;
    string siderix_stream_m_axis_done;
    `endif
    // M14 kernel interface contract:
//   param `frame_req_in` (in, stream [32b, 1 field(s), 4B storage], axis, data=32b) → stream `frame_req_in`
//   param `s_s2mm_sts` (in, stream [8b, 1 field(s), 1B storage], axis, data=8b) → stream `s_s2mm_sts`
//   param `m_axis_done` (out, stream [32b, 1 field(s), 4B storage], axis, data=32b, TLAST) → stream `m_axis_done`
//   control: ap_ctrl on axilite_subordinate (M14 stub: direct ports)

reg launch_seen_q = 1'd0;
reg blk2000001_r0_token_q = 1'd0;
reg blk2000003_r0_token_q = 1'd0;
reg blk2000004_r0_first_q = 1'd1;
reg blk2000004_r0_token_q = 1'd0;
reg blk2000005_r0_token_q = 1'd0;
reg [1:0] input_home_p0_count = 2'd0;
reg [31:0] input_home_p0_f0_r0 = 32'd0;
reg [31:0] input_home_p0_f0_r1 = 32'd0;
reg endpoint0_ready_q = 1'd0;
reg [1:0] input_home_p1_count = 2'd0;
reg [7:0] input_home_p1_f0_r0 = 8'd0;
reg [7:0] input_home_p1_f0_r1 = 8'd0;
reg endpoint1_ready_q = 1'd0;
wire blk2000001_r0_live = blk2000001_r0_token_q;
wire blk2000001_r0_c0_commit;
wire [8:0] direct_out_b2000001_c0_s0_use_e0_exclude_c0_s0;
wire blk2000001_c0_branch_use_e0 = (!(|{{23{1'b0}}, direct_out_b2000001_c0_s0_use_e0_exclude_c0_s0}));
wire blk2000003_r0_live = blk2000003_r0_token_q;
wire blk2000003_r0_c0_commit = (blk2000003_r0_live & stream_pin_endpoint2_available);
wire [30:0] direct_out_b2000003_c0_s1_use_e0_exclude_c0_s1;
wire [30:0] direct_out_b2000003_c0_s2_use_e0_exclude_c0_s2 = ({{1{1'b0}}, direct_out_b2000003_c0_s1_use_e0_exclude_c0_s1[29:0]} | 31'd1146093568);
wire [31:0] direct_out_b2000003_c0_s3_use_e0_exclude_c0_s3 = {{1{1'b0}}, direct_out_b2000003_c0_s2_use_e0_exclude_c0_s2};
wire blk2000004_r0_live = blk2000004_r0_token_q;
wire blk2000004_r0_c0_commit;
wire [1:0] blk2000004_commit = {1'd0, blk2000004_r0_c0_commit};
wire [6:0] initial_r4098_read;
wire [6:0] direct_out_b2000004_c0_s0_use_e0_exclude_c0_s0 = (initial_r4098_read + 7'd127);
wire [7:0] direct_out_b2000004_c0_s1_use_e0_exclude_c0_s1;
wire [31:0] direct_out_b2000004_c0_s2_use_e0_exclude_c0_s2;
wire direct_out_b2000004_c0_s3_use_e0_exclude_c0_s3 = $unsigned($signed(direct_out_b2000004_c0_s2_use_e0_exclude_c0_s2) >>> 31);
wire [7:0] initial_r4099_read;
wire [7:0] direct_out_b2000004_c0_s4_use_e0_exclude_c0_s4 = (direct_out_b2000004_c0_s1_use_e0_exclude_c0_s1 | initial_r4099_read);
wire initial_r4100_read;
wire direct_out_b2000004_c0_s5_use_e0_exclude_c0_s5 = (direct_out_b2000004_c0_s3_use_e0_exclude_c0_s3 & initial_r4100_read);
wire blk2000004_c0_branch_use_e0 = (|{{25{1'b0}}, direct_out_b2000004_c0_s0_use_e0_exclude_c0_s0});
wire blk2000005_r0_live = blk2000005_r0_token_q;
wire [30:0] direct_out_b2000005_c0_s0_use_e0_exclude_c0_s0;
wire [15:0] direct_out_b2000005_c0_s1_use_e0_exclude_c0_s1;
wire [30:0] direct_out_b2000005_c0_s2_use_e0_exclude_c0_s2 = ({{15{1'b0}}, direct_out_b2000005_c0_s1_use_e0_exclude_c0_s1} | direct_out_b2000005_c0_s0_use_e0_exclude_c0_s0);
wire blk2000001_r0_take_0 = (blk2000001_r0_c0_commit & blk2000001_c0_branch_use_e0);
wire blk2000001_r0_take_1 = (blk2000001_r0_c0_commit & (!blk2000001_c0_branch_use_e0));
wire blk2000004_r0_take_0 = (blk2000004_r0_c0_commit & blk2000004_c0_branch_use_e0);
wire blk2000004_r0_take_1 = (blk2000004_r0_c0_commit & (!blk2000004_c0_branch_use_e0));
wire blk2000004_r0_first = (blk2000004_r0_first_q | blk2000001_r0_take_1);
wire input_home_p0_present = (|input_home_p0_count);
wire [1:0] input_home_p0_remaining = (input_home_p0_count - {{1{1'b0}}, blk2000001_r0_c0_commit});
wire [31:0] input_home_p0_head0 = input_home_p0_f0_r0;
wire endpoint0_ready = endpoint0_ready_q;
wire endpoint0_valid = (input_home_p0_present | stream_pin_endpoint0_peer);
wire endpoint0_handshake = (stream_pin_endpoint0_peer & endpoint0_ready);
wire input_home_p1_present = (|input_home_p1_count);
wire [1:0] input_home_p1_remaining = (input_home_p1_count - {{1{1'b0}}, blk2000004_r0_c0_commit});
wire [7:0] input_home_p1_head0 = input_home_p1_f0_r0;
wire endpoint1_ready = endpoint1_ready_q;
wire endpoint1_valid = (input_home_p1_present | stream_pin_endpoint1_peer);
wire endpoint1_handshake = (stream_pin_endpoint1_peer & endpoint1_ready);
wire [31:0] blk2000001_write_1_0_4096_data = input_home_p0_head0[31:0];
wire [7:0] blk2000004_write_1_0_4113_data = input_home_p1_head0[7:0];
// Stationary architectural register homes (one per
// register x invocation context; never per block).
reg [31:0] arch_r4096;
initial arch_r4096 = 0;
reg [30:0] arch_r4097;
initial arch_r4097 = 0;
reg [6:0] arch_r4098;
initial arch_r4098 = 0;
reg [7:0] arch_r4099;
initial arch_r4099 = 0;
reg arch_r4100;
initial arch_r4100 = 0;
reg [7:0] arch_r4113;
initial arch_r4113 = 0;
wire [7:0] arch_r4101 = arch_r4099;
wire arch_r4102 = arch_r4100;

assign stream_pin_endpoint0_available = endpoint0_valid;
assign stream_pin_endpoint0_handshake = endpoint0_handshake;
assign stream_pin_endpoint0_consume = endpoint0_handshake;
assign stream_pin_endpoint0_drained = 1'd1;
assign stream_pin_endpoint0_valid = endpoint0_valid;
assign stream_pin_endpoint0_ready = endpoint0_ready;
assign stream_pin_endpoint0_field0 = input_home_p0_head0;
assign stream_pin_endpoint1_available = endpoint1_valid;
assign stream_pin_endpoint1_handshake = endpoint1_handshake;
assign stream_pin_endpoint1_consume = endpoint1_handshake;
assign stream_pin_endpoint1_drained = 1'd1;
assign stream_pin_endpoint1_valid = endpoint1_valid;
assign stream_pin_endpoint1_ready = endpoint1_ready;
assign stream_pin_endpoint1_field0 = input_home_p1_head0;
assign stream_pin_endpoint2_consume = 1'd0;
assign stream_pin_endpoint2_ready = 1'd0;
assign stream_pin_endpoint2_reserved = 1'd0;
assign stream_pin_endpoint2_quota = blk2000003_r0_live;
assign stream_pin_endpoint2_enqueue = blk2000003_r0_c0_commit;
assign stream_pin_endpoint2_release = 1'd0;
assign stream_pin_endpoint2_publication = 1'd1;
assign stream_pin_endpoint2_field0 = direct_out_b2000003_c0_s3_use_e0_exclude_c0_s3;
assign stream_pin_endpoint2_field1 = 1'd1;
assign blk2000001_r0_c0_commit = (blk2000001_r0_live & input_home_p0_present);
assign direct_out_b2000001_c0_s0_use_e0_exclude_c0_s0 = (blk2000001_write_1_0_4096_data[8:0] & 9'd256);
wire [7:0] direct_out_b2000003_c0_s0_use_e0_exclude_c0_s0 = arch_r4096[7:0];
assign direct_out_b2000003_c0_s1_use_e0_exclude_c0_s1 = (arch_r4097 | {{23{1'b0}}, direct_out_b2000003_c0_s0_use_e0_exclude_c0_s0});
assign blk2000004_r0_c0_commit = (blk2000004_r0_live & input_home_p1_present);
assign initial_r4098_read = (blk2000004_r0_first ? 7'd68 : arch_r4098);
assign direct_out_b2000004_c0_s1_use_e0_exclude_c0_s1 = ({{1{1'b0}}, blk2000004_write_1_0_4113_data[6:0]} & 8'd112);
assign direct_out_b2000004_c0_s2_use_e0_exclude_c0_s2 = ({{24{1'b0}}, blk2000004_write_1_0_4113_data} << 24);
assign initial_r4099_read = (blk2000004_r0_first ? 8'd0 : arch_r4099);
assign initial_r4100_read = (blk2000004_r0_first ? 1'd1 : arch_r4100);
assign direct_out_b2000005_c0_s0_use_e0_exclude_c0_s0 = ({{23{arch_r4101[7]}}, arch_r4101} << 8);
assign direct_out_b2000005_c0_s1_use_e0_exclude_c0_s1 = ({{15{1'b0}}, arch_r4102} << 15);
wire [1:0] input_home_p0_next = ((input_home_p0_count - {{1{1'b0}}, blk2000001_r0_c0_commit}) + {{1{1'b0}}, endpoint0_handshake});
wire [1:0] input_home_p1_next = ((input_home_p1_count - {{1{1'b0}}, blk2000004_r0_c0_commit}) + {{1{1'b0}}, endpoint1_handshake});
always @(posedge clk) begin
    if (!rst_n) launch_seen_q <= 1'd0;
    else launch_seen_q <= (launch_seen_q | control_pin_launch_level);
    if (!rst_n) blk2000001_r0_token_q <= 1'd0;
    else blk2000001_r0_token_q <= ((blk2000003_r0_c0_commit | (blk2000001_r0_token_q & (!(blk2000001_r0_take_0 | blk2000001_r0_take_1)))) | (control_pin_launch_level & (!launch_seen_q)));
    if (!rst_n) blk2000003_r0_token_q <= 1'd0;
    else blk2000003_r0_token_q <= ((blk2000001_r0_take_0 | blk2000005_r0_live) | (blk2000003_r0_token_q & (!blk2000003_r0_c0_commit)));
    if (!rst_n) blk2000004_r0_first_q <= 1'd1;
    else blk2000004_r0_first_q <= ((blk2000004_r0_first_q | blk2000001_r0_take_1) & (!blk2000004_r0_take_0));
    if (!rst_n) blk2000004_r0_token_q <= 1'd0;
    else blk2000004_r0_token_q <= ((blk2000001_r0_take_1 | blk2000004_r0_take_0) | (blk2000004_r0_token_q & (!(blk2000004_r0_take_0 | blk2000004_r0_take_1))));
    if (!rst_n) blk2000005_r0_token_q <= 1'd0;
    else blk2000005_r0_token_q <= (blk2000004_r0_take_1 | (blk2000005_r0_token_q & (!blk2000005_r0_live)));
    if (!rst_n) input_home_p0_count <= 2'd0;
    else input_home_p0_count <= ((input_home_p0_count - {{1{1'b0}}, blk2000001_r0_c0_commit}) + {{1{1'b0}}, endpoint0_handshake});
    input_home_p0_f0_r0 <= ((endpoint0_handshake & (!(|input_home_p0_remaining))) ? stream_pin_endpoint0_ingress0 : (blk2000001_r0_c0_commit ? input_home_p0_f0_r1 : input_home_p0_f0_r0));
    input_home_p0_f0_r1 <= ((endpoint0_handshake & ($unsigned(input_home_p0_remaining) == $unsigned(2'd1))) ? stream_pin_endpoint0_ingress0 : input_home_p0_f0_r1);
    if (!rst_n) endpoint0_ready_q <= 1'd0;
    else endpoint0_ready_q <= ($unsigned(input_home_p0_next) < $unsigned(2'd2));
    if (!rst_n) input_home_p1_count <= 2'd0;
    else input_home_p1_count <= ((input_home_p1_count - {{1{1'b0}}, blk2000004_r0_c0_commit}) + {{1{1'b0}}, endpoint1_handshake});
    input_home_p1_f0_r0 <= ((endpoint1_handshake & (!(|input_home_p1_remaining))) ? stream_pin_endpoint1_ingress0 : (blk2000004_r0_c0_commit ? input_home_p1_f0_r1 : input_home_p1_f0_r0));
    input_home_p1_f0_r1 <= ((endpoint1_handshake & ($unsigned(input_home_p1_remaining) == $unsigned(2'd1))) ? stream_pin_endpoint1_ingress0 : input_home_p1_f0_r1);
    if (!rst_n) endpoint1_ready_q <= 1'd0;
    else endpoint1_ready_q <= ($unsigned(input_home_p1_next) < $unsigned(2'd2));
end

// Architectural write networks (one-hot per context row)
wire arch_r4097_c0_we = ((blk2000001_r0_live && blk2000001_r0_take_0) || blk2000005_r0_live);
reg [30:0] arch_wd_r4097_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk2000001_r0_live && (blk2000001_r0_take_0))): arch_wd_r4097_c0 = (31'd256);
        ((blk2000005_r0_live && (blk2000005_r0_live))): arch_wd_r4097_c0 = (direct_out_b2000005_c0_s2_use_e0_exclude_c0_s2);
        default: arch_wd_r4097_c0 = 'bx;
    endcase
end
wire arch_r4098_c0_we = (blk2000004_r0_live && blk2000004_r0_take_0);
wire arch_r4099_c0_we = (blk2000004_r0_live && blk2000004_commit[0]);
wire arch_r4100_c0_we = (blk2000004_r0_live && blk2000004_commit[0]);

always @(posedge clk) begin
    if (!rst_n) begin
    end else begin
        if (blk2000001_r0_live) begin
        end
        if (blk2000003_r0_live) begin
        end
        if (blk2000004_r0_live) begin
        end
        if (blk2000005_r0_live) begin
        end
        if (blk2000001_r0_take_0) begin
        end
        if (blk2000001_r0_take_1) begin
        end
        if (blk2000003_r0_c0_commit) begin
        end
        if (blk2000004_r0_take_0) begin
        end
        if (blk2000004_r0_take_1) begin
        end
        if (blk2000005_r0_live) begin
        end
    end
    if (blk2000001_r0_c0_commit) arch_r4096 <= blk2000001_write_1_0_4096_data;
    if (arch_r4097_c0_we) arch_r4097 <= arch_wd_r4097_c0;
    if (arch_r4098_c0_we) arch_r4098 <= direct_out_b2000004_c0_s0_use_e0_exclude_c0_s0;
    if (arch_r4099_c0_we) arch_r4099 <= direct_out_b2000004_c0_s4_use_e0_exclude_c0_s4;
    if (arch_r4100_c0_we) arch_r4100 <= direct_out_b2000004_c0_s5_use_e0_exclude_c0_s5;
    if (blk2000004_r0_c0_commit) arch_r4113 <= blk2000004_write_1_0_4113_data;
end

endmodule

module siderix_kernel (
    input clk,
    input rst_n,
    input [31:0] s_axis_cmd_tdata,
    input s_axis_cmd_tvalid,
    output s_axis_cmd_tready,
    input [7:0] s_s2mm_sts_tdata,
    input s_s2mm_sts_tvalid,
    output s_s2mm_sts_tready,
    output [127:0] m_s2mm_cmd_tdata,
    output m_s2mm_cmd_tvalid,
    input m_s2mm_cmd_tready,
    output [63:0] m_s2mm_data_tdata,
    output m_s2mm_data_tvalid,
    input m_s2mm_data_tready,
    output m_s2mm_data_tlast,
    output [31:0] m_axis_done_tdata,
    output m_axis_done_tvalid,
    input m_axis_done_tready,
    output m_axis_done_tlast
);
    `ifdef SIDERIX_OBSERVE
    wire siderix_observe;
    wire [64:0] siderix_clock;
    wire [31:0] siderix_transcript;
    string siderix_process;
    function automatic string siderix_channel_origin(input string root, input string owner);
        if (owner == "-") return root;
        return {root, owner.substr(1, owner.len() - 1)};
    endfunction
    `endif
    `ifdef SIDERIX_OBSERVE
    string siderix_stream_s_axis_cmd;
    string siderix_stream_s_s2mm_sts;
    string siderix_stream_m_s2mm_cmd;
    string siderix_stream_m_s2mm_data;
    string siderix_stream_m_axis_done;
    `endif
    wire [31:0] s_axis_cmd_transfer = s_axis_cmd_tdata[31:0];
    wire [7:0] s_s2mm_sts_transfer = s_s2mm_sts_tdata[7:0];
    wire [127:0] m_s2mm_cmd_transfer;
    assign m_s2mm_cmd_tdata = ((({96'b0, m_s2mm_cmd_transfer[31:0]} | {64'b0, m_s2mm_cmd_transfer[63:32], 32'b0}) | {32'b0, m_s2mm_cmd_transfer[95:64], 64'b0}) | {m_s2mm_cmd_transfer[127:96], 96'b0});
    wire [63:0] m_s2mm_data_transfer;
    assign m_s2mm_data_tdata = ({32'b0, m_s2mm_data_transfer[31:0]} | {m_s2mm_data_transfer[63:32], 32'b0});
    wire [31:0] m_axis_done_transfer;
    assign m_axis_done_tdata = m_axis_done_transfer[31:0];
    wire [0:0] ret_q;
    (* DONT_TOUCH = "TRUE" *)
    reg service0_launch_q = 1'd0;
    (* DONT_TOUCH = "TRUE" *)
    reg service1_launch_q = 1'd0;
    (* DONT_TOUCH = "TRUE" *)
    reg service2_launch_q = 1'd0;
    wire reset_ready;
    wire running_q;
    wire done_q;
    wire accept_start;
    wire service0_active;
    wire service1_active;
    wire service2_active;
    wire endpoint0_ready;
    wire endpoint1_ready;
    reg endpoint_i4294967295_p3_c0_has_space_q = 1'd1;
    wire endpoint_i4294967295_p2_c0_valid;
    wire endpoint_i4294967295_p2_c0_available;
    wire endpoint_i4294967295_p2_c0_handshake;
    wire endpoint_i4294967295_p2_c0_enqueue;
    wire endpoint_i4294967295_p2_c0_drained;
    wire [31:0] endpoint_i4294967295_p2_c0_enqueue_field0;
    wire [31:0] endpoint_i4294967295_p2_c0_enqueue_field1;
    wire [31:0] endpoint_i4294967295_p2_c0_enqueue_field2;
    wire [31:0] endpoint_i4294967295_p2_c0_enqueue_field3;
    wire endpoint_i4294967295_p3_c0_valid;
    wire endpoint_i4294967295_p3_c0_available;
    wire endpoint_i4294967295_p3_c0_available_next;
    wire endpoint_i4294967295_p3_c0_handshake;
    wire endpoint_i4294967295_p3_c0_enqueue;
    wire endpoint_i4294967295_p3_c0_drained;
    wire [31:0] endpoint_i4294967295_p3_c0_enqueue_field0;
    wire [31:0] endpoint_i4294967295_p3_c0_enqueue_field1;
    wire endpoint_i4294967295_p3_c0_enqueue_field2;
    wire endpoint_i4294967295_p4_c0_valid;
    wire endpoint_i4294967295_p4_c0_available;
    wire endpoint_i4294967295_p4_c0_handshake;
    wire endpoint_i4294967295_p4_c0_enqueue;
    wire endpoint_i4294967295_p4_c0_drained;
    wire [31:0] endpoint_i4294967295_p4_c0_enqueue_field0;
    wire endpoint_i4294967295_p4_c0_enqueue_field1;
    wire [31:0] endpoint_i4294967295_p2_c0_field0;
    wire [31:0] endpoint_i4294967295_p2_c0_field1;
    wire [31:0] endpoint_i4294967295_p2_c0_field2;
    wire [31:0] endpoint_i4294967295_p2_c0_field3;
    wire [1:0] endpoint_i4294967295_p2_c0_occupancy;
    siderix_kernel__siderix_fifo_ram #(
        .DATA_W(128),
        .DEPTH(2),
        .READ_LATENCY(0),
        .RAM_STYLE("distributed")
    ) endpoint7_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i4294967295_p2_c0_enqueue),
        .pop(endpoint_i4294967295_p2_c0_handshake),
        .din({endpoint_i4294967295_p2_c0_enqueue_field3, endpoint_i4294967295_p2_c0_enqueue_field2, endpoint_i4294967295_p2_c0_enqueue_field1, endpoint_i4294967295_p2_c0_enqueue_field0}),
        .dout({endpoint_i4294967295_p2_c0_field3, endpoint_i4294967295_p2_c0_field2, endpoint_i4294967295_p2_c0_field1, endpoint_i4294967295_p2_c0_field0}),
        .occupancy(endpoint_i4294967295_p2_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i4294967295_p2_c0_enqueue && !endpoint_i4294967295_p2_c0_handshake && endpoint_i4294967295_p2_c0_occupancy >= 2) $fatal(1, "endpoint endpoint_i4294967295_p2_c0_occupancy overflow");
    `endif
    wire [31:0] endpoint_i4294967295_p3_c0_field0;
    wire [31:0] endpoint_i4294967295_p3_c0_field1;
    wire endpoint_i4294967295_p3_c0_field2;
    wire [1:0] endpoint_i4294967295_p3_c0_occupancy;
    siderix_kernel__siderix_fifo_ram #(
        .DATA_W(65),
        .DEPTH(3),
        .READ_LATENCY(0),
        .RAM_STYLE("distributed")
    ) endpoint8_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i4294967295_p3_c0_enqueue),
        .pop(endpoint_i4294967295_p3_c0_handshake),
        .din({endpoint_i4294967295_p3_c0_enqueue_field2, endpoint_i4294967295_p3_c0_enqueue_field1, endpoint_i4294967295_p3_c0_enqueue_field0}),
        .dout({endpoint_i4294967295_p3_c0_field2, endpoint_i4294967295_p3_c0_field1, endpoint_i4294967295_p3_c0_field0}),
        .occupancy(endpoint_i4294967295_p3_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i4294967295_p3_c0_enqueue && !endpoint_i4294967295_p3_c0_handshake && endpoint_i4294967295_p3_c0_occupancy >= 3) $fatal(1, "endpoint endpoint_i4294967295_p3_c0_occupancy overflow");
    `endif
    wire [31:0] endpoint_i4294967295_p4_c0_field0;
    wire endpoint_i4294967295_p4_c0_field1;
    wire [1:0] endpoint_i4294967295_p4_c0_occupancy;
    siderix_kernel__siderix_fifo_ram #(
        .DATA_W(33),
        .DEPTH(2),
        .READ_LATENCY(0),
        .RAM_STYLE("distributed")
    ) endpoint9_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i4294967295_p4_c0_enqueue),
        .pop(endpoint_i4294967295_p4_c0_handshake),
        .din({endpoint_i4294967295_p4_c0_enqueue_field1, endpoint_i4294967295_p4_c0_enqueue_field0}),
        .dout({endpoint_i4294967295_p4_c0_field1, endpoint_i4294967295_p4_c0_field0}),
        .occupancy(endpoint_i4294967295_p4_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i4294967295_p4_c0_enqueue && !endpoint_i4294967295_p4_c0_handshake && endpoint_i4294967295_p4_c0_occupancy >= 2) $fatal(1, "endpoint endpoint_i4294967295_p4_c0_occupancy overflow");
    `endif
    wire [31:0] endpoint0_ingress0 = s_axis_cmd_transfer[31:0];
    assign s_axis_cmd_tready = endpoint0_ready;
    wire [7:0] endpoint1_ingress0 = s_s2mm_sts_transfer[7:0];
    assign s_s2mm_sts_tready = endpoint1_ready;
    assign m_s2mm_cmd_tvalid = endpoint_i4294967295_p2_c0_valid;
    assign m_s2mm_cmd_transfer = ((({96'b0, endpoint_i4294967295_p2_c0_field0[31:0]} | {64'b0, endpoint_i4294967295_p2_c0_field1[31:0], 32'b0}) | {32'b0, endpoint_i4294967295_p2_c0_field2[31:0], 64'b0}) | {endpoint_i4294967295_p2_c0_field3[31:0], 96'b0});
    assign m_s2mm_data_tvalid = endpoint_i4294967295_p3_c0_valid;
    assign m_s2mm_data_transfer = ({32'b0, endpoint_i4294967295_p3_c0_field0[31:0]} | {endpoint_i4294967295_p3_c0_field1[31:0], 32'b0});
    assign m_s2mm_data_tlast = endpoint_i4294967295_p3_c0_field2;
    assign m_axis_done_tvalid = endpoint_i4294967295_p4_c0_valid;
    assign m_axis_done_transfer = endpoint_i4294967295_p4_c0_field0[31:0];
    assign m_axis_done_tlast = endpoint_i4294967295_p4_c0_field1;
    wire [2:0] endpoint_i0_p2_c0_producer_reserved;
    wire endpoint_i0_p2_c0_producer_quota;
    wire endpoint_i0_p2_c0_producer_enqueue;
    wire [31:0] endpoint_i0_p2_c0_producer_field0;
    wire [31:0] endpoint_i0_p2_c0_producer_field1;
    wire [2:0] endpoint_i0_p2_c0_producer_reserved_next;
    wire endpoint_i0_p3_c0_producer_quota;
    wire endpoint_i0_p3_c0_producer_enqueue;
    wire [31:0] endpoint_i0_p3_c0_producer_field0;
    wire endpoint_i0_p2_c0_peer;
    wire endpoint_i0_p3_c0_peer;
    reg endpoint_i0_p2_c0_has_space_q = 1'd1;
    wire endpoint_i0_p2_c0_valid;
    wire endpoint_i0_p2_c0_available;
    wire endpoint_i0_p2_c0_handshake;
    wire endpoint_i0_p2_c0_enqueue;
    wire endpoint_i0_p2_c0_drained = (!(|endpoint_i0_p2_c0_producer_reserved));
    wire [31:0] endpoint_i0_p2_c0_enqueue_field0;
    wire [31:0] endpoint_i0_p2_c0_enqueue_field1;
    wire endpoint_i0_p3_c0_valid;
    wire endpoint_i0_p3_c0_available;
    wire endpoint_i0_p3_c0_handshake;
    wire endpoint_i0_p3_c0_enqueue;
    wire [31:0] endpoint_i0_p3_c0_enqueue_field0;
    wire [31:0] endpoint_i0_p2_c0_field0;
    wire [31:0] endpoint_i0_p2_c0_field1;
    wire [4:0] endpoint_i0_p2_c0_occupancy;
    siderix_kernel__siderix_fifo_ram #(
        .DATA_W(64),
        .DEPTH(16),
        .READ_LATENCY(0),
        .RAM_STYLE("distributed")
    ) endpoint0_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i0_p2_c0_enqueue),
        .pop(endpoint_i0_p2_c0_handshake),
        .din({endpoint_i0_p2_c0_enqueue_field1, endpoint_i0_p2_c0_enqueue_field0}),
        .dout({endpoint_i0_p2_c0_field1, endpoint_i0_p2_c0_field0}),
        .occupancy(endpoint_i0_p2_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i0_p2_c0_enqueue && !endpoint_i0_p2_c0_handshake && endpoint_i0_p2_c0_occupancy >= 16) $fatal(1, "endpoint endpoint_i0_p2_c0_occupancy overflow");
    `endif
    wire [31:0] endpoint_i0_p3_c0_field0;
    wire [3:0] endpoint_i0_p3_c0_occupancy;
    siderix_kernel__siderix_fifo_ram #(
        .DATA_W(32),
        .DEPTH(8),
        .READ_LATENCY(0),
        .RAM_STYLE("distributed")
    ) endpoint1_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i0_p3_c0_enqueue),
        .pop(endpoint_i0_p3_c0_handshake),
        .din({endpoint_i0_p3_c0_enqueue_field0}),
        .dout({endpoint_i0_p3_c0_field0}),
        .occupancy(endpoint_i0_p3_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i0_p3_c0_enqueue && !endpoint_i0_p3_c0_handshake && endpoint_i0_p3_c0_occupancy >= 8) $fatal(1, "endpoint endpoint_i0_p3_c0_occupancy overflow");
    `endif
    assign endpoint_i0_p2_c0_valid = (|endpoint_i0_p2_c0_occupancy);
    assign endpoint_i0_p2_c0_available = ((!endpoint_i0_p2_c0_producer_quota) | endpoint_i0_p2_c0_has_space_q);
    assign endpoint_i0_p2_c0_handshake = ((|endpoint_i0_p2_c0_occupancy) & endpoint_i0_p2_c0_peer);
    assign endpoint_i0_p2_c0_enqueue = endpoint_i0_p2_c0_producer_enqueue;
    assign endpoint_i0_p2_c0_enqueue_field0 = endpoint_i0_p2_c0_producer_field0;
    assign endpoint_i0_p2_c0_enqueue_field1 = endpoint_i0_p2_c0_producer_field1;
    assign endpoint_i0_p3_c0_valid = (|endpoint_i0_p3_c0_occupancy);
    assign endpoint_i0_p3_c0_available = ((!endpoint_i0_p3_c0_producer_quota) | (!endpoint_i0_p3_c0_occupancy[3]));
    assign endpoint_i0_p3_c0_handshake = ((|endpoint_i0_p3_c0_occupancy) & endpoint_i0_p3_c0_peer);
    assign endpoint_i0_p3_c0_enqueue = endpoint_i0_p3_c0_producer_enqueue;
    assign endpoint_i0_p3_c0_enqueue_field0 = endpoint_i0_p3_c0_producer_field0;
    always @(posedge clk) begin
        if (!rst_n) endpoint_i0_p2_c0_has_space_q <= 1'd1;
        else endpoint_i0_p2_c0_has_space_q <= ($unsigned(((({{1{1'b0}}, endpoint_i0_p2_c0_occupancy} + {{5{1'b0}}, endpoint_i0_p2_c0_producer_enqueue}) - {{5{1'b0}}, endpoint_i0_p2_c0_handshake}) + {{3{1'b0}}, endpoint_i0_p2_c0_producer_reserved_next})) < $unsigned(6'd16));
    end
    `ifdef SIDERIX_OBSERVE
    assign u_rr_f0_i0.siderix_observe = siderix_observe;
    assign u_rr_f0_i0.siderix_clock = siderix_clock;
    assign u_rr_f0_i0.siderix_transcript = siderix_transcript;
    always_comb u_rr_f0_i0.siderix_process = {siderix_process, "/0"};
    `endif
    `ifdef SIDERIX_OBSERVE
    always_comb u_rr_f0_i0.siderix_stream_s_axis_cmd = siderix_stream_s_axis_cmd;
    always_comb u_rr_f0_i0.siderix_stream_m_s2mm_cmd = siderix_stream_m_s2mm_cmd;
    always_comb u_rr_f0_i0.siderix_stream_pix_pair_out = siderix_channel_origin("channel:0", siderix_process);
    always_comb u_rr_f0_i0.siderix_stream_frame_req_out = siderix_channel_origin("channel:1", siderix_process);
    `endif
    wire operator0_reset_ready;
    wire operator0_endpoint0_available;
    wire operator0_endpoint0_handshake;
    wire operator0_endpoint0_consume;
    wire operator0_endpoint0_drained;
    wire operator0_endpoint0_valid;
    wire operator0_endpoint0_ready;
    wire [31:0] operator0_endpoint0_field0;
    wire operator0_endpoint1_consume;
    wire operator0_endpoint1_ready;
    wire operator0_endpoint1_reserved;
    wire operator0_endpoint1_quota;
    wire operator0_endpoint1_enqueue;
    wire operator0_endpoint1_release;
    wire operator0_endpoint1_publication;
    wire [31:0] operator0_endpoint1_field0;
    wire [31:0] operator0_endpoint1_field1;
    wire [31:0] operator0_endpoint1_field2;
    wire [31:0] operator0_endpoint1_field3;
    wire operator0_endpoint2_consume;
    wire operator0_endpoint2_ready;
    wire [2:0] operator0_endpoint2_reserved;
    wire operator0_endpoint2_quota;
    wire operator0_endpoint2_enqueue;
    wire [2:0] operator0_endpoint2_release;
    wire operator0_endpoint2_publication;
    wire [2:0] operator0_endpoint2_reserved_next;
    wire [31:0] operator0_endpoint2_field0;
    wire [31:0] operator0_endpoint2_field1;
    wire operator0_endpoint3_consume;
    wire operator0_endpoint3_ready;
    wire operator0_endpoint3_reserved;
    wire operator0_endpoint3_quota;
    wire operator0_endpoint3_enqueue;
    wire operator0_endpoint3_release;
    wire operator0_endpoint3_publication;
    wire [31:0] operator0_endpoint3_field0;
    siderix_kernel__siderix_operator_f0_d1000000002_service0_start u_rr_f0_i0 (
        .clk(clk),
        .rst_n(rst_n),
        .control_pin_launch_level(service0_launch_q),
        .control_pin_reset_ready(operator0_reset_ready),
        .stream_pin_endpoint0_available(operator0_endpoint0_available),
        .stream_pin_endpoint0_handshake(operator0_endpoint0_handshake),
        .stream_pin_endpoint0_consume(operator0_endpoint0_consume),
        .stream_pin_endpoint0_drained(operator0_endpoint0_drained),
        .stream_pin_endpoint0_valid(operator0_endpoint0_valid),
        .stream_pin_endpoint0_ready(operator0_endpoint0_ready),
        .stream_pin_endpoint0_peer(s_axis_cmd_tvalid),
        .stream_pin_endpoint0_field0(operator0_endpoint0_field0),
        .stream_pin_endpoint0_ingress0(endpoint0_ingress0),
        .stream_pin_endpoint1_available(endpoint_i4294967295_p2_c0_available),
        .stream_pin_endpoint1_handshake(endpoint_i4294967295_p2_c0_handshake),
        .stream_pin_endpoint1_consume(operator0_endpoint1_consume),
        .stream_pin_endpoint1_drained(endpoint_i4294967295_p2_c0_drained),
        .stream_pin_endpoint1_valid(endpoint_i4294967295_p2_c0_valid),
        .stream_pin_endpoint1_ready(operator0_endpoint1_ready),
        .stream_pin_endpoint1_reserved(operator0_endpoint1_reserved),
        .stream_pin_endpoint1_quota(operator0_endpoint1_quota),
        .stream_pin_endpoint1_enqueue(operator0_endpoint1_enqueue),
        .stream_pin_endpoint1_release(operator0_endpoint1_release),
        .stream_pin_endpoint1_publication(operator0_endpoint1_publication),
        .stream_pin_endpoint1_field0(operator0_endpoint1_field0),
        .stream_pin_endpoint1_field1(operator0_endpoint1_field1),
        .stream_pin_endpoint1_field2(operator0_endpoint1_field2),
        .stream_pin_endpoint1_field3(operator0_endpoint1_field3),
        .stream_pin_endpoint2_available(endpoint_i0_p2_c0_available),
        .stream_pin_endpoint2_handshake(endpoint_i0_p2_c0_handshake),
        .stream_pin_endpoint2_consume(operator0_endpoint2_consume),
        .stream_pin_endpoint2_drained(endpoint_i0_p2_c0_drained),
        .stream_pin_endpoint2_valid(endpoint_i0_p2_c0_valid),
        .stream_pin_endpoint2_ready(operator0_endpoint2_ready),
        .stream_pin_endpoint2_reserved(operator0_endpoint2_reserved),
        .stream_pin_endpoint2_quota(operator0_endpoint2_quota),
        .stream_pin_endpoint2_enqueue(operator0_endpoint2_enqueue),
        .stream_pin_endpoint2_release(operator0_endpoint2_release),
        .stream_pin_endpoint2_publication(operator0_endpoint2_publication),
        .stream_pin_endpoint2_reserved_next(operator0_endpoint2_reserved_next),
        .stream_pin_endpoint2_field0(operator0_endpoint2_field0),
        .stream_pin_endpoint2_field1(operator0_endpoint2_field1),
        .stream_pin_endpoint3_available(endpoint_i0_p3_c0_available),
        .stream_pin_endpoint3_handshake(endpoint_i0_p3_c0_handshake),
        .stream_pin_endpoint3_consume(operator0_endpoint3_consume),
        .stream_pin_endpoint3_drained(1'd1),
        .stream_pin_endpoint3_valid(endpoint_i0_p3_c0_valid),
        .stream_pin_endpoint3_ready(operator0_endpoint3_ready),
        .stream_pin_endpoint3_reserved(operator0_endpoint3_reserved),
        .stream_pin_endpoint3_quota(operator0_endpoint3_quota),
        .stream_pin_endpoint3_enqueue(operator0_endpoint3_enqueue),
        .stream_pin_endpoint3_release(operator0_endpoint3_release),
        .stream_pin_endpoint3_publication(operator0_endpoint3_publication),
        .stream_pin_endpoint3_field0(operator0_endpoint3_field0)
    );
    `ifdef SIDERIX_OBSERVE
    assign u_rr_f0_i1.siderix_observe = siderix_observe;
    assign u_rr_f0_i1.siderix_clock = siderix_clock;
    assign u_rr_f0_i1.siderix_transcript = siderix_transcript;
    always_comb u_rr_f0_i1.siderix_process = {siderix_process, "/1"};
    `endif
    `ifdef SIDERIX_OBSERVE
    always_comb u_rr_f0_i1.siderix_stream_pix_pair_in = siderix_channel_origin("channel:0", siderix_process);
    always_comb u_rr_f0_i1.siderix_stream_m_s2mm_data = siderix_stream_m_s2mm_data;
    `endif
    wire operator1_endpoint0_available;
    wire operator1_endpoint0_handshake;
    wire operator1_endpoint0_consume;
    wire operator1_endpoint0_drained;
    wire operator1_endpoint0_valid;
    wire operator1_endpoint0_ready;
    wire [31:0] operator1_endpoint0_field0;
    wire [31:0] operator1_endpoint0_field1;
    wire operator1_endpoint1_consume;
    wire operator1_endpoint1_ready;
    wire operator1_endpoint1_reserved;
    wire operator1_endpoint1_quota;
    wire operator1_endpoint1_enqueue;
    wire operator1_endpoint1_release;
    wire operator1_endpoint1_publication;
    wire operator1_endpoint1_reserved_next;
    wire operator1_endpoint1_quota_next;
    wire [31:0] operator1_endpoint1_field0;
    wire [31:0] operator1_endpoint1_field1;
    wire operator1_endpoint1_field2;
    siderix_kernel__siderix_operator_f0_d1000000001_service1_start u_rr_f0_i1 (
        .clk(clk),
        .rst_n(rst_n),
        .control_pin_launch_level(service1_launch_q),
        .stream_pin_endpoint0_available(operator1_endpoint0_available),
        .stream_pin_endpoint0_handshake(operator1_endpoint0_handshake),
        .stream_pin_endpoint0_consume(operator1_endpoint0_consume),
        .stream_pin_endpoint0_drained(operator1_endpoint0_drained),
        .stream_pin_endpoint0_valid(operator1_endpoint0_valid),
        .stream_pin_endpoint0_ready(operator1_endpoint0_ready),
        .stream_pin_endpoint0_peer(endpoint_i0_p2_c0_valid),
        .stream_pin_endpoint0_field0(operator1_endpoint0_field0),
        .stream_pin_endpoint0_field1(operator1_endpoint0_field1),
        .stream_pin_endpoint0_ingress0(endpoint_i0_p2_c0_field0),
        .stream_pin_endpoint0_ingress1(endpoint_i0_p2_c0_field1),
        .stream_pin_endpoint1_available(endpoint_i4294967295_p3_c0_available),
        .stream_pin_endpoint1_handshake(endpoint_i4294967295_p3_c0_handshake),
        .stream_pin_endpoint1_consume(operator1_endpoint1_consume),
        .stream_pin_endpoint1_drained(endpoint_i4294967295_p3_c0_drained),
        .stream_pin_endpoint1_valid(endpoint_i4294967295_p3_c0_valid),
        .stream_pin_endpoint1_ready(operator1_endpoint1_ready),
        .stream_pin_endpoint1_reserved(operator1_endpoint1_reserved),
        .stream_pin_endpoint1_quota(operator1_endpoint1_quota),
        .stream_pin_endpoint1_enqueue(operator1_endpoint1_enqueue),
        .stream_pin_endpoint1_release(operator1_endpoint1_release),
        .stream_pin_endpoint1_publication(operator1_endpoint1_publication),
        .stream_pin_endpoint1_available_next(endpoint_i4294967295_p3_c0_available_next),
        .stream_pin_endpoint1_reserved_next(operator1_endpoint1_reserved_next),
        .stream_pin_endpoint1_quota_next(operator1_endpoint1_quota_next),
        .stream_pin_endpoint1_field0(operator1_endpoint1_field0),
        .stream_pin_endpoint1_field1(operator1_endpoint1_field1),
        .stream_pin_endpoint1_field2(operator1_endpoint1_field2)
    );
    `ifdef SIDERIX_OBSERVE
    assign u_rr_f0_i2.siderix_observe = siderix_observe;
    assign u_rr_f0_i2.siderix_clock = siderix_clock;
    assign u_rr_f0_i2.siderix_transcript = siderix_transcript;
    always_comb u_rr_f0_i2.siderix_process = {siderix_process, "/2"};
    `endif
    `ifdef SIDERIX_OBSERVE
    always_comb u_rr_f0_i2.siderix_stream_frame_req_in = siderix_channel_origin("channel:1", siderix_process);
    always_comb u_rr_f0_i2.siderix_stream_s_s2mm_sts = siderix_stream_s_s2mm_sts;
    always_comb u_rr_f0_i2.siderix_stream_m_axis_done = siderix_stream_m_axis_done;
    `endif
    wire operator2_endpoint0_available;
    wire operator2_endpoint0_handshake;
    wire operator2_endpoint0_consume;
    wire operator2_endpoint0_drained;
    wire operator2_endpoint0_valid;
    wire operator2_endpoint0_ready;
    wire [31:0] operator2_endpoint0_field0;
    wire operator2_endpoint1_available;
    wire operator2_endpoint1_handshake;
    wire operator2_endpoint1_consume;
    wire operator2_endpoint1_drained;
    wire operator2_endpoint1_valid;
    wire operator2_endpoint1_ready;
    wire [7:0] operator2_endpoint1_field0;
    wire operator2_endpoint2_consume;
    wire operator2_endpoint2_ready;
    wire operator2_endpoint2_reserved;
    wire operator2_endpoint2_quota;
    wire operator2_endpoint2_enqueue;
    wire operator2_endpoint2_release;
    wire operator2_endpoint2_publication;
    wire [31:0] operator2_endpoint2_field0;
    wire operator2_endpoint2_field1;
    siderix_kernel__siderix_operator_f0_d1000000003_service2_start u_rr_f0_i2 (
        .clk(clk),
        .rst_n(rst_n),
        .control_pin_launch_level(service2_launch_q),
        .stream_pin_endpoint0_available(operator2_endpoint0_available),
        .stream_pin_endpoint0_handshake(operator2_endpoint0_handshake),
        .stream_pin_endpoint0_consume(operator2_endpoint0_consume),
        .stream_pin_endpoint0_drained(operator2_endpoint0_drained),
        .stream_pin_endpoint0_valid(operator2_endpoint0_valid),
        .stream_pin_endpoint0_ready(operator2_endpoint0_ready),
        .stream_pin_endpoint0_peer(endpoint_i0_p3_c0_valid),
        .stream_pin_endpoint0_field0(operator2_endpoint0_field0),
        .stream_pin_endpoint0_ingress0(endpoint_i0_p3_c0_field0),
        .stream_pin_endpoint1_available(operator2_endpoint1_available),
        .stream_pin_endpoint1_handshake(operator2_endpoint1_handshake),
        .stream_pin_endpoint1_consume(operator2_endpoint1_consume),
        .stream_pin_endpoint1_drained(operator2_endpoint1_drained),
        .stream_pin_endpoint1_valid(operator2_endpoint1_valid),
        .stream_pin_endpoint1_ready(operator2_endpoint1_ready),
        .stream_pin_endpoint1_peer(s_s2mm_sts_tvalid),
        .stream_pin_endpoint1_field0(operator2_endpoint1_field0),
        .stream_pin_endpoint1_ingress0(endpoint1_ingress0),
        .stream_pin_endpoint2_available(endpoint_i4294967295_p4_c0_available),
        .stream_pin_endpoint2_handshake(endpoint_i4294967295_p4_c0_handshake),
        .stream_pin_endpoint2_consume(operator2_endpoint2_consume),
        .stream_pin_endpoint2_drained(endpoint_i4294967295_p4_c0_drained),
        .stream_pin_endpoint2_valid(endpoint_i4294967295_p4_c0_valid),
        .stream_pin_endpoint2_ready(operator2_endpoint2_ready),
        .stream_pin_endpoint2_reserved(operator2_endpoint2_reserved),
        .stream_pin_endpoint2_quota(operator2_endpoint2_quota),
        .stream_pin_endpoint2_enqueue(operator2_endpoint2_enqueue),
        .stream_pin_endpoint2_release(operator2_endpoint2_release),
        .stream_pin_endpoint2_publication(operator2_endpoint2_publication),
        .stream_pin_endpoint2_field0(operator2_endpoint2_field0),
        .stream_pin_endpoint2_field1(operator2_endpoint2_field1)
    );
    assign endpoint_i0_p2_c0_producer_reserved = operator0_endpoint2_reserved;
    assign endpoint_i0_p2_c0_producer_quota = operator0_endpoint2_quota;
    assign endpoint_i0_p2_c0_producer_enqueue = operator0_endpoint2_enqueue;
    assign endpoint_i0_p2_c0_producer_field0 = operator0_endpoint2_field0;
    assign endpoint_i0_p2_c0_producer_field1 = operator0_endpoint2_field1;
    assign endpoint_i0_p2_c0_producer_reserved_next = operator0_endpoint2_reserved_next;
    assign endpoint_i0_p3_c0_producer_quota = operator0_endpoint3_quota;
    assign endpoint_i0_p3_c0_producer_enqueue = operator0_endpoint3_enqueue;
    assign endpoint_i0_p3_c0_producer_field0 = operator0_endpoint3_field0;
    assign endpoint_i0_p2_c0_peer = operator1_endpoint0_ready;
    assign endpoint_i0_p3_c0_peer = operator2_endpoint0_ready;
    // Architectural write networks (one-hot per context row)

    always @(posedge clk) begin
    end
    assign reset_ready = operator0_reset_ready;
    assign running_q = (rst_n & operator0_reset_ready);
    assign done_q = 0;
    assign accept_start = 0;
    assign service0_active = 1'd1;
    assign service1_active = 1'd1;
    assign service2_active = 1'd1;
    assign endpoint0_ready = operator0_endpoint0_ready;
    assign endpoint1_ready = operator2_endpoint1_ready;
    always @(posedge clk) begin
        if (!rst_n) service0_launch_q <= 1'd0;
        else service0_launch_q <= running_q;
        if (!rst_n) service1_launch_q <= 1'd0;
        else service1_launch_q <= running_q;
        if (!rst_n) service2_launch_q <= 1'd0;
        else service2_launch_q <= running_q;
    end
    assign endpoint_i4294967295_p2_c0_valid = (|endpoint_i4294967295_p2_c0_occupancy);
    assign endpoint_i4294967295_p2_c0_available = ((!operator0_endpoint1_quota) | (!endpoint_i4294967295_p2_c0_occupancy[1]));
    assign endpoint_i4294967295_p2_c0_handshake = ((|endpoint_i4294967295_p2_c0_occupancy) & m_s2mm_cmd_tready);
    assign endpoint_i4294967295_p2_c0_enqueue = operator0_endpoint1_enqueue;
    assign endpoint_i4294967295_p2_c0_drained = (!(|endpoint_i4294967295_p2_c0_occupancy));
    assign endpoint_i4294967295_p2_c0_enqueue_field0 = operator0_endpoint1_field0;
    assign endpoint_i4294967295_p2_c0_enqueue_field1 = operator0_endpoint1_field1;
    assign endpoint_i4294967295_p2_c0_enqueue_field2 = operator0_endpoint1_field2;
    assign endpoint_i4294967295_p2_c0_enqueue_field3 = operator0_endpoint1_field3;
    assign endpoint_i4294967295_p3_c0_valid = (|endpoint_i4294967295_p3_c0_occupancy);
    wire endpoint_i4294967295_p3_c0_has_space_next = ($unsigned(((({{1{1'b0}}, endpoint_i4294967295_p3_c0_occupancy} + {{2{1'b0}}, operator1_endpoint1_enqueue}) - {{2{1'b0}}, endpoint_i4294967295_p3_c0_handshake}) + {{2{1'b0}}, operator1_endpoint1_reserved_next})) < $unsigned(3'd3));
    assign endpoint_i4294967295_p3_c0_available = ((!operator1_endpoint1_quota) | endpoint_i4294967295_p3_c0_has_space_q);
    assign endpoint_i4294967295_p3_c0_available_next = ((!operator1_endpoint1_quota_next) | endpoint_i4294967295_p3_c0_has_space_next);
    assign endpoint_i4294967295_p3_c0_handshake = ((|endpoint_i4294967295_p3_c0_occupancy) & m_s2mm_data_tready);
    assign endpoint_i4294967295_p3_c0_enqueue = operator1_endpoint1_enqueue;
    assign endpoint_i4294967295_p3_c0_drained = ((!(|endpoint_i4294967295_p3_c0_occupancy)) & (!operator1_endpoint1_reserved));
    assign endpoint_i4294967295_p3_c0_enqueue_field0 = operator1_endpoint1_field0;
    assign endpoint_i4294967295_p3_c0_enqueue_field1 = operator1_endpoint1_field1;
    assign endpoint_i4294967295_p3_c0_enqueue_field2 = operator1_endpoint1_field2;
    assign endpoint_i4294967295_p4_c0_valid = (|endpoint_i4294967295_p4_c0_occupancy);
    assign endpoint_i4294967295_p4_c0_available = ((!operator2_endpoint2_quota) | (!endpoint_i4294967295_p4_c0_occupancy[1]));
    assign endpoint_i4294967295_p4_c0_handshake = ((|endpoint_i4294967295_p4_c0_occupancy) & m_axis_done_tready);
    assign endpoint_i4294967295_p4_c0_enqueue = operator2_endpoint2_enqueue;
    assign endpoint_i4294967295_p4_c0_drained = (!(|endpoint_i4294967295_p4_c0_occupancy));
    assign endpoint_i4294967295_p4_c0_enqueue_field0 = operator2_endpoint2_field0;
    assign endpoint_i4294967295_p4_c0_enqueue_field1 = operator2_endpoint2_field1;
    always @(posedge clk) begin
        if (!rst_n) endpoint_i4294967295_p3_c0_has_space_q <= 1'd1;
        else endpoint_i4294967295_p3_c0_has_space_q <= endpoint_i4294967295_p3_c0_has_space_next;
    end
    assign ret_q = 0;
endmodule

