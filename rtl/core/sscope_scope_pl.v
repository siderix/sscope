// SPDX-License-Identifier: CERN-OHL-S-2.0
// Copyright (c) 2026 sScope Contributors

`timescale 1ns / 1ps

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

module siderix_kernel__siderix_operator_f2_d11 (
    input clk,
    input rst_n,
    input start,
    output reg done,
    output ret,
    input [31:0] in_param_0,
    input [31:0] in_param_1,
    input [13:0] in_param_2,
    output reg [1:0] out_scalar_0,
    output reg [15:0] out_scalar_1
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
    `endif
    localparam integer RR_TRIP_RR_COUNTER_0 = 1;
    reg [0:0]rr_trace_running;
    wire [0:0] rr_trace_active = (start | rr_trace_running);

    wire [15:0] rr_node_1_y;
    wire [12:0] rr_node_3_y;
    wire [15:0] rr_node_4_y;

    wire signed [1:0] rr_node_0_in0_fit = in_param_0[0 +: 2];
    wire [31:0] rr_node_0_in1_fit_src = 32'h00000003;
    wire signed [1:0] rr_node_0_in1_fit = rr_node_0_in1_fit_src[0 +: 2];
    wire [31:0] rr_node_1_in1_fit_src = 32'h00000010;
    wire signed [4:0] rr_node_1_in1_fit = rr_node_1_in1_fit_src[0 +: 5];
    wire signed [15:0] rr_node_2_in1_fit = {2'd0, in_param_2};
    wire [31:0] rr_node_3_in1_fit_src = 32'h00000001;
    wire signed [4:0] rr_node_3_in1_fit = rr_node_3_in1_fit_src[0 +: 5];
    wire signed [15:0] rr_node_4_in2_fit = {3'd0, rr_node_3_y};

    wire [1:0] rr_node_0_y = (rr_node_0_in0_fit & rr_node_0_in1_fit);
    siderix_kernel__siderix_alu_shift #(
        .WIDTH(32),
        .SHIFT_W(5),
        .OUT_WIDTH(16),
        .OUTPUT_LATENCY(0),
        .FUNCTIONS(2)
    ) rr_node_1 (
        .clk(clk),
        .reset(!rst_n),
        .ce(1'b1),
        .sel(2'd1),
        .a(in_param_1),
        .shamt(rr_node_1_in1_fit),
        .y(rr_node_1_y)
    );
    wire [0:0] rr_node_2_y = ($unsigned(rr_node_1_y) < $unsigned(rr_node_2_in1_fit));
    siderix_kernel__siderix_alu_shift #(
        .WIDTH(14),
        .SHIFT_W(5),
        .OUT_WIDTH(13),
        .OUTPUT_LATENCY(0),
        .FUNCTIONS(2)
    ) rr_node_3 (
        .clk(clk),
        .reset(!rst_n),
        .ce(1'b1),
        .sel(2'd1),
        .a(in_param_2),
        .shamt(rr_node_3_in1_fit),
        .y(rr_node_3_y)
    );
    siderix_kernel__siderix_alu_select #(
        .WIDTH(16),
        .OUTPUT_LATENCY(0)
    ) rr_node_4 (
        .clk(clk),
        .reset(!rst_n),
        .ce(rr_trace_active),
        .a(rr_node_1_y),
        .b(rr_node_4_in2_fit),
        .c(rr_node_2_y),
        .y(rr_node_4_y)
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
                out_scalar_0 <= rr_node_0_y;
            if (((rr_trace_active) && (((1'd0 + 1'd1) == 1'd1))))
                out_scalar_1 <= rr_node_4_y;
        end
    end
endmodule

module siderix_kernel__siderix_operator_f0_d1000000002_service0_start (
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
    output stream_pin_endpoint1_available,
    output stream_pin_endpoint1_handshake,
    output stream_pin_endpoint1_consume,
    output stream_pin_endpoint1_drained,
    output stream_pin_endpoint1_valid,
    output stream_pin_endpoint1_ready,
    input stream_pin_endpoint1_peer,
    output [31:0] stream_pin_endpoint1_field0,
    output [31:0] stream_pin_endpoint1_field1,
    output [31:0] stream_pin_endpoint1_field2,
    output [31:0] stream_pin_endpoint1_field3,
    output [31:0] stream_pin_endpoint1_field4,
    output [31:0] stream_pin_endpoint1_field5,
    output [31:0] stream_pin_endpoint1_field6,
    output [31:0] stream_pin_endpoint1_field7,
    input [31:0] stream_pin_endpoint1_ingress0,
    input [31:0] stream_pin_endpoint1_ingress1,
    input [31:0] stream_pin_endpoint1_ingress2,
    input [31:0] stream_pin_endpoint1_ingress3,
    input [31:0] stream_pin_endpoint1_ingress4,
    input [31:0] stream_pin_endpoint1_ingress5,
    input [31:0] stream_pin_endpoint1_ingress6,
    input [31:0] stream_pin_endpoint1_ingress7,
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
    output [31:0] stream_pin_endpoint2_field0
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
    string siderix_stream_s_axis_cfg;
    string siderix_stream_s_axis_adc;
    string siderix_stream_wave_out;
    `endif
    // M14 kernel interface contract:
//   param `s_axis_cfg` (in, stream [64b, 2 field(s), 8B storage], axis, data=64b) → stream `s_axis_cfg`
//   param `s_axis_adc` (in, stream [256b, 8 field(s), 32B storage], axis, data=256b) → stream `s_axis_adc`
//   param `wave_out` (out, stream [32b, 1 field(s), 4B storage], axis, data=32b) → stream `wave_out`
//   control: ap_ctrl on axilite_subordinate (M14 stub: direct ports)

(* DONT_TOUCH = "TRUE" *)
reg scope_reset_n_q = 1'd0;
reg bank2_reset_ready_q = 1'd0;
reg [9:0] bank2_reset_cycle_q = 10'd0;
reg bank6_reset_ready_q = 1'd0;
reg [9:0] bank6_reset_cycle_q = 10'd0;
reg bank10_reset_ready_q = 1'd0;
reg [9:0] bank10_reset_cycle_q = 10'd0;
reg bank14_reset_ready_q = 1'd0;
reg [9:0] bank14_reset_cycle_q = 10'd0;
reg bank18_reset_ready_q = 1'd0;
reg [9:0] bank18_reset_cycle_q = 10'd0;
reg bank22_reset_ready_q = 1'd0;
reg [9:0] bank22_reset_cycle_q = 10'd0;
reg bank26_reset_ready_q = 1'd0;
reg [9:0] bank26_reset_cycle_q = 10'd0;
reg bank30_reset_ready_q = 1'd0;
reg [9:0] bank30_reset_cycle_q = 10'd0;
reg blk1000001_r0_token_q = 1'd0;
reg launch_seen_q = 1'd0;
reg blk1000002_r0_token_q = 1'd0;
reg blk1000003_r0_token_q = 1'd0;
reg blk1000004_r0_first_q = 1'd1;
reg blk1000004_r0_token_q = 1'd0;
reg blk1000005_r0_token_q = 1'd0;
reg blk1000006_r0_token_q = 1'd0;
reg blk1000007_r0_token_q = 1'd0;
reg blk1000008_r0_token_q = 1'd0;
reg blk1000009_r0_first_q = 1'd1;
reg blk1000009_r0_token_q = 1'd0;
reg [1:0] input_home_p0_count = 2'd0;
reg [31:0] input_home_p0_f0_r0 = 32'd0;
reg [31:0] input_home_p0_f0_r1 = 32'd0;
reg [31:0] input_home_p0_f1_r0 = 32'd0;
reg [31:0] input_home_p0_f1_r1 = 32'd0;
reg endpoint0_ready_q = 1'd0;
reg [1:0] input_home_p1_count = 2'd0;
reg [31:0] input_home_p1_f0_r0 = 32'd0;
reg [31:0] input_home_p1_f0_r1 = 32'd0;
reg [31:0] input_home_p1_f1_r0 = 32'd0;
reg [31:0] input_home_p1_f1_r1 = 32'd0;
reg [31:0] input_home_p1_f2_r0 = 32'd0;
reg [31:0] input_home_p1_f2_r1 = 32'd0;
reg [31:0] input_home_p1_f3_r0 = 32'd0;
reg [31:0] input_home_p1_f3_r1 = 32'd0;
reg [31:0] input_home_p1_f4_r0 = 32'd0;
reg [31:0] input_home_p1_f4_r1 = 32'd0;
reg [31:0] input_home_p1_f5_r0 = 32'd0;
reg [31:0] input_home_p1_f5_r1 = 32'd0;
reg [31:0] input_home_p1_f6_r0 = 32'd0;
reg [31:0] input_home_p1_f6_r1 = 32'd0;
reg [31:0] input_home_p1_f7_r0 = 32'd0;
reg [31:0] input_home_p1_f7_r1 = 32'd0;
reg endpoint1_ready_q = 1'd0;
reg [1:0] scalar_stage_r0 = 2'd0;
reg operator0_body_slot0_live_q = 1'd0;
reg [1:0] operator0_body_slot0_age_q = 2'd0;
reg operator0_r0_complete_q = 1'd0;
wire bank2_reset_p0_en = (scope_reset_n_q & ($unsigned(bank2_reset_cycle_q) < $unsigned(10'd512)));
wire [8:0] bank2_reset_p0_addr = bank2_reset_cycle_q;
wire bank6_reset_p0_en = (scope_reset_n_q & ($unsigned(bank6_reset_cycle_q) < $unsigned(10'd512)));
wire [8:0] bank6_reset_p0_addr = bank6_reset_cycle_q;
wire bank10_reset_p0_en = (scope_reset_n_q & ($unsigned(bank10_reset_cycle_q) < $unsigned(10'd512)));
wire [8:0] bank10_reset_p0_addr = bank10_reset_cycle_q;
wire bank14_reset_p0_en = (scope_reset_n_q & ($unsigned(bank14_reset_cycle_q) < $unsigned(10'd512)));
wire [8:0] bank14_reset_p0_addr = bank14_reset_cycle_q;
wire bank18_reset_p0_en = (scope_reset_n_q & ($unsigned(bank18_reset_cycle_q) < $unsigned(10'd512)));
wire [8:0] bank18_reset_p0_addr = bank18_reset_cycle_q;
wire bank22_reset_p0_en = (scope_reset_n_q & ($unsigned(bank22_reset_cycle_q) < $unsigned(10'd512)));
wire [8:0] bank22_reset_p0_addr = bank22_reset_cycle_q;
wire bank26_reset_p0_en = (scope_reset_n_q & ($unsigned(bank26_reset_cycle_q) < $unsigned(10'd512)));
wire [8:0] bank26_reset_p0_addr = bank26_reset_cycle_q;
wire bank30_reset_p0_en = (scope_reset_n_q & ($unsigned(bank30_reset_cycle_q) < $unsigned(10'd512)));
wire [8:0] bank30_reset_p0_addr = bank30_reset_cycle_q;
wire blk1000001_r0_live = blk1000001_r0_token_q;
wire blk1000002_r0_live = blk1000002_r0_token_q;
wire blk1000002_r0_c0_active = (blk1000002_r0_live & (!(|scalar_stage_r0)));
wire blk1000002_r0_c1_active = (blk1000002_r0_live & ($unsigned({{62{1'b0}}, scalar_stage_r0}) == $unsigned(64'd1)));
wire blk1000002_r0_c2_active = (blk1000002_r0_live & ($unsigned({{62{1'b0}}, scalar_stage_r0}) == $unsigned(64'd2)));
wire blk1000002_r0_c3_active = (blk1000002_r0_live & ($unsigned({{62{1'b0}}, scalar_stage_r0}) == $unsigned(64'd3)));
wire blk1000002_r0_c4_active = (blk1000002_r0_live & ($unsigned({{62{1'b0}}, scalar_stage_r0}) == $unsigned(64'd4)));
wire blk1000002_r0_c0_commit;
wire blk1000002_r0_c1_commit;
wire [4:0] blk1000002_commit = {blk1000002_r0_c4_active, blk1000002_r0_c3_active, blk1000002_r0_c2_active, blk1000002_r0_c1_commit, blk1000002_r0_c0_commit};
wire [2:0] direct_out_b1000002_c0_s0_use_e0_exclude_c0_s0;
wire direct_out_b1000002_c0_s1_use_e0_exclude_c0_s1 = (!(|{{29{1'b0}}, direct_out_b1000002_c0_s0_use_e0_exclude_c0_s0}));
wire [15:0] direct_out_b1000002_c1_s1_use_e1_exclude_c1_s1;
wire direct_out_b1000002_c1_s2_use_e1_exclude_c1_s2 = ($unsigned(32'd64) < $unsigned({{16{1'b0}}, direct_out_b1000002_c1_s1_use_e1_exclude_c1_s1}));
wire [15:0] direct_out_b1000002_c1_s3_use_e1_exclude_c1_s3 = (direct_out_b1000002_c1_s2_use_e1_exclude_c1_s2 ? direct_out_b1000002_c1_s1_use_e1_exclude_c1_s1 : 16'd64);
wire direct_out_b1000002_c1_s4_use_e1_exclude_c1_s4 = ($unsigned({{16{1'b0}}, direct_out_b1000002_c1_s3_use_e1_exclude_c1_s3}) < $unsigned(32'd8192));
wire [13:0] direct_out_b1000002_c1_s5_use_e1_exclude_c1_s5 = (direct_out_b1000002_c1_s4_use_e1_exclude_c1_s4 ? direct_out_b1000002_c1_s3_use_e1_exclude_c1_s3[13:0] : 14'd8192);
wire [1:0] captured_output_b2_child0_out0_e3_w2;
wire direct_out_b1000002_c3_s0_use_e3_exclude_c3_s0 = ($unsigned({{30{1'b0}}, captured_output_b2_child0_out0_e3_w2}) == $unsigned(32'd3));
wire blk1000002_c3_branch_use_e3;
wire blk1000003_r0_live = blk1000003_r0_token_q;
wire [1:0] blk1000003_commit = {1'd0, blk1000003_r0_live};
wire [19:0] direct_out_b1000003_c0_s0_use_e0_exclude_c0_s0;
wire [19:0] direct_out_b1000003_c0_s1_use_e0_exclude_c0_s1 = (direct_out_b1000003_c0_s0_use_e0_exclude_c0_s0 & 20'd1048560);
wire [16:0] direct_out_b1000003_c0_s2_use_e0_exclude_c0_s2;
wire [19:0] direct_out_b1000003_c0_s3_use_e0_exclude_c0_s3;
wire [19:0] direct_out_b1000003_c0_s4_use_e0_exclude_c0_s4 = (direct_out_b1000003_c0_s3_use_e0_exclude_c0_s3 - {{3{(($signed(direct_out_b1000003_c0_s2_use_e0_exclude_c0_s2) < 17'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c0_s2_use_e0_exclude_c0_s2});
wire [15:0] direct_out_b1000003_c0_s5_use_e0_exclude_c0_s5 = (direct_out_b1000003_c0_s4_use_e0_exclude_c0_s4 >> 4);
wire direct_out_b1000003_c0_s6_use_e0_exclude_c0_s6 = ($unsigned({{15{(($signed(direct_out_b1000003_c0_s2_use_e0_exclude_c0_s2) < 17'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c0_s2_use_e0_exclude_c0_s2}) < $unsigned({{12{1'b0}}, direct_out_b1000003_c0_s3_use_e0_exclude_c0_s3}));
wire [19:0] direct_out_b1000003_c0_s8_use_e0_exclude_c0_s8;
wire [15:0] direct_out_b1000003_c0_s9_use_e0_exclude_c0_s9 = (direct_out_b1000003_c0_s6_use_e0_exclude_c0_s6 ? direct_out_b1000003_c0_s5_use_e0_exclude_c0_s5 : 16'd0);
wire [15:0] direct_out_b1000003_c0_s10_use_e0_exclude_c0_s10 = (direct_out_b1000003_c0_s8_use_e0_exclude_c0_s8 >> 4);
wire [31:0] direct_out_b1000003_c0_s18_use_e0_exclude_c0_s18;
wire [15:0] direct_out_b1000003_c0_s19_use_e0_exclude_c0_s19 = $unsigned($signed(direct_out_b1000003_c0_s18_use_e0_exclude_c0_s18) >>> 16);
wire blk1000004_r0_live = blk1000004_r0_token_q;
wire blk1000004_r0_c0_commit;
wire [1:0] blk1000004_commit = {1'd0, blk1000004_r0_c0_commit};
wire [15:0] initial_r4119_read;
wire [15:0] direct_out_b1000004_c0_s0_use_e0_exclude_c0_s0 = (initial_r4119_read + 16'd1);
wire direct_out_b1000004_c0_s1_use_e0_exclude_c0_s1 = (!(|{{16{1'b0}}, initial_r4119_read}));
wire [16:0] direct_out_b1000004_c0_s2_use_e0_exclude_c0_s2 = (direct_out_b1000004_c0_s1_use_e0_exclude_c0_s1 ? 17'd65534 : 17'd131071);
wire direct_out_b1000004_c0_s3_use_e0_exclude_c0_s3;
wire initial_r4115_read;
wire direct_out_b1000004_c0_s4_use_e0_exclude_c0_s4 = (!initial_r4115_read);
wire direct_out_b1000004_c0_s6_use_e0_exclude_c0_s6;
wire direct_out_b1000004_c0_s7_use_e0_exclude_c0_s7;
wire [8:0] initial_r4118_read;
wire [8:0] direct_out_b1000004_c0_s8_use_e0_exclude_c0_s8 = (initial_r4118_read + 9'd1);
wire direct_out_b1000004_c0_s9_use_e0_exclude_c0_s9 = ($unsigned({{23{1'b0}}, initial_r4118_read}) == $unsigned(32'd511));
wire [8:0] direct_out_b1000004_c0_s10_use_e0_exclude_c0_s10 = (direct_out_b1000004_c0_s9_use_e0_exclude_c0_s9 ? 9'd0 : direct_out_b1000004_c0_s8_use_e0_exclude_c0_s8);
wire direct_out_b1000004_c0_s35_use_e0_exclude_c0_s35;
wire direct_out_b1000004_c0_s36_use_e0_exclude_c0_s36;
wire direct_out_b1000004_c0_s37_use_e0_exclude_c0_s37;
wire direct_out_b1000004_c0_s38_use_e0_exclude_c0_s38;
wire direct_out_b1000004_c0_s39_use_e0_exclude_c0_s39;
wire direct_out_b1000004_c0_s40_use_e0_exclude_c0_s40;
wire direct_out_b1000004_c0_s41_use_e0_exclude_c0_s41;
wire direct_out_b1000004_c0_s42_use_e0_exclude_c0_s42;
wire direct_out_b1000004_c0_s43_use_e0_exclude_c0_s43;
wire [1:0] direct_out_b1000004_c0_s44_use_e0_exclude_c0_s44 = (direct_out_b1000004_c0_s35_use_e0_exclude_c0_s35 ? 2'd0 : 2'd2);
wire direct_out_b1000004_c0_s45_use_e0_exclude_c0_s45;
wire [1:0] direct_out_b1000004_c0_s46_use_e0_exclude_c0_s46 = (direct_out_b1000004_c0_s36_use_e0_exclude_c0_s36 ? 2'd0 : 2'd2);
wire [1:0] direct_out_b1000004_c0_s47_use_e0_exclude_c0_s47 = (direct_out_b1000004_c0_s46_use_e0_exclude_c0_s46 | {{1{1'b0}}, direct_out_b1000004_c0_s45_use_e0_exclude_c0_s45});
wire [3:0] direct_out_b1000004_c0_s48_use_e0_exclude_c0_s48 = ({{2{1'b0}}, direct_out_b1000004_c0_s47_use_e0_exclude_c0_s47} << 2);
wire direct_out_b1000004_c0_s49_use_e0_exclude_c0_s49;
wire [1:0] direct_out_b1000004_c0_s50_use_e0_exclude_c0_s50 = (direct_out_b1000004_c0_s37_use_e0_exclude_c0_s37 ? 2'd0 : 2'd2);
wire [1:0] direct_out_b1000004_c0_s51_use_e0_exclude_c0_s51 = (direct_out_b1000004_c0_s50_use_e0_exclude_c0_s50 | {{1{1'b0}}, direct_out_b1000004_c0_s49_use_e0_exclude_c0_s49});
wire [5:0] direct_out_b1000004_c0_s52_use_e0_exclude_c0_s52 = ({{4{1'b0}}, direct_out_b1000004_c0_s51_use_e0_exclude_c0_s51} << 4);
wire direct_out_b1000004_c0_s53_use_e0_exclude_c0_s53;
wire [1:0] direct_out_b1000004_c0_s54_use_e0_exclude_c0_s54 = (direct_out_b1000004_c0_s38_use_e0_exclude_c0_s38 ? 2'd0 : 2'd2);
wire [1:0] direct_out_b1000004_c0_s55_use_e0_exclude_c0_s55 = (direct_out_b1000004_c0_s54_use_e0_exclude_c0_s54 | {{1{1'b0}}, direct_out_b1000004_c0_s53_use_e0_exclude_c0_s53});
wire [7:0] direct_out_b1000004_c0_s56_use_e0_exclude_c0_s56 = ({{6{1'b0}}, direct_out_b1000004_c0_s55_use_e0_exclude_c0_s55} << 6);
wire direct_out_b1000004_c0_s57_use_e0_exclude_c0_s57;
wire [1:0] direct_out_b1000004_c0_s58_use_e0_exclude_c0_s58 = (direct_out_b1000004_c0_s39_use_e0_exclude_c0_s39 ? 2'd0 : 2'd2);
wire [1:0] direct_out_b1000004_c0_s59_use_e0_exclude_c0_s59 = (direct_out_b1000004_c0_s58_use_e0_exclude_c0_s58 | {{1{1'b0}}, direct_out_b1000004_c0_s57_use_e0_exclude_c0_s57});
wire [9:0] direct_out_b1000004_c0_s60_use_e0_exclude_c0_s60 = ({{8{1'b0}}, direct_out_b1000004_c0_s59_use_e0_exclude_c0_s59} << 8);
wire direct_out_b1000004_c0_s61_use_e0_exclude_c0_s61;
wire [1:0] direct_out_b1000004_c0_s62_use_e0_exclude_c0_s62 = (direct_out_b1000004_c0_s40_use_e0_exclude_c0_s40 ? 2'd0 : 2'd2);
wire [1:0] direct_out_b1000004_c0_s63_use_e0_exclude_c0_s63 = (direct_out_b1000004_c0_s62_use_e0_exclude_c0_s62 | {{1{1'b0}}, direct_out_b1000004_c0_s61_use_e0_exclude_c0_s61});
wire [11:0] direct_out_b1000004_c0_s64_use_e0_exclude_c0_s64 = ({{10{1'b0}}, direct_out_b1000004_c0_s63_use_e0_exclude_c0_s63} << 10);
wire direct_out_b1000004_c0_s65_use_e0_exclude_c0_s65;
wire [1:0] direct_out_b1000004_c0_s66_use_e0_exclude_c0_s66 = (direct_out_b1000004_c0_s41_use_e0_exclude_c0_s41 ? 2'd0 : 2'd2);
wire [1:0] direct_out_b1000004_c0_s67_use_e0_exclude_c0_s67 = (direct_out_b1000004_c0_s66_use_e0_exclude_c0_s66 | {{1{1'b0}}, direct_out_b1000004_c0_s65_use_e0_exclude_c0_s65});
wire [13:0] direct_out_b1000004_c0_s68_use_e0_exclude_c0_s68 = ({{12{1'b0}}, direct_out_b1000004_c0_s67_use_e0_exclude_c0_s67} << 12);
wire direct_out_b1000004_c0_s69_use_e0_exclude_c0_s69;
wire [1:0] direct_out_b1000004_c0_s70_use_e0_exclude_c0_s70 = (direct_out_b1000004_c0_s42_use_e0_exclude_c0_s42 ? 2'd0 : 2'd2);
wire [1:0] direct_out_b1000004_c0_s71_use_e0_exclude_c0_s71 = (direct_out_b1000004_c0_s70_use_e0_exclude_c0_s70 | {{1{1'b0}}, direct_out_b1000004_c0_s69_use_e0_exclude_c0_s69});
wire [15:0] direct_out_b1000004_c0_s72_use_e0_exclude_c0_s72 = ({{14{1'b0}}, direct_out_b1000004_c0_s71_use_e0_exclude_c0_s71} << 14);
wire [13:0] direct_out_b1000004_c0_s73_use_e0_exclude_c0_s73 = (direct_out_b1000004_c0_s68_use_e0_exclude_c0_s68 | {{2{1'b0}}, direct_out_b1000004_c0_s64_use_e0_exclude_c0_s64});
wire [15:0] direct_out_b1000004_c0_s74_use_e0_exclude_c0_s74 = (direct_out_b1000004_c0_s72_use_e0_exclude_c0_s72 | {{12{1'b0}}, direct_out_b1000004_c0_s48_use_e0_exclude_c0_s48});
wire [15:0] direct_out_b1000004_c0_s75_use_e0_exclude_c0_s75 = ({{2{1'b0}}, direct_out_b1000004_c0_s73_use_e0_exclude_c0_s73} | direct_out_b1000004_c0_s74_use_e0_exclude_c0_s74);
wire [1:0] direct_out_b1000004_c0_s76_use_e0_exclude_c0_s76 = (direct_out_b1000004_c0_s44_use_e0_exclude_c0_s44 | {{1{1'b0}}, direct_out_b1000004_c0_s43_use_e0_exclude_c0_s43});
wire [9:0] direct_out_b1000004_c0_s77_use_e0_exclude_c0_s77 = ({{2{1'b0}}, direct_out_b1000004_c0_s56_use_e0_exclude_c0_s56} | direct_out_b1000004_c0_s60_use_e0_exclude_c0_s60);
wire [9:0] direct_out_b1000004_c0_s78_use_e0_exclude_c0_s78 = ({{4{1'b0}}, direct_out_b1000004_c0_s52_use_e0_exclude_c0_s52} | direct_out_b1000004_c0_s77_use_e0_exclude_c0_s77);
wire [9:0] direct_out_b1000004_c0_s79_use_e0_exclude_c0_s79 = ({{8{1'b0}}, direct_out_b1000004_c0_s76_use_e0_exclude_c0_s76} | direct_out_b1000004_c0_s78_use_e0_exclude_c0_s78);
wire [15:0] direct_out_b1000004_c0_s80_use_e0_exclude_c0_s80 = (direct_out_b1000004_c0_s75_use_e0_exclude_c0_s75 | {{6{1'b0}}, direct_out_b1000004_c0_s79_use_e0_exclude_c0_s79});
wire [16:0] direct_out_b1000004_c0_s81_use_e0_exclude_c0_s81 = ({{1{1'b0}}, direct_out_b1000004_c0_s80_use_e0_exclude_c0_s80} << 1);
wire initial_r4114_read;
wire [16:0] direct_out_b1000004_c0_s82_use_e0_exclude_c0_s82 = (direct_out_b1000004_c0_s81_use_e0_exclude_c0_s81 | {{16{1'b0}}, initial_r4114_read});
wire [17:0] direct_out_b1000004_c0_s83_use_e0_exclude_c0_s83 = ({{1{1'b0}}, direct_out_b1000004_c0_s82_use_e0_exclude_c0_s82} ^ 18'd262143);
wire [15:0] direct_out_b1000004_c0_s84_use_e0_exclude_c0_s84 = (direct_out_b1000004_c0_s80_use_e0_exclude_c0_s80 ^ 16'd65535);
wire [15:0] direct_out_b1000004_c0_s85_use_e0_exclude_c0_s85 = (direct_out_b1000004_c0_s80_use_e0_exclude_c0_s80 & direct_out_b1000004_c0_s83_use_e0_exclude_c0_s83[15:0]);
wire [15:0] direct_out_b1000004_c0_s87_use_e0_exclude_c0_s87 = (direct_out_b1000004_c0_s82_use_e0_exclude_c0_s82[15:0] & direct_out_b1000004_c0_s84_use_e0_exclude_c0_s84);
wire [15:0] direct_out_b1000004_c0_s88_use_e0_exclude_c0_s88 = (direct_out_b1000004_c0_s85_use_e0_exclude_c0_s85 | direct_out_b1000004_c0_s87_use_e0_exclude_c0_s87);
wire [15:0] direct_out_b1000004_c0_s90_use_e0_exclude_c0_s90;
wire [15:0] direct_out_b1000004_c0_s91_use_e0_exclude_c0_s91 = (direct_out_b1000004_c0_s90_use_e0_exclude_c0_s90 & direct_out_b1000004_c0_s2_use_e0_exclude_c0_s2[15:0]);
wire direct_out_b1000004_c0_s92_use_e0_exclude_c0_s92 = (|{{16{1'b0}}, direct_out_b1000004_c0_s91_use_e0_exclude_c0_s91});
wire direct_out_b1000004_c0_s93_use_e0_exclude_c0_s93 = (direct_out_b1000004_c0_s3_use_e0_exclude_c0_s3 & direct_out_b1000004_c0_s92_use_e0_exclude_c0_s92);
wire direct_out_b1000004_c0_s94_use_e0_exclude_c0_s94 = (direct_out_b1000004_c0_s6_use_e0_exclude_c0_s6 & direct_out_b1000004_c0_s93_use_e0_exclude_c0_s93);
wire direct_out_b1000004_c0_s95_use_e0_exclude_c0_s95 = (direct_out_b1000004_c0_s80_use_e0_exclude_c0_s80 >> 15);
wire direct_out_b1000004_c0_s97_use_e0_exclude_c0_s97 = (direct_out_b1000004_c0_s7_use_e0_exclude_c0_s7 & direct_out_b1000004_c0_s94_use_e0_exclude_c0_s94);
wire [15:0] initial_r4117_read;
wire [15:0] direct_out_b1000004_c0_s98_use_e0_exclude_c0_s98 = (direct_out_b1000004_c0_s97_use_e0_exclude_c0_s97 ? direct_out_b1000004_c0_s91_use_e0_exclude_c0_s91 : initial_r4117_read);
wire [15:0] initial_r4116_read;
wire [15:0] direct_out_b1000004_c0_s99_use_e0_exclude_c0_s99 = (direct_out_b1000004_c0_s97_use_e0_exclude_c0_s97 ? initial_r4119_read : initial_r4116_read);
wire direct_out_b1000004_c0_s100_use_e0_exclude_c0_s100 = (direct_out_b1000004_c0_s97_use_e0_exclude_c0_s97 | initial_r4115_read);
wire blk1000004_c0_branch_use_e0;
wire blk1000005_r0_live = blk1000005_r0_token_q;
wire blk1000006_r0_live = blk1000006_r0_token_q;
wire [12:0] direct_out_b1000006_c0_s0_use_e0_exclude_c0_s0;
wire direct_out_b1000006_c0_s1_use_e0_exclude_c0_s1 = (!(|{{19{1'b0}}, direct_out_b1000006_c0_s0_use_e0_exclude_c0_s0}));
wire [17:0] direct_out_b1000006_c0_s2_use_e0_exclude_c0_s2 = (direct_out_b1000006_c0_s1_use_e0_exclude_c0_s1 ? 18'd131072 : 18'd196608);
wire [18:0] direct_out_b1000006_c0_s3_use_e0_exclude_c0_s3;
wire [19:0] phi_resize_b6_r4129_to_b8_e0_use_e0 = {{1{1'b0}}, direct_out_b1000006_c0_s3_use_e0_exclude_c0_s3};
wire blk1000007_r0_live = blk1000007_r0_token_q;
wire blk1000007_r0_c0_active = (blk1000007_r0_live & (!scalar_stage_r0[0]));
wire blk1000007_r0_c1_active = (blk1000007_r0_live & ($unsigned({{63{1'b0}}, scalar_stage_r0[0]}) == $unsigned(64'd1)));
wire blk1000007_r0_c2_active = (blk1000007_r0_live & ($unsigned({{63{1'b0}}, scalar_stage_r0[0]}) == $unsigned(64'd2)));
wire [2:0] blk1000007_commit = {blk1000007_r0_c2_active, blk1000007_r0_c1_active, blk1000007_r0_c0_active};
wire [16:0] direct_out_b1000007_c0_s0_use_e0_exclude_c0_s0;
wire [15:0] direct_out_b1000007_c0_s1_use_e0_exclude_c0_s1;
wire [15:0] direct_out_b1000007_c0_s2_use_e0_exclude_c0_s2 = (direct_out_b1000007_c0_s1_use_e0_exclude_c0_s1 & direct_out_b1000007_c0_s0_use_e0_exclude_c0_s0[15:0]);
wire [14:0] direct_out_b1000007_c0_s3_use_e0_exclude_c0_s3 = (direct_out_b1000007_c0_s2_use_e0_exclude_c0_s2 >> 1);
wire [14:0] direct_out_b1000007_c0_s4_use_e0_exclude_c0_s4 = (direct_out_b1000007_c0_s3_use_e0_exclude_c0_s3 & 15'd21845);
wire [14:0] direct_out_b1000007_c0_s5_use_e0_exclude_c0_s5 = (direct_out_b1000007_c0_s2_use_e0_exclude_c0_s2[14:0] & 15'd21845);
wire [15:0] direct_out_b1000007_c0_s6_use_e0_exclude_c0_s6 = ({{1{1'b0}}, direct_out_b1000007_c0_s4_use_e0_exclude_c0_s4} + {{1{1'b0}}, direct_out_b1000007_c0_s5_use_e0_exclude_c0_s5});
wire [13:0] direct_out_b1000007_c0_s7_use_e0_exclude_c0_s7 = (direct_out_b1000007_c0_s6_use_e0_exclude_c0_s6 >> 2);
wire [13:0] direct_out_b1000007_c0_s8_use_e0_exclude_c0_s8 = (direct_out_b1000007_c0_s7_use_e0_exclude_c0_s7 & 14'd13107);
wire [13:0] direct_out_b1000007_c0_s9_use_e0_exclude_c0_s9 = (direct_out_b1000007_c0_s6_use_e0_exclude_c0_s6[13:0] & 14'd13107);
wire [14:0] direct_out_b1000007_c0_s10_use_e0_exclude_c0_s10 = ({{1{1'b0}}, direct_out_b1000007_c0_s8_use_e0_exclude_c0_s8} + {{1{1'b0}}, direct_out_b1000007_c0_s9_use_e0_exclude_c0_s9});
wire [10:0] direct_out_b1000007_c0_s11_use_e0_exclude_c0_s11 = (direct_out_b1000007_c0_s10_use_e0_exclude_c0_s10 >> 4);
wire [10:0] direct_out_b1000007_c0_s12_use_e0_exclude_c0_s12 = (direct_out_b1000007_c0_s11_use_e0_exclude_c0_s11 & 11'd1799);
wire [10:0] direct_out_b1000007_c0_s13_use_e0_exclude_c0_s13 = (direct_out_b1000007_c0_s10_use_e0_exclude_c0_s10[10:0] & 11'd1799);
wire [11:0] direct_out_b1000007_c0_s14_use_e0_exclude_c0_s14 = ({{1{1'b0}}, direct_out_b1000007_c0_s12_use_e0_exclude_c0_s12} + {{1{1'b0}}, direct_out_b1000007_c0_s13_use_e0_exclude_c0_s13});
wire [3:0] direct_out_b1000007_c0_s15_use_e0_exclude_c0_s15 = (direct_out_b1000007_c0_s14_use_e0_exclude_c0_s14 >> 8);
wire [3:0] direct_out_b1000007_c0_s17_use_e0_exclude_c0_s17 = direct_out_b1000007_c0_s14_use_e0_exclude_c0_s14[3:0];
wire [4:0] direct_out_b1000007_c0_s18_use_e0_exclude_c0_s18 = ({{1{1'b0}}, direct_out_b1000007_c0_s15_use_e0_exclude_c0_s15} + {{1{1'b0}}, direct_out_b1000007_c0_s17_use_e0_exclude_c0_s17});
wire blk1000008_r0_live = blk1000008_r0_token_q;
wire blk1000008_r0_c0_active = (blk1000008_r0_live & (!(|scalar_stage_r0)));
wire blk1000008_r0_c1_active = (blk1000008_r0_live & ($unsigned({{62{1'b0}}, scalar_stage_r0}) == $unsigned(64'd1)));
wire blk1000008_r0_c2_active = (blk1000008_r0_live & ($unsigned({{62{1'b0}}, scalar_stage_r0}) == $unsigned(64'd2)));
wire blk1000008_r0_c3_active = (blk1000008_r0_live & ($unsigned({{62{1'b0}}, scalar_stage_r0}) == $unsigned(64'd3)));
wire blk1000008_r0_c4_active = (blk1000008_r0_live & ($unsigned({{62{1'b0}}, scalar_stage_r0}) == $unsigned(64'd4)));
wire blk1000008_r0_c0_commit = (blk1000008_r0_c0_active & stream_pin_endpoint2_available);
wire blk1000008_r0_c1_commit = (blk1000008_r0_c1_active & stream_pin_endpoint2_available);
wire blk1000008_r0_c2_commit = (blk1000008_r0_c2_active & stream_pin_endpoint2_available);
wire blk1000008_r0_c3_commit = (blk1000008_r0_c3_active & stream_pin_endpoint2_available);
wire [4:0] blk1000008_commit = {blk1000008_r0_c4_active, blk1000008_r0_c3_commit, blk1000008_r0_c2_commit, blk1000008_r0_c1_commit, blk1000008_r0_c0_commit};
wire blk1000008_r0_step = ((((blk1000008_r0_live & ((!blk1000008_r0_c0_active) | stream_pin_endpoint2_available)) & ((!blk1000008_r0_c1_active) | stream_pin_endpoint2_available)) & ((!blk1000008_r0_c2_active) | stream_pin_endpoint2_available)) & ((!blk1000008_r0_c3_active) | stream_pin_endpoint2_available));
wire [17:0] direct_out_b1000008_c0_s2_use_e0_exclude_c0_s2;
wire [31:0] direct_out_b1000008_c0_s3_use_e0_exclude_c0_s3 = {{14{1'b0}}, direct_out_b1000008_c0_s2_use_e0_exclude_c0_s2};
wire [20:0] direct_out_b1000008_c0_s4_use_e0_exclude_c0_s4;
wire direct_out_b1000008_c0_s5_use_e0_exclude_c0_s5;
wire [19:0] direct_out_b1000008_c0_s6_use_e0_exclude_c0_s6 = (direct_out_b1000008_c0_s5_use_e0_exclude_c0_s5 ? 20'd0 : direct_out_b1000008_c0_s4_use_e0_exclude_c0_s4[19:0]);
wire [15:0] direct_out_b1000008_c0_s7_use_e0_exclude_c0_s7 = (direct_out_b1000008_c0_s6_use_e0_exclude_c0_s6 >> 4);
wire [8:0] direct_out_b1000008_c0_s8_use_e0_exclude_c0_s8 = direct_out_b1000008_c0_s7_use_e0_exclude_c0_s7[8:0];
wire [3:0] direct_out_b1000008_c0_s9_use_e0_exclude_c0_s9 = direct_out_b1000008_c0_s6_use_e0_exclude_c0_s6[3:0];
wire [31:0] direct_out_b1000008_c0_s10_use_e0_exclude_c0_s10 = {{12{1'b0}}, direct_out_b1000008_c0_s6_use_e0_exclude_c0_s6};
wire blk1000009_r0_live = blk1000009_r0_token_q;
wire blk1000009_r0_c0_commit = (blk1000009_r0_live & stream_pin_endpoint2_available);
wire [1:0] blk1000009_commit = {1'd0, blk1000009_r0_c0_commit};
wire [13:0] initial_r4133_read;
wire [12:0] direct_out_b1000009_c0_s0_use_e0_exclude_c0_s0 = (initial_r4133_read[12:0] + 13'd8191);
wire [1:0] direct_out_b1000009_c0_s1_use_e0_exclude_c0_s1;
wire [2:0] direct_out_b1000009_c0_s2_use_e0_exclude_c0_s2;
wire [3:0] direct_out_b1000009_c0_s3_use_e0_exclude_c0_s3;
wire direct_out_b1000009_c0_s4_use_e0_exclude_c0_s4 = (!(|{{30{1'b0}}, direct_out_b1000009_c0_s1_use_e0_exclude_c0_s1}));
wire direct_out_b1000009_c0_s5_use_e0_exclude_c0_s5 = (!(|{{29{1'b0}}, direct_out_b1000009_c0_s2_use_e0_exclude_c0_s2}));
wire direct_out_b1000009_c0_s6_use_e0_exclude_c0_s6 = (!(|{{28{1'b0}}, direct_out_b1000009_c0_s3_use_e0_exclude_c0_s3}));
wire [8:0] direct_out_b1000009_c0_s7_use_e0_exclude_c0_s7;
wire direct_out_b1000009_c0_s8_use_e0_exclude_c0_s8;
wire [8:0] direct_out_b1000009_c0_s9_use_e0_exclude_c0_s9 = (direct_out_b1000009_c0_s8_use_e0_exclude_c0_s8 ? 9'd0 : direct_out_b1000009_c0_s7_use_e0_exclude_c0_s7);
wire direct_out_b1000009_c0_s10_use_e0_exclude_c0_s10;
wire [3:0] direct_out_b1000009_c0_s12_use_e0_exclude_c0_s12;
wire [3:0] direct_out_b1000009_c0_s13_use_e0_exclude_c0_s13 = (direct_out_b1000009_c0_s10_use_e0_exclude_c0_s10 ? 4'd0 : direct_out_b1000009_c0_s12_use_e0_exclude_c0_s12);
wire direct_out_b1000009_c0_s14_use_e0_exclude_c0_s14;
wire [31:0] direct_out_b1000009_c0_s17_use_e0_exclude_c0_s17;
wire [31:0] direct_out_b1000009_c0_s20_use_e0_exclude_c0_s20;
wire [31:0] direct_out_b1000009_c0_s21_use_e0_exclude_c0_s21 = (direct_out_b1000009_c0_s5_use_e0_exclude_c0_s5 ? direct_out_b1000009_c0_s17_use_e0_exclude_c0_s17 : direct_out_b1000009_c0_s20_use_e0_exclude_c0_s20);
wire [31:0] direct_out_b1000009_c0_s24_use_e0_exclude_c0_s24;
wire [31:0] direct_out_b1000009_c0_s27_use_e0_exclude_c0_s27;
wire [31:0] direct_out_b1000009_c0_s28_use_e0_exclude_c0_s28 = (direct_out_b1000009_c0_s5_use_e0_exclude_c0_s5 ? direct_out_b1000009_c0_s24_use_e0_exclude_c0_s24 : direct_out_b1000009_c0_s27_use_e0_exclude_c0_s27);
wire [31:0] direct_out_b1000009_c0_s29_use_e0_exclude_c0_s29 = (direct_out_b1000009_c0_s6_use_e0_exclude_c0_s6 ? direct_out_b1000009_c0_s21_use_e0_exclude_c0_s21 : direct_out_b1000009_c0_s28_use_e0_exclude_c0_s28);
wire [31:0] direct_out_b1000009_c0_s30_use_e0_exclude_c0_s30 = ({{16{(($signed(direct_out_b1000009_c0_s29_use_e0_exclude_c0_s29[15:0]) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000009_c0_s29_use_e0_exclude_c0_s29[15:0]} << 16);
wire [31:0] direct_out_b1000009_c0_s31_use_e0_exclude_c0_s31 = (direct_out_b1000009_c0_s14_use_e0_exclude_c0_s14 ? direct_out_b1000009_c0_s29_use_e0_exclude_c0_s29 : direct_out_b1000009_c0_s30_use_e0_exclude_c0_s30);
wire [15:0] direct_out_b1000009_c0_s32_use_e0_exclude_c0_s32 = $unsigned($signed(direct_out_b1000009_c0_s31_use_e0_exclude_c0_s31) >>> 16);
wire [31:0] direct_out_b1000009_c0_s33_use_e0_exclude_c0_s33 = {{16{(($signed(direct_out_b1000009_c0_s32_use_e0_exclude_c0_s32) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000009_c0_s32_use_e0_exclude_c0_s32};
wire blk1000009_c0_branch_use_e0 = (!(|{{19{1'b0}}, direct_out_b1000009_c0_s0_use_e0_exclude_c0_s0}));
wire [13:0] phi_resize_b9_r4133_to_b9_e0_use_e0 = {{1{1'b0}}, direct_out_b1000009_c0_s0_use_e0_exclude_c0_s0};
wire blk1000002_r0_take_0 = (blk1000002_r0_c3_active & blk1000002_c3_branch_use_e3);
wire blk1000002_r0_take_1 = (blk1000002_r0_c3_active & (!blk1000002_c3_branch_use_e3));
wire blk1000004_r0_take_0 = (blk1000004_r0_c0_commit & blk1000004_c0_branch_use_e0);
wire blk1000004_r0_take_1 = (blk1000004_r0_c0_commit & (!blk1000004_c0_branch_use_e0));
wire blk1000005_r0_take_0;
wire blk1000009_r0_take_0 = (blk1000009_r0_c0_commit & blk1000009_c0_branch_use_e0);
wire blk1000009_r0_take_1 = (blk1000009_r0_c0_commit & (!blk1000009_c0_branch_use_e0));
wire blk1000002_r0_reset = (blk1000001_r0_live | (blk1000002_r0_take_0 | blk1000002_r0_take_1));
wire blk1000004_r0_first = (blk1000004_r0_first_q | blk1000003_r0_live);
wire blk1000007_r0_reset = (blk1000005_r0_take_0 | blk1000007_r0_c1_active);
wire blk1000008_r0_reset = ((blk1000006_r0_live | blk1000007_r0_c1_active) | blk1000008_r0_c3_commit);
wire blk1000009_r0_first = blk1000009_r0_first_q;
wire input_home_p0_pop = (blk1000002_r0_c0_commit | blk1000002_r0_c1_commit);
wire input_home_p0_present = (|input_home_p0_count);
wire [1:0] input_home_p0_remaining = (input_home_p0_count - {{1{1'b0}}, input_home_p0_pop});
wire [31:0] input_home_p0_head0 = input_home_p0_f0_r0;
wire [31:0] input_home_p0_head1 = input_home_p0_f1_r0;
wire endpoint0_ready = endpoint0_ready_q;
wire endpoint0_valid = (input_home_p0_present | stream_pin_endpoint0_peer);
wire endpoint0_handshake = (stream_pin_endpoint0_peer & endpoint0_ready);
wire input_home_p1_present = (|input_home_p1_count);
wire [1:0] input_home_p1_remaining = (input_home_p1_count - {{1{1'b0}}, blk1000004_r0_c0_commit});
wire [31:0] input_home_p1_head0 = input_home_p1_f0_r0;
wire [31:0] input_home_p1_head1 = input_home_p1_f1_r0;
wire [31:0] input_home_p1_head2 = input_home_p1_f2_r0;
wire [31:0] input_home_p1_head3 = input_home_p1_f3_r0;
wire [31:0] input_home_p1_head4 = input_home_p1_f4_r0;
wire [31:0] input_home_p1_head5 = input_home_p1_f5_r0;
wire [31:0] input_home_p1_head6 = input_home_p1_f6_r0;
wire [31:0] input_home_p1_head7 = input_home_p1_f7_r0;
wire endpoint1_ready = endpoint1_ready_q;
wire endpoint1_valid = (input_home_p1_present | stream_pin_endpoint1_peer);
wire endpoint1_handshake = (stream_pin_endpoint1_peer & endpoint1_ready);
wire [31:0] stream_payload_b8_c0_p2_r0_f0;
wire [31:0] stream_payload_b8_c1_p2_r0_f0;
wire [31:0] stream_payload_b8_c2_p2_r0_f0;
wire [31:0] stream_payload_b8_c3_p2_r0_f0;
wire [31:0] stream_enqueue_p2_field0 = ((((blk1000008_r0_c0_commit ? stream_payload_b8_c0_p2_r0_f0 : 32'd0) | (blk1000008_r0_c1_commit ? stream_payload_b8_c1_p2_r0_f0 : 32'd0)) | ((blk1000008_r0_c2_commit ? stream_payload_b8_c2_p2_r0_f0 : 32'd0) | (blk1000008_r0_c3_commit ? stream_payload_b8_c3_p2_r0_f0 : 32'd0))) | (blk1000009_r0_c0_commit ? direct_out_b1000009_c0_s33_use_e0_exclude_c0_s33 : 32'd0));
wire endpoint2_quota = ((((blk1000008_r0_c0_active | blk1000008_r0_c1_active) | blk1000008_r0_c2_active) | blk1000008_r0_c3_active) | blk1000009_r0_live);
wire endpoint2_enqueue = ((((blk1000008_r0_c0_commit | blk1000008_r0_c1_commit) | blk1000008_r0_c2_commit) | blk1000008_r0_c3_commit) | blk1000009_r0_c0_commit);
wire operator0_request = (blk1000002_r0_live & blk1000002_commit[2]);
wire operator0_body_slot0_live = (operator0_request | operator0_body_slot0_live_q);
wire [1:0] operator0_body_slot0_age = (operator0_request ? 2'd0 : operator0_body_slot0_age_q);
wire [1:0] operator0_body_slot0_age_saved = operator0_body_slot0_age_q;
wire [31:0] operator0_body_slot0_scalar0_owner0;
wire [31:0] operator0_body_slot0_scalar1_owner0;
wire [13:0] operator0_body_slot0_scalar2_owner0;
wire operator0_body_operator0_event1_s0 = (operator0_body_slot0_live_q & ($unsigned({{62{1'b0}}, operator0_body_slot0_age_saved}) == $unsigned(64'd1)));
wire [31:0] blk1000002_write_1_0_4096_data = input_home_p0_head0[31:0];
wire [31:0] blk1000002_write_1_0_4143_data = input_home_p0_head1[31:0];
wire [31:0] blk1000002_write_1_1_4144_data = input_home_p0_head0[31:0];
wire [31:0] blk1000002_write_1_1_4142_data = input_home_p0_head1[31:0];
wire [31:0] blk1000004_write_1_0_4172_data = input_home_p1_head0[31:0];
wire [31:0] blk1000004_write_1_0_4165_data = input_home_p1_head1[31:0];
wire [31:0] blk1000004_write_1_0_4166_data = input_home_p1_head2[31:0];
wire [31:0] blk1000004_write_1_0_4167_data = input_home_p1_head3[31:0];
wire [31:0] blk1000004_write_1_0_4168_data = input_home_p1_head4[31:0];
wire [31:0] blk1000004_write_1_0_4169_data = input_home_p1_head5[31:0];
wire [31:0] blk1000004_write_1_0_4170_data = input_home_p1_head6[31:0];
wire [31:0] blk1000004_write_1_0_4171_data = input_home_p1_head7[31:0];
// Stationary architectural register homes (one per
// register x invocation context; never per block).
reg [31:0] arch_r4096;
initial arch_r4096 = 0;
reg [1:0] arch_r4100;
initial arch_r4100 = 0;
reg arch_r4101;
initial arch_r4101 = 0;
reg [15:0] arch_r4102;
initial arch_r4102 = 0;
reg [13:0] arch_r4103;
initial arch_r4103 = 0;
reg [15:0] arch_r4104;
initial arch_r4104 = 0;
reg [31:0] arch_r4105;
initial arch_r4105 = 0;
reg [15:0] arch_r4106;
initial arch_r4106 = 0;
reg [15:0] arch_r4107;
initial arch_r4107 = 0;
reg [15:0] arch_r4108;
initial arch_r4108 = 0;
reg arch_r4109;
initial arch_r4109 = 0;
reg [14:0] arch_r4110;
initial arch_r4110 = 0;
reg arch_r4112;
initial arch_r4112 = 0;
reg arch_r4113;
initial arch_r4113 = 0;
reg arch_r4114;
initial arch_r4114 = 0;
reg arch_r4115;
initial arch_r4115 = 0;
reg [15:0] arch_r4116;
initial arch_r4116 = 0;
reg [15:0] arch_r4117;
initial arch_r4117 = 0;
reg [8:0] arch_r4118;
initial arch_r4118 = 0;
reg [15:0] arch_r4119;
initial arch_r4119 = 0;
reg [19:0] arch_r4129;
initial arch_r4129 = 0;
reg [17:0] arch_r4130;
initial arch_r4130 = 0;
reg [13:0] arch_r4133;
initial arch_r4133 = 0;
reg [3:0] arch_r4134;
initial arch_r4134 = 0;
reg [8:0] arch_r4135;
initial arch_r4135 = 0;
reg [31:0] arch_r4142;
initial arch_r4142 = 0;
reg [31:0] arch_r4143;
initial arch_r4143 = 0;
reg [31:0] arch_r4144;
initial arch_r4144 = 0;
reg [31:0] arch_r4165;
initial arch_r4165 = 0;
reg [31:0] arch_r4166;
initial arch_r4166 = 0;
reg [31:0] arch_r4167;
initial arch_r4167 = 0;
reg [31:0] arch_r4168;
initial arch_r4168 = 0;
reg [31:0] arch_r4169;
initial arch_r4169 = 0;
reg [31:0] arch_r4170;
initial arch_r4170 = 0;
reg [31:0] arch_r4171;
initial arch_r4171 = 0;
reg [31:0] arch_r4172;
initial arch_r4172 = 0;
reg [16:0] arch_r4271;
initial arch_r4271 = 0;
reg arch_r4339;
initial arch_r4339 = 0;
wire arch_r4125 = arch_r4115;
wire [15:0] arch_r4124 = arch_r4116;
wire [15:0] arch_r4123 = arch_r4117;

// bank_2 (512 words × 32 bits)
wire bank_2_p0_en;
wire [8:0] bank_2_p0_addr;
wire signed [31:0] bank_2_p0_wdata;
wire bank_2_p1_en;
wire [8:0] bank_2_p1_addr;
wire signed [31:0] bank_2_p1_rdata;
wire signed [31:0] bank_2_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(9), .DEPTH(512), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_2 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_2_p0_en),
    .w_addr(bank_2_p0_addr[8:0]),
    .w_data(bank_2_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_2_p1_en),
    .r_addr(bank_2_p1_addr[8:0]),
    .r_data(bank_2_p1_rdata), .r_data_native(bank_2_p1_rdata_native)
);

// bank_6 (512 words × 32 bits)
wire bank_6_p0_en;
wire [8:0] bank_6_p0_addr;
wire signed [31:0] bank_6_p0_wdata;
wire bank_6_p1_en;
wire [8:0] bank_6_p1_addr;
wire signed [31:0] bank_6_p1_rdata;
wire signed [31:0] bank_6_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(9), .DEPTH(512), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_6 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_6_p0_en),
    .w_addr(bank_6_p0_addr[8:0]),
    .w_data(bank_6_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_6_p1_en),
    .r_addr(bank_6_p1_addr[8:0]),
    .r_data(bank_6_p1_rdata), .r_data_native(bank_6_p1_rdata_native)
);

// bank_10 (512 words × 32 bits)
wire bank_10_p0_en;
wire [8:0] bank_10_p0_addr;
wire signed [31:0] bank_10_p0_wdata;
wire bank_10_p1_en;
wire [8:0] bank_10_p1_addr;
wire signed [31:0] bank_10_p1_rdata;
wire signed [31:0] bank_10_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(9), .DEPTH(512), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_10 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_10_p0_en),
    .w_addr(bank_10_p0_addr[8:0]),
    .w_data(bank_10_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_10_p1_en),
    .r_addr(bank_10_p1_addr[8:0]),
    .r_data(bank_10_p1_rdata), .r_data_native(bank_10_p1_rdata_native)
);

// bank_14 (512 words × 32 bits)
wire bank_14_p0_en;
wire [8:0] bank_14_p0_addr;
wire signed [31:0] bank_14_p0_wdata;
wire bank_14_p1_en;
wire [8:0] bank_14_p1_addr;
wire signed [31:0] bank_14_p1_rdata;
wire signed [31:0] bank_14_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(9), .DEPTH(512), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_14 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_14_p0_en),
    .w_addr(bank_14_p0_addr[8:0]),
    .w_data(bank_14_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_14_p1_en),
    .r_addr(bank_14_p1_addr[8:0]),
    .r_data(bank_14_p1_rdata), .r_data_native(bank_14_p1_rdata_native)
);

// bank_18 (512 words × 32 bits)
wire bank_18_p0_en;
wire [8:0] bank_18_p0_addr;
wire signed [31:0] bank_18_p0_wdata;
wire bank_18_p1_en;
wire [8:0] bank_18_p1_addr;
wire signed [31:0] bank_18_p1_rdata;
wire signed [31:0] bank_18_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(9), .DEPTH(512), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_18 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_18_p0_en),
    .w_addr(bank_18_p0_addr[8:0]),
    .w_data(bank_18_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_18_p1_en),
    .r_addr(bank_18_p1_addr[8:0]),
    .r_data(bank_18_p1_rdata), .r_data_native(bank_18_p1_rdata_native)
);

// bank_22 (512 words × 32 bits)
wire bank_22_p0_en;
wire [8:0] bank_22_p0_addr;
wire signed [31:0] bank_22_p0_wdata;
wire bank_22_p1_en;
wire [8:0] bank_22_p1_addr;
wire signed [31:0] bank_22_p1_rdata;
wire signed [31:0] bank_22_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(9), .DEPTH(512), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_22 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_22_p0_en),
    .w_addr(bank_22_p0_addr[8:0]),
    .w_data(bank_22_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_22_p1_en),
    .r_addr(bank_22_p1_addr[8:0]),
    .r_data(bank_22_p1_rdata), .r_data_native(bank_22_p1_rdata_native)
);

// bank_26 (512 words × 32 bits)
wire bank_26_p0_en;
wire [8:0] bank_26_p0_addr;
wire signed [31:0] bank_26_p0_wdata;
wire bank_26_p1_en;
wire [8:0] bank_26_p1_addr;
wire signed [31:0] bank_26_p1_rdata;
wire signed [31:0] bank_26_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(9), .DEPTH(512), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_26 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_26_p0_en),
    .w_addr(bank_26_p0_addr[8:0]),
    .w_data(bank_26_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_26_p1_en),
    .r_addr(bank_26_p1_addr[8:0]),
    .r_data(bank_26_p1_rdata), .r_data_native(bank_26_p1_rdata_native)
);

// bank_30 (512 words × 32 bits)
wire bank_30_p0_en;
wire [8:0] bank_30_p0_addr;
wire signed [31:0] bank_30_p0_wdata;
wire bank_30_p1_en;
wire [8:0] bank_30_p1_addr;
wire signed [31:0] bank_30_p1_rdata;
wire signed [31:0] bank_30_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(9), .DEPTH(512), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_30 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_30_p0_en),
    .w_addr(bank_30_p0_addr[8:0]),
    .w_data(bank_30_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_30_p1_en),
    .r_addr(bank_30_p1_addr[8:0]),
    .r_data(bank_30_p1_rdata), .r_data_native(bank_30_p1_rdata_native)
);

// Producer-qualified local completion-value registers
reg [4:0] lreg_b1000007_c0_s19_19;
reg [19:0] lreg_b1000007_c0_s20_20;
reg lreg_b1000007_c0_s21_21;
reg [31:0] lreg_b1000008_c0_s3_3;
reg [31:0] lreg_b1000008_c0_s10_10;

wire rr_f2_i0_done;
wire rr_f2_i0_ret;
wire [1:0] rr_f2_i0_out_scalar_0;
wire [15:0] rr_f2_i0_out_scalar_1;
`ifdef SIDERIX_OBSERVE
assign u_rr_f2_i0.siderix_observe = siderix_observe;
assign u_rr_f2_i0.siderix_clock = siderix_clock;
assign u_rr_f2_i0.siderix_transcript = siderix_transcript;
always_comb u_rr_f2_i0.siderix_process = siderix_process;
always_comb u_rr_f2_i0.siderix_input_0 = "";
always_comb u_rr_f2_i0.siderix_input_1 = "";
always_comb u_rr_f2_i0.siderix_input_2 = "";
`endif
assign stream_pin_endpoint0_available = endpoint0_valid;
assign stream_pin_endpoint0_handshake = endpoint0_handshake;
assign stream_pin_endpoint0_consume = endpoint0_handshake;
assign stream_pin_endpoint0_drained = 1'd1;
assign stream_pin_endpoint0_valid = endpoint0_valid;
assign stream_pin_endpoint0_ready = endpoint0_ready;
assign stream_pin_endpoint0_field0 = input_home_p0_head0;
assign stream_pin_endpoint0_field1 = input_home_p0_head1;
assign stream_pin_endpoint1_available = endpoint1_valid;
assign stream_pin_endpoint1_handshake = endpoint1_handshake;
assign stream_pin_endpoint1_consume = endpoint1_handshake;
assign stream_pin_endpoint1_drained = 1'd1;
assign stream_pin_endpoint1_valid = endpoint1_valid;
assign stream_pin_endpoint1_ready = endpoint1_ready;
assign stream_pin_endpoint1_field0 = input_home_p1_head0;
assign stream_pin_endpoint1_field1 = input_home_p1_head1;
assign stream_pin_endpoint1_field2 = input_home_p1_head2;
assign stream_pin_endpoint1_field3 = input_home_p1_head3;
assign stream_pin_endpoint1_field4 = input_home_p1_head4;
assign stream_pin_endpoint1_field5 = input_home_p1_head5;
assign stream_pin_endpoint1_field6 = input_home_p1_head6;
assign stream_pin_endpoint1_field7 = input_home_p1_head7;
assign stream_pin_endpoint2_consume = 1'd0;
assign stream_pin_endpoint2_ready = 1'd0;
assign stream_pin_endpoint2_reserved = 1'd0;
assign stream_pin_endpoint2_quota = endpoint2_quota;
assign stream_pin_endpoint2_enqueue = endpoint2_enqueue;
assign stream_pin_endpoint2_release = 1'd0;
assign stream_pin_endpoint2_publication = 1'd1;
assign stream_pin_endpoint2_field0 = stream_enqueue_p2_field0;
siderix_kernel__siderix_operator_f2_d11 u_rr_f2_i0 (
    .clk(clk),
    .rst_n(rst_n),
    .start(operator0_request),
    .done(rr_f2_i0_done),
    .ret(rr_f2_i0_ret),
    .out_scalar_0(rr_f2_i0_out_scalar_0),
    .out_scalar_1(rr_f2_i0_out_scalar_1),
    .in_param_0(operator0_body_slot0_scalar0_owner0),
    .in_param_1(operator0_body_slot0_scalar1_owner0),
    .in_param_2(operator0_body_slot0_scalar2_owner0)
);
assign blk1000002_r0_c0_commit = (blk1000002_r0_c0_active & input_home_p0_present);
assign blk1000002_r0_c1_commit = (blk1000002_r0_c1_active & input_home_p0_present);
wire blk1000002_r0_step = ((blk1000002_r0_live & ((!blk1000002_r0_c0_active) | input_home_p0_present)) & ((!blk1000002_r0_c1_active) | input_home_p0_present));
assign direct_out_b1000002_c0_s0_use_e0_exclude_c0_s0 = (blk1000002_write_1_0_4096_data[2:0] & 3'd4);
wire [15:0] direct_out_b1000002_c1_s0_use_e1_exclude_c1_s0 = blk1000002_write_1_1_4142_data[15:0];
assign direct_out_b1000002_c1_s1_use_e1_exclude_c1_s1 = blk1000002_write_1_1_4144_data[15:0];
assign captured_output_b2_child0_out0_e3_w2 = (operator0_body_operator0_event1_s0 ? rr_f2_i0_out_scalar_0 : arch_r4100);
assign blk1000002_c3_branch_use_e3 = (!(|{{16{1'b0}}, arch_r4102}));
assign direct_out_b1000003_c0_s0_use_e0_exclude_c0_s0 = (arch_r4143 >> 12);
assign direct_out_b1000003_c0_s2_use_e0_exclude_c0_s2 = ({{3{1'b0}}, arch_r4103} - {{1{1'b0}}, arch_r4104});
assign direct_out_b1000003_c0_s3_use_e0_exclude_c0_s3 = ({{4{1'b0}}, arch_r4102} << 4);
wire direct_out_b1000003_c0_s7_use_e0_exclude_c0_s7 = ($unsigned({{12{1'b0}}, direct_out_b1000003_c0_s1_use_e0_exclude_c0_s1}) < $unsigned({{16{1'b0}}, arch_r4104}));
assign direct_out_b1000003_c0_s8_use_e0_exclude_c0_s8 = (direct_out_b1000003_c0_s7_use_e0_exclude_c0_s7 ? {{4{1'b0}}, arch_r4104} : direct_out_b1000003_c0_s1_use_e0_exclude_c0_s1);
wire direct_out_b1000003_c0_s11_use_e0_exclude_c0_s11 = ($unsigned({{30{1'b0}}, arch_r4100}) != $unsigned(32'd3));
wire [14:0] direct_out_b1000003_c0_s12_use_e0_exclude_c0_s12 = (arch_r4102 >> 1);
wire direct_out_b1000003_c0_s13_use_e0_exclude_c0_s13 = ($unsigned({{30{1'b0}}, arch_r4100}) == $unsigned(32'd1));
wire direct_out_b1000003_c0_s14_use_e0_exclude_c0_s14 = ($unsigned({{30{1'b0}}, arch_r4100}) == $unsigned(32'd2));
assign direct_out_b1000003_c0_s18_use_e0_exclude_c0_s18 = ({{16{arch_r4143[15]}}, arch_r4143[15:0]} << 16);
assign blk1000004_r0_c0_commit = (blk1000004_r0_live & input_home_p1_present);
assign initial_r4119_read = (blk1000004_r0_first ? 16'd0 : arch_r4119);
assign direct_out_b1000004_c0_s3_use_e0_exclude_c0_s3 = (!($unsigned({{16{1'b0}}, arch_r4107}) < $unsigned({{16{1'b0}}, initial_r4119_read})));
assign initial_r4115_read = (blk1000004_r0_first ? 1'd0 : arch_r4115);
wire direct_out_b1000004_c0_s5_use_e0_exclude_c0_s5 = (arch_r4109 & direct_out_b1000004_c0_s4_use_e0_exclude_c0_s4);
assign direct_out_b1000004_c0_s6_use_e0_exclude_c0_s6 = (!($unsigned({{16{1'b0}}, initial_r4119_read}) < $unsigned({{16{1'b0}}, arch_r4108})));
assign direct_out_b1000004_c0_s7_use_e0_exclude_c0_s7 = (arch_r4101 & direct_out_b1000004_c0_s5_use_e0_exclude_c0_s5);
assign initial_r4118_read = (blk1000004_r0_first ? 9'd0 : arch_r4118);
wire [15:0] direct_out_b1000004_c0_s19_use_e0_exclude_c0_s19 = $unsigned($signed(blk1000004_write_1_0_4172_data) >>> 16);
wire [15:0] direct_out_b1000004_c0_s20_use_e0_exclude_c0_s20 = $unsigned($signed(blk1000004_write_1_0_4165_data) >>> 16);
wire [15:0] direct_out_b1000004_c0_s21_use_e0_exclude_c0_s21 = $unsigned($signed(blk1000004_write_1_0_4166_data) >>> 16);
wire [15:0] direct_out_b1000004_c0_s22_use_e0_exclude_c0_s22 = $unsigned($signed(blk1000004_write_1_0_4167_data) >>> 16);
wire [15:0] direct_out_b1000004_c0_s23_use_e0_exclude_c0_s23 = $unsigned($signed(blk1000004_write_1_0_4168_data) >>> 16);
wire [15:0] direct_out_b1000004_c0_s24_use_e0_exclude_c0_s24 = $unsigned($signed(blk1000004_write_1_0_4169_data) >>> 16);
wire [15:0] direct_out_b1000004_c0_s25_use_e0_exclude_c0_s25 = $unsigned($signed(blk1000004_write_1_0_4170_data) >>> 16);
wire [15:0] direct_out_b1000004_c0_s26_use_e0_exclude_c0_s26 = $unsigned($signed(blk1000004_write_1_0_4171_data) >>> 16);
wire [31:0] direct_out_b1000004_c0_s27_use_e0_exclude_c0_s27 = ({{16{blk1000004_write_1_0_4172_data[15]}}, blk1000004_write_1_0_4172_data[15:0]} << 16);
wire [31:0] direct_out_b1000004_c0_s28_use_e0_exclude_c0_s28 = ({{16{blk1000004_write_1_0_4165_data[15]}}, blk1000004_write_1_0_4165_data[15:0]} << 16);
wire [31:0] direct_out_b1000004_c0_s29_use_e0_exclude_c0_s29 = ({{16{blk1000004_write_1_0_4166_data[15]}}, blk1000004_write_1_0_4166_data[15:0]} << 16);
wire [31:0] direct_out_b1000004_c0_s30_use_e0_exclude_c0_s30 = ({{16{blk1000004_write_1_0_4167_data[15]}}, blk1000004_write_1_0_4167_data[15:0]} << 16);
wire [31:0] direct_out_b1000004_c0_s31_use_e0_exclude_c0_s31 = ({{16{blk1000004_write_1_0_4168_data[15]}}, blk1000004_write_1_0_4168_data[15:0]} << 16);
wire [31:0] direct_out_b1000004_c0_s32_use_e0_exclude_c0_s32 = ({{16{blk1000004_write_1_0_4169_data[15]}}, blk1000004_write_1_0_4169_data[15:0]} << 16);
wire [31:0] direct_out_b1000004_c0_s33_use_e0_exclude_c0_s33 = ({{16{blk1000004_write_1_0_4170_data[15]}}, blk1000004_write_1_0_4170_data[15:0]} << 16);
wire [31:0] direct_out_b1000004_c0_s34_use_e0_exclude_c0_s34 = ({{16{blk1000004_write_1_0_4171_data[15]}}, blk1000004_write_1_0_4171_data[15:0]} << 16);
assign direct_out_b1000004_c0_s35_use_e0_exclude_c0_s35 = ($signed({{16{(($signed(direct_out_b1000004_c0_s19_use_e0_exclude_c0_s19) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000004_c0_s19_use_e0_exclude_c0_s19}) < $signed({{16{arch_r4106[15]}}, arch_r4106}));
assign direct_out_b1000004_c0_s36_use_e0_exclude_c0_s36 = ($signed({{16{(($signed(direct_out_b1000004_c0_s20_use_e0_exclude_c0_s20) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000004_c0_s20_use_e0_exclude_c0_s20}) < $signed({{16{arch_r4106[15]}}, arch_r4106}));
assign direct_out_b1000004_c0_s37_use_e0_exclude_c0_s37 = ($signed({{16{(($signed(direct_out_b1000004_c0_s21_use_e0_exclude_c0_s21) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000004_c0_s21_use_e0_exclude_c0_s21}) < $signed({{16{arch_r4106[15]}}, arch_r4106}));
assign direct_out_b1000004_c0_s38_use_e0_exclude_c0_s38 = ($signed({{16{(($signed(direct_out_b1000004_c0_s22_use_e0_exclude_c0_s22) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000004_c0_s22_use_e0_exclude_c0_s22}) < $signed({{16{arch_r4106[15]}}, arch_r4106}));
assign direct_out_b1000004_c0_s39_use_e0_exclude_c0_s39 = ($signed({{16{(($signed(direct_out_b1000004_c0_s23_use_e0_exclude_c0_s23) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000004_c0_s23_use_e0_exclude_c0_s23}) < $signed({{16{arch_r4106[15]}}, arch_r4106}));
assign direct_out_b1000004_c0_s40_use_e0_exclude_c0_s40 = ($signed({{16{(($signed(direct_out_b1000004_c0_s24_use_e0_exclude_c0_s24) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000004_c0_s24_use_e0_exclude_c0_s24}) < $signed({{16{arch_r4106[15]}}, arch_r4106}));
assign direct_out_b1000004_c0_s41_use_e0_exclude_c0_s41 = ($signed({{16{(($signed(direct_out_b1000004_c0_s25_use_e0_exclude_c0_s25) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000004_c0_s25_use_e0_exclude_c0_s25}) < $signed({{16{arch_r4106[15]}}, arch_r4106}));
assign direct_out_b1000004_c0_s42_use_e0_exclude_c0_s42 = ($signed({{16{(($signed(direct_out_b1000004_c0_s26_use_e0_exclude_c0_s26) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000004_c0_s26_use_e0_exclude_c0_s26}) < $signed({{16{arch_r4106[15]}}, arch_r4106}));
assign direct_out_b1000004_c0_s43_use_e0_exclude_c0_s43 = (!($signed(direct_out_b1000004_c0_s27_use_e0_exclude_c0_s27) < $signed(arch_r4105)));
assign direct_out_b1000004_c0_s45_use_e0_exclude_c0_s45 = (!($signed(direct_out_b1000004_c0_s28_use_e0_exclude_c0_s28) < $signed(arch_r4105)));
assign direct_out_b1000004_c0_s49_use_e0_exclude_c0_s49 = (!($signed(direct_out_b1000004_c0_s29_use_e0_exclude_c0_s29) < $signed(arch_r4105)));
assign direct_out_b1000004_c0_s53_use_e0_exclude_c0_s53 = (!($signed(direct_out_b1000004_c0_s30_use_e0_exclude_c0_s30) < $signed(arch_r4105)));
assign direct_out_b1000004_c0_s57_use_e0_exclude_c0_s57 = (!($signed(direct_out_b1000004_c0_s31_use_e0_exclude_c0_s31) < $signed(arch_r4105)));
assign direct_out_b1000004_c0_s61_use_e0_exclude_c0_s61 = (!($signed(direct_out_b1000004_c0_s32_use_e0_exclude_c0_s32) < $signed(arch_r4105)));
assign direct_out_b1000004_c0_s65_use_e0_exclude_c0_s65 = (!($signed(direct_out_b1000004_c0_s33_use_e0_exclude_c0_s33) < $signed(arch_r4105)));
assign direct_out_b1000004_c0_s69_use_e0_exclude_c0_s69 = (!($signed(direct_out_b1000004_c0_s34_use_e0_exclude_c0_s34) < $signed(arch_r4105)));
assign initial_r4114_read = (blk1000004_r0_first ? 1'd0 : arch_r4114);
wire [15:0] direct_out_b1000004_c0_s86_use_e0_exclude_c0_s86 = (arch_r4339 ? 16'd0 : direct_out_b1000004_c0_s85_use_e0_exclude_c0_s85);
wire [15:0] direct_out_b1000004_c0_s89_use_e0_exclude_c0_s89 = (arch_r4112 ? direct_out_b1000004_c0_s87_use_e0_exclude_c0_s87 : direct_out_b1000004_c0_s86_use_e0_exclude_c0_s86);
assign direct_out_b1000004_c0_s90_use_e0_exclude_c0_s90 = (arch_r4113 ? direct_out_b1000004_c0_s88_use_e0_exclude_c0_s88 : direct_out_b1000004_c0_s89_use_e0_exclude_c0_s89);
assign initial_r4117_read = (blk1000004_r0_first ? 16'd1 : arch_r4117);
assign initial_r4116_read = (blk1000004_r0_first ? {{1{1'b0}}, arch_r4110} : arch_r4116);
assign blk1000004_c0_branch_use_e0 = ($unsigned({{16{1'b0}}, arch_r4102}) != $unsigned({{16{1'b0}}, direct_out_b1000004_c0_s0_use_e0_exclude_c0_s0}));
assign direct_out_b1000006_c0_s0_use_e0_exclude_c0_s0 = (arch_r4096[12:0] & 13'd4096);
assign direct_out_b1000006_c0_s3_use_e0_exclude_c0_s3 = ({{3{1'b0}}, arch_r4102} << 3);
assign direct_out_b1000007_c0_s0_use_e0_exclude_c0_s0 = ({{1{1'b0}}, arch_r4123} ^ 17'd131071);
assign direct_out_b1000007_c0_s1_use_e0_exclude_c0_s1 = (arch_r4123 + 16'd65535);
wire [19:0] direct_out_b1000007_c0_s20_use_e0_exclude_c0_s20 = ({{4{1'b0}}, arch_r4124} << 4);
wire [19:0] direct_out_b1000007_c1_s0_use_e1_exclude_c1_s0 = (lreg_b1000007_c0_s20_20 + {{15{1'b0}}, lreg_b1000007_c0_s19_19});
wire [19:0] direct_out_b1000007_c1_s1_use_e1_exclude_c1_s1 = ({{19{lreg_b1000007_c0_s21_21}}, lreg_b1000007_c0_s21_21} + direct_out_b1000007_c1_s0_use_e1_exclude_c1_s0);
wire [17:0] direct_out_b1000008_c0_s0_use_e0_exclude_c0_s0 = (arch_r4339 ? 18'd0 : arch_r4130);
wire [17:0] direct_out_b1000008_c0_s1_use_e0_exclude_c0_s1 = (arch_r4101 ? direct_out_b1000008_c0_s0_use_e0_exclude_c0_s0 : 18'd65536);
assign direct_out_b1000008_c0_s2_use_e0_exclude_c0_s2 = (direct_out_b1000008_c0_s1_use_e0_exclude_c0_s1 | {{4{1'b0}}, arch_r4103});
assign direct_out_b1000008_c0_s4_use_e0_exclude_c0_s4 = ({{1{1'b0}}, arch_r4129} - {{5{1'b0}}, arch_r4104});
assign direct_out_b1000008_c0_s5_use_e0_exclude_c0_s5 = ($unsigned({{12{1'b0}}, arch_r4129}) < $unsigned({{11{(($signed(direct_out_b1000008_c0_s4_use_e0_exclude_c0_s4) < 21'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000008_c0_s4_use_e0_exclude_c0_s4}));
assign initial_r4133_read = (blk1000009_r0_first ? arch_r4103 : arch_r4133);
assign direct_out_b1000009_c0_s1_use_e0_exclude_c0_s1 = (arch_r4134[1:0] & 2'd2);
assign direct_out_b1000009_c0_s2_use_e0_exclude_c0_s2 = (arch_r4134[2:0] & 3'd4);
assign direct_out_b1000009_c0_s3_use_e0_exclude_c0_s3 = (arch_r4134 & 4'd8);
assign direct_out_b1000009_c0_s7_use_e0_exclude_c0_s7 = (arch_r4135 + 9'd1);
assign direct_out_b1000009_c0_s8_use_e0_exclude_c0_s8 = ($unsigned({{23{1'b0}}, arch_r4135}) == $unsigned(32'd511));
assign direct_out_b1000009_c0_s10_use_e0_exclude_c0_s10 = ($unsigned({{28{1'b0}}, arch_r4134}) == $unsigned(32'd15));
wire [8:0] direct_out_b1000009_c0_s11_use_e0_exclude_c0_s11 = (direct_out_b1000009_c0_s10_use_e0_exclude_c0_s10 ? direct_out_b1000009_c0_s9_use_e0_exclude_c0_s9 : arch_r4135);
assign direct_out_b1000009_c0_s12_use_e0_exclude_c0_s12 = (arch_r4134 + 4'd1);
assign direct_out_b1000009_c0_s14_use_e0_exclude_c0_s14 = arch_r4134[0];
assign direct_out_b1000009_c0_s17_use_e0_exclude_c0_s17 = (direct_out_b1000009_c0_s4_use_e0_exclude_c0_s4 ? bank_2_p1_rdata : bank_6_p1_rdata);
assign direct_out_b1000009_c0_s20_use_e0_exclude_c0_s20 = (direct_out_b1000009_c0_s4_use_e0_exclude_c0_s4 ? bank_10_p1_rdata : bank_14_p1_rdata);
assign direct_out_b1000009_c0_s24_use_e0_exclude_c0_s24 = (direct_out_b1000009_c0_s4_use_e0_exclude_c0_s4 ? bank_18_p1_rdata : bank_22_p1_rdata);
assign direct_out_b1000009_c0_s27_use_e0_exclude_c0_s27 = (direct_out_b1000009_c0_s4_use_e0_exclude_c0_s4 ? bank_26_p1_rdata : bank_30_p1_rdata);
assign blk1000005_r0_take_0 = (blk1000005_r0_live & arch_r4125);
wire blk1000005_r0_take_1 = (blk1000005_r0_live & (!arch_r4125));
wire [1:0] input_home_p0_next = ((input_home_p0_count - {{1{1'b0}}, input_home_p0_pop}) + {{1{1'b0}}, endpoint0_handshake});
wire [1:0] input_home_p1_next = ((input_home_p1_count - {{1{1'b0}}, blk1000004_r0_c0_commit}) + {{1{1'b0}}, endpoint1_handshake});
assign stream_payload_b8_c0_p2_r0_f0 = arch_r4096;
assign stream_payload_b8_c1_p2_r0_f0 = arch_r4142;
assign stream_payload_b8_c2_p2_r0_f0 = lreg_b1000008_c0_s3_3;
assign stream_payload_b8_c3_p2_r0_f0 = lreg_b1000008_c0_s10_10;
wire operator0_body_slot0_done = (operator0_body_slot0_live & ($unsigned({{1{1'b0}}, operator0_body_slot0_age}) == $unsigned(2'd1)));
assign operator0_body_slot0_scalar0_owner0 = arch_r4096;
assign operator0_body_slot0_scalar1_owner0 = arch_r4144;
assign operator0_body_slot0_scalar2_owner0 = arch_r4103;
always @(posedge clk) begin
    if (!rst_n) scope_reset_n_q <= 1'd0;
    else scope_reset_n_q <= rst_n;
    if (!scope_reset_n_q) bank2_reset_ready_q <= 1'd0;
    else bank2_reset_ready_q <= (bank2_reset_ready_q | ($unsigned(bank2_reset_cycle_q) == $unsigned(10'd511)));
    if (!scope_reset_n_q) bank2_reset_cycle_q <= 10'd0;
    else bank2_reset_cycle_q <= (bank2_reset_ready_q ? bank2_reset_cycle_q : (bank2_reset_cycle_q + 10'd1));
    if (!scope_reset_n_q) bank6_reset_ready_q <= 1'd0;
    else bank6_reset_ready_q <= (bank6_reset_ready_q | ($unsigned(bank6_reset_cycle_q) == $unsigned(10'd511)));
    if (!scope_reset_n_q) bank6_reset_cycle_q <= 10'd0;
    else bank6_reset_cycle_q <= (bank6_reset_ready_q ? bank6_reset_cycle_q : (bank6_reset_cycle_q + 10'd1));
    if (!scope_reset_n_q) bank10_reset_ready_q <= 1'd0;
    else bank10_reset_ready_q <= (bank10_reset_ready_q | ($unsigned(bank10_reset_cycle_q) == $unsigned(10'd511)));
    if (!scope_reset_n_q) bank10_reset_cycle_q <= 10'd0;
    else bank10_reset_cycle_q <= (bank10_reset_ready_q ? bank10_reset_cycle_q : (bank10_reset_cycle_q + 10'd1));
    if (!scope_reset_n_q) bank14_reset_ready_q <= 1'd0;
    else bank14_reset_ready_q <= (bank14_reset_ready_q | ($unsigned(bank14_reset_cycle_q) == $unsigned(10'd511)));
    if (!scope_reset_n_q) bank14_reset_cycle_q <= 10'd0;
    else bank14_reset_cycle_q <= (bank14_reset_ready_q ? bank14_reset_cycle_q : (bank14_reset_cycle_q + 10'd1));
    if (!scope_reset_n_q) bank18_reset_ready_q <= 1'd0;
    else bank18_reset_ready_q <= (bank18_reset_ready_q | ($unsigned(bank18_reset_cycle_q) == $unsigned(10'd511)));
    if (!scope_reset_n_q) bank18_reset_cycle_q <= 10'd0;
    else bank18_reset_cycle_q <= (bank18_reset_ready_q ? bank18_reset_cycle_q : (bank18_reset_cycle_q + 10'd1));
    if (!scope_reset_n_q) bank22_reset_ready_q <= 1'd0;
    else bank22_reset_ready_q <= (bank22_reset_ready_q | ($unsigned(bank22_reset_cycle_q) == $unsigned(10'd511)));
    if (!scope_reset_n_q) bank22_reset_cycle_q <= 10'd0;
    else bank22_reset_cycle_q <= (bank22_reset_ready_q ? bank22_reset_cycle_q : (bank22_reset_cycle_q + 10'd1));
    if (!scope_reset_n_q) bank26_reset_ready_q <= 1'd0;
    else bank26_reset_ready_q <= (bank26_reset_ready_q | ($unsigned(bank26_reset_cycle_q) == $unsigned(10'd511)));
    if (!scope_reset_n_q) bank26_reset_cycle_q <= 10'd0;
    else bank26_reset_cycle_q <= (bank26_reset_ready_q ? bank26_reset_cycle_q : (bank26_reset_cycle_q + 10'd1));
    if (!scope_reset_n_q) bank30_reset_ready_q <= 1'd0;
    else bank30_reset_ready_q <= (bank30_reset_ready_q | ($unsigned(bank30_reset_cycle_q) == $unsigned(10'd511)));
    if (!scope_reset_n_q) bank30_reset_cycle_q <= 10'd0;
    else bank30_reset_cycle_q <= (bank30_reset_ready_q ? bank30_reset_cycle_q : (bank30_reset_cycle_q + 10'd1));
    if (!scope_reset_n_q) blk1000001_r0_token_q <= 1'd0;
    else blk1000001_r0_token_q <= (blk1000009_r0_take_0 | (blk1000001_r0_token_q & (!blk1000001_r0_live)));
    if (!scope_reset_n_q) launch_seen_q <= 1'd0;
    else launch_seen_q <= (launch_seen_q | control_pin_launch_level);
    if (!scope_reset_n_q) blk1000002_r0_token_q <= 1'd0;
    else blk1000002_r0_token_q <= ((blk1000001_r0_live | (blk1000002_r0_token_q & (!(blk1000002_r0_take_0 | blk1000002_r0_take_1)))) | (control_pin_launch_level & (!launch_seen_q)));
    if (!scope_reset_n_q) blk1000003_r0_token_q <= 1'd0;
    else blk1000003_r0_token_q <= (blk1000002_r0_take_1 | (blk1000003_r0_token_q & (!blk1000003_r0_live)));
    if (!scope_reset_n_q) blk1000004_r0_first_q <= 1'd1;
    else blk1000004_r0_first_q <= ((blk1000004_r0_first_q | blk1000003_r0_live) & (!blk1000004_r0_take_0));
    if (!scope_reset_n_q) blk1000004_r0_token_q <= 1'd0;
    else blk1000004_r0_token_q <= ((blk1000003_r0_live | blk1000004_r0_take_0) | (blk1000004_r0_token_q & (!(blk1000004_r0_take_0 | blk1000004_r0_take_1))));
    if (!scope_reset_n_q) blk1000005_r0_token_q <= 1'd0;
    else blk1000005_r0_token_q <= (blk1000004_r0_take_1 | (blk1000005_r0_token_q & (!(blk1000005_r0_take_0 | blk1000005_r0_take_1))));
    if (!scope_reset_n_q) blk1000006_r0_token_q <= 1'd0;
    else blk1000006_r0_token_q <= ((blk1000002_r0_take_0 | blk1000005_r0_take_1) | (blk1000006_r0_token_q & (!blk1000006_r0_live)));
    if (!scope_reset_n_q) blk1000007_r0_token_q <= 1'd0;
    else blk1000007_r0_token_q <= (blk1000005_r0_take_0 | (blk1000007_r0_token_q & (!blk1000007_r0_c1_active)));
    if (!scope_reset_n_q) blk1000008_r0_token_q <= 1'd0;
    else blk1000008_r0_token_q <= ((blk1000006_r0_live | blk1000007_r0_c1_active) | (blk1000008_r0_token_q & (!blk1000008_r0_c3_commit)));
    if (!scope_reset_n_q) blk1000009_r0_first_q <= 1'd1;
    else blk1000009_r0_first_q <= ((blk1000009_r0_first_q | blk1000008_r0_c3_commit) & (!blk1000009_r0_take_1));
    if (!scope_reset_n_q) blk1000009_r0_token_q <= 1'd0;
    else blk1000009_r0_token_q <= ((blk1000008_r0_c3_commit | blk1000009_r0_take_1) | (blk1000009_r0_token_q & (!(blk1000009_r0_take_0 | blk1000009_r0_take_1))));
    if (!scope_reset_n_q) input_home_p0_count <= 2'd0;
    else input_home_p0_count <= ((input_home_p0_count - {{1{1'b0}}, input_home_p0_pop}) + {{1{1'b0}}, endpoint0_handshake});
    input_home_p0_f0_r0 <= ((endpoint0_handshake & (!(|input_home_p0_remaining))) ? stream_pin_endpoint0_ingress0 : (input_home_p0_pop ? input_home_p0_f0_r1 : input_home_p0_f0_r0));
    input_home_p0_f0_r1 <= ((endpoint0_handshake & ($unsigned(input_home_p0_remaining) == $unsigned(2'd1))) ? stream_pin_endpoint0_ingress0 : input_home_p0_f0_r1);
    input_home_p0_f1_r0 <= ((endpoint0_handshake & (!(|input_home_p0_remaining))) ? stream_pin_endpoint0_ingress1 : (input_home_p0_pop ? input_home_p0_f1_r1 : input_home_p0_f1_r0));
    input_home_p0_f1_r1 <= ((endpoint0_handshake & ($unsigned(input_home_p0_remaining) == $unsigned(2'd1))) ? stream_pin_endpoint0_ingress1 : input_home_p0_f1_r1);
    if (!scope_reset_n_q) endpoint0_ready_q <= 1'd0;
    else endpoint0_ready_q <= ($unsigned(input_home_p0_next) < $unsigned(2'd2));
    if (!scope_reset_n_q) input_home_p1_count <= 2'd0;
    else input_home_p1_count <= ((input_home_p1_count - {{1{1'b0}}, blk1000004_r0_c0_commit}) + {{1{1'b0}}, endpoint1_handshake});
    input_home_p1_f0_r0 <= ((endpoint1_handshake & (!(|input_home_p1_remaining))) ? stream_pin_endpoint1_ingress0 : (blk1000004_r0_c0_commit ? input_home_p1_f0_r1 : input_home_p1_f0_r0));
    input_home_p1_f0_r1 <= ((endpoint1_handshake & ($unsigned(input_home_p1_remaining) == $unsigned(2'd1))) ? stream_pin_endpoint1_ingress0 : input_home_p1_f0_r1);
    input_home_p1_f1_r0 <= ((endpoint1_handshake & (!(|input_home_p1_remaining))) ? stream_pin_endpoint1_ingress1 : (blk1000004_r0_c0_commit ? input_home_p1_f1_r1 : input_home_p1_f1_r0));
    input_home_p1_f1_r1 <= ((endpoint1_handshake & ($unsigned(input_home_p1_remaining) == $unsigned(2'd1))) ? stream_pin_endpoint1_ingress1 : input_home_p1_f1_r1);
    input_home_p1_f2_r0 <= ((endpoint1_handshake & (!(|input_home_p1_remaining))) ? stream_pin_endpoint1_ingress2 : (blk1000004_r0_c0_commit ? input_home_p1_f2_r1 : input_home_p1_f2_r0));
    input_home_p1_f2_r1 <= ((endpoint1_handshake & ($unsigned(input_home_p1_remaining) == $unsigned(2'd1))) ? stream_pin_endpoint1_ingress2 : input_home_p1_f2_r1);
    input_home_p1_f3_r0 <= ((endpoint1_handshake & (!(|input_home_p1_remaining))) ? stream_pin_endpoint1_ingress3 : (blk1000004_r0_c0_commit ? input_home_p1_f3_r1 : input_home_p1_f3_r0));
    input_home_p1_f3_r1 <= ((endpoint1_handshake & ($unsigned(input_home_p1_remaining) == $unsigned(2'd1))) ? stream_pin_endpoint1_ingress3 : input_home_p1_f3_r1);
    input_home_p1_f4_r0 <= ((endpoint1_handshake & (!(|input_home_p1_remaining))) ? stream_pin_endpoint1_ingress4 : (blk1000004_r0_c0_commit ? input_home_p1_f4_r1 : input_home_p1_f4_r0));
    input_home_p1_f4_r1 <= ((endpoint1_handshake & ($unsigned(input_home_p1_remaining) == $unsigned(2'd1))) ? stream_pin_endpoint1_ingress4 : input_home_p1_f4_r1);
    input_home_p1_f5_r0 <= ((endpoint1_handshake & (!(|input_home_p1_remaining))) ? stream_pin_endpoint1_ingress5 : (blk1000004_r0_c0_commit ? input_home_p1_f5_r1 : input_home_p1_f5_r0));
    input_home_p1_f5_r1 <= ((endpoint1_handshake & ($unsigned(input_home_p1_remaining) == $unsigned(2'd1))) ? stream_pin_endpoint1_ingress5 : input_home_p1_f5_r1);
    input_home_p1_f6_r0 <= ((endpoint1_handshake & (!(|input_home_p1_remaining))) ? stream_pin_endpoint1_ingress6 : (blk1000004_r0_c0_commit ? input_home_p1_f6_r1 : input_home_p1_f6_r0));
    input_home_p1_f6_r1 <= ((endpoint1_handshake & ($unsigned(input_home_p1_remaining) == $unsigned(2'd1))) ? stream_pin_endpoint1_ingress6 : input_home_p1_f6_r1);
    input_home_p1_f7_r0 <= ((endpoint1_handshake & (!(|input_home_p1_remaining))) ? stream_pin_endpoint1_ingress7 : (blk1000004_r0_c0_commit ? input_home_p1_f7_r1 : input_home_p1_f7_r0));
    input_home_p1_f7_r1 <= ((endpoint1_handshake & ($unsigned(input_home_p1_remaining) == $unsigned(2'd1))) ? stream_pin_endpoint1_ingress7 : input_home_p1_f7_r1);
    if (!scope_reset_n_q) endpoint1_ready_q <= 1'd0;
    else endpoint1_ready_q <= ($unsigned(input_home_p1_next) < $unsigned(2'd2));
    if (!scope_reset_n_q) scalar_stage_r0 <= 2'd0;
    else scalar_stage_r0 <= (((blk1000002_r0_reset | blk1000007_r0_reset) | blk1000008_r0_reset) ? 2'd0 : ((((blk1000002_r0_live & (blk1000002_r0_step & (!blk1000002_r0_c3_active))) | (blk1000007_r0_live & (blk1000007_r0_live & (!blk1000007_r0_c1_active)))) | (blk1000008_r0_live & (blk1000008_r0_step & (!blk1000008_r0_c3_active)))) ? (scalar_stage_r0 + 2'd1) : scalar_stage_r0));
    if (!scope_reset_n_q) operator0_body_slot0_live_q <= 1'd0;
    else operator0_body_slot0_live_q <= ((operator0_request | operator0_body_slot0_live_q) & (!operator0_body_slot0_done));
    if (!scope_reset_n_q) operator0_body_slot0_age_q <= 2'd0;
    else operator0_body_slot0_age_q <= (operator0_request ? 2'd1 : ((operator0_body_slot0_live_q & ($unsigned(operator0_body_slot0_age_q) < $unsigned(2'd2))) ? (operator0_body_slot0_age_q + 2'd1) : operator0_body_slot0_age_q));
    if (!scope_reset_n_q) operator0_r0_complete_q <= 1'd0;
    else operator0_r0_complete_q <= (blk1000001_r0_live ? (operator0_request & rr_f2_i0_done) : (rr_f2_i0_done | (operator0_r0_complete_q & (!operator0_request))));
end
`ifndef SYNTHESIS
`ifndef SIDERIX_DISABLE_SCHEDULE_ASSERTIONS
always @(posedge clk) if (rst_n) begin
    if (!((!($unsigned(3'd1) < $unsigned((((({{2{1'b0}}, blk1000008_r0_c0_commit} + {{2{1'b0}}, blk1000008_r0_c1_commit}) + {{2{1'b0}}, blk1000008_r0_c2_commit}) + {{2{1'b0}}, blk1000008_r0_c3_commit}) + {{2{1'b0}}, blk1000009_r0_c0_commit})))))) $fatal(1, "schedule assertion: stream_enqueue_p2_one_writer");
end
`endif
`endif
// Asynchronous local-memory load data

// Local-memory commands (compiler-authored balanced port networks)
wire [0:0] memory_commands_blk1000004_c0_s11_bank2_en = (blk1000004_r0_live && blk1000004_commit[0]);
wire [0:0] memory_commands_blk1000004_c0_s12_bank6_en = (blk1000004_r0_live && blk1000004_commit[0]);
wire [0:0] memory_commands_blk1000004_c0_s13_bank10_en = (blk1000004_r0_live && blk1000004_commit[0]);
wire [0:0] memory_commands_blk1000004_c0_s14_bank14_en = (blk1000004_r0_live && blk1000004_commit[0]);
wire [0:0] memory_commands_blk1000004_c0_s15_bank18_en = (blk1000004_r0_live && blk1000004_commit[0]);
wire [0:0] memory_commands_blk1000004_c0_s16_bank22_en = (blk1000004_r0_live && blk1000004_commit[0]);
wire [0:0] memory_commands_blk1000004_c0_s17_bank26_en = (blk1000004_r0_live && blk1000004_commit[0]);
wire [0:0] memory_commands_blk1000004_c0_s18_bank30_en = (blk1000004_r0_live && blk1000004_commit[0]);
wire [0:0] memory_commands_blk1000009_c0_s15_bank2_en = (blk1000009_r0_live && blk1000009_commit[0]);
wire [8:0] memory_commands_blk1000009_c0_s15_bank2_addr = arch_r4135;
wire [0:0] memory_commands_blk1000009_c0_s16_bank6_en = (blk1000009_r0_live && blk1000009_commit[0]);
wire [8:0] memory_commands_blk1000009_c0_s16_bank6_addr = arch_r4135;
wire [0:0] memory_commands_blk1000009_c0_s18_bank10_en = (blk1000009_r0_live && blk1000009_commit[0]);
wire [8:0] memory_commands_blk1000009_c0_s18_bank10_addr = arch_r4135;
wire [0:0] memory_commands_blk1000009_c0_s19_bank14_en = (blk1000009_r0_live && blk1000009_commit[0]);
wire [8:0] memory_commands_blk1000009_c0_s19_bank14_addr = arch_r4135;
wire [0:0] memory_commands_blk1000009_c0_s22_bank18_en = (blk1000009_r0_live && blk1000009_commit[0]);
wire [8:0] memory_commands_blk1000009_c0_s22_bank18_addr = arch_r4135;
wire [0:0] memory_commands_blk1000009_c0_s23_bank22_en = (blk1000009_r0_live && blk1000009_commit[0]);
wire [8:0] memory_commands_blk1000009_c0_s23_bank22_addr = arch_r4135;
wire [0:0] memory_commands_blk1000009_c0_s25_bank26_en = (blk1000009_r0_live && blk1000009_commit[0]);
wire [8:0] memory_commands_blk1000009_c0_s25_bank26_addr = arch_r4135;
wire [0:0] memory_commands_blk1000009_c0_s26_bank30_en = (blk1000009_r0_live && blk1000009_commit[0]);
wire [8:0] memory_commands_blk1000009_c0_s26_bank30_addr = arch_r4135;
wire [8:0] memory_commands_bank2_p0_address_0_value = (blk1000004_r0_live ? initial_r4118_read : bank2_reset_p0_addr);
wire [31:0] memory_commands_bank2_p0_data_0_value = (blk1000004_r0_live ? blk1000004_write_1_0_4172_data : 32'd0);
wire [0:0] memory_commands_bank2_p0_en = (memory_commands_blk1000004_c0_s11_bank2_en | bank2_reset_p0_en);
wire [8:0] memory_commands_bank6_p0_address_0_value = (blk1000004_r0_live ? initial_r4118_read : bank6_reset_p0_addr);
wire [31:0] memory_commands_bank6_p0_data_0_value = (blk1000004_r0_live ? blk1000004_write_1_0_4165_data : 32'd0);
wire [0:0] memory_commands_bank6_p0_en = (memory_commands_blk1000004_c0_s12_bank6_en | bank6_reset_p0_en);
wire [8:0] memory_commands_bank10_p0_address_0_value = (blk1000004_r0_live ? initial_r4118_read : bank10_reset_p0_addr);
wire [31:0] memory_commands_bank10_p0_data_0_value = (blk1000004_r0_live ? blk1000004_write_1_0_4166_data : 32'd0);
wire [0:0] memory_commands_bank10_p0_en = (memory_commands_blk1000004_c0_s13_bank10_en | bank10_reset_p0_en);
wire [8:0] memory_commands_bank14_p0_address_0_value = (blk1000004_r0_live ? initial_r4118_read : bank14_reset_p0_addr);
wire [31:0] memory_commands_bank14_p0_data_0_value = (blk1000004_r0_live ? blk1000004_write_1_0_4167_data : 32'd0);
wire [0:0] memory_commands_bank14_p0_en = (memory_commands_blk1000004_c0_s14_bank14_en | bank14_reset_p0_en);
wire [8:0] memory_commands_bank18_p0_address_0_value = (blk1000004_r0_live ? initial_r4118_read : bank18_reset_p0_addr);
wire [31:0] memory_commands_bank18_p0_data_0_value = (blk1000004_r0_live ? blk1000004_write_1_0_4168_data : 32'd0);
wire [0:0] memory_commands_bank18_p0_en = (memory_commands_blk1000004_c0_s15_bank18_en | bank18_reset_p0_en);
wire [8:0] memory_commands_bank22_p0_address_0_value = (blk1000004_r0_live ? initial_r4118_read : bank22_reset_p0_addr);
wire [31:0] memory_commands_bank22_p0_data_0_value = (blk1000004_r0_live ? blk1000004_write_1_0_4169_data : 32'd0);
wire [0:0] memory_commands_bank22_p0_en = (memory_commands_blk1000004_c0_s16_bank22_en | bank22_reset_p0_en);
wire [8:0] memory_commands_bank26_p0_address_0_value = (blk1000004_r0_live ? initial_r4118_read : bank26_reset_p0_addr);
wire [31:0] memory_commands_bank26_p0_data_0_value = (blk1000004_r0_live ? blk1000004_write_1_0_4170_data : 32'd0);
wire [0:0] memory_commands_bank26_p0_en = (memory_commands_blk1000004_c0_s17_bank26_en | bank26_reset_p0_en);
wire [8:0] memory_commands_bank30_p0_address_0_value = (blk1000004_r0_live ? initial_r4118_read : bank30_reset_p0_addr);
wire [31:0] memory_commands_bank30_p0_data_0_value = (blk1000004_r0_live ? blk1000004_write_1_0_4171_data : 32'd0);
wire [0:0] memory_commands_bank30_p0_en = (memory_commands_blk1000004_c0_s18_bank30_en | bank30_reset_p0_en);
assign bank_2_p0_en = memory_commands_bank2_p0_en;
assign bank_2_p0_addr = memory_commands_bank2_p0_address_0_value;
assign bank_2_p0_wdata = memory_commands_bank2_p0_data_0_value;
assign bank_2_p1_en = memory_commands_blk1000009_c0_s15_bank2_en;
assign bank_2_p1_addr = memory_commands_blk1000009_c0_s15_bank2_addr;
assign bank_6_p0_en = memory_commands_bank6_p0_en;
assign bank_6_p0_addr = memory_commands_bank6_p0_address_0_value;
assign bank_6_p0_wdata = memory_commands_bank6_p0_data_0_value;
assign bank_6_p1_en = memory_commands_blk1000009_c0_s16_bank6_en;
assign bank_6_p1_addr = memory_commands_blk1000009_c0_s16_bank6_addr;
assign bank_10_p0_en = memory_commands_bank10_p0_en;
assign bank_10_p0_addr = memory_commands_bank10_p0_address_0_value;
assign bank_10_p0_wdata = memory_commands_bank10_p0_data_0_value;
assign bank_10_p1_en = memory_commands_blk1000009_c0_s18_bank10_en;
assign bank_10_p1_addr = memory_commands_blk1000009_c0_s18_bank10_addr;
assign bank_14_p0_en = memory_commands_bank14_p0_en;
assign bank_14_p0_addr = memory_commands_bank14_p0_address_0_value;
assign bank_14_p0_wdata = memory_commands_bank14_p0_data_0_value;
assign bank_14_p1_en = memory_commands_blk1000009_c0_s19_bank14_en;
assign bank_14_p1_addr = memory_commands_blk1000009_c0_s19_bank14_addr;
assign bank_18_p0_en = memory_commands_bank18_p0_en;
assign bank_18_p0_addr = memory_commands_bank18_p0_address_0_value;
assign bank_18_p0_wdata = memory_commands_bank18_p0_data_0_value;
assign bank_18_p1_en = memory_commands_blk1000009_c0_s22_bank18_en;
assign bank_18_p1_addr = memory_commands_blk1000009_c0_s22_bank18_addr;
assign bank_22_p0_en = memory_commands_bank22_p0_en;
assign bank_22_p0_addr = memory_commands_bank22_p0_address_0_value;
assign bank_22_p0_wdata = memory_commands_bank22_p0_data_0_value;
assign bank_22_p1_en = memory_commands_blk1000009_c0_s23_bank22_en;
assign bank_22_p1_addr = memory_commands_blk1000009_c0_s23_bank22_addr;
assign bank_26_p0_en = memory_commands_bank26_p0_en;
assign bank_26_p0_addr = memory_commands_bank26_p0_address_0_value;
assign bank_26_p0_wdata = memory_commands_bank26_p0_data_0_value;
assign bank_26_p1_en = memory_commands_blk1000009_c0_s25_bank26_en;
assign bank_26_p1_addr = memory_commands_blk1000009_c0_s25_bank26_addr;
assign bank_30_p0_en = memory_commands_bank30_p0_en;
assign bank_30_p0_addr = memory_commands_bank30_p0_address_0_value;
assign bank_30_p0_wdata = memory_commands_bank30_p0_data_0_value;
assign bank_30_p1_en = memory_commands_blk1000009_c0_s26_bank30_en;
assign bank_30_p1_addr = memory_commands_blk1000009_c0_s26_bank30_addr;
`ifndef SYNTHESIS
`ifndef SIDERIX_DISABLE_SCHEDULE_ASSERTIONS
always @(posedge clk) begin
    if (rst_n && (((bank2_reset_p0_en) && (((bank2_reset_p0_addr) !== bank_2_p0_addr) || ((1'b1) !== memory_commands_bank2_p0_en) || ((1'b1) && (((32'd0) !== bank_2_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000004_c0_s11_bank2_en) && (((initial_r4118_read) !== bank_2_p0_addr) || ((1'b1) !== memory_commands_bank2_p0_en) || ((1'b1) && (((blk1000004_write_1_0_4172_data) !== bank_2_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 2 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank6_reset_p0_en) && (((bank6_reset_p0_addr) !== bank_6_p0_addr) || ((1'b1) !== memory_commands_bank6_p0_en) || ((1'b1) && (((32'd0) !== bank_6_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000004_c0_s12_bank6_en) && (((initial_r4118_read) !== bank_6_p0_addr) || ((1'b1) !== memory_commands_bank6_p0_en) || ((1'b1) && (((blk1000004_write_1_0_4165_data) !== bank_6_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 6 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank10_reset_p0_en) && (((bank10_reset_p0_addr) !== bank_10_p0_addr) || ((1'b1) !== memory_commands_bank10_p0_en) || ((1'b1) && (((32'd0) !== bank_10_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000004_c0_s13_bank10_en) && (((initial_r4118_read) !== bank_10_p0_addr) || ((1'b1) !== memory_commands_bank10_p0_en) || ((1'b1) && (((blk1000004_write_1_0_4166_data) !== bank_10_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 10 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank14_reset_p0_en) && (((bank14_reset_p0_addr) !== bank_14_p0_addr) || ((1'b1) !== memory_commands_bank14_p0_en) || ((1'b1) && (((32'd0) !== bank_14_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000004_c0_s14_bank14_en) && (((initial_r4118_read) !== bank_14_p0_addr) || ((1'b1) !== memory_commands_bank14_p0_en) || ((1'b1) && (((blk1000004_write_1_0_4167_data) !== bank_14_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 14 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank18_reset_p0_en) && (((bank18_reset_p0_addr) !== bank_18_p0_addr) || ((1'b1) !== memory_commands_bank18_p0_en) || ((1'b1) && (((32'd0) !== bank_18_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000004_c0_s15_bank18_en) && (((initial_r4118_read) !== bank_18_p0_addr) || ((1'b1) !== memory_commands_bank18_p0_en) || ((1'b1) && (((blk1000004_write_1_0_4168_data) !== bank_18_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 18 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank22_reset_p0_en) && (((bank22_reset_p0_addr) !== bank_22_p0_addr) || ((1'b1) !== memory_commands_bank22_p0_en) || ((1'b1) && (((32'd0) !== bank_22_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000004_c0_s16_bank22_en) && (((initial_r4118_read) !== bank_22_p0_addr) || ((1'b1) !== memory_commands_bank22_p0_en) || ((1'b1) && (((blk1000004_write_1_0_4169_data) !== bank_22_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 22 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank26_reset_p0_en) && (((bank26_reset_p0_addr) !== bank_26_p0_addr) || ((1'b1) !== memory_commands_bank26_p0_en) || ((1'b1) && (((32'd0) !== bank_26_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000004_c0_s17_bank26_en) && (((initial_r4118_read) !== bank_26_p0_addr) || ((1'b1) !== memory_commands_bank26_p0_en) || ((1'b1) && (((blk1000004_write_1_0_4170_data) !== bank_26_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 26 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank30_reset_p0_en) && (((bank30_reset_p0_addr) !== bank_30_p0_addr) || ((1'b1) !== memory_commands_bank30_p0_en) || ((1'b1) && (((32'd0) !== bank_30_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk1000004_c0_s18_bank30_en) && (((initial_r4118_read) !== bank_30_p0_addr) || ((1'b1) !== memory_commands_bank30_p0_en) || ((1'b1) && (((blk1000004_write_1_0_4171_data) !== bank_30_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 30 port 0 received conflicting scheduled commands");
end
`endif
`endif

// Architectural write networks (one-hot per context row)
wire arch_r4101_c0_we = (blk1000002_r0_live && blk1000002_commit[0]);
wire arch_r4102_c0_we = (blk1000002_r0_live && blk1000002_commit[1]);
wire arch_r4103_c0_we = (blk1000002_r0_live && blk1000002_commit[1]);
wire arch_r4105_c0_we = (blk1000003_r0_live && blk1000003_commit[0]);
wire arch_r4106_c0_we = (blk1000003_r0_live && blk1000003_commit[0]);
wire arch_r4107_c0_we = (blk1000003_r0_live && blk1000003_commit[0]);
wire arch_r4108_c0_we = (blk1000003_r0_live && blk1000003_commit[0]);
wire arch_r4109_c0_we = (blk1000003_r0_live && blk1000003_commit[0]);
wire arch_r4110_c0_we = (blk1000003_r0_live && blk1000003_commit[0]);
wire arch_r4112_c0_we = (blk1000003_r0_live && blk1000003_commit[0]);
wire arch_r4113_c0_we = (blk1000003_r0_live && blk1000003_commit[0]);
wire arch_r4114_c0_we = (blk1000004_r0_live && blk1000004_r0_take_0);
wire arch_r4115_c0_we = (blk1000004_r0_live && blk1000004_commit[0]);
wire arch_r4116_c0_we = (blk1000004_r0_live && blk1000004_commit[0]);
wire arch_r4117_c0_we = (blk1000004_r0_live && blk1000004_commit[0]);
wire arch_r4118_c0_we = (blk1000004_r0_live && blk1000004_r0_take_0);
wire arch_r4119_c0_we = (blk1000004_r0_live && blk1000004_r0_take_0);
wire arch_r4129_c0_we = (blk1000006_r0_live || (blk1000007_r0_live && blk1000007_r0_c1_active));
reg [19:0] arch_wd_r4129_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000006_r0_live && (blk1000006_r0_live))): arch_wd_r4129_c0 = (phi_resize_b6_r4129_to_b8_e0_use_e0);
        ((blk1000007_r0_live && (blk1000007_r0_c1_active))): arch_wd_r4129_c0 = (direct_out_b1000007_c1_s1_use_e1_exclude_c1_s1);
        default: arch_wd_r4129_c0 = 'bx;
    endcase
end
wire arch_r4130_c0_we = (blk1000006_r0_live || (blk1000007_r0_live && blk1000007_r0_c1_active));
reg [17:0] arch_wd_r4130_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000006_r0_live && (blk1000006_r0_live))): arch_wd_r4130_c0 = (direct_out_b1000006_c0_s2_use_e0_exclude_c0_s2);
        ((blk1000007_r0_live && (blk1000007_r0_c1_active))): arch_wd_r4130_c0 = ({{1{1'b0}}, arch_r4271});
        default: arch_wd_r4130_c0 = 'bx;
    endcase
end
wire arch_r4133_c0_we = (blk1000009_r0_live && blk1000009_r0_take_1);
wire arch_r4134_c0_we = ((blk1000008_r0_live && blk1000008_commit[0]) || (blk1000009_r0_live && blk1000009_r0_take_1));
reg [3:0] arch_wd_r4134_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000008_r0_live && (blk1000008_commit[0]))): arch_wd_r4134_c0 = (direct_out_b1000008_c0_s9_use_e0_exclude_c0_s9);
        ((blk1000009_r0_live && (blk1000009_r0_take_1))): arch_wd_r4134_c0 = (direct_out_b1000009_c0_s13_use_e0_exclude_c0_s13);
        default: arch_wd_r4134_c0 = 'bx;
    endcase
end
wire arch_r4135_c0_we = ((blk1000008_r0_live && blk1000008_commit[0]) || (blk1000009_r0_live && blk1000009_r0_take_1));
reg [8:0] arch_wd_r4135_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000008_r0_live && (blk1000008_commit[0]))): arch_wd_r4135_c0 = (direct_out_b1000008_c0_s8_use_e0_exclude_c0_s8);
        ((blk1000009_r0_live && (blk1000009_r0_take_1))): arch_wd_r4135_c0 = (direct_out_b1000009_c0_s11_use_e0_exclude_c0_s11);
        default: arch_wd_r4135_c0 = 'bx;
    endcase
end
wire arch_r4271_c0_we = (blk1000007_r0_live && blk1000007_commit[0]);
wire arch_r4339_c0_we = (blk1000002_r0_live && blk1000002_commit[3]);

// Local completion-value write enables

always @(posedge clk) begin
    if (!scope_reset_n_q) begin
    end else begin
        if (blk1000001_r0_live) begin
        end
        if (blk1000002_r0_live) begin
        end
        if (blk1000003_r0_live) begin
        end
        if (blk1000004_r0_live) begin
        end
        if (blk1000005_r0_live) begin
        end
        if (blk1000006_r0_live) begin
        end
        if (blk1000007_r0_live) begin
        end
        if (blk1000008_r0_live) begin
        end
        if (blk1000009_r0_live) begin
        end
        if (blk1000001_r0_live) begin
        end
        if (blk1000002_r0_take_0) begin
        end
        if (blk1000002_r0_take_1) begin
        end
        if (blk1000003_r0_live) begin
        end
        if (blk1000004_r0_take_0) begin
        end
        if (blk1000004_r0_take_1) begin
        end
        if (blk1000005_r0_take_0) begin
        end
        if (blk1000005_r0_take_1) begin
        end
        if (blk1000006_r0_live) begin
        end
        if (blk1000007_r0_c1_active) begin
        end
        if (blk1000008_r0_c3_commit) begin
        end
        if (blk1000009_r0_take_0) begin
        end
        if (blk1000009_r0_take_1) begin
        end
    end
    if (blk1000002_r0_c0_commit) arch_r4096 <= blk1000002_write_1_0_4096_data;
    if (operator0_body_operator0_event1_s0) arch_r4100 <= rr_f2_i0_out_scalar_0;
    if (arch_r4101_c0_we) arch_r4101 <= direct_out_b1000002_c0_s1_use_e0_exclude_c0_s1;
    if (arch_r4102_c0_we) arch_r4102 <= direct_out_b1000002_c1_s0_use_e1_exclude_c1_s0;
    if (arch_r4103_c0_we) arch_r4103 <= direct_out_b1000002_c1_s5_use_e1_exclude_c1_s5;
    if (operator0_body_operator0_event1_s0) arch_r4104 <= rr_f2_i0_out_scalar_1;
    if (arch_r4105_c0_we) arch_r4105 <= direct_out_b1000003_c0_s18_use_e0_exclude_c0_s18;
    if (arch_r4106_c0_we) arch_r4106 <= direct_out_b1000003_c0_s19_use_e0_exclude_c0_s19;
    if (arch_r4107_c0_we) arch_r4107 <= direct_out_b1000003_c0_s9_use_e0_exclude_c0_s9;
    if (arch_r4108_c0_we) arch_r4108 <= direct_out_b1000003_c0_s10_use_e0_exclude_c0_s10;
    if (arch_r4109_c0_we) arch_r4109 <= direct_out_b1000003_c0_s11_use_e0_exclude_c0_s11;
    if (arch_r4110_c0_we) arch_r4110 <= direct_out_b1000003_c0_s12_use_e0_exclude_c0_s12;
    if (arch_r4112_c0_we) arch_r4112 <= direct_out_b1000003_c0_s13_use_e0_exclude_c0_s13;
    if (arch_r4113_c0_we) arch_r4113 <= direct_out_b1000003_c0_s14_use_e0_exclude_c0_s14;
    if (arch_r4114_c0_we) arch_r4114 <= direct_out_b1000004_c0_s95_use_e0_exclude_c0_s95;
    if (arch_r4115_c0_we) arch_r4115 <= direct_out_b1000004_c0_s100_use_e0_exclude_c0_s100;
    if (arch_r4116_c0_we) arch_r4116 <= direct_out_b1000004_c0_s99_use_e0_exclude_c0_s99;
    if (arch_r4117_c0_we) arch_r4117 <= direct_out_b1000004_c0_s98_use_e0_exclude_c0_s98;
    if (arch_r4118_c0_we) arch_r4118 <= direct_out_b1000004_c0_s10_use_e0_exclude_c0_s10;
    if (arch_r4119_c0_we) arch_r4119 <= direct_out_b1000004_c0_s0_use_e0_exclude_c0_s0;
    if (arch_r4129_c0_we) arch_r4129 <= arch_wd_r4129_c0;
    if (arch_r4130_c0_we) arch_r4130 <= arch_wd_r4130_c0;
    if (arch_r4133_c0_we) arch_r4133 <= phi_resize_b9_r4133_to_b9_e0_use_e0;
    if (arch_r4134_c0_we) arch_r4134 <= arch_wd_r4134_c0;
    if (arch_r4135_c0_we) arch_r4135 <= arch_wd_r4135_c0;
    if (blk1000002_r0_c1_commit) arch_r4142 <= blk1000002_write_1_1_4142_data;
    if (blk1000002_r0_c0_commit) arch_r4143 <= blk1000002_write_1_0_4143_data;
    if (blk1000002_r0_c1_commit) arch_r4144 <= blk1000002_write_1_1_4144_data;
    if (blk1000004_r0_c0_commit) arch_r4165 <= blk1000004_write_1_0_4165_data;
    if (blk1000004_r0_c0_commit) arch_r4166 <= blk1000004_write_1_0_4166_data;
    if (blk1000004_r0_c0_commit) arch_r4167 <= blk1000004_write_1_0_4167_data;
    if (blk1000004_r0_c0_commit) arch_r4168 <= blk1000004_write_1_0_4168_data;
    if (blk1000004_r0_c0_commit) arch_r4169 <= blk1000004_write_1_0_4169_data;
    if (blk1000004_r0_c0_commit) arch_r4170 <= blk1000004_write_1_0_4170_data;
    if (blk1000004_r0_c0_commit) arch_r4171 <= blk1000004_write_1_0_4171_data;
    if (blk1000004_r0_c0_commit) arch_r4172 <= blk1000004_write_1_0_4172_data;
    if (arch_r4271_c0_we) arch_r4271 <= 17'd65536;
    if (arch_r4339_c0_we) arch_r4339 <= direct_out_b1000002_c3_s0_use_e3_exclude_c3_s0;
end

always @(posedge clk) begin
    lreg_b1000007_c0_s19_19 <= direct_out_b1000007_c0_s18_use_e0_exclude_c0_s18;
    lreg_b1000007_c0_s20_20 <= direct_out_b1000007_c0_s20_use_e0_exclude_c0_s20;
    lreg_b1000007_c0_s21_21 <= 1'd0;
    if (blk1000008_r0_c0_commit) lreg_b1000008_c0_s3_3 <= direct_out_b1000008_c0_s3_use_e0_exclude_c0_s3;
    if (blk1000008_r0_c0_commit) lreg_b1000008_c0_s10_10 <= direct_out_b1000008_c0_s10_use_e0_exclude_c0_s10;
end

endmodule

// Siderix registered integer multiply pipe.
//
// The compiler-visible contract is:
//   issue at cycle C with ce=1
//   dout is the registered completion output at C + PIPE_DEPTH
//
// The low OUT_WIDTH bits match two's-complement wrapping integer multiply.
// Each input carries its authored width and signedness. Unsigned operands
// need a zero sign bit when forming the signed product; these parameters are
// elaboration constants and introduce no runtime selection.
//
// The module has no input register. The multiply is combinational at the
// boundary and PIPE_DEPTH names only output pipeline stages. A new operand pair
// may be accepted every clock; dout for an issue at C appears at C+PIPE_DEPTH.
// No register is reset (`reset` is unused): the schedule observes dout only at
// C+PIPE_DEPTH of an issue, and an idle stage loads zero.

module siderix_kernel__siderix_int_mul_pipe #(
    parameter integer WIDTH      = 32,
    parameter integer A_WIDTH    = WIDTH,
    parameter integer B_WIDTH    = WIDTH,
    parameter integer A_SIGNED   = 1,
    parameter integer B_SIGNED   = 1,
    parameter integer OUT_WIDTH  = WIDTH,
    parameter integer PIPE_DEPTH = 2
) (
    input  wire             clk,
    input  wire             reset,
    input  wire             ce,
    input  wire [A_WIDTH-1:0] din0,
    input  wire [B_WIDTH-1:0] din1,
    output wire [OUT_WIDTH-1:0] dout
);
    localparam integer ZERO_ON_IDLE = 1;
    localparam integer A_PRODUCT_WIDTH = A_WIDTH + (A_SIGNED ? 0 : 1);
    localparam integer B_PRODUCT_WIDTH = B_WIDTH + (B_SIGNED ? 0 : 1);
    localparam integer PRODUCT_WIDTH = A_PRODUCT_WIDTH + B_PRODUCT_WIDTH;
    localparam integer PIPE_LATENCY = (PIPE_DEPTH < 1) ? 1 : PIPE_DEPTH;

    wire signed [A_PRODUCT_WIDTH-1:0] a_s = din0;
    wire signed [B_PRODUCT_WIDTH-1:0] b_s = din1;
    wire signed [PRODUCT_WIDTH-1:0] product = a_s * b_s;
    wire signed [OUT_WIDTH-1:0]     product_out = product;
    reg         [OUT_WIDTH-1:0]     pipe [0:PIPE_LATENCY-1];
    integer i;

    always @(posedge clk) begin
        if (ce) pipe[0] <= product_out;
        else if (ZERO_ON_IDLE) pipe[0] <= '0;
        for (i = 1; i < PIPE_LATENCY; i = i + 1)
            pipe[i] <= pipe[i-1];
    end

    assign dout = pipe[PIPE_LATENCY-1];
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

module siderix_kernel__siderix_operator_f1_d5 (
    input clk,
    input rst_n,
    input start,
    output done,
    output ret,
    output bank_1024_p0_en,
    output bank_1024_p0_we,
    output bank_1024_p0_be,
    output [10:0] bank_1024_p0_addr,
    output [31:0] bank_1024_p0_wdata,
    input [31:0] bank_1024_p0_rdata,
    output bank_1024_p1_en,
    output bank_1024_p1_we,
    output bank_1024_p1_be,
    output [10:0] bank_1024_p1_addr,
    output [31:0] bank_1024_p1_wdata,
    input [31:0] bank_1024_p1_rdata,
    output bank_1025_p0_en,
    output bank_1025_p0_we,
    output bank_1025_p0_be,
    output [10:0] bank_1025_p0_addr,
    output [31:0] bank_1025_p0_wdata,
    input [31:0] bank_1025_p0_rdata,
    output bank_1025_p1_en,
    output bank_1025_p1_we,
    output bank_1025_p1_be,
    output [10:0] bank_1025_p1_addr,
    output [31:0] bank_1025_p1_wdata,
    input [31:0] bank_1025_p1_rdata,
    output bank_1026_p0_en,
    output bank_1026_p0_we,
    output bank_1026_p0_be,
    output [10:0] bank_1026_p0_addr,
    output [31:0] bank_1026_p0_wdata,
    input [31:0] bank_1026_p0_rdata,
    output bank_1026_p1_en,
    output bank_1026_p1_we,
    output bank_1026_p1_be,
    output [10:0] bank_1026_p1_addr,
    output [31:0] bank_1026_p1_wdata,
    input [31:0] bank_1026_p1_rdata,
    output bank_1027_p0_en,
    output bank_1027_p0_we,
    output bank_1027_p0_be,
    output [10:0] bank_1027_p0_addr,
    output [31:0] bank_1027_p0_wdata,
    input [31:0] bank_1027_p0_rdata,
    output bank_1027_p1_en,
    output bank_1027_p1_we,
    output bank_1027_p1_be,
    output [10:0] bank_1027_p1_addr,
    output [31:0] bank_1027_p1_wdata,
    input [31:0] bank_1027_p1_rdata,
    output bank_1028_p0_en,
    output bank_1028_p0_we,
    output bank_1028_p0_be,
    output [10:0] bank_1028_p0_addr,
    output [31:0] bank_1028_p0_wdata,
    input [31:0] bank_1028_p0_rdata,
    output bank_1028_p1_en,
    output bank_1028_p1_we,
    output bank_1028_p1_be,
    output [10:0] bank_1028_p1_addr,
    output [31:0] bank_1028_p1_wdata,
    input [31:0] bank_1028_p1_rdata,
    output bank_1029_p0_en,
    output bank_1029_p0_we,
    output bank_1029_p0_be,
    output [10:0] bank_1029_p0_addr,
    output [31:0] bank_1029_p0_wdata,
    input [31:0] bank_1029_p0_rdata,
    output bank_1029_p1_en,
    output bank_1029_p1_we,
    output bank_1029_p1_be,
    output [10:0] bank_1029_p1_addr,
    output [31:0] bank_1029_p1_wdata,
    input [31:0] bank_1029_p1_rdata,
    output bank_1030_p0_en,
    output bank_1030_p0_we,
    output bank_1030_p0_be,
    output [10:0] bank_1030_p0_addr,
    output [31:0] bank_1030_p0_wdata,
    input [31:0] bank_1030_p0_rdata,
    output bank_1030_p1_en,
    output bank_1030_p1_we,
    output bank_1030_p1_be,
    output [10:0] bank_1030_p1_addr,
    output [31:0] bank_1030_p1_wdata,
    input [31:0] bank_1030_p1_rdata,
    output bank_1031_p0_en,
    output bank_1031_p0_we,
    output bank_1031_p0_be,
    output [10:0] bank_1031_p0_addr,
    output [31:0] bank_1031_p0_wdata,
    input [31:0] bank_1031_p0_rdata,
    output bank_1031_p1_en,
    output bank_1031_p1_we,
    output bank_1031_p1_be,
    output [10:0] bank_1031_p1_addr,
    output [31:0] bank_1031_p1_wdata,
    input [31:0] bank_1031_p1_rdata,
    output event_memory_0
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
    wire [0:0] mem_p0_event;
    wire [0:0] mem_p0_l0_valid;
    wire [13:0] mem_p0_l0_addr;
    wire [31:0] mem_p0_l0_wdata;
    wire [0:0] mem_p0_l1_valid;
    wire [13:0] mem_p0_l1_addr;
    wire [31:0] mem_p0_l1_wdata;
    wire [0:0] mem_p0_l2_valid;
    wire [13:0] mem_p0_l2_addr;
    wire [31:0] mem_p0_l2_wdata;
    wire [0:0] mem_p0_l3_valid;
    wire [13:0] mem_p0_l3_addr;
    wire [31:0] mem_p0_l3_wdata;
    wire [0:0] mem_p0_l4_valid;
    wire [13:0] mem_p0_l4_addr;
    wire [31:0] mem_p0_l4_wdata;
    wire [0:0] mem_p0_l5_valid;
    wire [13:0] mem_p0_l5_addr;
    wire [31:0] mem_p0_l5_wdata;
    wire [0:0] mem_p0_l6_valid;
    wire [13:0] mem_p0_l6_addr;
    wire [31:0] mem_p0_l6_wdata;
    wire [0:0] mem_p0_l7_valid;
    wire [13:0] mem_p0_l7_addr;
    wire [31:0] mem_p0_l7_wdata;
    wire [0:0] mem_p0_l8_valid;
    wire [13:0] mem_p0_l8_addr;
    wire [31:0] mem_p0_l8_wdata;
    wire [0:0] mem_p0_l9_valid;
    wire [13:0] mem_p0_l9_addr;
    wire [31:0] mem_p0_l9_wdata;
    wire [0:0] mem_p0_l10_valid;
    wire [13:0] mem_p0_l10_addr;
    wire [31:0] mem_p0_l10_wdata;
    wire [0:0] mem_p0_l11_valid;
    wire [13:0] mem_p0_l11_addr;
    wire [31:0] mem_p0_l11_wdata;
    wire [0:0] mem_p0_l12_valid;
    wire [13:0] mem_p0_l12_addr;
    wire [31:0] mem_p0_l12_wdata;
    wire [0:0] mem_p0_l13_valid;
    wire [13:0] mem_p0_l13_addr;
    wire [31:0] mem_p0_l13_wdata;
    wire [0:0] mem_p0_l14_valid;
    wire [13:0] mem_p0_l14_addr;
    wire [31:0] mem_p0_l14_wdata;
    wire [0:0] mem_p0_l15_valid;
    wire [13:0] mem_p0_l15_addr;
    wire [31:0] mem_p0_l15_wdata;
    wire [0:0] mem_p0_l0_basis_valid;
    wire [14:0] mem_p0_l0_basis_addr;
    `ifdef SIDERIX_OBSERVE
    assign rr_shape_context_0_0.siderix_observe = siderix_observe;
    assign rr_shape_context_0_0.siderix_clock = siderix_clock;
    assign rr_shape_context_0_0.siderix_transcript = siderix_transcript;
    always_comb rr_shape_context_0_0.siderix_process = siderix_process;
    `endif
    reg shape_wrapper_0_iv_c0_slot;
    reg shape_wrapper_0_iv_c0_s0_active;
    reg [10:0] shape_wrapper_0_iv_c0_s0_age;
    reg shape_wrapper_0_iv_c0_s1_active;
    reg [10:0] shape_wrapper_0_iv_c0_s1_age;
    reg shape_wrapper_0_iv_done;
    wire shape_wrapper_0_iv_c0_s0_launch = (start & (!shape_wrapper_0_iv_c0_slot));
    wire shape_wrapper_0_iv_c0_s1_launch = (start & ($unsigned(shape_wrapper_0_iv_c0_slot) == $unsigned(1'd1)));
    if (1) begin : rr_shape_context_0_0
        wire issue;
        assign issue = start;
        wire [0:0] mem_p0_event;
        wire [0:0] mem_p0_l0_valid;
        wire [13:0] mem_p0_l0_addr;
        wire [31:0] mem_p0_l0_wdata;
        wire [0:0] mem_p0_l1_valid;
        wire [13:0] mem_p0_l1_addr;
        wire [31:0] mem_p0_l1_wdata;
        wire [0:0] mem_p0_l2_valid;
        wire [13:0] mem_p0_l2_addr;
        wire [31:0] mem_p0_l2_wdata;
        wire [0:0] mem_p0_l3_valid;
        wire [13:0] mem_p0_l3_addr;
        wire [31:0] mem_p0_l3_wdata;
        wire [0:0] mem_p0_l4_valid;
        wire [13:0] mem_p0_l4_addr;
        wire [31:0] mem_p0_l4_wdata;
        wire [0:0] mem_p0_l5_valid;
        wire [13:0] mem_p0_l5_addr;
        wire [31:0] mem_p0_l5_wdata;
        wire [0:0] mem_p0_l6_valid;
        wire [13:0] mem_p0_l6_addr;
        wire [31:0] mem_p0_l6_wdata;
        wire [0:0] mem_p0_l7_valid;
        wire [13:0] mem_p0_l7_addr;
        wire [31:0] mem_p0_l7_wdata;
        wire [0:0] mem_p0_l8_valid;
        wire [13:0] mem_p0_l8_addr;
        wire [31:0] mem_p0_l8_wdata;
        wire [0:0] mem_p0_l9_valid;
        wire [13:0] mem_p0_l9_addr;
        wire [31:0] mem_p0_l9_wdata;
        wire [0:0] mem_p0_l10_valid;
        wire [13:0] mem_p0_l10_addr;
        wire [31:0] mem_p0_l10_wdata;
        wire [0:0] mem_p0_l11_valid;
        wire [13:0] mem_p0_l11_addr;
        wire [31:0] mem_p0_l11_wdata;
        wire [0:0] mem_p0_l12_valid;
        wire [13:0] mem_p0_l12_addr;
        wire [31:0] mem_p0_l12_wdata;
        wire [0:0] mem_p0_l13_valid;
        wire [13:0] mem_p0_l13_addr;
        wire [31:0] mem_p0_l13_wdata;
        wire [0:0] mem_p0_l14_valid;
        wire [13:0] mem_p0_l14_addr;
        wire [31:0] mem_p0_l14_wdata;
        wire [0:0] mem_p0_l15_valid;
        wire [13:0] mem_p0_l15_addr;
        wire [31:0] mem_p0_l15_wdata;
        wire [0:0] mem_p0_l0_basis_valid;
        wire [14:0] mem_p0_l0_basis_addr;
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
        wire [0:0] rr_trace_start;
        wire [13:0] rr_node_0_in0;
        wire [239:0] rr_stream_0_in0;
        wire [31:0] rr_stream_0_in1;
        localparam integer RR_TRIP_RR_COUNTER_0 = 16384;
        wire [10:0] rr_trace_cycle_now;
        wire shape_invocation_running;
        wire shape_invocation_active;
        wire [10:0] shape_invocation_cycle;
        reg [10:0]rr_control_clock;
        reg [10:0]rr_control_g0_d0;
        reg [0:0]rr_control_g0_d1;
        reg [0:0]rr_control_g1_d0;
        reg [0:0]rr_trace_running;
        wire [0:0]rr_control_w3;
        wire [0:0]rr_control_w4;
        wire [0:0]rr_control_w8;
        wire [0:0]rr_control_w10;
        wire [31:0]rr_control_w14;
        wire [0:0]rr_control_w16;
        wire [0:0]rr_control_w17;
        wire [10:0]rr_control_now;
        wire [0:0]rr_trace_active;
        wire [0:0]rr_trace_last_cycle;
        wire [0:0]rr_trace_step;
        wire [0:0]rr_trace_clear;
        wire [10:0]rr_control_clock_next;
        wire [10:0]rr_control_g0_d0_next;
        wire [0:0]rr_control_g0_d1_next;
        wire [0:0]rr_control_g1_d0_next;
        wire [0:0]rr_phase_request_p0;
        wire [0:0]rr_phase_fire_p0;
        wire [0:0]rr_phase_request_p1;
        wire [0:0]rr_phase_fire_p1;
        wire [0:0]rr_phase_request_p2;
        wire [0:0]rr_phase_fire_p2;
        wire [0:0]rr_phase_request_p3;
        wire [0:0]rr_phase_fire_p3;
        wire [13:0] rr_counter_0;

        wire [14:0] rr_stream_0_word_lane [0:15];
        wire rr_stream_0_fire;
        wire [31:0] rr_stream_0_wdata_lane [0:15];

        wire [239:0] rr_node_0_y;
        wire rr_node_0_en;
        wire rr_node_0_rst;

        assign rr_stream_0_word_lane[0] = rr_stream_0_in0[0 +: 15];
        assign rr_stream_0_word_lane[1] = rr_stream_0_in0[15 +: 15];
        assign rr_stream_0_word_lane[2] = rr_stream_0_in0[30 +: 15];
        assign rr_stream_0_word_lane[3] = rr_stream_0_in0[45 +: 15];
        assign rr_stream_0_word_lane[4] = rr_stream_0_in0[60 +: 15];
        assign rr_stream_0_word_lane[5] = rr_stream_0_in0[75 +: 15];
        assign rr_stream_0_word_lane[6] = rr_stream_0_in0[90 +: 15];
        assign rr_stream_0_word_lane[7] = rr_stream_0_in0[105 +: 15];
        assign rr_stream_0_word_lane[8] = rr_stream_0_in0[120 +: 15];
        assign rr_stream_0_word_lane[9] = rr_stream_0_in0[135 +: 15];
        assign rr_stream_0_word_lane[10] = rr_stream_0_in0[150 +: 15];
        assign rr_stream_0_word_lane[11] = rr_stream_0_in0[165 +: 15];
        assign rr_stream_0_word_lane[12] = rr_stream_0_in0[180 +: 15];
        assign rr_stream_0_word_lane[13] = rr_stream_0_in0[195 +: 15];
        assign rr_stream_0_word_lane[14] = rr_stream_0_in0[210 +: 15];
        assign rr_stream_0_word_lane[15] = rr_stream_0_in0[225 +: 15];

        assign rr_node_0_y[0 +: 15] = $signed({1'b0, rr_node_0_in0});
        assign rr_node_0_y[15 +: 15] = (1 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[30 +: 15] = (2 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[45 +: 15] = (3 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[60 +: 15] = (4 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[75 +: 15] = (5 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[90 +: 15] = (6 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[105 +: 15] = (7 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[120 +: 15] = (8 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[135 +: 15] = (9 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[150 +: 15] = (10 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[165 +: 15] = (11 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[180 +: 15] = (12 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[195 +: 15] = (13 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[210 +: 15] = (14 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[225 +: 15] = (15 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_in0 = rr_counter_0;
        assign rr_stream_0_in0 = rr_node_0_y;
        assign rr_stream_0_in1 = 32'h00000000;
        assign rr_trace_start = issue;
        assign rr_trace_cycle_now = rr_control_now;
        assign shape_invocation_running = rr_trace_running;
        assign shape_invocation_active = rr_trace_active;
        assign shape_invocation_cycle = rr_trace_cycle_now;
        assign rr_control_w3 = (($unsigned(rr_control_g0_d0) < $unsigned(11'd1024)) & ($unsigned({{31{1'b0}}, rr_control_g0_d1}) < $unsigned(32'd1)));
        assign rr_control_w4 = ((!($unsigned(rr_control_clock) < $unsigned(11'd1024))) & ($unsigned({{31{1'b0}}, rr_control_g1_d0}) < $unsigned(32'd1)));
        assign rr_control_w8 = (!rr_control_g0_d1);
        assign rr_control_w10 = (!($unsigned(rr_control_clock) < $unsigned(11'd1024)));
        assign rr_control_w14 = (rr_trace_start ? 32'd0 : (rr_control_w4 ? 32'd0 : (rr_control_w3 ? ({{21{1'b0}}, rr_control_g0_d0} << 4) : 32'd0)));
        assign rr_control_w16 = (rr_trace_start ? 1'd1 : (rr_control_w3 & (!rr_control_g0_d1)));
        assign rr_control_w17 = (rr_trace_start ? 1'd0 : (rr_control_w4 & (!rr_control_g1_d0)));
        assign rr_control_now = (rr_trace_start ? 11'd0 : rr_control_clock);
        assign rr_trace_active = (rr_trace_start | rr_trace_running);
        assign rr_trace_last_cycle = (rr_trace_active & ($unsigned(({{1{1'b0}}, rr_control_now} + 12'd1)) == $unsigned(12'd1025)));
        assign rr_trace_step = rr_trace_active;
        assign rr_trace_clear = ((!rr_trace_start) & rr_trace_last_cycle);
        assign rr_control_clock_next = (rr_control_now + 11'd1);
        assign rr_control_g0_d0_next = (rr_trace_start ? 11'd1 : (rr_control_w8 ? (rr_control_g0_d0 + 11'd1) : rr_control_g0_d0));
        assign rr_control_g0_d1_next = (rr_trace_start ? 1'd0 : (rr_control_w8 ? 1'd0 : (rr_control_g0_d1 + 1'd1)));
        assign rr_control_g1_d0_next = (rr_trace_start ? 1'd0 : (rr_control_w10 ? (($unsigned(rr_control_g1_d0) == $unsigned(1'd1)) ? rr_control_g1_d0 : (rr_control_g1_d0 + 1'd1)) : 1'd0));
        assign rr_phase_request_p0 = 1'd0;
        assign rr_phase_fire_p0 = 1'd0;
        assign rr_phase_request_p1 = (rr_trace_active & rr_control_w16);
        assign rr_phase_fire_p1 = rr_phase_request_p1;
        assign rr_phase_request_p2 = (rr_trace_active & rr_control_w17);
        assign rr_phase_fire_p2 = rr_phase_request_p2;
        assign rr_phase_request_p3 = 1'd0;
        assign rr_phase_fire_p3 = 1'd0;
        assign rr_counter_0 = rr_control_w14;

        assign rr_stream_0_fire = rr_phase_fire_p1;
        genvar rr_stream_0_wdata_binding_lane;
            for (rr_stream_0_wdata_binding_lane = 0; rr_stream_0_wdata_binding_lane < 16; rr_stream_0_wdata_binding_lane = rr_stream_0_wdata_binding_lane + 1) begin : rr_stream_0_wdata_binding_lanes
                wire [31:0]rr_stream_0_wdata_input;
                assign rr_stream_0_wdata_input = 32'h00000000;
                assign rr_stream_0_wdata_lane[rr_stream_0_wdata_binding_lane] = rr_stream_0_wdata_input;
            end
        assign rr_node_0_en = 0;
        assign rr_node_0_rst = 0;
        assign mem_p0_event = rr_stream_0_fire;
        assign mem_p0_l0_basis_addr = rr_stream_0_word_lane[0];
        assign mem_p0_l0_basis_valid = mem_p0_l0_valid || mem_p0_l1_valid || mem_p0_l2_valid || mem_p0_l3_valid || mem_p0_l4_valid || mem_p0_l5_valid || mem_p0_l6_valid || mem_p0_l7_valid || mem_p0_l8_valid || mem_p0_l9_valid || mem_p0_l10_valid || mem_p0_l11_valid || mem_p0_l12_valid || mem_p0_l13_valid || mem_p0_l14_valid || mem_p0_l15_valid;
        assign mem_p0_l0_valid = rr_stream_0_fire;
        assign mem_p0_l0_addr = rr_stream_0_word_lane[0];
        assign mem_p0_l0_wdata = rr_stream_0_wdata_lane[0];
        assign mem_p0_l1_valid = rr_stream_0_fire;
        assign mem_p0_l1_addr = rr_stream_0_word_lane[1];
        assign mem_p0_l1_wdata = rr_stream_0_wdata_lane[1];
        assign mem_p0_l2_valid = rr_stream_0_fire;
        assign mem_p0_l2_addr = rr_stream_0_word_lane[2];
        assign mem_p0_l2_wdata = rr_stream_0_wdata_lane[2];
        assign mem_p0_l3_valid = rr_stream_0_fire;
        assign mem_p0_l3_addr = rr_stream_0_word_lane[3];
        assign mem_p0_l3_wdata = rr_stream_0_wdata_lane[3];
        assign mem_p0_l4_valid = rr_stream_0_fire;
        assign mem_p0_l4_addr = rr_stream_0_word_lane[4];
        assign mem_p0_l4_wdata = rr_stream_0_wdata_lane[4];
        assign mem_p0_l5_valid = rr_stream_0_fire;
        assign mem_p0_l5_addr = rr_stream_0_word_lane[5];
        assign mem_p0_l5_wdata = rr_stream_0_wdata_lane[5];
        assign mem_p0_l6_valid = rr_stream_0_fire;
        assign mem_p0_l6_addr = rr_stream_0_word_lane[6];
        assign mem_p0_l6_wdata = rr_stream_0_wdata_lane[6];
        assign mem_p0_l7_valid = rr_stream_0_fire;
        assign mem_p0_l7_addr = rr_stream_0_word_lane[7];
        assign mem_p0_l7_wdata = rr_stream_0_wdata_lane[7];
        assign mem_p0_l8_valid = rr_stream_0_fire;
        assign mem_p0_l8_addr = rr_stream_0_word_lane[8];
        assign mem_p0_l8_wdata = rr_stream_0_wdata_lane[8];
        assign mem_p0_l9_valid = rr_stream_0_fire;
        assign mem_p0_l9_addr = rr_stream_0_word_lane[9];
        assign mem_p0_l9_wdata = rr_stream_0_wdata_lane[9];
        assign mem_p0_l10_valid = rr_stream_0_fire;
        assign mem_p0_l10_addr = rr_stream_0_word_lane[10];
        assign mem_p0_l10_wdata = rr_stream_0_wdata_lane[10];
        assign mem_p0_l11_valid = rr_stream_0_fire;
        assign mem_p0_l11_addr = rr_stream_0_word_lane[11];
        assign mem_p0_l11_wdata = rr_stream_0_wdata_lane[11];
        assign mem_p0_l12_valid = rr_stream_0_fire;
        assign mem_p0_l12_addr = rr_stream_0_word_lane[12];
        assign mem_p0_l12_wdata = rr_stream_0_wdata_lane[12];
        assign mem_p0_l13_valid = rr_stream_0_fire;
        assign mem_p0_l13_addr = rr_stream_0_word_lane[13];
        assign mem_p0_l13_wdata = rr_stream_0_wdata_lane[13];
        assign mem_p0_l14_valid = rr_stream_0_fire;
        assign mem_p0_l14_addr = rr_stream_0_word_lane[14];
        assign mem_p0_l14_wdata = rr_stream_0_wdata_lane[14];
        assign mem_p0_l15_valid = rr_stream_0_fire;
        assign mem_p0_l15_addr = rr_stream_0_word_lane[15];
        assign mem_p0_l15_wdata = rr_stream_0_wdata_lane[15];
        always @(posedge clk) begin
            if (!rst_n) begin
                rr_control_clock <= 11'd0;
                rr_control_g0_d0 <= 11'd0;
                rr_control_g0_d1 <= 1'd0;
                rr_control_g1_d0 <= 1'd0;
                rr_trace_running <= 1'd0;
            end else begin
                rr_control_clock <= (rr_trace_active ? (rr_trace_clear ? 11'd0 : rr_control_clock_next) : rr_control_clock);
                rr_control_g0_d0 <= (rr_trace_active ? (rr_trace_clear ? 11'd0 : rr_control_g0_d0_next) : rr_control_g0_d0);
                rr_control_g0_d1 <= (rr_trace_active ? (rr_trace_clear ? 1'd0 : rr_control_g0_d1_next) : rr_control_g0_d1);
                rr_control_g1_d0 <= (rr_trace_active ? (rr_trace_clear ? 1'd0 : rr_control_g1_d0_next) : rr_control_g1_d0);
                rr_trace_running <= (rr_trace_start ? (!rr_trace_last_cycle) : ((rr_trace_running & rr_trace_last_cycle) ? 1'd0 : rr_trace_running));
            end
        end
    end
    `ifndef SYNTHESIS
    always @(posedge clk) begin
        if (rst_n && !((!(shape_wrapper_0_iv_c0_s0_launch & shape_wrapper_0_iv_c0_s0_active)))) $fatal(1, "invocation contract shape_wrapper_0");
        if (rst_n && !((!(shape_wrapper_0_iv_c0_s1_launch & shape_wrapper_0_iv_c0_s1_active)))) $fatal(1, "invocation contract shape_wrapper_0");
    end
    `endif
    assign mem_p0_event = rr_shape_context_0_0.mem_p0_event;
    assign mem_p0_l0_basis_valid = rr_shape_context_0_0.mem_p0_l0_basis_valid;
    assign mem_p0_l0_basis_addr = rr_shape_context_0_0.mem_p0_l0_basis_addr;
    assign mem_p0_l0_valid = rr_shape_context_0_0.mem_p0_l0_valid;
    assign mem_p0_l0_addr = rr_shape_context_0_0.mem_p0_l0_addr;
    assign mem_p0_l0_wdata = rr_shape_context_0_0.mem_p0_l0_wdata;
    assign mem_p0_l1_valid = rr_shape_context_0_0.mem_p0_l1_valid;
    assign mem_p0_l1_addr = rr_shape_context_0_0.mem_p0_l1_addr;
    assign mem_p0_l1_wdata = rr_shape_context_0_0.mem_p0_l1_wdata;
    assign mem_p0_l2_valid = rr_shape_context_0_0.mem_p0_l2_valid;
    assign mem_p0_l2_addr = rr_shape_context_0_0.mem_p0_l2_addr;
    assign mem_p0_l2_wdata = rr_shape_context_0_0.mem_p0_l2_wdata;
    assign mem_p0_l3_valid = rr_shape_context_0_0.mem_p0_l3_valid;
    assign mem_p0_l3_addr = rr_shape_context_0_0.mem_p0_l3_addr;
    assign mem_p0_l3_wdata = rr_shape_context_0_0.mem_p0_l3_wdata;
    assign mem_p0_l4_valid = rr_shape_context_0_0.mem_p0_l4_valid;
    assign mem_p0_l4_addr = rr_shape_context_0_0.mem_p0_l4_addr;
    assign mem_p0_l4_wdata = rr_shape_context_0_0.mem_p0_l4_wdata;
    assign mem_p0_l5_valid = rr_shape_context_0_0.mem_p0_l5_valid;
    assign mem_p0_l5_addr = rr_shape_context_0_0.mem_p0_l5_addr;
    assign mem_p0_l5_wdata = rr_shape_context_0_0.mem_p0_l5_wdata;
    assign mem_p0_l6_valid = rr_shape_context_0_0.mem_p0_l6_valid;
    assign mem_p0_l6_addr = rr_shape_context_0_0.mem_p0_l6_addr;
    assign mem_p0_l6_wdata = rr_shape_context_0_0.mem_p0_l6_wdata;
    assign mem_p0_l7_valid = rr_shape_context_0_0.mem_p0_l7_valid;
    assign mem_p0_l7_addr = rr_shape_context_0_0.mem_p0_l7_addr;
    assign mem_p0_l7_wdata = rr_shape_context_0_0.mem_p0_l7_wdata;
    assign mem_p0_l8_valid = rr_shape_context_0_0.mem_p0_l8_valid;
    assign mem_p0_l8_addr = rr_shape_context_0_0.mem_p0_l8_addr;
    assign mem_p0_l8_wdata = rr_shape_context_0_0.mem_p0_l8_wdata;
    assign mem_p0_l9_valid = rr_shape_context_0_0.mem_p0_l9_valid;
    assign mem_p0_l9_addr = rr_shape_context_0_0.mem_p0_l9_addr;
    assign mem_p0_l9_wdata = rr_shape_context_0_0.mem_p0_l9_wdata;
    assign mem_p0_l10_valid = rr_shape_context_0_0.mem_p0_l10_valid;
    assign mem_p0_l10_addr = rr_shape_context_0_0.mem_p0_l10_addr;
    assign mem_p0_l10_wdata = rr_shape_context_0_0.mem_p0_l10_wdata;
    assign mem_p0_l11_valid = rr_shape_context_0_0.mem_p0_l11_valid;
    assign mem_p0_l11_addr = rr_shape_context_0_0.mem_p0_l11_addr;
    assign mem_p0_l11_wdata = rr_shape_context_0_0.mem_p0_l11_wdata;
    assign mem_p0_l12_valid = rr_shape_context_0_0.mem_p0_l12_valid;
    assign mem_p0_l12_addr = rr_shape_context_0_0.mem_p0_l12_addr;
    assign mem_p0_l12_wdata = rr_shape_context_0_0.mem_p0_l12_wdata;
    assign mem_p0_l13_valid = rr_shape_context_0_0.mem_p0_l13_valid;
    assign mem_p0_l13_addr = rr_shape_context_0_0.mem_p0_l13_addr;
    assign mem_p0_l13_wdata = rr_shape_context_0_0.mem_p0_l13_wdata;
    assign mem_p0_l14_valid = rr_shape_context_0_0.mem_p0_l14_valid;
    assign mem_p0_l14_addr = rr_shape_context_0_0.mem_p0_l14_addr;
    assign mem_p0_l14_wdata = rr_shape_context_0_0.mem_p0_l14_wdata;
    assign mem_p0_l15_valid = rr_shape_context_0_0.mem_p0_l15_valid;
    assign mem_p0_l15_addr = rr_shape_context_0_0.mem_p0_l15_addr;
    assign mem_p0_l15_wdata = rr_shape_context_0_0.mem_p0_l15_wdata;
    assign done = shape_wrapper_0_iv_done;
    assign ret = 0;
    wire [10:0] bank_1024_p0_command_source0_addr = (mem_p0_l0_addr >> 3);
    assign bank_1024_p0_en = mem_p0_l0_valid;
    assign bank_1024_p0_we = mem_p0_l0_valid;
    assign bank_1024_p0_addr = bank_1024_p0_command_source0_addr;
    assign bank_1024_p0_wdata = mem_p0_l0_wdata;
    assign bank_1024_p0_be = 1'd1;
    wire [10:0] bank_1024_p1_command_source0_addr = (mem_p0_l8_addr >> 3);
    assign bank_1024_p1_en = mem_p0_l8_valid;
    assign bank_1024_p1_we = mem_p0_l8_valid;
    assign bank_1024_p1_addr = bank_1024_p1_command_source0_addr;
    assign bank_1024_p1_wdata = mem_p0_l8_wdata;
    assign bank_1024_p1_be = 1'd1;
    wire [10:0] bank_1025_p0_command_source0_addr = (mem_p0_l1_addr >> 3);
    assign bank_1025_p0_en = mem_p0_l1_valid;
    assign bank_1025_p0_we = mem_p0_l1_valid;
    assign bank_1025_p0_addr = bank_1025_p0_command_source0_addr;
    assign bank_1025_p0_wdata = mem_p0_l1_wdata;
    assign bank_1025_p0_be = 1'd1;
    wire [10:0] bank_1025_p1_command_source0_addr = (mem_p0_l9_addr >> 3);
    assign bank_1025_p1_en = mem_p0_l9_valid;
    assign bank_1025_p1_we = mem_p0_l9_valid;
    assign bank_1025_p1_addr = bank_1025_p1_command_source0_addr;
    assign bank_1025_p1_wdata = mem_p0_l9_wdata;
    assign bank_1025_p1_be = 1'd1;
    wire [10:0] bank_1026_p0_command_source0_addr = (mem_p0_l2_addr >> 3);
    assign bank_1026_p0_en = mem_p0_l2_valid;
    assign bank_1026_p0_we = mem_p0_l2_valid;
    assign bank_1026_p0_addr = bank_1026_p0_command_source0_addr;
    assign bank_1026_p0_wdata = mem_p0_l2_wdata;
    assign bank_1026_p0_be = 1'd1;
    wire [10:0] bank_1026_p1_command_source0_addr = (mem_p0_l10_addr >> 3);
    assign bank_1026_p1_en = mem_p0_l10_valid;
    assign bank_1026_p1_we = mem_p0_l10_valid;
    assign bank_1026_p1_addr = bank_1026_p1_command_source0_addr;
    assign bank_1026_p1_wdata = mem_p0_l10_wdata;
    assign bank_1026_p1_be = 1'd1;
    wire [10:0] bank_1027_p0_command_source0_addr = (mem_p0_l3_addr >> 3);
    assign bank_1027_p0_en = mem_p0_l3_valid;
    assign bank_1027_p0_we = mem_p0_l3_valid;
    assign bank_1027_p0_addr = bank_1027_p0_command_source0_addr;
    assign bank_1027_p0_wdata = mem_p0_l3_wdata;
    assign bank_1027_p0_be = 1'd1;
    wire [10:0] bank_1027_p1_command_source0_addr = (mem_p0_l11_addr >> 3);
    assign bank_1027_p1_en = mem_p0_l11_valid;
    assign bank_1027_p1_we = mem_p0_l11_valid;
    assign bank_1027_p1_addr = bank_1027_p1_command_source0_addr;
    assign bank_1027_p1_wdata = mem_p0_l11_wdata;
    assign bank_1027_p1_be = 1'd1;
    wire [10:0] bank_1028_p0_command_source0_addr = (mem_p0_l4_addr >> 3);
    assign bank_1028_p0_en = mem_p0_l4_valid;
    assign bank_1028_p0_we = mem_p0_l4_valid;
    assign bank_1028_p0_addr = bank_1028_p0_command_source0_addr;
    assign bank_1028_p0_wdata = mem_p0_l4_wdata;
    assign bank_1028_p0_be = 1'd1;
    wire [10:0] bank_1028_p1_command_source0_addr = (mem_p0_l12_addr >> 3);
    assign bank_1028_p1_en = mem_p0_l12_valid;
    assign bank_1028_p1_we = mem_p0_l12_valid;
    assign bank_1028_p1_addr = bank_1028_p1_command_source0_addr;
    assign bank_1028_p1_wdata = mem_p0_l12_wdata;
    assign bank_1028_p1_be = 1'd1;
    wire [10:0] bank_1029_p0_command_source0_addr = (mem_p0_l5_addr >> 3);
    assign bank_1029_p0_en = mem_p0_l5_valid;
    assign bank_1029_p0_we = mem_p0_l5_valid;
    assign bank_1029_p0_addr = bank_1029_p0_command_source0_addr;
    assign bank_1029_p0_wdata = mem_p0_l5_wdata;
    assign bank_1029_p0_be = 1'd1;
    wire [10:0] bank_1029_p1_command_source0_addr = (mem_p0_l13_addr >> 3);
    assign bank_1029_p1_en = mem_p0_l13_valid;
    assign bank_1029_p1_we = mem_p0_l13_valid;
    assign bank_1029_p1_addr = bank_1029_p1_command_source0_addr;
    assign bank_1029_p1_wdata = mem_p0_l13_wdata;
    assign bank_1029_p1_be = 1'd1;
    wire [10:0] bank_1030_p0_command_source0_addr = (mem_p0_l6_addr >> 3);
    assign bank_1030_p0_en = mem_p0_l6_valid;
    assign bank_1030_p0_we = mem_p0_l6_valid;
    assign bank_1030_p0_addr = bank_1030_p0_command_source0_addr;
    assign bank_1030_p0_wdata = mem_p0_l6_wdata;
    assign bank_1030_p0_be = 1'd1;
    wire [10:0] bank_1030_p1_command_source0_addr = (mem_p0_l14_addr >> 3);
    assign bank_1030_p1_en = mem_p0_l14_valid;
    assign bank_1030_p1_we = mem_p0_l14_valid;
    assign bank_1030_p1_addr = bank_1030_p1_command_source0_addr;
    assign bank_1030_p1_wdata = mem_p0_l14_wdata;
    assign bank_1030_p1_be = 1'd1;
    wire [10:0] bank_1031_p0_command_source0_addr = (mem_p0_l7_addr >> 3);
    assign bank_1031_p0_en = mem_p0_l7_valid;
    assign bank_1031_p0_we = mem_p0_l7_valid;
    assign bank_1031_p0_addr = bank_1031_p0_command_source0_addr;
    assign bank_1031_p0_wdata = mem_p0_l7_wdata;
    assign bank_1031_p0_be = 1'd1;
    wire [10:0] bank_1031_p1_command_source0_addr = (mem_p0_l15_addr >> 3);
    assign bank_1031_p1_en = mem_p0_l15_valid;
    assign bank_1031_p1_we = mem_p0_l15_valid;
    assign bank_1031_p1_addr = bank_1031_p1_command_source0_addr;
    assign bank_1031_p1_wdata = mem_p0_l15_wdata;
    assign bank_1031_p1_be = 1'd1;
    always @(posedge clk) begin
        if (!rst_n) begin
            shape_wrapper_0_iv_c0_slot <= 1'd0;
            shape_wrapper_0_iv_c0_s0_active <= 1'd0;
            shape_wrapper_0_iv_c0_s0_age <= 11'd0;
            shape_wrapper_0_iv_c0_s1_active <= 1'd0;
            shape_wrapper_0_iv_c0_s1_age <= 11'd0;
            shape_wrapper_0_iv_done <= 1'd0;
        end else begin
            shape_wrapper_0_iv_c0_slot <= (start ? (($unsigned(shape_wrapper_0_iv_c0_slot) == $unsigned(1'd1)) ? 1'd0 : (shape_wrapper_0_iv_c0_slot + 1'd1)) : shape_wrapper_0_iv_c0_slot);
            shape_wrapper_0_iv_c0_s0_active <= (shape_wrapper_0_iv_c0_s0_launch ? 1'd1 : (shape_wrapper_0_iv_c0_s0_active & (!($unsigned({{53{1'b0}}, shape_wrapper_0_iv_c0_s0_age}) == $unsigned(64'd1024)))));
            shape_wrapper_0_iv_c0_s0_age <= (shape_wrapper_0_iv_c0_s0_launch ? 11'd1 : ((shape_wrapper_0_iv_c0_s0_active & (!($unsigned({{53{1'b0}}, shape_wrapper_0_iv_c0_s0_age}) == $unsigned(64'd1024)))) ? (shape_wrapper_0_iv_c0_s0_age + 11'd1) : shape_wrapper_0_iv_c0_s0_age));
            shape_wrapper_0_iv_c0_s1_active <= (shape_wrapper_0_iv_c0_s1_launch ? 1'd1 : (shape_wrapper_0_iv_c0_s1_active & (!($unsigned({{53{1'b0}}, shape_wrapper_0_iv_c0_s1_age}) == $unsigned(64'd1024)))));
            shape_wrapper_0_iv_c0_s1_age <= (shape_wrapper_0_iv_c0_s1_launch ? 11'd1 : ((shape_wrapper_0_iv_c0_s1_active & (!($unsigned({{53{1'b0}}, shape_wrapper_0_iv_c0_s1_age}) == $unsigned(64'd1024)))) ? (shape_wrapper_0_iv_c0_s1_age + 11'd1) : shape_wrapper_0_iv_c0_s1_age));
            shape_wrapper_0_iv_done <= ((shape_wrapper_0_iv_c0_s0_active & ($unsigned({{53{1'b0}}, shape_wrapper_0_iv_c0_s0_age}) == $unsigned(64'd1024))) | (shape_wrapper_0_iv_c0_s1_active & ($unsigned({{53{1'b0}}, shape_wrapper_0_iv_c0_s1_age}) == $unsigned(64'd1024))));
        end
    end
    assign event_memory_0 = mem_p0_event;
endmodule

module siderix_kernel__siderix_operator_f1_d6 (
    input clk,
    input rst_n,
    input start,
    output done,
    output ret,
    output bank_1052_p0_en,
    output bank_1052_p0_we,
    output bank_1052_p0_be,
    output [4:0] bank_1052_p0_addr,
    output bank_1052_p0_wdata,
    input bank_1052_p0_rdata,
    output bank_1053_p0_en,
    output bank_1053_p0_we,
    output bank_1053_p0_be,
    output [4:0] bank_1053_p0_addr,
    output bank_1053_p0_wdata,
    input bank_1053_p0_rdata,
    output bank_1054_p0_en,
    output bank_1054_p0_we,
    output bank_1054_p0_be,
    output [4:0] bank_1054_p0_addr,
    output bank_1054_p0_wdata,
    input bank_1054_p0_rdata,
    output bank_1055_p0_en,
    output bank_1055_p0_we,
    output bank_1055_p0_be,
    output [4:0] bank_1055_p0_addr,
    output bank_1055_p0_wdata,
    input bank_1055_p0_rdata,
    output bank_1056_p0_en,
    output bank_1056_p0_we,
    output bank_1056_p0_be,
    output [4:0] bank_1056_p0_addr,
    output bank_1056_p0_wdata,
    input bank_1056_p0_rdata,
    output bank_1057_p0_en,
    output bank_1057_p0_we,
    output bank_1057_p0_be,
    output [4:0] bank_1057_p0_addr,
    output bank_1057_p0_wdata,
    input bank_1057_p0_rdata,
    output bank_1058_p0_en,
    output bank_1058_p0_we,
    output bank_1058_p0_be,
    output [4:0] bank_1058_p0_addr,
    output bank_1058_p0_wdata,
    input bank_1058_p0_rdata,
    output bank_1059_p0_en,
    output bank_1059_p0_we,
    output bank_1059_p0_be,
    output [4:0] bank_1059_p0_addr,
    output bank_1059_p0_wdata,
    input bank_1059_p0_rdata,
    output bank_1060_p0_en,
    output bank_1060_p0_we,
    output bank_1060_p0_be,
    output [4:0] bank_1060_p0_addr,
    output bank_1060_p0_wdata,
    input bank_1060_p0_rdata,
    output bank_1061_p0_en,
    output bank_1061_p0_we,
    output bank_1061_p0_be,
    output [4:0] bank_1061_p0_addr,
    output bank_1061_p0_wdata,
    input bank_1061_p0_rdata,
    output bank_1062_p0_en,
    output bank_1062_p0_we,
    output bank_1062_p0_be,
    output [4:0] bank_1062_p0_addr,
    output bank_1062_p0_wdata,
    input bank_1062_p0_rdata,
    output bank_1063_p0_en,
    output bank_1063_p0_we,
    output bank_1063_p0_be,
    output [4:0] bank_1063_p0_addr,
    output bank_1063_p0_wdata,
    input bank_1063_p0_rdata,
    output bank_1064_p0_en,
    output bank_1064_p0_we,
    output bank_1064_p0_be,
    output [4:0] bank_1064_p0_addr,
    output bank_1064_p0_wdata,
    input bank_1064_p0_rdata,
    output bank_1065_p0_en,
    output bank_1065_p0_we,
    output bank_1065_p0_be,
    output [4:0] bank_1065_p0_addr,
    output bank_1065_p0_wdata,
    input bank_1065_p0_rdata,
    output bank_1066_p0_en,
    output bank_1066_p0_we,
    output bank_1066_p0_be,
    output [4:0] bank_1066_p0_addr,
    output bank_1066_p0_wdata,
    input bank_1066_p0_rdata,
    output bank_1067_p0_en,
    output bank_1067_p0_we,
    output bank_1067_p0_be,
    output [4:0] bank_1067_p0_addr,
    output bank_1067_p0_wdata,
    input bank_1067_p0_rdata,
    output event_memory_0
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
    wire [0:0] mem_p0_event;
    wire [0:0] mem_p0_l0_valid;
    wire [8:0] mem_p0_l0_addr;
    wire [0:0] mem_p0_l0_wdata;
    wire [0:0] mem_p0_l1_valid;
    wire [8:0] mem_p0_l1_addr;
    wire [0:0] mem_p0_l1_wdata;
    wire [0:0] mem_p0_l2_valid;
    wire [8:0] mem_p0_l2_addr;
    wire [0:0] mem_p0_l2_wdata;
    wire [0:0] mem_p0_l3_valid;
    wire [8:0] mem_p0_l3_addr;
    wire [0:0] mem_p0_l3_wdata;
    wire [0:0] mem_p0_l4_valid;
    wire [8:0] mem_p0_l4_addr;
    wire [0:0] mem_p0_l4_wdata;
    wire [0:0] mem_p0_l5_valid;
    wire [8:0] mem_p0_l5_addr;
    wire [0:0] mem_p0_l5_wdata;
    wire [0:0] mem_p0_l6_valid;
    wire [8:0] mem_p0_l6_addr;
    wire [0:0] mem_p0_l6_wdata;
    wire [0:0] mem_p0_l7_valid;
    wire [8:0] mem_p0_l7_addr;
    wire [0:0] mem_p0_l7_wdata;
    wire [0:0] mem_p0_l8_valid;
    wire [8:0] mem_p0_l8_addr;
    wire [0:0] mem_p0_l8_wdata;
    wire [0:0] mem_p0_l9_valid;
    wire [8:0] mem_p0_l9_addr;
    wire [0:0] mem_p0_l9_wdata;
    wire [0:0] mem_p0_l10_valid;
    wire [8:0] mem_p0_l10_addr;
    wire [0:0] mem_p0_l10_wdata;
    wire [0:0] mem_p0_l11_valid;
    wire [8:0] mem_p0_l11_addr;
    wire [0:0] mem_p0_l11_wdata;
    wire [0:0] mem_p0_l12_valid;
    wire [8:0] mem_p0_l12_addr;
    wire [0:0] mem_p0_l12_wdata;
    wire [0:0] mem_p0_l13_valid;
    wire [8:0] mem_p0_l13_addr;
    wire [0:0] mem_p0_l13_wdata;
    wire [0:0] mem_p0_l14_valid;
    wire [8:0] mem_p0_l14_addr;
    wire [0:0] mem_p0_l14_wdata;
    wire [0:0] mem_p0_l15_valid;
    wire [8:0] mem_p0_l15_addr;
    wire [0:0] mem_p0_l15_wdata;
    wire [0:0] mem_p0_l0_basis_valid;
    wire [9:0] mem_p0_l0_basis_addr;
    `ifdef SIDERIX_OBSERVE
    assign rr_shape_context_0_0.siderix_observe = siderix_observe;
    assign rr_shape_context_0_0.siderix_clock = siderix_clock;
    assign rr_shape_context_0_0.siderix_transcript = siderix_transcript;
    always_comb rr_shape_context_0_0.siderix_process = siderix_process;
    `endif
    reg shape_wrapper_0_iv_c0_slot;
    reg shape_wrapper_0_iv_c0_s0_active;
    reg [5:0] shape_wrapper_0_iv_c0_s0_age;
    reg shape_wrapper_0_iv_c0_s1_active;
    reg [5:0] shape_wrapper_0_iv_c0_s1_age;
    reg shape_wrapper_0_iv_done;
    wire shape_wrapper_0_iv_c0_s0_launch = (start & (!shape_wrapper_0_iv_c0_slot));
    wire shape_wrapper_0_iv_c0_s1_launch = (start & ($unsigned(shape_wrapper_0_iv_c0_slot) == $unsigned(1'd1)));
    if (1) begin : rr_shape_context_0_0
        wire issue;
        assign issue = start;
        wire [0:0] mem_p0_event;
        wire [0:0] mem_p0_l0_valid;
        wire [8:0] mem_p0_l0_addr;
        wire [0:0] mem_p0_l0_wdata;
        wire [0:0] mem_p0_l1_valid;
        wire [8:0] mem_p0_l1_addr;
        wire [0:0] mem_p0_l1_wdata;
        wire [0:0] mem_p0_l2_valid;
        wire [8:0] mem_p0_l2_addr;
        wire [0:0] mem_p0_l2_wdata;
        wire [0:0] mem_p0_l3_valid;
        wire [8:0] mem_p0_l3_addr;
        wire [0:0] mem_p0_l3_wdata;
        wire [0:0] mem_p0_l4_valid;
        wire [8:0] mem_p0_l4_addr;
        wire [0:0] mem_p0_l4_wdata;
        wire [0:0] mem_p0_l5_valid;
        wire [8:0] mem_p0_l5_addr;
        wire [0:0] mem_p0_l5_wdata;
        wire [0:0] mem_p0_l6_valid;
        wire [8:0] mem_p0_l6_addr;
        wire [0:0] mem_p0_l6_wdata;
        wire [0:0] mem_p0_l7_valid;
        wire [8:0] mem_p0_l7_addr;
        wire [0:0] mem_p0_l7_wdata;
        wire [0:0] mem_p0_l8_valid;
        wire [8:0] mem_p0_l8_addr;
        wire [0:0] mem_p0_l8_wdata;
        wire [0:0] mem_p0_l9_valid;
        wire [8:0] mem_p0_l9_addr;
        wire [0:0] mem_p0_l9_wdata;
        wire [0:0] mem_p0_l10_valid;
        wire [8:0] mem_p0_l10_addr;
        wire [0:0] mem_p0_l10_wdata;
        wire [0:0] mem_p0_l11_valid;
        wire [8:0] mem_p0_l11_addr;
        wire [0:0] mem_p0_l11_wdata;
        wire [0:0] mem_p0_l12_valid;
        wire [8:0] mem_p0_l12_addr;
        wire [0:0] mem_p0_l12_wdata;
        wire [0:0] mem_p0_l13_valid;
        wire [8:0] mem_p0_l13_addr;
        wire [0:0] mem_p0_l13_wdata;
        wire [0:0] mem_p0_l14_valid;
        wire [8:0] mem_p0_l14_addr;
        wire [0:0] mem_p0_l14_wdata;
        wire [0:0] mem_p0_l15_valid;
        wire [8:0] mem_p0_l15_addr;
        wire [0:0] mem_p0_l15_wdata;
        wire [0:0] mem_p0_l0_basis_valid;
        wire [9:0] mem_p0_l0_basis_addr;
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
        wire [0:0] rr_trace_start;
        wire [8:0] rr_node_0_in0;
        wire [159:0] rr_stream_0_in0;
        wire [7:0] rr_stream_0_in1;
        localparam integer RR_TRIP_RR_COUNTER_0 = 512;
        wire [5:0] rr_trace_cycle_now;
        wire shape_invocation_running;
        wire shape_invocation_active;
        wire [5:0] shape_invocation_cycle;
        reg [5:0]rr_control_clock;
        reg [5:0]rr_control_g0_d0;
        reg [0:0]rr_control_g0_d1;
        reg [0:0]rr_control_g1_d0;
        reg [0:0]rr_trace_running;
        wire [0:0]rr_control_w3;
        wire [0:0]rr_control_w4;
        wire [0:0]rr_control_w8;
        wire [0:0]rr_control_w10;
        wire [31:0]rr_control_w14;
        wire [0:0]rr_control_w16;
        wire [0:0]rr_control_w17;
        wire [5:0]rr_control_now;
        wire [0:0]rr_trace_active;
        wire [0:0]rr_trace_last_cycle;
        wire [0:0]rr_trace_step;
        wire [0:0]rr_trace_clear;
        wire [5:0]rr_control_clock_next;
        wire [5:0]rr_control_g0_d0_next;
        wire [0:0]rr_control_g0_d1_next;
        wire [0:0]rr_control_g1_d0_next;
        wire [0:0]rr_phase_request_p0;
        wire [0:0]rr_phase_fire_p0;
        wire [0:0]rr_phase_request_p1;
        wire [0:0]rr_phase_fire_p1;
        wire [0:0]rr_phase_request_p2;
        wire [0:0]rr_phase_fire_p2;
        wire [0:0]rr_phase_request_p3;
        wire [0:0]rr_phase_fire_p3;
        wire [8:0] rr_counter_0;

        wire [9:0] rr_stream_0_word_lane [0:15];
        wire rr_stream_0_fire;
        wire rr_stream_0_wdata_lane [0:15];

        wire [159:0] rr_node_0_y;
        wire rr_node_0_en;
        wire rr_node_0_rst;

        assign rr_stream_0_word_lane[0] = rr_stream_0_in0[0 +: 10];
        assign rr_stream_0_word_lane[1] = rr_stream_0_in0[10 +: 10];
        assign rr_stream_0_word_lane[2] = rr_stream_0_in0[20 +: 10];
        assign rr_stream_0_word_lane[3] = rr_stream_0_in0[30 +: 10];
        assign rr_stream_0_word_lane[4] = rr_stream_0_in0[40 +: 10];
        assign rr_stream_0_word_lane[5] = rr_stream_0_in0[50 +: 10];
        assign rr_stream_0_word_lane[6] = rr_stream_0_in0[60 +: 10];
        assign rr_stream_0_word_lane[7] = rr_stream_0_in0[70 +: 10];
        assign rr_stream_0_word_lane[8] = rr_stream_0_in0[80 +: 10];
        assign rr_stream_0_word_lane[9] = rr_stream_0_in0[90 +: 10];
        assign rr_stream_0_word_lane[10] = rr_stream_0_in0[100 +: 10];
        assign rr_stream_0_word_lane[11] = rr_stream_0_in0[110 +: 10];
        assign rr_stream_0_word_lane[12] = rr_stream_0_in0[120 +: 10];
        assign rr_stream_0_word_lane[13] = rr_stream_0_in0[130 +: 10];
        assign rr_stream_0_word_lane[14] = rr_stream_0_in0[140 +: 10];
        assign rr_stream_0_word_lane[15] = rr_stream_0_in0[150 +: 10];

        assign rr_node_0_y[0 +: 10] = $signed({1'b0, rr_node_0_in0});
        assign rr_node_0_y[10 +: 10] = (1 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[20 +: 10] = (2 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[30 +: 10] = (3 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[40 +: 10] = (4 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[50 +: 10] = (5 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[60 +: 10] = (6 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[70 +: 10] = (7 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[80 +: 10] = (8 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[90 +: 10] = (9 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[100 +: 10] = (10 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[110 +: 10] = (11 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[120 +: 10] = (12 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[130 +: 10] = (13 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[140 +: 10] = (14 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_y[150 +: 10] = (15 + $signed({1'b0, rr_node_0_in0}));
        assign rr_node_0_in0 = rr_counter_0;
        assign rr_stream_0_in0 = rr_node_0_y;
        assign rr_stream_0_in1 = 8'h00;
        assign rr_trace_start = issue;
        assign rr_trace_cycle_now = rr_control_now;
        assign shape_invocation_running = rr_trace_running;
        assign shape_invocation_active = rr_trace_active;
        assign shape_invocation_cycle = rr_trace_cycle_now;
        assign rr_control_w3 = (($unsigned(rr_control_g0_d0) < $unsigned(6'd32)) & ($unsigned({{31{1'b0}}, rr_control_g0_d1}) < $unsigned(32'd1)));
        assign rr_control_w4 = ((!($unsigned(rr_control_clock) < $unsigned(6'd32))) & ($unsigned({{31{1'b0}}, rr_control_g1_d0}) < $unsigned(32'd1)));
        assign rr_control_w8 = (!rr_control_g0_d1);
        assign rr_control_w10 = (!($unsigned(rr_control_clock) < $unsigned(6'd32)));
        assign rr_control_w14 = (rr_trace_start ? 32'd0 : (rr_control_w4 ? 32'd0 : (rr_control_w3 ? ({{26{1'b0}}, rr_control_g0_d0} << 4) : 32'd0)));
        assign rr_control_w16 = (rr_trace_start ? 1'd1 : (rr_control_w3 & (!rr_control_g0_d1)));
        assign rr_control_w17 = (rr_trace_start ? 1'd0 : (rr_control_w4 & (!rr_control_g1_d0)));
        assign rr_control_now = (rr_trace_start ? 6'd0 : rr_control_clock);
        assign rr_trace_active = (rr_trace_start | rr_trace_running);
        assign rr_trace_last_cycle = (rr_trace_active & ($unsigned(({{1{1'b0}}, rr_control_now} + 7'd1)) == $unsigned(7'd33)));
        assign rr_trace_step = rr_trace_active;
        assign rr_trace_clear = ((!rr_trace_start) & rr_trace_last_cycle);
        assign rr_control_clock_next = (rr_control_now + 6'd1);
        assign rr_control_g0_d0_next = (rr_trace_start ? 6'd1 : (rr_control_w8 ? (rr_control_g0_d0 + 6'd1) : rr_control_g0_d0));
        assign rr_control_g0_d1_next = (rr_trace_start ? 1'd0 : (rr_control_w8 ? 1'd0 : (rr_control_g0_d1 + 1'd1)));
        assign rr_control_g1_d0_next = (rr_trace_start ? 1'd0 : (rr_control_w10 ? (($unsigned(rr_control_g1_d0) == $unsigned(1'd1)) ? rr_control_g1_d0 : (rr_control_g1_d0 + 1'd1)) : 1'd0));
        assign rr_phase_request_p0 = 1'd0;
        assign rr_phase_fire_p0 = 1'd0;
        assign rr_phase_request_p1 = (rr_trace_active & rr_control_w16);
        assign rr_phase_fire_p1 = rr_phase_request_p1;
        assign rr_phase_request_p2 = (rr_trace_active & rr_control_w17);
        assign rr_phase_fire_p2 = rr_phase_request_p2;
        assign rr_phase_request_p3 = 1'd0;
        assign rr_phase_fire_p3 = 1'd0;
        assign rr_counter_0 = rr_control_w14;

        assign rr_stream_0_fire = rr_phase_fire_p1;
        genvar rr_stream_0_wdata_binding_lane;
            for (rr_stream_0_wdata_binding_lane = 0; rr_stream_0_wdata_binding_lane < 16; rr_stream_0_wdata_binding_lane = rr_stream_0_wdata_binding_lane + 1) begin : rr_stream_0_wdata_binding_lanes
                wire [7:0]rr_stream_0_wdata_input;
                assign rr_stream_0_wdata_input = 8'h00;
                wire [7:0]rr_stream_0_wdata_source;
                assign rr_stream_0_wdata_source = rr_stream_0_wdata_input;
                wire [0:0]rr_stream_0_wdata_converted;
                assign rr_stream_0_wdata_converted = $unsigned(8'd0 | $unsigned(rr_stream_0_wdata_source[0]));
                assign rr_stream_0_wdata_lane[rr_stream_0_wdata_binding_lane] = rr_stream_0_wdata_converted;
            end
        assign rr_node_0_en = 0;
        assign rr_node_0_rst = 0;
        assign mem_p0_event = rr_stream_0_fire;
        assign mem_p0_l0_basis_addr = rr_stream_0_word_lane[0];
        assign mem_p0_l0_basis_valid = mem_p0_l0_valid || mem_p0_l1_valid || mem_p0_l2_valid || mem_p0_l3_valid || mem_p0_l4_valid || mem_p0_l5_valid || mem_p0_l6_valid || mem_p0_l7_valid || mem_p0_l8_valid || mem_p0_l9_valid || mem_p0_l10_valid || mem_p0_l11_valid || mem_p0_l12_valid || mem_p0_l13_valid || mem_p0_l14_valid || mem_p0_l15_valid;
        assign mem_p0_l0_valid = rr_stream_0_fire;
        assign mem_p0_l0_addr = rr_stream_0_word_lane[0];
        assign mem_p0_l0_wdata = rr_stream_0_wdata_lane[0];
        assign mem_p0_l1_valid = rr_stream_0_fire;
        assign mem_p0_l1_addr = rr_stream_0_word_lane[1];
        assign mem_p0_l1_wdata = rr_stream_0_wdata_lane[1];
        assign mem_p0_l2_valid = rr_stream_0_fire;
        assign mem_p0_l2_addr = rr_stream_0_word_lane[2];
        assign mem_p0_l2_wdata = rr_stream_0_wdata_lane[2];
        assign mem_p0_l3_valid = rr_stream_0_fire;
        assign mem_p0_l3_addr = rr_stream_0_word_lane[3];
        assign mem_p0_l3_wdata = rr_stream_0_wdata_lane[3];
        assign mem_p0_l4_valid = rr_stream_0_fire;
        assign mem_p0_l4_addr = rr_stream_0_word_lane[4];
        assign mem_p0_l4_wdata = rr_stream_0_wdata_lane[4];
        assign mem_p0_l5_valid = rr_stream_0_fire;
        assign mem_p0_l5_addr = rr_stream_0_word_lane[5];
        assign mem_p0_l5_wdata = rr_stream_0_wdata_lane[5];
        assign mem_p0_l6_valid = rr_stream_0_fire;
        assign mem_p0_l6_addr = rr_stream_0_word_lane[6];
        assign mem_p0_l6_wdata = rr_stream_0_wdata_lane[6];
        assign mem_p0_l7_valid = rr_stream_0_fire;
        assign mem_p0_l7_addr = rr_stream_0_word_lane[7];
        assign mem_p0_l7_wdata = rr_stream_0_wdata_lane[7];
        assign mem_p0_l8_valid = rr_stream_0_fire;
        assign mem_p0_l8_addr = rr_stream_0_word_lane[8];
        assign mem_p0_l8_wdata = rr_stream_0_wdata_lane[8];
        assign mem_p0_l9_valid = rr_stream_0_fire;
        assign mem_p0_l9_addr = rr_stream_0_word_lane[9];
        assign mem_p0_l9_wdata = rr_stream_0_wdata_lane[9];
        assign mem_p0_l10_valid = rr_stream_0_fire;
        assign mem_p0_l10_addr = rr_stream_0_word_lane[10];
        assign mem_p0_l10_wdata = rr_stream_0_wdata_lane[10];
        assign mem_p0_l11_valid = rr_stream_0_fire;
        assign mem_p0_l11_addr = rr_stream_0_word_lane[11];
        assign mem_p0_l11_wdata = rr_stream_0_wdata_lane[11];
        assign mem_p0_l12_valid = rr_stream_0_fire;
        assign mem_p0_l12_addr = rr_stream_0_word_lane[12];
        assign mem_p0_l12_wdata = rr_stream_0_wdata_lane[12];
        assign mem_p0_l13_valid = rr_stream_0_fire;
        assign mem_p0_l13_addr = rr_stream_0_word_lane[13];
        assign mem_p0_l13_wdata = rr_stream_0_wdata_lane[13];
        assign mem_p0_l14_valid = rr_stream_0_fire;
        assign mem_p0_l14_addr = rr_stream_0_word_lane[14];
        assign mem_p0_l14_wdata = rr_stream_0_wdata_lane[14];
        assign mem_p0_l15_valid = rr_stream_0_fire;
        assign mem_p0_l15_addr = rr_stream_0_word_lane[15];
        assign mem_p0_l15_wdata = rr_stream_0_wdata_lane[15];
        always @(posedge clk) begin
            if (!rst_n) begin
                rr_control_clock <= 6'd0;
                rr_control_g0_d0 <= 6'd0;
                rr_control_g0_d1 <= 1'd0;
                rr_control_g1_d0 <= 1'd0;
                rr_trace_running <= 1'd0;
            end else begin
                rr_control_clock <= (rr_trace_active ? (rr_trace_clear ? 6'd0 : rr_control_clock_next) : rr_control_clock);
                rr_control_g0_d0 <= (rr_trace_active ? (rr_trace_clear ? 6'd0 : rr_control_g0_d0_next) : rr_control_g0_d0);
                rr_control_g0_d1 <= (rr_trace_active ? (rr_trace_clear ? 1'd0 : rr_control_g0_d1_next) : rr_control_g0_d1);
                rr_control_g1_d0 <= (rr_trace_active ? (rr_trace_clear ? 1'd0 : rr_control_g1_d0_next) : rr_control_g1_d0);
                rr_trace_running <= (rr_trace_start ? (!rr_trace_last_cycle) : ((rr_trace_running & rr_trace_last_cycle) ? 1'd0 : rr_trace_running));
            end
        end
    end
    `ifndef SYNTHESIS
    always @(posedge clk) begin
        if (rst_n && !((!(shape_wrapper_0_iv_c0_s0_launch & shape_wrapper_0_iv_c0_s0_active)))) $fatal(1, "invocation contract shape_wrapper_0");
        if (rst_n && !((!(shape_wrapper_0_iv_c0_s1_launch & shape_wrapper_0_iv_c0_s1_active)))) $fatal(1, "invocation contract shape_wrapper_0");
    end
    `endif
    assign mem_p0_event = rr_shape_context_0_0.mem_p0_event;
    assign mem_p0_l0_basis_valid = rr_shape_context_0_0.mem_p0_l0_basis_valid;
    assign mem_p0_l0_basis_addr = rr_shape_context_0_0.mem_p0_l0_basis_addr;
    assign mem_p0_l0_valid = rr_shape_context_0_0.mem_p0_l0_valid;
    assign mem_p0_l0_addr = rr_shape_context_0_0.mem_p0_l0_addr;
    assign mem_p0_l0_wdata = rr_shape_context_0_0.mem_p0_l0_wdata;
    assign mem_p0_l1_valid = rr_shape_context_0_0.mem_p0_l1_valid;
    assign mem_p0_l1_addr = rr_shape_context_0_0.mem_p0_l1_addr;
    assign mem_p0_l1_wdata = rr_shape_context_0_0.mem_p0_l1_wdata;
    assign mem_p0_l2_valid = rr_shape_context_0_0.mem_p0_l2_valid;
    assign mem_p0_l2_addr = rr_shape_context_0_0.mem_p0_l2_addr;
    assign mem_p0_l2_wdata = rr_shape_context_0_0.mem_p0_l2_wdata;
    assign mem_p0_l3_valid = rr_shape_context_0_0.mem_p0_l3_valid;
    assign mem_p0_l3_addr = rr_shape_context_0_0.mem_p0_l3_addr;
    assign mem_p0_l3_wdata = rr_shape_context_0_0.mem_p0_l3_wdata;
    assign mem_p0_l4_valid = rr_shape_context_0_0.mem_p0_l4_valid;
    assign mem_p0_l4_addr = rr_shape_context_0_0.mem_p0_l4_addr;
    assign mem_p0_l4_wdata = rr_shape_context_0_0.mem_p0_l4_wdata;
    assign mem_p0_l5_valid = rr_shape_context_0_0.mem_p0_l5_valid;
    assign mem_p0_l5_addr = rr_shape_context_0_0.mem_p0_l5_addr;
    assign mem_p0_l5_wdata = rr_shape_context_0_0.mem_p0_l5_wdata;
    assign mem_p0_l6_valid = rr_shape_context_0_0.mem_p0_l6_valid;
    assign mem_p0_l6_addr = rr_shape_context_0_0.mem_p0_l6_addr;
    assign mem_p0_l6_wdata = rr_shape_context_0_0.mem_p0_l6_wdata;
    assign mem_p0_l7_valid = rr_shape_context_0_0.mem_p0_l7_valid;
    assign mem_p0_l7_addr = rr_shape_context_0_0.mem_p0_l7_addr;
    assign mem_p0_l7_wdata = rr_shape_context_0_0.mem_p0_l7_wdata;
    assign mem_p0_l8_valid = rr_shape_context_0_0.mem_p0_l8_valid;
    assign mem_p0_l8_addr = rr_shape_context_0_0.mem_p0_l8_addr;
    assign mem_p0_l8_wdata = rr_shape_context_0_0.mem_p0_l8_wdata;
    assign mem_p0_l9_valid = rr_shape_context_0_0.mem_p0_l9_valid;
    assign mem_p0_l9_addr = rr_shape_context_0_0.mem_p0_l9_addr;
    assign mem_p0_l9_wdata = rr_shape_context_0_0.mem_p0_l9_wdata;
    assign mem_p0_l10_valid = rr_shape_context_0_0.mem_p0_l10_valid;
    assign mem_p0_l10_addr = rr_shape_context_0_0.mem_p0_l10_addr;
    assign mem_p0_l10_wdata = rr_shape_context_0_0.mem_p0_l10_wdata;
    assign mem_p0_l11_valid = rr_shape_context_0_0.mem_p0_l11_valid;
    assign mem_p0_l11_addr = rr_shape_context_0_0.mem_p0_l11_addr;
    assign mem_p0_l11_wdata = rr_shape_context_0_0.mem_p0_l11_wdata;
    assign mem_p0_l12_valid = rr_shape_context_0_0.mem_p0_l12_valid;
    assign mem_p0_l12_addr = rr_shape_context_0_0.mem_p0_l12_addr;
    assign mem_p0_l12_wdata = rr_shape_context_0_0.mem_p0_l12_wdata;
    assign mem_p0_l13_valid = rr_shape_context_0_0.mem_p0_l13_valid;
    assign mem_p0_l13_addr = rr_shape_context_0_0.mem_p0_l13_addr;
    assign mem_p0_l13_wdata = rr_shape_context_0_0.mem_p0_l13_wdata;
    assign mem_p0_l14_valid = rr_shape_context_0_0.mem_p0_l14_valid;
    assign mem_p0_l14_addr = rr_shape_context_0_0.mem_p0_l14_addr;
    assign mem_p0_l14_wdata = rr_shape_context_0_0.mem_p0_l14_wdata;
    assign mem_p0_l15_valid = rr_shape_context_0_0.mem_p0_l15_valid;
    assign mem_p0_l15_addr = rr_shape_context_0_0.mem_p0_l15_addr;
    assign mem_p0_l15_wdata = rr_shape_context_0_0.mem_p0_l15_wdata;
    assign done = shape_wrapper_0_iv_done;
    assign ret = 0;
    wire [4:0] bank_1052_p0_command_source0_addr = (mem_p0_l0_addr >> 4);
    assign bank_1052_p0_en = mem_p0_l0_valid;
    assign bank_1052_p0_we = mem_p0_l0_valid;
    assign bank_1052_p0_addr = bank_1052_p0_command_source0_addr;
    assign bank_1052_p0_wdata = mem_p0_l0_wdata;
    assign bank_1052_p0_be = 1'd1;
    wire [4:0] bank_1053_p0_command_source0_addr = (mem_p0_l1_addr >> 4);
    assign bank_1053_p0_en = mem_p0_l1_valid;
    assign bank_1053_p0_we = mem_p0_l1_valid;
    assign bank_1053_p0_addr = bank_1053_p0_command_source0_addr;
    assign bank_1053_p0_wdata = mem_p0_l1_wdata;
    assign bank_1053_p0_be = 1'd1;
    wire [4:0] bank_1054_p0_command_source0_addr = (mem_p0_l2_addr >> 4);
    assign bank_1054_p0_en = mem_p0_l2_valid;
    assign bank_1054_p0_we = mem_p0_l2_valid;
    assign bank_1054_p0_addr = bank_1054_p0_command_source0_addr;
    assign bank_1054_p0_wdata = mem_p0_l2_wdata;
    assign bank_1054_p0_be = 1'd1;
    wire [4:0] bank_1055_p0_command_source0_addr = (mem_p0_l3_addr >> 4);
    assign bank_1055_p0_en = mem_p0_l3_valid;
    assign bank_1055_p0_we = mem_p0_l3_valid;
    assign bank_1055_p0_addr = bank_1055_p0_command_source0_addr;
    assign bank_1055_p0_wdata = mem_p0_l3_wdata;
    assign bank_1055_p0_be = 1'd1;
    wire [4:0] bank_1056_p0_command_source0_addr = (mem_p0_l4_addr >> 4);
    assign bank_1056_p0_en = mem_p0_l4_valid;
    assign bank_1056_p0_we = mem_p0_l4_valid;
    assign bank_1056_p0_addr = bank_1056_p0_command_source0_addr;
    assign bank_1056_p0_wdata = mem_p0_l4_wdata;
    assign bank_1056_p0_be = 1'd1;
    wire [4:0] bank_1057_p0_command_source0_addr = (mem_p0_l5_addr >> 4);
    assign bank_1057_p0_en = mem_p0_l5_valid;
    assign bank_1057_p0_we = mem_p0_l5_valid;
    assign bank_1057_p0_addr = bank_1057_p0_command_source0_addr;
    assign bank_1057_p0_wdata = mem_p0_l5_wdata;
    assign bank_1057_p0_be = 1'd1;
    wire [4:0] bank_1058_p0_command_source0_addr = (mem_p0_l6_addr >> 4);
    assign bank_1058_p0_en = mem_p0_l6_valid;
    assign bank_1058_p0_we = mem_p0_l6_valid;
    assign bank_1058_p0_addr = bank_1058_p0_command_source0_addr;
    assign bank_1058_p0_wdata = mem_p0_l6_wdata;
    assign bank_1058_p0_be = 1'd1;
    wire [4:0] bank_1059_p0_command_source0_addr = (mem_p0_l7_addr >> 4);
    assign bank_1059_p0_en = mem_p0_l7_valid;
    assign bank_1059_p0_we = mem_p0_l7_valid;
    assign bank_1059_p0_addr = bank_1059_p0_command_source0_addr;
    assign bank_1059_p0_wdata = mem_p0_l7_wdata;
    assign bank_1059_p0_be = 1'd1;
    wire [4:0] bank_1060_p0_command_source0_addr = (mem_p0_l8_addr >> 4);
    assign bank_1060_p0_en = mem_p0_l8_valid;
    assign bank_1060_p0_we = mem_p0_l8_valid;
    assign bank_1060_p0_addr = bank_1060_p0_command_source0_addr;
    assign bank_1060_p0_wdata = mem_p0_l8_wdata;
    assign bank_1060_p0_be = 1'd1;
    wire [4:0] bank_1061_p0_command_source0_addr = (mem_p0_l9_addr >> 4);
    assign bank_1061_p0_en = mem_p0_l9_valid;
    assign bank_1061_p0_we = mem_p0_l9_valid;
    assign bank_1061_p0_addr = bank_1061_p0_command_source0_addr;
    assign bank_1061_p0_wdata = mem_p0_l9_wdata;
    assign bank_1061_p0_be = 1'd1;
    wire [4:0] bank_1062_p0_command_source0_addr = (mem_p0_l10_addr >> 4);
    assign bank_1062_p0_en = mem_p0_l10_valid;
    assign bank_1062_p0_we = mem_p0_l10_valid;
    assign bank_1062_p0_addr = bank_1062_p0_command_source0_addr;
    assign bank_1062_p0_wdata = mem_p0_l10_wdata;
    assign bank_1062_p0_be = 1'd1;
    wire [4:0] bank_1063_p0_command_source0_addr = (mem_p0_l11_addr >> 4);
    assign bank_1063_p0_en = mem_p0_l11_valid;
    assign bank_1063_p0_we = mem_p0_l11_valid;
    assign bank_1063_p0_addr = bank_1063_p0_command_source0_addr;
    assign bank_1063_p0_wdata = mem_p0_l11_wdata;
    assign bank_1063_p0_be = 1'd1;
    wire [4:0] bank_1064_p0_command_source0_addr = (mem_p0_l12_addr >> 4);
    assign bank_1064_p0_en = mem_p0_l12_valid;
    assign bank_1064_p0_we = mem_p0_l12_valid;
    assign bank_1064_p0_addr = bank_1064_p0_command_source0_addr;
    assign bank_1064_p0_wdata = mem_p0_l12_wdata;
    assign bank_1064_p0_be = 1'd1;
    wire [4:0] bank_1065_p0_command_source0_addr = (mem_p0_l13_addr >> 4);
    assign bank_1065_p0_en = mem_p0_l13_valid;
    assign bank_1065_p0_we = mem_p0_l13_valid;
    assign bank_1065_p0_addr = bank_1065_p0_command_source0_addr;
    assign bank_1065_p0_wdata = mem_p0_l13_wdata;
    assign bank_1065_p0_be = 1'd1;
    wire [4:0] bank_1066_p0_command_source0_addr = (mem_p0_l14_addr >> 4);
    assign bank_1066_p0_en = mem_p0_l14_valid;
    assign bank_1066_p0_we = mem_p0_l14_valid;
    assign bank_1066_p0_addr = bank_1066_p0_command_source0_addr;
    assign bank_1066_p0_wdata = mem_p0_l14_wdata;
    assign bank_1066_p0_be = 1'd1;
    wire [4:0] bank_1067_p0_command_source0_addr = (mem_p0_l15_addr >> 4);
    assign bank_1067_p0_en = mem_p0_l15_valid;
    assign bank_1067_p0_we = mem_p0_l15_valid;
    assign bank_1067_p0_addr = bank_1067_p0_command_source0_addr;
    assign bank_1067_p0_wdata = mem_p0_l15_wdata;
    assign bank_1067_p0_be = 1'd1;
    always @(posedge clk) begin
        if (!rst_n) begin
            shape_wrapper_0_iv_c0_slot <= 1'd0;
            shape_wrapper_0_iv_c0_s0_active <= 1'd0;
            shape_wrapper_0_iv_c0_s0_age <= 6'd0;
            shape_wrapper_0_iv_c0_s1_active <= 1'd0;
            shape_wrapper_0_iv_c0_s1_age <= 6'd0;
            shape_wrapper_0_iv_done <= 1'd0;
        end else begin
            shape_wrapper_0_iv_c0_slot <= (start ? (($unsigned(shape_wrapper_0_iv_c0_slot) == $unsigned(1'd1)) ? 1'd0 : (shape_wrapper_0_iv_c0_slot + 1'd1)) : shape_wrapper_0_iv_c0_slot);
            shape_wrapper_0_iv_c0_s0_active <= (shape_wrapper_0_iv_c0_s0_launch ? 1'd1 : (shape_wrapper_0_iv_c0_s0_active & (!($unsigned({{58{1'b0}}, shape_wrapper_0_iv_c0_s0_age}) == $unsigned(64'd32)))));
            shape_wrapper_0_iv_c0_s0_age <= (shape_wrapper_0_iv_c0_s0_launch ? 6'd1 : ((shape_wrapper_0_iv_c0_s0_active & (!($unsigned({{58{1'b0}}, shape_wrapper_0_iv_c0_s0_age}) == $unsigned(64'd32)))) ? (shape_wrapper_0_iv_c0_s0_age + 6'd1) : shape_wrapper_0_iv_c0_s0_age));
            shape_wrapper_0_iv_c0_s1_active <= (shape_wrapper_0_iv_c0_s1_launch ? 1'd1 : (shape_wrapper_0_iv_c0_s1_active & (!($unsigned({{58{1'b0}}, shape_wrapper_0_iv_c0_s1_age}) == $unsigned(64'd32)))));
            shape_wrapper_0_iv_c0_s1_age <= (shape_wrapper_0_iv_c0_s1_launch ? 6'd1 : ((shape_wrapper_0_iv_c0_s1_active & (!($unsigned({{58{1'b0}}, shape_wrapper_0_iv_c0_s1_age}) == $unsigned(64'd32)))) ? (shape_wrapper_0_iv_c0_s1_age + 6'd1) : shape_wrapper_0_iv_c0_s1_age));
            shape_wrapper_0_iv_done <= ((shape_wrapper_0_iv_c0_s0_active & ($unsigned({{58{1'b0}}, shape_wrapper_0_iv_c0_s0_age}) == $unsigned(64'd32))) | (shape_wrapper_0_iv_c0_s1_active & ($unsigned({{58{1'b0}}, shape_wrapper_0_iv_c0_s1_age}) == $unsigned(64'd32))));
        end
    end
    assign event_memory_0 = mem_p0_event;
endmodule

module siderix_kernel__siderix_operator_f1_d10 (
    input clk,
    input rst_n,
    input start,
    output done,
    output ret,
    input [8:0] in_param_0,
    output bank_1052_p0_en,
    output bank_1052_p0_we,
    output bank_1052_p0_be,
    output [4:0] bank_1052_p0_addr,
    output bank_1052_p0_wdata,
    input bank_1052_p0_rdata,
    output bank_1053_p0_en,
    output bank_1053_p0_we,
    output bank_1053_p0_be,
    output [4:0] bank_1053_p0_addr,
    output bank_1053_p0_wdata,
    input bank_1053_p0_rdata,
    output bank_1054_p0_en,
    output bank_1054_p0_we,
    output bank_1054_p0_be,
    output [4:0] bank_1054_p0_addr,
    output bank_1054_p0_wdata,
    input bank_1054_p0_rdata,
    output bank_1055_p0_en,
    output bank_1055_p0_we,
    output bank_1055_p0_be,
    output [4:0] bank_1055_p0_addr,
    output bank_1055_p0_wdata,
    input bank_1055_p0_rdata,
    output bank_1056_p0_en,
    output bank_1056_p0_we,
    output bank_1056_p0_be,
    output [4:0] bank_1056_p0_addr,
    output bank_1056_p0_wdata,
    input bank_1056_p0_rdata,
    output bank_1057_p0_en,
    output bank_1057_p0_we,
    output bank_1057_p0_be,
    output [4:0] bank_1057_p0_addr,
    output bank_1057_p0_wdata,
    input bank_1057_p0_rdata,
    output bank_1058_p0_en,
    output bank_1058_p0_we,
    output bank_1058_p0_be,
    output [4:0] bank_1058_p0_addr,
    output bank_1058_p0_wdata,
    input bank_1058_p0_rdata,
    output bank_1059_p0_en,
    output bank_1059_p0_we,
    output bank_1059_p0_be,
    output [4:0] bank_1059_p0_addr,
    output bank_1059_p0_wdata,
    input bank_1059_p0_rdata,
    output bank_1060_p0_en,
    output bank_1060_p0_we,
    output bank_1060_p0_be,
    output [4:0] bank_1060_p0_addr,
    output bank_1060_p0_wdata,
    input bank_1060_p0_rdata,
    output bank_1061_p0_en,
    output bank_1061_p0_we,
    output bank_1061_p0_be,
    output [4:0] bank_1061_p0_addr,
    output bank_1061_p0_wdata,
    input bank_1061_p0_rdata,
    output bank_1062_p0_en,
    output bank_1062_p0_we,
    output bank_1062_p0_be,
    output [4:0] bank_1062_p0_addr,
    output bank_1062_p0_wdata,
    input bank_1062_p0_rdata,
    output bank_1063_p0_en,
    output bank_1063_p0_we,
    output bank_1063_p0_be,
    output [4:0] bank_1063_p0_addr,
    output bank_1063_p0_wdata,
    input bank_1063_p0_rdata,
    output bank_1064_p0_en,
    output bank_1064_p0_we,
    output bank_1064_p0_be,
    output [4:0] bank_1064_p0_addr,
    output bank_1064_p0_wdata,
    input bank_1064_p0_rdata,
    output bank_1065_p0_en,
    output bank_1065_p0_we,
    output bank_1065_p0_be,
    output [4:0] bank_1065_p0_addr,
    output bank_1065_p0_wdata,
    input bank_1065_p0_rdata,
    output bank_1066_p0_en,
    output bank_1066_p0_we,
    output bank_1066_p0_be,
    output [4:0] bank_1066_p0_addr,
    output bank_1066_p0_wdata,
    input bank_1066_p0_rdata,
    output bank_1067_p0_en,
    output bank_1067_p0_we,
    output bank_1067_p0_be,
    output [4:0] bank_1067_p0_addr,
    output bank_1067_p0_wdata,
    input bank_1067_p0_rdata,
    output event_memory_0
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
    `endif
    wire [0:0] mem_p0_event;
    wire [0:0] mem_p0_l0_valid;
    wire [8:0] mem_p0_l0_addr;
    wire [0:0] mem_p0_l0_wdata;
    wire [8:0] shape_wrapper_0_input_0 = in_param_0;
    `ifdef SIDERIX_OBSERVE
    assign rr_shape_context_0_0.siderix_observe = siderix_observe;
    assign rr_shape_context_0_0.siderix_clock = siderix_clock;
    assign rr_shape_context_0_0.siderix_transcript = siderix_transcript;
    always_comb rr_shape_context_0_0.siderix_process = siderix_process;
    always_comb rr_shape_context_0_0.siderix_input_0 = siderix_input_0;
    `endif
    reg shape_wrapper_0_iv_c0_slot;
    reg shape_wrapper_0_iv_c0_s0_active;
    reg shape_wrapper_0_iv_c0_s0_age;
    reg shape_wrapper_0_iv_c0_s1_active;
    reg shape_wrapper_0_iv_c0_s1_age;
    reg shape_wrapper_0_iv_done;
    wire shape_wrapper_0_iv_c0_s0_launch = (start & (!shape_wrapper_0_iv_c0_slot));
    wire shape_wrapper_0_iv_c0_s1_launch = (start & ($unsigned(shape_wrapper_0_iv_c0_slot) == $unsigned(1'd1)));
    wire [3:0] mem_p0_l0_decode_position = (mem_p0_l0_addr & 15);
    if (1) begin : rr_shape_context_0_0
        wire issue;
        assign issue = start;
        wire [8:0] in_param_0;
        assign in_param_0 = shape_wrapper_0_input_0;
        wire [0:0] mem_p0_event;
        wire [0:0] mem_p0_l0_valid;
        wire [8:0] mem_p0_l0_addr;
        wire [0:0] mem_p0_l0_wdata;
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
        `endif
        wire [0:0] rr_trace_start;
        wire [8:0] rr_node_0_in0;
        wire [9:0] rr_stream_0_in0;
        wire [7:0] rr_stream_0_in1;
        localparam integer RR_TRIP_RR_COUNTER_0 = 1;
        wire [0:0] rr_trace_cycle_now;
        wire shape_invocation_running;
        wire shape_invocation_active;
        wire [0:0] shape_invocation_cycle;
        reg [0:0]rr_control_clock;
        reg [0:0]rr_control_g0_d0;
        reg [0:0]rr_control_g1_d0;
        reg [0:0]rr_trace_running;
        wire [0:0]rr_control_w3;
        wire [0:0]rr_control_w4;
        wire [0:0]rr_control_w8;
        wire [0:0]rr_control_w13;
        wire [0:0]rr_control_w14;
        wire [0:0]rr_control_now;
        wire [0:0]rr_trace_active;
        wire [0:0]rr_trace_last_cycle;
        wire [0:0]rr_trace_step;
        wire [0:0]rr_trace_clear;
        wire [0:0]rr_control_clock_next;
        wire [0:0]rr_control_g0_d0_next;
        wire [0:0]rr_control_g1_d0_next;
        wire [0:0]rr_phase_request_p0;
        wire [0:0]rr_phase_fire_p0;
        wire [0:0]rr_phase_request_p1;
        wire [0:0]rr_phase_fire_p1;
        wire [0:0]rr_phase_request_p2;
        wire [0:0]rr_phase_fire_p2;
        wire [0:0]rr_phase_request_p3;
        wire [0:0]rr_phase_fire_p3;
        wire rr_counter_0;

        wire [9:0] rr_stream_0_word_lane [0:0];
        wire rr_stream_0_fire;
        wire [0:0]rr_stream_0_wdata;

        wire [9:0] rr_node_0_y;
        wire rr_node_0_en;
        wire rr_node_0_rst;

        assign rr_stream_0_word_lane[0] = rr_stream_0_in0;

        assign rr_node_0_y[0 +: 10] = $signed({1'b0, rr_node_0_in0});
        assign rr_node_0_in0 = in_param_0;
        assign rr_stream_0_in0 = rr_node_0_y;
        assign rr_stream_0_in1 = 8'h01;
        assign rr_trace_start = issue;
        assign rr_trace_cycle_now = rr_control_now;
        assign shape_invocation_running = rr_trace_running;
        assign shape_invocation_active = rr_trace_active;
        assign shape_invocation_cycle = rr_trace_cycle_now;
        assign rr_control_w3 = ($unsigned({{31{1'b0}}, rr_control_g0_d0}) < $unsigned(32'd1));
        assign rr_control_w4 = ((!($unsigned(rr_control_clock) < $unsigned(1'd1))) & ($unsigned({{31{1'b0}}, rr_control_g1_d0}) < $unsigned(32'd1)));
        assign rr_control_w8 = (!($unsigned(rr_control_clock) < $unsigned(1'd1)));
        assign rr_control_w13 = (rr_trace_start ? 1'd1 : (rr_control_w3 & (!rr_control_g0_d0)));
        assign rr_control_w14 = (rr_trace_start ? 1'd0 : (rr_control_w4 & (!rr_control_g1_d0)));
        assign rr_control_now = (rr_trace_start ? 1'd0 : rr_control_clock);
        assign rr_trace_active = (rr_trace_start | rr_trace_running);
        assign rr_trace_last_cycle = (rr_trace_active & ($unsigned(({{1{1'b0}}, rr_control_now} + 2'd1)) == $unsigned(2'd2)));
        assign rr_trace_step = rr_trace_active;
        assign rr_trace_clear = ((!rr_trace_start) & rr_trace_last_cycle);
        assign rr_control_clock_next = (rr_control_now + 1'd1);
        assign rr_control_g0_d0_next = (rr_trace_start ? 1'd1 : (($unsigned(rr_control_g0_d0) == $unsigned(1'd1)) ? rr_control_g0_d0 : (rr_control_g0_d0 + 1'd1)));
        assign rr_control_g1_d0_next = (rr_trace_start ? 1'd0 : (rr_control_w8 ? (($unsigned(rr_control_g1_d0) == $unsigned(1'd1)) ? rr_control_g1_d0 : (rr_control_g1_d0 + 1'd1)) : 1'd0));
        assign rr_phase_request_p0 = 1'd0;
        assign rr_phase_fire_p0 = 1'd0;
        assign rr_phase_request_p1 = (rr_trace_active & rr_control_w13);
        assign rr_phase_fire_p1 = rr_phase_request_p1;
        assign rr_phase_request_p2 = (rr_trace_active & rr_control_w14);
        assign rr_phase_fire_p2 = rr_phase_request_p2;
        assign rr_phase_request_p3 = 1'd0;
        assign rr_phase_fire_p3 = 1'd0;
        assign rr_counter_0 = 32'd0;

        assign rr_stream_0_fire = rr_phase_fire_p1;
        wire [7:0]rr_stream_0_wdata_input;
        assign rr_stream_0_wdata_input = 8'h01;
        wire [7:0]rr_stream_0_wdata_source;
        assign rr_stream_0_wdata_source = rr_stream_0_wdata_input;
        wire [0:0]rr_stream_0_wdata_converted;
        assign rr_stream_0_wdata_converted = $unsigned(8'd0 | $unsigned(rr_stream_0_wdata_source[0]));
        assign rr_stream_0_wdata = rr_stream_0_wdata_converted;
        assign rr_node_0_en = 0;
        assign rr_node_0_rst = 0;
        assign mem_p0_event = rr_stream_0_fire;
        assign mem_p0_l0_valid = rr_stream_0_fire;
        assign mem_p0_l0_addr = rr_stream_0_word_lane[0];
        assign mem_p0_l0_wdata = rr_stream_0_wdata;
        always @(posedge clk) begin
            if (!rst_n) begin
                rr_control_clock <= 1'd0;
                rr_control_g0_d0 <= 1'd0;
                rr_control_g1_d0 <= 1'd0;
                rr_trace_running <= 1'd0;
            end else begin
                rr_control_clock <= (rr_trace_active ? (rr_trace_clear ? 1'd0 : rr_control_clock_next) : rr_control_clock);
                rr_control_g0_d0 <= (rr_trace_active ? (rr_trace_clear ? 1'd0 : rr_control_g0_d0_next) : rr_control_g0_d0);
                rr_control_g1_d0 <= (rr_trace_active ? (rr_trace_clear ? 1'd0 : rr_control_g1_d0_next) : rr_control_g1_d0);
                rr_trace_running <= (rr_trace_start ? (!rr_trace_last_cycle) : ((rr_trace_running & rr_trace_last_cycle) ? 1'd0 : rr_trace_running));
            end
        end
    end
    `ifndef SYNTHESIS
    always @(posedge clk) begin
        if (rst_n && !((!(shape_wrapper_0_iv_c0_s0_launch & shape_wrapper_0_iv_c0_s0_active)))) $fatal(1, "invocation contract shape_wrapper_0");
        if (rst_n && !((!(shape_wrapper_0_iv_c0_s1_launch & shape_wrapper_0_iv_c0_s1_active)))) $fatal(1, "invocation contract shape_wrapper_0");
    end
    `endif
    assign mem_p0_event = rr_shape_context_0_0.mem_p0_event;
    assign mem_p0_l0_valid = rr_shape_context_0_0.mem_p0_l0_valid;
    assign mem_p0_l0_addr = rr_shape_context_0_0.mem_p0_l0_addr;
    assign mem_p0_l0_wdata = rr_shape_context_0_0.mem_p0_l0_wdata;
    assign done = shape_wrapper_0_iv_done;
    assign ret = 0;
    wire [0:0] bank_1052_p0_command_source0_en = (mem_p0_l0_valid && (!(|{mem_p0_l0_decode_position[3:3], mem_p0_l0_decode_position[2:2], mem_p0_l0_decode_position[1:1], mem_p0_l0_decode_position[0:0]})));
    wire [4:0] bank_1052_p0_command_source0_addr = (mem_p0_l0_addr >> 4);
    assign bank_1052_p0_en = bank_1052_p0_command_source0_en;
    assign bank_1052_p0_we = bank_1052_p0_command_source0_en;
    assign bank_1052_p0_addr = bank_1052_p0_command_source0_addr;
    assign bank_1052_p0_wdata = mem_p0_l0_wdata;
    assign bank_1052_p0_be = 1'd1;
    wire [0:0] bank_1053_p0_command_source0_en = mem_p0_l0_valid && (($unsigned({mem_p0_l0_decode_position[3:3], mem_p0_l0_decode_position[2:2], mem_p0_l0_decode_position[1:1], mem_p0_l0_decode_position[0:0]}) == $unsigned(4'd1)));
    wire [4:0] bank_1053_p0_command_source0_addr = (mem_p0_l0_addr >> 4);
    assign bank_1053_p0_en = bank_1053_p0_command_source0_en;
    assign bank_1053_p0_we = bank_1053_p0_command_source0_en;
    assign bank_1053_p0_addr = bank_1053_p0_command_source0_addr;
    assign bank_1053_p0_wdata = mem_p0_l0_wdata;
    assign bank_1053_p0_be = 1'd1;
    wire [0:0] bank_1054_p0_command_source0_en = mem_p0_l0_valid && (($unsigned({mem_p0_l0_decode_position[3:3], mem_p0_l0_decode_position[2:2], mem_p0_l0_decode_position[1:1], mem_p0_l0_decode_position[0:0]}) == $unsigned(4'd2)));
    wire [4:0] bank_1054_p0_command_source0_addr = (mem_p0_l0_addr >> 4);
    assign bank_1054_p0_en = bank_1054_p0_command_source0_en;
    assign bank_1054_p0_we = bank_1054_p0_command_source0_en;
    assign bank_1054_p0_addr = bank_1054_p0_command_source0_addr;
    assign bank_1054_p0_wdata = mem_p0_l0_wdata;
    assign bank_1054_p0_be = 1'd1;
    wire [0:0] bank_1055_p0_command_source0_en = mem_p0_l0_valid && (($unsigned({mem_p0_l0_decode_position[3:3], mem_p0_l0_decode_position[2:2], mem_p0_l0_decode_position[1:1], mem_p0_l0_decode_position[0:0]}) == $unsigned(4'd3)));
    wire [4:0] bank_1055_p0_command_source0_addr = (mem_p0_l0_addr >> 4);
    assign bank_1055_p0_en = bank_1055_p0_command_source0_en;
    assign bank_1055_p0_we = bank_1055_p0_command_source0_en;
    assign bank_1055_p0_addr = bank_1055_p0_command_source0_addr;
    assign bank_1055_p0_wdata = mem_p0_l0_wdata;
    assign bank_1055_p0_be = 1'd1;
    wire [0:0] bank_1056_p0_command_source0_en = mem_p0_l0_valid && (($unsigned({mem_p0_l0_decode_position[3:3], mem_p0_l0_decode_position[2:2], mem_p0_l0_decode_position[1:1], mem_p0_l0_decode_position[0:0]}) == $unsigned(4'd4)));
    wire [4:0] bank_1056_p0_command_source0_addr = (mem_p0_l0_addr >> 4);
    assign bank_1056_p0_en = bank_1056_p0_command_source0_en;
    assign bank_1056_p0_we = bank_1056_p0_command_source0_en;
    assign bank_1056_p0_addr = bank_1056_p0_command_source0_addr;
    assign bank_1056_p0_wdata = mem_p0_l0_wdata;
    assign bank_1056_p0_be = 1'd1;
    wire [0:0] bank_1057_p0_command_source0_en = mem_p0_l0_valid && (($unsigned({mem_p0_l0_decode_position[3:3], mem_p0_l0_decode_position[2:2], mem_p0_l0_decode_position[1:1], mem_p0_l0_decode_position[0:0]}) == $unsigned(4'd5)));
    wire [4:0] bank_1057_p0_command_source0_addr = (mem_p0_l0_addr >> 4);
    assign bank_1057_p0_en = bank_1057_p0_command_source0_en;
    assign bank_1057_p0_we = bank_1057_p0_command_source0_en;
    assign bank_1057_p0_addr = bank_1057_p0_command_source0_addr;
    assign bank_1057_p0_wdata = mem_p0_l0_wdata;
    assign bank_1057_p0_be = 1'd1;
    wire [0:0] bank_1058_p0_command_source0_en = mem_p0_l0_valid && (($unsigned({mem_p0_l0_decode_position[3:3], mem_p0_l0_decode_position[2:2], mem_p0_l0_decode_position[1:1], mem_p0_l0_decode_position[0:0]}) == $unsigned(4'd6)));
    wire [4:0] bank_1058_p0_command_source0_addr = (mem_p0_l0_addr >> 4);
    assign bank_1058_p0_en = bank_1058_p0_command_source0_en;
    assign bank_1058_p0_we = bank_1058_p0_command_source0_en;
    assign bank_1058_p0_addr = bank_1058_p0_command_source0_addr;
    assign bank_1058_p0_wdata = mem_p0_l0_wdata;
    assign bank_1058_p0_be = 1'd1;
    wire [0:0] bank_1059_p0_command_source0_en = mem_p0_l0_valid && (($unsigned({mem_p0_l0_decode_position[3:3], mem_p0_l0_decode_position[2:2], mem_p0_l0_decode_position[1:1], mem_p0_l0_decode_position[0:0]}) == $unsigned(4'd7)));
    wire [4:0] bank_1059_p0_command_source0_addr = (mem_p0_l0_addr >> 4);
    assign bank_1059_p0_en = bank_1059_p0_command_source0_en;
    assign bank_1059_p0_we = bank_1059_p0_command_source0_en;
    assign bank_1059_p0_addr = bank_1059_p0_command_source0_addr;
    assign bank_1059_p0_wdata = mem_p0_l0_wdata;
    assign bank_1059_p0_be = 1'd1;
    wire [0:0] bank_1060_p0_command_source0_en = mem_p0_l0_valid && (($unsigned({mem_p0_l0_decode_position[3:3], mem_p0_l0_decode_position[2:2], mem_p0_l0_decode_position[1:1], mem_p0_l0_decode_position[0:0]}) == $unsigned(4'd8)));
    wire [4:0] bank_1060_p0_command_source0_addr = (mem_p0_l0_addr >> 4);
    assign bank_1060_p0_en = bank_1060_p0_command_source0_en;
    assign bank_1060_p0_we = bank_1060_p0_command_source0_en;
    assign bank_1060_p0_addr = bank_1060_p0_command_source0_addr;
    assign bank_1060_p0_wdata = mem_p0_l0_wdata;
    assign bank_1060_p0_be = 1'd1;
    wire [0:0] bank_1061_p0_command_source0_en = mem_p0_l0_valid && (($unsigned({mem_p0_l0_decode_position[3:3], mem_p0_l0_decode_position[2:2], mem_p0_l0_decode_position[1:1], mem_p0_l0_decode_position[0:0]}) == $unsigned(4'd9)));
    wire [4:0] bank_1061_p0_command_source0_addr = (mem_p0_l0_addr >> 4);
    assign bank_1061_p0_en = bank_1061_p0_command_source0_en;
    assign bank_1061_p0_we = bank_1061_p0_command_source0_en;
    assign bank_1061_p0_addr = bank_1061_p0_command_source0_addr;
    assign bank_1061_p0_wdata = mem_p0_l0_wdata;
    assign bank_1061_p0_be = 1'd1;
    wire [0:0] bank_1062_p0_command_source0_en = mem_p0_l0_valid && (($unsigned({mem_p0_l0_decode_position[3:3], mem_p0_l0_decode_position[2:2], mem_p0_l0_decode_position[1:1], mem_p0_l0_decode_position[0:0]}) == $unsigned(4'd10)));
    wire [4:0] bank_1062_p0_command_source0_addr = (mem_p0_l0_addr >> 4);
    assign bank_1062_p0_en = bank_1062_p0_command_source0_en;
    assign bank_1062_p0_we = bank_1062_p0_command_source0_en;
    assign bank_1062_p0_addr = bank_1062_p0_command_source0_addr;
    assign bank_1062_p0_wdata = mem_p0_l0_wdata;
    assign bank_1062_p0_be = 1'd1;
    wire [0:0] bank_1063_p0_command_source0_en = mem_p0_l0_valid && (($unsigned({mem_p0_l0_decode_position[3:3], mem_p0_l0_decode_position[2:2], mem_p0_l0_decode_position[1:1], mem_p0_l0_decode_position[0:0]}) == $unsigned(4'd11)));
    wire [4:0] bank_1063_p0_command_source0_addr = (mem_p0_l0_addr >> 4);
    assign bank_1063_p0_en = bank_1063_p0_command_source0_en;
    assign bank_1063_p0_we = bank_1063_p0_command_source0_en;
    assign bank_1063_p0_addr = bank_1063_p0_command_source0_addr;
    assign bank_1063_p0_wdata = mem_p0_l0_wdata;
    assign bank_1063_p0_be = 1'd1;
    wire [0:0] bank_1064_p0_command_source0_en = mem_p0_l0_valid && (($unsigned({mem_p0_l0_decode_position[3:3], mem_p0_l0_decode_position[2:2], mem_p0_l0_decode_position[1:1], mem_p0_l0_decode_position[0:0]}) == $unsigned(4'd12)));
    wire [4:0] bank_1064_p0_command_source0_addr = (mem_p0_l0_addr >> 4);
    assign bank_1064_p0_en = bank_1064_p0_command_source0_en;
    assign bank_1064_p0_we = bank_1064_p0_command_source0_en;
    assign bank_1064_p0_addr = bank_1064_p0_command_source0_addr;
    assign bank_1064_p0_wdata = mem_p0_l0_wdata;
    assign bank_1064_p0_be = 1'd1;
    wire [0:0] bank_1065_p0_command_source0_en = mem_p0_l0_valid && (($unsigned({mem_p0_l0_decode_position[3:3], mem_p0_l0_decode_position[2:2], mem_p0_l0_decode_position[1:1], mem_p0_l0_decode_position[0:0]}) == $unsigned(4'd13)));
    wire [4:0] bank_1065_p0_command_source0_addr = (mem_p0_l0_addr >> 4);
    assign bank_1065_p0_en = bank_1065_p0_command_source0_en;
    assign bank_1065_p0_we = bank_1065_p0_command_source0_en;
    assign bank_1065_p0_addr = bank_1065_p0_command_source0_addr;
    assign bank_1065_p0_wdata = mem_p0_l0_wdata;
    assign bank_1065_p0_be = 1'd1;
    wire [0:0] bank_1066_p0_command_source0_en = mem_p0_l0_valid && (($unsigned({mem_p0_l0_decode_position[3:3], mem_p0_l0_decode_position[2:2], mem_p0_l0_decode_position[1:1], mem_p0_l0_decode_position[0:0]}) == $unsigned(4'd14)));
    wire [4:0] bank_1066_p0_command_source0_addr = (mem_p0_l0_addr >> 4);
    assign bank_1066_p0_en = bank_1066_p0_command_source0_en;
    assign bank_1066_p0_we = bank_1066_p0_command_source0_en;
    assign bank_1066_p0_addr = bank_1066_p0_command_source0_addr;
    assign bank_1066_p0_wdata = mem_p0_l0_wdata;
    assign bank_1066_p0_be = 1'd1;
    wire [0:0] bank_1067_p0_command_source0_en = mem_p0_l0_valid && (($unsigned({mem_p0_l0_decode_position[3:3], mem_p0_l0_decode_position[2:2], mem_p0_l0_decode_position[1:1], mem_p0_l0_decode_position[0:0]}) == $unsigned(4'd15)));
    wire [4:0] bank_1067_p0_command_source0_addr = (mem_p0_l0_addr >> 4);
    assign bank_1067_p0_en = bank_1067_p0_command_source0_en;
    assign bank_1067_p0_we = bank_1067_p0_command_source0_en;
    assign bank_1067_p0_addr = bank_1067_p0_command_source0_addr;
    assign bank_1067_p0_wdata = mem_p0_l0_wdata;
    assign bank_1067_p0_be = 1'd1;
    always @(posedge clk) begin
        if (!rst_n) begin
            shape_wrapper_0_iv_c0_slot <= 1'd0;
            shape_wrapper_0_iv_c0_s0_active <= 1'd0;
            shape_wrapper_0_iv_c0_s0_age <= 1'd0;
            shape_wrapper_0_iv_c0_s1_active <= 1'd0;
            shape_wrapper_0_iv_c0_s1_age <= 1'd0;
            shape_wrapper_0_iv_done <= 1'd0;
        end else begin
            shape_wrapper_0_iv_c0_slot <= (start ? (($unsigned(shape_wrapper_0_iv_c0_slot) == $unsigned(1'd1)) ? 1'd0 : (shape_wrapper_0_iv_c0_slot + 1'd1)) : shape_wrapper_0_iv_c0_slot);
            shape_wrapper_0_iv_c0_s0_active <= (shape_wrapper_0_iv_c0_s0_launch ? 1'd1 : (shape_wrapper_0_iv_c0_s0_active & (!($unsigned({{63{1'b0}}, shape_wrapper_0_iv_c0_s0_age}) == $unsigned(64'd1)))));
            shape_wrapper_0_iv_c0_s0_age <= (shape_wrapper_0_iv_c0_s0_launch ? 1'd1 : ((shape_wrapper_0_iv_c0_s0_active & (!($unsigned({{63{1'b0}}, shape_wrapper_0_iv_c0_s0_age}) == $unsigned(64'd1)))) ? (shape_wrapper_0_iv_c0_s0_age + 1'd1) : shape_wrapper_0_iv_c0_s0_age));
            shape_wrapper_0_iv_c0_s1_active <= (shape_wrapper_0_iv_c0_s1_launch ? 1'd1 : (shape_wrapper_0_iv_c0_s1_active & (!($unsigned({{63{1'b0}}, shape_wrapper_0_iv_c0_s1_age}) == $unsigned(64'd1)))));
            shape_wrapper_0_iv_c0_s1_age <= (shape_wrapper_0_iv_c0_s1_launch ? 1'd1 : ((shape_wrapper_0_iv_c0_s1_active & (!($unsigned({{63{1'b0}}, shape_wrapper_0_iv_c0_s1_age}) == $unsigned(64'd1)))) ? (shape_wrapper_0_iv_c0_s1_age + 1'd1) : shape_wrapper_0_iv_c0_s1_age));
            shape_wrapper_0_iv_done <= ((shape_wrapper_0_iv_c0_s0_active & ($unsigned({{63{1'b0}}, shape_wrapper_0_iv_c0_s0_age}) == $unsigned(64'd1))) | (shape_wrapper_0_iv_c0_s1_active & ($unsigned({{63{1'b0}}, shape_wrapper_0_iv_c0_s1_age}) == $unsigned(64'd1))));
        end
    end
    assign event_memory_0 = mem_p0_event;
endmodule

module siderix_kernel__siderix_operator_f1_d22 (
    input clk,
    input rst_n,
    input start,
    output reg done,
    output ret,
    input [3:0] in_param_0,
    input stream_pin_endpoint0_available,
    input stream_pin_endpoint0_handshake,
    output stream_pin_endpoint0_consume,
    input stream_pin_endpoint0_drained,
    input stream_pin_endpoint0_valid,
    output stream_pin_endpoint0_ready,
    output stream_pin_endpoint0_reserved,
    output stream_pin_endpoint0_quota,
    output stream_pin_endpoint0_enqueue,
    output stream_pin_endpoint0_release,
    output stream_pin_endpoint0_publication,
    input stream_pin_endpoint0_offer_credit,
    output [31:0] stream_pin_endpoint0_field0,
    output stream_pin_endpoint0_field1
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
    `endif
    `ifdef SIDERIX_OBSERVE
    string siderix_stream_stream_0;
    `endif
    localparam integer RR_TRIP_RR_COUNTER_0 = 1;
    reg [0:0]rr_trace_running;
    wire [0:0]rr_phase_fire_p1;
    wire [0:0] rr_trace_active = (start | rr_trace_running);

wire [31:0] rr_enqueue_p0_field0;
wire rr_enqueue_p0_field1;
assign stream_pin_endpoint0_consume = 1'd0;
assign stream_pin_endpoint0_ready = 1'd0;
assign stream_pin_endpoint0_reserved = 1'd0;
assign stream_pin_endpoint0_quota = 1'd0;
assign stream_pin_endpoint0_enqueue = rr_phase_fire_p1;
assign stream_pin_endpoint0_release = 1'd0;
assign stream_pin_endpoint0_publication = 1'd1;
assign stream_pin_endpoint0_field0 = rr_enqueue_p0_field0;
assign stream_pin_endpoint0_field1 = rr_enqueue_p0_field1;

    assign ret = 0;
    wire [0:0] rr_island_advance = ((!rr_trace_active) | stream_pin_endpoint0_offer_credit);
    assign rr_phase_fire_p1 = (rr_island_advance & rr_trace_active);

    wire [31:0] rr_stream_payload_0_field0_carrier = {28'd0, in_param_0};
    wire signed [31:0] rr_stream_payload_0_field0 = $unsigned($signed(rr_stream_payload_0_field0_carrier));
    wire rr_stream_payload_0_field1 = (32'h00000000) != 0;
assign rr_enqueue_p0_field0 = (rr_phase_fire_p1 ? rr_stream_payload_0_field0 : 32'd0);
assign rr_enqueue_p0_field1 = (rr_phase_fire_p1 ? rr_stream_payload_0_field1 : 1'd0);

    always @(posedge clk) begin
        if (!rst_n) begin
            rr_trace_running <= 1'd0;
            done <= 0;
        end else begin
            done <= (rr_trace_active && rr_island_advance && rr_trace_active);
            rr_trace_running <= (start ? ((!rr_trace_active) | (!rr_island_advance)) : ((rr_trace_running & (rr_island_advance & rr_trace_active)) ? 1'd0 : rr_trace_running));
        end
    end
endmodule

module siderix_kernel__siderix_operator_f1_d36 (
    input clk,
    input rst_n,
    input start,
    output reg done,
    output ret,
    input [31:0] in_param_0,
    output reg out_scalar_0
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
    `endif
    localparam integer RR_TRIP_RR_COUNTER_0 = 1;
    reg [0:0]rr_trace_running;
    wire [0:0] rr_trace_active = (start | rr_trace_running);

    wire [0:0] rr_node_0_y;

    wire [31:0] rr_node_0_in1_fit_src = 32'h0000001f;
    wire signed [4:0] rr_node_0_in1_fit = rr_node_0_in1_fit_src[0 +: 5];

    siderix_kernel__siderix_alu_shift #(
        .WIDTH(32),
        .SHIFT_W(5),
        .OUT_WIDTH(1),
        .OUTPUT_LATENCY(0),
        .FUNCTIONS(4)
    ) rr_node_0 (
        .clk(clk),
        .reset(!rst_n),
        .ce(1'b1),
        .sel(2'd2),
        .a(in_param_0),
        .shamt(rr_node_0_in1_fit),
        .y(rr_node_0_y)
    );
    assign ret = 0;

    always @(posedge clk) begin
        if (!rst_n) begin
            rr_trace_running <= 1'd0;
            done <= 0;
            out_scalar_0 <= 0;
        end else begin
            done <= (rr_trace_active && rr_trace_active);
            rr_trace_running <= (start ? (!rr_trace_active) : ((rr_trace_running & rr_trace_active) ? 1'd0 : rr_trace_running));
            if (((rr_trace_active) && (((1'd0 + 1'd1) == 1'd1))))
                out_scalar_0 <= rr_node_0_y;
        end
    end
endmodule

module siderix_kernel__siderix_operator_f0_d1000000001_service1_start (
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
    output [1:0] stream_pin_endpoint1_reserved,
    output [1:0] stream_pin_endpoint1_quota,
    output stream_pin_endpoint1_enqueue,
    output [1:0] stream_pin_endpoint1_release,
    output stream_pin_endpoint1_publication,
    input stream_pin_endpoint1_offer_credit,
    output [31:0] stream_pin_endpoint1_field0,
    output stream_pin_endpoint1_field1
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
    string siderix_stream_wave_in;
    string siderix_stream_m_axis_out;
    `endif
    // M14 kernel interface contract:
//   param `wave_in` (in, stream [32b, 1 field(s), 4B storage], axis, data=32b) → stream `wave_in`
//   param `m_axis_out` (out, stream [32b, 1 field(s), 4B storage], axis, data=32b, TLAST) → stream `m_axis_out`
//   control: ap_ctrl on axilite_subordinate (M14 stub: direct ports)

(* DONT_TOUCH = "TRUE" *)
reg scope_reset_n_q = 1'd0;
reg bank10_reset_ready_q = 1'd0;
reg [9:0] bank10_reset_cycle_q = 10'd0;
reg bank14_reset_ready_q = 1'd0;
reg [9:0] bank14_reset_cycle_q = 10'd0;
reg bank18_reset_ready_q = 1'd0;
reg [9:0] bank18_reset_cycle_q = 10'd0;
reg bank22_reset_ready_q = 1'd0;
reg [9:0] bank22_reset_cycle_q = 10'd0;
reg bank26_reset_ready_q = 1'd0;
reg [9:0] bank26_reset_cycle_q = 10'd0;
reg bank30_reset_ready_q = 1'd0;
reg [9:0] bank30_reset_cycle_q = 10'd0;
reg bank1024_reset_ready_q = 1'd0;
reg [10:0] bank1024_reset_cycle_q = 11'd0;
reg bank1025_reset_ready_q = 1'd0;
reg [10:0] bank1025_reset_cycle_q = 11'd0;
reg bank1026_reset_ready_q = 1'd0;
reg [10:0] bank1026_reset_cycle_q = 11'd0;
reg bank1027_reset_ready_q = 1'd0;
reg [10:0] bank1027_reset_cycle_q = 11'd0;
reg bank1028_reset_ready_q = 1'd0;
reg [10:0] bank1028_reset_cycle_q = 11'd0;
reg bank1029_reset_ready_q = 1'd0;
reg [10:0] bank1029_reset_cycle_q = 11'd0;
reg bank1030_reset_ready_q = 1'd0;
reg [10:0] bank1030_reset_cycle_q = 11'd0;
reg bank1031_reset_ready_q = 1'd0;
reg [10:0] bank1031_reset_cycle_q = 11'd0;
reg blk36_admission_first_q = 1'd1;
reg blk36_token_first_s0 = 1'd0;
reg blk36_token_first_s1 = 1'd0;
reg blk36_token_last_token_s0 = 1'd0;
reg blk36_token_last_token_s1 = 1'd0;
reg blk36_r0_pending_q = 1'd1;
reg blk37_admission_first_q = 1'd1;
reg blk37_token_first_s0 = 1'd0;
reg blk37_token_first_s1 = 1'd0;
reg blk37_token_first_s2 = 1'd0;
reg blk37_token_last_token_s0 = 1'd0;
reg blk37_token_last_token_s1 = 1'd0;
reg blk37_token_last_token_s2 = 1'd0;
reg blk37_r0_pending_q = 1'd1;
reg launch_seen_q = 1'd0;
reg blk1_r0_token_q = 1'd0;
reg blk4_r0_token_q = 1'd0;
reg blk5_r0_token_q = 1'd0;
reg blk6_r0_token_q = 1'd0;
reg blk7_r0_token_q = 1'd0;
reg blk8_r0_token_q = 1'd0;
reg blk10_r0_token_q = 1'd0;
reg blk11_r0_token_q = 1'd0;
reg blk13_r0_token_q = 1'd0;
reg blk14_r0_token_q = 1'd0;
reg blk15_r0_token_q = 1'd0;
reg blk16_r0_token_q = 1'd0;
reg blk18_r0_token_q = 1'd0;
reg blk20_r0_token_q = 1'd0;
reg blk23_r0_first_q = 1'd1;
reg blk23_r0_token_q = 1'd0;
reg blk24_r0_token_q = 1'd0;
reg blk26_r0_token_q = 1'd0;
reg blk27_r0_token_q = 1'd0;
reg blk28_r0_token_q = 1'd0;
reg blk29_r0_token_q = 1'd0;
reg blk30_r0_token_q = 1'd0;
reg blk31_r0_token_q = 1'd0;
reg blk32_r0_token_q = 1'd0;
reg blk33_r0_token_q = 1'd0;
reg blk35_r0_token_q = 1'd0;
reg blk36_r0_token_q = 1'd0;
reg [1:0] blk36_valid_q = 2'd0;
reg [16:0] blk36_admission_index_q = 17'd0;
reg blk36_admission_started_q = 1'd0;
reg blk37_r0_token_q = 1'd0;
reg [2:0] blk37_valid_q = 3'd0;
reg [16:0] blk37_admission_index_q = 17'd0;
reg blk37_admission_started_q = 1'd0;
reg blk38_r0_first_q = 1'd1;
reg blk38_r0_token_q = 1'd0;
reg blk39_r0_first_q = 1'd1;
reg blk39_r0_token_q = 1'd0;
reg blk40_r0_token_q = 1'd0;
reg blk41_r0_first_q = 1'd1;
reg blk41_r0_token_q = 1'd0;
reg blk42_r0_token_q = 1'd0;
reg blk43_r0_token_q = 1'd0;
reg blk44_r0_token_q = 1'd0;
reg blk45_r0_token_q = 1'd0;
reg blk46_r0_token_q = 1'd0;
reg [1:0] input_home_p0_count = 2'd0;
reg [31:0] input_home_p0_f0_r0 = 32'd0;
reg [31:0] input_home_p0_f0_r1 = 32'd0;
reg endpoint0_ready_q = 1'd0;
reg stream_reserved_p1 = 1'd0;
reg [9:0] scalar_stage_r0 = 10'd0;
reg capture_b37_c0_s1_enable_source_r0_next_q = 1'd0;
reg capture_b37_c0_s1_enable_source_r0_age0_q = 1'd0;
reg capture_b37_c0_s1_enable_source_r0_age1_q = 1'd0;
reg operator1_body_slot0_live_q = 1'd0;
reg [5:0] operator1_body_slot0_age_q = 6'd0;
reg operator1_r0_complete_q = 1'd0;
reg operator1_p2_0_active_response0_active_q = 1'd0;
reg operator3_body_used_q = 1'd0;
reg operator3_body_head_q = 1'd0;
reg operator3_body_tail_q = 1'd0;
reg operator3_body_slot0_live_q = 1'd0;
reg [1:0] operator3_body_slot0_age_q = 2'd0;
reg operator3_body_slot1_live_q = 1'd0;
reg [1:0] operator3_body_slot1_age_q = 2'd0;
reg operator3_r0_complete_q = 1'd0;
reg operator3_body_p0_0_cursor_q = 1'd0;
reg operator2_body_slot0_live_q = 1'd0;
reg [1:0] operator2_body_slot0_age_q = 2'd0;
reg operator2_r0_complete_q = 1'd0;
reg operator2_p2_0_active_response0_active_q = 1'd0;
reg operator4_body_slot0_live_q = 1'd0;
reg [1:0] operator4_body_slot0_age_q = 2'd0;
reg operator4_r0_complete_q = 1'd0;
reg operator0_body_slot0_live_q = 1'd0;
reg [10:0] operator0_body_slot0_age_q = 11'd0;
reg operator0_r0_complete_q = 1'd0;
reg operator0_p2_0_active_response0_active_q = 1'd0;
reg [15:0] pipeline_b36_v4180_g0_q = 16'd0;
reg [15:0] pipeline_b37_v4182_g0_q = 16'd0;
wire bank10_reset_p0_en = (scope_reset_n_q & ($unsigned(bank10_reset_cycle_q) < $unsigned(10'd512)));
wire [8:0] bank10_reset_p0_addr = bank10_reset_cycle_q;
wire bank14_reset_p0_en = (scope_reset_n_q & ($unsigned(bank14_reset_cycle_q) < $unsigned(10'd512)));
wire [8:0] bank14_reset_p0_addr = bank14_reset_cycle_q;
wire bank18_reset_p0_en = (scope_reset_n_q & ($unsigned(bank18_reset_cycle_q) < $unsigned(10'd512)));
wire [8:0] bank18_reset_p0_addr = bank18_reset_cycle_q;
wire bank22_reset_p0_en = (scope_reset_n_q & ($unsigned(bank22_reset_cycle_q) < $unsigned(10'd512)));
wire [8:0] bank22_reset_p0_addr = bank22_reset_cycle_q;
wire bank26_reset_p0_en = (scope_reset_n_q & ($unsigned(bank26_reset_cycle_q) < $unsigned(10'd512)));
wire [8:0] bank26_reset_p0_addr = bank26_reset_cycle_q;
wire bank30_reset_p0_en = (scope_reset_n_q & ($unsigned(bank30_reset_cycle_q) < $unsigned(10'd512)));
wire [8:0] bank30_reset_p0_addr = bank30_reset_cycle_q;
wire bank1024_reset_p0_en = (scope_reset_n_q & ($unsigned(bank1024_reset_cycle_q) < $unsigned(11'd1024)));
wire [10:0] bank1024_reset_p0_addr = (bank1024_reset_cycle_q << 1);
wire [10:0] bank1024_reset_p1_addr = ((bank1024_reset_cycle_q << 1) + 11'd1);
wire bank1025_reset_p0_en = (scope_reset_n_q & ($unsigned(bank1025_reset_cycle_q) < $unsigned(11'd1024)));
wire [10:0] bank1025_reset_p0_addr = (bank1025_reset_cycle_q << 1);
wire [10:0] bank1025_reset_p1_addr = ((bank1025_reset_cycle_q << 1) + 11'd1);
wire bank1026_reset_p0_en = (scope_reset_n_q & ($unsigned(bank1026_reset_cycle_q) < $unsigned(11'd1024)));
wire [10:0] bank1026_reset_p0_addr = (bank1026_reset_cycle_q << 1);
wire [10:0] bank1026_reset_p1_addr = ((bank1026_reset_cycle_q << 1) + 11'd1);
wire bank1027_reset_p0_en = (scope_reset_n_q & ($unsigned(bank1027_reset_cycle_q) < $unsigned(11'd1024)));
wire [10:0] bank1027_reset_p0_addr = (bank1027_reset_cycle_q << 1);
wire [10:0] bank1027_reset_p1_addr = ((bank1027_reset_cycle_q << 1) + 11'd1);
wire bank1028_reset_p0_en = (scope_reset_n_q & ($unsigned(bank1028_reset_cycle_q) < $unsigned(11'd1024)));
wire [10:0] bank1028_reset_p0_addr = (bank1028_reset_cycle_q << 1);
wire [10:0] bank1028_reset_p1_addr = ((bank1028_reset_cycle_q << 1) + 11'd1);
wire bank1029_reset_p0_en = (scope_reset_n_q & ($unsigned(bank1029_reset_cycle_q) < $unsigned(11'd1024)));
wire [10:0] bank1029_reset_p0_addr = (bank1029_reset_cycle_q << 1);
wire [10:0] bank1029_reset_p1_addr = ((bank1029_reset_cycle_q << 1) + 11'd1);
wire bank1030_reset_p0_en = (scope_reset_n_q & ($unsigned(bank1030_reset_cycle_q) < $unsigned(11'd1024)));
wire [10:0] bank1030_reset_p0_addr = (bank1030_reset_cycle_q << 1);
wire [10:0] bank1030_reset_p1_addr = ((bank1030_reset_cycle_q << 1) + 11'd1);
wire bank1031_reset_p0_en = (scope_reset_n_q & ($unsigned(bank1031_reset_cycle_q) < $unsigned(11'd1024)));
wire [10:0] bank1031_reset_p0_addr = (bank1031_reset_cycle_q << 1);
wire [10:0] bank1031_reset_p1_addr = ((bank1031_reset_cycle_q << 1) + 11'd1);
wire reset_ready = bank1031_reset_ready_q;
wire blk1_r0_live = blk1_r0_token_q;
wire blk4_r0_live = blk4_r0_token_q;
wire blk5_r0_live = blk5_r0_token_q;
wire blk6_r0_live = blk6_r0_token_q;
wire blk7_r0_live = blk7_r0_token_q;
wire blk7_r0_c0_active = (blk7_r0_live & (!(|scalar_stage_r0[1:0])));
wire blk7_r0_c1_active = (blk7_r0_live & ($unsigned({{62{1'b0}}, scalar_stage_r0[1:0]}) == $unsigned(64'd1)));
wire blk7_r0_c2_active = (blk7_r0_live & ($unsigned({{62{1'b0}}, scalar_stage_r0[1:0]}) == $unsigned(64'd2)));
wire blk7_r0_c3_active = (blk7_r0_live & ($unsigned({{62{1'b0}}, scalar_stage_r0[1:0]}) == $unsigned(64'd3)));
wire blk7_r0_c4_active = (blk7_r0_live & ($unsigned({{62{1'b0}}, scalar_stage_r0[1:0]}) == $unsigned(64'd4)));
wire blk7_r0_c0_commit;
wire blk7_r0_c1_commit;
wire blk7_r0_c2_commit;
wire blk7_r0_c3_commit;
wire [4:0] blk7_commit = {blk7_r0_c4_active, blk7_r0_c3_commit, blk7_r0_c2_commit, blk7_r0_c1_commit, blk7_r0_c0_commit};
wire blk7_c3_branch_use_e3;
wire blk8_r0_live = blk8_r0_token_q;
wire [1:0] blk8_commit = {1'd0, blk8_r0_live};
wire blk10_r0_live = blk10_r0_token_q;
wire blk10_r0_c0_active = (blk10_r0_live & (!(|scalar_stage_r0)));
wire blk10_r0_c1_active = (blk10_r0_live & ($unsigned({{54{1'b0}}, scalar_stage_r0}) == $unsigned(64'd1)));
wire blk10_r0_c1023_active = (blk10_r0_live & ($unsigned({{54{1'b0}}, scalar_stage_r0}) == $unsigned(64'd1023)));
wire [2:0] blk10_commit = {blk10_r0_c1023_active, blk10_r0_c1_active, blk10_r0_c0_active};
wire blk11_r0_live = blk11_r0_token_q;
wire blk11_r0_c0_active = (blk11_r0_live & (!(|scalar_stage_r0[5:0])));
wire blk11_r0_c1_active = (blk11_r0_live & ($unsigned({{58{1'b0}}, scalar_stage_r0[5:0]}) == $unsigned(64'd1)));
wire blk11_r0_c32_active = (blk11_r0_live & ($unsigned({{58{1'b0}}, scalar_stage_r0[5:0]}) == $unsigned(64'd32)));
wire [2:0] blk11_commit = {blk11_r0_c32_active, blk11_r0_c1_active, blk11_r0_c0_active};
wire blk13_r0_live = blk13_r0_token_q;
wire blk13_c0_branch_use_e0;
wire blk14_r0_live = blk14_r0_token_q;
wire direct_out_b14_c0_s0_use_e0_exclude_c0_s0;
wire [2:0] direct_out_b14_c0_s1_use_e0_exclude_c0_s1 = (direct_out_b14_c0_s0_use_e0_exclude_c0_s0 ? 3'd3 : 3'd4);
wire direct_out_b14_c0_s2_use_e0_exclude_c0_s2;
wire [2:0] direct_out_b14_c0_s3_use_e0_exclude_c0_s3 = (direct_out_b14_c0_s2_use_e0_exclude_c0_s2 ? 3'd2 : direct_out_b14_c0_s1_use_e0_exclude_c0_s1);
wire direct_out_b14_c0_s4_use_e0_exclude_c0_s4;
wire [2:0] direct_out_b14_c0_s5_use_e0_exclude_c0_s5 = (direct_out_b14_c0_s4_use_e0_exclude_c0_s4 ? 3'd1 : direct_out_b14_c0_s3_use_e0_exclude_c0_s3);
wire blk15_r0_live = blk15_r0_token_q;
wire blk15_c0_branch_use_e0;
wire blk15_c0_branch_1t_use_e0;
wire blk15_c0_branch_1f_use_e0;
wire blk15_c0_branch_0f_use_e0;
wire blk16_r0_live = blk16_r0_token_q;
wire direct_out_b16_c0_s0_use_e0_exclude_c0_s0;
wire [1:0] phi_resize_b16_r4114_to_b20_e0_use_e0 = {{1{1'b0}}, direct_out_b16_c0_s0_use_e0_exclude_c0_s0};
wire blk18_r0_live = blk18_r0_token_q;
wire direct_out_b18_c0_s0_use_e0_exclude_c0_s0;
wire [1:0] direct_out_b18_c0_s1_use_e0_exclude_c0_s1 = (direct_out_b18_c0_s0_use_e0_exclude_c0_s0 ? 2'd3 : 2'd2);
wire blk20_r0_live = blk20_r0_token_q;
wire blk20_r0_c0_active = (blk20_r0_live & (!(|scalar_stage_r0[1:0])));
wire blk20_r0_c1_active = (blk20_r0_live & ($unsigned({{62{1'b0}}, scalar_stage_r0[1:0]}) == $unsigned(64'd1)));
wire blk20_r0_c2_active = (blk20_r0_live & ($unsigned({{62{1'b0}}, scalar_stage_r0[1:0]}) == $unsigned(64'd2)));
wire blk20_r0_c3_active = (blk20_r0_live & ($unsigned({{62{1'b0}}, scalar_stage_r0[1:0]}) == $unsigned(64'd3)));
wire blk20_r0_c0_commit;
wire [3:0] blk20_commit = {blk20_r0_c3_active, blk20_r0_c2_active, blk20_r0_c1_active, blk20_r0_c0_commit};
wire [31:0] direct_out_b20_c0_s6_use_e0_exclude_c0_s6;
wire direct_out_b20_c0_s7_use_e0_exclude_c0_s7 = (direct_out_b20_c0_s6_use_e0_exclude_c0_s6 >> 31);
wire blk20_c2_branch_use_e2;
wire captured_output_b20_child4_out0_e2_w1s;
wire [31:0] phi_resize_b20_r4163_to_b27_e2_use_e2 = {{31{(($signed(captured_output_b20_child4_out0_e2_w1s) < 1'sd0) ? 1'b1 : 1'b0)}}, captured_output_b20_child4_out0_e2_w1s};
wire blk23_r0_live = blk23_r0_token_q;
wire blk23_r0_c0_commit;
wire [1:0] blk23_commit = {1'd0, blk23_r0_c0_commit};
wire [8:0] direct_out_b23_c0_s3_use_e0_exclude_c0_s3;
wire [8:0] initial_r4136_read;
wire blk23_c0_branch_use_e0 = ($unsigned({{23{1'b0}}, direct_out_b23_c0_s3_use_e0_exclude_c0_s3}) == $unsigned({{23{1'b0}}, initial_r4136_read}));
wire [31:0] initial_r4139_read;
wire blk24_r0_live = blk24_r0_token_q;
wire [1:0] blk24_commit = {1'd0, blk24_r0_live};
wire [15:0] direct_out_b24_c0_s0_use_e0_exclude_c0_s0;
wire [3:0] direct_out_b24_c0_s1_use_e0_exclude_c0_s1 = direct_out_b24_c0_s0_use_e0_exclude_c0_s0[3:0];
wire direct_out_b24_c0_s2_use_e0_exclude_c0_s2 = ($unsigned({{28{1'b0}}, direct_out_b24_c0_s1_use_e0_exclude_c0_s1}) == $unsigned(32'd3));
wire direct_out_b24_c0_s3_use_e0_exclude_c0_s3;
wire [22:0] direct_out_b24_c0_s5_use_e0_exclude_c0_s5;
wire [2:0] direct_out_b24_c0_s6_use_e0_exclude_c0_s6 = direct_out_b24_c0_s5_use_e0_exclude_c0_s5[2:0];
wire blk26_r0_live = blk26_r0_token_q;
wire blk27_r0_live = blk27_r0_token_q;
wire blk27_r0_c0_active = (blk27_r0_live & (!scalar_stage_r0[0]));
wire blk27_r0_c1_active = (blk27_r0_live & ($unsigned({{63{1'b0}}, scalar_stage_r0[0]}) == $unsigned(64'd1)));
wire [1:0] blk27_commit = {blk27_r0_c1_active, blk27_r0_c0_active};
wire [15:0] direct_out_b27_c0_s0_use_e0_exclude_c0_s0;
wire [15:0] store_b27_c0_s1_payload_use_e0 = {{{16{1'b0}}, direct_out_b27_c0_s0_use_e0_exclude_c0_s0}};
wire [15:0] direct_out_b27_c0_s2_use_e0_exclude_c0_s2;
wire [15:0] store_b27_c0_s3_payload_use_e0 = {{{16{1'b0}}, direct_out_b27_c0_s2_use_e0_exclude_c0_s2}};
wire [15:0] direct_out_b27_c0_s4_use_e0_exclude_c0_s4;
wire [15:0] store_b27_c0_s5_payload_use_e0 = {{{16{1'b0}}, direct_out_b27_c0_s4_use_e0_exclude_c0_s4}};
wire [15:0] direct_out_b27_c0_s6_use_e0_exclude_c0_s6;
wire [31:0] direct_out_b27_c0_s7_use_e0_exclude_c0_s7;
wire [31:0] direct_out_b27_c0_s8_use_e0_exclude_c0_s8 = (direct_out_b27_c0_s7_use_e0_exclude_c0_s7 | {{16{1'b0}}, direct_out_b27_c0_s6_use_e0_exclude_c0_s6});
wire blk28_r0_live = blk28_r0_token_q;
wire [4:0] direct_out_b28_c0_s0_use_e0_exclude_c0_s0;
wire blk28_c0_branch_use_e0 = (!(|{{27{1'b0}}, direct_out_b28_c0_s0_use_e0_exclude_c0_s0}));
wire blk29_r0_live = blk29_r0_token_q;
wire blk30_r0_live = blk30_r0_token_q;
wire blk30_r0_c0_active = (blk30_r0_live & (!(|scalar_stage_r0[3:0])));
wire blk30_r0_c1_active = (blk30_r0_live & ($unsigned({{60{1'b0}}, scalar_stage_r0[3:0]}) == $unsigned(64'd1)));
wire blk30_r0_c2_active = (blk30_r0_live & ($unsigned({{60{1'b0}}, scalar_stage_r0[3:0]}) == $unsigned(64'd2)));
wire blk30_r0_c3_active = (blk30_r0_live & ($unsigned({{60{1'b0}}, scalar_stage_r0[3:0]}) == $unsigned(64'd3)));
wire blk30_r0_c4_active = (blk30_r0_live & ($unsigned({{60{1'b0}}, scalar_stage_r0[3:0]}) == $unsigned(64'd4)));
wire blk30_r0_c5_active = (blk30_r0_live & ($unsigned({{60{1'b0}}, scalar_stage_r0[3:0]}) == $unsigned(64'd5)));
wire blk30_r0_c6_active = (blk30_r0_live & ($unsigned({{60{1'b0}}, scalar_stage_r0[3:0]}) == $unsigned(64'd6)));
wire blk30_r0_c7_active = (blk30_r0_live & ($unsigned({{60{1'b0}}, scalar_stage_r0[3:0]}) == $unsigned(64'd7)));
wire blk30_r0_c8_active = (blk30_r0_live & ($unsigned({{60{1'b0}}, scalar_stage_r0[3:0]}) == $unsigned(64'd8)));
wire blk30_r0_c9_active = (blk30_r0_live & ($unsigned({{60{1'b0}}, scalar_stage_r0[3:0]}) == $unsigned(64'd9)));
wire blk30_r0_c10_active = (blk30_r0_live & ($unsigned({{60{1'b0}}, scalar_stage_r0[3:0]}) == $unsigned(64'd10)));
wire blk30_r0_c11_active = (blk30_r0_live & ($unsigned({{60{1'b0}}, scalar_stage_r0[3:0]}) == $unsigned(64'd11)));
wire blk30_r0_c12_active = (blk30_r0_live & ($unsigned({{60{1'b0}}, scalar_stage_r0[3:0]}) == $unsigned(64'd12)));
wire blk30_r0_c2_ready;
wire blk30_r0_c0_commit = (blk30_r0_c0_active & stream_pin_endpoint1_available);
wire blk30_r0_c1_commit;
wire blk30_r0_c2_commit = (blk30_r0_c2_active & blk30_r0_c2_ready);
wire blk30_r0_c3_commit = (blk30_r0_c3_active & stream_pin_endpoint1_available);
wire blk30_r0_c4_commit = (blk30_r0_c4_active & stream_pin_endpoint1_available);
wire blk30_r0_c5_commit = (blk30_r0_c5_active & stream_pin_endpoint1_available);
wire blk30_r0_c6_commit = (blk30_r0_c6_active & stream_pin_endpoint1_available);
wire blk30_r0_c7_commit = (blk30_r0_c7_active & stream_pin_endpoint1_available);
wire blk30_r0_c8_commit = (blk30_r0_c8_active & stream_pin_endpoint1_available);
wire blk30_r0_c9_commit = (blk30_r0_c9_active & stream_pin_endpoint1_available);
wire blk30_r0_c10_commit = (blk30_r0_c10_active & stream_pin_endpoint1_available);
wire blk30_r0_c11_commit = (blk30_r0_c11_active & stream_pin_endpoint1_available);
wire [12:0] blk30_commit = {blk30_r0_c12_active, blk30_r0_c11_commit, blk30_r0_c10_commit, blk30_r0_c9_commit, blk30_r0_c8_commit, blk30_r0_c7_commit, blk30_r0_c6_commit, blk30_r0_c5_commit, blk30_r0_c4_commit, blk30_r0_c3_commit, blk30_r0_c2_commit, blk30_r0_c1_commit, blk30_r0_c0_commit};
wire [31:0] direct_out_b30_c0_s1_use_e0_exclude_c0_s1;
wire direct_out_b30_c0_s2_use_e0_exclude_c0_s2;
wire [31:0] direct_out_b30_c0_s3_use_e0_exclude_c0_s3 = (direct_out_b30_c0_s2_use_e0_exclude_c0_s2 ? direct_out_b30_c0_s1_use_e0_exclude_c0_s1 : 32'd0);
wire [5:0] direct_out_b30_c0_s4_use_e0_exclude_c0_s4;
wire direct_out_b30_c0_s5_use_e0_exclude_c0_s5 = (!(|{{26{1'b0}}, direct_out_b30_c0_s4_use_e0_exclude_c0_s4}));
wire blk31_r0_live = blk31_r0_token_q;
wire [1:0] blk31_commit = {1'd0, blk31_r0_live};
wire direct_out_b31_c0_s0_use_e0_exclude_c0_s0;
wire [25:0] direct_out_b31_c0_s1_use_e0_exclude_c0_s1;
wire [2:0] direct_out_b31_c0_s2_use_e0_exclude_c0_s2 = direct_out_b31_c0_s1_use_e0_exclude_c0_s1[2:0];
wire blk32_r0_live = blk32_r0_token_q;
wire blk33_r0_live = blk33_r0_token_q;
wire blk33_c0_branch_use_e0;
wire blk35_r0_live = blk35_r0_token_q;
wire [1:0] blk35_commit = {1'd0, blk35_r0_live};
wire [16:0] blk36_admission_next_use_e0 = ((blk36_admission_started_q ? blk36_admission_index_q : 17'd0) + 17'd4);
wire blk36_admission_last_use_e0 = (!($unsigned(blk36_admission_next_use_e0) < $unsigned(17'd65536)));
wire blk36_admission_first = blk36_admission_first_q;
wire blk36_r0_admit;
wire blk36_r0_drain_last = blk36_token_last_token_s0;
wire blk36_r0_live = blk36_r0_token_q;
wire blk36_r0_c1_active = (blk36_r0_live & (((blk36_valid_q >> 1'd0) & 1'b1) != 1'b0));
wire blk36_r0_c2_active = (blk36_r0_live & (((blk36_valid_q >> 1'd1) & 1'b1) != 1'b0));
wire blk36_r0_c0_selected = (blk36_r0_admit & blk36_r0_live);
wire blk36_r0_c1_selected = (blk36_r0_c1_active & blk36_r0_live);
wire blk36_r0_c2_selected = (blk36_r0_c2_active & blk36_r0_live);
wire [2:0] blk36_commit = {blk36_r0_c2_selected, blk36_r0_c1_selected, blk36_r0_c0_selected};
wire [16:0] direct_out_b36_c0_s0_use_e0_exclude_c0_s0;
wire [13:0] direct_out_b36_c0_s1_use_e0_exclude_c0_s1;
wire [1:0] blk36_valid_next_use_e0 = (((blk36_valid_q & (2'd3 ^ {{1{1'b0}}, blk36_r0_c1_selected})) << 1) | {{1{1'b0}}, blk36_r0_admit});
wire [15:0] pipeline_b36_v4180_g0_data = direct_out_b36_c0_s0_use_e0_exclude_c0_s0[15:0];
wire [16:0] blk37_admission_next_use_e0 = ((blk37_admission_started_q ? blk37_admission_index_q : 17'd0) + 17'd4);
wire blk37_admission_last_use_e0 = (!($unsigned(blk37_admission_next_use_e0) < $unsigned(17'd65536)));
wire blk37_admission_first = blk37_admission_first_q;
wire blk37_r0_admit;
wire blk37_r0_drain_last = blk37_token_last_token_s1;
wire blk37_r0_live = blk37_r0_token_q;
wire blk37_r0_c1_active = (blk37_r0_live & (((blk37_valid_q >> 2'd0) & 1'b1) != 1'b0));
wire blk37_r0_c2_active = (blk37_r0_live & (((blk37_valid_q >> 2'd1) & 1'b1) != 1'b0));
wire blk37_r0_c3_active = (blk37_r0_live & (((blk37_valid_q >> 2'd2) & 1'b1) != 1'b0));
wire blk37_r0_c0_selected = (blk37_r0_admit & blk37_r0_live);
wire blk37_r0_c1_selected = (blk37_r0_c1_active & blk37_r0_live);
wire blk37_r0_c2_selected = (blk37_r0_c2_active & blk37_r0_live);
wire blk37_r0_c3_selected = (blk37_r0_c3_active & blk37_r0_live);
wire [3:0] blk37_commit = {blk37_r0_c3_selected, blk37_r0_c2_selected, blk37_r0_c1_selected, blk37_r0_c0_selected};
wire [16:0] direct_out_b37_c0_s0_use_e0_exclude_c0_s0;
wire [13:0] direct_out_b37_c0_s1_use_e0_exclude_c0_s1;
wire [23:0] direct_out_b37_c1_s2_use_e1_exclude_c1_s2;
wire [7:0] direct_out_b37_c1_s3_use_e1_exclude_c1_s3 = direct_out_b37_c1_s2_use_e1_exclude_c1_s2[7:0];
wire [15:0] direct_out_b37_c1_s4_use_e1_exclude_c1_s4;
wire [7:0] direct_out_b37_c1_s5_use_e1_exclude_c1_s5 = direct_out_b37_c1_s4_use_e1_exclude_c1_s4[7:0];
wire [8:0] direct_out_b37_c1_s6_use_e1_exclude_c1_s6;
wire [8:0] direct_out_b37_c1_s7_use_e1_exclude_c1_s7;
wire [8:0] direct_out_b37_c1_s8_use_e1_exclude_c1_s8;
wire [8:0] direct_out_b37_c1_s9_use_e1_exclude_c1_s9;
wire [7:0] direct_out_b37_c2_s4_use_e2_exclude_c2_s4;
wire [15:0] direct_out_b37_c2_s5_use_e2_exclude_c2_s5 = ({{8{1'b0}}, direct_out_b37_c2_s4_use_e2_exclude_c2_s4} << 8);
wire [7:0] direct_out_b37_c2_s6_use_e2_exclude_c2_s6;
wire [23:0] direct_out_b37_c2_s7_use_e2_exclude_c2_s7 = ({{16{1'b0}}, direct_out_b37_c2_s6_use_e2_exclude_c2_s6} << 16);
wire [7:0] direct_out_b37_c2_s8_use_e2_exclude_c2_s8;
wire [31:0] direct_out_b37_c2_s9_use_e2_exclude_c2_s9 = ({{24{1'b0}}, direct_out_b37_c2_s8_use_e2_exclude_c2_s8} << 24);
wire [7:0] direct_out_b37_c2_s10_use_e2_exclude_c2_s10;
wire [15:0] direct_out_b37_c2_s11_use_e2_exclude_c2_s11 = (direct_out_b37_c2_s5_use_e2_exclude_c2_s5 | {{8{1'b0}}, direct_out_b37_c2_s10_use_e2_exclude_c2_s10});
wire [31:0] direct_out_b37_c2_s12_use_e2_exclude_c2_s12 = ({{8{1'b0}}, direct_out_b37_c2_s7_use_e2_exclude_c2_s7} | direct_out_b37_c2_s9_use_e2_exclude_c2_s9);
wire [31:0] direct_out_b37_c2_s13_use_e2_exclude_c2_s13 = ({{16{1'b0}}, direct_out_b37_c2_s11_use_e2_exclude_c2_s11} | direct_out_b37_c2_s12_use_e2_exclude_c2_s12);
wire [2:0] blk37_valid_next_use_e0 = (((blk37_valid_q & (3'd7 ^ ({{2{1'b0}}, blk37_r0_c2_selected} << 1))) << 1) | {{2{1'b0}}, blk37_r0_admit});
wire [15:0] pipeline_b37_v4182_g0_data = direct_out_b37_c0_s0_use_e0_exclude_c0_s0[15:0];
wire blk38_r0_live = blk38_r0_token_q;
wire blk38_r0_c0_commit = (blk38_r0_live & stream_pin_endpoint1_available);
wire [1:0] blk38_commit = {1'd0, blk38_r0_c0_commit};
wire [9:0] initial_r4184_read;
wire [10:0] direct_out_b38_c0_s0_use_e0_exclude_c0_s0 = ({{1{1'b0}}, initial_r4184_read} + 11'd2);
wire direct_out_b38_c0_s1_use_e0_exclude_c0_s1 = ($unsigned({{22{1'b0}}, initial_r4184_read}) == $unsigned(32'd1022));
wire [8:0] direct_out_b38_c0_s2_use_e0_exclude_c0_s2 = (initial_r4184_read >> 1);
wire [15:0] direct_out_b38_c0_s4_use_e0_exclude_c0_s4;
wire [31:0] direct_out_b38_c0_s6_use_e0_exclude_c0_s6 = {{16{1'b0}}, direct_out_b38_c0_s4_use_e0_exclude_c0_s4};
wire blk38_c0_branch_use_e0 = ($unsigned({{21{1'b0}}, direct_out_b38_c0_s0_use_e0_exclude_c0_s0}) == $unsigned(32'd1024));
wire blk39_r0_live = blk39_r0_token_q;
wire blk39_r0_c0_commit = (blk39_r0_live & stream_pin_endpoint1_available);
wire [1:0] blk39_commit = {1'd0, blk39_r0_c0_commit};
wire [9:0] initial_r4186_read;
wire [10:0] direct_out_b39_c0_s0_use_e0_exclude_c0_s0 = ({{1{1'b0}}, initial_r4186_read} + 11'd2);
wire [8:0] direct_out_b39_c0_s1_use_e0_exclude_c0_s1 = (initial_r4186_read >> 1);
wire [15:0] direct_out_b39_c0_s4_use_e0_exclude_c0_s4;
wire [15:0] direct_out_b39_c0_s5_use_e0_exclude_c0_s5;
wire [31:0] direct_out_b39_c0_s6_use_e0_exclude_c0_s6 = ({{16{1'b0}}, direct_out_b39_c0_s5_use_e0_exclude_c0_s5} << 16);
wire [31:0] direct_out_b39_c0_s7_use_e0_exclude_c0_s7 = (direct_out_b39_c0_s6_use_e0_exclude_c0_s6 | {{16{1'b0}}, direct_out_b39_c0_s4_use_e0_exclude_c0_s4});
wire blk39_c0_branch_use_e0 = ($unsigned({{21{1'b0}}, direct_out_b39_c0_s0_use_e0_exclude_c0_s0}) != $unsigned(32'd1024));
wire blk40_r0_live = blk40_r0_token_q;
wire blk41_r0_live = blk41_r0_token_q;
wire [1:0] blk41_commit = {1'd0, blk41_r0_live};
wire direct_out_b41_c0_s1_use_e0_exclude_c0_s1;
wire [8:0] initial_r4192_read;
wire blk42_r0_live = blk42_r0_token_q;
wire [1:0] blk42_commit = {1'd0, blk42_r0_live};
wire [9:0] initial_r4193_read;
wire [8:0] direct_out_b42_c0_s0_use_e0_exclude_c0_s0 = (initial_r4193_read >> 1);
wire [9:0] initial_r4194_read;
wire [8:0] direct_out_b42_c0_s2_use_e0_exclude_c0_s2 = (initial_r4194_read >> 1);
wire [9:0] initial_r4195_read;
wire [8:0] direct_out_b42_c0_s4_use_e0_exclude_c0_s4 = (initial_r4195_read >> 1);
wire blk43_r0_live = blk43_r0_token_q;
wire blk43_r0_c0_active = (blk43_r0_live & (!(|scalar_stage_r0[2:0])));
wire blk43_r0_c1_active = (blk43_r0_live & ($unsigned({{61{1'b0}}, scalar_stage_r0[2:0]}) == $unsigned(64'd1)));
wire blk43_r0_c2_active = (blk43_r0_live & ($unsigned({{61{1'b0}}, scalar_stage_r0[2:0]}) == $unsigned(64'd2)));
wire blk43_r0_c3_active = (blk43_r0_live & ($unsigned({{61{1'b0}}, scalar_stage_r0[2:0]}) == $unsigned(64'd3)));
wire blk43_r0_c4_active = (blk43_r0_live & ($unsigned({{61{1'b0}}, scalar_stage_r0[2:0]}) == $unsigned(64'd4)));
wire blk43_r0_c5_active = (blk43_r0_live & ($unsigned({{61{1'b0}}, scalar_stage_r0[2:0]}) == $unsigned(64'd5)));
wire [5:0] blk43_commit = {blk43_r0_c5_active, blk43_r0_c4_active, blk43_r0_c3_active, blk43_r0_c2_active, blk43_r0_c1_active, blk43_r0_c0_active};
wire [31:0] direct_out_b43_c0_s0_use_e0_exclude_c0_s0;
wire [15:0] direct_out_b43_c0_s1_use_e0_exclude_c0_s1 = $unsigned($signed(direct_out_b43_c0_s0_use_e0_exclude_c0_s0) >>> 16);
wire [13:0] initial_r4188_read;
wire [14:0] direct_out_b43_c0_s2_use_e0_exclude_c0_s2 = ({{1{1'b0}}, initial_r4188_read} + 15'd32);
wire [16:0] direct_out_b43_c0_s5_use_e0_exclude_c0_s5;
wire [16:0] direct_out_b43_c0_s6_use_e0_exclude_c0_s6 = (17'd64 - direct_out_b43_c0_s5_use_e0_exclude_c0_s5);
wire direct_out_b43_c0_s7_use_e0_exclude_c0_s7 = ($signed({{15{(($signed(direct_out_b43_c0_s5_use_e0_exclude_c0_s5) < 17'sd0) ? 1'b1 : 1'b0)}}, direct_out_b43_c0_s5_use_e0_exclude_c0_s5}) < $signed(32'd4294967233));
wire [16:0] direct_out_b43_c0_s8_use_e0_exclude_c0_s8 = (direct_out_b43_c0_s7_use_e0_exclude_c0_s7 ? 17'd127 : direct_out_b43_c0_s6_use_e0_exclude_c0_s6);
wire direct_out_b43_c0_s9_use_e0_exclude_c0_s9 = ($signed(32'd64) < $signed({{15{(($signed(direct_out_b43_c0_s5_use_e0_exclude_c0_s5) < 17'sd0) ? 1'b1 : 1'b0)}}, direct_out_b43_c0_s5_use_e0_exclude_c0_s5}));
wire [16:0] direct_out_b43_c0_s10_use_e0_exclude_c0_s10 = (direct_out_b43_c0_s9_use_e0_exclude_c0_s9 ? 17'd0 : direct_out_b43_c0_s8_use_e0_exclude_c0_s8);
wire direct_out_b43_c0_s11_use_e0_exclude_c0_s11 = direct_out_b43_c0_s10_use_e0_exclude_c0_s10[0];
wire [30:0] direct_out_b43_c0_s12_use_e0_exclude_c0_s12 = ({{15{(($signed(direct_out_b43_c0_s10_use_e0_exclude_c0_s10) < 17'sd0) ? 1'b1 : 1'b0)}}, direct_out_b43_c0_s10_use_e0_exclude_c0_s10} >> 1);
wire direct_out_b43_c0_s13_use_e0_exclude_c0_s13 = direct_out_b43_c0_s12_use_e0_exclude_c0_s12[0];
wire [31:0] direct_out_b43_c0_s14_use_e0_exclude_c0_s14;
wire [15:0] direct_out_b43_c0_s15_use_e0_exclude_c0_s15 = $unsigned($signed(direct_out_b43_c0_s14_use_e0_exclude_c0_s14) >>> 16);
wire [31:0] direct_out_b43_c0_s16_use_e0_exclude_c0_s16;
wire [15:0] direct_out_b43_c0_s17_use_e0_exclude_c0_s17 = $unsigned($signed(direct_out_b43_c0_s16_use_e0_exclude_c0_s16) >>> 16);
wire [15:0] direct_out_b43_c0_s18_use_e0_exclude_c0_s18 = (direct_out_b43_c0_s11_use_e0_exclude_c0_s11 ? 16'd65280 : 16'd255);
wire [24:0] direct_out_b43_c0_s19_use_e0_exclude_c0_s19 = ({{16{1'b0}}, direct_out_b43_c0_s18_use_e0_exclude_c0_s18[8:0]} << 16);
wire [24:0] direct_out_b43_c0_s20_use_e0_exclude_c0_s20 = (direct_out_b43_c0_s13_use_e0_exclude_c0_s13 ? direct_out_b43_c0_s19_use_e0_exclude_c0_s19 : {{9{1'b0}}, direct_out_b43_c0_s18_use_e0_exclude_c0_s18});
wire [24:0] direct_out_b43_c0_s21_use_e0_exclude_c0_s21 = (direct_out_b43_c0_s20_use_e0_exclude_c0_s20 ^ 25'd33554431);
wire [29:0] direct_out_b43_c0_s22_use_e0_exclude_c0_s22 = ({{15{(($signed(direct_out_b43_c0_s10_use_e0_exclude_c0_s10) < 17'sd0) ? 1'b1 : 1'b0)}}, direct_out_b43_c0_s10_use_e0_exclude_c0_s10} >> 2);
wire [29:0] direct_out_b43_c0_s23_use_e0_exclude_c0_s23 = (direct_out_b43_c0_s22_use_e0_exclude_c0_s22 | {{16{1'b0}}, initial_r4188_read});
wire [9:0] initial_r4196_read;
wire [8:0] direct_out_b43_c0_s24_use_e0_exclude_c0_s24 = (initial_r4196_read >> 1);
wire [31:0] direct_out_b43_c0_s26_use_e0_exclude_c0_s26;
wire [15:0] direct_out_b43_c0_s27_use_e0_exclude_c0_s27 = $unsigned($signed(direct_out_b43_c0_s26_use_e0_exclude_c0_s26) >>> 16);
wire direct_out_b43_c0_s28_use_e0_exclude_c0_s28 = ($signed({{16{(($signed(direct_out_b43_c0_s15_use_e0_exclude_c0_s15) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b43_c0_s15_use_e0_exclude_c0_s15}) < $signed({{16{(($signed(direct_out_b43_c0_s27_use_e0_exclude_c0_s27) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b43_c0_s27_use_e0_exclude_c0_s27}));
wire [9:0] initial_r4197_read;
wire [8:0] direct_out_b43_c0_s30_use_e0_exclude_c0_s30 = (initial_r4197_read >> 1);
wire [31:0] direct_out_b43_c0_s32_use_e0_exclude_c0_s32;
wire [15:0] direct_out_b43_c0_s33_use_e0_exclude_c0_s33 = $unsigned($signed(direct_out_b43_c0_s32_use_e0_exclude_c0_s32) >>> 16);
wire direct_out_b43_c0_s34_use_e0_exclude_c0_s34 = ($signed({{16{(($signed(direct_out_b43_c0_s33_use_e0_exclude_c0_s33) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b43_c0_s33_use_e0_exclude_c0_s33}) < $signed({{16{(($signed(direct_out_b43_c0_s17_use_e0_exclude_c0_s17) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b43_c0_s17_use_e0_exclude_c0_s17}));
wire [9:0] initial_r4198_read;
wire [8:0] direct_out_b43_c0_s36_use_e0_exclude_c0_s36 = (initial_r4198_read >> 1);
wire [9:0] direct_out_b43_c0_s43_use_e0_exclude_c0_s43 = ({{1{1'b0}}, initial_r4192_read} + 10'd1);
wire [10:0] direct_out_b43_c0_s44_use_e0_exclude_c0_s44 = ({{1{1'b0}}, initial_r4193_read} + 11'd2);
wire [10:0] direct_out_b43_c0_s45_use_e0_exclude_c0_s45 = ({{1{1'b0}}, initial_r4194_read} + 11'd2);
wire [10:0] direct_out_b43_c0_s46_use_e0_exclude_c0_s46 = ({{1{1'b0}}, initial_r4195_read} + 11'd2);
wire [10:0] direct_out_b43_c0_s47_use_e0_exclude_c0_s47 = ({{1{1'b0}}, initial_r4196_read} + 11'd2);
wire [10:0] direct_out_b43_c0_s48_use_e0_exclude_c0_s48 = ({{1{1'b0}}, initial_r4197_read} + 11'd2);
wire [10:0] direct_out_b43_c0_s49_use_e0_exclude_c0_s49 = ({{1{1'b0}}, initial_r4198_read} + 11'd2);
wire [31:0] direct_out_b43_c2_s1_use_e2_exclude_c2_s1;
wire [15:0] direct_out_b43_c2_s2_use_e2_exclude_c2_s2 = (direct_out_b43_c2_s1_use_e2_exclude_c2_s1 >> 16);
wire [31:0] direct_out_b43_c2_s3_use_e2_exclude_c2_s3;
wire [7:0] direct_out_b43_c2_s4_use_e2_exclude_c2_s4 = direct_out_b43_c2_s3_use_e2_exclude_c2_s3[7:0];
wire [8:0] direct_out_b43_c2_s5_use_e2_exclude_c2_s5 = ({{1{1'b0}}, direct_out_b43_c2_s4_use_e2_exclude_c2_s4} + 9'd1);
wire direct_out_b43_c2_s6_use_e2_exclude_c2_s6 = ($unsigned({{24{1'b0}}, direct_out_b43_c2_s4_use_e2_exclude_c2_s4}) == $unsigned(32'd255));
wire [8:0] direct_out_b43_c2_s7_use_e2_exclude_c2_s7 = (direct_out_b43_c2_s6_use_e2_exclude_c2_s6 ? 9'd255 : direct_out_b43_c2_s5_use_e2_exclude_c2_s5);
wire [16:0] direct_out_b43_c2_s8_use_e2_exclude_c2_s8 = ({{8{1'b0}}, direct_out_b43_c2_s7_use_e2_exclude_c2_s7} << 8);
wire [16:0] direct_out_b43_c2_s9_use_e2_exclude_c2_s9;
wire [31:0] direct_out_b43_c2_s10_use_e2_exclude_c2_s10 = ({{16{1'b0}}, direct_out_b43_c2_s9_use_e2_exclude_c2_s9[15:0]} << 16);
wire [31:0] direct_out_b43_c2_s11_use_e2_exclude_c2_s11;
wire [31:0] direct_out_b43_c2_s12_use_e2_exclude_c2_s12;
wire [31:0] direct_out_b43_c2_s13_use_e2_exclude_c2_s13 = (direct_out_b43_c2_s11_use_e2_exclude_c2_s11 ^ 32'd4294967295);
wire [31:0] direct_out_b43_c2_s14_use_e2_exclude_c2_s14 = (direct_out_b43_c2_s12_use_e2_exclude_c2_s12 & direct_out_b43_c2_s13_use_e2_exclude_c2_s13);
wire [31:0] direct_out_b43_c2_s15_use_e2_exclude_c2_s15 = (direct_out_b43_c2_s14_use_e2_exclude_c2_s14 ^ 32'd4294967295);
wire blk43_c4_branch_use_e4;
wire blk44_r0_live = blk44_r0_token_q;
wire blk44_r0_c0_active = (blk44_r0_live & (!(|scalar_stage_r0[1:0])));
wire blk44_r0_c1_active = (blk44_r0_live & ($unsigned({{62{1'b0}}, scalar_stage_r0[1:0]}) == $unsigned(64'd1)));
wire blk44_r0_c2_active = (blk44_r0_live & ($unsigned({{62{1'b0}}, scalar_stage_r0[1:0]}) == $unsigned(64'd2)));
wire blk44_r0_c3_active = (blk44_r0_live & ($unsigned({{62{1'b0}}, scalar_stage_r0[1:0]}) == $unsigned(64'd3)));
wire [3:0] blk44_commit = {blk44_r0_c3_active, blk44_r0_c2_active, blk44_r0_c1_active, blk44_r0_c0_active};
wire [31:0] product_word_b44_c0_s1_use_e2_exclude_c0_s1;
wire [31:0] direct_out_b44_c0_s2_use_e0_exclude_c0_s2 = (initial_r4139_read + 32'd1);
wire [31:0] initial_r4127_read;
wire [31:0] direct_out_b44_c0_s3_use_e0_exclude_c0_s3;
wire direct_out_b44_c0_s4_use_e0_exclude_c0_s4;
wire [31:0] initial_r4128_read;
wire [31:0] direct_out_b44_c0_s5_use_e0_exclude_c0_s5 = (initial_r4128_read + {{31{(($signed(direct_out_b44_c0_s4_use_e0_exclude_c0_s4) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b44_c0_s4_use_e0_exclude_c0_s4});
wire direct_out_b44_c0_s6_use_e0_exclude_c0_s6;
wire [31:0] initial_r4135_read;
wire direct_out_b44_c0_s7_use_e0_exclude_c0_s7 = ($signed(32'd4294967295) < $signed(initial_r4135_read));
wire direct_out_b44_c0_s8_use_e0_exclude_c0_s8 = (direct_out_b44_c0_s7_use_e0_exclude_c0_s7 | direct_out_b44_c0_s6_use_e0_exclude_c0_s6);
wire direct_out_b44_c0_s9_use_e0_exclude_c0_s9 = ($unsigned(direct_out_b44_c0_s3_use_e0_exclude_c0_s3) < $unsigned(initial_r4127_read));
wire direct_out_b44_c0_s10_use_e0_exclude_c0_s10 = (!direct_out_b44_c0_s8_use_e0_exclude_c0_s8);
wire [31:0] direct_out_b44_c0_s11_use_e0_exclude_c0_s11;
wire direct_out_b44_c0_s12_use_e0_exclude_c0_s12 = (direct_out_b44_c0_s11_use_e0_exclude_c0_s11 >> 31);
wire [31:0] initial_r4132_read;
wire direct_out_b44_c0_s13_use_e0_exclude_c0_s13 = ($signed(32'd4294967295) < $signed(initial_r4132_read));
wire direct_out_b44_c0_s14_use_e0_exclude_c0_s14 = (direct_out_b44_c0_s8_use_e0_exclude_c0_s8 | direct_out_b44_c0_s13_use_e0_exclude_c0_s13);
wire [31:0] direct_out_b44_c0_s15_use_e0_exclude_c0_s15 = (direct_out_b44_c0_s5_use_e0_exclude_c0_s5 + {{31{1'b0}}, direct_out_b44_c0_s9_use_e0_exclude_c0_s9});
wire [31:0] initial_r4134_read;
wire [31:0] direct_out_b44_c0_s20_use_e0_exclude_c0_s20 = (initial_r4134_read + {{31{1'b0}}, direct_out_b44_c0_s12_use_e0_exclude_c0_s12});
wire [31:0] initial_r4133_read;
wire [31:0] direct_out_b44_c0_s21_use_e0_exclude_c0_s21 = (direct_out_b44_c0_s8_use_e0_exclude_c0_s8 ? initial_r4133_read : initial_r4139_read);
wire [31:0] direct_out_b44_c0_s22_use_e0_exclude_c0_s22 = (direct_out_b44_c0_s14_use_e0_exclude_c0_s14 ? initial_r4132_read : initial_r4139_read);
wire [31:0] initial_r4131_read;
wire [31:0] direct_out_b44_c0_s23_use_e0_exclude_c0_s23 = (initial_r4131_read + {{31{1'b0}}, direct_out_b44_c0_s10_use_e0_exclude_c0_s10});
wire [31:0] initial_r4130_read;
wire [31:0] direct_out_b44_c2_s1_use_e2_exclude_c2_s1 = (product_word_b44_c0_s1_use_e2_exclude_c0_s1 + initial_r4130_read);
wire direct_out_b44_c2_s2_use_e2_exclude_c2_s2;
wire [31:0] direct_out_b44_c2_s3_use_e2_exclude_c2_s3 = (direct_out_b44_c2_s1_use_e2_exclude_c2_s1 + {{31{1'b0}}, direct_out_b44_c2_s2_use_e2_exclude_c2_s2});
wire blk44_c2_branch_use_e2;
wire blk45_r0_live = blk45_r0_token_q;
wire [31:0] initial_r4137_read;
wire [31:0] initial_r4138_read;
wire blk46_r0_live = blk46_r0_token_q;
wire [1:0] blk46_commit = {1'd0, blk46_r0_live};
wire [15:0] direct_out_b46_c0_s1_use_e0_exclude_c0_s1 = initial_r4135_read[15:0];
wire [15:0] store_b46_c0_s2_payload_use_e0 = {{{16{1'b0}}, direct_out_b46_c0_s1_use_e0_exclude_c0_s1}};
wire [15:0] direct_out_b46_c0_s3_use_e0_exclude_c0_s3 = initial_r4137_read[15:0];
wire [15:0] store_b46_c0_s4_payload_use_e0 = {{{16{1'b0}}, direct_out_b46_c0_s3_use_e0_exclude_c0_s3}};
wire [15:0] direct_out_b46_c0_s5_use_e0_exclude_c0_s5 = initial_r4138_read[15:0];
wire [15:0] store_b46_c0_s6_payload_use_e0 = {{{16{1'b0}}, direct_out_b46_c0_s5_use_e0_exclude_c0_s5}};
wire [15:0] pipeline_b36_v4180_g0_read_e0_w16u = (blk36_admission_first ? 16'd0 : pipeline_b36_v4180_g0_q);
wire [15:0] pipeline_b37_v4182_g0_read_e0_w16u = (blk37_admission_first ? 16'd0 : pipeline_b37_v4182_g0_q);
wire blk7_r0_take_0 = (blk7_r0_c3_commit & blk7_c3_branch_use_e3);
wire blk7_r0_take_1 = (blk7_r0_c3_commit & (!blk7_c3_branch_use_e3));
wire blk13_r0_take_0 = (blk13_r0_live & blk13_c0_branch_use_e0);
wire blk13_r0_take_1 = (blk13_r0_live & (!blk13_c0_branch_use_e0));
wire blk15_r0_take_0 = ((blk15_r0_live & blk15_c0_branch_use_e0) & blk15_c0_branch_1t_use_e0);
wire blk15_r0_take_1 = ((blk15_r0_live & blk15_c0_branch_use_e0) & blk15_c0_branch_1f_use_e0);
wire blk15_r0_take_2 = (blk15_r0_live & blk15_c0_branch_0f_use_e0);
wire blk20_r0_take_0 = (blk20_r0_c2_active & blk20_c2_branch_use_e2);
wire blk20_r0_take_1 = (blk20_r0_c2_active & (!blk20_c2_branch_use_e2));
wire blk23_r0_take_0 = (blk23_r0_c0_commit & blk23_c0_branch_use_e0);
wire blk23_r0_take_1 = (blk23_r0_c0_commit & (!blk23_c0_branch_use_e0));
wire blk24_r0_take_0 = (blk24_r0_live & direct_out_b24_c0_s3_use_e0_exclude_c0_s3);
wire blk24_r0_take_1 = (blk24_r0_live & (!direct_out_b24_c0_s3_use_e0_exclude_c0_s3));
wire blk28_r0_take_0 = (blk28_r0_live & blk28_c0_branch_use_e0);
wire blk28_r0_take_1 = (blk28_r0_live & (!blk28_c0_branch_use_e0));
wire blk31_r0_take_0 = (blk31_r0_live & direct_out_b31_c0_s0_use_e0_exclude_c0_s0);
wire blk31_r0_take_1 = (blk31_r0_live & (!direct_out_b31_c0_s0_use_e0_exclude_c0_s0));
wire blk33_r0_take_0 = (blk33_r0_live & blk33_c0_branch_use_e0);
wire blk33_r0_take_1 = (blk33_r0_live & (!blk33_c0_branch_use_e0));
wire blk36_r0_take_0 = (blk36_r0_c1_selected & blk36_r0_drain_last);
wire blk37_r0_take_0 = (blk37_r0_c2_selected & blk37_r0_drain_last);
wire blk38_r0_take_0 = (blk38_r0_c0_commit & blk38_c0_branch_use_e0);
wire blk38_r0_take_1 = (blk38_r0_c0_commit & (!blk38_c0_branch_use_e0));
wire blk39_r0_take_0 = (blk39_r0_c0_commit & blk39_c0_branch_use_e0);
wire blk39_r0_take_1 = (blk39_r0_c0_commit & (!blk39_c0_branch_use_e0));
wire blk41_r0_take_0 = (blk41_r0_live & direct_out_b41_c0_s1_use_e0_exclude_c0_s1);
wire blk41_r0_take_1 = (blk41_r0_live & (!direct_out_b41_c0_s1_use_e0_exclude_c0_s1));
wire blk43_r0_take_0 = (blk43_r0_c4_active & blk43_c4_branch_use_e4);
wire blk43_r0_take_1 = (blk43_r0_c4_active & (!blk43_c4_branch_use_e4));
wire blk44_r0_take_0 = (blk44_r0_c2_active & blk44_c2_branch_use_e2);
wire blk44_r0_take_1 = (blk44_r0_c2_active & (!blk44_c2_branch_use_e2));
wire blk7_r0_reset = ((blk4_r0_live | blk32_r0_live) | (blk7_r0_take_0 | blk7_r0_take_1));
wire blk10_r0_reset = (blk8_r0_live | blk10_r0_c1023_active);
wire blk11_r0_arrive = (blk7_r0_take_0 | blk10_r0_c1023_active);
wire blk11_r0_reset = ((blk7_r0_take_0 | blk10_r0_c1023_active) | blk11_r0_c32_active);
wire blk20_r0_arrive = (blk16_r0_live | blk18_r0_live);
wire blk20_r0_reset = ((blk16_r0_live | blk18_r0_live) | (blk20_r0_take_0 | blk20_r0_take_1));
wire blk23_r0_first = (blk23_r0_first_q | blk20_r0_take_0);
wire blk27_r0_arrive = (blk20_r0_take_1 | blk26_r0_live);
wire blk27_r0_reset = ((blk20_r0_take_1 | blk26_r0_live) | blk27_r0_c1_active);
wire blk30_r0_reset = (blk28_r0_take_1 | blk30_r0_c11_commit);
wire blk36_r0_reset = (blk33_r0_take_1 | blk36_r0_take_0);
wire blk37_r0_reset = (blk35_r0_live | blk37_r0_take_0);
wire blk38_r0_first = blk38_r0_first_q;
wire blk39_r0_first = blk39_r0_first_q;
wire blk41_r0_first = blk41_r0_first_q;
wire blk43_r0_reset = ((blk41_r0_take_0 | blk42_r0_live) | (blk43_r0_take_0 | blk43_r0_take_1));
wire blk44_r0_reset = ((blk45_r0_live | blk46_r0_live) | (blk44_r0_take_0 | blk44_r0_take_1));
wire input_home_p0_pop = (((((blk7_r0_c0_commit | blk7_r0_c1_commit) | blk7_r0_c2_commit) | blk7_r0_c3_commit) | blk20_r0_c0_commit) | blk23_r0_c0_commit);
wire input_home_p0_present = (|input_home_p0_count);
wire [1:0] input_home_p0_remaining = (input_home_p0_count - {{1{1'b0}}, input_home_p0_pop});
wire [31:0] input_home_p0_head0 = input_home_p0_f0_r0;
wire endpoint0_ready = endpoint0_ready_q;
wire endpoint0_valid = (input_home_p0_present | stream_pin_endpoint0_peer);
wire endpoint0_handshake = (stream_pin_endpoint0_peer & endpoint0_ready);
wire stream_reserved_p1_next = ((stream_reserved_p1 + (blk36_r0_admit | blk37_r0_admit)) - (blk36_r0_c1_selected | blk37_r0_c1_selected));
wire [31:0] stream_enqueue_p1_field0;
wire stream_enqueue_p1_field1;
wire [1:0] endpoint1_reserved;
wire [1:0] endpoint1_quota;
wire endpoint1_enqueue;
wire [1:0] endpoint1_release;
wire capture_b37_c0_s1_enable_source_issue = blk37_commit[0];
wire capture_b37_c0_s1_enable_source_r0_next = capture_b37_c0_s1_enable_source_r0_next_q;
wire capture_b37_c0_s1_row_read_e2_age2_r0 = capture_b37_c0_s1_enable_source_r0_age1_q;
wire capture_b37_c0_s1_enable_source_allocated = (capture_b37_c0_s1_enable_source_issue ? capture_b37_c0_s1_enable_source_r0_next : 1'd0);
wire operator1_request = (blk11_r0_live & blk11_commit[0]);
wire operator3_request = (blk30_r0_live & blk30_commit[1]);
wire operator2_request = (blk27_r0_live & blk27_commit[0]);
wire operator4_request = (blk20_r0_live & blk20_commit[1]);
wire operator0_request = (blk8_r0_live & blk8_commit[0]);
wire operator1_body_slot0_live = (operator1_request | operator1_body_slot0_live_q);
wire [5:0] operator1_body_slot0_age = (operator1_request ? 6'd0 : operator1_body_slot0_age_q);
wire [5:0] operator1_body_slot0_age_saved = operator1_body_slot0_age_q;
wire operator1_body_p2_0_active = ((operator1_request & (!($unsigned(64'd31) < $unsigned({{63{1'b0}}, operator1_body_slot0_age})))) | (operator1_body_slot0_live_q & (!($unsigned(64'd31) < $unsigned({{58{1'b0}}, operator1_body_slot0_age_saved})))));
wire operator3_start;
wire operator3_body_complete;
wire operator3_body_can_start;
wire operator3_body_head = operator3_body_head_q;
wire operator3_body_tail = operator3_body_tail_q;
wire operator3_body_slot0_start = (operator3_start & (!operator3_body_head));
wire operator3_body_slot0_done = (operator3_body_complete & (!operator3_body_tail));
wire [3:0] operator3_body_slot0_scalar0_owner0;
wire operator3_body_slot1_start = (operator3_start & ($unsigned(operator3_body_head) == $unsigned(1'd1)));
wire operator3_body_slot1_done = (operator3_body_complete & ($unsigned(operator3_body_tail) == $unsigned(1'd1)));
wire [3:0] operator3_body_slot1_scalar0_owner0;
wire operator3_r0_complete_level;
wire operator3_body_p0_0_cursor = operator3_body_p0_0_cursor_q;
wire operator3_body_p0_0_read_cursor = ((operator3_start & (operator3_body_complete & ($unsigned((($unsigned(operator3_body_p0_0_cursor) == $unsigned(1'd1)) ? 1'd0 : (operator3_body_p0_0_cursor + 1'd1))) == $unsigned(operator3_body_head)))) ? operator3_body_head : operator3_body_p0_0_cursor);
wire [3:0] operator3_body_p0_0_source = (((!operator3_body_p0_0_read_cursor) ? operator3_body_slot0_scalar0_owner0 : 4'd0) | (($unsigned(operator3_body_p0_0_read_cursor) == $unsigned(1'd1)) ? operator3_body_slot1_scalar0_owner0 : 4'd0));
wire operator2_body_slot0_live = (operator2_request | operator2_body_slot0_live_q);
wire [1:0] operator2_body_slot0_age = (operator2_request ? 2'd0 : operator2_body_slot0_age_q);
wire [8:0] operator2_body_slot0_scalar0_owner0;
wire operator2_body_operator2_event0_s0 = (operator2_request & (!operator2_body_slot0_age));
wire operator4_body_slot0_live = (operator4_request | operator4_body_slot0_live_q);
wire [1:0] operator4_body_slot0_age = (operator4_request ? 2'd0 : operator4_body_slot0_age_q);
wire [1:0] operator4_body_slot0_age_saved = operator4_body_slot0_age_q;
wire [31:0] operator4_body_slot0_scalar0_owner0;
wire operator4_body_operator4_event1_s0 = (operator4_body_slot0_live_q & ($unsigned({{62{1'b0}}, operator4_body_slot0_age_saved}) == $unsigned(64'd1)));
wire operator0_body_slot0_live = (operator0_request | operator0_body_slot0_live_q);
wire [10:0] operator0_body_slot0_age = (operator0_request ? 11'd0 : operator0_body_slot0_age_q);
wire [10:0] operator0_body_slot0_age_saved = operator0_body_slot0_age_q;
wire operator0_body_p2_0_active = ((operator0_request & (!($unsigned(64'd1023) < $unsigned({{63{1'b0}}, operator0_body_slot0_age})))) | (operator0_body_slot0_live_q & (!($unsigned(64'd1023) < $unsigned({{53{1'b0}}, operator0_body_slot0_age_saved})))));
wire [31:0] blk7_write_1_0_4098_data = input_home_p0_head0[31:0];
wire [31:0] blk7_write_1_1_4099_data = input_home_p0_head0[31:0];
wire [31:0] blk7_write_1_2_4100_data = input_home_p0_head0[31:0];
wire [31:0] blk7_write_1_3_4101_data = input_home_p0_head0[31:0];
wire [31:0] blk20_write_1_0_4116_data = input_home_p0_head0[31:0];
wire [31:0] blk23_write_1_0_4140_data = input_home_p0_head0[31:0];
wire [31:0] blk20_write_3_1_4159_data;
wire blk20_write_3_1_4159_enable = (blk20_r0_live & blk20_r0_take_1);
wire [31:0] arch_w_r4159_c0_0_value = (blk20_write_3_1_4159_enable ? blk20_write_3_1_4159_data : blk23_write_1_0_4140_data);
wire arch_w_r4159_c0_0_valid = (blk20_write_3_1_4159_enable | blk23_r0_c0_commit);
wire fu_c0_int_mul__w32__o64__s32__s32__VDSP4_0_p0_0_select = (blk20_r0_live & blk20_r0_c0_active);
wire [31:0] fu_c0_int_mul__w32__o64__s32__s32__VDSP4_0_p0_0_value;
wire [31:0] fu_c0_int_mul__w32__o64__s32__s32__VDSP4_0_p1_0_value;
wire fu_c0_int_mul__w32__o64__s32__s32__VDSP4_0_ce_drive = ((blk20_r0_live & blk20_r0_c0_commit) | (blk44_r0_live & blk44_r0_c0_active));
wire [31:0] fu_c0_int_mul__w32__s32__s32__VDSP3_0_p0_0_value;
wire [31:0] fu_c0_int_mul__w32__s32__s32__VDSP3_0_p1_0_value;
wire [22:0] fu_c0_int_shift__w23__s23__u3__a5f0p0p1p2__VLUT52_0_p0_arm0 = {{7{direct_out_b43_c0_s1_use_e0_exclude_c0_s1[15]}}, direct_out_b43_c0_s1_use_e0_exclude_c0_s1};
wire [2:0] fu_c0_int_shift__w23__s23__u3__a5f0p0p1p2__VLUT52_0_p1_arm0;
wire fu_c0_int_shift__w23__s23__u3__a5f0p0p1p2__VLUT52_0_ce_drive = (blk43_r0_live & blk43_r0_c0_active);
wire [31:0] fu_c0_int_shift__w32__s32__u2__a5f0p0p1__VLUT72_0_a_drive = (blk23_r0_live ? initial_r4139_read : 32'd0);
wire [1:0] fu_c0_int_shift__w32__s32__u2__a5f0p0p1__VLUT72_0_p1_arm0;
wire [1:0] fu_c0_int_shift__w32__s32__u2__a5f0p0p1__VLUT72_0_b_drive = (blk23_r0_live ? fu_c0_int_shift__w32__s32__u2__a5f0p0p1__VLUT72_0_p1_arm0 : 2'd0);
wire fu_c0_int_shift__w32__s32__u2__a5f0p0p1__VLUT72_0_ce_drive = (blk23_r0_live & blk23_r0_c0_commit);
wire [31:0] fu_c0_int_shift__w32__s32__u3__a5f0p0p1p2__VLUT72_0_a_drive;
wire [2:0] fu_c0_int_shift__w32__s32__u3__a5f0p0p1p2__VLUT72_0_p1_arm0;
wire [2:0] fu_c0_int_shift__w32__s32__u3__a5f0p0p1p2__VLUT72_0_b_drive = (blk23_r0_live ? fu_c0_int_shift__w32__s32__u3__a5f0p0p1p2__VLUT72_0_p1_arm0 : 3'd0);
wire [2:0] fu_c0_int_shift__w8__s8__u3__VLUT11_0_p1_arm0;
wire [2:0] fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_0_p1_arm0;
wire [2:0] fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_1_p1_arm0;
wire [2:0] fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_2_p1_arm0;
wire [2:0] fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_3_p1_arm0;
// Stationary architectural register homes (one per
// register x invocation context; never per block).
reg [31:0] arch_r4096;
initial arch_r4096 = 0;
reg arch_r4097;
initial arch_r4097 = 0;
reg [31:0] arch_r4098;
initial arch_r4098 = 0;
reg [31:0] arch_r4099;
initial arch_r4099 = 0;
reg [31:0] arch_r4100;
initial arch_r4100 = 0;
reg [31:0] arch_r4101;
initial arch_r4101 = 0;
reg [15:0] arch_r4107;
initial arch_r4107 = 0;
reg [2:0] arch_r4111;
initial arch_r4111 = 0;
reg [1:0] arch_r4114;
initial arch_r4114 = 0;
reg [2:0] arch_r4115;
initial arch_r4115 = 0;
reg [31:0] arch_r4116;
initial arch_r4116 = 0;
reg [31:0] arch_r4117;
initial arch_r4117 = 0;
reg [31:0] arch_r4118;
initial arch_r4118 = 0;
reg arch_r4120;
initial arch_r4120 = 0;
reg [31:0] arch_r4121;
initial arch_r4121 = 0;
reg [31:0] arch_r4122;
initial arch_r4122 = 0;
reg arch_r4123;
initial arch_r4123 = 0;
reg [31:0] arch_r4125;
initial arch_r4125 = 0;
reg [31:0] arch_r4126;
initial arch_r4126 = 0;
reg [31:0] arch_r4127;
initial arch_r4127 = 0;
reg [31:0] arch_r4128;
initial arch_r4128 = 0;
reg [31:0] arch_r4129;
initial arch_r4129 = 0;
reg [31:0] arch_r4130;
initial arch_r4130 = 0;
reg [31:0] arch_r4131;
initial arch_r4131 = 0;
reg [31:0] arch_r4132;
initial arch_r4132 = 0;
reg [31:0] arch_r4133;
initial arch_r4133 = 0;
reg [31:0] arch_r4134;
initial arch_r4134 = 0;
reg [31:0] arch_r4135;
initial arch_r4135 = 0;
reg [8:0] arch_r4136;
initial arch_r4136 = 0;
reg [31:0] arch_r4137;
initial arch_r4137 = 0;
reg [31:0] arch_r4138;
initial arch_r4138 = 0;
reg [31:0] arch_r4139;
initial arch_r4139 = 0;
reg [31:0] arch_r4142;
initial arch_r4142 = 0;
reg [31:0] arch_r4143;
initial arch_r4143 = 0;
reg [31:0] arch_r4144;
initial arch_r4144 = 0;
reg [31:0] arch_r4145;
initial arch_r4145 = 0;
reg [31:0] arch_r4146;
initial arch_r4146 = 0;
reg [31:0] arch_r4147;
initial arch_r4147 = 0;
reg [31:0] arch_r4148;
initial arch_r4148 = 0;
reg [31:0] arch_r4149;
initial arch_r4149 = 0;
reg [31:0] arch_r4150;
initial arch_r4150 = 0;
reg [2:0] arch_r4151;
initial arch_r4151 = 0;
reg [15:0] arch_r4152;
initial arch_r4152 = 0;
reg [3:0] arch_r4153;
initial arch_r4153 = 0;
reg [31:0] arch_r4156;
initial arch_r4156 = 0;
reg [31:0] arch_r4157;
initial arch_r4157 = 0;
reg [8:0] arch_r4158;
initial arch_r4158 = 0;
reg [31:0] arch_r4159;
initial arch_r4159 = 0;
reg arch_r4177;
initial arch_r4177 = 0;
reg [2:0] arch_r4178;
initial arch_r4178 = 0;
reg [6:0] arch_r4179;
initial arch_r4179 = 0;
reg [9:0] arch_r4184;
initial arch_r4184 = 0;
reg [9:0] arch_r4186;
initial arch_r4186 = 0;
reg [14:0] arch_r4188;
initial arch_r4188 = 0;
reg [15:0] arch_r4189;
initial arch_r4189 = 0;
reg [15:0] arch_r4190;
initial arch_r4190 = 0;
reg [15:0] arch_r4191;
initial arch_r4191 = 0;
reg [9:0] arch_r4192;
initial arch_r4192 = 0;
reg [10:0] arch_r4193;
initial arch_r4193 = 0;
reg [10:0] arch_r4194;
initial arch_r4194 = 0;
reg [10:0] arch_r4195;
initial arch_r4195 = 0;
reg [10:0] arch_r4196;
initial arch_r4196 = 0;
reg [10:0] arch_r4197;
initial arch_r4197 = 0;
reg [10:0] arch_r4198;
initial arch_r4198 = 0;
reg [8:0] arch_r4215;
initial arch_r4215 = 0;
reg [3:0] arch_r4233;
initial arch_r4233 = 0;
reg arch_r4237;
initial arch_r4237 = 0;
wire [31:0] arch_r4104 = arch_r4096;
wire [31:0] arch_r4175 = arch_r4096;
wire arch_r4105 = arch_r4097;
wire [31:0] arch_r4160 = arch_r4125;
wire [31:0] arch_r4161 = arch_r4126;
wire [31:0] arch_r4162 = arch_r4127;
wire [31:0] arch_r4163 = arch_r4128;
wire [31:0] arch_r4164 = arch_r4129;
wire [31:0] arch_r4167 = arch_r4130;
wire [31:0] arch_r4171 = arch_r4131;
wire [31:0] arch_r4170 = arch_r4132;
wire [31:0] arch_r4169 = arch_r4133;
wire [31:0] arch_r4168 = arch_r4134;
wire [31:0] arch_r4214 = arch_r4137;
wire [31:0] arch_r4213 = arch_r4138;
wire [31:0] arch_r4216 = arch_r4139;
wire [31:0] arch_r4140 = arch_r4159;
wire [14:0] arch_r4205 = arch_r4188;
wire [15:0] arch_r4203 = arch_r4189;
wire [15:0] arch_r4202 = arch_r4190;
wire [15:0] arch_r4204 = arch_r4191;

// FU c0.int_mul__w32__o64__s32__s32__VDSP4[0]
wire [63:0] fu_c0_int_mul__w32__o64__s32__s32__VDSP4_0_y;
(* use_dsp = "yes" *)
siderix_kernel__siderix_int_mul_pipe #(
    .WIDTH(32),
    .A_WIDTH(32),
    .B_WIDTH(32),
    .A_SIGNED(1),
    .B_SIGNED(1),
    .OUT_WIDTH(64),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w32__o64__s32__s32__VDSP4_0 (
    .clk(clk),
    .reset(!rst_n),
    .ce(fu_c0_int_mul__w32__o64__s32__s32__VDSP4_0_ce_drive),
    .din0(fu_c0_int_mul__w32__o64__s32__s32__VDSP4_0_p0_0_value),
    .din1(fu_c0_int_mul__w32__o64__s32__s32__VDSP4_0_p1_0_value),
    .dout(fu_c0_int_mul__w32__o64__s32__s32__VDSP4_0_y)
);

// FU c0.int_mul__w32__s32__s32__VDSP3[0]
wire [31:0] fu_c0_int_mul__w32__s32__s32__VDSP3_0_y;
(* use_dsp = "yes" *)
siderix_kernel__siderix_int_mul_pipe #(
    .WIDTH(32),
    .A_WIDTH(32),
    .B_WIDTH(32),
    .A_SIGNED(1),
    .B_SIGNED(1),
    .OUT_WIDTH(32),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w32__s32__s32__VDSP3_0 (
    .clk(clk),
    .reset(!rst_n),
    .ce(fu_c0_int_mul__w32__o64__s32__s32__VDSP4_0_ce_drive),
    .din0(fu_c0_int_mul__w32__s32__s32__VDSP3_0_p0_0_value),
    .din1(fu_c0_int_mul__w32__s32__s32__VDSP3_0_p1_0_value),
    .dout(fu_c0_int_mul__w32__s32__s32__VDSP3_0_y)
);

// FU c0.int_shift__w23__s23__u3__a5f0p0p1p2__VLUT52[0]
wire [22:0] fu_c0_int_shift__w23__s23__u3__a5f0p0p1p2__VLUT52_0_y;
siderix_kernel__siderix_alu_shift #(
    .WIDTH(23),
    .SHIFT_W(5),
    .OUT_WIDTH(23),
    .OUTPUT_LATENCY(0),
    .FUNCTIONS(1),
    .POISON_IDLE(1)
) u_fu_c0_int_shift__w23__s23__u3__a5f0p0p1p2__VLUT52_0 (
    .clk(clk),
    .reset(!rst_n),
    .ce(fu_c0_int_shift__w23__s23__u3__a5f0p0p1p2__VLUT52_0_ce_drive),
    .sel(2'd0),
    .a(fu_c0_int_shift__w23__s23__u3__a5f0p0p1p2__VLUT52_0_p0_arm0),
    .shamt({1'b0, 1'b0, |(($unsigned(fu_c0_int_shift__w23__s23__u3__a5f0p0p1p2__VLUT52_0_p1_arm0) >> 2) & 1'b1), |(($unsigned(fu_c0_int_shift__w23__s23__u3__a5f0p0p1p2__VLUT52_0_p1_arm0) >> 1) & 1'b1), |(($unsigned(fu_c0_int_shift__w23__s23__u3__a5f0p0p1p2__VLUT52_0_p1_arm0) >> 0) & 1'b1)}),
    .y(fu_c0_int_shift__w23__s23__u3__a5f0p0p1p2__VLUT52_0_y)
);

// FU c0.int_shift__w32__s32__u2__a5f0p0p1__VLUT72[0]
wire [31:0] fu_c0_int_shift__w32__s32__u2__a5f0p0p1__VLUT72_0_y;
siderix_kernel__siderix_alu_shift #(
    .WIDTH(32),
    .SHIFT_W(5),
    .OUT_WIDTH(32),
    .OUTPUT_LATENCY(0),
    .FUNCTIONS(1),
    .POISON_IDLE(1)
) u_fu_c0_int_shift__w32__s32__u2__a5f0p0p1__VLUT72_0 (
    .clk(clk),
    .reset(!rst_n),
    .ce(fu_c0_int_shift__w32__s32__u2__a5f0p0p1__VLUT72_0_ce_drive),
    .sel(2'd0),
    .a(fu_c0_int_shift__w32__s32__u2__a5f0p0p1__VLUT72_0_a_drive),
    .shamt({1'b0, 1'b0, 1'b0, |(($unsigned(fu_c0_int_shift__w32__s32__u2__a5f0p0p1__VLUT72_0_b_drive) >> 1) & 1'b1), |(($unsigned(fu_c0_int_shift__w32__s32__u2__a5f0p0p1__VLUT72_0_b_drive) >> 0) & 1'b1)}),
    .y(fu_c0_int_shift__w32__s32__u2__a5f0p0p1__VLUT72_0_y)
);

// FU c0.int_shift__w32__s32__u3__a5f0p0p1p2__VLUT72[0]
wire [31:0] fu_c0_int_shift__w32__s32__u3__a5f0p0p1p2__VLUT72_0_y;
siderix_kernel__siderix_alu_shift #(
    .WIDTH(32),
    .SHIFT_W(5),
    .OUT_WIDTH(32),
    .OUTPUT_LATENCY(0),
    .FUNCTIONS(2),
    .POISON_IDLE(1)
) u_fu_c0_int_shift__w32__s32__u3__a5f0p0p1p2__VLUT72_0 (
    .clk(clk),
    .reset(!rst_n),
    .ce(fu_c0_int_shift__w32__s32__u2__a5f0p0p1__VLUT72_0_ce_drive),
    .sel(2'd1),
    .a(fu_c0_int_shift__w32__s32__u3__a5f0p0p1p2__VLUT72_0_a_drive),
    .shamt({1'b0, 1'b0, |(($unsigned(fu_c0_int_shift__w32__s32__u3__a5f0p0p1p2__VLUT72_0_b_drive) >> 2) & 1'b1), |(($unsigned(fu_c0_int_shift__w32__s32__u3__a5f0p0p1p2__VLUT72_0_b_drive) >> 1) & 1'b1), |(($unsigned(fu_c0_int_shift__w32__s32__u3__a5f0p0p1p2__VLUT72_0_b_drive) >> 0) & 1'b1)}),
    .y(fu_c0_int_shift__w32__s32__u3__a5f0p0p1p2__VLUT72_0_y)
);

// FU c0.int_shift__w8__s8__u3__VLUT11[0]
wire [7:0] fu_c0_int_shift__w8__s8__u3__VLUT11_0_y;
siderix_kernel__siderix_alu_shift #(
    .WIDTH(8),
    .SHIFT_W(3),
    .OUT_WIDTH(8),
    .OUTPUT_LATENCY(0),
    .FUNCTIONS(1),
    .POISON_IDLE(1)
) u_fu_c0_int_shift__w8__s8__u3__VLUT11_0 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk35_r0_live),
    .sel(2'd0),
    .a(8'd255),
    .shamt(fu_c0_int_shift__w8__s8__u3__VLUT11_0_p1_arm0),
    .y(fu_c0_int_shift__w8__s8__u3__VLUT11_0_y)
);

// FU c0.int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17[0]
wire [8:0] fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_0_y;
siderix_kernel__siderix_alu_shift #(
    .WIDTH(9),
    .SHIFT_W(4),
    .OUT_WIDTH(9),
    .OUTPUT_LATENCY(0),
    .FUNCTIONS(2),
    .POISON_IDLE(1)
) u_fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_0 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk37_r0_live),
    .sel(2'd1),
    .a(direct_out_b37_c1_s6_use_e1_exclude_c1_s6),
    .shamt({1'b0, |(($unsigned(fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_0_p1_arm0) >> 2) & 1'b1), |(($unsigned(fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_0_p1_arm0) >> 1) & 1'b1), |(($unsigned(fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_0_p1_arm0) >> 0) & 1'b1)}),
    .y(fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_0_y)
);

// FU c0.int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17[1]
wire [8:0] fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_1_y;
siderix_kernel__siderix_alu_shift #(
    .WIDTH(9),
    .SHIFT_W(4),
    .OUT_WIDTH(9),
    .OUTPUT_LATENCY(0),
    .FUNCTIONS(2),
    .POISON_IDLE(1)
) u_fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_1 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk37_r0_live),
    .sel(2'd1),
    .a(direct_out_b37_c1_s7_use_e1_exclude_c1_s7),
    .shamt({1'b0, |(($unsigned(fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_1_p1_arm0) >> 2) & 1'b1), |(($unsigned(fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_1_p1_arm0) >> 1) & 1'b1), |(($unsigned(fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_1_p1_arm0) >> 0) & 1'b1)}),
    .y(fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_1_y)
);

// FU c0.int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17[2]
wire [8:0] fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_2_y;
siderix_kernel__siderix_alu_shift #(
    .WIDTH(9),
    .SHIFT_W(4),
    .OUT_WIDTH(9),
    .OUTPUT_LATENCY(0),
    .FUNCTIONS(2),
    .POISON_IDLE(1)
) u_fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_2 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk37_r0_live),
    .sel(2'd1),
    .a(direct_out_b37_c1_s8_use_e1_exclude_c1_s8),
    .shamt({1'b0, |(($unsigned(fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_2_p1_arm0) >> 2) & 1'b1), |(($unsigned(fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_2_p1_arm0) >> 1) & 1'b1), |(($unsigned(fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_2_p1_arm0) >> 0) & 1'b1)}),
    .y(fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_2_y)
);

// FU c0.int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17[3]
wire [8:0] fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_3_y;
siderix_kernel__siderix_alu_shift #(
    .WIDTH(9),
    .SHIFT_W(4),
    .OUT_WIDTH(9),
    .OUTPUT_LATENCY(0),
    .FUNCTIONS(2),
    .POISON_IDLE(1)
) u_fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_3 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk37_r0_live),
    .sel(2'd1),
    .a(direct_out_b37_c1_s9_use_e1_exclude_c1_s9),
    .shamt({1'b0, |(($unsigned(fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_3_p1_arm0) >> 2) & 1'b1), |(($unsigned(fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_3_p1_arm0) >> 1) & 1'b1), |(($unsigned(fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_3_p1_arm0) >> 0) & 1'b1)}),
    .y(fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_3_y)
);

// bank_10 (512 words × 16 bits)
wire bank_10_p0_en;
wire [8:0] bank_10_p0_addr;
wire signed [15:0] bank_10_p0_wdata;
wire bank_10_p1_en;
wire signed [15:0] bank_10_p1_rdata;
wire signed [15:0] bank_10_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(16), .ADDR_W(9), .DEPTH(512), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(16), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_10 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_10_p0_en),
    .w_addr(bank_10_p0_addr[8:0]),
    .w_data(bank_10_p0_wdata[15:0]),
    .w_be(1'd1),
    .r_en(bank_10_p1_en),
    .r_addr(direct_out_b42_c0_s0_use_e0_exclude_c0_s0[8:0]),
    .r_data(bank_10_p1_rdata), .r_data_native(bank_10_p1_rdata_native)
);

// bank_14 (512 words × 16 bits)
wire bank_14_p0_en;
wire [8:0] bank_14_p0_addr;
wire signed [15:0] bank_14_p0_wdata;
wire bank_14_p1_en;
wire signed [15:0] bank_14_p1_rdata;
wire signed [15:0] bank_14_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(16), .ADDR_W(9), .DEPTH(512), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(16), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_14 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_14_p0_en),
    .w_addr(bank_14_p0_addr[8:0]),
    .w_data(bank_14_p0_wdata[15:0]),
    .w_be(1'd1),
    .r_en(bank_14_p1_en),
    .r_addr(direct_out_b42_c0_s2_use_e0_exclude_c0_s2[8:0]),
    .r_data(bank_14_p1_rdata), .r_data_native(bank_14_p1_rdata_native)
);

// bank_18 (512 words × 16 bits)
wire bank_18_p0_en;
wire [8:0] bank_18_p0_addr;
wire signed [15:0] bank_18_p0_wdata;
wire bank_18_p1_en;
wire signed [15:0] bank_18_p1_rdata;
wire signed [15:0] bank_18_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(16), .ADDR_W(9), .DEPTH(512), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(16), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_18 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_18_p0_en),
    .w_addr(bank_18_p0_addr[8:0]),
    .w_data(bank_18_p0_wdata[15:0]),
    .w_be(1'd1),
    .r_en(bank_18_p1_en),
    .r_addr(direct_out_b42_c0_s4_use_e0_exclude_c0_s4[8:0]),
    .r_data(bank_18_p1_rdata), .r_data_native(bank_18_p1_rdata_native)
);

// bank_22 (512 words × 16 bits)
wire bank_22_p0_en;
wire [8:0] bank_22_p0_addr;
wire signed [15:0] bank_22_p0_wdata;
wire bank_22_p1_en;
wire [8:0] bank_22_p1_addr;
wire signed [15:0] bank_22_p1_rdata;
wire signed [15:0] bank_22_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(16), .ADDR_W(9), .DEPTH(512), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(16), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_22 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_22_p0_en),
    .w_addr(bank_22_p0_addr[8:0]),
    .w_data(bank_22_p0_wdata[15:0]),
    .w_be(1'd1),
    .r_en(bank_22_p1_en),
    .r_addr(bank_22_p1_addr[8:0]),
    .r_data(bank_22_p1_rdata), .r_data_native(bank_22_p1_rdata_native)
);

// bank_26 (512 words × 16 bits)
wire bank_26_p0_en;
wire [8:0] bank_26_p0_addr;
wire signed [15:0] bank_26_p0_wdata;
wire bank_26_p1_en;
wire signed [15:0] bank_26_p1_rdata;
wire signed [15:0] bank_26_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(16), .ADDR_W(9), .DEPTH(512), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(16), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_26 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_26_p0_en),
    .w_addr(bank_26_p0_addr[8:0]),
    .w_data(bank_26_p0_wdata[15:0]),
    .w_be(1'd1),
    .r_en(bank_26_p1_en),
    .r_addr(direct_out_b39_c0_s1_use_e0_exclude_c0_s1[8:0]),
    .r_data(bank_26_p1_rdata), .r_data_native(bank_26_p1_rdata_native)
);

// bank_30 (512 words × 16 bits)
wire bank_30_p0_en;
wire [8:0] bank_30_p0_addr;
wire signed [15:0] bank_30_p0_wdata;
wire bank_30_p1_en;
wire [8:0] bank_30_p1_addr;
wire signed [15:0] bank_30_p1_rdata;
wire signed [15:0] bank_30_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(16), .ADDR_W(9), .DEPTH(512), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(16), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_30 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_30_p0_en),
    .w_addr(bank_30_p0_addr[8:0]),
    .w_data(bank_30_p0_wdata[15:0]),
    .w_be(1'd1),
    .r_en(bank_30_p1_en),
    .r_addr(bank_30_p1_addr[8:0]),
    .r_data(bank_30_p1_rdata), .r_data_native(bank_30_p1_rdata_native)
);

// bank_1024 (2048 words × 32 bits)
wire bank_1024_p0_en;
wire bank_1024_p0_we;
wire [10:0] bank_1024_p0_addr;
wire signed [31:0] bank_1024_p0_wdata;
wire signed [31:0] bank_1024_p0_rdata;
wire bank_1024_p1_en;
wire bank_1024_p1_we;
wire [10:0] bank_1024_p1_addr;
wire signed [31:0] bank_1024_p1_wdata;
wire signed [31:0] bank_1024_p1_rdata;
siderix_kernel__siderix_bram_tdp #(.WORD_W(32), .ADDR_W(11), .DEPTH(2048), .READ_LATENCY(1), .USE_XPM(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0), .WRITE_MODE_A("read_first"), .WRITE_MODE_B("read_first")) bank_1024 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .p0_en(bank_1024_p0_en),
    .p0_we(bank_1024_p0_we),
    .p0_addr(bank_1024_p0_addr[10:0]),
    .p0_be(1'd1),
    .p0_wdata(bank_1024_p0_wdata[31:0]),
    .p0_rdata(bank_1024_p0_rdata),
    .p1_en(bank_1024_p1_en),
    .p1_we(bank_1024_p1_we),
    .p1_addr(bank_1024_p1_addr[10:0]),
    .p1_be(1'd1),
    .p1_wdata(bank_1024_p1_wdata[31:0]),
    .p1_rdata(bank_1024_p1_rdata)
);

// bank_1025 (2048 words × 32 bits)
wire bank_1025_p0_en;
wire bank_1025_p0_we;
wire [10:0] bank_1025_p0_addr;
wire signed [31:0] bank_1025_p0_wdata;
wire signed [31:0] bank_1025_p0_rdata;
wire bank_1025_p1_en;
wire bank_1025_p1_we;
wire [10:0] bank_1025_p1_addr;
wire signed [31:0] bank_1025_p1_wdata;
wire signed [31:0] bank_1025_p1_rdata;
siderix_kernel__siderix_bram_tdp #(.WORD_W(32), .ADDR_W(11), .DEPTH(2048), .READ_LATENCY(1), .USE_XPM(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0), .WRITE_MODE_A("read_first"), .WRITE_MODE_B("read_first")) bank_1025 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .p0_en(bank_1025_p0_en),
    .p0_we(bank_1025_p0_we),
    .p0_addr(bank_1025_p0_addr[10:0]),
    .p0_be(1'd1),
    .p0_wdata(bank_1025_p0_wdata[31:0]),
    .p0_rdata(bank_1025_p0_rdata),
    .p1_en(bank_1025_p1_en),
    .p1_we(bank_1025_p1_we),
    .p1_addr(bank_1025_p1_addr[10:0]),
    .p1_be(1'd1),
    .p1_wdata(bank_1025_p1_wdata[31:0]),
    .p1_rdata(bank_1025_p1_rdata)
);

// bank_1026 (2048 words × 32 bits)
wire bank_1026_p0_en;
wire bank_1026_p0_we;
wire [10:0] bank_1026_p0_addr;
wire signed [31:0] bank_1026_p0_wdata;
wire signed [31:0] bank_1026_p0_rdata;
wire bank_1026_p1_en;
wire bank_1026_p1_we;
wire [10:0] bank_1026_p1_addr;
wire signed [31:0] bank_1026_p1_wdata;
wire signed [31:0] bank_1026_p1_rdata;
siderix_kernel__siderix_bram_tdp #(.WORD_W(32), .ADDR_W(11), .DEPTH(2048), .READ_LATENCY(1), .USE_XPM(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0), .WRITE_MODE_A("read_first"), .WRITE_MODE_B("read_first")) bank_1026 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .p0_en(bank_1026_p0_en),
    .p0_we(bank_1026_p0_we),
    .p0_addr(bank_1026_p0_addr[10:0]),
    .p0_be(1'd1),
    .p0_wdata(bank_1026_p0_wdata[31:0]),
    .p0_rdata(bank_1026_p0_rdata),
    .p1_en(bank_1026_p1_en),
    .p1_we(bank_1026_p1_we),
    .p1_addr(bank_1026_p1_addr[10:0]),
    .p1_be(1'd1),
    .p1_wdata(bank_1026_p1_wdata[31:0]),
    .p1_rdata(bank_1026_p1_rdata)
);

// bank_1027 (2048 words × 32 bits)
wire bank_1027_p0_en;
wire bank_1027_p0_we;
wire [10:0] bank_1027_p0_addr;
wire signed [31:0] bank_1027_p0_wdata;
wire signed [31:0] bank_1027_p0_rdata;
wire bank_1027_p1_en;
wire bank_1027_p1_we;
wire [10:0] bank_1027_p1_addr;
wire signed [31:0] bank_1027_p1_wdata;
wire signed [31:0] bank_1027_p1_rdata;
siderix_kernel__siderix_bram_tdp #(.WORD_W(32), .ADDR_W(11), .DEPTH(2048), .READ_LATENCY(1), .USE_XPM(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0), .WRITE_MODE_A("read_first"), .WRITE_MODE_B("read_first")) bank_1027 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .p0_en(bank_1027_p0_en),
    .p0_we(bank_1027_p0_we),
    .p0_addr(bank_1027_p0_addr[10:0]),
    .p0_be(1'd1),
    .p0_wdata(bank_1027_p0_wdata[31:0]),
    .p0_rdata(bank_1027_p0_rdata),
    .p1_en(bank_1027_p1_en),
    .p1_we(bank_1027_p1_we),
    .p1_addr(bank_1027_p1_addr[10:0]),
    .p1_be(1'd1),
    .p1_wdata(bank_1027_p1_wdata[31:0]),
    .p1_rdata(bank_1027_p1_rdata)
);

// bank_1028 (2048 words × 32 bits)
wire bank_1028_p0_en;
wire bank_1028_p0_we;
wire [10:0] bank_1028_p0_addr;
wire signed [31:0] bank_1028_p0_wdata;
wire signed [31:0] bank_1028_p0_rdata;
wire bank_1028_p1_en;
wire bank_1028_p1_we;
wire [10:0] bank_1028_p1_addr;
wire signed [31:0] bank_1028_p1_wdata;
wire signed [31:0] bank_1028_p1_rdata;
siderix_kernel__siderix_bram_tdp #(.WORD_W(32), .ADDR_W(11), .DEPTH(2048), .READ_LATENCY(1), .USE_XPM(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0), .WRITE_MODE_A("read_first"), .WRITE_MODE_B("read_first")) bank_1028 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .p0_en(bank_1028_p0_en),
    .p0_we(bank_1028_p0_we),
    .p0_addr(bank_1028_p0_addr[10:0]),
    .p0_be(1'd1),
    .p0_wdata(bank_1028_p0_wdata[31:0]),
    .p0_rdata(bank_1028_p0_rdata),
    .p1_en(bank_1028_p1_en),
    .p1_we(bank_1028_p1_we),
    .p1_addr(bank_1028_p1_addr[10:0]),
    .p1_be(1'd1),
    .p1_wdata(bank_1028_p1_wdata[31:0]),
    .p1_rdata(bank_1028_p1_rdata)
);

// bank_1029 (2048 words × 32 bits)
wire bank_1029_p0_en;
wire bank_1029_p0_we;
wire [10:0] bank_1029_p0_addr;
wire signed [31:0] bank_1029_p0_wdata;
wire signed [31:0] bank_1029_p0_rdata;
wire bank_1029_p1_en;
wire bank_1029_p1_we;
wire [10:0] bank_1029_p1_addr;
wire signed [31:0] bank_1029_p1_wdata;
wire signed [31:0] bank_1029_p1_rdata;
siderix_kernel__siderix_bram_tdp #(.WORD_W(32), .ADDR_W(11), .DEPTH(2048), .READ_LATENCY(1), .USE_XPM(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0), .WRITE_MODE_A("read_first"), .WRITE_MODE_B("read_first")) bank_1029 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .p0_en(bank_1029_p0_en),
    .p0_we(bank_1029_p0_we),
    .p0_addr(bank_1029_p0_addr[10:0]),
    .p0_be(1'd1),
    .p0_wdata(bank_1029_p0_wdata[31:0]),
    .p0_rdata(bank_1029_p0_rdata),
    .p1_en(bank_1029_p1_en),
    .p1_we(bank_1029_p1_we),
    .p1_addr(bank_1029_p1_addr[10:0]),
    .p1_be(1'd1),
    .p1_wdata(bank_1029_p1_wdata[31:0]),
    .p1_rdata(bank_1029_p1_rdata)
);

// bank_1030 (2048 words × 32 bits)
wire bank_1030_p0_en;
wire bank_1030_p0_we;
wire [10:0] bank_1030_p0_addr;
wire signed [31:0] bank_1030_p0_wdata;
wire signed [31:0] bank_1030_p0_rdata;
wire bank_1030_p1_en;
wire bank_1030_p1_we;
wire [10:0] bank_1030_p1_addr;
wire signed [31:0] bank_1030_p1_wdata;
wire signed [31:0] bank_1030_p1_rdata;
siderix_kernel__siderix_bram_tdp #(.WORD_W(32), .ADDR_W(11), .DEPTH(2048), .READ_LATENCY(1), .USE_XPM(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0), .WRITE_MODE_A("read_first"), .WRITE_MODE_B("read_first")) bank_1030 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .p0_en(bank_1030_p0_en),
    .p0_we(bank_1030_p0_we),
    .p0_addr(bank_1030_p0_addr[10:0]),
    .p0_be(1'd1),
    .p0_wdata(bank_1030_p0_wdata[31:0]),
    .p0_rdata(bank_1030_p0_rdata),
    .p1_en(bank_1030_p1_en),
    .p1_we(bank_1030_p1_we),
    .p1_addr(bank_1030_p1_addr[10:0]),
    .p1_be(1'd1),
    .p1_wdata(bank_1030_p1_wdata[31:0]),
    .p1_rdata(bank_1030_p1_rdata)
);

// bank_1031 (2048 words × 32 bits)
wire bank_1031_p0_en;
wire bank_1031_p0_we;
wire [10:0] bank_1031_p0_addr;
wire signed [31:0] bank_1031_p0_wdata;
wire signed [31:0] bank_1031_p0_rdata;
wire bank_1031_p1_en;
wire bank_1031_p1_we;
wire [10:0] bank_1031_p1_addr;
wire signed [31:0] bank_1031_p1_wdata;
wire signed [31:0] bank_1031_p1_rdata;
siderix_kernel__siderix_bram_tdp #(.WORD_W(32), .ADDR_W(11), .DEPTH(2048), .READ_LATENCY(1), .USE_XPM(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0), .WRITE_MODE_A("read_first"), .WRITE_MODE_B("read_first")) bank_1031 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .p0_en(bank_1031_p0_en),
    .p0_we(bank_1031_p0_we),
    .p0_addr(bank_1031_p0_addr[10:0]),
    .p0_be(1'd1),
    .p0_wdata(bank_1031_p0_wdata[31:0]),
    .p0_rdata(bank_1031_p0_rdata),
    .p1_en(bank_1031_p1_en),
    .p1_we(bank_1031_p1_we),
    .p1_addr(bank_1031_p1_addr[10:0]),
    .p1_be(1'd1),
    .p1_wdata(bank_1031_p1_wdata[31:0]),
    .p1_rdata(bank_1031_p1_rdata)
);

// bank_1052 (32 words × 1 bits)
wire bank_1052_p0_en;
wire [4:0] bank_1052_p0_addr;
wire signed bank_1052_p0_wdata;
wire signed bank_1052_p0_rdata;
wire bank_1052_p1_en;
wire [4:0] bank_1052_p1_addr;
wire signed bank_1052_p1_rdata;
wire signed bank_1052_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(1), .ADDR_W(5), .DEPTH(32), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(1), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_1052 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_1052_p0_en),
    .w_addr(bank_1052_p0_addr[4:0]),
    .w_data(bank_1052_p0_wdata),
    .w_be(1'd1),
    .r_en(bank_1052_p1_en),
    .r_addr(bank_1052_p1_addr[4:0]),
    .r_data(bank_1052_p1_rdata), .r_data_native(bank_1052_p1_rdata_native)
);

// bank_1053 (32 words × 1 bits)
wire bank_1053_p0_en;
wire [4:0] bank_1053_p0_addr;
wire signed bank_1053_p0_wdata;
wire signed bank_1053_p0_rdata;
wire bank_1053_p1_en;
wire [4:0] bank_1053_p1_addr;
wire signed bank_1053_p1_rdata;
wire signed bank_1053_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(1), .ADDR_W(5), .DEPTH(32), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(1), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_1053 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_1053_p0_en),
    .w_addr(bank_1053_p0_addr[4:0]),
    .w_data(bank_1053_p0_wdata),
    .w_be(1'd1),
    .r_en(bank_1053_p1_en),
    .r_addr(bank_1053_p1_addr[4:0]),
    .r_data(bank_1053_p1_rdata), .r_data_native(bank_1053_p1_rdata_native)
);

// bank_1054 (32 words × 1 bits)
wire bank_1054_p0_en;
wire [4:0] bank_1054_p0_addr;
wire signed bank_1054_p0_wdata;
wire signed bank_1054_p0_rdata;
wire bank_1054_p1_en;
wire [4:0] bank_1054_p1_addr;
wire signed bank_1054_p1_rdata;
wire signed bank_1054_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(1), .ADDR_W(5), .DEPTH(32), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(1), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_1054 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_1054_p0_en),
    .w_addr(bank_1054_p0_addr[4:0]),
    .w_data(bank_1054_p0_wdata),
    .w_be(1'd1),
    .r_en(bank_1054_p1_en),
    .r_addr(bank_1054_p1_addr[4:0]),
    .r_data(bank_1054_p1_rdata), .r_data_native(bank_1054_p1_rdata_native)
);

// bank_1055 (32 words × 1 bits)
wire bank_1055_p0_en;
wire [4:0] bank_1055_p0_addr;
wire signed bank_1055_p0_wdata;
wire signed bank_1055_p0_rdata;
wire bank_1055_p1_en;
wire [4:0] bank_1055_p1_addr;
wire signed bank_1055_p1_rdata;
wire signed bank_1055_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(1), .ADDR_W(5), .DEPTH(32), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(1), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_1055 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_1055_p0_en),
    .w_addr(bank_1055_p0_addr[4:0]),
    .w_data(bank_1055_p0_wdata),
    .w_be(1'd1),
    .r_en(bank_1055_p1_en),
    .r_addr(bank_1055_p1_addr[4:0]),
    .r_data(bank_1055_p1_rdata), .r_data_native(bank_1055_p1_rdata_native)
);

// bank_1056 (32 words × 1 bits)
wire bank_1056_p0_en;
wire [4:0] bank_1056_p0_addr;
wire signed bank_1056_p0_wdata;
wire signed bank_1056_p0_rdata;
wire bank_1056_p1_en;
wire [4:0] bank_1056_p1_addr;
wire signed bank_1056_p1_rdata;
wire signed bank_1056_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(1), .ADDR_W(5), .DEPTH(32), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(1), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_1056 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_1056_p0_en),
    .w_addr(bank_1056_p0_addr[4:0]),
    .w_data(bank_1056_p0_wdata),
    .w_be(1'd1),
    .r_en(bank_1056_p1_en),
    .r_addr(bank_1056_p1_addr[4:0]),
    .r_data(bank_1056_p1_rdata), .r_data_native(bank_1056_p1_rdata_native)
);

// bank_1057 (32 words × 1 bits)
wire bank_1057_p0_en;
wire [4:0] bank_1057_p0_addr;
wire signed bank_1057_p0_wdata;
wire signed bank_1057_p0_rdata;
wire bank_1057_p1_en;
wire [4:0] bank_1057_p1_addr;
wire signed bank_1057_p1_rdata;
wire signed bank_1057_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(1), .ADDR_W(5), .DEPTH(32), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(1), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_1057 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_1057_p0_en),
    .w_addr(bank_1057_p0_addr[4:0]),
    .w_data(bank_1057_p0_wdata),
    .w_be(1'd1),
    .r_en(bank_1057_p1_en),
    .r_addr(bank_1057_p1_addr[4:0]),
    .r_data(bank_1057_p1_rdata), .r_data_native(bank_1057_p1_rdata_native)
);

// bank_1058 (32 words × 1 bits)
wire bank_1058_p0_en;
wire [4:0] bank_1058_p0_addr;
wire signed bank_1058_p0_wdata;
wire signed bank_1058_p0_rdata;
wire bank_1058_p1_en;
wire [4:0] bank_1058_p1_addr;
wire signed bank_1058_p1_rdata;
wire signed bank_1058_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(1), .ADDR_W(5), .DEPTH(32), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(1), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_1058 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_1058_p0_en),
    .w_addr(bank_1058_p0_addr[4:0]),
    .w_data(bank_1058_p0_wdata),
    .w_be(1'd1),
    .r_en(bank_1058_p1_en),
    .r_addr(bank_1058_p1_addr[4:0]),
    .r_data(bank_1058_p1_rdata), .r_data_native(bank_1058_p1_rdata_native)
);

// bank_1059 (32 words × 1 bits)
wire bank_1059_p0_en;
wire [4:0] bank_1059_p0_addr;
wire signed bank_1059_p0_wdata;
wire signed bank_1059_p0_rdata;
wire bank_1059_p1_en;
wire [4:0] bank_1059_p1_addr;
wire signed bank_1059_p1_rdata;
wire signed bank_1059_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(1), .ADDR_W(5), .DEPTH(32), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(1), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_1059 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_1059_p0_en),
    .w_addr(bank_1059_p0_addr[4:0]),
    .w_data(bank_1059_p0_wdata),
    .w_be(1'd1),
    .r_en(bank_1059_p1_en),
    .r_addr(bank_1059_p1_addr[4:0]),
    .r_data(bank_1059_p1_rdata), .r_data_native(bank_1059_p1_rdata_native)
);

// bank_1060 (32 words × 1 bits)
wire bank_1060_p0_en;
wire [4:0] bank_1060_p0_addr;
wire signed bank_1060_p0_wdata;
wire signed bank_1060_p0_rdata;
wire bank_1060_p1_en;
wire [4:0] bank_1060_p1_addr;
wire signed bank_1060_p1_rdata;
wire signed bank_1060_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(1), .ADDR_W(5), .DEPTH(32), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(1), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_1060 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_1060_p0_en),
    .w_addr(bank_1060_p0_addr[4:0]),
    .w_data(bank_1060_p0_wdata),
    .w_be(1'd1),
    .r_en(bank_1060_p1_en),
    .r_addr(bank_1060_p1_addr[4:0]),
    .r_data(bank_1060_p1_rdata), .r_data_native(bank_1060_p1_rdata_native)
);

// bank_1061 (32 words × 1 bits)
wire bank_1061_p0_en;
wire [4:0] bank_1061_p0_addr;
wire signed bank_1061_p0_wdata;
wire signed bank_1061_p0_rdata;
wire bank_1061_p1_en;
wire [4:0] bank_1061_p1_addr;
wire signed bank_1061_p1_rdata;
wire signed bank_1061_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(1), .ADDR_W(5), .DEPTH(32), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(1), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_1061 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_1061_p0_en),
    .w_addr(bank_1061_p0_addr[4:0]),
    .w_data(bank_1061_p0_wdata),
    .w_be(1'd1),
    .r_en(bank_1061_p1_en),
    .r_addr(bank_1061_p1_addr[4:0]),
    .r_data(bank_1061_p1_rdata), .r_data_native(bank_1061_p1_rdata_native)
);

// bank_1062 (32 words × 1 bits)
wire bank_1062_p0_en;
wire [4:0] bank_1062_p0_addr;
wire signed bank_1062_p0_wdata;
wire signed bank_1062_p0_rdata;
wire bank_1062_p1_en;
wire [4:0] bank_1062_p1_addr;
wire signed bank_1062_p1_rdata;
wire signed bank_1062_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(1), .ADDR_W(5), .DEPTH(32), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(1), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_1062 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_1062_p0_en),
    .w_addr(bank_1062_p0_addr[4:0]),
    .w_data(bank_1062_p0_wdata),
    .w_be(1'd1),
    .r_en(bank_1062_p1_en),
    .r_addr(bank_1062_p1_addr[4:0]),
    .r_data(bank_1062_p1_rdata), .r_data_native(bank_1062_p1_rdata_native)
);

// bank_1063 (32 words × 1 bits)
wire bank_1063_p0_en;
wire [4:0] bank_1063_p0_addr;
wire signed bank_1063_p0_wdata;
wire signed bank_1063_p0_rdata;
wire bank_1063_p1_en;
wire [4:0] bank_1063_p1_addr;
wire signed bank_1063_p1_rdata;
wire signed bank_1063_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(1), .ADDR_W(5), .DEPTH(32), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(1), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_1063 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_1063_p0_en),
    .w_addr(bank_1063_p0_addr[4:0]),
    .w_data(bank_1063_p0_wdata),
    .w_be(1'd1),
    .r_en(bank_1063_p1_en),
    .r_addr(bank_1063_p1_addr[4:0]),
    .r_data(bank_1063_p1_rdata), .r_data_native(bank_1063_p1_rdata_native)
);

// bank_1064 (32 words × 1 bits)
wire bank_1064_p0_en;
wire [4:0] bank_1064_p0_addr;
wire signed bank_1064_p0_wdata;
wire signed bank_1064_p0_rdata;
wire bank_1064_p1_en;
wire [4:0] bank_1064_p1_addr;
wire signed bank_1064_p1_rdata;
wire signed bank_1064_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(1), .ADDR_W(5), .DEPTH(32), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(1), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_1064 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_1064_p0_en),
    .w_addr(bank_1064_p0_addr[4:0]),
    .w_data(bank_1064_p0_wdata),
    .w_be(1'd1),
    .r_en(bank_1064_p1_en),
    .r_addr(bank_1064_p1_addr[4:0]),
    .r_data(bank_1064_p1_rdata), .r_data_native(bank_1064_p1_rdata_native)
);

// bank_1065 (32 words × 1 bits)
wire bank_1065_p0_en;
wire [4:0] bank_1065_p0_addr;
wire signed bank_1065_p0_wdata;
wire signed bank_1065_p0_rdata;
wire bank_1065_p1_en;
wire [4:0] bank_1065_p1_addr;
wire signed bank_1065_p1_rdata;
wire signed bank_1065_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(1), .ADDR_W(5), .DEPTH(32), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(1), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_1065 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_1065_p0_en),
    .w_addr(bank_1065_p0_addr[4:0]),
    .w_data(bank_1065_p0_wdata),
    .w_be(1'd1),
    .r_en(bank_1065_p1_en),
    .r_addr(bank_1065_p1_addr[4:0]),
    .r_data(bank_1065_p1_rdata), .r_data_native(bank_1065_p1_rdata_native)
);

// bank_1066 (32 words × 1 bits)
wire bank_1066_p0_en;
wire [4:0] bank_1066_p0_addr;
wire signed bank_1066_p0_wdata;
wire signed bank_1066_p0_rdata;
wire bank_1066_p1_en;
wire [4:0] bank_1066_p1_addr;
wire signed bank_1066_p1_rdata;
wire signed bank_1066_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(1), .ADDR_W(5), .DEPTH(32), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(1), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_1066 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_1066_p0_en),
    .w_addr(bank_1066_p0_addr[4:0]),
    .w_data(bank_1066_p0_wdata),
    .w_be(1'd1),
    .r_en(bank_1066_p1_en),
    .r_addr(bank_1066_p1_addr[4:0]),
    .r_data(bank_1066_p1_rdata), .r_data_native(bank_1066_p1_rdata_native)
);

// bank_1067 (32 words × 1 bits)
wire bank_1067_p0_en;
wire [4:0] bank_1067_p0_addr;
wire signed bank_1067_p0_wdata;
wire signed bank_1067_p0_rdata;
wire bank_1067_p1_en;
wire [4:0] bank_1067_p1_addr;
wire signed bank_1067_p1_rdata;
wire signed bank_1067_p1_rdata_native;
siderix_kernel__siderix_ram_sdp #(.WORD_W(1), .ADDR_W(5), .DEPTH(32), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(1), .CLEAR_ON_RESET(0), .INIT_ENABLE(0)) bank_1067 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_1067_p0_en),
    .w_addr(bank_1067_p0_addr[4:0]),
    .w_data(bank_1067_p0_wdata),
    .w_be(1'd1),
    .r_en(bank_1067_p1_en),
    .r_addr(bank_1067_p1_addr[4:0]),
    .r_data(bank_1067_p1_rdata), .r_data_native(bank_1067_p1_rdata_native)
);

wire [2:0] decode_b36_c0_s3_position = (direct_out_b36_c0_s1_use_e0_exclude_c0_s1 & 7);
wire [2:0] decode_b37_c0_s2_position = (direct_out_b37_c0_s1_use_e0_exclude_c0_s1 & 7);
wire [3:0] decode_b41_c0_s0_position = (initial_r4192_read & 15);
wire [3:0] decode_b46_c0_s0_position = (initial_r4136_read & 15);
// Registered-read memory load pipeline
reg [2:0] mem_ld_b36_c0_s3_bank;
wire [2:0] mem_ld_b36_c0_s3_y_position = mem_ld_b36_c0_s3_bank;
wire [31:0] mem_ld_b36_c0_s3_y_value0 = bank_1024_p0_rdata;
wire [31:0] mem_ld_b36_c0_s3_y_value1 = bank_1025_p0_rdata;
wire [31:0] mem_ld_b36_c0_s3_y_value2 = bank_1026_p0_rdata;
wire [31:0] mem_ld_b36_c0_s3_y_value3 = bank_1027_p0_rdata;
wire [31:0] mem_ld_b36_c0_s3_y_value4 = bank_1028_p0_rdata;
wire [31:0] mem_ld_b36_c0_s3_y_value5 = bank_1029_p0_rdata;
wire [31:0] mem_ld_b36_c0_s3_y_value6 = bank_1030_p0_rdata;
wire [31:0] mem_ld_b36_c0_s3_y_value7 = bank_1031_p0_rdata;
wire [31:0] mem_ld_b36_c0_s3_y_response0 = (mem_ld_b36_c0_s3_y_position[0:0] ? mem_ld_b36_c0_s3_y_value1 : mem_ld_b36_c0_s3_y_value0);
wire [31:0] mem_ld_b36_c0_s3_y_response1 = (mem_ld_b36_c0_s3_y_position[0:0] ? mem_ld_b36_c0_s3_y_value3 : mem_ld_b36_c0_s3_y_value2);
wire [31:0] mem_ld_b36_c0_s3_y_response2 = (mem_ld_b36_c0_s3_y_position[1:1] ? mem_ld_b36_c0_s3_y_response1 : mem_ld_b36_c0_s3_y_response0);
wire [31:0] mem_ld_b36_c0_s3_y_response3 = (mem_ld_b36_c0_s3_y_position[0:0] ? mem_ld_b36_c0_s3_y_value5 : mem_ld_b36_c0_s3_y_value4);
wire [31:0] mem_ld_b36_c0_s3_y_response4 = (mem_ld_b36_c0_s3_y_position[0:0] ? mem_ld_b36_c0_s3_y_value7 : mem_ld_b36_c0_s3_y_value6);
wire [31:0] mem_ld_b36_c0_s3_y_response5 = (mem_ld_b36_c0_s3_y_position[1:1] ? mem_ld_b36_c0_s3_y_response4 : mem_ld_b36_c0_s3_y_response3);
wire [31:0] mem_ld_b36_c0_s3_y_response6 = (mem_ld_b36_c0_s3_y_position[2:2] ? mem_ld_b36_c0_s3_y_response5 : mem_ld_b36_c0_s3_y_response2);
wire signed [31:0] mem_ld_b36_c0_s3_y = mem_ld_b36_c0_s3_y_response6;
reg [2:0] mem_ld_b37_c0_s2_bank;
wire [2:0] mem_ld_b37_c0_s2_y_position = mem_ld_b37_c0_s2_bank;
wire [31:0] mem_ld_b37_c0_s2_y_value0 = bank_1024_p0_rdata;
wire [31:0] mem_ld_b37_c0_s2_y_value1 = bank_1025_p0_rdata;
wire [31:0] mem_ld_b37_c0_s2_y_value2 = bank_1026_p0_rdata;
wire [31:0] mem_ld_b37_c0_s2_y_value3 = bank_1027_p0_rdata;
wire [31:0] mem_ld_b37_c0_s2_y_value4 = bank_1028_p0_rdata;
wire [31:0] mem_ld_b37_c0_s2_y_value5 = bank_1029_p0_rdata;
wire [31:0] mem_ld_b37_c0_s2_y_value6 = bank_1030_p0_rdata;
wire [31:0] mem_ld_b37_c0_s2_y_value7 = bank_1031_p0_rdata;
wire [31:0] mem_ld_b37_c0_s2_y_response0 = (mem_ld_b37_c0_s2_y_position[0:0] ? mem_ld_b37_c0_s2_y_value1 : mem_ld_b37_c0_s2_y_value0);
wire [31:0] mem_ld_b37_c0_s2_y_response1 = (mem_ld_b37_c0_s2_y_position[0:0] ? mem_ld_b37_c0_s2_y_value3 : mem_ld_b37_c0_s2_y_value2);
wire [31:0] mem_ld_b37_c0_s2_y_response2 = (mem_ld_b37_c0_s2_y_position[1:1] ? mem_ld_b37_c0_s2_y_response1 : mem_ld_b37_c0_s2_y_response0);
wire [31:0] mem_ld_b37_c0_s2_y_response3 = (mem_ld_b37_c0_s2_y_position[0:0] ? mem_ld_b37_c0_s2_y_value5 : mem_ld_b37_c0_s2_y_value4);
wire [31:0] mem_ld_b37_c0_s2_y_response4 = (mem_ld_b37_c0_s2_y_position[0:0] ? mem_ld_b37_c0_s2_y_value7 : mem_ld_b37_c0_s2_y_value6);
wire [31:0] mem_ld_b37_c0_s2_y_response5 = (mem_ld_b37_c0_s2_y_position[1:1] ? mem_ld_b37_c0_s2_y_response4 : mem_ld_b37_c0_s2_y_response3);
wire [31:0] mem_ld_b37_c0_s2_y_response6 = (mem_ld_b37_c0_s2_y_position[2:2] ? mem_ld_b37_c0_s2_y_response5 : mem_ld_b37_c0_s2_y_response2);
wire signed [31:0] mem_ld_b37_c0_s2_y = mem_ld_b37_c0_s2_y_response6;
reg [2:0] mem_ld_b43_c1_s0_bank;
wire [2:0] mem_ld_b43_c1_s0_y_position = mem_ld_b43_c1_s0_bank;
wire [31:0] mem_ld_b43_c1_s0_y_value0 = bank_1024_p0_rdata;
wire [31:0] mem_ld_b43_c1_s0_y_value1 = bank_1025_p0_rdata;
wire [31:0] mem_ld_b43_c1_s0_y_value2 = bank_1026_p0_rdata;
wire [31:0] mem_ld_b43_c1_s0_y_value3 = bank_1027_p0_rdata;
wire [31:0] mem_ld_b43_c1_s0_y_value4 = bank_1028_p0_rdata;
wire [31:0] mem_ld_b43_c1_s0_y_value5 = bank_1029_p0_rdata;
wire [31:0] mem_ld_b43_c1_s0_y_value6 = bank_1030_p0_rdata;
wire [31:0] mem_ld_b43_c1_s0_y_value7 = bank_1031_p0_rdata;
wire [31:0] mem_ld_b43_c1_s0_y_response0 = (mem_ld_b43_c1_s0_y_position[0:0] ? mem_ld_b43_c1_s0_y_value1 : mem_ld_b43_c1_s0_y_value0);
wire [31:0] mem_ld_b43_c1_s0_y_response1 = (mem_ld_b43_c1_s0_y_position[0:0] ? mem_ld_b43_c1_s0_y_value3 : mem_ld_b43_c1_s0_y_value2);
wire [31:0] mem_ld_b43_c1_s0_y_response2 = (mem_ld_b43_c1_s0_y_position[1:1] ? mem_ld_b43_c1_s0_y_response1 : mem_ld_b43_c1_s0_y_response0);
wire [31:0] mem_ld_b43_c1_s0_y_response3 = (mem_ld_b43_c1_s0_y_position[0:0] ? mem_ld_b43_c1_s0_y_value5 : mem_ld_b43_c1_s0_y_value4);
wire [31:0] mem_ld_b43_c1_s0_y_response4 = (mem_ld_b43_c1_s0_y_position[0:0] ? mem_ld_b43_c1_s0_y_value7 : mem_ld_b43_c1_s0_y_value6);
wire [31:0] mem_ld_b43_c1_s0_y_response5 = (mem_ld_b43_c1_s0_y_position[1:1] ? mem_ld_b43_c1_s0_y_response4 : mem_ld_b43_c1_s0_y_response3);
wire [31:0] mem_ld_b43_c1_s0_y_response6 = (mem_ld_b43_c1_s0_y_position[2:2] ? mem_ld_b43_c1_s0_y_response5 : mem_ld_b43_c1_s0_y_response2);
wire signed [31:0] mem_ld_b43_c1_s0_y = mem_ld_b43_c1_s0_y_response6;

wire [7:0] mem_ld_b41_c0_s0_y;
// Producer-qualified local completion-value registers
reg [31:0] lreg_b30_c0_s3_3;
reg lreg_b36_c0_s2_2;
reg [13:0] lreg_b37_c0_s1_1 [0:1];
reg lreg_b37_c0_s3_3;
reg [7:0] lreg_b37_c1_s0_0;
reg [7:0] lreg_b37_c1_s1_1;
reg [7:0] lreg_b37_c1_s3_3;
reg [7:0] lreg_b37_c1_s5_5;
reg [8:0] lreg_b37_c1_s14_14;
reg [8:0] lreg_b37_c1_s15_15;
reg [8:0] lreg_b37_c1_s16_16;
reg [8:0] lreg_b37_c1_s17_17;
reg lreg_b43_c0_s11_11;
reg lreg_b43_c0_s13_13;
reg [24:0] lreg_b43_c0_s21_21;
reg [29:0] lreg_b43_c0_s23_23;
reg [8:0] lreg_b43_c0_s24_24;
reg [8:0] lreg_b43_c0_s30_30;
reg [15:0] lreg_b43_c0_s40_40;
reg [15:0] lreg_b43_c0_s42_42;
reg [31:0] lreg_b43_c2_s11_11;
reg [31:0] lreg_b43_c2_s15_15;

wire rr_f1_i0_done;
wire rr_f1_i0_ret;
wire rr_f1_i0_bank_1024_p0_en;
wire rr_f1_i0_bank_1024_p0_we;
wire rr_f1_i0_bank_1024_p0_be;
wire [10:0] rr_f1_i0_bank_1024_p0_addr;
wire [31:0] rr_f1_i0_bank_1024_p0_wdata;
wire rr_f1_i0_bank_1024_p1_en;
wire rr_f1_i0_bank_1024_p1_we;
wire rr_f1_i0_bank_1024_p1_be;
wire [10:0] rr_f1_i0_bank_1024_p1_addr;
wire [31:0] rr_f1_i0_bank_1024_p1_wdata;
wire rr_f1_i0_bank_1025_p0_en;
wire rr_f1_i0_bank_1025_p0_we;
wire rr_f1_i0_bank_1025_p0_be;
wire [10:0] rr_f1_i0_bank_1025_p0_addr;
wire [31:0] rr_f1_i0_bank_1025_p0_wdata;
wire rr_f1_i0_bank_1025_p1_en;
wire rr_f1_i0_bank_1025_p1_we;
wire rr_f1_i0_bank_1025_p1_be;
wire [10:0] rr_f1_i0_bank_1025_p1_addr;
wire [31:0] rr_f1_i0_bank_1025_p1_wdata;
wire rr_f1_i0_bank_1026_p0_en;
wire rr_f1_i0_bank_1026_p0_we;
wire rr_f1_i0_bank_1026_p0_be;
wire [10:0] rr_f1_i0_bank_1026_p0_addr;
wire [31:0] rr_f1_i0_bank_1026_p0_wdata;
wire rr_f1_i0_bank_1026_p1_en;
wire rr_f1_i0_bank_1026_p1_we;
wire rr_f1_i0_bank_1026_p1_be;
wire [10:0] rr_f1_i0_bank_1026_p1_addr;
wire [31:0] rr_f1_i0_bank_1026_p1_wdata;
wire rr_f1_i0_bank_1027_p0_en;
wire rr_f1_i0_bank_1027_p0_we;
wire rr_f1_i0_bank_1027_p0_be;
wire [10:0] rr_f1_i0_bank_1027_p0_addr;
wire [31:0] rr_f1_i0_bank_1027_p0_wdata;
wire rr_f1_i0_bank_1027_p1_en;
wire rr_f1_i0_bank_1027_p1_we;
wire rr_f1_i0_bank_1027_p1_be;
wire [10:0] rr_f1_i0_bank_1027_p1_addr;
wire [31:0] rr_f1_i0_bank_1027_p1_wdata;
wire rr_f1_i0_bank_1028_p0_en;
wire rr_f1_i0_bank_1028_p0_we;
wire rr_f1_i0_bank_1028_p0_be;
wire [10:0] rr_f1_i0_bank_1028_p0_addr;
wire [31:0] rr_f1_i0_bank_1028_p0_wdata;
wire rr_f1_i0_bank_1028_p1_en;
wire rr_f1_i0_bank_1028_p1_we;
wire rr_f1_i0_bank_1028_p1_be;
wire [10:0] rr_f1_i0_bank_1028_p1_addr;
wire [31:0] rr_f1_i0_bank_1028_p1_wdata;
wire rr_f1_i0_bank_1029_p0_en;
wire rr_f1_i0_bank_1029_p0_we;
wire rr_f1_i0_bank_1029_p0_be;
wire [10:0] rr_f1_i0_bank_1029_p0_addr;
wire [31:0] rr_f1_i0_bank_1029_p0_wdata;
wire rr_f1_i0_bank_1029_p1_en;
wire rr_f1_i0_bank_1029_p1_we;
wire rr_f1_i0_bank_1029_p1_be;
wire [10:0] rr_f1_i0_bank_1029_p1_addr;
wire [31:0] rr_f1_i0_bank_1029_p1_wdata;
wire rr_f1_i0_bank_1030_p0_en;
wire rr_f1_i0_bank_1030_p0_we;
wire rr_f1_i0_bank_1030_p0_be;
wire [10:0] rr_f1_i0_bank_1030_p0_addr;
wire [31:0] rr_f1_i0_bank_1030_p0_wdata;
wire rr_f1_i0_bank_1030_p1_en;
wire rr_f1_i0_bank_1030_p1_we;
wire rr_f1_i0_bank_1030_p1_be;
wire [10:0] rr_f1_i0_bank_1030_p1_addr;
wire [31:0] rr_f1_i0_bank_1030_p1_wdata;
wire rr_f1_i0_bank_1031_p0_en;
wire rr_f1_i0_bank_1031_p0_we;
wire rr_f1_i0_bank_1031_p0_be;
wire [10:0] rr_f1_i0_bank_1031_p0_addr;
wire [31:0] rr_f1_i0_bank_1031_p0_wdata;
wire rr_f1_i0_bank_1031_p1_en;
wire rr_f1_i0_bank_1031_p1_we;
wire rr_f1_i0_bank_1031_p1_be;
wire [10:0] rr_f1_i0_bank_1031_p1_addr;
wire [31:0] rr_f1_i0_bank_1031_p1_wdata;
wire rr_f1_i0_event_memory_0;
`ifdef SIDERIX_OBSERVE
assign u_rr_f1_i0.siderix_observe = siderix_observe;
assign u_rr_f1_i0.siderix_clock = siderix_clock;
assign u_rr_f1_i0.siderix_transcript = siderix_transcript;
always_comb u_rr_f1_i0.siderix_process = siderix_process;
`endif
wire rr_f1_i1_done;
wire rr_f1_i1_ret;
wire rr_f1_i1_bank_1052_p0_en;
wire rr_f1_i1_bank_1052_p0_we;
wire rr_f1_i1_bank_1052_p0_be;
wire [4:0] rr_f1_i1_bank_1052_p0_addr;
wire rr_f1_i1_bank_1052_p0_wdata;
wire rr_f1_i1_bank_1053_p0_en;
wire rr_f1_i1_bank_1053_p0_we;
wire rr_f1_i1_bank_1053_p0_be;
wire [4:0] rr_f1_i1_bank_1053_p0_addr;
wire rr_f1_i1_bank_1053_p0_wdata;
wire rr_f1_i1_bank_1054_p0_en;
wire rr_f1_i1_bank_1054_p0_we;
wire rr_f1_i1_bank_1054_p0_be;
wire [4:0] rr_f1_i1_bank_1054_p0_addr;
wire rr_f1_i1_bank_1054_p0_wdata;
wire rr_f1_i1_bank_1055_p0_en;
wire rr_f1_i1_bank_1055_p0_we;
wire rr_f1_i1_bank_1055_p0_be;
wire [4:0] rr_f1_i1_bank_1055_p0_addr;
wire rr_f1_i1_bank_1055_p0_wdata;
wire rr_f1_i1_bank_1056_p0_en;
wire rr_f1_i1_bank_1056_p0_we;
wire rr_f1_i1_bank_1056_p0_be;
wire [4:0] rr_f1_i1_bank_1056_p0_addr;
wire rr_f1_i1_bank_1056_p0_wdata;
wire rr_f1_i1_bank_1057_p0_en;
wire rr_f1_i1_bank_1057_p0_we;
wire rr_f1_i1_bank_1057_p0_be;
wire [4:0] rr_f1_i1_bank_1057_p0_addr;
wire rr_f1_i1_bank_1057_p0_wdata;
wire rr_f1_i1_bank_1058_p0_en;
wire rr_f1_i1_bank_1058_p0_we;
wire rr_f1_i1_bank_1058_p0_be;
wire [4:0] rr_f1_i1_bank_1058_p0_addr;
wire rr_f1_i1_bank_1058_p0_wdata;
wire rr_f1_i1_bank_1059_p0_en;
wire rr_f1_i1_bank_1059_p0_we;
wire rr_f1_i1_bank_1059_p0_be;
wire [4:0] rr_f1_i1_bank_1059_p0_addr;
wire rr_f1_i1_bank_1059_p0_wdata;
wire rr_f1_i1_bank_1060_p0_en;
wire rr_f1_i1_bank_1060_p0_we;
wire rr_f1_i1_bank_1060_p0_be;
wire [4:0] rr_f1_i1_bank_1060_p0_addr;
wire rr_f1_i1_bank_1060_p0_wdata;
wire rr_f1_i1_bank_1061_p0_en;
wire rr_f1_i1_bank_1061_p0_we;
wire rr_f1_i1_bank_1061_p0_be;
wire [4:0] rr_f1_i1_bank_1061_p0_addr;
wire rr_f1_i1_bank_1061_p0_wdata;
wire rr_f1_i1_bank_1062_p0_en;
wire rr_f1_i1_bank_1062_p0_we;
wire rr_f1_i1_bank_1062_p0_be;
wire [4:0] rr_f1_i1_bank_1062_p0_addr;
wire rr_f1_i1_bank_1062_p0_wdata;
wire rr_f1_i1_bank_1063_p0_en;
wire rr_f1_i1_bank_1063_p0_we;
wire rr_f1_i1_bank_1063_p0_be;
wire [4:0] rr_f1_i1_bank_1063_p0_addr;
wire rr_f1_i1_bank_1063_p0_wdata;
wire rr_f1_i1_bank_1064_p0_en;
wire rr_f1_i1_bank_1064_p0_we;
wire rr_f1_i1_bank_1064_p0_be;
wire [4:0] rr_f1_i1_bank_1064_p0_addr;
wire rr_f1_i1_bank_1064_p0_wdata;
wire rr_f1_i1_bank_1065_p0_en;
wire rr_f1_i1_bank_1065_p0_we;
wire rr_f1_i1_bank_1065_p0_be;
wire [4:0] rr_f1_i1_bank_1065_p0_addr;
wire rr_f1_i1_bank_1065_p0_wdata;
wire rr_f1_i1_bank_1066_p0_en;
wire rr_f1_i1_bank_1066_p0_we;
wire rr_f1_i1_bank_1066_p0_be;
wire [4:0] rr_f1_i1_bank_1066_p0_addr;
wire rr_f1_i1_bank_1066_p0_wdata;
wire rr_f1_i1_bank_1067_p0_en;
wire rr_f1_i1_bank_1067_p0_we;
wire rr_f1_i1_bank_1067_p0_be;
wire [4:0] rr_f1_i1_bank_1067_p0_addr;
wire rr_f1_i1_bank_1067_p0_wdata;
wire rr_f1_i1_event_memory_0;
`ifdef SIDERIX_OBSERVE
assign u_rr_f1_i1.siderix_observe = siderix_observe;
assign u_rr_f1_i1.siderix_clock = siderix_clock;
assign u_rr_f1_i1.siderix_transcript = siderix_transcript;
always_comb u_rr_f1_i1.siderix_process = siderix_process;
`endif
wire rr_f1_i2_done;
wire rr_f1_i2_ret;
wire rr_f1_i2_bank_1052_p0_en;
wire rr_f1_i2_bank_1052_p0_we;
wire rr_f1_i2_bank_1052_p0_be;
wire [4:0] rr_f1_i2_bank_1052_p0_addr;
wire rr_f1_i2_bank_1052_p0_wdata;
wire rr_f1_i2_bank_1053_p0_en;
wire rr_f1_i2_bank_1053_p0_we;
wire rr_f1_i2_bank_1053_p0_be;
wire [4:0] rr_f1_i2_bank_1053_p0_addr;
wire rr_f1_i2_bank_1053_p0_wdata;
wire rr_f1_i2_bank_1054_p0_en;
wire rr_f1_i2_bank_1054_p0_we;
wire rr_f1_i2_bank_1054_p0_be;
wire [4:0] rr_f1_i2_bank_1054_p0_addr;
wire rr_f1_i2_bank_1054_p0_wdata;
wire rr_f1_i2_bank_1055_p0_en;
wire rr_f1_i2_bank_1055_p0_we;
wire rr_f1_i2_bank_1055_p0_be;
wire [4:0] rr_f1_i2_bank_1055_p0_addr;
wire rr_f1_i2_bank_1055_p0_wdata;
wire rr_f1_i2_bank_1056_p0_en;
wire rr_f1_i2_bank_1056_p0_we;
wire rr_f1_i2_bank_1056_p0_be;
wire [4:0] rr_f1_i2_bank_1056_p0_addr;
wire rr_f1_i2_bank_1056_p0_wdata;
wire rr_f1_i2_bank_1057_p0_en;
wire rr_f1_i2_bank_1057_p0_we;
wire rr_f1_i2_bank_1057_p0_be;
wire [4:0] rr_f1_i2_bank_1057_p0_addr;
wire rr_f1_i2_bank_1057_p0_wdata;
wire rr_f1_i2_bank_1058_p0_en;
wire rr_f1_i2_bank_1058_p0_we;
wire rr_f1_i2_bank_1058_p0_be;
wire [4:0] rr_f1_i2_bank_1058_p0_addr;
wire rr_f1_i2_bank_1058_p0_wdata;
wire rr_f1_i2_bank_1059_p0_en;
wire rr_f1_i2_bank_1059_p0_we;
wire rr_f1_i2_bank_1059_p0_be;
wire [4:0] rr_f1_i2_bank_1059_p0_addr;
wire rr_f1_i2_bank_1059_p0_wdata;
wire rr_f1_i2_bank_1060_p0_en;
wire rr_f1_i2_bank_1060_p0_we;
wire rr_f1_i2_bank_1060_p0_be;
wire [4:0] rr_f1_i2_bank_1060_p0_addr;
wire rr_f1_i2_bank_1060_p0_wdata;
wire rr_f1_i2_bank_1061_p0_en;
wire rr_f1_i2_bank_1061_p0_we;
wire rr_f1_i2_bank_1061_p0_be;
wire [4:0] rr_f1_i2_bank_1061_p0_addr;
wire rr_f1_i2_bank_1061_p0_wdata;
wire rr_f1_i2_bank_1062_p0_en;
wire rr_f1_i2_bank_1062_p0_we;
wire rr_f1_i2_bank_1062_p0_be;
wire [4:0] rr_f1_i2_bank_1062_p0_addr;
wire rr_f1_i2_bank_1062_p0_wdata;
wire rr_f1_i2_bank_1063_p0_en;
wire rr_f1_i2_bank_1063_p0_we;
wire rr_f1_i2_bank_1063_p0_be;
wire [4:0] rr_f1_i2_bank_1063_p0_addr;
wire rr_f1_i2_bank_1063_p0_wdata;
wire rr_f1_i2_bank_1064_p0_en;
wire rr_f1_i2_bank_1064_p0_we;
wire rr_f1_i2_bank_1064_p0_be;
wire [4:0] rr_f1_i2_bank_1064_p0_addr;
wire rr_f1_i2_bank_1064_p0_wdata;
wire rr_f1_i2_bank_1065_p0_en;
wire rr_f1_i2_bank_1065_p0_we;
wire rr_f1_i2_bank_1065_p0_be;
wire [4:0] rr_f1_i2_bank_1065_p0_addr;
wire rr_f1_i2_bank_1065_p0_wdata;
wire rr_f1_i2_bank_1066_p0_en;
wire rr_f1_i2_bank_1066_p0_we;
wire rr_f1_i2_bank_1066_p0_be;
wire [4:0] rr_f1_i2_bank_1066_p0_addr;
wire rr_f1_i2_bank_1066_p0_wdata;
wire rr_f1_i2_bank_1067_p0_en;
wire rr_f1_i2_bank_1067_p0_we;
wire rr_f1_i2_bank_1067_p0_be;
wire [4:0] rr_f1_i2_bank_1067_p0_addr;
wire rr_f1_i2_bank_1067_p0_wdata;
wire rr_f1_i2_event_memory_0;
`ifdef SIDERIX_OBSERVE
assign u_rr_f1_i2.siderix_observe = siderix_observe;
assign u_rr_f1_i2.siderix_clock = siderix_clock;
assign u_rr_f1_i2.siderix_transcript = siderix_transcript;
always_comb u_rr_f1_i2.siderix_process = siderix_process;
always_comb u_rr_f1_i2.siderix_input_0 = "";
`endif
wire rr_f1_i3_done;
wire rr_f1_i3_ret;
`ifdef SIDERIX_OBSERVE
assign u_rr_f1_i3.siderix_observe = siderix_observe;
assign u_rr_f1_i3.siderix_clock = siderix_clock;
assign u_rr_f1_i3.siderix_transcript = siderix_transcript;
always_comb u_rr_f1_i3.siderix_process = siderix_process;
always_comb u_rr_f1_i3.siderix_input_0 = "";
`endif
`ifdef SIDERIX_OBSERVE
always_comb u_rr_f1_i3.siderix_stream_stream_0 = siderix_stream_m_axis_out;
`endif
wire rr_f1_i3_stream_pin_endpoint0_consume;
wire rr_f1_i3_stream_pin_endpoint0_ready;
wire operator3_endpoint0_reserved;
wire operator3_endpoint0_quota;
wire operator3_endpoint0_enqueue;
wire operator3_endpoint0_release;
wire rr_f1_i3_stream_pin_endpoint0_publication;
wire [31:0] operator3_endpoint0_field0;
wire operator3_endpoint0_field1;
wire rr_f1_i4_done;
wire rr_f1_i4_ret;
wire rr_f1_i4_out_scalar_0;
`ifdef SIDERIX_OBSERVE
assign u_rr_f1_i4.siderix_observe = siderix_observe;
assign u_rr_f1_i4.siderix_clock = siderix_clock;
assign u_rr_f1_i4.siderix_transcript = siderix_transcript;
always_comb u_rr_f1_i4.siderix_process = siderix_process;
always_comb u_rr_f1_i4.siderix_input_0 = "";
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
assign stream_pin_endpoint1_reserved = endpoint1_reserved;
assign stream_pin_endpoint1_quota = endpoint1_quota;
assign stream_pin_endpoint1_enqueue = endpoint1_enqueue;
assign stream_pin_endpoint1_release = endpoint1_release;
assign stream_pin_endpoint1_publication = 1'd1;
assign stream_pin_endpoint1_field0 = stream_enqueue_p1_field0;
assign stream_pin_endpoint1_field1 = stream_enqueue_p1_field1;
siderix_kernel__siderix_operator_f1_d5 u_rr_f1_i0 (
    .clk(clk),
    .rst_n(rst_n),
    .start(operator0_request),
    .done(rr_f1_i0_done),
    .ret(rr_f1_i0_ret),
    .event_memory_0(rr_f1_i0_event_memory_0),
    .bank_1024_p0_en(rr_f1_i0_bank_1024_p0_en),
    .bank_1024_p0_we(rr_f1_i0_bank_1024_p0_we),
    .bank_1024_p0_addr(rr_f1_i0_bank_1024_p0_addr),
    .bank_1024_p0_wdata(rr_f1_i0_bank_1024_p0_wdata),
    .bank_1024_p0_be(rr_f1_i0_bank_1024_p0_be),
    .bank_1024_p0_rdata(bank_1024_p0_rdata),
    .bank_1024_p1_en(rr_f1_i0_bank_1024_p1_en),
    .bank_1024_p1_we(rr_f1_i0_bank_1024_p1_we),
    .bank_1024_p1_addr(rr_f1_i0_bank_1024_p1_addr),
    .bank_1024_p1_wdata(rr_f1_i0_bank_1024_p1_wdata),
    .bank_1024_p1_be(rr_f1_i0_bank_1024_p1_be),
    .bank_1024_p1_rdata(bank_1024_p1_rdata),
    .bank_1025_p0_en(rr_f1_i0_bank_1025_p0_en),
    .bank_1025_p0_we(rr_f1_i0_bank_1025_p0_we),
    .bank_1025_p0_addr(rr_f1_i0_bank_1025_p0_addr),
    .bank_1025_p0_wdata(rr_f1_i0_bank_1025_p0_wdata),
    .bank_1025_p0_be(rr_f1_i0_bank_1025_p0_be),
    .bank_1025_p0_rdata(bank_1025_p0_rdata),
    .bank_1025_p1_en(rr_f1_i0_bank_1025_p1_en),
    .bank_1025_p1_we(rr_f1_i0_bank_1025_p1_we),
    .bank_1025_p1_addr(rr_f1_i0_bank_1025_p1_addr),
    .bank_1025_p1_wdata(rr_f1_i0_bank_1025_p1_wdata),
    .bank_1025_p1_be(rr_f1_i0_bank_1025_p1_be),
    .bank_1025_p1_rdata(bank_1025_p1_rdata),
    .bank_1026_p0_en(rr_f1_i0_bank_1026_p0_en),
    .bank_1026_p0_we(rr_f1_i0_bank_1026_p0_we),
    .bank_1026_p0_addr(rr_f1_i0_bank_1026_p0_addr),
    .bank_1026_p0_wdata(rr_f1_i0_bank_1026_p0_wdata),
    .bank_1026_p0_be(rr_f1_i0_bank_1026_p0_be),
    .bank_1026_p0_rdata(bank_1026_p0_rdata),
    .bank_1026_p1_en(rr_f1_i0_bank_1026_p1_en),
    .bank_1026_p1_we(rr_f1_i0_bank_1026_p1_we),
    .bank_1026_p1_addr(rr_f1_i0_bank_1026_p1_addr),
    .bank_1026_p1_wdata(rr_f1_i0_bank_1026_p1_wdata),
    .bank_1026_p1_be(rr_f1_i0_bank_1026_p1_be),
    .bank_1026_p1_rdata(bank_1026_p1_rdata),
    .bank_1027_p0_en(rr_f1_i0_bank_1027_p0_en),
    .bank_1027_p0_we(rr_f1_i0_bank_1027_p0_we),
    .bank_1027_p0_addr(rr_f1_i0_bank_1027_p0_addr),
    .bank_1027_p0_wdata(rr_f1_i0_bank_1027_p0_wdata),
    .bank_1027_p0_be(rr_f1_i0_bank_1027_p0_be),
    .bank_1027_p0_rdata(bank_1027_p0_rdata),
    .bank_1027_p1_en(rr_f1_i0_bank_1027_p1_en),
    .bank_1027_p1_we(rr_f1_i0_bank_1027_p1_we),
    .bank_1027_p1_addr(rr_f1_i0_bank_1027_p1_addr),
    .bank_1027_p1_wdata(rr_f1_i0_bank_1027_p1_wdata),
    .bank_1027_p1_be(rr_f1_i0_bank_1027_p1_be),
    .bank_1027_p1_rdata(bank_1027_p1_rdata),
    .bank_1028_p0_en(rr_f1_i0_bank_1028_p0_en),
    .bank_1028_p0_we(rr_f1_i0_bank_1028_p0_we),
    .bank_1028_p0_addr(rr_f1_i0_bank_1028_p0_addr),
    .bank_1028_p0_wdata(rr_f1_i0_bank_1028_p0_wdata),
    .bank_1028_p0_be(rr_f1_i0_bank_1028_p0_be),
    .bank_1028_p0_rdata(bank_1028_p0_rdata),
    .bank_1028_p1_en(rr_f1_i0_bank_1028_p1_en),
    .bank_1028_p1_we(rr_f1_i0_bank_1028_p1_we),
    .bank_1028_p1_addr(rr_f1_i0_bank_1028_p1_addr),
    .bank_1028_p1_wdata(rr_f1_i0_bank_1028_p1_wdata),
    .bank_1028_p1_be(rr_f1_i0_bank_1028_p1_be),
    .bank_1028_p1_rdata(bank_1028_p1_rdata),
    .bank_1029_p0_en(rr_f1_i0_bank_1029_p0_en),
    .bank_1029_p0_we(rr_f1_i0_bank_1029_p0_we),
    .bank_1029_p0_addr(rr_f1_i0_bank_1029_p0_addr),
    .bank_1029_p0_wdata(rr_f1_i0_bank_1029_p0_wdata),
    .bank_1029_p0_be(rr_f1_i0_bank_1029_p0_be),
    .bank_1029_p0_rdata(bank_1029_p0_rdata),
    .bank_1029_p1_en(rr_f1_i0_bank_1029_p1_en),
    .bank_1029_p1_we(rr_f1_i0_bank_1029_p1_we),
    .bank_1029_p1_addr(rr_f1_i0_bank_1029_p1_addr),
    .bank_1029_p1_wdata(rr_f1_i0_bank_1029_p1_wdata),
    .bank_1029_p1_be(rr_f1_i0_bank_1029_p1_be),
    .bank_1029_p1_rdata(bank_1029_p1_rdata),
    .bank_1030_p0_en(rr_f1_i0_bank_1030_p0_en),
    .bank_1030_p0_we(rr_f1_i0_bank_1030_p0_we),
    .bank_1030_p0_addr(rr_f1_i0_bank_1030_p0_addr),
    .bank_1030_p0_wdata(rr_f1_i0_bank_1030_p0_wdata),
    .bank_1030_p0_be(rr_f1_i0_bank_1030_p0_be),
    .bank_1030_p0_rdata(bank_1030_p0_rdata),
    .bank_1030_p1_en(rr_f1_i0_bank_1030_p1_en),
    .bank_1030_p1_we(rr_f1_i0_bank_1030_p1_we),
    .bank_1030_p1_addr(rr_f1_i0_bank_1030_p1_addr),
    .bank_1030_p1_wdata(rr_f1_i0_bank_1030_p1_wdata),
    .bank_1030_p1_be(rr_f1_i0_bank_1030_p1_be),
    .bank_1030_p1_rdata(bank_1030_p1_rdata),
    .bank_1031_p0_en(rr_f1_i0_bank_1031_p0_en),
    .bank_1031_p0_we(rr_f1_i0_bank_1031_p0_we),
    .bank_1031_p0_addr(rr_f1_i0_bank_1031_p0_addr),
    .bank_1031_p0_wdata(rr_f1_i0_bank_1031_p0_wdata),
    .bank_1031_p0_be(rr_f1_i0_bank_1031_p0_be),
    .bank_1031_p0_rdata(bank_1031_p0_rdata),
    .bank_1031_p1_en(rr_f1_i0_bank_1031_p1_en),
    .bank_1031_p1_we(rr_f1_i0_bank_1031_p1_we),
    .bank_1031_p1_addr(rr_f1_i0_bank_1031_p1_addr),
    .bank_1031_p1_wdata(rr_f1_i0_bank_1031_p1_wdata),
    .bank_1031_p1_be(rr_f1_i0_bank_1031_p1_be),
    .bank_1031_p1_rdata(bank_1031_p1_rdata)
);
siderix_kernel__siderix_operator_f1_d6 u_rr_f1_i1 (
    .clk(clk),
    .rst_n(rst_n),
    .start(operator1_request),
    .done(rr_f1_i1_done),
    .ret(rr_f1_i1_ret),
    .event_memory_0(rr_f1_i1_event_memory_0),
    .bank_1052_p0_en(rr_f1_i1_bank_1052_p0_en),
    .bank_1052_p0_we(rr_f1_i1_bank_1052_p0_we),
    .bank_1052_p0_addr(rr_f1_i1_bank_1052_p0_addr),
    .bank_1052_p0_wdata(rr_f1_i1_bank_1052_p0_wdata),
    .bank_1052_p0_be(rr_f1_i1_bank_1052_p0_be),
    .bank_1052_p0_rdata(bank_1052_p0_rdata),
    .bank_1053_p0_en(rr_f1_i1_bank_1053_p0_en),
    .bank_1053_p0_we(rr_f1_i1_bank_1053_p0_we),
    .bank_1053_p0_addr(rr_f1_i1_bank_1053_p0_addr),
    .bank_1053_p0_wdata(rr_f1_i1_bank_1053_p0_wdata),
    .bank_1053_p0_be(rr_f1_i1_bank_1053_p0_be),
    .bank_1053_p0_rdata(bank_1053_p0_rdata),
    .bank_1054_p0_en(rr_f1_i1_bank_1054_p0_en),
    .bank_1054_p0_we(rr_f1_i1_bank_1054_p0_we),
    .bank_1054_p0_addr(rr_f1_i1_bank_1054_p0_addr),
    .bank_1054_p0_wdata(rr_f1_i1_bank_1054_p0_wdata),
    .bank_1054_p0_be(rr_f1_i1_bank_1054_p0_be),
    .bank_1054_p0_rdata(bank_1054_p0_rdata),
    .bank_1055_p0_en(rr_f1_i1_bank_1055_p0_en),
    .bank_1055_p0_we(rr_f1_i1_bank_1055_p0_we),
    .bank_1055_p0_addr(rr_f1_i1_bank_1055_p0_addr),
    .bank_1055_p0_wdata(rr_f1_i1_bank_1055_p0_wdata),
    .bank_1055_p0_be(rr_f1_i1_bank_1055_p0_be),
    .bank_1055_p0_rdata(bank_1055_p0_rdata),
    .bank_1056_p0_en(rr_f1_i1_bank_1056_p0_en),
    .bank_1056_p0_we(rr_f1_i1_bank_1056_p0_we),
    .bank_1056_p0_addr(rr_f1_i1_bank_1056_p0_addr),
    .bank_1056_p0_wdata(rr_f1_i1_bank_1056_p0_wdata),
    .bank_1056_p0_be(rr_f1_i1_bank_1056_p0_be),
    .bank_1056_p0_rdata(bank_1056_p0_rdata),
    .bank_1057_p0_en(rr_f1_i1_bank_1057_p0_en),
    .bank_1057_p0_we(rr_f1_i1_bank_1057_p0_we),
    .bank_1057_p0_addr(rr_f1_i1_bank_1057_p0_addr),
    .bank_1057_p0_wdata(rr_f1_i1_bank_1057_p0_wdata),
    .bank_1057_p0_be(rr_f1_i1_bank_1057_p0_be),
    .bank_1057_p0_rdata(bank_1057_p0_rdata),
    .bank_1058_p0_en(rr_f1_i1_bank_1058_p0_en),
    .bank_1058_p0_we(rr_f1_i1_bank_1058_p0_we),
    .bank_1058_p0_addr(rr_f1_i1_bank_1058_p0_addr),
    .bank_1058_p0_wdata(rr_f1_i1_bank_1058_p0_wdata),
    .bank_1058_p0_be(rr_f1_i1_bank_1058_p0_be),
    .bank_1058_p0_rdata(bank_1058_p0_rdata),
    .bank_1059_p0_en(rr_f1_i1_bank_1059_p0_en),
    .bank_1059_p0_we(rr_f1_i1_bank_1059_p0_we),
    .bank_1059_p0_addr(rr_f1_i1_bank_1059_p0_addr),
    .bank_1059_p0_wdata(rr_f1_i1_bank_1059_p0_wdata),
    .bank_1059_p0_be(rr_f1_i1_bank_1059_p0_be),
    .bank_1059_p0_rdata(bank_1059_p0_rdata),
    .bank_1060_p0_en(rr_f1_i1_bank_1060_p0_en),
    .bank_1060_p0_we(rr_f1_i1_bank_1060_p0_we),
    .bank_1060_p0_addr(rr_f1_i1_bank_1060_p0_addr),
    .bank_1060_p0_wdata(rr_f1_i1_bank_1060_p0_wdata),
    .bank_1060_p0_be(rr_f1_i1_bank_1060_p0_be),
    .bank_1060_p0_rdata(bank_1060_p0_rdata),
    .bank_1061_p0_en(rr_f1_i1_bank_1061_p0_en),
    .bank_1061_p0_we(rr_f1_i1_bank_1061_p0_we),
    .bank_1061_p0_addr(rr_f1_i1_bank_1061_p0_addr),
    .bank_1061_p0_wdata(rr_f1_i1_bank_1061_p0_wdata),
    .bank_1061_p0_be(rr_f1_i1_bank_1061_p0_be),
    .bank_1061_p0_rdata(bank_1061_p0_rdata),
    .bank_1062_p0_en(rr_f1_i1_bank_1062_p0_en),
    .bank_1062_p0_we(rr_f1_i1_bank_1062_p0_we),
    .bank_1062_p0_addr(rr_f1_i1_bank_1062_p0_addr),
    .bank_1062_p0_wdata(rr_f1_i1_bank_1062_p0_wdata),
    .bank_1062_p0_be(rr_f1_i1_bank_1062_p0_be),
    .bank_1062_p0_rdata(bank_1062_p0_rdata),
    .bank_1063_p0_en(rr_f1_i1_bank_1063_p0_en),
    .bank_1063_p0_we(rr_f1_i1_bank_1063_p0_we),
    .bank_1063_p0_addr(rr_f1_i1_bank_1063_p0_addr),
    .bank_1063_p0_wdata(rr_f1_i1_bank_1063_p0_wdata),
    .bank_1063_p0_be(rr_f1_i1_bank_1063_p0_be),
    .bank_1063_p0_rdata(bank_1063_p0_rdata),
    .bank_1064_p0_en(rr_f1_i1_bank_1064_p0_en),
    .bank_1064_p0_we(rr_f1_i1_bank_1064_p0_we),
    .bank_1064_p0_addr(rr_f1_i1_bank_1064_p0_addr),
    .bank_1064_p0_wdata(rr_f1_i1_bank_1064_p0_wdata),
    .bank_1064_p0_be(rr_f1_i1_bank_1064_p0_be),
    .bank_1064_p0_rdata(bank_1064_p0_rdata),
    .bank_1065_p0_en(rr_f1_i1_bank_1065_p0_en),
    .bank_1065_p0_we(rr_f1_i1_bank_1065_p0_we),
    .bank_1065_p0_addr(rr_f1_i1_bank_1065_p0_addr),
    .bank_1065_p0_wdata(rr_f1_i1_bank_1065_p0_wdata),
    .bank_1065_p0_be(rr_f1_i1_bank_1065_p0_be),
    .bank_1065_p0_rdata(bank_1065_p0_rdata),
    .bank_1066_p0_en(rr_f1_i1_bank_1066_p0_en),
    .bank_1066_p0_we(rr_f1_i1_bank_1066_p0_we),
    .bank_1066_p0_addr(rr_f1_i1_bank_1066_p0_addr),
    .bank_1066_p0_wdata(rr_f1_i1_bank_1066_p0_wdata),
    .bank_1066_p0_be(rr_f1_i1_bank_1066_p0_be),
    .bank_1066_p0_rdata(bank_1066_p0_rdata),
    .bank_1067_p0_en(rr_f1_i1_bank_1067_p0_en),
    .bank_1067_p0_we(rr_f1_i1_bank_1067_p0_we),
    .bank_1067_p0_addr(rr_f1_i1_bank_1067_p0_addr),
    .bank_1067_p0_wdata(rr_f1_i1_bank_1067_p0_wdata),
    .bank_1067_p0_be(rr_f1_i1_bank_1067_p0_be),
    .bank_1067_p0_rdata(bank_1067_p0_rdata)
);
siderix_kernel__siderix_operator_f1_d10 u_rr_f1_i2 (
    .clk(clk),
    .rst_n(rst_n),
    .start(operator2_request),
    .done(rr_f1_i2_done),
    .ret(rr_f1_i2_ret),
    .event_memory_0(rr_f1_i2_event_memory_0),
    .in_param_0(operator2_body_slot0_scalar0_owner0),
    .bank_1052_p0_en(rr_f1_i2_bank_1052_p0_en),
    .bank_1052_p0_we(rr_f1_i2_bank_1052_p0_we),
    .bank_1052_p0_addr(rr_f1_i2_bank_1052_p0_addr),
    .bank_1052_p0_wdata(rr_f1_i2_bank_1052_p0_wdata),
    .bank_1052_p0_be(rr_f1_i2_bank_1052_p0_be),
    .bank_1052_p0_rdata(bank_1052_p0_rdata),
    .bank_1053_p0_en(rr_f1_i2_bank_1053_p0_en),
    .bank_1053_p0_we(rr_f1_i2_bank_1053_p0_we),
    .bank_1053_p0_addr(rr_f1_i2_bank_1053_p0_addr),
    .bank_1053_p0_wdata(rr_f1_i2_bank_1053_p0_wdata),
    .bank_1053_p0_be(rr_f1_i2_bank_1053_p0_be),
    .bank_1053_p0_rdata(bank_1053_p0_rdata),
    .bank_1054_p0_en(rr_f1_i2_bank_1054_p0_en),
    .bank_1054_p0_we(rr_f1_i2_bank_1054_p0_we),
    .bank_1054_p0_addr(rr_f1_i2_bank_1054_p0_addr),
    .bank_1054_p0_wdata(rr_f1_i2_bank_1054_p0_wdata),
    .bank_1054_p0_be(rr_f1_i2_bank_1054_p0_be),
    .bank_1054_p0_rdata(bank_1054_p0_rdata),
    .bank_1055_p0_en(rr_f1_i2_bank_1055_p0_en),
    .bank_1055_p0_we(rr_f1_i2_bank_1055_p0_we),
    .bank_1055_p0_addr(rr_f1_i2_bank_1055_p0_addr),
    .bank_1055_p0_wdata(rr_f1_i2_bank_1055_p0_wdata),
    .bank_1055_p0_be(rr_f1_i2_bank_1055_p0_be),
    .bank_1055_p0_rdata(bank_1055_p0_rdata),
    .bank_1056_p0_en(rr_f1_i2_bank_1056_p0_en),
    .bank_1056_p0_we(rr_f1_i2_bank_1056_p0_we),
    .bank_1056_p0_addr(rr_f1_i2_bank_1056_p0_addr),
    .bank_1056_p0_wdata(rr_f1_i2_bank_1056_p0_wdata),
    .bank_1056_p0_be(rr_f1_i2_bank_1056_p0_be),
    .bank_1056_p0_rdata(bank_1056_p0_rdata),
    .bank_1057_p0_en(rr_f1_i2_bank_1057_p0_en),
    .bank_1057_p0_we(rr_f1_i2_bank_1057_p0_we),
    .bank_1057_p0_addr(rr_f1_i2_bank_1057_p0_addr),
    .bank_1057_p0_wdata(rr_f1_i2_bank_1057_p0_wdata),
    .bank_1057_p0_be(rr_f1_i2_bank_1057_p0_be),
    .bank_1057_p0_rdata(bank_1057_p0_rdata),
    .bank_1058_p0_en(rr_f1_i2_bank_1058_p0_en),
    .bank_1058_p0_we(rr_f1_i2_bank_1058_p0_we),
    .bank_1058_p0_addr(rr_f1_i2_bank_1058_p0_addr),
    .bank_1058_p0_wdata(rr_f1_i2_bank_1058_p0_wdata),
    .bank_1058_p0_be(rr_f1_i2_bank_1058_p0_be),
    .bank_1058_p0_rdata(bank_1058_p0_rdata),
    .bank_1059_p0_en(rr_f1_i2_bank_1059_p0_en),
    .bank_1059_p0_we(rr_f1_i2_bank_1059_p0_we),
    .bank_1059_p0_addr(rr_f1_i2_bank_1059_p0_addr),
    .bank_1059_p0_wdata(rr_f1_i2_bank_1059_p0_wdata),
    .bank_1059_p0_be(rr_f1_i2_bank_1059_p0_be),
    .bank_1059_p0_rdata(bank_1059_p0_rdata),
    .bank_1060_p0_en(rr_f1_i2_bank_1060_p0_en),
    .bank_1060_p0_we(rr_f1_i2_bank_1060_p0_we),
    .bank_1060_p0_addr(rr_f1_i2_bank_1060_p0_addr),
    .bank_1060_p0_wdata(rr_f1_i2_bank_1060_p0_wdata),
    .bank_1060_p0_be(rr_f1_i2_bank_1060_p0_be),
    .bank_1060_p0_rdata(bank_1060_p0_rdata),
    .bank_1061_p0_en(rr_f1_i2_bank_1061_p0_en),
    .bank_1061_p0_we(rr_f1_i2_bank_1061_p0_we),
    .bank_1061_p0_addr(rr_f1_i2_bank_1061_p0_addr),
    .bank_1061_p0_wdata(rr_f1_i2_bank_1061_p0_wdata),
    .bank_1061_p0_be(rr_f1_i2_bank_1061_p0_be),
    .bank_1061_p0_rdata(bank_1061_p0_rdata),
    .bank_1062_p0_en(rr_f1_i2_bank_1062_p0_en),
    .bank_1062_p0_we(rr_f1_i2_bank_1062_p0_we),
    .bank_1062_p0_addr(rr_f1_i2_bank_1062_p0_addr),
    .bank_1062_p0_wdata(rr_f1_i2_bank_1062_p0_wdata),
    .bank_1062_p0_be(rr_f1_i2_bank_1062_p0_be),
    .bank_1062_p0_rdata(bank_1062_p0_rdata),
    .bank_1063_p0_en(rr_f1_i2_bank_1063_p0_en),
    .bank_1063_p0_we(rr_f1_i2_bank_1063_p0_we),
    .bank_1063_p0_addr(rr_f1_i2_bank_1063_p0_addr),
    .bank_1063_p0_wdata(rr_f1_i2_bank_1063_p0_wdata),
    .bank_1063_p0_be(rr_f1_i2_bank_1063_p0_be),
    .bank_1063_p0_rdata(bank_1063_p0_rdata),
    .bank_1064_p0_en(rr_f1_i2_bank_1064_p0_en),
    .bank_1064_p0_we(rr_f1_i2_bank_1064_p0_we),
    .bank_1064_p0_addr(rr_f1_i2_bank_1064_p0_addr),
    .bank_1064_p0_wdata(rr_f1_i2_bank_1064_p0_wdata),
    .bank_1064_p0_be(rr_f1_i2_bank_1064_p0_be),
    .bank_1064_p0_rdata(bank_1064_p0_rdata),
    .bank_1065_p0_en(rr_f1_i2_bank_1065_p0_en),
    .bank_1065_p0_we(rr_f1_i2_bank_1065_p0_we),
    .bank_1065_p0_addr(rr_f1_i2_bank_1065_p0_addr),
    .bank_1065_p0_wdata(rr_f1_i2_bank_1065_p0_wdata),
    .bank_1065_p0_be(rr_f1_i2_bank_1065_p0_be),
    .bank_1065_p0_rdata(bank_1065_p0_rdata),
    .bank_1066_p0_en(rr_f1_i2_bank_1066_p0_en),
    .bank_1066_p0_we(rr_f1_i2_bank_1066_p0_we),
    .bank_1066_p0_addr(rr_f1_i2_bank_1066_p0_addr),
    .bank_1066_p0_wdata(rr_f1_i2_bank_1066_p0_wdata),
    .bank_1066_p0_be(rr_f1_i2_bank_1066_p0_be),
    .bank_1066_p0_rdata(bank_1066_p0_rdata),
    .bank_1067_p0_en(rr_f1_i2_bank_1067_p0_en),
    .bank_1067_p0_we(rr_f1_i2_bank_1067_p0_we),
    .bank_1067_p0_addr(rr_f1_i2_bank_1067_p0_addr),
    .bank_1067_p0_wdata(rr_f1_i2_bank_1067_p0_wdata),
    .bank_1067_p0_be(rr_f1_i2_bank_1067_p0_be),
    .bank_1067_p0_rdata(bank_1067_p0_rdata)
);
siderix_kernel__siderix_operator_f1_d22 u_rr_f1_i3 (
    .clk(clk),
    .rst_n(rst_n),
    .start(operator3_start),
    .done(rr_f1_i3_done),
    .ret(rr_f1_i3_ret),
    .in_param_0(operator3_body_p0_0_source),
    .stream_pin_endpoint0_available(stream_pin_endpoint1_available),
    .stream_pin_endpoint0_handshake(stream_pin_endpoint1_handshake),
    .stream_pin_endpoint0_consume(rr_f1_i3_stream_pin_endpoint0_consume),
    .stream_pin_endpoint0_drained(stream_pin_endpoint1_drained),
    .stream_pin_endpoint0_valid(stream_pin_endpoint1_valid),
    .stream_pin_endpoint0_ready(rr_f1_i3_stream_pin_endpoint0_ready),
    .stream_pin_endpoint0_reserved(operator3_endpoint0_reserved),
    .stream_pin_endpoint0_quota(operator3_endpoint0_quota),
    .stream_pin_endpoint0_enqueue(operator3_endpoint0_enqueue),
    .stream_pin_endpoint0_release(operator3_endpoint0_release),
    .stream_pin_endpoint0_publication(rr_f1_i3_stream_pin_endpoint0_publication),
    .stream_pin_endpoint0_offer_credit(stream_pin_endpoint1_offer_credit),
    .stream_pin_endpoint0_field0(operator3_endpoint0_field0),
    .stream_pin_endpoint0_field1(operator3_endpoint0_field1)
);
siderix_kernel__siderix_operator_f1_d36 u_rr_f1_i4 (
    .clk(clk),
    .rst_n(rst_n),
    .start(operator4_request),
    .done(rr_f1_i4_done),
    .ret(rr_f1_i4_ret),
    .out_scalar_0(rr_f1_i4_out_scalar_0),
    .in_param_0(operator4_body_slot0_scalar0_owner0)
);
assign blk7_r0_c0_commit = (blk7_r0_c0_active & input_home_p0_present);
assign blk7_r0_c1_commit = (blk7_r0_c1_active & input_home_p0_present);
assign blk7_r0_c2_commit = (blk7_r0_c2_active & input_home_p0_present);
assign blk7_r0_c3_commit = (blk7_r0_c3_active & input_home_p0_present);
wire blk7_r0_step = ((((blk7_r0_live & ((!blk7_r0_c0_active) | input_home_p0_present)) & ((!blk7_r0_c1_active) | input_home_p0_present)) & ((!blk7_r0_c2_active) | input_home_p0_present)) & ((!blk7_r0_c3_active) | input_home_p0_present));
wire [3:0] direct_out_b7_c0_s0_use_e0_exclude_c0_s0 = (blk7_write_1_0_4098_data[3:0] & 4'd8);
assign blk7_c3_branch_use_e3 = (!(|{{28{1'b0}}, arch_r4233}));
wire [15:0] direct_out_b11_c0_s0_use_e0_exclude_c0_s0 = arch_r4100[15:0];
assign blk13_c0_branch_use_e0 = ($unsigned({{16{1'b0}}, arch_r4107}) < $unsigned(32'd513));
assign direct_out_b14_c0_s0_use_e0_exclude_c0_s0 = ($unsigned({{16{1'b0}}, arch_r4107}) < $unsigned(32'd4097));
assign direct_out_b14_c0_s2_use_e0_exclude_c0_s2 = ($unsigned({{16{1'b0}}, arch_r4107}) < $unsigned(32'd2049));
assign direct_out_b14_c0_s4_use_e0_exclude_c0_s4 = ($unsigned({{16{1'b0}}, arch_r4107}) < $unsigned(32'd1025));
assign blk15_c0_branch_use_e0 = ($unsigned({{16{1'b0}}, arch_r4107}) < $unsigned(32'd129));
assign blk15_c0_branch_1t_use_e0 = (!(|{{16{1'b0}}, arch_r4107}));
assign blk15_c0_branch_1f_use_e0 = (|{{16{1'b0}}, arch_r4107});
assign blk15_c0_branch_0f_use_e0 = (!($unsigned({{16{1'b0}}, arch_r4107}) < $unsigned(32'd129)));
assign direct_out_b16_c0_s0_use_e0_exclude_c0_s0 = ($unsigned({{16{1'b0}}, arch_r4107}) < $unsigned(32'd257));
assign direct_out_b18_c0_s0_use_e0_exclude_c0_s0 = ($unsigned({{16{1'b0}}, arch_r4107}) < $unsigned(32'd65));
assign blk20_r0_c0_commit = (blk20_r0_c0_active & input_home_p0_present);
wire blk20_r0_step = (blk20_r0_live & ((!blk20_r0_c0_active) | input_home_p0_present));
wire [31:0] product_word_b20_c0_s0_use_e2_exclude_c0_s0 = (fu_c0_int_mul__w32__o64__s32__s32__VDSP4_0_y >> 32);
wire direct_out_b20_c0_s2_use_e0_exclude_c0_s2 = ($signed(blk20_write_1_0_4116_data) < $signed(32'd32767));
wire direct_out_b20_c0_s3_use_e0_exclude_c0_s3 = ($signed(32'd4294934528) < $signed(blk20_write_1_0_4116_data));
wire [31:0] direct_out_b20_c0_s4_use_e0_exclude_c0_s4 = (direct_out_b20_c0_s2_use_e0_exclude_c0_s2 ? blk20_write_1_0_4116_data : 32'd32767);
wire [31:0] direct_out_b20_c0_s5_use_e0_exclude_c0_s5 = (direct_out_b20_c0_s3_use_e0_exclude_c0_s3 ? blk20_write_1_0_4116_data : 32'd4294934528);
assign direct_out_b20_c0_s6_use_e0_exclude_c0_s6 = (blk20_write_1_0_4116_data ^ 32'd4294967295);
assign blk20_c2_branch_use_e2 = ($unsigned({{16{1'b0}}, arch_r4107}) != $unsigned(32'd1));
assign captured_output_b20_child4_out0_e2_w1s = (operator4_body_operator4_event1_s0 ? rr_f1_i4_out_scalar_0 : arch_r4120);
assign blk23_r0_c0_commit = (blk23_r0_live & input_home_p0_present);
wire direct_out_b23_c0_s2_use_e0_exclude_c0_s2 = ($unsigned(fu_c0_int_shift__w32__s32__u3__a5f0p0p1p2__VLUT72_0_y) < $unsigned(32'd511));
assign direct_out_b23_c0_s3_use_e0_exclude_c0_s3 = (direct_out_b23_c0_s2_use_e0_exclude_c0_s2 ? fu_c0_int_shift__w32__s32__u3__a5f0p0p1p2__VLUT72_0_y[8:0] : 9'd511);
assign initial_r4136_read = (blk23_r0_first ? 9'd0 : arch_r4136);
assign initial_r4139_read = (blk23_r0_first ? 32'd1 : arch_r4139);
assign direct_out_b24_c0_s0_use_e0_exclude_c0_s0 = (arch_r4100 >> 16);
assign direct_out_b24_c0_s3_use_e0_exclude_c0_s3 = (direct_out_b24_c0_s2_use_e0_exclude_c0_s2 & arch_r4105);
wire [15:0] direct_out_b24_c0_s4_use_e0_exclude_c0_s4 = $unsigned($signed(arch_r4099) >>> 16);
assign direct_out_b24_c0_s5_use_e0_exclude_c0_s5 = (arch_r4098 >> 9);
assign direct_out_b27_c0_s0_use_e0_exclude_c0_s0 = arch_r4159[15:0];
assign direct_out_b27_c0_s2_use_e0_exclude_c0_s2 = arch_r4157[15:0];
assign direct_out_b27_c0_s4_use_e0_exclude_c0_s4 = arch_r4156[15:0];
assign direct_out_b27_c0_s6_use_e0_exclude_c0_s6 = arch_r4160[15:0];
assign direct_out_b27_c0_s7_use_e0_exclude_c0_s7 = ({{16{arch_r4161[15]}}, arch_r4161[15:0]} << 16);
assign direct_out_b28_c0_s0_use_e0_exclude_c0_s0 = (arch_r4098[4:0] & 5'd16);
wire [31:0] direct_out_b29_c0_s0_use_e0_exclude_c0_s0 = (arch_r4104 + 32'd1);
assign blk30_r0_c2_ready = (stream_pin_endpoint1_available & operator3_r0_complete_level);
assign blk30_r0_c1_commit = (blk30_r0_c1_active & operator3_body_can_start);
wire blk30_r0_step = ((((((((((((blk30_r0_live & ((!blk30_r0_c0_active) | stream_pin_endpoint1_available)) & ((!blk30_r0_c1_active) | operator3_body_can_start)) & ((!blk30_r0_c2_active) | blk30_r0_c2_ready)) & ((!blk30_r0_c3_active) | stream_pin_endpoint1_available)) & ((!blk30_r0_c4_active) | stream_pin_endpoint1_available)) & ((!blk30_r0_c5_active) | stream_pin_endpoint1_available)) & ((!blk30_r0_c6_active) | stream_pin_endpoint1_available)) & ((!blk30_r0_c7_active) | stream_pin_endpoint1_available)) & ((!blk30_r0_c8_active) | stream_pin_endpoint1_available)) & ((!blk30_r0_c9_active) | stream_pin_endpoint1_available)) & ((!blk30_r0_c10_active) | stream_pin_endpoint1_available)) & ((!blk30_r0_c11_active) | stream_pin_endpoint1_available));
assign direct_out_b30_c0_s1_use_e0_exclude_c0_s1 = (arch_r4149 - arch_r4148);
assign direct_out_b30_c0_s2_use_e0_exclude_c0_s2 = ($unsigned(32'd1) < $unsigned(arch_r4147));
assign direct_out_b30_c0_s4_use_e0_exclude_c0_s4 = (arch_r4098[5:0] & 6'd32);
assign direct_out_b31_c0_s0_use_e0_exclude_c0_s0 = ($unsigned({{31{1'b0}}, arch_r4177}) != $unsigned(32'd1));
assign direct_out_b31_c0_s1_use_e0_exclude_c0_s1 = (arch_r4098 >> 6);
assign blk33_c0_branch_use_e0 = (|{{29{1'b0}}, arch_r4178});
wire [6:0] direct_out_b35_c0_s1_use_e0_exclude_c0_s1 = (fu_c0_int_shift__w8__s8__u3__VLUT11_0_y[6:0] ^ 7'd127);
wire blk36_admission_last_token = (blk36_r0_admit & blk36_admission_last_use_e0);
wire blk36_r0_preparation = (blk36_r0_live & blk36_r0_pending_q);
assign blk36_r0_admit = ((blk36_r0_live & blk36_r0_pending_q) & stream_pin_endpoint1_available);
assign direct_out_b36_c0_s0_use_e0_exclude_c0_s0 = ({{1{1'b0}}, pipeline_b36_v4180_g0_read_e0_w16u} + 17'd4);
assign direct_out_b36_c0_s1_use_e0_exclude_c0_s1 = (pipeline_b36_v4180_g0_read_e0_w16u >> 2);
wire direct_out_b36_c0_s2_use_e0_exclude_c0_s2 = ($unsigned({{16{1'b0}}, pipeline_b36_v4180_g0_read_e0_w16u}) == $unsigned(32'd65532));
wire blk37_admission_last_token = (blk37_r0_admit & blk37_admission_last_use_e0);
wire blk37_r0_preparation = (blk37_r0_live & blk37_r0_pending_q);
assign blk37_r0_admit = ((blk37_r0_live & blk37_r0_pending_q) & stream_pin_endpoint1_available);
assign direct_out_b37_c0_s0_use_e0_exclude_c0_s0 = ({{1{1'b0}}, pipeline_b37_v4182_g0_read_e0_w16u} + 17'd4);
assign direct_out_b37_c0_s1_use_e0_exclude_c0_s1 = (pipeline_b37_v4182_g0_read_e0_w16u >> 2);
wire direct_out_b37_c0_s3_use_e0_exclude_c0_s3 = ($unsigned({{16{1'b0}}, pipeline_b37_v4182_g0_read_e0_w16u}) == $unsigned(32'd65532));
wire [7:0] direct_out_b37_c1_s0_use_e1_exclude_c1_s0 = mem_ld_b37_c0_s2_y[7:0];
wire [7:0] direct_out_b37_c1_s1_use_e1_exclude_c1_s1 = (mem_ld_b37_c0_s2_y >> 24);
assign direct_out_b37_c1_s2_use_e1_exclude_c1_s2 = (mem_ld_b37_c0_s2_y >> 8);
assign direct_out_b37_c1_s4_use_e1_exclude_c1_s4 = (mem_ld_b37_c0_s2_y >> 16);
assign direct_out_b37_c1_s6_use_e1_exclude_c1_s6 = ({{1{1'b0}}, direct_out_b37_c1_s0_use_e1_exclude_c1_s0} + {{2{1'b0}}, arch_r4179});
assign direct_out_b37_c1_s7_use_e1_exclude_c1_s7 = ({{1{1'b0}}, direct_out_b37_c1_s3_use_e1_exclude_c1_s3} + {{2{1'b0}}, arch_r4179});
assign direct_out_b37_c1_s8_use_e1_exclude_c1_s8 = ({{1{1'b0}}, direct_out_b37_c1_s5_use_e1_exclude_c1_s5} + {{2{1'b0}}, arch_r4179});
assign direct_out_b37_c1_s9_use_e1_exclude_c1_s9 = ({{1{1'b0}}, direct_out_b37_c1_s1_use_e1_exclude_c1_s1} + {{2{1'b0}}, arch_r4179});
wire [8:0] direct_out_b37_c1_s14_use_e1_exclude_c1_s14 = ({{1{1'b0}}, direct_out_b37_c1_s0_use_e1_exclude_c1_s0} - {{1{1'b0}}, fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_0_y[7:0]});
wire [8:0] direct_out_b37_c1_s15_use_e1_exclude_c1_s15 = ({{1{1'b0}}, direct_out_b37_c1_s3_use_e1_exclude_c1_s3} - {{1{1'b0}}, fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_1_y[7:0]});
wire [8:0] direct_out_b37_c1_s16_use_e1_exclude_c1_s16 = ({{1{1'b0}}, direct_out_b37_c1_s5_use_e1_exclude_c1_s5} - {{1{1'b0}}, fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_2_y[7:0]});
wire [8:0] direct_out_b37_c1_s17_use_e1_exclude_c1_s17 = ({{1{1'b0}}, direct_out_b37_c1_s1_use_e1_exclude_c1_s1} - {{1{1'b0}}, fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_3_y[7:0]});
wire direct_out_b37_c2_s0_use_e2_exclude_c2_s0 = ($unsigned({{24{1'b0}}, lreg_b37_c1_s0_0}) < $unsigned({{23{lreg_b37_c1_s14_14[8]}}, lreg_b37_c1_s14_14}));
wire direct_out_b37_c2_s1_use_e2_exclude_c2_s1 = ($unsigned({{24{1'b0}}, lreg_b37_c1_s3_3}) < $unsigned({{23{lreg_b37_c1_s15_15[8]}}, lreg_b37_c1_s15_15}));
wire direct_out_b37_c2_s2_use_e2_exclude_c2_s2 = ($unsigned({{24{1'b0}}, lreg_b37_c1_s5_5}) < $unsigned({{23{lreg_b37_c1_s16_16[8]}}, lreg_b37_c1_s16_16}));
wire direct_out_b37_c2_s3_use_e2_exclude_c2_s3 = ($unsigned({{24{1'b0}}, lreg_b37_c1_s1_1}) < $unsigned({{23{lreg_b37_c1_s17_17[8]}}, lreg_b37_c1_s17_17}));
assign direct_out_b37_c2_s4_use_e2_exclude_c2_s4 = (direct_out_b37_c2_s1_use_e2_exclude_c2_s1 ? 8'd0 : lreg_b37_c1_s15_15[7:0]);
assign direct_out_b37_c2_s6_use_e2_exclude_c2_s6 = (direct_out_b37_c2_s2_use_e2_exclude_c2_s2 ? 8'd0 : lreg_b37_c1_s16_16[7:0]);
assign direct_out_b37_c2_s8_use_e2_exclude_c2_s8 = (direct_out_b37_c2_s3_use_e2_exclude_c2_s3 ? 8'd0 : lreg_b37_c1_s17_17[7:0]);
assign direct_out_b37_c2_s10_use_e2_exclude_c2_s10 = (direct_out_b37_c2_s0_use_e2_exclude_c2_s0 ? 8'd0 : lreg_b37_c1_s14_14[7:0]);
assign initial_r4184_read = (blk38_r0_first ? 10'd0 : arch_r4184);
assign direct_out_b38_c0_s4_use_e0_exclude_c0_s4 = (bank_22_p1_rdata & 16'd65535);
wire direct_out_b38_c0_s5_use_e0_exclude_c0_s5 = (arch_r4177 & direct_out_b38_c0_s1_use_e0_exclude_c0_s1);
assign initial_r4186_read = (blk39_r0_first ? 10'd0 : arch_r4186);
assign direct_out_b39_c0_s4_use_e0_exclude_c0_s4 = (bank_26_p1_rdata & 16'd65535);
assign direct_out_b39_c0_s5_use_e0_exclude_c0_s5 = bank_30_p1_rdata;
assign direct_out_b41_c0_s1_use_e0_exclude_c0_s1 = (!mem_ld_b41_c0_s0_y[0]);
assign initial_r4192_read = (blk41_r0_first ? 9'd0 : arch_r4192[8:0]);
wire [15:0] initial_r4190_read = (blk41_r0_first ? 16'd0 : arch_r4190);
wire [15:0] initial_r4189_read = (blk41_r0_first ? 16'd0 : arch_r4189);
wire [15:0] initial_r4191_read = (blk41_r0_first ? 16'd0 : arch_r4191);
assign initial_r4193_read = (blk41_r0_first ? 10'd0 : arch_r4193[9:0]);
assign initial_r4194_read = (blk41_r0_first ? 10'd0 : arch_r4194[9:0]);
assign initial_r4195_read = (blk41_r0_first ? 10'd0 : arch_r4195[9:0]);
assign direct_out_b43_c0_s0_use_e0_exclude_c0_s0 = ({{16{arch_r4203[15]}}, arch_r4203} << 16);
assign initial_r4188_read = (blk41_r0_first ? 14'd0 : arch_r4188[13:0]);
wire [13:0] direct_out_b43_c0_s4_use_e0_exclude_c0_s4 = $unsigned($signed(fu_c0_int_shift__w23__s23__u3__a5f0p0p1p2__VLUT52_0_y) >>> 9);
assign direct_out_b43_c0_s5_use_e0_exclude_c0_s5 = ({{3{(($signed(direct_out_b43_c0_s4_use_e0_exclude_c0_s4) < 14'sd0) ? 1'b1 : 1'b0)}}, direct_out_b43_c0_s4_use_e0_exclude_c0_s4} + {{1{arch_r4152[15]}}, arch_r4152});
assign direct_out_b43_c0_s14_use_e0_exclude_c0_s14 = ({{16{arch_r4202[15]}}, arch_r4202} << 16);
assign direct_out_b43_c0_s16_use_e0_exclude_c0_s16 = ({{16{arch_r4204[15]}}, arch_r4204} << 16);
assign initial_r4196_read = (blk41_r0_first ? 10'd0 : arch_r4196[9:0]);
assign direct_out_b43_c0_s26_use_e0_exclude_c0_s26 = ({{16{bank_22_p1_rdata[15]}}, bank_22_p1_rdata} << 16);
wire [15:0] direct_out_b43_c0_s29_use_e0_exclude_c0_s29 = (direct_out_b43_c0_s28_use_e0_exclude_c0_s28 ? arch_r4202 : bank_22_p1_rdata);
assign initial_r4197_read = (blk41_r0_first ? 10'd0 : arch_r4197[9:0]);
assign direct_out_b43_c0_s32_use_e0_exclude_c0_s32 = ({{16{bank_30_p1_rdata[15]}}, bank_30_p1_rdata} << 16);
wire [15:0] direct_out_b43_c0_s35_use_e0_exclude_c0_s35 = (direct_out_b43_c0_s34_use_e0_exclude_c0_s34 ? arch_r4204 : bank_30_p1_rdata);
assign initial_r4198_read = (blk41_r0_first ? 10'd0 : arch_r4198[9:0]);
wire [15:0] store_b43_c0_s38_payload_use_e0 = {{{16{1'b0}}, arch_r4203}};
wire [15:0] direct_out_b43_c0_s39_use_e0_exclude_c0_s39 = (arch_r4105 ? direct_out_b43_c0_s29_use_e0_exclude_c0_s29 : arch_r4202);
wire [15:0] direct_out_b43_c0_s41_use_e0_exclude_c0_s41 = (arch_r4105 ? direct_out_b43_c0_s35_use_e0_exclude_c0_s35 : arch_r4204);
wire [15:0] store_b43_c1_s1_payload_use_e1 = {{{16{1'b0}}, lreg_b43_c0_s40_40}};
wire [15:0] store_b43_c1_s2_payload_use_e1 = {{{16{1'b0}}, lreg_b43_c0_s42_42}};
wire [23:0] direct_out_b43_c2_s0_use_e2_exclude_c2_s0 = (mem_ld_b43_c1_s0_y >> 8);
assign direct_out_b43_c2_s1_use_e2_exclude_c2_s1 = (lreg_b43_c0_s11_11 ? {{8{1'b0}}, direct_out_b43_c2_s0_use_e2_exclude_c2_s0} : mem_ld_b43_c1_s0_y);
assign direct_out_b43_c2_s3_use_e2_exclude_c2_s3 = (lreg_b43_c0_s13_13 ? {{16{1'b0}}, direct_out_b43_c2_s2_use_e2_exclude_c2_s2} : direct_out_b43_c2_s1_use_e2_exclude_c2_s1);
assign direct_out_b43_c2_s9_use_e2_exclude_c2_s9 = (lreg_b43_c0_s11_11 ? direct_out_b43_c2_s8_use_e2_exclude_c2_s8 : {{8{1'b0}}, direct_out_b43_c2_s7_use_e2_exclude_c2_s7});
assign direct_out_b43_c2_s11_use_e2_exclude_c2_s11 = (lreg_b43_c0_s13_13 ? direct_out_b43_c2_s10_use_e2_exclude_c2_s10 : {{15{1'b0}}, direct_out_b43_c2_s9_use_e2_exclude_c2_s9});
assign direct_out_b43_c2_s12_use_e2_exclude_c2_s12 = (direct_out_b43_c2_s11_use_e2_exclude_c2_s11 | {{7{lreg_b43_c0_s21_21[24]}}, lreg_b43_c0_s21_21});
wire [31:0] direct_out_b43_c3_s0_use_e3_exclude_c3_s0 = (lreg_b43_c2_s15_15 | lreg_b43_c2_s11_11);
wire [31:0] store_b43_c3_s1_payload_use_e3 = lreg_b43_c2_s11_11;
assign blk43_c4_branch_use_e4 = ($unsigned({{17{1'b0}}, arch_r4205}) == $unsigned(32'd16384));
assign product_word_b44_c0_s1_use_e2_exclude_c0_s1 = (fu_c0_int_mul__w32__o64__s32__s32__VDSP4_0_y >> 32);
assign initial_r4127_read = (blk23_r0_first ? arch_r4116 : arch_r4127);
assign direct_out_b44_c0_s3_use_e0_exclude_c0_s3 = (initial_r4127_read + arch_r4140);
assign direct_out_b44_c0_s4_use_e0_exclude_c0_s4 = $unsigned($signed(arch_r4140) >>> 31);
assign initial_r4128_read = (blk23_r0_first ? {{31{arch_r4120}}, arch_r4120} : arch_r4128);
assign direct_out_b44_c0_s6_use_e0_exclude_c0_s6 = ($signed(arch_r4140) < $signed(32'd0));
assign initial_r4135_read = (blk23_r0_first ? arch_r4116 : arch_r4135);
assign direct_out_b44_c0_s11_use_e0_exclude_c0_s11 = (arch_r4140 ^ 32'd4294967295);
assign initial_r4132_read = (blk23_r0_first ? 32'd4294967295 : arch_r4132);
wire [31:0] initial_r4125_read = (blk23_r0_first ? arch_r4117 : arch_r4125);
wire direct_out_b44_c0_s16_use_e0_exclude_c0_s16 = ($signed(arch_r4140) < $signed(initial_r4125_read));
wire [31:0] initial_r4126_read = (blk23_r0_first ? arch_r4118 : arch_r4126);
wire direct_out_b44_c0_s17_use_e0_exclude_c0_s17 = ($signed(initial_r4126_read) < $signed(arch_r4140));
wire [31:0] direct_out_b44_c0_s18_use_e0_exclude_c0_s18 = (direct_out_b44_c0_s16_use_e0_exclude_c0_s16 ? arch_r4140 : initial_r4125_read);
wire [31:0] direct_out_b44_c0_s19_use_e0_exclude_c0_s19 = (direct_out_b44_c0_s17_use_e0_exclude_c0_s17 ? arch_r4140 : initial_r4126_read);
assign initial_r4134_read = (blk23_r0_first ? {{31{1'b0}}, arch_r4123} : arch_r4134);
assign initial_r4133_read = (blk23_r0_first ? 32'd4294967295 : arch_r4133);
assign initial_r4131_read = (blk23_r0_first ? 32'd0 : arch_r4131);
wire [31:0] initial_r4129_read = (blk23_r0_first ? arch_r4121 : arch_r4129);
wire [31:0] direct_out_b44_c2_s0_use_e2_exclude_c2_s0 = (fu_c0_int_mul__w32__s32__s32__VDSP3_0_y + initial_r4129_read);
assign initial_r4130_read = (blk23_r0_first ? arch_r4122 : arch_r4130);
assign direct_out_b44_c2_s2_use_e2_exclude_c2_s2 = ($unsigned(direct_out_b44_c2_s0_use_e2_exclude_c2_s0) < $unsigned(fu_c0_int_mul__w32__s32__s32__VDSP3_0_y));
assign blk44_c2_branch_use_e2 = ($unsigned({{16{1'b0}}, arch_r4107}) == $unsigned(arch_r4216));
assign initial_r4137_read = (blk23_r0_first ? arch_r4116 : arch_r4137);
wire direct_out_b45_c0_s0_use_e0_exclude_c0_s0 = ($signed(arch_r4140) < $signed(initial_r4137_read));
assign initial_r4138_read = (blk23_r0_first ? arch_r4116 : arch_r4138);
wire direct_out_b45_c0_s1_use_e0_exclude_c0_s1 = ($signed(initial_r4138_read) < $signed(arch_r4140));
wire [31:0] direct_out_b45_c0_s2_use_e0_exclude_c0_s2 = (direct_out_b45_c0_s0_use_e0_exclude_c0_s0 ? arch_r4140 : initial_r4137_read);
wire [31:0] direct_out_b45_c0_s3_use_e0_exclude_c0_s3 = (direct_out_b45_c0_s1_use_e0_exclude_c0_s1 ? arch_r4140 : initial_r4138_read);
wire [1:0] input_home_p0_next = ((input_home_p0_count - {{1{1'b0}}, input_home_p0_pop}) + {{1{1'b0}}, endpoint0_handshake});
wire [31:0] stream_payload_b30_c2_p1_r0_f0 = arch_r4101;
wire [31:0] stream_payload_b30_c4_p1_r0_f0 = arch_r4142;
wire [31:0] stream_payload_b30_c5_p1_r0_f0 = arch_r4144;
wire [31:0] stream_payload_b30_c6_p1_r0_f0 = arch_r4143;
wire [31:0] stream_payload_b30_c7_p1_r0_f0 = arch_r4146;
wire [31:0] stream_payload_b30_c8_p1_r0_f0 = arch_r4145;
wire [31:0] stream_payload_b30_c9_p1_r0_f0 = arch_r4147;
wire [31:0] stream_payload_b30_c10_p1_r0_f0 = lreg_b30_c0_s3_3;
wire [31:0] stream_payload_b30_c11_p1_r0_f0 = arch_r4150;
wire [31:0] stream_payload_b36_c1_p1_r0_f0 = mem_ld_b36_c0_s3_y;
wire stream_payload_b36_c1_p1_r0_f1 = lreg_b36_c0_s2_2;
wire [31:0] stream_payload_b37_c1_p1_r0_f0 = mem_ld_b37_c0_s2_y;
wire stream_payload_b37_c1_p1_r0_f1 = lreg_b37_c0_s3_3;
assign stream_enqueue_p1_field0 = (operator3_endpoint0_enqueue ? operator3_endpoint0_field0 : (((((blk30_r0_c0_commit ? 32'd1396920144 : 32'd0) | (blk30_r0_c2_commit ? stream_payload_b30_c2_p1_r0_f0 : 32'd0)) | ((blk30_r0_c3_commit ? arch_r4175 : 32'd0) | (blk30_r0_c4_commit ? stream_payload_b30_c4_p1_r0_f0 : 32'd0))) | (((blk30_r0_c5_commit ? stream_payload_b30_c5_p1_r0_f0 : 32'd0) | (blk30_r0_c6_commit ? stream_payload_b30_c6_p1_r0_f0 : 32'd0)) | ((blk30_r0_c7_commit ? stream_payload_b30_c7_p1_r0_f0 : 32'd0) | (blk30_r0_c8_commit ? stream_payload_b30_c8_p1_r0_f0 : 32'd0)))) | ((((blk30_r0_c9_commit ? stream_payload_b30_c9_p1_r0_f0 : 32'd0) | (blk30_r0_c10_commit ? stream_payload_b30_c10_p1_r0_f0 : 32'd0)) | ((blk30_r0_c11_commit ? stream_payload_b30_c11_p1_r0_f0 : 32'd0) | (blk36_r0_c1_selected ? stream_payload_b36_c1_p1_r0_f0 : 32'd0))) | (((blk37_r0_c1_selected ? stream_payload_b37_c1_p1_r0_f0 : 32'd0) | (blk38_r0_c0_commit ? direct_out_b38_c0_s6_use_e0_exclude_c0_s6 : 32'd0)) | (blk39_r0_c0_commit ? direct_out_b39_c0_s7_use_e0_exclude_c0_s7 : 32'd0)))));
assign stream_enqueue_p1_field1 = (operator3_endpoint0_enqueue ? operator3_endpoint0_field1 : (((blk36_r0_c1_selected ? stream_payload_b36_c1_p1_r0_f1 : 1'd0) | (blk37_r0_c1_selected ? stream_payload_b37_c1_p1_r0_f1 : 1'd0)) | (blk38_r0_c0_commit ? direct_out_b38_c0_s5_use_e0_exclude_c0_s5 : 1'd0)));
assign endpoint1_reserved = ({{1{1'b0}}, stream_reserved_p1} + {{1{1'b0}}, operator3_endpoint0_reserved});
assign endpoint1_quota = ((((((((((((((((blk36_r0_preparation ? 2'd1 : 2'd0) | (blk37_r0_preparation ? 2'd1 : 2'd0)) | (blk30_r0_c0_active ? 2'd1 : 2'd0)) | (blk30_r0_c2_active ? 2'd1 : 2'd0)) | (blk30_r0_c3_active ? 2'd1 : 2'd0)) | (blk30_r0_c4_active ? 2'd1 : 2'd0)) | (blk30_r0_c5_active ? 2'd1 : 2'd0)) | (blk30_r0_c6_active ? 2'd1 : 2'd0)) | (blk30_r0_c7_active ? 2'd1 : 2'd0)) | (blk30_r0_c8_active ? 2'd1 : 2'd0)) | (blk30_r0_c9_active ? 2'd1 : 2'd0)) | (blk30_r0_c10_active ? 2'd1 : 2'd0)) | (blk30_r0_c11_active ? 2'd1 : 2'd0)) | (blk38_r0_live ? 2'd1 : 2'd0)) | (blk39_r0_live ? 2'd1 : 2'd0)) + {{1{1'b0}}, operator3_endpoint0_quota});
assign endpoint1_enqueue = (((((((((((((((blk30_r0_c0_commit | blk30_r0_c2_commit) | blk30_r0_c3_commit) | blk30_r0_c4_commit) | blk30_r0_c5_commit) | blk30_r0_c6_commit) | blk30_r0_c7_commit) | blk30_r0_c8_commit) | blk30_r0_c9_commit) | blk30_r0_c10_commit) | blk30_r0_c11_commit) | blk36_r0_c1_selected) | blk37_r0_c1_selected) | blk38_r0_c0_commit) | blk39_r0_c0_commit) | operator3_endpoint0_enqueue);
assign endpoint1_release = {{1{1'b0}}, operator3_endpoint0_release};
wire operator1_body_slot0_done = (operator1_body_slot0_live & ($unsigned({{5{1'b0}}, operator1_body_slot0_age}) == $unsigned(6'd32)));
assign operator3_start = (operator3_request & operator3_body_can_start);
assign operator3_body_complete = (rr_f1_i3_done & operator3_body_used_q);
assign operator3_body_can_start = (($unsigned(operator3_body_used_q) < $unsigned(1'd1)) | rr_f1_i3_done);
assign operator3_body_slot0_scalar0_owner0 = arch_r4153;
assign operator3_body_slot1_scalar0_owner0 = arch_r4153;
assign operator3_r0_complete_level = ((rr_f1_i3_done & operator3_body_used_q) | operator3_r0_complete_q);
wire operator2_body_slot0_done = (operator2_body_slot0_live & ($unsigned({{1{1'b0}}, operator2_body_slot0_age}) == $unsigned(2'd1)));
assign operator2_body_slot0_scalar0_owner0 = arch_r4158;
wire operator4_body_slot0_done = (operator4_body_slot0_live & ($unsigned({{1{1'b0}}, operator4_body_slot0_age}) == $unsigned(2'd1)));
assign operator4_body_slot0_scalar0_owner0 = arch_r4116;
wire operator0_body_slot0_done = (operator0_body_slot0_live & ($unsigned({{10{1'b0}}, operator0_body_slot0_age}) == $unsigned(11'd1024)));
assign blk20_write_3_1_4159_data = arch_r4116;
assign fu_c0_int_mul__w32__o64__s32__s32__VDSP4_0_p0_0_value = (fu_c0_int_mul__w32__o64__s32__s32__VDSP4_0_p0_0_select ? blk20_write_1_0_4116_data : arch_r4140);
assign fu_c0_int_mul__w32__o64__s32__s32__VDSP4_0_p1_0_value = (fu_c0_int_mul__w32__o64__s32__s32__VDSP4_0_p0_0_select ? blk20_write_1_0_4116_data : arch_r4140);
assign fu_c0_int_mul__w32__s32__s32__VDSP3_0_p0_0_value = (fu_c0_int_mul__w32__o64__s32__s32__VDSP4_0_p0_0_select ? blk20_write_1_0_4116_data : arch_r4140);
assign fu_c0_int_mul__w32__s32__s32__VDSP3_0_p1_0_value = (fu_c0_int_mul__w32__o64__s32__s32__VDSP4_0_p0_0_select ? blk20_write_1_0_4116_data : arch_r4140);
assign fu_c0_int_shift__w23__s23__u3__a5f0p0p1p2__VLUT52_0_p1_arm0 = {((({{2{1'b0}}, arch_r4151} >> 32'd2) & 1'b1) != 1'b0), ((({{2{1'b0}}, arch_r4151} >> 32'd1) & 1'b1) != 1'b0), ((({{2{1'b0}}, arch_r4151} >> 32'd0) & 1'b1) != 1'b0)};
assign fu_c0_int_shift__w32__s32__u2__a5f0p0p1__VLUT72_0_p1_arm0 = {((({{3{1'b0}}, arch_r4114} >> 32'd1) & 1'b1) != 1'b0), ((({{3{1'b0}}, arch_r4114} >> 32'd0) & 1'b1) != 1'b0)};
assign fu_c0_int_shift__w32__s32__u3__a5f0p0p1p2__VLUT72_0_a_drive = (blk23_r0_live ? fu_c0_int_shift__w32__s32__u2__a5f0p0p1__VLUT72_0_y : 32'd0);
assign fu_c0_int_shift__w32__s32__u3__a5f0p0p1p2__VLUT72_0_p1_arm0 = {((({{2{1'b0}}, arch_r4115} >> 32'd2) & 1'b1) != 1'b0), ((({{2{1'b0}}, arch_r4115} >> 32'd1) & 1'b1) != 1'b0), ((({{2{1'b0}}, arch_r4115} >> 32'd0) & 1'b1) != 1'b0)};
assign fu_c0_int_shift__w8__s8__u3__VLUT11_0_p1_arm0 = arch_r4178;
assign fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_0_p1_arm0 = {((({{1{1'b0}}, arch_r4178} >> 32'd2) & 1'b1) != 1'b0), ((({{1{1'b0}}, arch_r4178} >> 32'd1) & 1'b1) != 1'b0), ((({{1{1'b0}}, arch_r4178} >> 32'd0) & 1'b1) != 1'b0)};
assign fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_1_p1_arm0 = {((({{1{1'b0}}, arch_r4178} >> 32'd2) & 1'b1) != 1'b0), ((({{1{1'b0}}, arch_r4178} >> 32'd1) & 1'b1) != 1'b0), ((({{1{1'b0}}, arch_r4178} >> 32'd0) & 1'b1) != 1'b0)};
assign fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_2_p1_arm0 = {((({{1{1'b0}}, arch_r4178} >> 32'd2) & 1'b1) != 1'b0), ((({{1{1'b0}}, arch_r4178} >> 32'd1) & 1'b1) != 1'b0), ((({{1{1'b0}}, arch_r4178} >> 32'd0) & 1'b1) != 1'b0)};
assign fu_c0_int_shift__w9__s9__u3__a4f0p0p1p2__VLUT17_3_p1_arm0 = {((({{1{1'b0}}, arch_r4178} >> 32'd2) & 1'b1) != 1'b0), ((({{1{1'b0}}, arch_r4178} >> 32'd1) & 1'b1) != 1'b0), ((({{1{1'b0}}, arch_r4178} >> 32'd0) & 1'b1) != 1'b0)};
always @(posedge clk) begin
    if (!rst_n) scope_reset_n_q <= 1'd0;
    else scope_reset_n_q <= rst_n;
    if (!scope_reset_n_q) bank10_reset_ready_q <= 1'd0;
    else bank10_reset_ready_q <= (bank10_reset_ready_q | ($unsigned(bank10_reset_cycle_q) == $unsigned(10'd511)));
    if (!scope_reset_n_q) bank10_reset_cycle_q <= 10'd0;
    else bank10_reset_cycle_q <= (bank10_reset_ready_q ? bank10_reset_cycle_q : (bank10_reset_cycle_q + 10'd1));
    if (!scope_reset_n_q) bank14_reset_ready_q <= 1'd0;
    else bank14_reset_ready_q <= (bank14_reset_ready_q | ($unsigned(bank14_reset_cycle_q) == $unsigned(10'd511)));
    if (!scope_reset_n_q) bank14_reset_cycle_q <= 10'd0;
    else bank14_reset_cycle_q <= (bank14_reset_ready_q ? bank14_reset_cycle_q : (bank14_reset_cycle_q + 10'd1));
    if (!scope_reset_n_q) bank18_reset_ready_q <= 1'd0;
    else bank18_reset_ready_q <= (bank18_reset_ready_q | ($unsigned(bank18_reset_cycle_q) == $unsigned(10'd511)));
    if (!scope_reset_n_q) bank18_reset_cycle_q <= 10'd0;
    else bank18_reset_cycle_q <= (bank18_reset_ready_q ? bank18_reset_cycle_q : (bank18_reset_cycle_q + 10'd1));
    if (!scope_reset_n_q) bank22_reset_ready_q <= 1'd0;
    else bank22_reset_ready_q <= (bank22_reset_ready_q | ($unsigned(bank22_reset_cycle_q) == $unsigned(10'd511)));
    if (!scope_reset_n_q) bank22_reset_cycle_q <= 10'd0;
    else bank22_reset_cycle_q <= (bank22_reset_ready_q ? bank22_reset_cycle_q : (bank22_reset_cycle_q + 10'd1));
    if (!scope_reset_n_q) bank26_reset_ready_q <= 1'd0;
    else bank26_reset_ready_q <= (bank26_reset_ready_q | ($unsigned(bank26_reset_cycle_q) == $unsigned(10'd511)));
    if (!scope_reset_n_q) bank26_reset_cycle_q <= 10'd0;
    else bank26_reset_cycle_q <= (bank26_reset_ready_q ? bank26_reset_cycle_q : (bank26_reset_cycle_q + 10'd1));
    if (!scope_reset_n_q) bank30_reset_ready_q <= 1'd0;
    else bank30_reset_ready_q <= (bank30_reset_ready_q | ($unsigned(bank30_reset_cycle_q) == $unsigned(10'd511)));
    if (!scope_reset_n_q) bank30_reset_cycle_q <= 10'd0;
    else bank30_reset_cycle_q <= (bank30_reset_ready_q ? bank30_reset_cycle_q : (bank30_reset_cycle_q + 10'd1));
    if (!scope_reset_n_q) bank1024_reset_ready_q <= 1'd0;
    else bank1024_reset_ready_q <= (bank1024_reset_ready_q | ($unsigned(bank1024_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank1024_reset_cycle_q <= 11'd0;
    else bank1024_reset_cycle_q <= (bank1024_reset_ready_q ? bank1024_reset_cycle_q : (bank1024_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank1025_reset_ready_q <= 1'd0;
    else bank1025_reset_ready_q <= (bank1025_reset_ready_q | ($unsigned(bank1025_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank1025_reset_cycle_q <= 11'd0;
    else bank1025_reset_cycle_q <= (bank1025_reset_ready_q ? bank1025_reset_cycle_q : (bank1025_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank1026_reset_ready_q <= 1'd0;
    else bank1026_reset_ready_q <= (bank1026_reset_ready_q | ($unsigned(bank1026_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank1026_reset_cycle_q <= 11'd0;
    else bank1026_reset_cycle_q <= (bank1026_reset_ready_q ? bank1026_reset_cycle_q : (bank1026_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank1027_reset_ready_q <= 1'd0;
    else bank1027_reset_ready_q <= (bank1027_reset_ready_q | ($unsigned(bank1027_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank1027_reset_cycle_q <= 11'd0;
    else bank1027_reset_cycle_q <= (bank1027_reset_ready_q ? bank1027_reset_cycle_q : (bank1027_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank1028_reset_ready_q <= 1'd0;
    else bank1028_reset_ready_q <= (bank1028_reset_ready_q | ($unsigned(bank1028_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank1028_reset_cycle_q <= 11'd0;
    else bank1028_reset_cycle_q <= (bank1028_reset_ready_q ? bank1028_reset_cycle_q : (bank1028_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank1029_reset_ready_q <= 1'd0;
    else bank1029_reset_ready_q <= (bank1029_reset_ready_q | ($unsigned(bank1029_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank1029_reset_cycle_q <= 11'd0;
    else bank1029_reset_cycle_q <= (bank1029_reset_ready_q ? bank1029_reset_cycle_q : (bank1029_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank1030_reset_ready_q <= 1'd0;
    else bank1030_reset_ready_q <= (bank1030_reset_ready_q | ($unsigned(bank1030_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank1030_reset_cycle_q <= 11'd0;
    else bank1030_reset_cycle_q <= (bank1030_reset_ready_q ? bank1030_reset_cycle_q : (bank1030_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank1031_reset_ready_q <= 1'd0;
    else bank1031_reset_ready_q <= (bank1031_reset_ready_q | ($unsigned(bank1031_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank1031_reset_cycle_q <= 11'd0;
    else bank1031_reset_cycle_q <= (bank1031_reset_ready_q ? bank1031_reset_cycle_q : (bank1031_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) blk36_admission_first_q <= 1'd1;
    else blk36_admission_first_q <= (blk36_r0_admit ? blk36_admission_last_token : blk36_admission_first_q);
    if (!scope_reset_n_q) blk36_token_first_s0 <= 1'd0;
    else blk36_token_first_s0 <= blk36_admission_first;
    if (!scope_reset_n_q) blk36_token_first_s1 <= 1'd0;
    else blk36_token_first_s1 <= blk36_token_first_s0;
    if (!scope_reset_n_q) blk36_token_last_token_s0 <= 1'd0;
    else blk36_token_last_token_s0 <= blk36_admission_last_token;
    if (!scope_reset_n_q) blk36_token_last_token_s1 <= 1'd0;
    else blk36_token_last_token_s1 <= blk36_token_last_token_s0;
    if (!scope_reset_n_q) blk36_r0_pending_q <= 1'd1;
    else blk36_r0_pending_q <= (blk36_r0_reset ? 1'd1 : (blk36_r0_pending_q & (!(blk36_r0_admit & blk36_admission_last_use_e0))));
    if (!scope_reset_n_q) blk37_admission_first_q <= 1'd1;
    else blk37_admission_first_q <= (blk37_r0_admit ? blk37_admission_last_token : blk37_admission_first_q);
    if (!scope_reset_n_q) blk37_token_first_s0 <= 1'd0;
    else blk37_token_first_s0 <= blk37_admission_first;
    if (!scope_reset_n_q) blk37_token_first_s1 <= 1'd0;
    else blk37_token_first_s1 <= blk37_token_first_s0;
    if (!scope_reset_n_q) blk37_token_first_s2 <= 1'd0;
    else blk37_token_first_s2 <= blk37_token_first_s1;
    if (!scope_reset_n_q) blk37_token_last_token_s0 <= 1'd0;
    else blk37_token_last_token_s0 <= blk37_admission_last_token;
    if (!scope_reset_n_q) blk37_token_last_token_s1 <= 1'd0;
    else blk37_token_last_token_s1 <= blk37_token_last_token_s0;
    if (!scope_reset_n_q) blk37_token_last_token_s2 <= 1'd0;
    else blk37_token_last_token_s2 <= blk37_token_last_token_s1;
    if (!scope_reset_n_q) blk37_r0_pending_q <= 1'd1;
    else blk37_r0_pending_q <= (blk37_r0_reset ? 1'd1 : (blk37_r0_pending_q & (!(blk37_r0_admit & blk37_admission_last_use_e0))));
    if (!scope_reset_n_q) launch_seen_q <= 1'd0;
    else launch_seen_q <= (launch_seen_q | control_pin_launch_level);
    if (!scope_reset_n_q) blk1_r0_token_q <= 1'd0;
    else blk1_r0_token_q <= ((blk1_r0_token_q & (!blk1_r0_live)) | (control_pin_launch_level & (!launch_seen_q)));
    if (!scope_reset_n_q) blk4_r0_token_q <= 1'd0;
    else blk4_r0_token_q <= (blk1_r0_live | (blk4_r0_token_q & (!blk4_r0_live)));
    if (!scope_reset_n_q) blk5_r0_token_q <= 1'd0;
    else blk5_r0_token_q <= (blk36_r0_take_0 | (blk5_r0_token_q & (!blk5_r0_live)));
    if (!scope_reset_n_q) blk6_r0_token_q <= 1'd0;
    else blk6_r0_token_q <= (blk37_r0_take_0 | (blk6_r0_token_q & (!blk6_r0_live)));
    if (!scope_reset_n_q) blk7_r0_token_q <= 1'd0;
    else blk7_r0_token_q <= ((blk4_r0_live | blk32_r0_live) | (blk7_r0_token_q & (!(blk7_r0_take_0 | blk7_r0_take_1))));
    if (!scope_reset_n_q) blk8_r0_token_q <= 1'd0;
    else blk8_r0_token_q <= (blk7_r0_take_1 | (blk8_r0_token_q & (!blk8_r0_live)));
    if (!scope_reset_n_q) blk10_r0_token_q <= 1'd0;
    else blk10_r0_token_q <= (blk8_r0_live | (blk10_r0_token_q & (!blk10_r0_c1023_active)));
    if (!scope_reset_n_q) blk11_r0_token_q <= 1'd0;
    else blk11_r0_token_q <= ((blk7_r0_take_0 | blk10_r0_c1023_active) | (blk11_r0_token_q & (!blk11_r0_c32_active)));
    if (!scope_reset_n_q) blk13_r0_token_q <= 1'd0;
    else blk13_r0_token_q <= (blk11_r0_c32_active | (blk13_r0_token_q & (!(blk13_r0_take_0 | blk13_r0_take_1))));
    if (!scope_reset_n_q) blk14_r0_token_q <= 1'd0;
    else blk14_r0_token_q <= (blk13_r0_take_1 | (blk14_r0_token_q & (!blk14_r0_live)));
    if (!scope_reset_n_q) blk15_r0_token_q <= 1'd0;
    else blk15_r0_token_q <= (blk13_r0_take_0 | (blk15_r0_token_q & (!((blk15_r0_take_0 | blk15_r0_take_1) | blk15_r0_take_2))));
    if (!scope_reset_n_q) blk16_r0_token_q <= 1'd0;
    else blk16_r0_token_q <= ((blk14_r0_live | blk15_r0_take_2) | (blk16_r0_token_q & (!blk16_r0_live)));
    if (!scope_reset_n_q) blk18_r0_token_q <= 1'd0;
    else blk18_r0_token_q <= (blk15_r0_take_1 | (blk18_r0_token_q & (!blk18_r0_live)));
    if (!scope_reset_n_q) blk20_r0_token_q <= 1'd0;
    else blk20_r0_token_q <= ((blk16_r0_live | blk18_r0_live) | (blk20_r0_token_q & (!(blk20_r0_take_0 | blk20_r0_take_1))));
    if (!scope_reset_n_q) blk23_r0_first_q <= 1'd1;
    else blk23_r0_first_q <= ((blk23_r0_first_q | blk20_r0_take_0) & (!blk44_r0_take_1));
    if (!scope_reset_n_q) blk23_r0_token_q <= 1'd0;
    else blk23_r0_token_q <= ((blk20_r0_take_0 | blk44_r0_take_1) | (blk23_r0_token_q & (!(blk23_r0_take_0 | blk23_r0_take_1))));
    if (!scope_reset_n_q) blk24_r0_token_q <= 1'd0;
    else blk24_r0_token_q <= ((blk15_r0_take_0 | blk27_r0_c1_active) | (blk24_r0_token_q & (!(blk24_r0_take_0 | blk24_r0_take_1))));
    if (!scope_reset_n_q) blk26_r0_token_q <= 1'd0;
    else blk26_r0_token_q <= (blk44_r0_take_0 | (blk26_r0_token_q & (!blk26_r0_live)));
    if (!scope_reset_n_q) blk27_r0_token_q <= 1'd0;
    else blk27_r0_token_q <= ((blk20_r0_take_1 | blk26_r0_live) | (blk27_r0_token_q & (!blk27_r0_c1_active)));
    if (!scope_reset_n_q) blk28_r0_token_q <= 1'd0;
    else blk28_r0_token_q <= ((blk24_r0_take_0 | blk29_r0_live) | (blk28_r0_token_q & (!(blk28_r0_take_0 | blk28_r0_take_1))));
    if (!scope_reset_n_q) blk29_r0_token_q <= 1'd0;
    else blk29_r0_token_q <= (blk43_r0_take_0 | (blk29_r0_token_q & (!blk29_r0_live)));
    if (!scope_reset_n_q) blk30_r0_token_q <= 1'd0;
    else blk30_r0_token_q <= (blk28_r0_take_1 | (blk30_r0_token_q & (!blk30_r0_c11_commit)));
    if (!scope_reset_n_q) blk31_r0_token_q <= 1'd0;
    else blk31_r0_token_q <= (blk38_r0_take_0 | (blk31_r0_token_q & (!(blk31_r0_take_0 | blk31_r0_take_1))));
    if (!scope_reset_n_q) blk32_r0_token_q <= 1'd0;
    else blk32_r0_token_q <= ((((blk5_r0_live | blk6_r0_live) | blk28_r0_take_0) | blk31_r0_take_1) | (blk32_r0_token_q & (!blk32_r0_live)));
    if (!scope_reset_n_q) blk33_r0_token_q <= 1'd0;
    else blk33_r0_token_q <= (blk31_r0_take_0 | (blk33_r0_token_q & (!(blk33_r0_take_0 | blk33_r0_take_1))));
    if (!scope_reset_n_q) blk35_r0_token_q <= 1'd0;
    else blk35_r0_token_q <= (blk33_r0_take_0 | (blk35_r0_token_q & (!blk35_r0_live)));
    if (!scope_reset_n_q) blk36_r0_token_q <= 1'd0;
    else blk36_r0_token_q <= (blk33_r0_take_1 | (blk36_r0_token_q & (!blk36_r0_take_0)));
    if (!scope_reset_n_q) blk36_valid_q <= 2'd0;
    else blk36_valid_q <= blk36_valid_next_use_e0;
    if (!scope_reset_n_q) blk36_admission_index_q <= 17'd0;
    else blk36_admission_index_q <= (blk36_r0_admit ? blk36_admission_next_use_e0 : blk36_admission_index_q);
    if (!scope_reset_n_q) blk36_admission_started_q <= 1'd0;
    else blk36_admission_started_q <= (blk36_r0_admit ? (!blk36_admission_last_use_e0) : blk36_admission_started_q);
    if (!scope_reset_n_q) blk37_r0_token_q <= 1'd0;
    else blk37_r0_token_q <= (blk35_r0_live | (blk37_r0_token_q & (!blk37_r0_take_0)));
    if (!scope_reset_n_q) blk37_valid_q <= 3'd0;
    else blk37_valid_q <= blk37_valid_next_use_e0;
    if (!scope_reset_n_q) blk37_admission_index_q <= 17'd0;
    else blk37_admission_index_q <= (blk37_r0_admit ? blk37_admission_next_use_e0 : blk37_admission_index_q);
    if (!scope_reset_n_q) blk37_admission_started_q <= 1'd0;
    else blk37_admission_started_q <= (blk37_r0_admit ? (!blk37_admission_last_use_e0) : blk37_admission_started_q);
    if (!scope_reset_n_q) blk38_r0_first_q <= 1'd1;
    else blk38_r0_first_q <= ((blk38_r0_first_q | blk40_r0_live) & (!blk38_r0_take_1));
    if (!scope_reset_n_q) blk38_r0_token_q <= 1'd0;
    else blk38_r0_token_q <= ((blk38_r0_take_1 | blk40_r0_live) | (blk38_r0_token_q & (!(blk38_r0_take_0 | blk38_r0_take_1))));
    if (!scope_reset_n_q) blk39_r0_first_q <= 1'd1;
    else blk39_r0_first_q <= ((blk39_r0_first_q | blk30_r0_c11_commit) & (!blk39_r0_take_0));
    if (!scope_reset_n_q) blk39_r0_token_q <= 1'd0;
    else blk39_r0_token_q <= ((blk30_r0_c11_commit | blk39_r0_take_0) | (blk39_r0_token_q & (!(blk39_r0_take_0 | blk39_r0_take_1))));
    if (!scope_reset_n_q) blk40_r0_token_q <= 1'd0;
    else blk40_r0_token_q <= (blk39_r0_take_1 | (blk40_r0_token_q & (!blk40_r0_live)));
    if (!scope_reset_n_q) blk41_r0_first_q <= 1'd1;
    else blk41_r0_first_q <= ((blk41_r0_first_q | blk24_r0_take_1) & (!blk43_r0_take_1));
    if (!scope_reset_n_q) blk41_r0_token_q <= 1'd0;
    else blk41_r0_token_q <= ((blk24_r0_take_1 | blk43_r0_take_1) | (blk41_r0_token_q & (!(blk41_r0_take_0 | blk41_r0_take_1))));
    if (!scope_reset_n_q) blk42_r0_token_q <= 1'd0;
    else blk42_r0_token_q <= (blk41_r0_take_1 | (blk42_r0_token_q & (!blk42_r0_live)));
    if (!scope_reset_n_q) blk43_r0_token_q <= 1'd0;
    else blk43_r0_token_q <= ((blk41_r0_take_0 | blk42_r0_live) | (blk43_r0_token_q & (!(blk43_r0_take_0 | blk43_r0_take_1))));
    if (!scope_reset_n_q) blk44_r0_token_q <= 1'd0;
    else blk44_r0_token_q <= ((blk45_r0_live | blk46_r0_live) | (blk44_r0_token_q & (!(blk44_r0_take_0 | blk44_r0_take_1))));
    if (!scope_reset_n_q) blk45_r0_token_q <= 1'd0;
    else blk45_r0_token_q <= (blk23_r0_take_0 | (blk45_r0_token_q & (!blk45_r0_live)));
    if (!scope_reset_n_q) blk46_r0_token_q <= 1'd0;
    else blk46_r0_token_q <= (blk23_r0_take_1 | (blk46_r0_token_q & (!blk46_r0_live)));
    if (!scope_reset_n_q) input_home_p0_count <= 2'd0;
    else input_home_p0_count <= ((input_home_p0_count - {{1{1'b0}}, input_home_p0_pop}) + {{1{1'b0}}, endpoint0_handshake});
    input_home_p0_f0_r0 <= ((endpoint0_handshake & (!(|input_home_p0_remaining))) ? stream_pin_endpoint0_ingress0 : (input_home_p0_pop ? input_home_p0_f0_r1 : input_home_p0_f0_r0));
    input_home_p0_f0_r1 <= ((endpoint0_handshake & ($unsigned(input_home_p0_remaining) == $unsigned(2'd1))) ? stream_pin_endpoint0_ingress0 : input_home_p0_f0_r1);
    if (!scope_reset_n_q) endpoint0_ready_q <= 1'd0;
    else endpoint0_ready_q <= ($unsigned(input_home_p0_next) < $unsigned(2'd2));
    if (!scope_reset_n_q) stream_reserved_p1 <= 1'd0;
    else stream_reserved_p1 <= stream_reserved_p1_next;
    if (!scope_reset_n_q) scalar_stage_r0 <= 10'd0;
    else scalar_stage_r0 <= ((((((((blk7_r0_reset | blk10_r0_reset) | blk11_r0_reset) | blk20_r0_reset) | blk27_r0_reset) | blk30_r0_reset) | blk43_r0_reset) | blk44_r0_reset) ? 10'd0 : (((((((((blk7_r0_live & (blk7_r0_step & (!blk7_r0_c3_active))) | (blk10_r0_live & (blk10_r0_live & (!blk10_r0_c1023_active)))) | (blk11_r0_live & (blk11_r0_live & (!blk11_r0_c32_active)))) | (blk20_r0_live & (blk20_r0_step & (!blk20_r0_c2_active)))) | (blk27_r0_live & (blk27_r0_live & (!blk27_r0_c1_active)))) | (blk30_r0_live & (blk30_r0_step & (!blk30_r0_c11_active)))) | (blk43_r0_live & (blk43_r0_live & (!blk43_r0_c4_active)))) | (blk44_r0_live & (blk44_r0_live & (!blk44_r0_c2_active)))) ? (scalar_stage_r0 + 10'd1) : scalar_stage_r0));
    if (!scope_reset_n_q) capture_b37_c0_s1_enable_source_r0_next_q <= 1'd0;
    else capture_b37_c0_s1_enable_source_r0_next_q <= (capture_b37_c0_s1_enable_source_issue ? (($unsigned(capture_b37_c0_s1_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b37_c0_s1_enable_source_r0_next_q + 1'd1)) : capture_b37_c0_s1_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b37_c0_s1_enable_source_r0_age0_q <= 1'd0;
    else capture_b37_c0_s1_enable_source_r0_age0_q <= capture_b37_c0_s1_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b37_c0_s1_enable_source_r0_age1_q <= 1'd0;
    else capture_b37_c0_s1_enable_source_r0_age1_q <= capture_b37_c0_s1_enable_source_r0_age0_q;
    if (!scope_reset_n_q) operator1_body_slot0_live_q <= 1'd0;
    else operator1_body_slot0_live_q <= ((operator1_request | operator1_body_slot0_live_q) & (!operator1_body_slot0_done));
    if (!scope_reset_n_q) operator1_body_slot0_age_q <= 6'd0;
    else operator1_body_slot0_age_q <= (operator1_request ? 6'd1 : ((operator1_body_slot0_live_q & ($unsigned(operator1_body_slot0_age_q) < $unsigned(6'd33))) ? (operator1_body_slot0_age_q + 6'd1) : operator1_body_slot0_age_q));
    if (!scope_reset_n_q) operator1_r0_complete_q <= 1'd0;
    else operator1_r0_complete_q <= (blk11_r0_arrive ? (operator1_request & rr_f1_i1_done) : (rr_f1_i1_done | (operator1_r0_complete_q & (!operator1_request))));
    if (!scope_reset_n_q) operator1_p2_0_active_response0_active_q <= 1'd0;
    else operator1_p2_0_active_response0_active_q <= (operator1_body_p2_0_active & rr_f1_i1_event_memory_0);
    if (!scope_reset_n_q) operator3_body_used_q <= 1'd0;
    else operator3_body_used_q <= ((operator3_body_used_q + operator3_start) - operator3_body_complete);
    if (!scope_reset_n_q) operator3_body_head_q <= 1'd0;
    else operator3_body_head_q <= (operator3_start ? (($unsigned(operator3_body_head_q) == $unsigned(1'd1)) ? 1'd0 : (operator3_body_head_q + 1'd1)) : operator3_body_head_q);
    if (!scope_reset_n_q) operator3_body_tail_q <= 1'd0;
    else operator3_body_tail_q <= (operator3_body_complete ? (($unsigned(operator3_body_tail_q) == $unsigned(1'd1)) ? 1'd0 : (operator3_body_tail_q + 1'd1)) : operator3_body_tail_q);
    if (!scope_reset_n_q) operator3_body_slot0_live_q <= 1'd0;
    else operator3_body_slot0_live_q <= ((operator3_body_slot0_start | operator3_body_slot0_live_q) & (!operator3_body_slot0_done));
    if (!scope_reset_n_q) operator3_body_slot0_age_q <= 2'd0;
    else operator3_body_slot0_age_q <= (operator3_body_slot0_start ? 2'd1 : ((operator3_body_slot0_live_q & ($unsigned(operator3_body_slot0_age_q) < $unsigned(2'd2))) ? (operator3_body_slot0_age_q + 2'd1) : operator3_body_slot0_age_q));
    if (!scope_reset_n_q) operator3_body_slot1_live_q <= 1'd0;
    else operator3_body_slot1_live_q <= ((operator3_body_slot1_start | operator3_body_slot1_live_q) & (!operator3_body_slot1_done));
    if (!scope_reset_n_q) operator3_body_slot1_age_q <= 2'd0;
    else operator3_body_slot1_age_q <= (operator3_body_slot1_start ? 2'd1 : ((operator3_body_slot1_live_q & ($unsigned(operator3_body_slot1_age_q) < $unsigned(2'd2))) ? (operator3_body_slot1_age_q + 2'd1) : operator3_body_slot1_age_q));
    if (!scope_reset_n_q) operator3_r0_complete_q <= 1'd0;
    else operator3_r0_complete_q <= (blk28_r0_take_1 ? (operator3_start & operator3_body_complete) : (operator3_body_complete | (operator3_r0_complete_q & (!operator3_start))));
    if (!scope_reset_n_q) operator3_body_p0_0_cursor_q <= 1'd0;
    else operator3_body_p0_0_cursor_q <= (operator3_body_complete ? (($unsigned(operator3_body_p0_0_cursor_q) == $unsigned(1'd1)) ? 1'd0 : (operator3_body_p0_0_cursor_q + 1'd1)) : operator3_body_p0_0_cursor_q);
    if (!scope_reset_n_q) operator2_body_slot0_live_q <= 1'd0;
    else operator2_body_slot0_live_q <= ((operator2_request | operator2_body_slot0_live_q) & (!operator2_body_slot0_done));
    if (!scope_reset_n_q) operator2_body_slot0_age_q <= 2'd0;
    else operator2_body_slot0_age_q <= (operator2_request ? 2'd1 : ((operator2_body_slot0_live_q & ($unsigned(operator2_body_slot0_age_q) < $unsigned(2'd2))) ? (operator2_body_slot0_age_q + 2'd1) : operator2_body_slot0_age_q));
    if (!scope_reset_n_q) operator2_r0_complete_q <= 1'd0;
    else operator2_r0_complete_q <= (blk27_r0_arrive ? (operator2_request & rr_f1_i2_done) : (rr_f1_i2_done | (operator2_r0_complete_q & (!operator2_request))));
    if (!scope_reset_n_q) operator2_p2_0_active_response0_active_q <= 1'd0;
    else operator2_p2_0_active_response0_active_q <= (operator2_body_operator2_event0_s0 & rr_f1_i2_event_memory_0);
    if (!scope_reset_n_q) operator4_body_slot0_live_q <= 1'd0;
    else operator4_body_slot0_live_q <= ((operator4_request | operator4_body_slot0_live_q) & (!operator4_body_slot0_done));
    if (!scope_reset_n_q) operator4_body_slot0_age_q <= 2'd0;
    else operator4_body_slot0_age_q <= (operator4_request ? 2'd1 : ((operator4_body_slot0_live_q & ($unsigned(operator4_body_slot0_age_q) < $unsigned(2'd2))) ? (operator4_body_slot0_age_q + 2'd1) : operator4_body_slot0_age_q));
    if (!scope_reset_n_q) operator4_r0_complete_q <= 1'd0;
    else operator4_r0_complete_q <= (blk20_r0_arrive ? (operator4_request & rr_f1_i4_done) : (rr_f1_i4_done | (operator4_r0_complete_q & (!operator4_request))));
    if (!scope_reset_n_q) operator0_body_slot0_live_q <= 1'd0;
    else operator0_body_slot0_live_q <= ((operator0_request | operator0_body_slot0_live_q) & (!operator0_body_slot0_done));
    if (!scope_reset_n_q) operator0_body_slot0_age_q <= 11'd0;
    else operator0_body_slot0_age_q <= (operator0_request ? 11'd1 : ((operator0_body_slot0_live_q & ($unsigned(operator0_body_slot0_age_q) < $unsigned(11'd1025))) ? (operator0_body_slot0_age_q + 11'd1) : operator0_body_slot0_age_q));
    if (!scope_reset_n_q) operator0_r0_complete_q <= 1'd0;
    else operator0_r0_complete_q <= (blk7_r0_take_1 ? (operator0_request & rr_f1_i0_done) : (rr_f1_i0_done | (operator0_r0_complete_q & (!operator0_request))));
    if (!scope_reset_n_q) operator0_p2_0_active_response0_active_q <= 1'd0;
    else operator0_p2_0_active_response0_active_q <= (operator0_body_p2_0_active & rr_f1_i0_event_memory_0);
    pipeline_b36_v4180_g0_q <= (blk36_r0_c0_selected ? pipeline_b36_v4180_g0_data : pipeline_b36_v4180_g0_q);
    pipeline_b37_v4182_g0_q <= (blk37_r0_c0_selected ? pipeline_b37_v4182_g0_data : pipeline_b37_v4182_g0_q);
end
`ifndef SYNTHESIS
`ifndef SIDERIX_DISABLE_SCHEDULE_ASSERTIONS
always @(posedge clk) if (rst_n) begin
    if (!((!($unsigned(4'd1) < $unsigned((((((((((((((({{3{1'b0}}, blk30_r0_c0_commit} + {{3{1'b0}}, blk30_r0_c2_commit}) + {{3{1'b0}}, blk30_r0_c3_commit}) + {{3{1'b0}}, blk30_r0_c4_commit}) + {{3{1'b0}}, blk30_r0_c5_commit}) + {{3{1'b0}}, blk30_r0_c6_commit}) + {{3{1'b0}}, blk30_r0_c7_commit}) + {{3{1'b0}}, blk30_r0_c8_commit}) + {{3{1'b0}}, blk30_r0_c9_commit}) + {{3{1'b0}}, blk30_r0_c10_commit}) + {{3{1'b0}}, blk30_r0_c11_commit}) + {{3{1'b0}}, blk36_r0_c1_selected}) + {{3{1'b0}}, blk37_r0_c1_selected}) + {{3{1'b0}}, blk38_r0_c0_commit}) + {{3{1'b0}}, blk39_r0_c0_commit})))))) $fatal(1, "schedule assertion: stream_enqueue_p1_one_writer");
end
`endif
`endif
wire [2:0] decode_b37_c2_s14_position = (lreg_b37_c0_s1_1[capture_b37_c0_s1_row_read_e2_age2_r0] & 7);
wire [2:0] decode_b43_c1_s0_position = (lreg_b43_c0_s23_23 & 7);
wire [2:0] decode_b43_c3_s1_position = (lreg_b43_c0_s23_23 & 7);
// Asynchronous local-memory load data
wire [0:0] mem_ld_b41_c0_s0_y_value0 = bank_1052_p1_rdata;
wire [0:0] mem_ld_b41_c0_s0_y_value1 = bank_1053_p1_rdata;
wire [0:0] mem_ld_b41_c0_s0_y_value2 = bank_1054_p1_rdata;
wire [0:0] mem_ld_b41_c0_s0_y_value3 = bank_1055_p1_rdata;
wire [0:0] mem_ld_b41_c0_s0_y_value4 = bank_1056_p1_rdata;
wire [0:0] mem_ld_b41_c0_s0_y_value5 = bank_1057_p1_rdata;
wire [0:0] mem_ld_b41_c0_s0_y_value6 = bank_1058_p1_rdata;
wire [0:0] mem_ld_b41_c0_s0_y_value7 = bank_1059_p1_rdata;
wire [0:0] mem_ld_b41_c0_s0_y_value8 = bank_1060_p1_rdata;
wire [0:0] mem_ld_b41_c0_s0_y_value9 = bank_1061_p1_rdata;
wire [0:0] mem_ld_b41_c0_s0_y_value10 = bank_1062_p1_rdata;
wire [0:0] mem_ld_b41_c0_s0_y_value11 = bank_1063_p1_rdata;
wire [0:0] mem_ld_b41_c0_s0_y_value12 = bank_1064_p1_rdata;
wire [0:0] mem_ld_b41_c0_s0_y_value13 = bank_1065_p1_rdata;
wire [0:0] mem_ld_b41_c0_s0_y_value14 = bank_1066_p1_rdata;
wire [0:0] mem_ld_b41_c0_s0_y_value15 = bank_1067_p1_rdata;
wire [0:0] mem_ld_b41_c0_s0_y_response0 = (decode_b41_c0_s0_position[0:0] ? mem_ld_b41_c0_s0_y_value1 : mem_ld_b41_c0_s0_y_value0);
wire [0:0] mem_ld_b41_c0_s0_y_response1 = (decode_b41_c0_s0_position[0:0] ? mem_ld_b41_c0_s0_y_value3 : mem_ld_b41_c0_s0_y_value2);
wire [0:0] mem_ld_b41_c0_s0_y_response2 = (decode_b41_c0_s0_position[1:1] ? mem_ld_b41_c0_s0_y_response1 : mem_ld_b41_c0_s0_y_response0);
wire [0:0] mem_ld_b41_c0_s0_y_response3 = (decode_b41_c0_s0_position[0:0] ? mem_ld_b41_c0_s0_y_value5 : mem_ld_b41_c0_s0_y_value4);
wire [0:0] mem_ld_b41_c0_s0_y_response4 = (decode_b41_c0_s0_position[0:0] ? mem_ld_b41_c0_s0_y_value7 : mem_ld_b41_c0_s0_y_value6);
wire [0:0] mem_ld_b41_c0_s0_y_response5 = (decode_b41_c0_s0_position[1:1] ? mem_ld_b41_c0_s0_y_response4 : mem_ld_b41_c0_s0_y_response3);
wire [0:0] mem_ld_b41_c0_s0_y_response6 = (decode_b41_c0_s0_position[2:2] ? mem_ld_b41_c0_s0_y_response5 : mem_ld_b41_c0_s0_y_response2);
wire [0:0] mem_ld_b41_c0_s0_y_response7 = (decode_b41_c0_s0_position[0:0] ? mem_ld_b41_c0_s0_y_value9 : mem_ld_b41_c0_s0_y_value8);
wire [0:0] mem_ld_b41_c0_s0_y_response8 = (decode_b41_c0_s0_position[0:0] ? mem_ld_b41_c0_s0_y_value11 : mem_ld_b41_c0_s0_y_value10);
wire [0:0] mem_ld_b41_c0_s0_y_response9 = (decode_b41_c0_s0_position[1:1] ? mem_ld_b41_c0_s0_y_response8 : mem_ld_b41_c0_s0_y_response7);
wire [0:0] mem_ld_b41_c0_s0_y_response10 = (decode_b41_c0_s0_position[0:0] ? mem_ld_b41_c0_s0_y_value13 : mem_ld_b41_c0_s0_y_value12);
wire [0:0] mem_ld_b41_c0_s0_y_response11 = (decode_b41_c0_s0_position[0:0] ? mem_ld_b41_c0_s0_y_value15 : mem_ld_b41_c0_s0_y_value14);
wire [0:0] mem_ld_b41_c0_s0_y_response12 = (decode_b41_c0_s0_position[1:1] ? mem_ld_b41_c0_s0_y_response11 : mem_ld_b41_c0_s0_y_response10);
wire [0:0] mem_ld_b41_c0_s0_y_response13 = (decode_b41_c0_s0_position[2:2] ? mem_ld_b41_c0_s0_y_response12 : mem_ld_b41_c0_s0_y_response9);
wire [0:0] mem_ld_b41_c0_s0_y_response14 = (decode_b41_c0_s0_position[3:3] ? mem_ld_b41_c0_s0_y_response13 : mem_ld_b41_c0_s0_y_response6);
assign mem_ld_b41_c0_s0_y = {{7{1'b0}}, mem_ld_b41_c0_s0_y_response14};

wire [7:0] mem_store_b46_c0_s0_source = 8'd1;
wire [0:0] mem_store_b46_c0_s0_wdata = mem_store_b46_c0_s0_source[0 +: 1];

// Local-memory commands (compiler-authored balanced port networks)
wire [0:0] memory_commands_blk27_c0_s1_bank10_en = (blk27_r0_live && blk27_commit[0]);
wire [8:0] memory_commands_blk27_c0_s1_bank10_addr = arch_r4158;
wire [0:0] memory_commands_blk27_c0_s3_bank14_en = (blk27_r0_live && blk27_commit[0]);
wire [8:0] memory_commands_blk27_c0_s3_bank14_addr = arch_r4158;
wire [0:0] memory_commands_blk27_c0_s5_bank18_en = (blk27_r0_live && blk27_commit[0]);
wire [8:0] memory_commands_blk27_c0_s5_bank18_addr = arch_r4158;
wire [0:0] memory_commands_blk36_c0_s3_bank1024_en = ((blk36_r0_live && blk36_commit[0]) && (!(|{decode_b36_c0_s3_position[2:2], decode_b36_c0_s3_position[1:1], decode_b36_c0_s3_position[0:0]})));
wire [10:0] memory_commands_blk36_c0_s3_bank1024_addr = ((direct_out_b36_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk36_c0_s3_bank1025_en = ((blk36_r0_live) && (blk36_commit[0])) && (($unsigned({decode_b36_c0_s3_position[2:2], decode_b36_c0_s3_position[1:1], decode_b36_c0_s3_position[0:0]}) == $unsigned(3'd1)));
wire [10:0] memory_commands_blk36_c0_s3_bank1025_addr = ((direct_out_b36_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk36_c0_s3_bank1026_en = ((blk36_r0_live) && (blk36_commit[0])) && (($unsigned({decode_b36_c0_s3_position[2:2], decode_b36_c0_s3_position[1:1], decode_b36_c0_s3_position[0:0]}) == $unsigned(3'd2)));
wire [10:0] memory_commands_blk36_c0_s3_bank1026_addr = ((direct_out_b36_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk36_c0_s3_bank1027_en = ((blk36_r0_live) && (blk36_commit[0])) && (($unsigned({decode_b36_c0_s3_position[2:2], decode_b36_c0_s3_position[1:1], decode_b36_c0_s3_position[0:0]}) == $unsigned(3'd3)));
wire [10:0] memory_commands_blk36_c0_s3_bank1027_addr = ((direct_out_b36_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk36_c0_s3_bank1028_en = ((blk36_r0_live) && (blk36_commit[0])) && (($unsigned({decode_b36_c0_s3_position[2:2], decode_b36_c0_s3_position[1:1], decode_b36_c0_s3_position[0:0]}) == $unsigned(3'd4)));
wire [10:0] memory_commands_blk36_c0_s3_bank1028_addr = ((direct_out_b36_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk36_c0_s3_bank1029_en = ((blk36_r0_live) && (blk36_commit[0])) && (($unsigned({decode_b36_c0_s3_position[2:2], decode_b36_c0_s3_position[1:1], decode_b36_c0_s3_position[0:0]}) == $unsigned(3'd5)));
wire [10:0] memory_commands_blk36_c0_s3_bank1029_addr = ((direct_out_b36_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk36_c0_s3_bank1030_en = ((blk36_r0_live) && (blk36_commit[0])) && (($unsigned({decode_b36_c0_s3_position[2:2], decode_b36_c0_s3_position[1:1], decode_b36_c0_s3_position[0:0]}) == $unsigned(3'd6)));
wire [10:0] memory_commands_blk36_c0_s3_bank1030_addr = ((direct_out_b36_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk36_c0_s3_bank1031_en = ((blk36_r0_live) && (blk36_commit[0])) && (($unsigned({decode_b36_c0_s3_position[2:2], decode_b36_c0_s3_position[1:1], decode_b36_c0_s3_position[0:0]}) == $unsigned(3'd7)));
wire [10:0] memory_commands_blk36_c0_s3_bank1031_addr = ((direct_out_b36_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk37_c0_s2_bank1024_en = ((blk37_r0_live && blk37_commit[0]) && (!(|{decode_b37_c0_s2_position[2:2], decode_b37_c0_s2_position[1:1], decode_b37_c0_s2_position[0:0]})));
wire [10:0] memory_commands_blk37_c0_s2_bank1024_addr = ((direct_out_b37_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk37_c0_s2_bank1025_en = ((blk37_r0_live) && (blk37_commit[0])) && (($unsigned({decode_b37_c0_s2_position[2:2], decode_b37_c0_s2_position[1:1], decode_b37_c0_s2_position[0:0]}) == $unsigned(3'd1)));
wire [10:0] memory_commands_blk37_c0_s2_bank1025_addr = ((direct_out_b37_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk37_c0_s2_bank1026_en = ((blk37_r0_live) && (blk37_commit[0])) && (($unsigned({decode_b37_c0_s2_position[2:2], decode_b37_c0_s2_position[1:1], decode_b37_c0_s2_position[0:0]}) == $unsigned(3'd2)));
wire [10:0] memory_commands_blk37_c0_s2_bank1026_addr = ((direct_out_b37_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk37_c0_s2_bank1027_en = ((blk37_r0_live) && (blk37_commit[0])) && (($unsigned({decode_b37_c0_s2_position[2:2], decode_b37_c0_s2_position[1:1], decode_b37_c0_s2_position[0:0]}) == $unsigned(3'd3)));
wire [10:0] memory_commands_blk37_c0_s2_bank1027_addr = ((direct_out_b37_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk37_c0_s2_bank1028_en = ((blk37_r0_live) && (blk37_commit[0])) && (($unsigned({decode_b37_c0_s2_position[2:2], decode_b37_c0_s2_position[1:1], decode_b37_c0_s2_position[0:0]}) == $unsigned(3'd4)));
wire [10:0] memory_commands_blk37_c0_s2_bank1028_addr = ((direct_out_b37_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk37_c0_s2_bank1029_en = ((blk37_r0_live) && (blk37_commit[0])) && (($unsigned({decode_b37_c0_s2_position[2:2], decode_b37_c0_s2_position[1:1], decode_b37_c0_s2_position[0:0]}) == $unsigned(3'd5)));
wire [10:0] memory_commands_blk37_c0_s2_bank1029_addr = ((direct_out_b37_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk37_c0_s2_bank1030_en = ((blk37_r0_live) && (blk37_commit[0])) && (($unsigned({decode_b37_c0_s2_position[2:2], decode_b37_c0_s2_position[1:1], decode_b37_c0_s2_position[0:0]}) == $unsigned(3'd6)));
wire [10:0] memory_commands_blk37_c0_s2_bank1030_addr = ((direct_out_b37_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk37_c0_s2_bank1031_en = ((blk37_r0_live) && (blk37_commit[0])) && (($unsigned({decode_b37_c0_s2_position[2:2], decode_b37_c0_s2_position[1:1], decode_b37_c0_s2_position[0:0]}) == $unsigned(3'd7)));
wire [10:0] memory_commands_blk37_c0_s2_bank1031_addr = ((direct_out_b37_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk37_c2_s14_bank1024_en = ((blk37_r0_live && blk37_commit[2]) && (!(|{decode_b37_c2_s14_position[2:2], decode_b37_c2_s14_position[1:1], decode_b37_c2_s14_position[0:0]})));
wire [10:0] memory_commands_blk37_c2_s14_bank1024_addr = ((lreg_b37_c0_s1_1[capture_b37_c0_s1_row_read_e2_age2_r0] >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk37_c2_s14_bank1025_en = ((blk37_r0_live) && (blk37_commit[2])) && (($unsigned({decode_b37_c2_s14_position[2:2], decode_b37_c2_s14_position[1:1], decode_b37_c2_s14_position[0:0]}) == $unsigned(3'd1)));
wire [10:0] memory_commands_blk37_c2_s14_bank1025_addr = ((lreg_b37_c0_s1_1[capture_b37_c0_s1_row_read_e2_age2_r0] >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk37_c2_s14_bank1026_en = ((blk37_r0_live) && (blk37_commit[2])) && (($unsigned({decode_b37_c2_s14_position[2:2], decode_b37_c2_s14_position[1:1], decode_b37_c2_s14_position[0:0]}) == $unsigned(3'd2)));
wire [10:0] memory_commands_blk37_c2_s14_bank1026_addr = ((lreg_b37_c0_s1_1[capture_b37_c0_s1_row_read_e2_age2_r0] >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk37_c2_s14_bank1027_en = ((blk37_r0_live) && (blk37_commit[2])) && (($unsigned({decode_b37_c2_s14_position[2:2], decode_b37_c2_s14_position[1:1], decode_b37_c2_s14_position[0:0]}) == $unsigned(3'd3)));
wire [10:0] memory_commands_blk37_c2_s14_bank1027_addr = ((lreg_b37_c0_s1_1[capture_b37_c0_s1_row_read_e2_age2_r0] >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk37_c2_s14_bank1028_en = ((blk37_r0_live) && (blk37_commit[2])) && (($unsigned({decode_b37_c2_s14_position[2:2], decode_b37_c2_s14_position[1:1], decode_b37_c2_s14_position[0:0]}) == $unsigned(3'd4)));
wire [10:0] memory_commands_blk37_c2_s14_bank1028_addr = ((lreg_b37_c0_s1_1[capture_b37_c0_s1_row_read_e2_age2_r0] >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk37_c2_s14_bank1029_en = ((blk37_r0_live) && (blk37_commit[2])) && (($unsigned({decode_b37_c2_s14_position[2:2], decode_b37_c2_s14_position[1:1], decode_b37_c2_s14_position[0:0]}) == $unsigned(3'd5)));
wire [10:0] memory_commands_blk37_c2_s14_bank1029_addr = ((lreg_b37_c0_s1_1[capture_b37_c0_s1_row_read_e2_age2_r0] >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk37_c2_s14_bank1030_en = ((blk37_r0_live) && (blk37_commit[2])) && (($unsigned({decode_b37_c2_s14_position[2:2], decode_b37_c2_s14_position[1:1], decode_b37_c2_s14_position[0:0]}) == $unsigned(3'd6)));
wire [10:0] memory_commands_blk37_c2_s14_bank1030_addr = ((lreg_b37_c0_s1_1[capture_b37_c0_s1_row_read_e2_age2_r0] >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk37_c2_s14_bank1031_en = ((blk37_r0_live) && (blk37_commit[2])) && (($unsigned({decode_b37_c2_s14_position[2:2], decode_b37_c2_s14_position[1:1], decode_b37_c2_s14_position[0:0]}) == $unsigned(3'd7)));
wire [10:0] memory_commands_blk37_c2_s14_bank1031_addr = ((lreg_b37_c0_s1_1[capture_b37_c0_s1_row_read_e2_age2_r0] >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk38_c0_s3_bank22_en = (blk38_r0_live && blk38_commit[0]);
wire [0:0] memory_commands_blk39_c0_s2_bank26_en = (blk39_r0_live && blk39_commit[0]);
wire [0:0] memory_commands_blk39_c0_s3_bank30_en = (blk39_r0_live && blk39_commit[0]);
wire [0:0] memory_commands_blk41_c0_s0_bank1052_en = ((blk41_r0_live && blk41_commit[0]) && (!(|{decode_b41_c0_s0_position[3:3], decode_b41_c0_s0_position[2:2], decode_b41_c0_s0_position[1:1], decode_b41_c0_s0_position[0:0]})));
wire [4:0] memory_commands_blk41_c0_s0_bank1052_addr = ((initial_r4192_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk41_c0_s0_bank1053_en = ((blk41_r0_live) && (blk41_commit[0])) && (($unsigned({decode_b41_c0_s0_position[3:3], decode_b41_c0_s0_position[2:2], decode_b41_c0_s0_position[1:1], decode_b41_c0_s0_position[0:0]}) == $unsigned(4'd1)));
wire [4:0] memory_commands_blk41_c0_s0_bank1053_addr = ((initial_r4192_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk41_c0_s0_bank1054_en = ((blk41_r0_live) && (blk41_commit[0])) && (($unsigned({decode_b41_c0_s0_position[3:3], decode_b41_c0_s0_position[2:2], decode_b41_c0_s0_position[1:1], decode_b41_c0_s0_position[0:0]}) == $unsigned(4'd2)));
wire [4:0] memory_commands_blk41_c0_s0_bank1054_addr = ((initial_r4192_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk41_c0_s0_bank1055_en = ((blk41_r0_live) && (blk41_commit[0])) && (($unsigned({decode_b41_c0_s0_position[3:3], decode_b41_c0_s0_position[2:2], decode_b41_c0_s0_position[1:1], decode_b41_c0_s0_position[0:0]}) == $unsigned(4'd3)));
wire [4:0] memory_commands_blk41_c0_s0_bank1055_addr = ((initial_r4192_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk41_c0_s0_bank1056_en = ((blk41_r0_live) && (blk41_commit[0])) && (($unsigned({decode_b41_c0_s0_position[3:3], decode_b41_c0_s0_position[2:2], decode_b41_c0_s0_position[1:1], decode_b41_c0_s0_position[0:0]}) == $unsigned(4'd4)));
wire [4:0] memory_commands_blk41_c0_s0_bank1056_addr = ((initial_r4192_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk41_c0_s0_bank1057_en = ((blk41_r0_live) && (blk41_commit[0])) && (($unsigned({decode_b41_c0_s0_position[3:3], decode_b41_c0_s0_position[2:2], decode_b41_c0_s0_position[1:1], decode_b41_c0_s0_position[0:0]}) == $unsigned(4'd5)));
wire [4:0] memory_commands_blk41_c0_s0_bank1057_addr = ((initial_r4192_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk41_c0_s0_bank1058_en = ((blk41_r0_live) && (blk41_commit[0])) && (($unsigned({decode_b41_c0_s0_position[3:3], decode_b41_c0_s0_position[2:2], decode_b41_c0_s0_position[1:1], decode_b41_c0_s0_position[0:0]}) == $unsigned(4'd6)));
wire [4:0] memory_commands_blk41_c0_s0_bank1058_addr = ((initial_r4192_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk41_c0_s0_bank1059_en = ((blk41_r0_live) && (blk41_commit[0])) && (($unsigned({decode_b41_c0_s0_position[3:3], decode_b41_c0_s0_position[2:2], decode_b41_c0_s0_position[1:1], decode_b41_c0_s0_position[0:0]}) == $unsigned(4'd7)));
wire [4:0] memory_commands_blk41_c0_s0_bank1059_addr = ((initial_r4192_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk41_c0_s0_bank1060_en = ((blk41_r0_live) && (blk41_commit[0])) && (($unsigned({decode_b41_c0_s0_position[3:3], decode_b41_c0_s0_position[2:2], decode_b41_c0_s0_position[1:1], decode_b41_c0_s0_position[0:0]}) == $unsigned(4'd8)));
wire [4:0] memory_commands_blk41_c0_s0_bank1060_addr = ((initial_r4192_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk41_c0_s0_bank1061_en = ((blk41_r0_live) && (blk41_commit[0])) && (($unsigned({decode_b41_c0_s0_position[3:3], decode_b41_c0_s0_position[2:2], decode_b41_c0_s0_position[1:1], decode_b41_c0_s0_position[0:0]}) == $unsigned(4'd9)));
wire [4:0] memory_commands_blk41_c0_s0_bank1061_addr = ((initial_r4192_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk41_c0_s0_bank1062_en = ((blk41_r0_live) && (blk41_commit[0])) && (($unsigned({decode_b41_c0_s0_position[3:3], decode_b41_c0_s0_position[2:2], decode_b41_c0_s0_position[1:1], decode_b41_c0_s0_position[0:0]}) == $unsigned(4'd10)));
wire [4:0] memory_commands_blk41_c0_s0_bank1062_addr = ((initial_r4192_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk41_c0_s0_bank1063_en = ((blk41_r0_live) && (blk41_commit[0])) && (($unsigned({decode_b41_c0_s0_position[3:3], decode_b41_c0_s0_position[2:2], decode_b41_c0_s0_position[1:1], decode_b41_c0_s0_position[0:0]}) == $unsigned(4'd11)));
wire [4:0] memory_commands_blk41_c0_s0_bank1063_addr = ((initial_r4192_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk41_c0_s0_bank1064_en = ((blk41_r0_live) && (blk41_commit[0])) && (($unsigned({decode_b41_c0_s0_position[3:3], decode_b41_c0_s0_position[2:2], decode_b41_c0_s0_position[1:1], decode_b41_c0_s0_position[0:0]}) == $unsigned(4'd12)));
wire [4:0] memory_commands_blk41_c0_s0_bank1064_addr = ((initial_r4192_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk41_c0_s0_bank1065_en = ((blk41_r0_live) && (blk41_commit[0])) && (($unsigned({decode_b41_c0_s0_position[3:3], decode_b41_c0_s0_position[2:2], decode_b41_c0_s0_position[1:1], decode_b41_c0_s0_position[0:0]}) == $unsigned(4'd13)));
wire [4:0] memory_commands_blk41_c0_s0_bank1065_addr = ((initial_r4192_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk41_c0_s0_bank1066_en = ((blk41_r0_live) && (blk41_commit[0])) && (($unsigned({decode_b41_c0_s0_position[3:3], decode_b41_c0_s0_position[2:2], decode_b41_c0_s0_position[1:1], decode_b41_c0_s0_position[0:0]}) == $unsigned(4'd14)));
wire [4:0] memory_commands_blk41_c0_s0_bank1066_addr = ((initial_r4192_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk41_c0_s0_bank1067_en = ((blk41_r0_live) && (blk41_commit[0])) && (($unsigned({decode_b41_c0_s0_position[3:3], decode_b41_c0_s0_position[2:2], decode_b41_c0_s0_position[1:1], decode_b41_c0_s0_position[0:0]}) == $unsigned(4'd15)));
wire [4:0] memory_commands_blk41_c0_s0_bank1067_addr = ((initial_r4192_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk42_c0_s1_bank10_en = (blk42_r0_live && blk42_commit[0]);
wire [0:0] memory_commands_blk42_c0_s3_bank14_en = (blk42_r0_live && blk42_commit[0]);
wire [0:0] memory_commands_blk42_c0_s5_bank18_en = (blk42_r0_live && blk42_commit[0]);
wire [0:0] memory_commands_blk43_c0_s25_bank22_en = (blk43_r0_live && blk43_commit[0]);
wire [0:0] memory_commands_blk43_c0_s31_bank30_en = (blk43_r0_live && blk43_commit[0]);
wire [0:0] memory_commands_blk43_c0_s38_bank26_en = (blk43_r0_live && blk43_commit[0]);
wire [0:0] memory_commands_blk43_c1_s0_bank1024_en = ((blk43_r0_live && blk43_commit[1]) && (!(|{decode_b43_c1_s0_position[2:2], decode_b43_c1_s0_position[1:1], decode_b43_c1_s0_position[0:0]})));
wire [10:0] memory_commands_blk43_c1_s0_bank1024_addr = ((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk43_c1_s0_bank1025_en = ((blk43_r0_live) && (blk43_commit[1])) && (($unsigned({decode_b43_c1_s0_position[2:2], decode_b43_c1_s0_position[1:1], decode_b43_c1_s0_position[0:0]}) == $unsigned(3'd1)));
wire [10:0] memory_commands_blk43_c1_s0_bank1025_addr = ((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk43_c1_s0_bank1026_en = ((blk43_r0_live) && (blk43_commit[1])) && (($unsigned({decode_b43_c1_s0_position[2:2], decode_b43_c1_s0_position[1:1], decode_b43_c1_s0_position[0:0]}) == $unsigned(3'd2)));
wire [10:0] memory_commands_blk43_c1_s0_bank1026_addr = ((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk43_c1_s0_bank1027_en = ((blk43_r0_live) && (blk43_commit[1])) && (($unsigned({decode_b43_c1_s0_position[2:2], decode_b43_c1_s0_position[1:1], decode_b43_c1_s0_position[0:0]}) == $unsigned(3'd3)));
wire [10:0] memory_commands_blk43_c1_s0_bank1027_addr = ((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk43_c1_s0_bank1028_en = ((blk43_r0_live) && (blk43_commit[1])) && (($unsigned({decode_b43_c1_s0_position[2:2], decode_b43_c1_s0_position[1:1], decode_b43_c1_s0_position[0:0]}) == $unsigned(3'd4)));
wire [10:0] memory_commands_blk43_c1_s0_bank1028_addr = ((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk43_c1_s0_bank1029_en = ((blk43_r0_live) && (blk43_commit[1])) && (($unsigned({decode_b43_c1_s0_position[2:2], decode_b43_c1_s0_position[1:1], decode_b43_c1_s0_position[0:0]}) == $unsigned(3'd5)));
wire [10:0] memory_commands_blk43_c1_s0_bank1029_addr = ((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk43_c1_s0_bank1030_en = ((blk43_r0_live) && (blk43_commit[1])) && (($unsigned({decode_b43_c1_s0_position[2:2], decode_b43_c1_s0_position[1:1], decode_b43_c1_s0_position[0:0]}) == $unsigned(3'd6)));
wire [10:0] memory_commands_blk43_c1_s0_bank1030_addr = ((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk43_c1_s0_bank1031_en = ((blk43_r0_live) && (blk43_commit[1])) && (($unsigned({decode_b43_c1_s0_position[2:2], decode_b43_c1_s0_position[1:1], decode_b43_c1_s0_position[0:0]}) == $unsigned(3'd7)));
wire [10:0] memory_commands_blk43_c1_s0_bank1031_addr = ((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk43_c1_s1_bank22_en = (blk43_r0_live && blk43_commit[1]);
wire [8:0] memory_commands_blk43_c1_s1_bank22_addr = lreg_b43_c0_s24_24;
wire [0:0] memory_commands_blk43_c1_s2_bank30_en = (blk43_r0_live && blk43_commit[1]);
wire [8:0] memory_commands_blk43_c1_s2_bank30_addr = lreg_b43_c0_s30_30;
wire [0:0] memory_commands_blk43_c3_s1_bank1024_en = ((blk43_r0_live && blk43_commit[3]) && (!(|{decode_b43_c3_s1_position[2:2], decode_b43_c3_s1_position[1:1], decode_b43_c3_s1_position[0:0]})));
wire [10:0] memory_commands_blk43_c3_s1_bank1024_addr = ((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk43_c3_s1_bank1025_en = ((blk43_r0_live) && (blk43_commit[3])) && (($unsigned({decode_b43_c3_s1_position[2:2], decode_b43_c3_s1_position[1:1], decode_b43_c3_s1_position[0:0]}) == $unsigned(3'd1)));
wire [10:0] memory_commands_blk43_c3_s1_bank1025_addr = ((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk43_c3_s1_bank1026_en = ((blk43_r0_live) && (blk43_commit[3])) && (($unsigned({decode_b43_c3_s1_position[2:2], decode_b43_c3_s1_position[1:1], decode_b43_c3_s1_position[0:0]}) == $unsigned(3'd2)));
wire [10:0] memory_commands_blk43_c3_s1_bank1026_addr = ((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk43_c3_s1_bank1027_en = ((blk43_r0_live) && (blk43_commit[3])) && (($unsigned({decode_b43_c3_s1_position[2:2], decode_b43_c3_s1_position[1:1], decode_b43_c3_s1_position[0:0]}) == $unsigned(3'd3)));
wire [10:0] memory_commands_blk43_c3_s1_bank1027_addr = ((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk43_c3_s1_bank1028_en = ((blk43_r0_live) && (blk43_commit[3])) && (($unsigned({decode_b43_c3_s1_position[2:2], decode_b43_c3_s1_position[1:1], decode_b43_c3_s1_position[0:0]}) == $unsigned(3'd4)));
wire [10:0] memory_commands_blk43_c3_s1_bank1028_addr = ((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk43_c3_s1_bank1029_en = ((blk43_r0_live) && (blk43_commit[3])) && (($unsigned({decode_b43_c3_s1_position[2:2], decode_b43_c3_s1_position[1:1], decode_b43_c3_s1_position[0:0]}) == $unsigned(3'd5)));
wire [10:0] memory_commands_blk43_c3_s1_bank1029_addr = ((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk43_c3_s1_bank1030_en = ((blk43_r0_live) && (blk43_commit[3])) && (($unsigned({decode_b43_c3_s1_position[2:2], decode_b43_c3_s1_position[1:1], decode_b43_c3_s1_position[0:0]}) == $unsigned(3'd6)));
wire [10:0] memory_commands_blk43_c3_s1_bank1030_addr = ((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk43_c3_s1_bank1031_en = ((blk43_r0_live) && (blk43_commit[3])) && (($unsigned({decode_b43_c3_s1_position[2:2], decode_b43_c3_s1_position[1:1], decode_b43_c3_s1_position[0:0]}) == $unsigned(3'd7)));
wire [10:0] memory_commands_blk43_c3_s1_bank1031_addr = ((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff;
wire [0:0] memory_commands_blk46_c0_s0_bank1052_en = ((blk46_r0_live && blk46_commit[0]) && (!(|{decode_b46_c0_s0_position[3:3], decode_b46_c0_s0_position[2:2], decode_b46_c0_s0_position[1:1], decode_b46_c0_s0_position[0:0]})));
wire [4:0] memory_commands_blk46_c0_s0_bank1052_addr = ((initial_r4136_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk46_c0_s0_bank1053_en = ((blk46_r0_live) && (blk46_commit[0])) && (($unsigned({decode_b46_c0_s0_position[3:3], decode_b46_c0_s0_position[2:2], decode_b46_c0_s0_position[1:1], decode_b46_c0_s0_position[0:0]}) == $unsigned(4'd1)));
wire [4:0] memory_commands_blk46_c0_s0_bank1053_addr = ((initial_r4136_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk46_c0_s0_bank1054_en = ((blk46_r0_live) && (blk46_commit[0])) && (($unsigned({decode_b46_c0_s0_position[3:3], decode_b46_c0_s0_position[2:2], decode_b46_c0_s0_position[1:1], decode_b46_c0_s0_position[0:0]}) == $unsigned(4'd2)));
wire [4:0] memory_commands_blk46_c0_s0_bank1054_addr = ((initial_r4136_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk46_c0_s0_bank1055_en = ((blk46_r0_live) && (blk46_commit[0])) && (($unsigned({decode_b46_c0_s0_position[3:3], decode_b46_c0_s0_position[2:2], decode_b46_c0_s0_position[1:1], decode_b46_c0_s0_position[0:0]}) == $unsigned(4'd3)));
wire [4:0] memory_commands_blk46_c0_s0_bank1055_addr = ((initial_r4136_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk46_c0_s0_bank1056_en = ((blk46_r0_live) && (blk46_commit[0])) && (($unsigned({decode_b46_c0_s0_position[3:3], decode_b46_c0_s0_position[2:2], decode_b46_c0_s0_position[1:1], decode_b46_c0_s0_position[0:0]}) == $unsigned(4'd4)));
wire [4:0] memory_commands_blk46_c0_s0_bank1056_addr = ((initial_r4136_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk46_c0_s0_bank1057_en = ((blk46_r0_live) && (blk46_commit[0])) && (($unsigned({decode_b46_c0_s0_position[3:3], decode_b46_c0_s0_position[2:2], decode_b46_c0_s0_position[1:1], decode_b46_c0_s0_position[0:0]}) == $unsigned(4'd5)));
wire [4:0] memory_commands_blk46_c0_s0_bank1057_addr = ((initial_r4136_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk46_c0_s0_bank1058_en = ((blk46_r0_live) && (blk46_commit[0])) && (($unsigned({decode_b46_c0_s0_position[3:3], decode_b46_c0_s0_position[2:2], decode_b46_c0_s0_position[1:1], decode_b46_c0_s0_position[0:0]}) == $unsigned(4'd6)));
wire [4:0] memory_commands_blk46_c0_s0_bank1058_addr = ((initial_r4136_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk46_c0_s0_bank1059_en = ((blk46_r0_live) && (blk46_commit[0])) && (($unsigned({decode_b46_c0_s0_position[3:3], decode_b46_c0_s0_position[2:2], decode_b46_c0_s0_position[1:1], decode_b46_c0_s0_position[0:0]}) == $unsigned(4'd7)));
wire [4:0] memory_commands_blk46_c0_s0_bank1059_addr = ((initial_r4136_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk46_c0_s0_bank1060_en = ((blk46_r0_live) && (blk46_commit[0])) && (($unsigned({decode_b46_c0_s0_position[3:3], decode_b46_c0_s0_position[2:2], decode_b46_c0_s0_position[1:1], decode_b46_c0_s0_position[0:0]}) == $unsigned(4'd8)));
wire [4:0] memory_commands_blk46_c0_s0_bank1060_addr = ((initial_r4136_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk46_c0_s0_bank1061_en = ((blk46_r0_live) && (blk46_commit[0])) && (($unsigned({decode_b46_c0_s0_position[3:3], decode_b46_c0_s0_position[2:2], decode_b46_c0_s0_position[1:1], decode_b46_c0_s0_position[0:0]}) == $unsigned(4'd9)));
wire [4:0] memory_commands_blk46_c0_s0_bank1061_addr = ((initial_r4136_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk46_c0_s0_bank1062_en = ((blk46_r0_live) && (blk46_commit[0])) && (($unsigned({decode_b46_c0_s0_position[3:3], decode_b46_c0_s0_position[2:2], decode_b46_c0_s0_position[1:1], decode_b46_c0_s0_position[0:0]}) == $unsigned(4'd10)));
wire [4:0] memory_commands_blk46_c0_s0_bank1062_addr = ((initial_r4136_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk46_c0_s0_bank1063_en = ((blk46_r0_live) && (blk46_commit[0])) && (($unsigned({decode_b46_c0_s0_position[3:3], decode_b46_c0_s0_position[2:2], decode_b46_c0_s0_position[1:1], decode_b46_c0_s0_position[0:0]}) == $unsigned(4'd11)));
wire [4:0] memory_commands_blk46_c0_s0_bank1063_addr = ((initial_r4136_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk46_c0_s0_bank1064_en = ((blk46_r0_live) && (blk46_commit[0])) && (($unsigned({decode_b46_c0_s0_position[3:3], decode_b46_c0_s0_position[2:2], decode_b46_c0_s0_position[1:1], decode_b46_c0_s0_position[0:0]}) == $unsigned(4'd12)));
wire [4:0] memory_commands_blk46_c0_s0_bank1064_addr = ((initial_r4136_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk46_c0_s0_bank1065_en = ((blk46_r0_live) && (blk46_commit[0])) && (($unsigned({decode_b46_c0_s0_position[3:3], decode_b46_c0_s0_position[2:2], decode_b46_c0_s0_position[1:1], decode_b46_c0_s0_position[0:0]}) == $unsigned(4'd13)));
wire [4:0] memory_commands_blk46_c0_s0_bank1065_addr = ((initial_r4136_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk46_c0_s0_bank1066_en = ((blk46_r0_live) && (blk46_commit[0])) && (($unsigned({decode_b46_c0_s0_position[3:3], decode_b46_c0_s0_position[2:2], decode_b46_c0_s0_position[1:1], decode_b46_c0_s0_position[0:0]}) == $unsigned(4'd14)));
wire [4:0] memory_commands_blk46_c0_s0_bank1066_addr = ((initial_r4136_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk46_c0_s0_bank1067_en = ((blk46_r0_live) && (blk46_commit[0])) && (($unsigned({decode_b46_c0_s0_position[3:3], decode_b46_c0_s0_position[2:2], decode_b46_c0_s0_position[1:1], decode_b46_c0_s0_position[0:0]}) == $unsigned(4'd15)));
wire [4:0] memory_commands_blk46_c0_s0_bank1067_addr = ((initial_r4136_read >> 4)) & 5'h1f;
wire [0:0] memory_commands_blk46_c0_s2_bank10_en = (blk46_r0_live && blk46_commit[0]);
wire [0:0] memory_commands_blk46_c0_s4_bank14_en = (blk46_r0_live && blk46_commit[0]);
wire [0:0] memory_commands_blk46_c0_s6_bank18_en = (blk46_r0_live && blk46_commit[0]);
wire [0:0] memory_commands_operator0_m1024_p0_b1024_p0_en = (rr_f1_i0_bank_1024_p0_en && operator0_body_p2_0_active);
wire [0:0] memory_commands_operator0_m1024_p1_b1024_p1_en = (rr_f1_i0_bank_1024_p1_en && operator0_body_p2_0_active);
wire [0:0] memory_commands_operator0_m1025_p0_b1025_p0_en = (rr_f1_i0_bank_1025_p0_en && operator0_body_p2_0_active);
wire [0:0] memory_commands_operator0_m1025_p1_b1025_p1_en = (rr_f1_i0_bank_1025_p1_en && operator0_body_p2_0_active);
wire [0:0] memory_commands_operator0_m1026_p0_b1026_p0_en = (rr_f1_i0_bank_1026_p0_en && operator0_body_p2_0_active);
wire [0:0] memory_commands_operator0_m1026_p1_b1026_p1_en = (rr_f1_i0_bank_1026_p1_en && operator0_body_p2_0_active);
wire [0:0] memory_commands_operator0_m1027_p0_b1027_p0_en = (rr_f1_i0_bank_1027_p0_en && operator0_body_p2_0_active);
wire [0:0] memory_commands_operator0_m1027_p1_b1027_p1_en = (rr_f1_i0_bank_1027_p1_en && operator0_body_p2_0_active);
wire [0:0] memory_commands_operator0_m1028_p0_b1028_p0_en = (rr_f1_i0_bank_1028_p0_en && operator0_body_p2_0_active);
wire [0:0] memory_commands_operator0_m1028_p1_b1028_p1_en = (rr_f1_i0_bank_1028_p1_en && operator0_body_p2_0_active);
wire [0:0] memory_commands_operator0_m1029_p0_b1029_p0_en = (rr_f1_i0_bank_1029_p0_en && operator0_body_p2_0_active);
wire [0:0] memory_commands_operator0_m1029_p1_b1029_p1_en = (rr_f1_i0_bank_1029_p1_en && operator0_body_p2_0_active);
wire [0:0] memory_commands_operator0_m1030_p0_b1030_p0_en = (rr_f1_i0_bank_1030_p0_en && operator0_body_p2_0_active);
wire [0:0] memory_commands_operator0_m1030_p1_b1030_p1_en = (rr_f1_i0_bank_1030_p1_en && operator0_body_p2_0_active);
wire [0:0] memory_commands_operator0_m1031_p0_b1031_p0_en = (rr_f1_i0_bank_1031_p0_en && operator0_body_p2_0_active);
wire [0:0] memory_commands_operator0_m1031_p1_b1031_p1_en = (rr_f1_i0_bank_1031_p1_en && operator0_body_p2_0_active);
wire [0:0] memory_commands_operator1_m1052_p0_b1052_p0_en = (rr_f1_i1_bank_1052_p0_en && operator1_body_p2_0_active);
wire [0:0] memory_commands_operator1_m1053_p0_b1053_p0_en = (rr_f1_i1_bank_1053_p0_en && operator1_body_p2_0_active);
wire [0:0] memory_commands_operator1_m1054_p0_b1054_p0_en = (rr_f1_i1_bank_1054_p0_en && operator1_body_p2_0_active);
wire [0:0] memory_commands_operator1_m1055_p0_b1055_p0_en = (rr_f1_i1_bank_1055_p0_en && operator1_body_p2_0_active);
wire [0:0] memory_commands_operator1_m1056_p0_b1056_p0_en = (rr_f1_i1_bank_1056_p0_en && operator1_body_p2_0_active);
wire [0:0] memory_commands_operator1_m1057_p0_b1057_p0_en = (rr_f1_i1_bank_1057_p0_en && operator1_body_p2_0_active);
wire [0:0] memory_commands_operator1_m1058_p0_b1058_p0_en = (rr_f1_i1_bank_1058_p0_en && operator1_body_p2_0_active);
wire [0:0] memory_commands_operator1_m1059_p0_b1059_p0_en = (rr_f1_i1_bank_1059_p0_en && operator1_body_p2_0_active);
wire [0:0] memory_commands_operator1_m1060_p0_b1060_p0_en = (rr_f1_i1_bank_1060_p0_en && operator1_body_p2_0_active);
wire [0:0] memory_commands_operator1_m1061_p0_b1061_p0_en = (rr_f1_i1_bank_1061_p0_en && operator1_body_p2_0_active);
wire [0:0] memory_commands_operator1_m1062_p0_b1062_p0_en = (rr_f1_i1_bank_1062_p0_en && operator1_body_p2_0_active);
wire [0:0] memory_commands_operator1_m1063_p0_b1063_p0_en = (rr_f1_i1_bank_1063_p0_en && operator1_body_p2_0_active);
wire [0:0] memory_commands_operator1_m1064_p0_b1064_p0_en = (rr_f1_i1_bank_1064_p0_en && operator1_body_p2_0_active);
wire [0:0] memory_commands_operator1_m1065_p0_b1065_p0_en = (rr_f1_i1_bank_1065_p0_en && operator1_body_p2_0_active);
wire [0:0] memory_commands_operator1_m1066_p0_b1066_p0_en = (rr_f1_i1_bank_1066_p0_en && operator1_body_p2_0_active);
wire [0:0] memory_commands_operator1_m1067_p0_b1067_p0_en = (rr_f1_i1_bank_1067_p0_en && operator1_body_p2_0_active);
wire [0:0] memory_commands_operator2_m1052_p0_b1052_p0_en = (rr_f1_i2_bank_1052_p0_en && operator2_body_operator2_event0_s0);
wire [0:0] memory_commands_operator2_m1053_p0_b1053_p0_en = (rr_f1_i2_bank_1053_p0_en && operator2_body_operator2_event0_s0);
wire [0:0] memory_commands_operator2_m1054_p0_b1054_p0_en = (rr_f1_i2_bank_1054_p0_en && operator2_body_operator2_event0_s0);
wire [0:0] memory_commands_operator2_m1055_p0_b1055_p0_en = (rr_f1_i2_bank_1055_p0_en && operator2_body_operator2_event0_s0);
wire [0:0] memory_commands_operator2_m1056_p0_b1056_p0_en = (rr_f1_i2_bank_1056_p0_en && operator2_body_operator2_event0_s0);
wire [0:0] memory_commands_operator2_m1057_p0_b1057_p0_en = (rr_f1_i2_bank_1057_p0_en && operator2_body_operator2_event0_s0);
wire [0:0] memory_commands_operator2_m1058_p0_b1058_p0_en = (rr_f1_i2_bank_1058_p0_en && operator2_body_operator2_event0_s0);
wire [0:0] memory_commands_operator2_m1059_p0_b1059_p0_en = (rr_f1_i2_bank_1059_p0_en && operator2_body_operator2_event0_s0);
wire [0:0] memory_commands_operator2_m1060_p0_b1060_p0_en = (rr_f1_i2_bank_1060_p0_en && operator2_body_operator2_event0_s0);
wire [0:0] memory_commands_operator2_m1061_p0_b1061_p0_en = (rr_f1_i2_bank_1061_p0_en && operator2_body_operator2_event0_s0);
wire [0:0] memory_commands_operator2_m1062_p0_b1062_p0_en = (rr_f1_i2_bank_1062_p0_en && operator2_body_operator2_event0_s0);
wire [0:0] memory_commands_operator2_m1063_p0_b1063_p0_en = (rr_f1_i2_bank_1063_p0_en && operator2_body_operator2_event0_s0);
wire [0:0] memory_commands_operator2_m1064_p0_b1064_p0_en = (rr_f1_i2_bank_1064_p0_en && operator2_body_operator2_event0_s0);
wire [0:0] memory_commands_operator2_m1065_p0_b1065_p0_en = (rr_f1_i2_bank_1065_p0_en && operator2_body_operator2_event0_s0);
wire [0:0] memory_commands_operator2_m1066_p0_b1066_p0_en = (rr_f1_i2_bank_1066_p0_en && operator2_body_operator2_event0_s0);
wire [0:0] memory_commands_operator2_m1067_p0_b1067_p0_en = (rr_f1_i2_bank_1067_p0_en && operator2_body_operator2_event0_s0);
wire [31:0] memory_commands_bank1024_p0_rdata = bank_1024_p0_rdata;
wire [31:0] memory_commands_bank1025_p0_rdata = bank_1025_p0_rdata;
wire [31:0] memory_commands_bank1026_p0_rdata = bank_1026_p0_rdata;
wire [31:0] memory_commands_bank1027_p0_rdata = bank_1027_p0_rdata;
wire [31:0] memory_commands_bank1028_p0_rdata = bank_1028_p0_rdata;
wire [31:0] memory_commands_bank1029_p0_rdata = bank_1029_p0_rdata;
wire [31:0] memory_commands_bank1030_p0_rdata = bank_1030_p0_rdata;
wire [31:0] memory_commands_bank1031_p0_rdata = bank_1031_p0_rdata;
reg [0:0] memory_commands_blk43_c3_s1_bank1024_program_en0;
reg [10:0] memory_commands_blk43_c3_s1_bank1024_program_addr0;
reg [31:0] memory_commands_blk43_c3_s1_bank1024_program_data0;
reg [31:0] memory_commands_blk43_c3_s1_bank1024_program_mask0;
reg [0:0] memory_commands_blk43_c3_s1_bank1025_program_en0;
reg [10:0] memory_commands_blk43_c3_s1_bank1025_program_addr0;
reg [31:0] memory_commands_blk43_c3_s1_bank1025_program_data0;
reg [31:0] memory_commands_blk43_c3_s1_bank1025_program_mask0;
reg [0:0] memory_commands_blk43_c3_s1_bank1026_program_en0;
reg [10:0] memory_commands_blk43_c3_s1_bank1026_program_addr0;
reg [31:0] memory_commands_blk43_c3_s1_bank1026_program_data0;
reg [31:0] memory_commands_blk43_c3_s1_bank1026_program_mask0;
reg [0:0] memory_commands_blk43_c3_s1_bank1027_program_en0;
reg [10:0] memory_commands_blk43_c3_s1_bank1027_program_addr0;
reg [31:0] memory_commands_blk43_c3_s1_bank1027_program_data0;
reg [31:0] memory_commands_blk43_c3_s1_bank1027_program_mask0;
reg [0:0] memory_commands_blk43_c3_s1_bank1028_program_en0;
reg [10:0] memory_commands_blk43_c3_s1_bank1028_program_addr0;
reg [31:0] memory_commands_blk43_c3_s1_bank1028_program_data0;
reg [31:0] memory_commands_blk43_c3_s1_bank1028_program_mask0;
reg [0:0] memory_commands_blk43_c3_s1_bank1029_program_en0;
reg [10:0] memory_commands_blk43_c3_s1_bank1029_program_addr0;
reg [31:0] memory_commands_blk43_c3_s1_bank1029_program_data0;
reg [31:0] memory_commands_blk43_c3_s1_bank1029_program_mask0;
reg [0:0] memory_commands_blk43_c3_s1_bank1030_program_en0;
reg [10:0] memory_commands_blk43_c3_s1_bank1030_program_addr0;
reg [31:0] memory_commands_blk43_c3_s1_bank1030_program_data0;
reg [31:0] memory_commands_blk43_c3_s1_bank1030_program_mask0;
reg [0:0] memory_commands_blk43_c3_s1_bank1031_program_en0;
reg [10:0] memory_commands_blk43_c3_s1_bank1031_program_addr0;
reg [31:0] memory_commands_blk43_c3_s1_bank1031_program_data0;
reg [31:0] memory_commands_blk43_c3_s1_bank1031_program_mask0;
wire [0:0] memory_commands_blk43_c3_s1_bank1024_program_write_en = memory_commands_blk43_c3_s1_bank1024_program_en0;
wire [10:0] memory_commands_blk43_c3_s1_bank1024_program_write_addr = memory_commands_blk43_c3_s1_bank1024_program_addr0;
wire [31:0] memory_commands_blk43_c3_s1_bank1024_program_write_data = ((memory_commands_bank1024_p0_rdata & (memory_commands_blk43_c3_s1_bank1024_program_mask0 ^ 32'd4294967295)) | (memory_commands_blk43_c3_s1_bank1024_program_data0 & memory_commands_blk43_c3_s1_bank1024_program_mask0));
wire [0:0] memory_commands_blk43_c3_s1_bank1025_program_write_en = memory_commands_blk43_c3_s1_bank1025_program_en0;
wire [10:0] memory_commands_blk43_c3_s1_bank1025_program_write_addr = memory_commands_blk43_c3_s1_bank1025_program_addr0;
wire [31:0] memory_commands_blk43_c3_s1_bank1025_program_write_data = ((memory_commands_bank1025_p0_rdata & (memory_commands_blk43_c3_s1_bank1025_program_mask0 ^ 32'd4294967295)) | (memory_commands_blk43_c3_s1_bank1025_program_data0 & memory_commands_blk43_c3_s1_bank1025_program_mask0));
wire [0:0] memory_commands_blk43_c3_s1_bank1026_program_write_en = memory_commands_blk43_c3_s1_bank1026_program_en0;
wire [10:0] memory_commands_blk43_c3_s1_bank1026_program_write_addr = memory_commands_blk43_c3_s1_bank1026_program_addr0;
wire [31:0] memory_commands_blk43_c3_s1_bank1026_program_write_data = ((memory_commands_bank1026_p0_rdata & (memory_commands_blk43_c3_s1_bank1026_program_mask0 ^ 32'd4294967295)) | (memory_commands_blk43_c3_s1_bank1026_program_data0 & memory_commands_blk43_c3_s1_bank1026_program_mask0));
wire [0:0] memory_commands_blk43_c3_s1_bank1027_program_write_en = memory_commands_blk43_c3_s1_bank1027_program_en0;
wire [10:0] memory_commands_blk43_c3_s1_bank1027_program_write_addr = memory_commands_blk43_c3_s1_bank1027_program_addr0;
wire [31:0] memory_commands_blk43_c3_s1_bank1027_program_write_data = ((memory_commands_bank1027_p0_rdata & (memory_commands_blk43_c3_s1_bank1027_program_mask0 ^ 32'd4294967295)) | (memory_commands_blk43_c3_s1_bank1027_program_data0 & memory_commands_blk43_c3_s1_bank1027_program_mask0));
wire [0:0] memory_commands_blk43_c3_s1_bank1028_program_write_en = memory_commands_blk43_c3_s1_bank1028_program_en0;
wire [10:0] memory_commands_blk43_c3_s1_bank1028_program_write_addr = memory_commands_blk43_c3_s1_bank1028_program_addr0;
wire [31:0] memory_commands_blk43_c3_s1_bank1028_program_write_data = ((memory_commands_bank1028_p0_rdata & (memory_commands_blk43_c3_s1_bank1028_program_mask0 ^ 32'd4294967295)) | (memory_commands_blk43_c3_s1_bank1028_program_data0 & memory_commands_blk43_c3_s1_bank1028_program_mask0));
wire [0:0] memory_commands_blk43_c3_s1_bank1029_program_write_en = memory_commands_blk43_c3_s1_bank1029_program_en0;
wire [10:0] memory_commands_blk43_c3_s1_bank1029_program_write_addr = memory_commands_blk43_c3_s1_bank1029_program_addr0;
wire [31:0] memory_commands_blk43_c3_s1_bank1029_program_write_data = ((memory_commands_bank1029_p0_rdata & (memory_commands_blk43_c3_s1_bank1029_program_mask0 ^ 32'd4294967295)) | (memory_commands_blk43_c3_s1_bank1029_program_data0 & memory_commands_blk43_c3_s1_bank1029_program_mask0));
wire [0:0] memory_commands_blk43_c3_s1_bank1030_program_write_en = memory_commands_blk43_c3_s1_bank1030_program_en0;
wire [10:0] memory_commands_blk43_c3_s1_bank1030_program_write_addr = memory_commands_blk43_c3_s1_bank1030_program_addr0;
wire [31:0] memory_commands_blk43_c3_s1_bank1030_program_write_data = ((memory_commands_bank1030_p0_rdata & (memory_commands_blk43_c3_s1_bank1030_program_mask0 ^ 32'd4294967295)) | (memory_commands_blk43_c3_s1_bank1030_program_data0 & memory_commands_blk43_c3_s1_bank1030_program_mask0));
wire [0:0] memory_commands_blk43_c3_s1_bank1031_program_write_en = memory_commands_blk43_c3_s1_bank1031_program_en0;
wire [10:0] memory_commands_blk43_c3_s1_bank1031_program_write_addr = memory_commands_blk43_c3_s1_bank1031_program_addr0;
wire [31:0] memory_commands_blk43_c3_s1_bank1031_program_write_data = ((memory_commands_bank1031_p0_rdata & (memory_commands_blk43_c3_s1_bank1031_program_mask0 ^ 32'd4294967295)) | (memory_commands_blk43_c3_s1_bank1031_program_data0 & memory_commands_blk43_c3_s1_bank1031_program_mask0));
wire [8:0] memory_commands_bank10_p0_address_0_value = (blk27_r0_c0_active ? memory_commands_blk27_c0_s1_bank10_addr : initial_r4136_read);
wire [0:0] memory_commands_bank10_p0_address_0_valid = (blk27_r0_c0_active | blk46_r0_live);
wire [8:0] memory_commands_bank10_p0_address_1_value = (memory_commands_bank10_p0_address_0_valid ? memory_commands_bank10_p0_address_0_value : bank10_reset_p0_addr);
wire [15:0] memory_commands_bank10_p0_data_0_value = (blk27_r0_c0_active ? store_b27_c0_s1_payload_use_e0 : store_b46_c0_s2_payload_use_e0);
wire [0:0] memory_commands_bank10_p0_data_0_valid = (blk27_r0_c0_active | blk46_r0_live);
wire [15:0] memory_commands_bank10_p0_data_1_value = (memory_commands_bank10_p0_data_0_valid ? memory_commands_bank10_p0_data_0_value : 16'd0);
wire [0:0] memory_commands_bank10_p0_en = ((memory_commands_blk27_c0_s1_bank10_en | memory_commands_blk46_c0_s2_bank10_en) | bank10_reset_p0_en);
wire [8:0] memory_commands_bank14_p0_address_0_value = (blk27_r0_c0_active ? memory_commands_blk27_c0_s3_bank14_addr : initial_r4136_read);
wire [0:0] memory_commands_bank14_p0_address_0_valid = (blk27_r0_c0_active | blk46_r0_live);
wire [8:0] memory_commands_bank14_p0_address_1_value = (memory_commands_bank14_p0_address_0_valid ? memory_commands_bank14_p0_address_0_value : bank14_reset_p0_addr);
wire [15:0] memory_commands_bank14_p0_data_0_value = (blk27_r0_c0_active ? store_b27_c0_s3_payload_use_e0 : store_b46_c0_s4_payload_use_e0);
wire [0:0] memory_commands_bank14_p0_data_0_valid = (blk27_r0_c0_active | blk46_r0_live);
wire [15:0] memory_commands_bank14_p0_data_1_value = (memory_commands_bank14_p0_data_0_valid ? memory_commands_bank14_p0_data_0_value : 16'd32767);
wire [0:0] memory_commands_bank14_p0_en = ((memory_commands_blk27_c0_s3_bank14_en | memory_commands_blk46_c0_s4_bank14_en) | bank14_reset_p0_en);
wire [8:0] memory_commands_bank18_p0_address_0_value = (blk27_r0_c0_active ? memory_commands_blk27_c0_s5_bank18_addr : initial_r4136_read);
wire [0:0] memory_commands_bank18_p0_address_0_valid = (blk27_r0_c0_active | blk46_r0_live);
wire [8:0] memory_commands_bank18_p0_address_1_value = (memory_commands_bank18_p0_address_0_valid ? memory_commands_bank18_p0_address_0_value : bank18_reset_p0_addr);
wire [15:0] memory_commands_bank18_p0_data_0_value = (blk27_r0_c0_active ? store_b27_c0_s5_payload_use_e0 : store_b46_c0_s6_payload_use_e0);
wire [0:0] memory_commands_bank18_p0_data_0_valid = (blk27_r0_c0_active | blk46_r0_live);
wire [15:0] memory_commands_bank18_p0_data_1_value = (memory_commands_bank18_p0_data_0_valid ? memory_commands_bank18_p0_data_0_value : 16'd32768);
wire [0:0] memory_commands_bank18_p0_en = ((memory_commands_blk27_c0_s5_bank18_en | memory_commands_blk46_c0_s6_bank18_en) | bank18_reset_p0_en);
wire [8:0] memory_commands_bank22_p0_address_0_value = (blk43_r0_c1_active ? memory_commands_blk43_c1_s1_bank22_addr : bank22_reset_p0_addr);
wire [15:0] memory_commands_bank22_p0_data_0_value = (blk43_r0_c1_active ? store_b43_c1_s1_payload_use_e1 : 16'd32767);
wire [0:0] memory_commands_bank22_p0_en = (memory_commands_blk43_c1_s1_bank22_en | bank22_reset_p0_en);
wire [8:0] memory_commands_bank22_p1_address_0_value = (blk38_r0_live ? direct_out_b38_c0_s2_use_e0_exclude_c0_s2 : direct_out_b43_c0_s24_use_e0_exclude_c0_s24);
wire [0:0] memory_commands_bank22_p1_en = (memory_commands_blk38_c0_s3_bank22_en | memory_commands_blk43_c0_s25_bank22_en);
wire [8:0] memory_commands_bank26_p0_address_0_value = (blk43_r0_c0_active ? direct_out_b43_c0_s36_use_e0_exclude_c0_s36 : bank26_reset_p0_addr);
wire [15:0] memory_commands_bank26_p0_data_0_value = (blk43_r0_c0_active ? store_b43_c0_s38_payload_use_e0 : 16'd0);
wire [0:0] memory_commands_bank26_p0_en = (memory_commands_blk43_c0_s38_bank26_en | bank26_reset_p0_en);
wire [8:0] memory_commands_bank30_p0_address_0_value = (blk43_r0_c1_active ? memory_commands_blk43_c1_s2_bank30_addr : bank30_reset_p0_addr);
wire [15:0] memory_commands_bank30_p0_data_0_value = (blk43_r0_c1_active ? store_b43_c1_s2_payload_use_e1 : 16'd32768);
wire [0:0] memory_commands_bank30_p0_en = (memory_commands_blk43_c1_s2_bank30_en | bank30_reset_p0_en);
wire [8:0] memory_commands_bank30_p1_address_0_value = (blk39_r0_live ? direct_out_b39_c0_s1_use_e0_exclude_c0_s1 : direct_out_b43_c0_s30_use_e0_exclude_c0_s30);
wire [0:0] memory_commands_bank30_p1_en = (memory_commands_blk39_c0_s3_bank30_en | memory_commands_blk43_c0_s31_bank30_en);
wire [10:0] memory_commands_bank1024_p0_address_group5_0_value = (bank1024_reset_p0_en ? bank1024_reset_p0_addr : rr_f1_i0_bank_1024_p0_addr);
wire [0:0] memory_commands_bank1024_p0_address_group5_0_valid = (bank1024_reset_p0_en | memory_commands_operator0_m1024_p0_b1024_p0_en);
wire [10:0] memory_commands_bank1024_p0_address_0_value = (memory_commands_blk43_c3_s1_bank1024_program_write_en ? memory_commands_blk43_c3_s1_bank1024_program_write_addr : memory_commands_blk36_c0_s3_bank1024_addr);
wire [0:0] memory_commands_bank1024_p0_address_0_valid = (memory_commands_blk43_c3_s1_bank1024_program_write_en | blk36_r0_c0_selected);
wire [10:0] memory_commands_bank1024_p0_address_1_value = (blk37_r0_c0_selected ? memory_commands_blk37_c0_s2_bank1024_addr : memory_commands_blk43_c1_s0_bank1024_addr);
wire [0:0] memory_commands_bank1024_p0_address_1_valid = (blk37_r0_c0_selected | blk43_r0_c1_active);
wire [10:0] memory_commands_bank1024_p0_address_2_value = (blk43_r0_c3_active ? memory_commands_blk43_c3_s1_bank1024_addr : memory_commands_bank1024_p0_address_group5_0_value);
wire [10:0] memory_commands_bank1024_p0_address_3_value = (memory_commands_bank1024_p0_address_0_valid ? memory_commands_bank1024_p0_address_0_value : memory_commands_bank1024_p0_address_1_value);
wire [0:0] memory_commands_bank1024_p0_address_3_valid = (memory_commands_bank1024_p0_address_0_valid | memory_commands_bank1024_p0_address_1_valid);
wire [10:0] memory_commands_bank1024_p0_address_4_value = (memory_commands_bank1024_p0_address_3_valid ? memory_commands_bank1024_p0_address_3_value : memory_commands_bank1024_p0_address_2_value);
wire [31:0] memory_commands_bank1024_p0_data_group1_0_value = (bank1024_reset_p0_en ? 32'd0 : rr_f1_i0_bank_1024_p0_wdata);
wire [31:0] memory_commands_bank1024_p0_data_0_value = (memory_commands_blk43_c3_s1_bank1024_program_write_en ? memory_commands_blk43_c3_s1_bank1024_program_write_data : memory_commands_bank1024_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1024_p0_en = (((((memory_commands_blk43_c3_s1_bank1024_program_write_en | memory_commands_blk36_c0_s3_bank1024_en) | memory_commands_blk37_c0_s2_bank1024_en) | memory_commands_blk43_c1_s0_bank1024_en) | memory_commands_blk43_c3_s1_bank1024_en) | memory_commands_bank1024_p0_address_group5_0_valid);
wire [0:0] memory_commands_bank1024_p0_we = (memory_commands_blk43_c3_s1_bank1024_program_write_en | memory_commands_bank1024_p0_address_group5_0_valid);
wire [10:0] memory_commands_bank1024_p1_address_group1_0_value = (bank1024_reset_p0_en ? bank1024_reset_p1_addr : rr_f1_i0_bank_1024_p1_addr);
wire [0:0] memory_commands_bank1024_p1_address_group1_0_valid = (bank1024_reset_p0_en | memory_commands_operator0_m1024_p1_b1024_p1_en);
wire [10:0] memory_commands_bank1024_p1_address_0_value = (blk37_r0_c2_selected ? memory_commands_blk37_c2_s14_bank1024_addr : memory_commands_bank1024_p1_address_group1_0_value);
wire [31:0] memory_commands_bank1024_p1_data_group1_0_value = (bank1024_reset_p0_en ? 32'd0 : rr_f1_i0_bank_1024_p1_wdata);
wire [31:0] memory_commands_bank1024_p1_data_0_value = (blk37_r0_c2_selected ? direct_out_b37_c2_s13_use_e2_exclude_c2_s13 : memory_commands_bank1024_p1_data_group1_0_value);
wire [0:0] memory_commands_bank1024_p1_en = (memory_commands_blk37_c2_s14_bank1024_en | memory_commands_bank1024_p1_address_group1_0_valid);
wire [10:0] memory_commands_bank1025_p0_address_group5_0_value = (bank1025_reset_p0_en ? bank1025_reset_p0_addr : rr_f1_i0_bank_1025_p0_addr);
wire [0:0] memory_commands_bank1025_p0_address_group5_0_valid = (bank1025_reset_p0_en | memory_commands_operator0_m1025_p0_b1025_p0_en);
wire [10:0] memory_commands_bank1025_p0_address_0_value = (memory_commands_blk43_c3_s1_bank1025_program_write_en ? memory_commands_blk43_c3_s1_bank1025_program_write_addr : memory_commands_blk36_c0_s3_bank1025_addr);
wire [0:0] memory_commands_bank1025_p0_address_0_valid = (memory_commands_blk43_c3_s1_bank1025_program_write_en | blk36_r0_c0_selected);
wire [10:0] memory_commands_bank1025_p0_address_1_value = (blk37_r0_c0_selected ? memory_commands_blk37_c0_s2_bank1025_addr : memory_commands_blk43_c1_s0_bank1025_addr);
wire [0:0] memory_commands_bank1025_p0_address_1_valid = (blk37_r0_c0_selected | blk43_r0_c1_active);
wire [10:0] memory_commands_bank1025_p0_address_2_value = (blk43_r0_c3_active ? memory_commands_blk43_c3_s1_bank1025_addr : memory_commands_bank1025_p0_address_group5_0_value);
wire [10:0] memory_commands_bank1025_p0_address_3_value = (memory_commands_bank1025_p0_address_0_valid ? memory_commands_bank1025_p0_address_0_value : memory_commands_bank1025_p0_address_1_value);
wire [0:0] memory_commands_bank1025_p0_address_3_valid = (memory_commands_bank1025_p0_address_0_valid | memory_commands_bank1025_p0_address_1_valid);
wire [10:0] memory_commands_bank1025_p0_address_4_value = (memory_commands_bank1025_p0_address_3_valid ? memory_commands_bank1025_p0_address_3_value : memory_commands_bank1025_p0_address_2_value);
wire [31:0] memory_commands_bank1025_p0_data_group1_0_value = (bank1025_reset_p0_en ? 32'd0 : rr_f1_i0_bank_1025_p0_wdata);
wire [31:0] memory_commands_bank1025_p0_data_0_value = (memory_commands_blk43_c3_s1_bank1025_program_write_en ? memory_commands_blk43_c3_s1_bank1025_program_write_data : memory_commands_bank1025_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1025_p0_en = (((((memory_commands_blk43_c3_s1_bank1025_program_write_en | memory_commands_blk36_c0_s3_bank1025_en) | memory_commands_blk37_c0_s2_bank1025_en) | memory_commands_blk43_c1_s0_bank1025_en) | memory_commands_blk43_c3_s1_bank1025_en) | memory_commands_bank1025_p0_address_group5_0_valid);
wire [0:0] memory_commands_bank1025_p0_we = (memory_commands_blk43_c3_s1_bank1025_program_write_en | memory_commands_bank1025_p0_address_group5_0_valid);
wire [10:0] memory_commands_bank1025_p1_address_group1_0_value = (bank1025_reset_p0_en ? bank1025_reset_p1_addr : rr_f1_i0_bank_1025_p1_addr);
wire [0:0] memory_commands_bank1025_p1_address_group1_0_valid = (bank1025_reset_p0_en | memory_commands_operator0_m1025_p1_b1025_p1_en);
wire [10:0] memory_commands_bank1025_p1_address_0_value = (blk37_r0_c2_selected ? memory_commands_blk37_c2_s14_bank1025_addr : memory_commands_bank1025_p1_address_group1_0_value);
wire [31:0] memory_commands_bank1025_p1_data_group1_0_value = (bank1025_reset_p0_en ? 32'd0 : rr_f1_i0_bank_1025_p1_wdata);
wire [31:0] memory_commands_bank1025_p1_data_0_value = (blk37_r0_c2_selected ? direct_out_b37_c2_s13_use_e2_exclude_c2_s13 : memory_commands_bank1025_p1_data_group1_0_value);
wire [0:0] memory_commands_bank1025_p1_en = (memory_commands_blk37_c2_s14_bank1025_en | memory_commands_bank1025_p1_address_group1_0_valid);
wire [10:0] memory_commands_bank1026_p0_address_group5_0_value = (bank1026_reset_p0_en ? bank1026_reset_p0_addr : rr_f1_i0_bank_1026_p0_addr);
wire [0:0] memory_commands_bank1026_p0_address_group5_0_valid = (bank1026_reset_p0_en | memory_commands_operator0_m1026_p0_b1026_p0_en);
wire [10:0] memory_commands_bank1026_p0_address_0_value = (memory_commands_blk43_c3_s1_bank1026_program_write_en ? memory_commands_blk43_c3_s1_bank1026_program_write_addr : memory_commands_blk36_c0_s3_bank1026_addr);
wire [0:0] memory_commands_bank1026_p0_address_0_valid = (memory_commands_blk43_c3_s1_bank1026_program_write_en | blk36_r0_c0_selected);
wire [10:0] memory_commands_bank1026_p0_address_1_value = (blk37_r0_c0_selected ? memory_commands_blk37_c0_s2_bank1026_addr : memory_commands_blk43_c1_s0_bank1026_addr);
wire [0:0] memory_commands_bank1026_p0_address_1_valid = (blk37_r0_c0_selected | blk43_r0_c1_active);
wire [10:0] memory_commands_bank1026_p0_address_2_value = (blk43_r0_c3_active ? memory_commands_blk43_c3_s1_bank1026_addr : memory_commands_bank1026_p0_address_group5_0_value);
wire [10:0] memory_commands_bank1026_p0_address_3_value = (memory_commands_bank1026_p0_address_0_valid ? memory_commands_bank1026_p0_address_0_value : memory_commands_bank1026_p0_address_1_value);
wire [0:0] memory_commands_bank1026_p0_address_3_valid = (memory_commands_bank1026_p0_address_0_valid | memory_commands_bank1026_p0_address_1_valid);
wire [10:0] memory_commands_bank1026_p0_address_4_value = (memory_commands_bank1026_p0_address_3_valid ? memory_commands_bank1026_p0_address_3_value : memory_commands_bank1026_p0_address_2_value);
wire [31:0] memory_commands_bank1026_p0_data_group1_0_value = (bank1026_reset_p0_en ? 32'd0 : rr_f1_i0_bank_1026_p0_wdata);
wire [31:0] memory_commands_bank1026_p0_data_0_value = (memory_commands_blk43_c3_s1_bank1026_program_write_en ? memory_commands_blk43_c3_s1_bank1026_program_write_data : memory_commands_bank1026_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1026_p0_en = (((((memory_commands_blk43_c3_s1_bank1026_program_write_en | memory_commands_blk36_c0_s3_bank1026_en) | memory_commands_blk37_c0_s2_bank1026_en) | memory_commands_blk43_c1_s0_bank1026_en) | memory_commands_blk43_c3_s1_bank1026_en) | memory_commands_bank1026_p0_address_group5_0_valid);
wire [0:0] memory_commands_bank1026_p0_we = (memory_commands_blk43_c3_s1_bank1026_program_write_en | memory_commands_bank1026_p0_address_group5_0_valid);
wire [10:0] memory_commands_bank1026_p1_address_group1_0_value = (bank1026_reset_p0_en ? bank1026_reset_p1_addr : rr_f1_i0_bank_1026_p1_addr);
wire [0:0] memory_commands_bank1026_p1_address_group1_0_valid = (bank1026_reset_p0_en | memory_commands_operator0_m1026_p1_b1026_p1_en);
wire [10:0] memory_commands_bank1026_p1_address_0_value = (blk37_r0_c2_selected ? memory_commands_blk37_c2_s14_bank1026_addr : memory_commands_bank1026_p1_address_group1_0_value);
wire [31:0] memory_commands_bank1026_p1_data_group1_0_value = (bank1026_reset_p0_en ? 32'd0 : rr_f1_i0_bank_1026_p1_wdata);
wire [31:0] memory_commands_bank1026_p1_data_0_value = (blk37_r0_c2_selected ? direct_out_b37_c2_s13_use_e2_exclude_c2_s13 : memory_commands_bank1026_p1_data_group1_0_value);
wire [0:0] memory_commands_bank1026_p1_en = (memory_commands_blk37_c2_s14_bank1026_en | memory_commands_bank1026_p1_address_group1_0_valid);
wire [10:0] memory_commands_bank1027_p0_address_group5_0_value = (bank1027_reset_p0_en ? bank1027_reset_p0_addr : rr_f1_i0_bank_1027_p0_addr);
wire [0:0] memory_commands_bank1027_p0_address_group5_0_valid = (bank1027_reset_p0_en | memory_commands_operator0_m1027_p0_b1027_p0_en);
wire [10:0] memory_commands_bank1027_p0_address_0_value = (memory_commands_blk43_c3_s1_bank1027_program_write_en ? memory_commands_blk43_c3_s1_bank1027_program_write_addr : memory_commands_blk36_c0_s3_bank1027_addr);
wire [0:0] memory_commands_bank1027_p0_address_0_valid = (memory_commands_blk43_c3_s1_bank1027_program_write_en | blk36_r0_c0_selected);
wire [10:0] memory_commands_bank1027_p0_address_1_value = (blk37_r0_c0_selected ? memory_commands_blk37_c0_s2_bank1027_addr : memory_commands_blk43_c1_s0_bank1027_addr);
wire [0:0] memory_commands_bank1027_p0_address_1_valid = (blk37_r0_c0_selected | blk43_r0_c1_active);
wire [10:0] memory_commands_bank1027_p0_address_2_value = (blk43_r0_c3_active ? memory_commands_blk43_c3_s1_bank1027_addr : memory_commands_bank1027_p0_address_group5_0_value);
wire [10:0] memory_commands_bank1027_p0_address_3_value = (memory_commands_bank1027_p0_address_0_valid ? memory_commands_bank1027_p0_address_0_value : memory_commands_bank1027_p0_address_1_value);
wire [0:0] memory_commands_bank1027_p0_address_3_valid = (memory_commands_bank1027_p0_address_0_valid | memory_commands_bank1027_p0_address_1_valid);
wire [10:0] memory_commands_bank1027_p0_address_4_value = (memory_commands_bank1027_p0_address_3_valid ? memory_commands_bank1027_p0_address_3_value : memory_commands_bank1027_p0_address_2_value);
wire [31:0] memory_commands_bank1027_p0_data_group1_0_value = (bank1027_reset_p0_en ? 32'd0 : rr_f1_i0_bank_1027_p0_wdata);
wire [31:0] memory_commands_bank1027_p0_data_0_value = (memory_commands_blk43_c3_s1_bank1027_program_write_en ? memory_commands_blk43_c3_s1_bank1027_program_write_data : memory_commands_bank1027_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1027_p0_en = (((((memory_commands_blk43_c3_s1_bank1027_program_write_en | memory_commands_blk36_c0_s3_bank1027_en) | memory_commands_blk37_c0_s2_bank1027_en) | memory_commands_blk43_c1_s0_bank1027_en) | memory_commands_blk43_c3_s1_bank1027_en) | memory_commands_bank1027_p0_address_group5_0_valid);
wire [0:0] memory_commands_bank1027_p0_we = (memory_commands_blk43_c3_s1_bank1027_program_write_en | memory_commands_bank1027_p0_address_group5_0_valid);
wire [10:0] memory_commands_bank1027_p1_address_group1_0_value = (bank1027_reset_p0_en ? bank1027_reset_p1_addr : rr_f1_i0_bank_1027_p1_addr);
wire [0:0] memory_commands_bank1027_p1_address_group1_0_valid = (bank1027_reset_p0_en | memory_commands_operator0_m1027_p1_b1027_p1_en);
wire [10:0] memory_commands_bank1027_p1_address_0_value = (blk37_r0_c2_selected ? memory_commands_blk37_c2_s14_bank1027_addr : memory_commands_bank1027_p1_address_group1_0_value);
wire [31:0] memory_commands_bank1027_p1_data_group1_0_value = (bank1027_reset_p0_en ? 32'd0 : rr_f1_i0_bank_1027_p1_wdata);
wire [31:0] memory_commands_bank1027_p1_data_0_value = (blk37_r0_c2_selected ? direct_out_b37_c2_s13_use_e2_exclude_c2_s13 : memory_commands_bank1027_p1_data_group1_0_value);
wire [0:0] memory_commands_bank1027_p1_en = (memory_commands_blk37_c2_s14_bank1027_en | memory_commands_bank1027_p1_address_group1_0_valid);
wire [10:0] memory_commands_bank1028_p0_address_group5_0_value = (bank1028_reset_p0_en ? bank1028_reset_p0_addr : rr_f1_i0_bank_1028_p0_addr);
wire [0:0] memory_commands_bank1028_p0_address_group5_0_valid = (bank1028_reset_p0_en | memory_commands_operator0_m1028_p0_b1028_p0_en);
wire [10:0] memory_commands_bank1028_p0_address_0_value = (memory_commands_blk43_c3_s1_bank1028_program_write_en ? memory_commands_blk43_c3_s1_bank1028_program_write_addr : memory_commands_blk36_c0_s3_bank1028_addr);
wire [0:0] memory_commands_bank1028_p0_address_0_valid = (memory_commands_blk43_c3_s1_bank1028_program_write_en | blk36_r0_c0_selected);
wire [10:0] memory_commands_bank1028_p0_address_1_value = (blk37_r0_c0_selected ? memory_commands_blk37_c0_s2_bank1028_addr : memory_commands_blk43_c1_s0_bank1028_addr);
wire [0:0] memory_commands_bank1028_p0_address_1_valid = (blk37_r0_c0_selected | blk43_r0_c1_active);
wire [10:0] memory_commands_bank1028_p0_address_2_value = (blk43_r0_c3_active ? memory_commands_blk43_c3_s1_bank1028_addr : memory_commands_bank1028_p0_address_group5_0_value);
wire [10:0] memory_commands_bank1028_p0_address_3_value = (memory_commands_bank1028_p0_address_0_valid ? memory_commands_bank1028_p0_address_0_value : memory_commands_bank1028_p0_address_1_value);
wire [0:0] memory_commands_bank1028_p0_address_3_valid = (memory_commands_bank1028_p0_address_0_valid | memory_commands_bank1028_p0_address_1_valid);
wire [10:0] memory_commands_bank1028_p0_address_4_value = (memory_commands_bank1028_p0_address_3_valid ? memory_commands_bank1028_p0_address_3_value : memory_commands_bank1028_p0_address_2_value);
wire [31:0] memory_commands_bank1028_p0_data_group1_0_value = (bank1028_reset_p0_en ? 32'd0 : rr_f1_i0_bank_1028_p0_wdata);
wire [31:0] memory_commands_bank1028_p0_data_0_value = (memory_commands_blk43_c3_s1_bank1028_program_write_en ? memory_commands_blk43_c3_s1_bank1028_program_write_data : memory_commands_bank1028_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1028_p0_en = (((((memory_commands_blk43_c3_s1_bank1028_program_write_en | memory_commands_blk36_c0_s3_bank1028_en) | memory_commands_blk37_c0_s2_bank1028_en) | memory_commands_blk43_c1_s0_bank1028_en) | memory_commands_blk43_c3_s1_bank1028_en) | memory_commands_bank1028_p0_address_group5_0_valid);
wire [0:0] memory_commands_bank1028_p0_we = (memory_commands_blk43_c3_s1_bank1028_program_write_en | memory_commands_bank1028_p0_address_group5_0_valid);
wire [10:0] memory_commands_bank1028_p1_address_group1_0_value = (bank1028_reset_p0_en ? bank1028_reset_p1_addr : rr_f1_i0_bank_1028_p1_addr);
wire [0:0] memory_commands_bank1028_p1_address_group1_0_valid = (bank1028_reset_p0_en | memory_commands_operator0_m1028_p1_b1028_p1_en);
wire [10:0] memory_commands_bank1028_p1_address_0_value = (blk37_r0_c2_selected ? memory_commands_blk37_c2_s14_bank1028_addr : memory_commands_bank1028_p1_address_group1_0_value);
wire [31:0] memory_commands_bank1028_p1_data_group1_0_value = (bank1028_reset_p0_en ? 32'd0 : rr_f1_i0_bank_1028_p1_wdata);
wire [31:0] memory_commands_bank1028_p1_data_0_value = (blk37_r0_c2_selected ? direct_out_b37_c2_s13_use_e2_exclude_c2_s13 : memory_commands_bank1028_p1_data_group1_0_value);
wire [0:0] memory_commands_bank1028_p1_en = (memory_commands_blk37_c2_s14_bank1028_en | memory_commands_bank1028_p1_address_group1_0_valid);
wire [10:0] memory_commands_bank1029_p0_address_group5_0_value = (bank1029_reset_p0_en ? bank1029_reset_p0_addr : rr_f1_i0_bank_1029_p0_addr);
wire [0:0] memory_commands_bank1029_p0_address_group5_0_valid = (bank1029_reset_p0_en | memory_commands_operator0_m1029_p0_b1029_p0_en);
wire [10:0] memory_commands_bank1029_p0_address_0_value = (memory_commands_blk43_c3_s1_bank1029_program_write_en ? memory_commands_blk43_c3_s1_bank1029_program_write_addr : memory_commands_blk36_c0_s3_bank1029_addr);
wire [0:0] memory_commands_bank1029_p0_address_0_valid = (memory_commands_blk43_c3_s1_bank1029_program_write_en | blk36_r0_c0_selected);
wire [10:0] memory_commands_bank1029_p0_address_1_value = (blk37_r0_c0_selected ? memory_commands_blk37_c0_s2_bank1029_addr : memory_commands_blk43_c1_s0_bank1029_addr);
wire [0:0] memory_commands_bank1029_p0_address_1_valid = (blk37_r0_c0_selected | blk43_r0_c1_active);
wire [10:0] memory_commands_bank1029_p0_address_2_value = (blk43_r0_c3_active ? memory_commands_blk43_c3_s1_bank1029_addr : memory_commands_bank1029_p0_address_group5_0_value);
wire [10:0] memory_commands_bank1029_p0_address_3_value = (memory_commands_bank1029_p0_address_0_valid ? memory_commands_bank1029_p0_address_0_value : memory_commands_bank1029_p0_address_1_value);
wire [0:0] memory_commands_bank1029_p0_address_3_valid = (memory_commands_bank1029_p0_address_0_valid | memory_commands_bank1029_p0_address_1_valid);
wire [10:0] memory_commands_bank1029_p0_address_4_value = (memory_commands_bank1029_p0_address_3_valid ? memory_commands_bank1029_p0_address_3_value : memory_commands_bank1029_p0_address_2_value);
wire [31:0] memory_commands_bank1029_p0_data_group1_0_value = (bank1029_reset_p0_en ? 32'd0 : rr_f1_i0_bank_1029_p0_wdata);
wire [31:0] memory_commands_bank1029_p0_data_0_value = (memory_commands_blk43_c3_s1_bank1029_program_write_en ? memory_commands_blk43_c3_s1_bank1029_program_write_data : memory_commands_bank1029_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1029_p0_en = (((((memory_commands_blk43_c3_s1_bank1029_program_write_en | memory_commands_blk36_c0_s3_bank1029_en) | memory_commands_blk37_c0_s2_bank1029_en) | memory_commands_blk43_c1_s0_bank1029_en) | memory_commands_blk43_c3_s1_bank1029_en) | memory_commands_bank1029_p0_address_group5_0_valid);
wire [0:0] memory_commands_bank1029_p0_we = (memory_commands_blk43_c3_s1_bank1029_program_write_en | memory_commands_bank1029_p0_address_group5_0_valid);
wire [10:0] memory_commands_bank1029_p1_address_group1_0_value = (bank1029_reset_p0_en ? bank1029_reset_p1_addr : rr_f1_i0_bank_1029_p1_addr);
wire [0:0] memory_commands_bank1029_p1_address_group1_0_valid = (bank1029_reset_p0_en | memory_commands_operator0_m1029_p1_b1029_p1_en);
wire [10:0] memory_commands_bank1029_p1_address_0_value = (blk37_r0_c2_selected ? memory_commands_blk37_c2_s14_bank1029_addr : memory_commands_bank1029_p1_address_group1_0_value);
wire [31:0] memory_commands_bank1029_p1_data_group1_0_value = (bank1029_reset_p0_en ? 32'd0 : rr_f1_i0_bank_1029_p1_wdata);
wire [31:0] memory_commands_bank1029_p1_data_0_value = (blk37_r0_c2_selected ? direct_out_b37_c2_s13_use_e2_exclude_c2_s13 : memory_commands_bank1029_p1_data_group1_0_value);
wire [0:0] memory_commands_bank1029_p1_en = (memory_commands_blk37_c2_s14_bank1029_en | memory_commands_bank1029_p1_address_group1_0_valid);
wire [10:0] memory_commands_bank1030_p0_address_group5_0_value = (bank1030_reset_p0_en ? bank1030_reset_p0_addr : rr_f1_i0_bank_1030_p0_addr);
wire [0:0] memory_commands_bank1030_p0_address_group5_0_valid = (bank1030_reset_p0_en | memory_commands_operator0_m1030_p0_b1030_p0_en);
wire [10:0] memory_commands_bank1030_p0_address_0_value = (memory_commands_blk43_c3_s1_bank1030_program_write_en ? memory_commands_blk43_c3_s1_bank1030_program_write_addr : memory_commands_blk36_c0_s3_bank1030_addr);
wire [0:0] memory_commands_bank1030_p0_address_0_valid = (memory_commands_blk43_c3_s1_bank1030_program_write_en | blk36_r0_c0_selected);
wire [10:0] memory_commands_bank1030_p0_address_1_value = (blk37_r0_c0_selected ? memory_commands_blk37_c0_s2_bank1030_addr : memory_commands_blk43_c1_s0_bank1030_addr);
wire [0:0] memory_commands_bank1030_p0_address_1_valid = (blk37_r0_c0_selected | blk43_r0_c1_active);
wire [10:0] memory_commands_bank1030_p0_address_2_value = (blk43_r0_c3_active ? memory_commands_blk43_c3_s1_bank1030_addr : memory_commands_bank1030_p0_address_group5_0_value);
wire [10:0] memory_commands_bank1030_p0_address_3_value = (memory_commands_bank1030_p0_address_0_valid ? memory_commands_bank1030_p0_address_0_value : memory_commands_bank1030_p0_address_1_value);
wire [0:0] memory_commands_bank1030_p0_address_3_valid = (memory_commands_bank1030_p0_address_0_valid | memory_commands_bank1030_p0_address_1_valid);
wire [10:0] memory_commands_bank1030_p0_address_4_value = (memory_commands_bank1030_p0_address_3_valid ? memory_commands_bank1030_p0_address_3_value : memory_commands_bank1030_p0_address_2_value);
wire [31:0] memory_commands_bank1030_p0_data_group1_0_value = (bank1030_reset_p0_en ? 32'd0 : rr_f1_i0_bank_1030_p0_wdata);
wire [31:0] memory_commands_bank1030_p0_data_0_value = (memory_commands_blk43_c3_s1_bank1030_program_write_en ? memory_commands_blk43_c3_s1_bank1030_program_write_data : memory_commands_bank1030_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1030_p0_en = (((((memory_commands_blk43_c3_s1_bank1030_program_write_en | memory_commands_blk36_c0_s3_bank1030_en) | memory_commands_blk37_c0_s2_bank1030_en) | memory_commands_blk43_c1_s0_bank1030_en) | memory_commands_blk43_c3_s1_bank1030_en) | memory_commands_bank1030_p0_address_group5_0_valid);
wire [0:0] memory_commands_bank1030_p0_we = (memory_commands_blk43_c3_s1_bank1030_program_write_en | memory_commands_bank1030_p0_address_group5_0_valid);
wire [10:0] memory_commands_bank1030_p1_address_group1_0_value = (bank1030_reset_p0_en ? bank1030_reset_p1_addr : rr_f1_i0_bank_1030_p1_addr);
wire [0:0] memory_commands_bank1030_p1_address_group1_0_valid = (bank1030_reset_p0_en | memory_commands_operator0_m1030_p1_b1030_p1_en);
wire [10:0] memory_commands_bank1030_p1_address_0_value = (blk37_r0_c2_selected ? memory_commands_blk37_c2_s14_bank1030_addr : memory_commands_bank1030_p1_address_group1_0_value);
wire [31:0] memory_commands_bank1030_p1_data_group1_0_value = (bank1030_reset_p0_en ? 32'd0 : rr_f1_i0_bank_1030_p1_wdata);
wire [31:0] memory_commands_bank1030_p1_data_0_value = (blk37_r0_c2_selected ? direct_out_b37_c2_s13_use_e2_exclude_c2_s13 : memory_commands_bank1030_p1_data_group1_0_value);
wire [0:0] memory_commands_bank1030_p1_en = (memory_commands_blk37_c2_s14_bank1030_en | memory_commands_bank1030_p1_address_group1_0_valid);
wire [10:0] memory_commands_bank1031_p0_address_group5_0_value = (bank1031_reset_p0_en ? bank1031_reset_p0_addr : rr_f1_i0_bank_1031_p0_addr);
wire [0:0] memory_commands_bank1031_p0_address_group5_0_valid = (bank1031_reset_p0_en | memory_commands_operator0_m1031_p0_b1031_p0_en);
wire [10:0] memory_commands_bank1031_p0_address_0_value = (memory_commands_blk43_c3_s1_bank1031_program_write_en ? memory_commands_blk43_c3_s1_bank1031_program_write_addr : memory_commands_blk36_c0_s3_bank1031_addr);
wire [0:0] memory_commands_bank1031_p0_address_0_valid = (memory_commands_blk43_c3_s1_bank1031_program_write_en | blk36_r0_c0_selected);
wire [10:0] memory_commands_bank1031_p0_address_1_value = (blk37_r0_c0_selected ? memory_commands_blk37_c0_s2_bank1031_addr : memory_commands_blk43_c1_s0_bank1031_addr);
wire [0:0] memory_commands_bank1031_p0_address_1_valid = (blk37_r0_c0_selected | blk43_r0_c1_active);
wire [10:0] memory_commands_bank1031_p0_address_2_value = (blk43_r0_c3_active ? memory_commands_blk43_c3_s1_bank1031_addr : memory_commands_bank1031_p0_address_group5_0_value);
wire [10:0] memory_commands_bank1031_p0_address_3_value = (memory_commands_bank1031_p0_address_0_valid ? memory_commands_bank1031_p0_address_0_value : memory_commands_bank1031_p0_address_1_value);
wire [0:0] memory_commands_bank1031_p0_address_3_valid = (memory_commands_bank1031_p0_address_0_valid | memory_commands_bank1031_p0_address_1_valid);
wire [10:0] memory_commands_bank1031_p0_address_4_value = (memory_commands_bank1031_p0_address_3_valid ? memory_commands_bank1031_p0_address_3_value : memory_commands_bank1031_p0_address_2_value);
wire [31:0] memory_commands_bank1031_p0_data_group1_0_value = (bank1031_reset_p0_en ? 32'd0 : rr_f1_i0_bank_1031_p0_wdata);
wire [31:0] memory_commands_bank1031_p0_data_0_value = (memory_commands_blk43_c3_s1_bank1031_program_write_en ? memory_commands_blk43_c3_s1_bank1031_program_write_data : memory_commands_bank1031_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1031_p0_en = (((((memory_commands_blk43_c3_s1_bank1031_program_write_en | memory_commands_blk36_c0_s3_bank1031_en) | memory_commands_blk37_c0_s2_bank1031_en) | memory_commands_blk43_c1_s0_bank1031_en) | memory_commands_blk43_c3_s1_bank1031_en) | memory_commands_bank1031_p0_address_group5_0_valid);
wire [0:0] memory_commands_bank1031_p0_we = (memory_commands_blk43_c3_s1_bank1031_program_write_en | memory_commands_bank1031_p0_address_group5_0_valid);
wire [10:0] memory_commands_bank1031_p1_address_group1_0_value = (bank1031_reset_p0_en ? bank1031_reset_p1_addr : rr_f1_i0_bank_1031_p1_addr);
wire [0:0] memory_commands_bank1031_p1_address_group1_0_valid = (bank1031_reset_p0_en | memory_commands_operator0_m1031_p1_b1031_p1_en);
wire [10:0] memory_commands_bank1031_p1_address_0_value = (blk37_r0_c2_selected ? memory_commands_blk37_c2_s14_bank1031_addr : memory_commands_bank1031_p1_address_group1_0_value);
wire [31:0] memory_commands_bank1031_p1_data_group1_0_value = (bank1031_reset_p0_en ? 32'd0 : rr_f1_i0_bank_1031_p1_wdata);
wire [31:0] memory_commands_bank1031_p1_data_0_value = (blk37_r0_c2_selected ? direct_out_b37_c2_s13_use_e2_exclude_c2_s13 : memory_commands_bank1031_p1_data_group1_0_value);
wire [0:0] memory_commands_bank1031_p1_en = (memory_commands_blk37_c2_s14_bank1031_en | memory_commands_bank1031_p1_address_group1_0_valid);
wire [4:0] memory_commands_bank1052_p0_address_group1_0_value = (memory_commands_operator1_m1052_p0_b1052_p0_en ? rr_f1_i1_bank_1052_p0_addr : rr_f1_i2_bank_1052_p0_addr);
wire [0:0] memory_commands_bank1052_p0_address_group1_0_valid = (memory_commands_operator1_m1052_p0_b1052_p0_en | memory_commands_operator2_m1052_p0_b1052_p0_en);
wire [4:0] memory_commands_bank1052_p0_address_0_value = (blk46_r0_live ? memory_commands_blk46_c0_s0_bank1052_addr : memory_commands_bank1052_p0_address_group1_0_value);
wire [0:0] memory_commands_bank1052_p0_data_group1_0_value = (memory_commands_operator1_m1052_p0_b1052_p0_en ? rr_f1_i1_bank_1052_p0_wdata : rr_f1_i2_bank_1052_p0_wdata);
wire [0:0] memory_commands_bank1052_p0_data_0_value = (blk46_r0_live ? mem_store_b46_c0_s0_wdata : memory_commands_bank1052_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1052_p0_en = (memory_commands_blk46_c0_s0_bank1052_en | memory_commands_bank1052_p0_address_group1_0_valid);
wire [4:0] memory_commands_bank1053_p0_address_group1_0_value = (memory_commands_operator1_m1053_p0_b1053_p0_en ? rr_f1_i1_bank_1053_p0_addr : rr_f1_i2_bank_1053_p0_addr);
wire [0:0] memory_commands_bank1053_p0_address_group1_0_valid = (memory_commands_operator1_m1053_p0_b1053_p0_en | memory_commands_operator2_m1053_p0_b1053_p0_en);
wire [4:0] memory_commands_bank1053_p0_address_0_value = (blk46_r0_live ? memory_commands_blk46_c0_s0_bank1053_addr : memory_commands_bank1053_p0_address_group1_0_value);
wire [0:0] memory_commands_bank1053_p0_data_group1_0_value = (memory_commands_operator1_m1053_p0_b1053_p0_en ? rr_f1_i1_bank_1053_p0_wdata : rr_f1_i2_bank_1053_p0_wdata);
wire [0:0] memory_commands_bank1053_p0_data_0_value = (blk46_r0_live ? mem_store_b46_c0_s0_wdata : memory_commands_bank1053_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1053_p0_en = (memory_commands_blk46_c0_s0_bank1053_en | memory_commands_bank1053_p0_address_group1_0_valid);
wire [4:0] memory_commands_bank1054_p0_address_group1_0_value = (memory_commands_operator1_m1054_p0_b1054_p0_en ? rr_f1_i1_bank_1054_p0_addr : rr_f1_i2_bank_1054_p0_addr);
wire [0:0] memory_commands_bank1054_p0_address_group1_0_valid = (memory_commands_operator1_m1054_p0_b1054_p0_en | memory_commands_operator2_m1054_p0_b1054_p0_en);
wire [4:0] memory_commands_bank1054_p0_address_0_value = (blk46_r0_live ? memory_commands_blk46_c0_s0_bank1054_addr : memory_commands_bank1054_p0_address_group1_0_value);
wire [0:0] memory_commands_bank1054_p0_data_group1_0_value = (memory_commands_operator1_m1054_p0_b1054_p0_en ? rr_f1_i1_bank_1054_p0_wdata : rr_f1_i2_bank_1054_p0_wdata);
wire [0:0] memory_commands_bank1054_p0_data_0_value = (blk46_r0_live ? mem_store_b46_c0_s0_wdata : memory_commands_bank1054_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1054_p0_en = (memory_commands_blk46_c0_s0_bank1054_en | memory_commands_bank1054_p0_address_group1_0_valid);
wire [4:0] memory_commands_bank1055_p0_address_group1_0_value = (memory_commands_operator1_m1055_p0_b1055_p0_en ? rr_f1_i1_bank_1055_p0_addr : rr_f1_i2_bank_1055_p0_addr);
wire [0:0] memory_commands_bank1055_p0_address_group1_0_valid = (memory_commands_operator1_m1055_p0_b1055_p0_en | memory_commands_operator2_m1055_p0_b1055_p0_en);
wire [4:0] memory_commands_bank1055_p0_address_0_value = (blk46_r0_live ? memory_commands_blk46_c0_s0_bank1055_addr : memory_commands_bank1055_p0_address_group1_0_value);
wire [0:0] memory_commands_bank1055_p0_data_group1_0_value = (memory_commands_operator1_m1055_p0_b1055_p0_en ? rr_f1_i1_bank_1055_p0_wdata : rr_f1_i2_bank_1055_p0_wdata);
wire [0:0] memory_commands_bank1055_p0_data_0_value = (blk46_r0_live ? mem_store_b46_c0_s0_wdata : memory_commands_bank1055_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1055_p0_en = (memory_commands_blk46_c0_s0_bank1055_en | memory_commands_bank1055_p0_address_group1_0_valid);
wire [4:0] memory_commands_bank1056_p0_address_group1_0_value = (memory_commands_operator1_m1056_p0_b1056_p0_en ? rr_f1_i1_bank_1056_p0_addr : rr_f1_i2_bank_1056_p0_addr);
wire [0:0] memory_commands_bank1056_p0_address_group1_0_valid = (memory_commands_operator1_m1056_p0_b1056_p0_en | memory_commands_operator2_m1056_p0_b1056_p0_en);
wire [4:0] memory_commands_bank1056_p0_address_0_value = (blk46_r0_live ? memory_commands_blk46_c0_s0_bank1056_addr : memory_commands_bank1056_p0_address_group1_0_value);
wire [0:0] memory_commands_bank1056_p0_data_group1_0_value = (memory_commands_operator1_m1056_p0_b1056_p0_en ? rr_f1_i1_bank_1056_p0_wdata : rr_f1_i2_bank_1056_p0_wdata);
wire [0:0] memory_commands_bank1056_p0_data_0_value = (blk46_r0_live ? mem_store_b46_c0_s0_wdata : memory_commands_bank1056_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1056_p0_en = (memory_commands_blk46_c0_s0_bank1056_en | memory_commands_bank1056_p0_address_group1_0_valid);
wire [4:0] memory_commands_bank1057_p0_address_group1_0_value = (memory_commands_operator1_m1057_p0_b1057_p0_en ? rr_f1_i1_bank_1057_p0_addr : rr_f1_i2_bank_1057_p0_addr);
wire [0:0] memory_commands_bank1057_p0_address_group1_0_valid = (memory_commands_operator1_m1057_p0_b1057_p0_en | memory_commands_operator2_m1057_p0_b1057_p0_en);
wire [4:0] memory_commands_bank1057_p0_address_0_value = (blk46_r0_live ? memory_commands_blk46_c0_s0_bank1057_addr : memory_commands_bank1057_p0_address_group1_0_value);
wire [0:0] memory_commands_bank1057_p0_data_group1_0_value = (memory_commands_operator1_m1057_p0_b1057_p0_en ? rr_f1_i1_bank_1057_p0_wdata : rr_f1_i2_bank_1057_p0_wdata);
wire [0:0] memory_commands_bank1057_p0_data_0_value = (blk46_r0_live ? mem_store_b46_c0_s0_wdata : memory_commands_bank1057_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1057_p0_en = (memory_commands_blk46_c0_s0_bank1057_en | memory_commands_bank1057_p0_address_group1_0_valid);
wire [4:0] memory_commands_bank1058_p0_address_group1_0_value = (memory_commands_operator1_m1058_p0_b1058_p0_en ? rr_f1_i1_bank_1058_p0_addr : rr_f1_i2_bank_1058_p0_addr);
wire [0:0] memory_commands_bank1058_p0_address_group1_0_valid = (memory_commands_operator1_m1058_p0_b1058_p0_en | memory_commands_operator2_m1058_p0_b1058_p0_en);
wire [4:0] memory_commands_bank1058_p0_address_0_value = (blk46_r0_live ? memory_commands_blk46_c0_s0_bank1058_addr : memory_commands_bank1058_p0_address_group1_0_value);
wire [0:0] memory_commands_bank1058_p0_data_group1_0_value = (memory_commands_operator1_m1058_p0_b1058_p0_en ? rr_f1_i1_bank_1058_p0_wdata : rr_f1_i2_bank_1058_p0_wdata);
wire [0:0] memory_commands_bank1058_p0_data_0_value = (blk46_r0_live ? mem_store_b46_c0_s0_wdata : memory_commands_bank1058_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1058_p0_en = (memory_commands_blk46_c0_s0_bank1058_en | memory_commands_bank1058_p0_address_group1_0_valid);
wire [4:0] memory_commands_bank1059_p0_address_group1_0_value = (memory_commands_operator1_m1059_p0_b1059_p0_en ? rr_f1_i1_bank_1059_p0_addr : rr_f1_i2_bank_1059_p0_addr);
wire [0:0] memory_commands_bank1059_p0_address_group1_0_valid = (memory_commands_operator1_m1059_p0_b1059_p0_en | memory_commands_operator2_m1059_p0_b1059_p0_en);
wire [4:0] memory_commands_bank1059_p0_address_0_value = (blk46_r0_live ? memory_commands_blk46_c0_s0_bank1059_addr : memory_commands_bank1059_p0_address_group1_0_value);
wire [0:0] memory_commands_bank1059_p0_data_group1_0_value = (memory_commands_operator1_m1059_p0_b1059_p0_en ? rr_f1_i1_bank_1059_p0_wdata : rr_f1_i2_bank_1059_p0_wdata);
wire [0:0] memory_commands_bank1059_p0_data_0_value = (blk46_r0_live ? mem_store_b46_c0_s0_wdata : memory_commands_bank1059_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1059_p0_en = (memory_commands_blk46_c0_s0_bank1059_en | memory_commands_bank1059_p0_address_group1_0_valid);
wire [4:0] memory_commands_bank1060_p0_address_group1_0_value = (memory_commands_operator1_m1060_p0_b1060_p0_en ? rr_f1_i1_bank_1060_p0_addr : rr_f1_i2_bank_1060_p0_addr);
wire [0:0] memory_commands_bank1060_p0_address_group1_0_valid = (memory_commands_operator1_m1060_p0_b1060_p0_en | memory_commands_operator2_m1060_p0_b1060_p0_en);
wire [4:0] memory_commands_bank1060_p0_address_0_value = (blk46_r0_live ? memory_commands_blk46_c0_s0_bank1060_addr : memory_commands_bank1060_p0_address_group1_0_value);
wire [0:0] memory_commands_bank1060_p0_data_group1_0_value = (memory_commands_operator1_m1060_p0_b1060_p0_en ? rr_f1_i1_bank_1060_p0_wdata : rr_f1_i2_bank_1060_p0_wdata);
wire [0:0] memory_commands_bank1060_p0_data_0_value = (blk46_r0_live ? mem_store_b46_c0_s0_wdata : memory_commands_bank1060_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1060_p0_en = (memory_commands_blk46_c0_s0_bank1060_en | memory_commands_bank1060_p0_address_group1_0_valid);
wire [4:0] memory_commands_bank1061_p0_address_group1_0_value = (memory_commands_operator1_m1061_p0_b1061_p0_en ? rr_f1_i1_bank_1061_p0_addr : rr_f1_i2_bank_1061_p0_addr);
wire [0:0] memory_commands_bank1061_p0_address_group1_0_valid = (memory_commands_operator1_m1061_p0_b1061_p0_en | memory_commands_operator2_m1061_p0_b1061_p0_en);
wire [4:0] memory_commands_bank1061_p0_address_0_value = (blk46_r0_live ? memory_commands_blk46_c0_s0_bank1061_addr : memory_commands_bank1061_p0_address_group1_0_value);
wire [0:0] memory_commands_bank1061_p0_data_group1_0_value = (memory_commands_operator1_m1061_p0_b1061_p0_en ? rr_f1_i1_bank_1061_p0_wdata : rr_f1_i2_bank_1061_p0_wdata);
wire [0:0] memory_commands_bank1061_p0_data_0_value = (blk46_r0_live ? mem_store_b46_c0_s0_wdata : memory_commands_bank1061_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1061_p0_en = (memory_commands_blk46_c0_s0_bank1061_en | memory_commands_bank1061_p0_address_group1_0_valid);
wire [4:0] memory_commands_bank1062_p0_address_group1_0_value = (memory_commands_operator1_m1062_p0_b1062_p0_en ? rr_f1_i1_bank_1062_p0_addr : rr_f1_i2_bank_1062_p0_addr);
wire [0:0] memory_commands_bank1062_p0_address_group1_0_valid = (memory_commands_operator1_m1062_p0_b1062_p0_en | memory_commands_operator2_m1062_p0_b1062_p0_en);
wire [4:0] memory_commands_bank1062_p0_address_0_value = (blk46_r0_live ? memory_commands_blk46_c0_s0_bank1062_addr : memory_commands_bank1062_p0_address_group1_0_value);
wire [0:0] memory_commands_bank1062_p0_data_group1_0_value = (memory_commands_operator1_m1062_p0_b1062_p0_en ? rr_f1_i1_bank_1062_p0_wdata : rr_f1_i2_bank_1062_p0_wdata);
wire [0:0] memory_commands_bank1062_p0_data_0_value = (blk46_r0_live ? mem_store_b46_c0_s0_wdata : memory_commands_bank1062_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1062_p0_en = (memory_commands_blk46_c0_s0_bank1062_en | memory_commands_bank1062_p0_address_group1_0_valid);
wire [4:0] memory_commands_bank1063_p0_address_group1_0_value = (memory_commands_operator1_m1063_p0_b1063_p0_en ? rr_f1_i1_bank_1063_p0_addr : rr_f1_i2_bank_1063_p0_addr);
wire [0:0] memory_commands_bank1063_p0_address_group1_0_valid = (memory_commands_operator1_m1063_p0_b1063_p0_en | memory_commands_operator2_m1063_p0_b1063_p0_en);
wire [4:0] memory_commands_bank1063_p0_address_0_value = (blk46_r0_live ? memory_commands_blk46_c0_s0_bank1063_addr : memory_commands_bank1063_p0_address_group1_0_value);
wire [0:0] memory_commands_bank1063_p0_data_group1_0_value = (memory_commands_operator1_m1063_p0_b1063_p0_en ? rr_f1_i1_bank_1063_p0_wdata : rr_f1_i2_bank_1063_p0_wdata);
wire [0:0] memory_commands_bank1063_p0_data_0_value = (blk46_r0_live ? mem_store_b46_c0_s0_wdata : memory_commands_bank1063_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1063_p0_en = (memory_commands_blk46_c0_s0_bank1063_en | memory_commands_bank1063_p0_address_group1_0_valid);
wire [4:0] memory_commands_bank1064_p0_address_group1_0_value = (memory_commands_operator1_m1064_p0_b1064_p0_en ? rr_f1_i1_bank_1064_p0_addr : rr_f1_i2_bank_1064_p0_addr);
wire [0:0] memory_commands_bank1064_p0_address_group1_0_valid = (memory_commands_operator1_m1064_p0_b1064_p0_en | memory_commands_operator2_m1064_p0_b1064_p0_en);
wire [4:0] memory_commands_bank1064_p0_address_0_value = (blk46_r0_live ? memory_commands_blk46_c0_s0_bank1064_addr : memory_commands_bank1064_p0_address_group1_0_value);
wire [0:0] memory_commands_bank1064_p0_data_group1_0_value = (memory_commands_operator1_m1064_p0_b1064_p0_en ? rr_f1_i1_bank_1064_p0_wdata : rr_f1_i2_bank_1064_p0_wdata);
wire [0:0] memory_commands_bank1064_p0_data_0_value = (blk46_r0_live ? mem_store_b46_c0_s0_wdata : memory_commands_bank1064_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1064_p0_en = (memory_commands_blk46_c0_s0_bank1064_en | memory_commands_bank1064_p0_address_group1_0_valid);
wire [4:0] memory_commands_bank1065_p0_address_group1_0_value = (memory_commands_operator1_m1065_p0_b1065_p0_en ? rr_f1_i1_bank_1065_p0_addr : rr_f1_i2_bank_1065_p0_addr);
wire [0:0] memory_commands_bank1065_p0_address_group1_0_valid = (memory_commands_operator1_m1065_p0_b1065_p0_en | memory_commands_operator2_m1065_p0_b1065_p0_en);
wire [4:0] memory_commands_bank1065_p0_address_0_value = (blk46_r0_live ? memory_commands_blk46_c0_s0_bank1065_addr : memory_commands_bank1065_p0_address_group1_0_value);
wire [0:0] memory_commands_bank1065_p0_data_group1_0_value = (memory_commands_operator1_m1065_p0_b1065_p0_en ? rr_f1_i1_bank_1065_p0_wdata : rr_f1_i2_bank_1065_p0_wdata);
wire [0:0] memory_commands_bank1065_p0_data_0_value = (blk46_r0_live ? mem_store_b46_c0_s0_wdata : memory_commands_bank1065_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1065_p0_en = (memory_commands_blk46_c0_s0_bank1065_en | memory_commands_bank1065_p0_address_group1_0_valid);
wire [4:0] memory_commands_bank1066_p0_address_group1_0_value = (memory_commands_operator1_m1066_p0_b1066_p0_en ? rr_f1_i1_bank_1066_p0_addr : rr_f1_i2_bank_1066_p0_addr);
wire [0:0] memory_commands_bank1066_p0_address_group1_0_valid = (memory_commands_operator1_m1066_p0_b1066_p0_en | memory_commands_operator2_m1066_p0_b1066_p0_en);
wire [4:0] memory_commands_bank1066_p0_address_0_value = (blk46_r0_live ? memory_commands_blk46_c0_s0_bank1066_addr : memory_commands_bank1066_p0_address_group1_0_value);
wire [0:0] memory_commands_bank1066_p0_data_group1_0_value = (memory_commands_operator1_m1066_p0_b1066_p0_en ? rr_f1_i1_bank_1066_p0_wdata : rr_f1_i2_bank_1066_p0_wdata);
wire [0:0] memory_commands_bank1066_p0_data_0_value = (blk46_r0_live ? mem_store_b46_c0_s0_wdata : memory_commands_bank1066_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1066_p0_en = (memory_commands_blk46_c0_s0_bank1066_en | memory_commands_bank1066_p0_address_group1_0_valid);
wire [4:0] memory_commands_bank1067_p0_address_group1_0_value = (memory_commands_operator1_m1067_p0_b1067_p0_en ? rr_f1_i1_bank_1067_p0_addr : rr_f1_i2_bank_1067_p0_addr);
wire [0:0] memory_commands_bank1067_p0_address_group1_0_valid = (memory_commands_operator1_m1067_p0_b1067_p0_en | memory_commands_operator2_m1067_p0_b1067_p0_en);
wire [4:0] memory_commands_bank1067_p0_address_0_value = (blk46_r0_live ? memory_commands_blk46_c0_s0_bank1067_addr : memory_commands_bank1067_p0_address_group1_0_value);
wire [0:0] memory_commands_bank1067_p0_data_group1_0_value = (memory_commands_operator1_m1067_p0_b1067_p0_en ? rr_f1_i1_bank_1067_p0_wdata : rr_f1_i2_bank_1067_p0_wdata);
wire [0:0] memory_commands_bank1067_p0_data_0_value = (blk46_r0_live ? mem_store_b46_c0_s0_wdata : memory_commands_bank1067_p0_data_group1_0_value);
wire [0:0] memory_commands_bank1067_p0_en = (memory_commands_blk46_c0_s0_bank1067_en | memory_commands_bank1067_p0_address_group1_0_valid);
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1024_program_en0 <= 1'd0; else memory_commands_blk43_c3_s1_bank1024_program_en0 <= memory_commands_blk43_c3_s1_bank1024_en;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1024_program_addr0 <= 11'd0; else memory_commands_blk43_c3_s1_bank1024_program_addr0 <= memory_commands_blk43_c3_s1_bank1024_addr;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1024_program_data0 <= 32'd0; else memory_commands_blk43_c3_s1_bank1024_program_data0 <= store_b43_c3_s1_payload_use_e3;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1024_program_mask0 <= 32'd0; else memory_commands_blk43_c3_s1_bank1024_program_mask0 <= direct_out_b43_c3_s0_use_e3_exclude_c3_s0;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1025_program_en0 <= 1'd0; else memory_commands_blk43_c3_s1_bank1025_program_en0 <= memory_commands_blk43_c3_s1_bank1025_en;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1025_program_addr0 <= 11'd0; else memory_commands_blk43_c3_s1_bank1025_program_addr0 <= memory_commands_blk43_c3_s1_bank1025_addr;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1025_program_data0 <= 32'd0; else memory_commands_blk43_c3_s1_bank1025_program_data0 <= store_b43_c3_s1_payload_use_e3;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1025_program_mask0 <= 32'd0; else memory_commands_blk43_c3_s1_bank1025_program_mask0 <= direct_out_b43_c3_s0_use_e3_exclude_c3_s0;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1026_program_en0 <= 1'd0; else memory_commands_blk43_c3_s1_bank1026_program_en0 <= memory_commands_blk43_c3_s1_bank1026_en;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1026_program_addr0 <= 11'd0; else memory_commands_blk43_c3_s1_bank1026_program_addr0 <= memory_commands_blk43_c3_s1_bank1026_addr;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1026_program_data0 <= 32'd0; else memory_commands_blk43_c3_s1_bank1026_program_data0 <= store_b43_c3_s1_payload_use_e3;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1026_program_mask0 <= 32'd0; else memory_commands_blk43_c3_s1_bank1026_program_mask0 <= direct_out_b43_c3_s0_use_e3_exclude_c3_s0;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1027_program_en0 <= 1'd0; else memory_commands_blk43_c3_s1_bank1027_program_en0 <= memory_commands_blk43_c3_s1_bank1027_en;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1027_program_addr0 <= 11'd0; else memory_commands_blk43_c3_s1_bank1027_program_addr0 <= memory_commands_blk43_c3_s1_bank1027_addr;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1027_program_data0 <= 32'd0; else memory_commands_blk43_c3_s1_bank1027_program_data0 <= store_b43_c3_s1_payload_use_e3;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1027_program_mask0 <= 32'd0; else memory_commands_blk43_c3_s1_bank1027_program_mask0 <= direct_out_b43_c3_s0_use_e3_exclude_c3_s0;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1028_program_en0 <= 1'd0; else memory_commands_blk43_c3_s1_bank1028_program_en0 <= memory_commands_blk43_c3_s1_bank1028_en;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1028_program_addr0 <= 11'd0; else memory_commands_blk43_c3_s1_bank1028_program_addr0 <= memory_commands_blk43_c3_s1_bank1028_addr;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1028_program_data0 <= 32'd0; else memory_commands_blk43_c3_s1_bank1028_program_data0 <= store_b43_c3_s1_payload_use_e3;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1028_program_mask0 <= 32'd0; else memory_commands_blk43_c3_s1_bank1028_program_mask0 <= direct_out_b43_c3_s0_use_e3_exclude_c3_s0;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1029_program_en0 <= 1'd0; else memory_commands_blk43_c3_s1_bank1029_program_en0 <= memory_commands_blk43_c3_s1_bank1029_en;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1029_program_addr0 <= 11'd0; else memory_commands_blk43_c3_s1_bank1029_program_addr0 <= memory_commands_blk43_c3_s1_bank1029_addr;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1029_program_data0 <= 32'd0; else memory_commands_blk43_c3_s1_bank1029_program_data0 <= store_b43_c3_s1_payload_use_e3;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1029_program_mask0 <= 32'd0; else memory_commands_blk43_c3_s1_bank1029_program_mask0 <= direct_out_b43_c3_s0_use_e3_exclude_c3_s0;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1030_program_en0 <= 1'd0; else memory_commands_blk43_c3_s1_bank1030_program_en0 <= memory_commands_blk43_c3_s1_bank1030_en;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1030_program_addr0 <= 11'd0; else memory_commands_blk43_c3_s1_bank1030_program_addr0 <= memory_commands_blk43_c3_s1_bank1030_addr;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1030_program_data0 <= 32'd0; else memory_commands_blk43_c3_s1_bank1030_program_data0 <= store_b43_c3_s1_payload_use_e3;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1030_program_mask0 <= 32'd0; else memory_commands_blk43_c3_s1_bank1030_program_mask0 <= direct_out_b43_c3_s0_use_e3_exclude_c3_s0;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1031_program_en0 <= 1'd0; else memory_commands_blk43_c3_s1_bank1031_program_en0 <= memory_commands_blk43_c3_s1_bank1031_en;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1031_program_addr0 <= 11'd0; else memory_commands_blk43_c3_s1_bank1031_program_addr0 <= memory_commands_blk43_c3_s1_bank1031_addr;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1031_program_data0 <= 32'd0; else memory_commands_blk43_c3_s1_bank1031_program_data0 <= store_b43_c3_s1_payload_use_e3;
always @(posedge clk) if (!rst_n) memory_commands_blk43_c3_s1_bank1031_program_mask0 <= 32'd0; else memory_commands_blk43_c3_s1_bank1031_program_mask0 <= direct_out_b43_c3_s0_use_e3_exclude_c3_s0;
assign bank_10_p0_en = memory_commands_bank10_p0_en;
assign bank_10_p0_addr = memory_commands_bank10_p0_address_1_value;
assign bank_10_p0_wdata = memory_commands_bank10_p0_data_1_value;
assign bank_10_p1_en = memory_commands_blk42_c0_s1_bank10_en;
assign bank_14_p0_en = memory_commands_bank14_p0_en;
assign bank_14_p0_addr = memory_commands_bank14_p0_address_1_value;
assign bank_14_p0_wdata = memory_commands_bank14_p0_data_1_value;
assign bank_14_p1_en = memory_commands_blk42_c0_s3_bank14_en;
assign bank_18_p0_en = memory_commands_bank18_p0_en;
assign bank_18_p0_addr = memory_commands_bank18_p0_address_1_value;
assign bank_18_p0_wdata = memory_commands_bank18_p0_data_1_value;
assign bank_18_p1_en = memory_commands_blk42_c0_s5_bank18_en;
assign bank_22_p0_en = memory_commands_bank22_p0_en;
assign bank_22_p0_addr = memory_commands_bank22_p0_address_0_value;
assign bank_22_p0_wdata = memory_commands_bank22_p0_data_0_value;
assign bank_22_p1_en = memory_commands_bank22_p1_en;
assign bank_22_p1_addr = memory_commands_bank22_p1_address_0_value;
assign bank_26_p0_en = memory_commands_bank26_p0_en;
assign bank_26_p0_addr = memory_commands_bank26_p0_address_0_value;
assign bank_26_p0_wdata = memory_commands_bank26_p0_data_0_value;
assign bank_26_p1_en = memory_commands_blk39_c0_s2_bank26_en;
assign bank_30_p0_en = memory_commands_bank30_p0_en;
assign bank_30_p0_addr = memory_commands_bank30_p0_address_0_value;
assign bank_30_p0_wdata = memory_commands_bank30_p0_data_0_value;
assign bank_30_p1_en = memory_commands_bank30_p1_en;
assign bank_30_p1_addr = memory_commands_bank30_p1_address_0_value;
assign bank_1024_p0_en = memory_commands_bank1024_p0_en;
assign bank_1024_p0_we = memory_commands_bank1024_p0_we;
assign bank_1024_p0_addr = memory_commands_bank1024_p0_address_4_value;
assign bank_1024_p0_wdata = memory_commands_bank1024_p0_data_0_value;
assign bank_1024_p1_en = memory_commands_bank1024_p1_en;
assign bank_1024_p1_we = memory_commands_bank1024_p1_en;
assign bank_1024_p1_addr = memory_commands_bank1024_p1_address_0_value;
assign bank_1024_p1_wdata = memory_commands_bank1024_p1_data_0_value;
assign bank_1025_p0_en = memory_commands_bank1025_p0_en;
assign bank_1025_p0_we = memory_commands_bank1025_p0_we;
assign bank_1025_p0_addr = memory_commands_bank1025_p0_address_4_value;
assign bank_1025_p0_wdata = memory_commands_bank1025_p0_data_0_value;
assign bank_1025_p1_en = memory_commands_bank1025_p1_en;
assign bank_1025_p1_we = memory_commands_bank1025_p1_en;
assign bank_1025_p1_addr = memory_commands_bank1025_p1_address_0_value;
assign bank_1025_p1_wdata = memory_commands_bank1025_p1_data_0_value;
assign bank_1026_p0_en = memory_commands_bank1026_p0_en;
assign bank_1026_p0_we = memory_commands_bank1026_p0_we;
assign bank_1026_p0_addr = memory_commands_bank1026_p0_address_4_value;
assign bank_1026_p0_wdata = memory_commands_bank1026_p0_data_0_value;
assign bank_1026_p1_en = memory_commands_bank1026_p1_en;
assign bank_1026_p1_we = memory_commands_bank1026_p1_en;
assign bank_1026_p1_addr = memory_commands_bank1026_p1_address_0_value;
assign bank_1026_p1_wdata = memory_commands_bank1026_p1_data_0_value;
assign bank_1027_p0_en = memory_commands_bank1027_p0_en;
assign bank_1027_p0_we = memory_commands_bank1027_p0_we;
assign bank_1027_p0_addr = memory_commands_bank1027_p0_address_4_value;
assign bank_1027_p0_wdata = memory_commands_bank1027_p0_data_0_value;
assign bank_1027_p1_en = memory_commands_bank1027_p1_en;
assign bank_1027_p1_we = memory_commands_bank1027_p1_en;
assign bank_1027_p1_addr = memory_commands_bank1027_p1_address_0_value;
assign bank_1027_p1_wdata = memory_commands_bank1027_p1_data_0_value;
assign bank_1028_p0_en = memory_commands_bank1028_p0_en;
assign bank_1028_p0_we = memory_commands_bank1028_p0_we;
assign bank_1028_p0_addr = memory_commands_bank1028_p0_address_4_value;
assign bank_1028_p0_wdata = memory_commands_bank1028_p0_data_0_value;
assign bank_1028_p1_en = memory_commands_bank1028_p1_en;
assign bank_1028_p1_we = memory_commands_bank1028_p1_en;
assign bank_1028_p1_addr = memory_commands_bank1028_p1_address_0_value;
assign bank_1028_p1_wdata = memory_commands_bank1028_p1_data_0_value;
assign bank_1029_p0_en = memory_commands_bank1029_p0_en;
assign bank_1029_p0_we = memory_commands_bank1029_p0_we;
assign bank_1029_p0_addr = memory_commands_bank1029_p0_address_4_value;
assign bank_1029_p0_wdata = memory_commands_bank1029_p0_data_0_value;
assign bank_1029_p1_en = memory_commands_bank1029_p1_en;
assign bank_1029_p1_we = memory_commands_bank1029_p1_en;
assign bank_1029_p1_addr = memory_commands_bank1029_p1_address_0_value;
assign bank_1029_p1_wdata = memory_commands_bank1029_p1_data_0_value;
assign bank_1030_p0_en = memory_commands_bank1030_p0_en;
assign bank_1030_p0_we = memory_commands_bank1030_p0_we;
assign bank_1030_p0_addr = memory_commands_bank1030_p0_address_4_value;
assign bank_1030_p0_wdata = memory_commands_bank1030_p0_data_0_value;
assign bank_1030_p1_en = memory_commands_bank1030_p1_en;
assign bank_1030_p1_we = memory_commands_bank1030_p1_en;
assign bank_1030_p1_addr = memory_commands_bank1030_p1_address_0_value;
assign bank_1030_p1_wdata = memory_commands_bank1030_p1_data_0_value;
assign bank_1031_p0_en = memory_commands_bank1031_p0_en;
assign bank_1031_p0_we = memory_commands_bank1031_p0_we;
assign bank_1031_p0_addr = memory_commands_bank1031_p0_address_4_value;
assign bank_1031_p0_wdata = memory_commands_bank1031_p0_data_0_value;
assign bank_1031_p1_en = memory_commands_bank1031_p1_en;
assign bank_1031_p1_we = memory_commands_bank1031_p1_en;
assign bank_1031_p1_addr = memory_commands_bank1031_p1_address_0_value;
assign bank_1031_p1_wdata = memory_commands_bank1031_p1_data_0_value;
assign bank_1052_p0_en = memory_commands_bank1052_p0_en;
assign bank_1052_p0_addr = memory_commands_bank1052_p0_address_0_value;
assign bank_1052_p0_wdata = memory_commands_bank1052_p0_data_0_value;
assign bank_1052_p1_en = memory_commands_blk41_c0_s0_bank1052_en;
assign bank_1052_p1_addr = memory_commands_blk41_c0_s0_bank1052_addr;
assign bank_1053_p0_en = memory_commands_bank1053_p0_en;
assign bank_1053_p0_addr = memory_commands_bank1053_p0_address_0_value;
assign bank_1053_p0_wdata = memory_commands_bank1053_p0_data_0_value;
assign bank_1053_p1_en = memory_commands_blk41_c0_s0_bank1053_en;
assign bank_1053_p1_addr = memory_commands_blk41_c0_s0_bank1053_addr;
assign bank_1054_p0_en = memory_commands_bank1054_p0_en;
assign bank_1054_p0_addr = memory_commands_bank1054_p0_address_0_value;
assign bank_1054_p0_wdata = memory_commands_bank1054_p0_data_0_value;
assign bank_1054_p1_en = memory_commands_blk41_c0_s0_bank1054_en;
assign bank_1054_p1_addr = memory_commands_blk41_c0_s0_bank1054_addr;
assign bank_1055_p0_en = memory_commands_bank1055_p0_en;
assign bank_1055_p0_addr = memory_commands_bank1055_p0_address_0_value;
assign bank_1055_p0_wdata = memory_commands_bank1055_p0_data_0_value;
assign bank_1055_p1_en = memory_commands_blk41_c0_s0_bank1055_en;
assign bank_1055_p1_addr = memory_commands_blk41_c0_s0_bank1055_addr;
assign bank_1056_p0_en = memory_commands_bank1056_p0_en;
assign bank_1056_p0_addr = memory_commands_bank1056_p0_address_0_value;
assign bank_1056_p0_wdata = memory_commands_bank1056_p0_data_0_value;
assign bank_1056_p1_en = memory_commands_blk41_c0_s0_bank1056_en;
assign bank_1056_p1_addr = memory_commands_blk41_c0_s0_bank1056_addr;
assign bank_1057_p0_en = memory_commands_bank1057_p0_en;
assign bank_1057_p0_addr = memory_commands_bank1057_p0_address_0_value;
assign bank_1057_p0_wdata = memory_commands_bank1057_p0_data_0_value;
assign bank_1057_p1_en = memory_commands_blk41_c0_s0_bank1057_en;
assign bank_1057_p1_addr = memory_commands_blk41_c0_s0_bank1057_addr;
assign bank_1058_p0_en = memory_commands_bank1058_p0_en;
assign bank_1058_p0_addr = memory_commands_bank1058_p0_address_0_value;
assign bank_1058_p0_wdata = memory_commands_bank1058_p0_data_0_value;
assign bank_1058_p1_en = memory_commands_blk41_c0_s0_bank1058_en;
assign bank_1058_p1_addr = memory_commands_blk41_c0_s0_bank1058_addr;
assign bank_1059_p0_en = memory_commands_bank1059_p0_en;
assign bank_1059_p0_addr = memory_commands_bank1059_p0_address_0_value;
assign bank_1059_p0_wdata = memory_commands_bank1059_p0_data_0_value;
assign bank_1059_p1_en = memory_commands_blk41_c0_s0_bank1059_en;
assign bank_1059_p1_addr = memory_commands_blk41_c0_s0_bank1059_addr;
assign bank_1060_p0_en = memory_commands_bank1060_p0_en;
assign bank_1060_p0_addr = memory_commands_bank1060_p0_address_0_value;
assign bank_1060_p0_wdata = memory_commands_bank1060_p0_data_0_value;
assign bank_1060_p1_en = memory_commands_blk41_c0_s0_bank1060_en;
assign bank_1060_p1_addr = memory_commands_blk41_c0_s0_bank1060_addr;
assign bank_1061_p0_en = memory_commands_bank1061_p0_en;
assign bank_1061_p0_addr = memory_commands_bank1061_p0_address_0_value;
assign bank_1061_p0_wdata = memory_commands_bank1061_p0_data_0_value;
assign bank_1061_p1_en = memory_commands_blk41_c0_s0_bank1061_en;
assign bank_1061_p1_addr = memory_commands_blk41_c0_s0_bank1061_addr;
assign bank_1062_p0_en = memory_commands_bank1062_p0_en;
assign bank_1062_p0_addr = memory_commands_bank1062_p0_address_0_value;
assign bank_1062_p0_wdata = memory_commands_bank1062_p0_data_0_value;
assign bank_1062_p1_en = memory_commands_blk41_c0_s0_bank1062_en;
assign bank_1062_p1_addr = memory_commands_blk41_c0_s0_bank1062_addr;
assign bank_1063_p0_en = memory_commands_bank1063_p0_en;
assign bank_1063_p0_addr = memory_commands_bank1063_p0_address_0_value;
assign bank_1063_p0_wdata = memory_commands_bank1063_p0_data_0_value;
assign bank_1063_p1_en = memory_commands_blk41_c0_s0_bank1063_en;
assign bank_1063_p1_addr = memory_commands_blk41_c0_s0_bank1063_addr;
assign bank_1064_p0_en = memory_commands_bank1064_p0_en;
assign bank_1064_p0_addr = memory_commands_bank1064_p0_address_0_value;
assign bank_1064_p0_wdata = memory_commands_bank1064_p0_data_0_value;
assign bank_1064_p1_en = memory_commands_blk41_c0_s0_bank1064_en;
assign bank_1064_p1_addr = memory_commands_blk41_c0_s0_bank1064_addr;
assign bank_1065_p0_en = memory_commands_bank1065_p0_en;
assign bank_1065_p0_addr = memory_commands_bank1065_p0_address_0_value;
assign bank_1065_p0_wdata = memory_commands_bank1065_p0_data_0_value;
assign bank_1065_p1_en = memory_commands_blk41_c0_s0_bank1065_en;
assign bank_1065_p1_addr = memory_commands_blk41_c0_s0_bank1065_addr;
assign bank_1066_p0_en = memory_commands_bank1066_p0_en;
assign bank_1066_p0_addr = memory_commands_bank1066_p0_address_0_value;
assign bank_1066_p0_wdata = memory_commands_bank1066_p0_data_0_value;
assign bank_1066_p1_en = memory_commands_blk41_c0_s0_bank1066_en;
assign bank_1066_p1_addr = memory_commands_blk41_c0_s0_bank1066_addr;
assign bank_1067_p0_en = memory_commands_bank1067_p0_en;
assign bank_1067_p0_addr = memory_commands_bank1067_p0_address_0_value;
assign bank_1067_p0_wdata = memory_commands_bank1067_p0_data_0_value;
assign bank_1067_p1_en = memory_commands_blk41_c0_s0_bank1067_en;
assign bank_1067_p1_addr = memory_commands_blk41_c0_s0_bank1067_addr;
`ifndef SYNTHESIS
`ifndef SIDERIX_DISABLE_SCHEDULE_ASSERTIONS
always @(posedge clk) begin
    if (rst_n && (((((bank10_reset_p0_en) && (((bank10_reset_p0_addr) !== bank_10_p0_addr) || ((1'b1) !== memory_commands_bank10_p0_en) || ((1'b1) && (((16'd0) !== bank_10_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk27_c0_s1_bank10_en) && (((memory_commands_blk27_c0_s1_bank10_addr) !== bank_10_p0_addr) || ((1'b1) !== memory_commands_bank10_p0_en) || ((1'b1) && (((store_b27_c0_s1_payload_use_e0) !== bank_10_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((memory_commands_blk46_c0_s2_bank10_en) && (((initial_r4136_read) !== bank_10_p0_addr) || ((1'b1) !== memory_commands_bank10_p0_en) || ((1'b1) && (((store_b46_c0_s2_payload_use_e0) !== bank_10_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 10 port 0 received conflicting scheduled commands");
    if (rst_n && (((((bank14_reset_p0_en) && (((bank14_reset_p0_addr) !== bank_14_p0_addr) || ((1'b1) !== memory_commands_bank14_p0_en) || ((1'b1) && (((16'd32767) !== bank_14_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk27_c0_s3_bank14_en) && (((memory_commands_blk27_c0_s3_bank14_addr) !== bank_14_p0_addr) || ((1'b1) !== memory_commands_bank14_p0_en) || ((1'b1) && (((store_b27_c0_s3_payload_use_e0) !== bank_14_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((memory_commands_blk46_c0_s4_bank14_en) && (((initial_r4136_read) !== bank_14_p0_addr) || ((1'b1) !== memory_commands_bank14_p0_en) || ((1'b1) && (((store_b46_c0_s4_payload_use_e0) !== bank_14_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 14 port 0 received conflicting scheduled commands");
    if (rst_n && (((((bank18_reset_p0_en) && (((bank18_reset_p0_addr) !== bank_18_p0_addr) || ((1'b1) !== memory_commands_bank18_p0_en) || ((1'b1) && (((16'd32768) !== bank_18_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk27_c0_s5_bank18_en) && (((memory_commands_blk27_c0_s5_bank18_addr) !== bank_18_p0_addr) || ((1'b1) !== memory_commands_bank18_p0_en) || ((1'b1) && (((store_b27_c0_s5_payload_use_e0) !== bank_18_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((memory_commands_blk46_c0_s6_bank18_en) && (((initial_r4136_read) !== bank_18_p0_addr) || ((1'b1) !== memory_commands_bank18_p0_en) || ((1'b1) && (((store_b46_c0_s6_payload_use_e0) !== bank_18_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 18 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank22_reset_p0_en) && (((bank22_reset_p0_addr) !== bank_22_p0_addr) || ((1'b1) !== memory_commands_bank22_p0_en) || ((1'b1) && (((16'd32767) !== bank_22_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk43_c1_s1_bank22_en) && (((memory_commands_blk43_c1_s1_bank22_addr) !== bank_22_p0_addr) || ((1'b1) !== memory_commands_bank22_p0_en) || ((1'b1) && (((store_b43_c1_s1_payload_use_e1) !== bank_22_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 22 port 0 received conflicting scheduled commands");
    if (rst_n && ((((blk38_r0_live) && (blk38_commit[0])) && ((((direct_out_b38_c0_s2_use_e0_exclude_c0_s2) & 9'h1ff) !== bank_22_p1_addr) || ((1'b0) !== 1'd0) || ((1'b0) && (((16'sd0) !== 16'sd0))))) | (((blk43_r0_live) && (blk43_commit[0])) && ((((direct_out_b43_c0_s24_use_e0_exclude_c0_s24) & 9'h1ff) !== bank_22_p1_addr) || ((1'b0) !== 1'd0) || ((1'b0) && (((16'sd0) !== 16'sd0)))))))
        $fatal(1, "local-memory bank 22 port 1 received conflicting scheduled commands");
    if (rst_n && (((bank26_reset_p0_en) && (((bank26_reset_p0_addr) !== bank_26_p0_addr) || ((1'b1) !== memory_commands_bank26_p0_en) || ((1'b1) && (((16'd0) !== bank_26_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk43_c0_s38_bank26_en) && (((direct_out_b43_c0_s36_use_e0_exclude_c0_s36) !== bank_26_p0_addr) || ((1'b1) !== memory_commands_bank26_p0_en) || ((1'b1) && (((store_b43_c0_s38_payload_use_e0) !== bank_26_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 26 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank30_reset_p0_en) && (((bank30_reset_p0_addr) !== bank_30_p0_addr) || ((1'b1) !== memory_commands_bank30_p0_en) || ((1'b1) && (((16'd32768) !== bank_30_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk43_c1_s2_bank30_en) && (((memory_commands_blk43_c1_s2_bank30_addr) !== bank_30_p0_addr) || ((1'b1) !== memory_commands_bank30_p0_en) || ((1'b1) && (((store_b43_c1_s2_payload_use_e1) !== bank_30_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 30 port 0 received conflicting scheduled commands");
    if (rst_n && ((((blk39_r0_live) && (blk39_commit[0])) && ((((direct_out_b39_c0_s1_use_e0_exclude_c0_s1) & 9'h1ff) !== bank_30_p1_addr) || ((1'b0) !== 1'd0) || ((1'b0) && (((16'sd0) !== 16'sd0))))) | (((blk43_r0_live) && (blk43_commit[0])) && ((((direct_out_b43_c0_s30_use_e0_exclude_c0_s30) & 9'h1ff) !== bank_30_p1_addr) || ((1'b0) !== 1'd0) || ((1'b0) && (((16'sd0) !== 16'sd0)))))))
        $fatal(1, "local-memory bank 30 port 1 received conflicting scheduled commands");
    if (rst_n && (((((((((blk36_r0_live) && (blk36_commit[0])) && ((!(|{decode_b36_c0_s3_position[2:2], decode_b36_c0_s3_position[1:1], decode_b36_c0_s3_position[0:0]})))) && (((((direct_out_b36_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff) !== bank_1024_p0_addr) || ((1'b0) !== bank_1024_p0_we) || ((1'b0) && (((32'sd0) !== bank_1024_p0_wdata))))) | ((((blk37_r0_live) && (blk37_commit[0])) && ((!(|{decode_b37_c0_s2_position[2:2], decode_b37_c0_s2_position[1:1], decode_b37_c0_s2_position[0:0]})))) && (((((direct_out_b37_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff) !== bank_1024_p0_addr) || ((1'b0) !== bank_1024_p0_we) || ((1'b0) && (((32'sd0) !== bank_1024_p0_wdata))))))) | ((((((blk43_r0_live) && (blk43_commit[1])) && ((!(|{decode_b43_c1_s0_position[2:2], decode_b43_c1_s0_position[1:1], decode_b43_c1_s0_position[0:0]})))) && (((((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff) !== bank_1024_p0_addr) || ((1'b0) !== bank_1024_p0_we) || ((1'b0) && (((32'sd0) !== bank_1024_p0_wdata))))) | (((rr_f1_i0_bank_1024_p0_en) && ((operator0_body_p2_0_active))) && (((rr_f1_i0_bank_1024_p0_addr) !== bank_1024_p0_addr) || ((rr_f1_i0_bank_1024_p0_we) !== bank_1024_p0_we) || ((rr_f1_i0_bank_1024_p0_we) && (((rr_f1_i0_bank_1024_p0_wdata) !== bank_1024_p0_wdata) || ((rr_f1_i0_bank_1024_p0_be) !== 1'd1))))))))) | ((((((bank1024_reset_p0_en) && (((bank1024_reset_p0_addr) !== bank_1024_p0_addr) || ((1'b1) !== bank_1024_p0_we) || ((1'b1) && (((32'd0) !== bank_1024_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk43_c3_s1_bank1024_en) && (((memory_commands_blk43_c3_s1_bank1024_addr) !== bank_1024_p0_addr) || ((1'b0) !== bank_1024_p0_we) || ((1'b0) && (((0) !== bank_1024_p0_wdata))))))) | ((memory_commands_blk43_c3_s1_bank1024_program_write_en) && (((memory_commands_blk43_c3_s1_bank1024_program_write_addr) !== bank_1024_p0_addr) || ((1'b1) !== bank_1024_p0_we) || ((1'b1) && (((memory_commands_blk43_c3_s1_bank1024_program_write_data) !== bank_1024_p0_wdata) || ((1'd1) !== 1'd1)))))))))
        $fatal(1, "local-memory bank 1024 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i0_bank_1024_p1_en) && ((operator0_body_p2_0_active))) && (((rr_f1_i0_bank_1024_p1_addr) !== bank_1024_p1_addr) || ((rr_f1_i0_bank_1024_p1_we) !== bank_1024_p1_we) || ((rr_f1_i0_bank_1024_p1_we) && (((rr_f1_i0_bank_1024_p1_wdata) !== bank_1024_p1_wdata) || ((rr_f1_i0_bank_1024_p1_be) !== 1'd1))))) | ((bank1024_reset_p0_en) && (((bank1024_reset_p1_addr) !== bank_1024_p1_addr) || ((1'b1) !== bank_1024_p1_we) || ((1'b1) && (((32'd0) !== bank_1024_p1_wdata) || (('1) !== 1'd1))))))) | ((memory_commands_blk37_c2_s14_bank1024_en) && (((memory_commands_blk37_c2_s14_bank1024_addr) !== bank_1024_p1_addr) || ((1'b1) !== bank_1024_p1_we) || ((1'b1) && (((direct_out_b37_c2_s13_use_e2_exclude_c2_s13) !== bank_1024_p1_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1024 port 1 received conflicting scheduled commands");
    if (rst_n && (((((((((blk36_r0_live) && (blk36_commit[0])) && (($unsigned({decode_b36_c0_s3_position[2:2], decode_b36_c0_s3_position[1:1], decode_b36_c0_s3_position[0:0]}) == $unsigned(3'd1)))) && (((((direct_out_b36_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff) !== bank_1025_p0_addr) || ((1'b0) !== bank_1025_p0_we) || ((1'b0) && (((32'sd0) !== bank_1025_p0_wdata))))) | ((((blk37_r0_live) && (blk37_commit[0])) && (($unsigned({decode_b37_c0_s2_position[2:2], decode_b37_c0_s2_position[1:1], decode_b37_c0_s2_position[0:0]}) == $unsigned(3'd1)))) && (((((direct_out_b37_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff) !== bank_1025_p0_addr) || ((1'b0) !== bank_1025_p0_we) || ((1'b0) && (((32'sd0) !== bank_1025_p0_wdata))))))) | ((((((blk43_r0_live) && (blk43_commit[1])) && (($unsigned({decode_b43_c1_s0_position[2:2], decode_b43_c1_s0_position[1:1], decode_b43_c1_s0_position[0:0]}) == $unsigned(3'd1)))) && (((((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff) !== bank_1025_p0_addr) || ((1'b0) !== bank_1025_p0_we) || ((1'b0) && (((32'sd0) !== bank_1025_p0_wdata))))) | (((rr_f1_i0_bank_1025_p0_en) && ((operator0_body_p2_0_active))) && (((rr_f1_i0_bank_1025_p0_addr) !== bank_1025_p0_addr) || ((rr_f1_i0_bank_1025_p0_we) !== bank_1025_p0_we) || ((rr_f1_i0_bank_1025_p0_we) && (((rr_f1_i0_bank_1025_p0_wdata) !== bank_1025_p0_wdata) || ((rr_f1_i0_bank_1025_p0_be) !== 1'd1))))))))) | ((((((bank1025_reset_p0_en) && (((bank1025_reset_p0_addr) !== bank_1025_p0_addr) || ((1'b1) !== bank_1025_p0_we) || ((1'b1) && (((32'd0) !== bank_1025_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk43_c3_s1_bank1025_en) && (((memory_commands_blk43_c3_s1_bank1025_addr) !== bank_1025_p0_addr) || ((1'b0) !== bank_1025_p0_we) || ((1'b0) && (((0) !== bank_1025_p0_wdata))))))) | ((memory_commands_blk43_c3_s1_bank1025_program_write_en) && (((memory_commands_blk43_c3_s1_bank1025_program_write_addr) !== bank_1025_p0_addr) || ((1'b1) !== bank_1025_p0_we) || ((1'b1) && (((memory_commands_blk43_c3_s1_bank1025_program_write_data) !== bank_1025_p0_wdata) || ((1'd1) !== 1'd1)))))))))
        $fatal(1, "local-memory bank 1025 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i0_bank_1025_p1_en) && ((operator0_body_p2_0_active))) && (((rr_f1_i0_bank_1025_p1_addr) !== bank_1025_p1_addr) || ((rr_f1_i0_bank_1025_p1_we) !== bank_1025_p1_we) || ((rr_f1_i0_bank_1025_p1_we) && (((rr_f1_i0_bank_1025_p1_wdata) !== bank_1025_p1_wdata) || ((rr_f1_i0_bank_1025_p1_be) !== 1'd1))))) | ((bank1025_reset_p0_en) && (((bank1025_reset_p1_addr) !== bank_1025_p1_addr) || ((1'b1) !== bank_1025_p1_we) || ((1'b1) && (((32'd0) !== bank_1025_p1_wdata) || (('1) !== 1'd1))))))) | ((memory_commands_blk37_c2_s14_bank1025_en) && (((memory_commands_blk37_c2_s14_bank1025_addr) !== bank_1025_p1_addr) || ((1'b1) !== bank_1025_p1_we) || ((1'b1) && (((direct_out_b37_c2_s13_use_e2_exclude_c2_s13) !== bank_1025_p1_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1025 port 1 received conflicting scheduled commands");
    if (rst_n && (((((((((blk36_r0_live) && (blk36_commit[0])) && (($unsigned({decode_b36_c0_s3_position[2:2], decode_b36_c0_s3_position[1:1], decode_b36_c0_s3_position[0:0]}) == $unsigned(3'd2)))) && (((((direct_out_b36_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff) !== bank_1026_p0_addr) || ((1'b0) !== bank_1026_p0_we) || ((1'b0) && (((32'sd0) !== bank_1026_p0_wdata))))) | ((((blk37_r0_live) && (blk37_commit[0])) && (($unsigned({decode_b37_c0_s2_position[2:2], decode_b37_c0_s2_position[1:1], decode_b37_c0_s2_position[0:0]}) == $unsigned(3'd2)))) && (((((direct_out_b37_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff) !== bank_1026_p0_addr) || ((1'b0) !== bank_1026_p0_we) || ((1'b0) && (((32'sd0) !== bank_1026_p0_wdata))))))) | ((((((blk43_r0_live) && (blk43_commit[1])) && (($unsigned({decode_b43_c1_s0_position[2:2], decode_b43_c1_s0_position[1:1], decode_b43_c1_s0_position[0:0]}) == $unsigned(3'd2)))) && (((((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff) !== bank_1026_p0_addr) || ((1'b0) !== bank_1026_p0_we) || ((1'b0) && (((32'sd0) !== bank_1026_p0_wdata))))) | (((rr_f1_i0_bank_1026_p0_en) && ((operator0_body_p2_0_active))) && (((rr_f1_i0_bank_1026_p0_addr) !== bank_1026_p0_addr) || ((rr_f1_i0_bank_1026_p0_we) !== bank_1026_p0_we) || ((rr_f1_i0_bank_1026_p0_we) && (((rr_f1_i0_bank_1026_p0_wdata) !== bank_1026_p0_wdata) || ((rr_f1_i0_bank_1026_p0_be) !== 1'd1))))))))) | ((((((bank1026_reset_p0_en) && (((bank1026_reset_p0_addr) !== bank_1026_p0_addr) || ((1'b1) !== bank_1026_p0_we) || ((1'b1) && (((32'd0) !== bank_1026_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk43_c3_s1_bank1026_en) && (((memory_commands_blk43_c3_s1_bank1026_addr) !== bank_1026_p0_addr) || ((1'b0) !== bank_1026_p0_we) || ((1'b0) && (((0) !== bank_1026_p0_wdata))))))) | ((memory_commands_blk43_c3_s1_bank1026_program_write_en) && (((memory_commands_blk43_c3_s1_bank1026_program_write_addr) !== bank_1026_p0_addr) || ((1'b1) !== bank_1026_p0_we) || ((1'b1) && (((memory_commands_blk43_c3_s1_bank1026_program_write_data) !== bank_1026_p0_wdata) || ((1'd1) !== 1'd1)))))))))
        $fatal(1, "local-memory bank 1026 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i0_bank_1026_p1_en) && ((operator0_body_p2_0_active))) && (((rr_f1_i0_bank_1026_p1_addr) !== bank_1026_p1_addr) || ((rr_f1_i0_bank_1026_p1_we) !== bank_1026_p1_we) || ((rr_f1_i0_bank_1026_p1_we) && (((rr_f1_i0_bank_1026_p1_wdata) !== bank_1026_p1_wdata) || ((rr_f1_i0_bank_1026_p1_be) !== 1'd1))))) | ((bank1026_reset_p0_en) && (((bank1026_reset_p1_addr) !== bank_1026_p1_addr) || ((1'b1) !== bank_1026_p1_we) || ((1'b1) && (((32'd0) !== bank_1026_p1_wdata) || (('1) !== 1'd1))))))) | ((memory_commands_blk37_c2_s14_bank1026_en) && (((memory_commands_blk37_c2_s14_bank1026_addr) !== bank_1026_p1_addr) || ((1'b1) !== bank_1026_p1_we) || ((1'b1) && (((direct_out_b37_c2_s13_use_e2_exclude_c2_s13) !== bank_1026_p1_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1026 port 1 received conflicting scheduled commands");
    if (rst_n && (((((((((blk36_r0_live) && (blk36_commit[0])) && (($unsigned({decode_b36_c0_s3_position[2:2], decode_b36_c0_s3_position[1:1], decode_b36_c0_s3_position[0:0]}) == $unsigned(3'd3)))) && (((((direct_out_b36_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff) !== bank_1027_p0_addr) || ((1'b0) !== bank_1027_p0_we) || ((1'b0) && (((32'sd0) !== bank_1027_p0_wdata))))) | ((((blk37_r0_live) && (blk37_commit[0])) && (($unsigned({decode_b37_c0_s2_position[2:2], decode_b37_c0_s2_position[1:1], decode_b37_c0_s2_position[0:0]}) == $unsigned(3'd3)))) && (((((direct_out_b37_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff) !== bank_1027_p0_addr) || ((1'b0) !== bank_1027_p0_we) || ((1'b0) && (((32'sd0) !== bank_1027_p0_wdata))))))) | ((((((blk43_r0_live) && (blk43_commit[1])) && (($unsigned({decode_b43_c1_s0_position[2:2], decode_b43_c1_s0_position[1:1], decode_b43_c1_s0_position[0:0]}) == $unsigned(3'd3)))) && (((((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff) !== bank_1027_p0_addr) || ((1'b0) !== bank_1027_p0_we) || ((1'b0) && (((32'sd0) !== bank_1027_p0_wdata))))) | (((rr_f1_i0_bank_1027_p0_en) && ((operator0_body_p2_0_active))) && (((rr_f1_i0_bank_1027_p0_addr) !== bank_1027_p0_addr) || ((rr_f1_i0_bank_1027_p0_we) !== bank_1027_p0_we) || ((rr_f1_i0_bank_1027_p0_we) && (((rr_f1_i0_bank_1027_p0_wdata) !== bank_1027_p0_wdata) || ((rr_f1_i0_bank_1027_p0_be) !== 1'd1))))))))) | ((((((bank1027_reset_p0_en) && (((bank1027_reset_p0_addr) !== bank_1027_p0_addr) || ((1'b1) !== bank_1027_p0_we) || ((1'b1) && (((32'd0) !== bank_1027_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk43_c3_s1_bank1027_en) && (((memory_commands_blk43_c3_s1_bank1027_addr) !== bank_1027_p0_addr) || ((1'b0) !== bank_1027_p0_we) || ((1'b0) && (((0) !== bank_1027_p0_wdata))))))) | ((memory_commands_blk43_c3_s1_bank1027_program_write_en) && (((memory_commands_blk43_c3_s1_bank1027_program_write_addr) !== bank_1027_p0_addr) || ((1'b1) !== bank_1027_p0_we) || ((1'b1) && (((memory_commands_blk43_c3_s1_bank1027_program_write_data) !== bank_1027_p0_wdata) || ((1'd1) !== 1'd1)))))))))
        $fatal(1, "local-memory bank 1027 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i0_bank_1027_p1_en) && ((operator0_body_p2_0_active))) && (((rr_f1_i0_bank_1027_p1_addr) !== bank_1027_p1_addr) || ((rr_f1_i0_bank_1027_p1_we) !== bank_1027_p1_we) || ((rr_f1_i0_bank_1027_p1_we) && (((rr_f1_i0_bank_1027_p1_wdata) !== bank_1027_p1_wdata) || ((rr_f1_i0_bank_1027_p1_be) !== 1'd1))))) | ((bank1027_reset_p0_en) && (((bank1027_reset_p1_addr) !== bank_1027_p1_addr) || ((1'b1) !== bank_1027_p1_we) || ((1'b1) && (((32'd0) !== bank_1027_p1_wdata) || (('1) !== 1'd1))))))) | ((memory_commands_blk37_c2_s14_bank1027_en) && (((memory_commands_blk37_c2_s14_bank1027_addr) !== bank_1027_p1_addr) || ((1'b1) !== bank_1027_p1_we) || ((1'b1) && (((direct_out_b37_c2_s13_use_e2_exclude_c2_s13) !== bank_1027_p1_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1027 port 1 received conflicting scheduled commands");
    if (rst_n && (((((((((blk36_r0_live) && (blk36_commit[0])) && (($unsigned({decode_b36_c0_s3_position[2:2], decode_b36_c0_s3_position[1:1], decode_b36_c0_s3_position[0:0]}) == $unsigned(3'd4)))) && (((((direct_out_b36_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff) !== bank_1028_p0_addr) || ((1'b0) !== bank_1028_p0_we) || ((1'b0) && (((32'sd0) !== bank_1028_p0_wdata))))) | ((((blk37_r0_live) && (blk37_commit[0])) && (($unsigned({decode_b37_c0_s2_position[2:2], decode_b37_c0_s2_position[1:1], decode_b37_c0_s2_position[0:0]}) == $unsigned(3'd4)))) && (((((direct_out_b37_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff) !== bank_1028_p0_addr) || ((1'b0) !== bank_1028_p0_we) || ((1'b0) && (((32'sd0) !== bank_1028_p0_wdata))))))) | ((((((blk43_r0_live) && (blk43_commit[1])) && (($unsigned({decode_b43_c1_s0_position[2:2], decode_b43_c1_s0_position[1:1], decode_b43_c1_s0_position[0:0]}) == $unsigned(3'd4)))) && (((((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff) !== bank_1028_p0_addr) || ((1'b0) !== bank_1028_p0_we) || ((1'b0) && (((32'sd0) !== bank_1028_p0_wdata))))) | (((rr_f1_i0_bank_1028_p0_en) && ((operator0_body_p2_0_active))) && (((rr_f1_i0_bank_1028_p0_addr) !== bank_1028_p0_addr) || ((rr_f1_i0_bank_1028_p0_we) !== bank_1028_p0_we) || ((rr_f1_i0_bank_1028_p0_we) && (((rr_f1_i0_bank_1028_p0_wdata) !== bank_1028_p0_wdata) || ((rr_f1_i0_bank_1028_p0_be) !== 1'd1))))))))) | ((((((bank1028_reset_p0_en) && (((bank1028_reset_p0_addr) !== bank_1028_p0_addr) || ((1'b1) !== bank_1028_p0_we) || ((1'b1) && (((32'd0) !== bank_1028_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk43_c3_s1_bank1028_en) && (((memory_commands_blk43_c3_s1_bank1028_addr) !== bank_1028_p0_addr) || ((1'b0) !== bank_1028_p0_we) || ((1'b0) && (((0) !== bank_1028_p0_wdata))))))) | ((memory_commands_blk43_c3_s1_bank1028_program_write_en) && (((memory_commands_blk43_c3_s1_bank1028_program_write_addr) !== bank_1028_p0_addr) || ((1'b1) !== bank_1028_p0_we) || ((1'b1) && (((memory_commands_blk43_c3_s1_bank1028_program_write_data) !== bank_1028_p0_wdata) || ((1'd1) !== 1'd1)))))))))
        $fatal(1, "local-memory bank 1028 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i0_bank_1028_p1_en) && ((operator0_body_p2_0_active))) && (((rr_f1_i0_bank_1028_p1_addr) !== bank_1028_p1_addr) || ((rr_f1_i0_bank_1028_p1_we) !== bank_1028_p1_we) || ((rr_f1_i0_bank_1028_p1_we) && (((rr_f1_i0_bank_1028_p1_wdata) !== bank_1028_p1_wdata) || ((rr_f1_i0_bank_1028_p1_be) !== 1'd1))))) | ((bank1028_reset_p0_en) && (((bank1028_reset_p1_addr) !== bank_1028_p1_addr) || ((1'b1) !== bank_1028_p1_we) || ((1'b1) && (((32'd0) !== bank_1028_p1_wdata) || (('1) !== 1'd1))))))) | ((memory_commands_blk37_c2_s14_bank1028_en) && (((memory_commands_blk37_c2_s14_bank1028_addr) !== bank_1028_p1_addr) || ((1'b1) !== bank_1028_p1_we) || ((1'b1) && (((direct_out_b37_c2_s13_use_e2_exclude_c2_s13) !== bank_1028_p1_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1028 port 1 received conflicting scheduled commands");
    if (rst_n && (((((((((blk36_r0_live) && (blk36_commit[0])) && (($unsigned({decode_b36_c0_s3_position[2:2], decode_b36_c0_s3_position[1:1], decode_b36_c0_s3_position[0:0]}) == $unsigned(3'd5)))) && (((((direct_out_b36_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff) !== bank_1029_p0_addr) || ((1'b0) !== bank_1029_p0_we) || ((1'b0) && (((32'sd0) !== bank_1029_p0_wdata))))) | ((((blk37_r0_live) && (blk37_commit[0])) && (($unsigned({decode_b37_c0_s2_position[2:2], decode_b37_c0_s2_position[1:1], decode_b37_c0_s2_position[0:0]}) == $unsigned(3'd5)))) && (((((direct_out_b37_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff) !== bank_1029_p0_addr) || ((1'b0) !== bank_1029_p0_we) || ((1'b0) && (((32'sd0) !== bank_1029_p0_wdata))))))) | ((((((blk43_r0_live) && (blk43_commit[1])) && (($unsigned({decode_b43_c1_s0_position[2:2], decode_b43_c1_s0_position[1:1], decode_b43_c1_s0_position[0:0]}) == $unsigned(3'd5)))) && (((((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff) !== bank_1029_p0_addr) || ((1'b0) !== bank_1029_p0_we) || ((1'b0) && (((32'sd0) !== bank_1029_p0_wdata))))) | (((rr_f1_i0_bank_1029_p0_en) && ((operator0_body_p2_0_active))) && (((rr_f1_i0_bank_1029_p0_addr) !== bank_1029_p0_addr) || ((rr_f1_i0_bank_1029_p0_we) !== bank_1029_p0_we) || ((rr_f1_i0_bank_1029_p0_we) && (((rr_f1_i0_bank_1029_p0_wdata) !== bank_1029_p0_wdata) || ((rr_f1_i0_bank_1029_p0_be) !== 1'd1))))))))) | ((((((bank1029_reset_p0_en) && (((bank1029_reset_p0_addr) !== bank_1029_p0_addr) || ((1'b1) !== bank_1029_p0_we) || ((1'b1) && (((32'd0) !== bank_1029_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk43_c3_s1_bank1029_en) && (((memory_commands_blk43_c3_s1_bank1029_addr) !== bank_1029_p0_addr) || ((1'b0) !== bank_1029_p0_we) || ((1'b0) && (((0) !== bank_1029_p0_wdata))))))) | ((memory_commands_blk43_c3_s1_bank1029_program_write_en) && (((memory_commands_blk43_c3_s1_bank1029_program_write_addr) !== bank_1029_p0_addr) || ((1'b1) !== bank_1029_p0_we) || ((1'b1) && (((memory_commands_blk43_c3_s1_bank1029_program_write_data) !== bank_1029_p0_wdata) || ((1'd1) !== 1'd1)))))))))
        $fatal(1, "local-memory bank 1029 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i0_bank_1029_p1_en) && ((operator0_body_p2_0_active))) && (((rr_f1_i0_bank_1029_p1_addr) !== bank_1029_p1_addr) || ((rr_f1_i0_bank_1029_p1_we) !== bank_1029_p1_we) || ((rr_f1_i0_bank_1029_p1_we) && (((rr_f1_i0_bank_1029_p1_wdata) !== bank_1029_p1_wdata) || ((rr_f1_i0_bank_1029_p1_be) !== 1'd1))))) | ((bank1029_reset_p0_en) && (((bank1029_reset_p1_addr) !== bank_1029_p1_addr) || ((1'b1) !== bank_1029_p1_we) || ((1'b1) && (((32'd0) !== bank_1029_p1_wdata) || (('1) !== 1'd1))))))) | ((memory_commands_blk37_c2_s14_bank1029_en) && (((memory_commands_blk37_c2_s14_bank1029_addr) !== bank_1029_p1_addr) || ((1'b1) !== bank_1029_p1_we) || ((1'b1) && (((direct_out_b37_c2_s13_use_e2_exclude_c2_s13) !== bank_1029_p1_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1029 port 1 received conflicting scheduled commands");
    if (rst_n && (((((((((blk36_r0_live) && (blk36_commit[0])) && (($unsigned({decode_b36_c0_s3_position[2:2], decode_b36_c0_s3_position[1:1], decode_b36_c0_s3_position[0:0]}) == $unsigned(3'd6)))) && (((((direct_out_b36_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff) !== bank_1030_p0_addr) || ((1'b0) !== bank_1030_p0_we) || ((1'b0) && (((32'sd0) !== bank_1030_p0_wdata))))) | ((((blk37_r0_live) && (blk37_commit[0])) && (($unsigned({decode_b37_c0_s2_position[2:2], decode_b37_c0_s2_position[1:1], decode_b37_c0_s2_position[0:0]}) == $unsigned(3'd6)))) && (((((direct_out_b37_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff) !== bank_1030_p0_addr) || ((1'b0) !== bank_1030_p0_we) || ((1'b0) && (((32'sd0) !== bank_1030_p0_wdata))))))) | ((((((blk43_r0_live) && (blk43_commit[1])) && (($unsigned({decode_b43_c1_s0_position[2:2], decode_b43_c1_s0_position[1:1], decode_b43_c1_s0_position[0:0]}) == $unsigned(3'd6)))) && (((((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff) !== bank_1030_p0_addr) || ((1'b0) !== bank_1030_p0_we) || ((1'b0) && (((32'sd0) !== bank_1030_p0_wdata))))) | (((rr_f1_i0_bank_1030_p0_en) && ((operator0_body_p2_0_active))) && (((rr_f1_i0_bank_1030_p0_addr) !== bank_1030_p0_addr) || ((rr_f1_i0_bank_1030_p0_we) !== bank_1030_p0_we) || ((rr_f1_i0_bank_1030_p0_we) && (((rr_f1_i0_bank_1030_p0_wdata) !== bank_1030_p0_wdata) || ((rr_f1_i0_bank_1030_p0_be) !== 1'd1))))))))) | ((((((bank1030_reset_p0_en) && (((bank1030_reset_p0_addr) !== bank_1030_p0_addr) || ((1'b1) !== bank_1030_p0_we) || ((1'b1) && (((32'd0) !== bank_1030_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk43_c3_s1_bank1030_en) && (((memory_commands_blk43_c3_s1_bank1030_addr) !== bank_1030_p0_addr) || ((1'b0) !== bank_1030_p0_we) || ((1'b0) && (((0) !== bank_1030_p0_wdata))))))) | ((memory_commands_blk43_c3_s1_bank1030_program_write_en) && (((memory_commands_blk43_c3_s1_bank1030_program_write_addr) !== bank_1030_p0_addr) || ((1'b1) !== bank_1030_p0_we) || ((1'b1) && (((memory_commands_blk43_c3_s1_bank1030_program_write_data) !== bank_1030_p0_wdata) || ((1'd1) !== 1'd1)))))))))
        $fatal(1, "local-memory bank 1030 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i0_bank_1030_p1_en) && ((operator0_body_p2_0_active))) && (((rr_f1_i0_bank_1030_p1_addr) !== bank_1030_p1_addr) || ((rr_f1_i0_bank_1030_p1_we) !== bank_1030_p1_we) || ((rr_f1_i0_bank_1030_p1_we) && (((rr_f1_i0_bank_1030_p1_wdata) !== bank_1030_p1_wdata) || ((rr_f1_i0_bank_1030_p1_be) !== 1'd1))))) | ((bank1030_reset_p0_en) && (((bank1030_reset_p1_addr) !== bank_1030_p1_addr) || ((1'b1) !== bank_1030_p1_we) || ((1'b1) && (((32'd0) !== bank_1030_p1_wdata) || (('1) !== 1'd1))))))) | ((memory_commands_blk37_c2_s14_bank1030_en) && (((memory_commands_blk37_c2_s14_bank1030_addr) !== bank_1030_p1_addr) || ((1'b1) !== bank_1030_p1_we) || ((1'b1) && (((direct_out_b37_c2_s13_use_e2_exclude_c2_s13) !== bank_1030_p1_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1030 port 1 received conflicting scheduled commands");
    if (rst_n && (((((((((blk36_r0_live) && (blk36_commit[0])) && (($unsigned({decode_b36_c0_s3_position[2:2], decode_b36_c0_s3_position[1:1], decode_b36_c0_s3_position[0:0]}) == $unsigned(3'd7)))) && (((((direct_out_b36_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff) !== bank_1031_p0_addr) || ((1'b0) !== bank_1031_p0_we) || ((1'b0) && (((32'sd0) !== bank_1031_p0_wdata))))) | ((((blk37_r0_live) && (blk37_commit[0])) && (($unsigned({decode_b37_c0_s2_position[2:2], decode_b37_c0_s2_position[1:1], decode_b37_c0_s2_position[0:0]}) == $unsigned(3'd7)))) && (((((direct_out_b37_c0_s1_use_e0_exclude_c0_s1 >> 3)) & 11'h7ff) !== bank_1031_p0_addr) || ((1'b0) !== bank_1031_p0_we) || ((1'b0) && (((32'sd0) !== bank_1031_p0_wdata))))))) | ((((((blk43_r0_live) && (blk43_commit[1])) && (($unsigned({decode_b43_c1_s0_position[2:2], decode_b43_c1_s0_position[1:1], decode_b43_c1_s0_position[0:0]}) == $unsigned(3'd7)))) && (((((lreg_b43_c0_s23_23 >> 3)) & 11'h7ff) !== bank_1031_p0_addr) || ((1'b0) !== bank_1031_p0_we) || ((1'b0) && (((32'sd0) !== bank_1031_p0_wdata))))) | (((rr_f1_i0_bank_1031_p0_en) && ((operator0_body_p2_0_active))) && (((rr_f1_i0_bank_1031_p0_addr) !== bank_1031_p0_addr) || ((rr_f1_i0_bank_1031_p0_we) !== bank_1031_p0_we) || ((rr_f1_i0_bank_1031_p0_we) && (((rr_f1_i0_bank_1031_p0_wdata) !== bank_1031_p0_wdata) || ((rr_f1_i0_bank_1031_p0_be) !== 1'd1))))))))) | ((((((bank1031_reset_p0_en) && (((bank1031_reset_p0_addr) !== bank_1031_p0_addr) || ((1'b1) !== bank_1031_p0_we) || ((1'b1) && (((32'd0) !== bank_1031_p0_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk43_c3_s1_bank1031_en) && (((memory_commands_blk43_c3_s1_bank1031_addr) !== bank_1031_p0_addr) || ((1'b0) !== bank_1031_p0_we) || ((1'b0) && (((0) !== bank_1031_p0_wdata))))))) | ((memory_commands_blk43_c3_s1_bank1031_program_write_en) && (((memory_commands_blk43_c3_s1_bank1031_program_write_addr) !== bank_1031_p0_addr) || ((1'b1) !== bank_1031_p0_we) || ((1'b1) && (((memory_commands_blk43_c3_s1_bank1031_program_write_data) !== bank_1031_p0_wdata) || ((1'd1) !== 1'd1)))))))))
        $fatal(1, "local-memory bank 1031 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i0_bank_1031_p1_en) && ((operator0_body_p2_0_active))) && (((rr_f1_i0_bank_1031_p1_addr) !== bank_1031_p1_addr) || ((rr_f1_i0_bank_1031_p1_we) !== bank_1031_p1_we) || ((rr_f1_i0_bank_1031_p1_we) && (((rr_f1_i0_bank_1031_p1_wdata) !== bank_1031_p1_wdata) || ((rr_f1_i0_bank_1031_p1_be) !== 1'd1))))) | ((bank1031_reset_p0_en) && (((bank1031_reset_p1_addr) !== bank_1031_p1_addr) || ((1'b1) !== bank_1031_p1_we) || ((1'b1) && (((32'd0) !== bank_1031_p1_wdata) || (('1) !== 1'd1))))))) | ((memory_commands_blk37_c2_s14_bank1031_en) && (((memory_commands_blk37_c2_s14_bank1031_addr) !== bank_1031_p1_addr) || ((1'b1) !== bank_1031_p1_we) || ((1'b1) && (((direct_out_b37_c2_s13_use_e2_exclude_c2_s13) !== bank_1031_p1_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1031 port 1 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i1_bank_1052_p0_en) && ((operator1_body_p2_0_active))) && (((rr_f1_i1_bank_1052_p0_addr) !== bank_1052_p0_addr) || ((rr_f1_i1_bank_1052_p0_we) !== memory_commands_bank1052_p0_en) || ((rr_f1_i1_bank_1052_p0_we) && (((rr_f1_i1_bank_1052_p0_wdata) !== bank_1052_p0_wdata) || ((rr_f1_i1_bank_1052_p0_be) !== 1'd1))))) | (((rr_f1_i2_bank_1052_p0_en) && ((operator2_body_operator2_event0_s0))) && (((rr_f1_i2_bank_1052_p0_addr) !== bank_1052_p0_addr) || ((rr_f1_i2_bank_1052_p0_we) !== memory_commands_bank1052_p0_en) || ((rr_f1_i2_bank_1052_p0_we) && (((rr_f1_i2_bank_1052_p0_wdata) !== bank_1052_p0_wdata) || ((rr_f1_i2_bank_1052_p0_be) !== 1'd1))))))) | ((memory_commands_blk46_c0_s0_bank1052_en) && (((memory_commands_blk46_c0_s0_bank1052_addr) !== bank_1052_p0_addr) || ((1'b1) !== memory_commands_bank1052_p0_en) || ((1'b1) && (((mem_store_b46_c0_s0_wdata) !== bank_1052_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1052 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i1_bank_1053_p0_en) && ((operator1_body_p2_0_active))) && (((rr_f1_i1_bank_1053_p0_addr) !== bank_1053_p0_addr) || ((rr_f1_i1_bank_1053_p0_we) !== memory_commands_bank1053_p0_en) || ((rr_f1_i1_bank_1053_p0_we) && (((rr_f1_i1_bank_1053_p0_wdata) !== bank_1053_p0_wdata) || ((rr_f1_i1_bank_1053_p0_be) !== 1'd1))))) | (((rr_f1_i2_bank_1053_p0_en) && ((operator2_body_operator2_event0_s0))) && (((rr_f1_i2_bank_1053_p0_addr) !== bank_1053_p0_addr) || ((rr_f1_i2_bank_1053_p0_we) !== memory_commands_bank1053_p0_en) || ((rr_f1_i2_bank_1053_p0_we) && (((rr_f1_i2_bank_1053_p0_wdata) !== bank_1053_p0_wdata) || ((rr_f1_i2_bank_1053_p0_be) !== 1'd1))))))) | ((memory_commands_blk46_c0_s0_bank1053_en) && (((memory_commands_blk46_c0_s0_bank1053_addr) !== bank_1053_p0_addr) || ((1'b1) !== memory_commands_bank1053_p0_en) || ((1'b1) && (((mem_store_b46_c0_s0_wdata) !== bank_1053_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1053 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i1_bank_1054_p0_en) && ((operator1_body_p2_0_active))) && (((rr_f1_i1_bank_1054_p0_addr) !== bank_1054_p0_addr) || ((rr_f1_i1_bank_1054_p0_we) !== memory_commands_bank1054_p0_en) || ((rr_f1_i1_bank_1054_p0_we) && (((rr_f1_i1_bank_1054_p0_wdata) !== bank_1054_p0_wdata) || ((rr_f1_i1_bank_1054_p0_be) !== 1'd1))))) | (((rr_f1_i2_bank_1054_p0_en) && ((operator2_body_operator2_event0_s0))) && (((rr_f1_i2_bank_1054_p0_addr) !== bank_1054_p0_addr) || ((rr_f1_i2_bank_1054_p0_we) !== memory_commands_bank1054_p0_en) || ((rr_f1_i2_bank_1054_p0_we) && (((rr_f1_i2_bank_1054_p0_wdata) !== bank_1054_p0_wdata) || ((rr_f1_i2_bank_1054_p0_be) !== 1'd1))))))) | ((memory_commands_blk46_c0_s0_bank1054_en) && (((memory_commands_blk46_c0_s0_bank1054_addr) !== bank_1054_p0_addr) || ((1'b1) !== memory_commands_bank1054_p0_en) || ((1'b1) && (((mem_store_b46_c0_s0_wdata) !== bank_1054_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1054 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i1_bank_1055_p0_en) && ((operator1_body_p2_0_active))) && (((rr_f1_i1_bank_1055_p0_addr) !== bank_1055_p0_addr) || ((rr_f1_i1_bank_1055_p0_we) !== memory_commands_bank1055_p0_en) || ((rr_f1_i1_bank_1055_p0_we) && (((rr_f1_i1_bank_1055_p0_wdata) !== bank_1055_p0_wdata) || ((rr_f1_i1_bank_1055_p0_be) !== 1'd1))))) | (((rr_f1_i2_bank_1055_p0_en) && ((operator2_body_operator2_event0_s0))) && (((rr_f1_i2_bank_1055_p0_addr) !== bank_1055_p0_addr) || ((rr_f1_i2_bank_1055_p0_we) !== memory_commands_bank1055_p0_en) || ((rr_f1_i2_bank_1055_p0_we) && (((rr_f1_i2_bank_1055_p0_wdata) !== bank_1055_p0_wdata) || ((rr_f1_i2_bank_1055_p0_be) !== 1'd1))))))) | ((memory_commands_blk46_c0_s0_bank1055_en) && (((memory_commands_blk46_c0_s0_bank1055_addr) !== bank_1055_p0_addr) || ((1'b1) !== memory_commands_bank1055_p0_en) || ((1'b1) && (((mem_store_b46_c0_s0_wdata) !== bank_1055_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1055 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i1_bank_1056_p0_en) && ((operator1_body_p2_0_active))) && (((rr_f1_i1_bank_1056_p0_addr) !== bank_1056_p0_addr) || ((rr_f1_i1_bank_1056_p0_we) !== memory_commands_bank1056_p0_en) || ((rr_f1_i1_bank_1056_p0_we) && (((rr_f1_i1_bank_1056_p0_wdata) !== bank_1056_p0_wdata) || ((rr_f1_i1_bank_1056_p0_be) !== 1'd1))))) | (((rr_f1_i2_bank_1056_p0_en) && ((operator2_body_operator2_event0_s0))) && (((rr_f1_i2_bank_1056_p0_addr) !== bank_1056_p0_addr) || ((rr_f1_i2_bank_1056_p0_we) !== memory_commands_bank1056_p0_en) || ((rr_f1_i2_bank_1056_p0_we) && (((rr_f1_i2_bank_1056_p0_wdata) !== bank_1056_p0_wdata) || ((rr_f1_i2_bank_1056_p0_be) !== 1'd1))))))) | ((memory_commands_blk46_c0_s0_bank1056_en) && (((memory_commands_blk46_c0_s0_bank1056_addr) !== bank_1056_p0_addr) || ((1'b1) !== memory_commands_bank1056_p0_en) || ((1'b1) && (((mem_store_b46_c0_s0_wdata) !== bank_1056_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1056 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i1_bank_1057_p0_en) && ((operator1_body_p2_0_active))) && (((rr_f1_i1_bank_1057_p0_addr) !== bank_1057_p0_addr) || ((rr_f1_i1_bank_1057_p0_we) !== memory_commands_bank1057_p0_en) || ((rr_f1_i1_bank_1057_p0_we) && (((rr_f1_i1_bank_1057_p0_wdata) !== bank_1057_p0_wdata) || ((rr_f1_i1_bank_1057_p0_be) !== 1'd1))))) | (((rr_f1_i2_bank_1057_p0_en) && ((operator2_body_operator2_event0_s0))) && (((rr_f1_i2_bank_1057_p0_addr) !== bank_1057_p0_addr) || ((rr_f1_i2_bank_1057_p0_we) !== memory_commands_bank1057_p0_en) || ((rr_f1_i2_bank_1057_p0_we) && (((rr_f1_i2_bank_1057_p0_wdata) !== bank_1057_p0_wdata) || ((rr_f1_i2_bank_1057_p0_be) !== 1'd1))))))) | ((memory_commands_blk46_c0_s0_bank1057_en) && (((memory_commands_blk46_c0_s0_bank1057_addr) !== bank_1057_p0_addr) || ((1'b1) !== memory_commands_bank1057_p0_en) || ((1'b1) && (((mem_store_b46_c0_s0_wdata) !== bank_1057_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1057 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i1_bank_1058_p0_en) && ((operator1_body_p2_0_active))) && (((rr_f1_i1_bank_1058_p0_addr) !== bank_1058_p0_addr) || ((rr_f1_i1_bank_1058_p0_we) !== memory_commands_bank1058_p0_en) || ((rr_f1_i1_bank_1058_p0_we) && (((rr_f1_i1_bank_1058_p0_wdata) !== bank_1058_p0_wdata) || ((rr_f1_i1_bank_1058_p0_be) !== 1'd1))))) | (((rr_f1_i2_bank_1058_p0_en) && ((operator2_body_operator2_event0_s0))) && (((rr_f1_i2_bank_1058_p0_addr) !== bank_1058_p0_addr) || ((rr_f1_i2_bank_1058_p0_we) !== memory_commands_bank1058_p0_en) || ((rr_f1_i2_bank_1058_p0_we) && (((rr_f1_i2_bank_1058_p0_wdata) !== bank_1058_p0_wdata) || ((rr_f1_i2_bank_1058_p0_be) !== 1'd1))))))) | ((memory_commands_blk46_c0_s0_bank1058_en) && (((memory_commands_blk46_c0_s0_bank1058_addr) !== bank_1058_p0_addr) || ((1'b1) !== memory_commands_bank1058_p0_en) || ((1'b1) && (((mem_store_b46_c0_s0_wdata) !== bank_1058_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1058 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i1_bank_1059_p0_en) && ((operator1_body_p2_0_active))) && (((rr_f1_i1_bank_1059_p0_addr) !== bank_1059_p0_addr) || ((rr_f1_i1_bank_1059_p0_we) !== memory_commands_bank1059_p0_en) || ((rr_f1_i1_bank_1059_p0_we) && (((rr_f1_i1_bank_1059_p0_wdata) !== bank_1059_p0_wdata) || ((rr_f1_i1_bank_1059_p0_be) !== 1'd1))))) | (((rr_f1_i2_bank_1059_p0_en) && ((operator2_body_operator2_event0_s0))) && (((rr_f1_i2_bank_1059_p0_addr) !== bank_1059_p0_addr) || ((rr_f1_i2_bank_1059_p0_we) !== memory_commands_bank1059_p0_en) || ((rr_f1_i2_bank_1059_p0_we) && (((rr_f1_i2_bank_1059_p0_wdata) !== bank_1059_p0_wdata) || ((rr_f1_i2_bank_1059_p0_be) !== 1'd1))))))) | ((memory_commands_blk46_c0_s0_bank1059_en) && (((memory_commands_blk46_c0_s0_bank1059_addr) !== bank_1059_p0_addr) || ((1'b1) !== memory_commands_bank1059_p0_en) || ((1'b1) && (((mem_store_b46_c0_s0_wdata) !== bank_1059_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1059 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i1_bank_1060_p0_en) && ((operator1_body_p2_0_active))) && (((rr_f1_i1_bank_1060_p0_addr) !== bank_1060_p0_addr) || ((rr_f1_i1_bank_1060_p0_we) !== memory_commands_bank1060_p0_en) || ((rr_f1_i1_bank_1060_p0_we) && (((rr_f1_i1_bank_1060_p0_wdata) !== bank_1060_p0_wdata) || ((rr_f1_i1_bank_1060_p0_be) !== 1'd1))))) | (((rr_f1_i2_bank_1060_p0_en) && ((operator2_body_operator2_event0_s0))) && (((rr_f1_i2_bank_1060_p0_addr) !== bank_1060_p0_addr) || ((rr_f1_i2_bank_1060_p0_we) !== memory_commands_bank1060_p0_en) || ((rr_f1_i2_bank_1060_p0_we) && (((rr_f1_i2_bank_1060_p0_wdata) !== bank_1060_p0_wdata) || ((rr_f1_i2_bank_1060_p0_be) !== 1'd1))))))) | ((memory_commands_blk46_c0_s0_bank1060_en) && (((memory_commands_blk46_c0_s0_bank1060_addr) !== bank_1060_p0_addr) || ((1'b1) !== memory_commands_bank1060_p0_en) || ((1'b1) && (((mem_store_b46_c0_s0_wdata) !== bank_1060_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1060 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i1_bank_1061_p0_en) && ((operator1_body_p2_0_active))) && (((rr_f1_i1_bank_1061_p0_addr) !== bank_1061_p0_addr) || ((rr_f1_i1_bank_1061_p0_we) !== memory_commands_bank1061_p0_en) || ((rr_f1_i1_bank_1061_p0_we) && (((rr_f1_i1_bank_1061_p0_wdata) !== bank_1061_p0_wdata) || ((rr_f1_i1_bank_1061_p0_be) !== 1'd1))))) | (((rr_f1_i2_bank_1061_p0_en) && ((operator2_body_operator2_event0_s0))) && (((rr_f1_i2_bank_1061_p0_addr) !== bank_1061_p0_addr) || ((rr_f1_i2_bank_1061_p0_we) !== memory_commands_bank1061_p0_en) || ((rr_f1_i2_bank_1061_p0_we) && (((rr_f1_i2_bank_1061_p0_wdata) !== bank_1061_p0_wdata) || ((rr_f1_i2_bank_1061_p0_be) !== 1'd1))))))) | ((memory_commands_blk46_c0_s0_bank1061_en) && (((memory_commands_blk46_c0_s0_bank1061_addr) !== bank_1061_p0_addr) || ((1'b1) !== memory_commands_bank1061_p0_en) || ((1'b1) && (((mem_store_b46_c0_s0_wdata) !== bank_1061_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1061 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i1_bank_1062_p0_en) && ((operator1_body_p2_0_active))) && (((rr_f1_i1_bank_1062_p0_addr) !== bank_1062_p0_addr) || ((rr_f1_i1_bank_1062_p0_we) !== memory_commands_bank1062_p0_en) || ((rr_f1_i1_bank_1062_p0_we) && (((rr_f1_i1_bank_1062_p0_wdata) !== bank_1062_p0_wdata) || ((rr_f1_i1_bank_1062_p0_be) !== 1'd1))))) | (((rr_f1_i2_bank_1062_p0_en) && ((operator2_body_operator2_event0_s0))) && (((rr_f1_i2_bank_1062_p0_addr) !== bank_1062_p0_addr) || ((rr_f1_i2_bank_1062_p0_we) !== memory_commands_bank1062_p0_en) || ((rr_f1_i2_bank_1062_p0_we) && (((rr_f1_i2_bank_1062_p0_wdata) !== bank_1062_p0_wdata) || ((rr_f1_i2_bank_1062_p0_be) !== 1'd1))))))) | ((memory_commands_blk46_c0_s0_bank1062_en) && (((memory_commands_blk46_c0_s0_bank1062_addr) !== bank_1062_p0_addr) || ((1'b1) !== memory_commands_bank1062_p0_en) || ((1'b1) && (((mem_store_b46_c0_s0_wdata) !== bank_1062_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1062 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i1_bank_1063_p0_en) && ((operator1_body_p2_0_active))) && (((rr_f1_i1_bank_1063_p0_addr) !== bank_1063_p0_addr) || ((rr_f1_i1_bank_1063_p0_we) !== memory_commands_bank1063_p0_en) || ((rr_f1_i1_bank_1063_p0_we) && (((rr_f1_i1_bank_1063_p0_wdata) !== bank_1063_p0_wdata) || ((rr_f1_i1_bank_1063_p0_be) !== 1'd1))))) | (((rr_f1_i2_bank_1063_p0_en) && ((operator2_body_operator2_event0_s0))) && (((rr_f1_i2_bank_1063_p0_addr) !== bank_1063_p0_addr) || ((rr_f1_i2_bank_1063_p0_we) !== memory_commands_bank1063_p0_en) || ((rr_f1_i2_bank_1063_p0_we) && (((rr_f1_i2_bank_1063_p0_wdata) !== bank_1063_p0_wdata) || ((rr_f1_i2_bank_1063_p0_be) !== 1'd1))))))) | ((memory_commands_blk46_c0_s0_bank1063_en) && (((memory_commands_blk46_c0_s0_bank1063_addr) !== bank_1063_p0_addr) || ((1'b1) !== memory_commands_bank1063_p0_en) || ((1'b1) && (((mem_store_b46_c0_s0_wdata) !== bank_1063_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1063 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i1_bank_1064_p0_en) && ((operator1_body_p2_0_active))) && (((rr_f1_i1_bank_1064_p0_addr) !== bank_1064_p0_addr) || ((rr_f1_i1_bank_1064_p0_we) !== memory_commands_bank1064_p0_en) || ((rr_f1_i1_bank_1064_p0_we) && (((rr_f1_i1_bank_1064_p0_wdata) !== bank_1064_p0_wdata) || ((rr_f1_i1_bank_1064_p0_be) !== 1'd1))))) | (((rr_f1_i2_bank_1064_p0_en) && ((operator2_body_operator2_event0_s0))) && (((rr_f1_i2_bank_1064_p0_addr) !== bank_1064_p0_addr) || ((rr_f1_i2_bank_1064_p0_we) !== memory_commands_bank1064_p0_en) || ((rr_f1_i2_bank_1064_p0_we) && (((rr_f1_i2_bank_1064_p0_wdata) !== bank_1064_p0_wdata) || ((rr_f1_i2_bank_1064_p0_be) !== 1'd1))))))) | ((memory_commands_blk46_c0_s0_bank1064_en) && (((memory_commands_blk46_c0_s0_bank1064_addr) !== bank_1064_p0_addr) || ((1'b1) !== memory_commands_bank1064_p0_en) || ((1'b1) && (((mem_store_b46_c0_s0_wdata) !== bank_1064_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1064 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i1_bank_1065_p0_en) && ((operator1_body_p2_0_active))) && (((rr_f1_i1_bank_1065_p0_addr) !== bank_1065_p0_addr) || ((rr_f1_i1_bank_1065_p0_we) !== memory_commands_bank1065_p0_en) || ((rr_f1_i1_bank_1065_p0_we) && (((rr_f1_i1_bank_1065_p0_wdata) !== bank_1065_p0_wdata) || ((rr_f1_i1_bank_1065_p0_be) !== 1'd1))))) | (((rr_f1_i2_bank_1065_p0_en) && ((operator2_body_operator2_event0_s0))) && (((rr_f1_i2_bank_1065_p0_addr) !== bank_1065_p0_addr) || ((rr_f1_i2_bank_1065_p0_we) !== memory_commands_bank1065_p0_en) || ((rr_f1_i2_bank_1065_p0_we) && (((rr_f1_i2_bank_1065_p0_wdata) !== bank_1065_p0_wdata) || ((rr_f1_i2_bank_1065_p0_be) !== 1'd1))))))) | ((memory_commands_blk46_c0_s0_bank1065_en) && (((memory_commands_blk46_c0_s0_bank1065_addr) !== bank_1065_p0_addr) || ((1'b1) !== memory_commands_bank1065_p0_en) || ((1'b1) && (((mem_store_b46_c0_s0_wdata) !== bank_1065_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1065 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i1_bank_1066_p0_en) && ((operator1_body_p2_0_active))) && (((rr_f1_i1_bank_1066_p0_addr) !== bank_1066_p0_addr) || ((rr_f1_i1_bank_1066_p0_we) !== memory_commands_bank1066_p0_en) || ((rr_f1_i1_bank_1066_p0_we) && (((rr_f1_i1_bank_1066_p0_wdata) !== bank_1066_p0_wdata) || ((rr_f1_i1_bank_1066_p0_be) !== 1'd1))))) | (((rr_f1_i2_bank_1066_p0_en) && ((operator2_body_operator2_event0_s0))) && (((rr_f1_i2_bank_1066_p0_addr) !== bank_1066_p0_addr) || ((rr_f1_i2_bank_1066_p0_we) !== memory_commands_bank1066_p0_en) || ((rr_f1_i2_bank_1066_p0_we) && (((rr_f1_i2_bank_1066_p0_wdata) !== bank_1066_p0_wdata) || ((rr_f1_i2_bank_1066_p0_be) !== 1'd1))))))) | ((memory_commands_blk46_c0_s0_bank1066_en) && (((memory_commands_blk46_c0_s0_bank1066_addr) !== bank_1066_p0_addr) || ((1'b1) !== memory_commands_bank1066_p0_en) || ((1'b1) && (((mem_store_b46_c0_s0_wdata) !== bank_1066_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1066 port 0 received conflicting scheduled commands");
    if (rst_n && ((((((rr_f1_i1_bank_1067_p0_en) && ((operator1_body_p2_0_active))) && (((rr_f1_i1_bank_1067_p0_addr) !== bank_1067_p0_addr) || ((rr_f1_i1_bank_1067_p0_we) !== memory_commands_bank1067_p0_en) || ((rr_f1_i1_bank_1067_p0_we) && (((rr_f1_i1_bank_1067_p0_wdata) !== bank_1067_p0_wdata) || ((rr_f1_i1_bank_1067_p0_be) !== 1'd1))))) | (((rr_f1_i2_bank_1067_p0_en) && ((operator2_body_operator2_event0_s0))) && (((rr_f1_i2_bank_1067_p0_addr) !== bank_1067_p0_addr) || ((rr_f1_i2_bank_1067_p0_we) !== memory_commands_bank1067_p0_en) || ((rr_f1_i2_bank_1067_p0_we) && (((rr_f1_i2_bank_1067_p0_wdata) !== bank_1067_p0_wdata) || ((rr_f1_i2_bank_1067_p0_be) !== 1'd1))))))) | ((memory_commands_blk46_c0_s0_bank1067_en) && (((memory_commands_blk46_c0_s0_bank1067_addr) !== bank_1067_p0_addr) || ((1'b1) !== memory_commands_bank1067_p0_en) || ((1'b1) && (((mem_store_b46_c0_s0_wdata) !== bank_1067_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 1067 port 0 received conflicting scheduled commands");
end
`endif
`endif

// Architectural write networks (one-hot per context row)
wire arch_r4096_c0_we = ((blk10_r0_live && blk10_r0_c1023_active) || blk29_r0_live);
reg [31:0] arch_wd_r4096_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk10_r0_live && (blk10_r0_c1023_active))): arch_wd_r4096_c0 = ({{31{1'b0}}, arch_r4237});
        ((blk29_r0_live && (blk29_r0_live))): arch_wd_r4096_c0 = (direct_out_b29_c0_s0_use_e0_exclude_c0_s0);
        default: arch_wd_r4096_c0 = 'bx;
    endcase
end
wire arch_r4097_c0_we = ((blk10_r0_live && blk10_commit[0]) || blk32_r0_live);
reg arch_wd_r4097_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk10_r0_live && (blk10_commit[0]))): arch_wd_r4097_c0 = (1'd0);
        ((blk32_r0_live && (blk32_r0_live))): arch_wd_r4097_c0 = (1'd1);
        default: arch_wd_r4097_c0 = 'bx;
    endcase
end
wire arch_r4107_c0_we = (blk11_r0_live && blk11_commit[0]);
wire arch_r4111_c0_we = (blk14_r0_live || (blk15_r0_live && blk15_r0_take_2));
reg [2:0] arch_wd_r4111_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk14_r0_live && (blk14_r0_live))): arch_wd_r4111_c0 = (direct_out_b14_c0_s5_use_e0_exclude_c0_s5);
        ((blk15_r0_live && (blk15_r0_take_2))): arch_wd_r4111_c0 = (3'd0);
        default: arch_wd_r4111_c0 = 'bx;
    endcase
end
wire arch_r4114_c0_we = (blk16_r0_live || blk18_r0_live);
reg [1:0] arch_wd_r4114_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk16_r0_live && (blk16_r0_live))): arch_wd_r4114_c0 = (phi_resize_b16_r4114_to_b20_e0_use_e0);
        ((blk18_r0_live && (blk18_r0_live))): arch_wd_r4114_c0 = (direct_out_b18_c0_s1_use_e0_exclude_c0_s1);
        default: arch_wd_r4114_c0 = 'bx;
    endcase
end
wire arch_r4115_c0_we = (blk16_r0_live || blk18_r0_live);
reg [2:0] arch_wd_r4115_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk16_r0_live && (blk16_r0_live))): arch_wd_r4115_c0 = (arch_r4111);
        ((blk18_r0_live && (blk18_r0_live))): arch_wd_r4115_c0 = (3'd0);
        default: arch_wd_r4115_c0 = 'bx;
    endcase
end
wire arch_r4117_c0_we = (blk20_r0_live && blk20_commit[0]);
wire arch_r4118_c0_we = (blk20_r0_live && blk20_commit[0]);
wire arch_r4121_c0_we = (blk20_r0_live && blk20_commit[2]);
wire arch_r4122_c0_we = (blk20_r0_live && blk20_commit[2]);
wire arch_r4123_c0_we = (blk20_r0_live && blk20_commit[0]);
wire arch_r4125_c0_we = ((blk20_r0_live && blk20_r0_take_1) || (blk44_r0_live && blk44_commit[0]));
reg [31:0] arch_wd_r4125_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk20_r0_live && (blk20_r0_take_1))): arch_wd_r4125_c0 = (arch_r4117);
        ((blk44_r0_live && (blk44_commit[0]))): arch_wd_r4125_c0 = (direct_out_b44_c0_s18_use_e0_exclude_c0_s18);
        default: arch_wd_r4125_c0 = 'bx;
    endcase
end
wire arch_r4126_c0_we = ((blk20_r0_live && blk20_r0_take_1) || (blk44_r0_live && blk44_commit[0]));
reg [31:0] arch_wd_r4126_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk20_r0_live && (blk20_r0_take_1))): arch_wd_r4126_c0 = (arch_r4118);
        ((blk44_r0_live && (blk44_commit[0]))): arch_wd_r4126_c0 = (direct_out_b44_c0_s19_use_e0_exclude_c0_s19);
        default: arch_wd_r4126_c0 = 'bx;
    endcase
end
wire arch_r4127_c0_we = ((blk20_r0_live && blk20_r0_take_1) || (blk44_r0_live && blk44_commit[0]));
reg [31:0] arch_wd_r4127_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk20_r0_live && (blk20_r0_take_1))): arch_wd_r4127_c0 = (arch_r4116);
        ((blk44_r0_live && (blk44_commit[0]))): arch_wd_r4127_c0 = (direct_out_b44_c0_s3_use_e0_exclude_c0_s3);
        default: arch_wd_r4127_c0 = 'bx;
    endcase
end
wire arch_r4128_c0_we = ((blk20_r0_live && blk20_r0_take_1) || (blk44_r0_live && blk44_commit[0]));
reg [31:0] arch_wd_r4128_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk20_r0_live && (blk20_r0_take_1))): arch_wd_r4128_c0 = (phi_resize_b20_r4163_to_b27_e2_use_e2);
        ((blk44_r0_live && (blk44_commit[0]))): arch_wd_r4128_c0 = (direct_out_b44_c0_s15_use_e0_exclude_c0_s15);
        default: arch_wd_r4128_c0 = 'bx;
    endcase
end
wire arch_r4129_c0_we = ((blk20_r0_live && blk20_r0_take_1) || (blk44_r0_live && blk44_commit[2]));
reg [31:0] arch_wd_r4129_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk20_r0_live && (blk20_r0_take_1))): arch_wd_r4129_c0 = (fu_c0_int_mul__w32__s32__s32__VDSP3_0_y);
        ((blk44_r0_live && (blk44_commit[2]))): arch_wd_r4129_c0 = (direct_out_b44_c2_s0_use_e2_exclude_c2_s0);
        default: arch_wd_r4129_c0 = 'bx;
    endcase
end
wire arch_r4130_c0_we = ((blk20_r0_live && blk20_r0_take_1) || (blk44_r0_live && blk44_commit[2]));
reg [31:0] arch_wd_r4130_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk20_r0_live && (blk20_r0_take_1))): arch_wd_r4130_c0 = (product_word_b20_c0_s0_use_e2_exclude_c0_s0);
        ((blk44_r0_live && (blk44_commit[2]))): arch_wd_r4130_c0 = (direct_out_b44_c2_s3_use_e2_exclude_c2_s3);
        default: arch_wd_r4130_c0 = 'bx;
    endcase
end
wire arch_r4131_c0_we = ((blk20_r0_live && blk20_r0_take_1) || (blk44_r0_live && blk44_commit[0]));
reg [31:0] arch_wd_r4131_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk20_r0_live && (blk20_r0_take_1))): arch_wd_r4131_c0 = (32'sd0);
        ((blk44_r0_live && (blk44_commit[0]))): arch_wd_r4131_c0 = (direct_out_b44_c0_s23_use_e0_exclude_c0_s23);
        default: arch_wd_r4131_c0 = 'bx;
    endcase
end
wire arch_r4132_c0_we = ((blk20_r0_live && blk20_r0_take_1) || (blk44_r0_live && blk44_commit[0]));
reg [31:0] arch_wd_r4132_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk20_r0_live && (blk20_r0_take_1))): arch_wd_r4132_c0 = (-32'sd1);
        ((blk44_r0_live && (blk44_commit[0]))): arch_wd_r4132_c0 = (direct_out_b44_c0_s22_use_e0_exclude_c0_s22);
        default: arch_wd_r4132_c0 = 'bx;
    endcase
end
wire arch_r4133_c0_we = ((blk20_r0_live && blk20_r0_take_1) || (blk44_r0_live && blk44_commit[0]));
reg [31:0] arch_wd_r4133_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk20_r0_live && (blk20_r0_take_1))): arch_wd_r4133_c0 = (-32'sd1);
        ((blk44_r0_live && (blk44_commit[0]))): arch_wd_r4133_c0 = (direct_out_b44_c0_s21_use_e0_exclude_c0_s21);
        default: arch_wd_r4133_c0 = 'bx;
    endcase
end
wire arch_r4134_c0_we = ((blk20_r0_live && blk20_r0_take_1) || (blk44_r0_live && blk44_commit[0]));
reg [31:0] arch_wd_r4134_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk20_r0_live && (blk20_r0_take_1))): arch_wd_r4134_c0 = ({{31{1'b0}}, arch_r4123});
        ((blk44_r0_live && (blk44_commit[0]))): arch_wd_r4134_c0 = (direct_out_b44_c0_s20_use_e0_exclude_c0_s20);
        default: arch_wd_r4134_c0 = 'bx;
    endcase
end
wire arch_r4135_c0_we = (blk44_r0_live && blk44_r0_take_1);
wire arch_r4136_c0_we = (blk44_r0_live && blk44_r0_take_1);
wire [8:0] arch_wd_r4136_c0 = arch_r4215;
wire arch_r4137_c0_we = (blk45_r0_live || blk46_r0_live);
reg [31:0] arch_wd_r4137_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk45_r0_live && (blk45_r0_live))): arch_wd_r4137_c0 = (direct_out_b45_c0_s2_use_e0_exclude_c0_s2);
        ((blk46_r0_live && (blk46_r0_live))): arch_wd_r4137_c0 = (arch_r4140);
        default: arch_wd_r4137_c0 = 'bx;
    endcase
end
wire arch_r4138_c0_we = (blk45_r0_live || blk46_r0_live);
reg [31:0] arch_wd_r4138_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk45_r0_live && (blk45_r0_live))): arch_wd_r4138_c0 = (direct_out_b45_c0_s3_use_e0_exclude_c0_s3);
        ((blk46_r0_live && (blk46_r0_live))): arch_wd_r4138_c0 = (arch_r4140);
        default: arch_wd_r4138_c0 = 'bx;
    endcase
end
wire arch_r4139_c0_we = (blk44_r0_live && blk44_commit[0]);
wire arch_r4142_c0_we = ((blk15_r0_live && blk15_r0_take_0) || (blk27_r0_live && blk27_commit[0]));
reg [31:0] arch_wd_r4142_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk15_r0_live && (blk15_r0_take_0))): arch_wd_r4142_c0 = (-32'sd2147450881);
        ((blk27_r0_live && (blk27_commit[0]))): arch_wd_r4142_c0 = (direct_out_b27_c0_s8_use_e0_exclude_c0_s8);
        default: arch_wd_r4142_c0 = 'bx;
    endcase
end
wire arch_r4143_c0_we = ((blk15_r0_live && blk15_r0_take_0) || (blk27_r0_live && blk27_r0_c1_active));
reg [31:0] arch_wd_r4143_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk15_r0_live && (blk15_r0_take_0))): arch_wd_r4143_c0 = (32'sd0);
        ((blk27_r0_live && (blk27_r0_c1_active))): arch_wd_r4143_c0 = (arch_r4163);
        default: arch_wd_r4143_c0 = 'bx;
    endcase
end
wire arch_r4144_c0_we = ((blk15_r0_live && blk15_r0_take_0) || (blk27_r0_live && blk27_r0_c1_active));
reg [31:0] arch_wd_r4144_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk15_r0_live && (blk15_r0_take_0))): arch_wd_r4144_c0 = (32'sd0);
        ((blk27_r0_live && (blk27_r0_c1_active))): arch_wd_r4144_c0 = (arch_r4162);
        default: arch_wd_r4144_c0 = 'bx;
    endcase
end
wire arch_r4145_c0_we = ((blk15_r0_live && blk15_r0_take_0) || (blk27_r0_live && blk27_r0_c1_active));
reg [31:0] arch_wd_r4145_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk15_r0_live && (blk15_r0_take_0))): arch_wd_r4145_c0 = (32'sd0);
        ((blk27_r0_live && (blk27_r0_c1_active))): arch_wd_r4145_c0 = (arch_r4167);
        default: arch_wd_r4145_c0 = 'bx;
    endcase
end
wire arch_r4146_c0_we = ((blk15_r0_live && blk15_r0_take_0) || (blk27_r0_live && blk27_r0_c1_active));
reg [31:0] arch_wd_r4146_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk15_r0_live && (blk15_r0_take_0))): arch_wd_r4146_c0 = (32'sd0);
        ((blk27_r0_live && (blk27_r0_c1_active))): arch_wd_r4146_c0 = (arch_r4164);
        default: arch_wd_r4146_c0 = 'bx;
    endcase
end
wire arch_r4147_c0_we = ((blk15_r0_live && blk15_r0_take_0) || (blk27_r0_live && blk27_r0_c1_active));
reg [31:0] arch_wd_r4147_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk15_r0_live && (blk15_r0_take_0))): arch_wd_r4147_c0 = (32'sd0);
        ((blk27_r0_live && (blk27_r0_c1_active))): arch_wd_r4147_c0 = (arch_r4171);
        default: arch_wd_r4147_c0 = 'bx;
    endcase
end
wire arch_r4148_c0_we = ((blk15_r0_live && blk15_r0_take_0) || (blk27_r0_live && blk27_r0_c1_active));
reg [31:0] arch_wd_r4148_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk15_r0_live && (blk15_r0_take_0))): arch_wd_r4148_c0 = (-32'sd1);
        ((blk27_r0_live && (blk27_r0_c1_active))): arch_wd_r4148_c0 = (arch_r4170);
        default: arch_wd_r4148_c0 = 'bx;
    endcase
end
wire arch_r4149_c0_we = ((blk15_r0_live && blk15_r0_take_0) || (blk27_r0_live && blk27_r0_c1_active));
reg [31:0] arch_wd_r4149_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk15_r0_live && (blk15_r0_take_0))): arch_wd_r4149_c0 = (-32'sd1);
        ((blk27_r0_live && (blk27_r0_c1_active))): arch_wd_r4149_c0 = (arch_r4169);
        default: arch_wd_r4149_c0 = 'bx;
    endcase
end
wire arch_r4150_c0_we = ((blk15_r0_live && blk15_r0_take_0) || (blk27_r0_live && blk27_r0_c1_active));
reg [31:0] arch_wd_r4150_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk15_r0_live && (blk15_r0_take_0))): arch_wd_r4150_c0 = (32'sd0);
        ((blk27_r0_live && (blk27_r0_c1_active))): arch_wd_r4150_c0 = (arch_r4168);
        default: arch_wd_r4150_c0 = 'bx;
    endcase
end
wire arch_r4151_c0_we = (blk24_r0_live && blk24_commit[0]);
wire arch_r4152_c0_we = (blk24_r0_live && blk24_commit[0]);
wire arch_r4153_c0_we = (blk24_r0_live && blk24_commit[0]);
wire arch_r4156_c0_we = ((blk20_r0_live && blk20_r0_take_1) || blk26_r0_live);
reg [31:0] arch_wd_r4156_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk20_r0_live && (blk20_r0_take_1))): arch_wd_r4156_c0 = (arch_r4116);
        ((blk26_r0_live && (blk26_r0_live))): arch_wd_r4156_c0 = (arch_r4213);
        default: arch_wd_r4156_c0 = 'bx;
    endcase
end
wire arch_r4157_c0_we = ((blk20_r0_live && blk20_r0_take_1) || blk26_r0_live);
reg [31:0] arch_wd_r4157_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk20_r0_live && (blk20_r0_take_1))): arch_wd_r4157_c0 = (arch_r4116);
        ((blk26_r0_live && (blk26_r0_live))): arch_wd_r4157_c0 = (arch_r4214);
        default: arch_wd_r4157_c0 = 'bx;
    endcase
end
wire arch_r4158_c0_we = ((blk20_r0_live && blk20_r0_take_1) || blk26_r0_live);
reg [8:0] arch_wd_r4158_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk20_r0_live && (blk20_r0_take_1))): arch_wd_r4158_c0 = (9'd0);
        ((blk26_r0_live && (blk26_r0_live))): arch_wd_r4158_c0 = (arch_r4215);
        default: arch_wd_r4158_c0 = 'bx;
    endcase
end
wire arch_r4177_c0_we = (blk30_r0_live && blk30_commit[0]);
wire arch_r4178_c0_we = (blk31_r0_live && blk31_commit[0]);
wire arch_r4179_c0_we = (blk35_r0_live && blk35_commit[0]);
wire arch_r4184_c0_we = (blk38_r0_live && blk38_r0_take_1);
wire [9:0] arch_wd_r4184_c0 = direct_out_b38_c0_s0_use_e0_exclude_c0_s0[9:0];
wire arch_r4186_c0_we = (blk39_r0_live && blk39_r0_take_0);
wire [9:0] arch_wd_r4186_c0 = direct_out_b39_c0_s0_use_e0_exclude_c0_s0[9:0];
wire arch_r4188_c0_we = (blk43_r0_live && blk43_commit[0]);
wire arch_r4189_c0_we = ((blk41_r0_live && blk41_r0_take_0) || blk42_r0_live);
reg [15:0] arch_wd_r4189_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk41_r0_live && (blk41_r0_take_0))): arch_wd_r4189_c0 = (initial_r4189_read);
        ((blk42_r0_live && (blk42_r0_live))): arch_wd_r4189_c0 = (bank_10_p1_rdata);
        default: arch_wd_r4189_c0 = 'bx;
    endcase
end
wire arch_r4190_c0_we = ((blk41_r0_live && blk41_r0_take_0) || blk42_r0_live);
reg [15:0] arch_wd_r4190_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk41_r0_live && (blk41_r0_take_0))): arch_wd_r4190_c0 = (initial_r4190_read);
        ((blk42_r0_live && (blk42_r0_live))): arch_wd_r4190_c0 = (bank_14_p1_rdata);
        default: arch_wd_r4190_c0 = 'bx;
    endcase
end
wire arch_r4191_c0_we = ((blk41_r0_live && blk41_r0_take_0) || blk42_r0_live);
reg [15:0] arch_wd_r4191_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk41_r0_live && (blk41_r0_take_0))): arch_wd_r4191_c0 = (initial_r4191_read);
        ((blk42_r0_live && (blk42_r0_live))): arch_wd_r4191_c0 = (bank_18_p1_rdata);
        default: arch_wd_r4191_c0 = 'bx;
    endcase
end
wire arch_r4192_c0_we = (blk43_r0_live && blk43_commit[0]);
wire arch_r4193_c0_we = (blk43_r0_live && blk43_commit[0]);
wire arch_r4194_c0_we = (blk43_r0_live && blk43_commit[0]);
wire arch_r4195_c0_we = (blk43_r0_live && blk43_commit[0]);
wire arch_r4196_c0_we = (blk43_r0_live && blk43_commit[0]);
wire arch_r4197_c0_we = (blk43_r0_live && blk43_commit[0]);
wire arch_r4198_c0_we = (blk43_r0_live && blk43_commit[0]);
wire arch_r4215_c0_we = ((blk23_r0_live && blk23_commit[0]) || blk45_r0_live);
reg [8:0] arch_wd_r4215_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk23_r0_live && (blk23_commit[0]))): arch_wd_r4215_c0 = (direct_out_b23_c0_s3_use_e0_exclude_c0_s3);
        ((blk45_r0_live && (blk45_r0_live))): arch_wd_r4215_c0 = (initial_r4136_read);
        default: arch_wd_r4215_c0 = 'bx;
    endcase
end
wire arch_r4233_c0_we = (blk7_r0_live && blk7_commit[0]);
wire arch_r4237_c0_we = (blk10_r0_live && blk10_commit[0]);

// Local completion-value write enables

always @(posedge clk) begin
    if (!scope_reset_n_q) begin
        arch_r4096 <= 0;
        arch_r4097 <= 0;
        mem_ld_b36_c0_s3_bank <= 0;
        mem_ld_b37_c0_s2_bank <= 0;
        mem_ld_b43_c1_s0_bank <= 0;
    end else begin
        if (blk1_r0_live) begin
        end
        if (blk4_r0_live) begin
        end
        if (blk5_r0_live) begin
        end
        if (blk6_r0_live) begin
        end
        if (blk7_r0_live) begin
        end
        if (blk8_r0_live) begin
        end
        if (blk10_r0_live) begin
        end
        if (blk11_r0_live) begin
        end
        if (blk13_r0_live) begin
        end
        if (blk14_r0_live) begin
        end
        if (blk15_r0_live) begin
        end
        if (blk16_r0_live) begin
        end
        if (blk18_r0_live) begin
        end
        if (blk20_r0_live) begin
        end
        if (blk23_r0_live) begin
        end
        if (blk24_r0_live) begin
        end
        if (blk26_r0_live) begin
        end
        if (blk27_r0_live) begin
        end
        if (blk28_r0_live) begin
        end
        if (blk29_r0_live) begin
        end
        if (blk30_r0_live) begin
        end
        if (blk31_r0_live) begin
        end
        if (blk32_r0_live) begin
        end
        if (blk33_r0_live) begin
        end
        if (blk35_r0_live) begin
        end
        if (blk36_r0_live) begin
            if (blk36_commit[0]) mem_ld_b36_c0_s3_bank <= decode_b36_c0_s3_position;
        end
        if (blk37_r0_live) begin
            if (blk37_commit[0]) mem_ld_b37_c0_s2_bank <= decode_b37_c0_s2_position;
        end
        if (blk38_r0_live) begin
        end
        if (blk39_r0_live) begin
        end
        if (blk40_r0_live) begin
        end
        if (blk41_r0_live) begin
        end
        if (blk42_r0_live) begin
        end
        if (blk43_r0_live) begin
            if (blk43_commit[1]) mem_ld_b43_c1_s0_bank <= decode_b43_c1_s0_position;
        end
        if (blk44_r0_live) begin
        end
        if (blk45_r0_live) begin
        end
        if (blk46_r0_live) begin
        end
        if (arch_r4096_c0_we) arch_r4096 <= arch_wd_r4096_c0;
        if (arch_r4097_c0_we) arch_r4097 <= arch_wd_r4097_c0;
        if (blk1_r0_live) begin
        end
        if (blk4_r0_live) begin
        end
        if (blk5_r0_live) begin
        end
        if (blk6_r0_live) begin
        end
        if (blk7_r0_take_0) begin
        end
        if (blk7_r0_take_1) begin
        end
        if (blk8_r0_live) begin
        end
        if (blk10_r0_c1023_active) begin
        end
        if (blk11_r0_c32_active) begin
        end
        if (blk13_r0_take_0) begin
        end
        if (blk13_r0_take_1) begin
        end
        if (blk14_r0_live) begin
        end
        if (blk15_r0_take_0) begin
        end
        if (blk15_r0_take_1) begin
        end
        if (blk15_r0_take_2) begin
        end
        if (blk16_r0_live) begin
        end
        if (blk18_r0_live) begin
        end
        if (blk20_r0_take_0) begin
        end
        if (blk20_r0_take_1) begin
        end
        if (blk23_r0_take_0) begin
        end
        if (blk23_r0_take_1) begin
        end
        if (blk24_r0_take_0) begin
        end
        if (blk24_r0_take_1) begin
        end
        if (blk26_r0_live) begin
        end
        if (blk27_r0_c1_active) begin
        end
        if (blk28_r0_take_0) begin
        end
        if (blk28_r0_take_1) begin
        end
        if (blk29_r0_live) begin
        end
        if (blk30_r0_c11_commit) begin
        end
        if (blk31_r0_take_0) begin
        end
        if (blk31_r0_take_1) begin
        end
        if (blk32_r0_live) begin
        end
        if (blk33_r0_take_0) begin
        end
        if (blk33_r0_take_1) begin
            mem_ld_b36_c0_s3_bank <= 0;
        end
        if (blk35_r0_live) begin
            mem_ld_b37_c0_s2_bank <= 0;
        end
        if (blk36_r0_take_0) begin
        end
        if (blk37_r0_take_0) begin
        end
        if (blk38_r0_take_0) begin
        end
        if (blk38_r0_take_1) begin
        end
        if (blk39_r0_take_0) begin
        end
        if (blk39_r0_take_1) begin
        end
        if (blk40_r0_live) begin
        end
        if (blk41_r0_take_0) begin
            mem_ld_b43_c1_s0_bank <= 0;
        end
        if (blk41_r0_take_1) begin
        end
        if (blk42_r0_live) begin
            mem_ld_b43_c1_s0_bank <= 0;
        end
        if (blk43_r0_take_0) begin
        end
        if (blk43_r0_take_1) begin
        end
        if (blk44_r0_take_0) begin
        end
        if (blk44_r0_take_1) begin
        end
        if (blk45_r0_live) begin
        end
        if (blk46_r0_live) begin
        end
    end
    if (blk7_r0_c0_commit) arch_r4098 <= blk7_write_1_0_4098_data;
    if (blk7_r0_c1_commit) arch_r4099 <= blk7_write_1_1_4099_data;
    if (blk7_r0_c2_commit) arch_r4100 <= blk7_write_1_2_4100_data;
    if (blk7_r0_c3_commit) arch_r4101 <= blk7_write_1_3_4101_data;
    if (arch_r4107_c0_we) arch_r4107 <= direct_out_b11_c0_s0_use_e0_exclude_c0_s0;
    if (arch_r4111_c0_we) arch_r4111 <= arch_wd_r4111_c0;
    if (arch_r4114_c0_we) arch_r4114 <= arch_wd_r4114_c0;
    if (arch_r4115_c0_we) arch_r4115 <= arch_wd_r4115_c0;
    if (blk20_r0_c0_commit) arch_r4116 <= blk20_write_1_0_4116_data;
    if (arch_r4117_c0_we) arch_r4117 <= direct_out_b20_c0_s4_use_e0_exclude_c0_s4;
    if (arch_r4118_c0_we) arch_r4118 <= direct_out_b20_c0_s5_use_e0_exclude_c0_s5;
    if (operator4_body_operator4_event1_s0) arch_r4120 <= rr_f1_i4_out_scalar_0;
    if (arch_r4121_c0_we) arch_r4121 <= fu_c0_int_mul__w32__s32__s32__VDSP3_0_y;
    if (arch_r4122_c0_we) arch_r4122 <= product_word_b20_c0_s0_use_e2_exclude_c0_s0;
    if (arch_r4123_c0_we) arch_r4123 <= direct_out_b20_c0_s7_use_e0_exclude_c0_s7;
    if (arch_r4125_c0_we) arch_r4125 <= arch_wd_r4125_c0;
    if (arch_r4126_c0_we) arch_r4126 <= arch_wd_r4126_c0;
    if (arch_r4127_c0_we) arch_r4127 <= arch_wd_r4127_c0;
    if (arch_r4128_c0_we) arch_r4128 <= arch_wd_r4128_c0;
    if (arch_r4129_c0_we) arch_r4129 <= arch_wd_r4129_c0;
    if (arch_r4130_c0_we) arch_r4130 <= arch_wd_r4130_c0;
    if (arch_r4131_c0_we) arch_r4131 <= arch_wd_r4131_c0;
    if (arch_r4132_c0_we) arch_r4132 <= arch_wd_r4132_c0;
    if (arch_r4133_c0_we) arch_r4133 <= arch_wd_r4133_c0;
    if (arch_r4134_c0_we) arch_r4134 <= arch_wd_r4134_c0;
    if (arch_r4135_c0_we) arch_r4135 <= arch_r4140;
    if (arch_r4136_c0_we) arch_r4136 <= arch_wd_r4136_c0;
    if (arch_r4137_c0_we) arch_r4137 <= arch_wd_r4137_c0;
    if (arch_r4138_c0_we) arch_r4138 <= arch_wd_r4138_c0;
    if (arch_r4139_c0_we) arch_r4139 <= direct_out_b44_c0_s2_use_e0_exclude_c0_s2;
    if (arch_r4142_c0_we) arch_r4142 <= arch_wd_r4142_c0;
    if (arch_r4143_c0_we) arch_r4143 <= arch_wd_r4143_c0;
    if (arch_r4144_c0_we) arch_r4144 <= arch_wd_r4144_c0;
    if (arch_r4145_c0_we) arch_r4145 <= arch_wd_r4145_c0;
    if (arch_r4146_c0_we) arch_r4146 <= arch_wd_r4146_c0;
    if (arch_r4147_c0_we) arch_r4147 <= arch_wd_r4147_c0;
    if (arch_r4148_c0_we) arch_r4148 <= arch_wd_r4148_c0;
    if (arch_r4149_c0_we) arch_r4149 <= arch_wd_r4149_c0;
    if (arch_r4150_c0_we) arch_r4150 <= arch_wd_r4150_c0;
    if (arch_r4151_c0_we) arch_r4151 <= direct_out_b24_c0_s6_use_e0_exclude_c0_s6;
    if (arch_r4152_c0_we) arch_r4152 <= direct_out_b24_c0_s4_use_e0_exclude_c0_s4;
    if (arch_r4153_c0_we) arch_r4153 <= direct_out_b24_c0_s1_use_e0_exclude_c0_s1;
    if (arch_r4156_c0_we) arch_r4156 <= arch_wd_r4156_c0;
    if (arch_r4157_c0_we) arch_r4157 <= arch_wd_r4157_c0;
    if (arch_r4158_c0_we) arch_r4158 <= arch_wd_r4158_c0;
    if (arch_w_r4159_c0_0_valid) arch_r4159 <= arch_w_r4159_c0_0_value;
    if (arch_r4177_c0_we) arch_r4177 <= direct_out_b30_c0_s5_use_e0_exclude_c0_s5;
    if (arch_r4178_c0_we) arch_r4178 <= direct_out_b31_c0_s2_use_e0_exclude_c0_s2;
    if (arch_r4179_c0_we) arch_r4179 <= direct_out_b35_c0_s1_use_e0_exclude_c0_s1;
    if (arch_r4184_c0_we) arch_r4184 <= arch_wd_r4184_c0;
    if (arch_r4186_c0_we) arch_r4186 <= arch_wd_r4186_c0;
    if (arch_r4188_c0_we) arch_r4188 <= direct_out_b43_c0_s2_use_e0_exclude_c0_s2;
    if (arch_r4189_c0_we) arch_r4189 <= arch_wd_r4189_c0;
    if (arch_r4190_c0_we) arch_r4190 <= arch_wd_r4190_c0;
    if (arch_r4191_c0_we) arch_r4191 <= arch_wd_r4191_c0;
    if (arch_r4192_c0_we) arch_r4192 <= direct_out_b43_c0_s43_use_e0_exclude_c0_s43;
    if (arch_r4193_c0_we) arch_r4193 <= direct_out_b43_c0_s44_use_e0_exclude_c0_s44;
    if (arch_r4194_c0_we) arch_r4194 <= direct_out_b43_c0_s45_use_e0_exclude_c0_s45;
    if (arch_r4195_c0_we) arch_r4195 <= direct_out_b43_c0_s46_use_e0_exclude_c0_s46;
    if (arch_r4196_c0_we) arch_r4196 <= direct_out_b43_c0_s47_use_e0_exclude_c0_s47;
    if (arch_r4197_c0_we) arch_r4197 <= direct_out_b43_c0_s48_use_e0_exclude_c0_s48;
    if (arch_r4198_c0_we) arch_r4198 <= direct_out_b43_c0_s49_use_e0_exclude_c0_s49;
    if (arch_r4215_c0_we) arch_r4215 <= arch_wd_r4215_c0;
    if (arch_r4233_c0_we) arch_r4233 <= direct_out_b7_c0_s0_use_e0_exclude_c0_s0;
    if (arch_r4237_c0_we) arch_r4237 <= 1'd0;
end

always @(posedge clk) begin
    if (blk30_r0_c0_commit) lreg_b30_c0_s3_3 <= direct_out_b30_c0_s3_use_e0_exclude_c0_s3;
    lreg_b36_c0_s2_2 <= direct_out_b36_c0_s2_use_e0_exclude_c0_s2;
    if (capture_b37_c0_s1_enable_source_issue) lreg_b37_c0_s1_1[capture_b37_c0_s1_enable_source_allocated] <= direct_out_b37_c0_s1_use_e0_exclude_c0_s1;
    lreg_b37_c0_s3_3 <= direct_out_b37_c0_s3_use_e0_exclude_c0_s3;
    lreg_b37_c1_s0_0 <= direct_out_b37_c1_s0_use_e1_exclude_c1_s0;
    lreg_b37_c1_s1_1 <= direct_out_b37_c1_s1_use_e1_exclude_c1_s1;
    lreg_b37_c1_s3_3 <= direct_out_b37_c1_s3_use_e1_exclude_c1_s3;
    lreg_b37_c1_s5_5 <= direct_out_b37_c1_s5_use_e1_exclude_c1_s5;
    lreg_b37_c1_s14_14 <= direct_out_b37_c1_s14_use_e1_exclude_c1_s14;
    lreg_b37_c1_s15_15 <= direct_out_b37_c1_s15_use_e1_exclude_c1_s15;
    lreg_b37_c1_s16_16 <= direct_out_b37_c1_s16_use_e1_exclude_c1_s16;
    lreg_b37_c1_s17_17 <= direct_out_b37_c1_s17_use_e1_exclude_c1_s17;
    if (blk43_r0_c0_active) lreg_b43_c0_s11_11 <= direct_out_b43_c0_s11_use_e0_exclude_c0_s11;
    if (blk43_r0_c0_active) lreg_b43_c0_s13_13 <= direct_out_b43_c0_s13_use_e0_exclude_c0_s13;
    if (blk43_r0_c0_active) lreg_b43_c0_s21_21 <= direct_out_b43_c0_s21_use_e0_exclude_c0_s21;
    if (blk43_r0_c0_active) lreg_b43_c0_s23_23 <= direct_out_b43_c0_s23_use_e0_exclude_c0_s23;
    lreg_b43_c0_s24_24 <= direct_out_b43_c0_s24_use_e0_exclude_c0_s24;
    lreg_b43_c0_s30_30 <= direct_out_b43_c0_s30_use_e0_exclude_c0_s30;
    lreg_b43_c0_s40_40 <= direct_out_b43_c0_s39_use_e0_exclude_c0_s39;
    lreg_b43_c0_s42_42 <= direct_out_b43_c0_s41_use_e0_exclude_c0_s41;
    lreg_b43_c2_s11_11 <= direct_out_b43_c2_s11_use_e2_exclude_c2_s11;
    lreg_b43_c2_s15_15 <= direct_out_b43_c2_s15_use_e2_exclude_c2_s15;
end

    assign control_pin_reset_ready = reset_ready;
endmodule

module siderix_kernel (
    input clk,
    input rst_n,
    input [63:0] s_axis_cfg_tdata,
    input s_axis_cfg_tvalid,
    output s_axis_cfg_tready,
    input [255:0] s_axis_adc_tdata,
    input s_axis_adc_tvalid,
    output s_axis_adc_tready,
    output [31:0] m_axis_out_tdata,
    output m_axis_out_tvalid,
    input m_axis_out_tready,
    output m_axis_out_tlast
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
    string siderix_stream_s_axis_cfg;
    string siderix_stream_s_axis_adc;
    string siderix_stream_m_axis_out;
    `endif
    wire [63:0] s_axis_cfg_transfer = ({32'b0, s_axis_cfg_tdata[31:0]} | {s_axis_cfg_tdata[63:32], 32'b0});
    wire [255:0] s_axis_adc_transfer = {224'b0, s_axis_adc_tdata[31:0]} | {192'b0, s_axis_adc_tdata[63:32], 32'b0} | {160'b0, s_axis_adc_tdata[95:64], 64'b0} | {128'b0, s_axis_adc_tdata[127:96], 96'b0} | {96'b0, s_axis_adc_tdata[159:128], 128'b0} | {64'b0, s_axis_adc_tdata[191:160], 160'b0} | {32'b0, s_axis_adc_tdata[223:192], 192'b0} | {s_axis_adc_tdata[255:224], 224'b0};
    wire [31:0] m_axis_out_transfer;
    assign m_axis_out_tdata = m_axis_out_transfer[31:0];
    wire [0:0] ret_q;
    (* DONT_TOUCH = "TRUE" *)
    reg service0_launch_q = 1'd0;
    (* DONT_TOUCH = "TRUE" *)
    reg service1_launch_q = 1'd0;
    wire reset_ready;
    wire running_q;
    wire done_q;
    wire accept_start;
    wire service0_active;
    wire service1_active;
    wire endpoint0_ready;
    wire endpoint1_ready;
    wire endpoint_i4294967295_p2_c0_valid;
    wire endpoint_i4294967295_p2_c0_offer_credit;
    wire endpoint_i4294967295_p2_c0_available;
    wire endpoint_i4294967295_p2_c0_handshake;
    wire endpoint_i4294967295_p2_c0_enqueue;
    wire endpoint_i4294967295_p2_c0_drained;
    wire [31:0] endpoint_i4294967295_p2_c0_enqueue_field0;
    wire endpoint_i4294967295_p2_c0_enqueue_field1;
    wire [31:0] endpoint_i4294967295_p2_c0_field0;
    wire endpoint_i4294967295_p2_c0_field1;
    wire [1:0] endpoint_i4294967295_p2_c0_occupancy;
    siderix_kernel__siderix_fifo_ram #(
        .DATA_W(33),
        .DEPTH(3),
        .READ_LATENCY(0),
        .RAM_STYLE("distributed")
    ) endpoint5_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i4294967295_p2_c0_enqueue),
        .pop(endpoint_i4294967295_p2_c0_handshake),
        .din({endpoint_i4294967295_p2_c0_enqueue_field1, endpoint_i4294967295_p2_c0_enqueue_field0}),
        .dout({endpoint_i4294967295_p2_c0_field1, endpoint_i4294967295_p2_c0_field0}),
        .occupancy(endpoint_i4294967295_p2_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i4294967295_p2_c0_enqueue && !endpoint_i4294967295_p2_c0_handshake && endpoint_i4294967295_p2_c0_occupancy >= 3) $fatal(1, "endpoint endpoint_i4294967295_p2_c0_occupancy overflow");
    `endif
    wire [31:0] endpoint0_ingress0 = s_axis_cfg_transfer[31:0];
    wire [31:0] endpoint0_ingress1 = s_axis_cfg_transfer[63:32];
    assign s_axis_cfg_tready = endpoint0_ready;
    wire [31:0] endpoint1_ingress0 = s_axis_adc_transfer[31:0];
    wire [31:0] endpoint1_ingress1 = s_axis_adc_transfer[63:32];
    wire [31:0] endpoint1_ingress2 = s_axis_adc_transfer[95:64];
    wire [31:0] endpoint1_ingress3 = s_axis_adc_transfer[127:96];
    wire [31:0] endpoint1_ingress4 = s_axis_adc_transfer[159:128];
    wire [31:0] endpoint1_ingress5 = s_axis_adc_transfer[191:160];
    wire [31:0] endpoint1_ingress6 = s_axis_adc_transfer[223:192];
    wire [31:0] endpoint1_ingress7 = s_axis_adc_transfer[255:224];
    assign s_axis_adc_tready = endpoint1_ready;
    assign m_axis_out_tvalid = endpoint_i4294967295_p2_c0_valid;
    assign m_axis_out_transfer = endpoint_i4294967295_p2_c0_field0[31:0];
    assign m_axis_out_tlast = endpoint_i4294967295_p2_c0_field1;
    wire endpoint_i0_p2_c0_producer_quota;
    wire endpoint_i0_p2_c0_producer_enqueue;
    wire [31:0] endpoint_i0_p2_c0_producer_field0;
    wire endpoint_i0_p2_c0_peer;
    wire endpoint_i0_p2_c0_valid;
    wire endpoint_i0_p2_c0_available;
    wire endpoint_i0_p2_c0_handshake;
    wire endpoint_i0_p2_c0_enqueue;
    wire [31:0] endpoint_i0_p2_c0_enqueue_field0;
    wire [31:0] endpoint_i0_p2_c0_field0;
    wire [6:0] endpoint_i0_p2_c0_occupancy;
    siderix_kernel__siderix_fifo_ram #(
        .DATA_W(32),
        .DEPTH(64),
        .READ_LATENCY(0),
        .RAM_STYLE("distributed")
    ) endpoint0_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i0_p2_c0_enqueue),
        .pop(endpoint_i0_p2_c0_handshake),
        .din({endpoint_i0_p2_c0_enqueue_field0}),
        .dout({endpoint_i0_p2_c0_field0}),
        .occupancy(endpoint_i0_p2_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i0_p2_c0_enqueue && !endpoint_i0_p2_c0_handshake && endpoint_i0_p2_c0_occupancy >= 64) $fatal(1, "endpoint endpoint_i0_p2_c0_occupancy overflow");
    `endif
    assign endpoint_i0_p2_c0_valid = (|endpoint_i0_p2_c0_occupancy);
    assign endpoint_i0_p2_c0_available = ((!endpoint_i0_p2_c0_producer_quota) | (!endpoint_i0_p2_c0_occupancy[6]));
    assign endpoint_i0_p2_c0_handshake = ((|endpoint_i0_p2_c0_occupancy) & endpoint_i0_p2_c0_peer);
    assign endpoint_i0_p2_c0_enqueue = endpoint_i0_p2_c0_producer_enqueue;
    assign endpoint_i0_p2_c0_enqueue_field0 = endpoint_i0_p2_c0_producer_field0;
    `ifdef SIDERIX_OBSERVE
    assign u_rr_f0_i0.siderix_observe = siderix_observe;
    assign u_rr_f0_i0.siderix_clock = siderix_clock;
    assign u_rr_f0_i0.siderix_transcript = siderix_transcript;
    always_comb u_rr_f0_i0.siderix_process = {siderix_process, "/0"};
    `endif
    `ifdef SIDERIX_OBSERVE
    always_comb u_rr_f0_i0.siderix_stream_s_axis_cfg = siderix_stream_s_axis_cfg;
    always_comb u_rr_f0_i0.siderix_stream_s_axis_adc = siderix_stream_s_axis_adc;
    always_comb u_rr_f0_i0.siderix_stream_wave_out = siderix_channel_origin("channel:0", siderix_process);
    `endif
    wire operator0_endpoint0_available;
    wire operator0_endpoint0_handshake;
    wire operator0_endpoint0_consume;
    wire operator0_endpoint0_drained;
    wire operator0_endpoint0_valid;
    wire operator0_endpoint0_ready;
    wire [31:0] operator0_endpoint0_field0;
    wire [31:0] operator0_endpoint0_field1;
    wire operator0_endpoint1_available;
    wire operator0_endpoint1_handshake;
    wire operator0_endpoint1_consume;
    wire operator0_endpoint1_drained;
    wire operator0_endpoint1_valid;
    wire operator0_endpoint1_ready;
    wire [31:0] operator0_endpoint1_field0;
    wire [31:0] operator0_endpoint1_field1;
    wire [31:0] operator0_endpoint1_field2;
    wire [31:0] operator0_endpoint1_field3;
    wire [31:0] operator0_endpoint1_field4;
    wire [31:0] operator0_endpoint1_field5;
    wire [31:0] operator0_endpoint1_field6;
    wire [31:0] operator0_endpoint1_field7;
    wire operator0_endpoint2_consume;
    wire operator0_endpoint2_ready;
    wire operator0_endpoint2_reserved;
    wire operator0_endpoint2_quota;
    wire operator0_endpoint2_enqueue;
    wire operator0_endpoint2_release;
    wire operator0_endpoint2_publication;
    wire [31:0] operator0_endpoint2_field0;
    siderix_kernel__siderix_operator_f0_d1000000002_service0_start u_rr_f0_i0 (
        .clk(clk),
        .rst_n(rst_n),
        .control_pin_launch_level(service0_launch_q),
        .stream_pin_endpoint0_available(operator0_endpoint0_available),
        .stream_pin_endpoint0_handshake(operator0_endpoint0_handshake),
        .stream_pin_endpoint0_consume(operator0_endpoint0_consume),
        .stream_pin_endpoint0_drained(operator0_endpoint0_drained),
        .stream_pin_endpoint0_valid(operator0_endpoint0_valid),
        .stream_pin_endpoint0_ready(operator0_endpoint0_ready),
        .stream_pin_endpoint0_peer(s_axis_cfg_tvalid),
        .stream_pin_endpoint0_field0(operator0_endpoint0_field0),
        .stream_pin_endpoint0_field1(operator0_endpoint0_field1),
        .stream_pin_endpoint0_ingress0(endpoint0_ingress0),
        .stream_pin_endpoint0_ingress1(endpoint0_ingress1),
        .stream_pin_endpoint1_available(operator0_endpoint1_available),
        .stream_pin_endpoint1_handshake(operator0_endpoint1_handshake),
        .stream_pin_endpoint1_consume(operator0_endpoint1_consume),
        .stream_pin_endpoint1_drained(operator0_endpoint1_drained),
        .stream_pin_endpoint1_valid(operator0_endpoint1_valid),
        .stream_pin_endpoint1_ready(operator0_endpoint1_ready),
        .stream_pin_endpoint1_peer(s_axis_adc_tvalid),
        .stream_pin_endpoint1_field0(operator0_endpoint1_field0),
        .stream_pin_endpoint1_field1(operator0_endpoint1_field1),
        .stream_pin_endpoint1_field2(operator0_endpoint1_field2),
        .stream_pin_endpoint1_field3(operator0_endpoint1_field3),
        .stream_pin_endpoint1_field4(operator0_endpoint1_field4),
        .stream_pin_endpoint1_field5(operator0_endpoint1_field5),
        .stream_pin_endpoint1_field6(operator0_endpoint1_field6),
        .stream_pin_endpoint1_field7(operator0_endpoint1_field7),
        .stream_pin_endpoint1_ingress0(endpoint1_ingress0),
        .stream_pin_endpoint1_ingress1(endpoint1_ingress1),
        .stream_pin_endpoint1_ingress2(endpoint1_ingress2),
        .stream_pin_endpoint1_ingress3(endpoint1_ingress3),
        .stream_pin_endpoint1_ingress4(endpoint1_ingress4),
        .stream_pin_endpoint1_ingress5(endpoint1_ingress5),
        .stream_pin_endpoint1_ingress6(endpoint1_ingress6),
        .stream_pin_endpoint1_ingress7(endpoint1_ingress7),
        .stream_pin_endpoint2_available(endpoint_i0_p2_c0_available),
        .stream_pin_endpoint2_handshake(endpoint_i0_p2_c0_handshake),
        .stream_pin_endpoint2_consume(operator0_endpoint2_consume),
        .stream_pin_endpoint2_drained(1'd1),
        .stream_pin_endpoint2_valid(endpoint_i0_p2_c0_valid),
        .stream_pin_endpoint2_ready(operator0_endpoint2_ready),
        .stream_pin_endpoint2_reserved(operator0_endpoint2_reserved),
        .stream_pin_endpoint2_quota(operator0_endpoint2_quota),
        .stream_pin_endpoint2_enqueue(operator0_endpoint2_enqueue),
        .stream_pin_endpoint2_release(operator0_endpoint2_release),
        .stream_pin_endpoint2_publication(operator0_endpoint2_publication),
        .stream_pin_endpoint2_field0(operator0_endpoint2_field0)
    );
    `ifdef SIDERIX_OBSERVE
    assign u_rr_f0_i1.siderix_observe = siderix_observe;
    assign u_rr_f0_i1.siderix_clock = siderix_clock;
    assign u_rr_f0_i1.siderix_transcript = siderix_transcript;
    always_comb u_rr_f0_i1.siderix_process = {siderix_process, "/1"};
    `endif
    `ifdef SIDERIX_OBSERVE
    always_comb u_rr_f0_i1.siderix_stream_wave_in = siderix_channel_origin("channel:0", siderix_process);
    always_comb u_rr_f0_i1.siderix_stream_m_axis_out = siderix_stream_m_axis_out;
    `endif
    wire operator1_reset_ready;
    wire operator1_endpoint0_available;
    wire operator1_endpoint0_handshake;
    wire operator1_endpoint0_consume;
    wire operator1_endpoint0_drained;
    wire operator1_endpoint0_valid;
    wire operator1_endpoint0_ready;
    wire [31:0] operator1_endpoint0_field0;
    wire operator1_endpoint1_consume;
    wire operator1_endpoint1_ready;
    wire [1:0] operator1_endpoint1_reserved;
    wire [1:0] operator1_endpoint1_quota;
    wire operator1_endpoint1_enqueue;
    wire [1:0] operator1_endpoint1_release;
    wire operator1_endpoint1_publication;
    wire [31:0] operator1_endpoint1_field0;
    wire operator1_endpoint1_field1;
    siderix_kernel__siderix_operator_f0_d1000000001_service1_start u_rr_f0_i1 (
        .clk(clk),
        .rst_n(rst_n),
        .control_pin_launch_level(service1_launch_q),
        .control_pin_reset_ready(operator1_reset_ready),
        .stream_pin_endpoint0_available(operator1_endpoint0_available),
        .stream_pin_endpoint0_handshake(operator1_endpoint0_handshake),
        .stream_pin_endpoint0_consume(operator1_endpoint0_consume),
        .stream_pin_endpoint0_drained(operator1_endpoint0_drained),
        .stream_pin_endpoint0_valid(operator1_endpoint0_valid),
        .stream_pin_endpoint0_ready(operator1_endpoint0_ready),
        .stream_pin_endpoint0_peer(endpoint_i0_p2_c0_valid),
        .stream_pin_endpoint0_field0(operator1_endpoint0_field0),
        .stream_pin_endpoint0_ingress0(endpoint_i0_p2_c0_field0),
        .stream_pin_endpoint1_available(endpoint_i4294967295_p2_c0_available),
        .stream_pin_endpoint1_handshake(endpoint_i4294967295_p2_c0_handshake),
        .stream_pin_endpoint1_consume(operator1_endpoint1_consume),
        .stream_pin_endpoint1_drained(endpoint_i4294967295_p2_c0_drained),
        .stream_pin_endpoint1_valid(endpoint_i4294967295_p2_c0_valid),
        .stream_pin_endpoint1_ready(operator1_endpoint1_ready),
        .stream_pin_endpoint1_reserved(operator1_endpoint1_reserved),
        .stream_pin_endpoint1_quota(operator1_endpoint1_quota),
        .stream_pin_endpoint1_enqueue(operator1_endpoint1_enqueue),
        .stream_pin_endpoint1_release(operator1_endpoint1_release),
        .stream_pin_endpoint1_publication(operator1_endpoint1_publication),
        .stream_pin_endpoint1_offer_credit(endpoint_i4294967295_p2_c0_offer_credit),
        .stream_pin_endpoint1_field0(operator1_endpoint1_field0),
        .stream_pin_endpoint1_field1(operator1_endpoint1_field1)
    );
    assign endpoint_i0_p2_c0_producer_quota = operator0_endpoint2_quota;
    assign endpoint_i0_p2_c0_producer_enqueue = operator0_endpoint2_enqueue;
    assign endpoint_i0_p2_c0_producer_field0 = operator0_endpoint2_field0;
    assign endpoint_i0_p2_c0_peer = operator1_endpoint0_ready;
    // Architectural write networks (one-hot per context row)

    always @(posedge clk) begin
    end
    assign reset_ready = operator1_reset_ready;
    assign running_q = (rst_n & operator1_reset_ready);
    assign done_q = 0;
    assign accept_start = 0;
    assign service0_active = 1'd1;
    assign service1_active = 1'd1;
    assign endpoint0_ready = operator0_endpoint0_ready;
    assign endpoint1_ready = operator0_endpoint1_ready;
    always @(posedge clk) begin
        if (!rst_n) service0_launch_q <= 1'd0;
        else service0_launch_q <= running_q;
        if (!rst_n) service1_launch_q <= 1'd0;
        else service1_launch_q <= running_q;
    end
    assign endpoint_i4294967295_p2_c0_valid = (|endpoint_i4294967295_p2_c0_occupancy);
    assign endpoint_i4294967295_p2_c0_offer_credit = ($unsigned({{1{1'b0}}, operator1_endpoint1_quota}) < $unsigned(((3'd3 - {{1{1'b0}}, endpoint_i4294967295_p2_c0_occupancy}) - {{1{1'b0}}, operator1_endpoint1_reserved})));
    assign endpoint_i4294967295_p2_c0_available = (!($unsigned(((3'd3 - {{1{1'b0}}, endpoint_i4294967295_p2_c0_occupancy}) - {{1{1'b0}}, operator1_endpoint1_reserved})) < $unsigned({{1{1'b0}}, operator1_endpoint1_quota})));
    assign endpoint_i4294967295_p2_c0_handshake = ((|endpoint_i4294967295_p2_c0_occupancy) & m_axis_out_tready);
    assign endpoint_i4294967295_p2_c0_enqueue = operator1_endpoint1_enqueue;
    assign endpoint_i4294967295_p2_c0_drained = ((!(|endpoint_i4294967295_p2_c0_occupancy)) & (!(|operator1_endpoint1_reserved)));
    assign endpoint_i4294967295_p2_c0_enqueue_field0 = operator1_endpoint1_field0;
    assign endpoint_i4294967295_p2_c0_enqueue_field1 = operator1_endpoint1_field1;
    assign ret_q = 0;
endmodule

