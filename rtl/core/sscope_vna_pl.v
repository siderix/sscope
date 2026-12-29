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

module siderix_kernel__siderix_operator_f0_d1000000001_service0_start (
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
    input [31:0] stream_pin_endpoint1_ingress0,
    input [31:0] stream_pin_endpoint1_ingress1,
    input stream_pin_endpoint2_available,
    input stream_pin_endpoint2_handshake,
    output stream_pin_endpoint2_consume,
    input stream_pin_endpoint2_drained,
    input stream_pin_endpoint2_valid,
    output stream_pin_endpoint2_ready,
    output [5:0] stream_pin_endpoint2_reserved,
    output stream_pin_endpoint2_quota,
    output stream_pin_endpoint2_enqueue,
    output [5:0] stream_pin_endpoint2_release,
    output stream_pin_endpoint2_publication,
    input stream_pin_endpoint2_available_next,
    output [5:0] stream_pin_endpoint2_reserved_next,
    output stream_pin_endpoint2_quota_next,
    output [31:0] stream_pin_endpoint2_field0,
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
    output [31:0] stream_pin_endpoint3_field0,
    output stream_pin_endpoint3_field1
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
    string siderix_stream_m_axis_dac;
    string siderix_stream_m_axis_iq;
    `endif
    // M14 kernel interface contract:
//   param `s_axis_cfg` (in, stream [64b, 2 field(s), 8B storage], axis, data=64b) → stream `s_axis_cfg`
//   param `s_axis_adc` (in, stream [64b, 2 field(s), 8B storage], axis, data=64b) → stream `s_axis_adc`
//   param `m_axis_dac` (out, stream [32b, 1 field(s), 4B storage], axis, data=32b) → stream `m_axis_dac`
//   param `m_axis_iq` (out, stream [32b, 1 field(s), 4B storage], axis, data=32b, TLAST) → stream `m_axis_iq`
//   control: ap_ctrl on axilite_subordinate (M14 stub: direct ports)

reg blk1000003_admission_first_q = 1'd1;
reg blk1000003_token_first_s0 = 1'd0;
reg blk1000003_token_first_s1 = 1'd0;
reg blk1000003_token_first_s2 = 1'd0;
reg blk1000003_token_first_s3 = 1'd0;
reg blk1000003_token_first_s4 = 1'd0;
reg blk1000003_token_first_s5 = 1'd0;
reg blk1000003_token_first_s6 = 1'd0;
reg blk1000003_token_first_s7 = 1'd0;
reg blk1000003_token_first_s8 = 1'd0;
reg blk1000003_token_first_s9 = 1'd0;
reg blk1000003_token_first_s10 = 1'd0;
reg blk1000003_token_first_s11 = 1'd0;
reg blk1000003_token_first_s12 = 1'd0;
reg blk1000003_token_first_s13 = 1'd0;
reg blk1000003_token_first_s14 = 1'd0;
reg blk1000003_token_first_s15 = 1'd0;
reg blk1000003_token_first_s16 = 1'd0;
reg blk1000003_token_first_s17 = 1'd0;
reg blk1000003_token_first_s18 = 1'd0;
reg blk1000003_token_first_s19 = 1'd0;
reg blk1000003_token_first_s20 = 1'd0;
reg blk1000003_token_first_s21 = 1'd0;
reg blk1000003_token_first_s22 = 1'd0;
reg blk1000003_token_first_s23 = 1'd0;
reg blk1000003_token_first_s24 = 1'd0;
reg blk1000003_token_first_s25 = 1'd0;
reg blk1000003_token_first_s26 = 1'd0;
reg blk1000003_token_first_s27 = 1'd0;
reg blk1000003_token_first_s28 = 1'd0;
reg blk1000003_token_first_s29 = 1'd0;
reg blk1000003_token_first_s30 = 1'd0;
reg blk1000003_token_first_s31 = 1'd0;
reg blk1000003_token_first_s32 = 1'd0;
reg blk1000003_token_first_s33 = 1'd0;
reg blk1000003_token_first_s34 = 1'd0;
reg blk1000003_token_first_s35 = 1'd0;
reg blk1000003_token_first_s36 = 1'd0;
reg blk1000003_token_first_s37 = 1'd0;
reg blk1000003_token_first_s38 = 1'd0;
reg blk1000003_token_first_s39 = 1'd0;
reg blk1000003_token_last_token_s0 = 1'd0;
reg blk1000003_token_last_token_s1 = 1'd0;
reg blk1000003_token_last_token_s2 = 1'd0;
reg blk1000003_token_last_token_s3 = 1'd0;
reg blk1000003_token_last_token_s4 = 1'd0;
reg blk1000003_token_last_token_s5 = 1'd0;
reg blk1000003_token_last_token_s6 = 1'd0;
reg blk1000003_token_last_token_s7 = 1'd0;
reg blk1000003_token_last_token_s8 = 1'd0;
reg blk1000003_token_last_token_s9 = 1'd0;
reg blk1000003_token_last_token_s10 = 1'd0;
reg blk1000003_token_last_token_s11 = 1'd0;
reg blk1000003_token_last_token_s12 = 1'd0;
reg blk1000003_token_last_token_s13 = 1'd0;
reg blk1000003_token_last_token_s14 = 1'd0;
reg blk1000003_token_last_token_s15 = 1'd0;
reg blk1000003_token_last_token_s16 = 1'd0;
reg blk1000003_token_last_token_s17 = 1'd0;
reg blk1000003_token_last_token_s18 = 1'd0;
reg blk1000003_token_last_token_s19 = 1'd0;
reg blk1000003_token_last_token_s20 = 1'd0;
reg blk1000003_token_last_token_s21 = 1'd0;
reg blk1000003_token_last_token_s22 = 1'd0;
reg blk1000003_token_last_token_s23 = 1'd0;
reg blk1000003_token_last_token_s24 = 1'd0;
reg blk1000003_token_last_token_s25 = 1'd0;
reg blk1000003_token_last_token_s26 = 1'd0;
reg blk1000003_token_last_token_s27 = 1'd0;
reg blk1000003_token_last_token_s28 = 1'd0;
reg blk1000003_token_last_token_s29 = 1'd0;
reg blk1000003_token_last_token_s30 = 1'd0;
reg blk1000003_token_last_token_s31 = 1'd0;
reg blk1000003_token_last_token_s32 = 1'd0;
reg blk1000003_token_last_token_s33 = 1'd0;
reg blk1000003_token_last_token_s34 = 1'd0;
reg blk1000003_token_last_token_s35 = 1'd0;
reg blk1000003_token_last_token_s36 = 1'd0;
reg blk1000003_token_last_token_s37 = 1'd0;
reg blk1000003_token_last_token_s38 = 1'd0;
reg blk1000003_token_last_token_s39 = 1'd0;
reg blk1000003_r0_pending_q = 1'd1;
reg [31:0] pipeline_b3_v4106_g1_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g2_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g3_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g4_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g5_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g6_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g7_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g8_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g9_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g10_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g11_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g12_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g13_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g14_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g15_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g16_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g17_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g18_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g19_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g20_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g21_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g22_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g23_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g24_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g25_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g26_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g27_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g28_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g29_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g30_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g31_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g32_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g33_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g34_q = 32'd0;
reg [31:0] pipeline_b3_v4106_g35_q = 32'd0;
reg launch_seen_q = 1'd0;
reg blk1000001_r0_token_q = 1'd0;
reg blk1000002_r0_token_q = 1'd0;
reg blk1000003_r0_token_q = 1'd0;
reg [39:0] blk1000003_valid_q = 40'd0;
reg [24:0] blk1000003_admission_index_q = 25'd0;
reg blk1000003_admission_started_q = 1'd0;
reg blk1000004_r0_token_q = 1'd0;
reg blk1000005_r0_token_q = 1'd0;
reg [1:0] input_home_p0_count = 2'd0;
reg [31:0] input_home_p0_f0_r0 = 32'd0;
reg [31:0] input_home_p0_f0_r1 = 32'd0;
reg [31:0] input_home_p0_f1_r0 = 32'd0;
reg [31:0] input_home_p0_f1_r1 = 32'd0;
reg endpoint0_ready_q = 1'd0;
reg stream_capture_b3_c0_p1_full_r0 = 1'd0;
reg input_capture_p1_owner_q = 1'd0;
reg endpoint1_ready_q = 1'd0;
reg [5:0] stream_reserved_p2 = 6'd0;
reg [4:0] scalar_stage_r0 = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_next_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age0_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age1_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age2_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age3_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age4_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age5_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age6_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age7_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age8_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age9_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age10_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age11_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age12_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age13_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age14_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age15_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age16_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age17_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age18_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age19_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age20_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age21_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age22_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age23_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age24_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age25_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age26_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age27_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age28_q = 5'd0;
reg [4:0] capture_b3_c0_s1_enable_source_r0_age29_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_next_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age0_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age1_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age2_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age3_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age4_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age5_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age6_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age7_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age8_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age9_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age10_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age11_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age12_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age13_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age14_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age15_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age16_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age17_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age18_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age19_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age20_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age21_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age22_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age23_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age24_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age25_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age26_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age27_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age28_q = 5'd0;
reg [4:0] capture_b3_c0_s2_enable_source_r0_age29_q = 5'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_next_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age0_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age1_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age2_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age3_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age4_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age5_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age6_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age7_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age8_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age9_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age10_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age11_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age12_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age13_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age14_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age15_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age16_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age17_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age18_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age19_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age20_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age21_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age22_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age23_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age24_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age25_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age26_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age27_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age28_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age29_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age30_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age31_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age32_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age33_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age34_q = 6'd0;
reg [5:0] capture_b3_c0_s6_enable_source_r0_age35_q = 6'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_next_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age0_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age1_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age2_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age3_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age4_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age5_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age6_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age7_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age8_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age9_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age10_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age11_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age12_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age13_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age14_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age15_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age16_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age17_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age18_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age19_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age20_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age21_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age22_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age23_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age24_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age25_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age26_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age27_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age28_q = 5'd0;
reg [4:0] capture_b3_c1_s0_enable_source_r0_age29_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_next_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age0_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age1_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age2_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age3_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age4_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age5_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age6_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age7_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age8_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age9_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age10_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age11_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age12_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age13_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age14_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age15_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age16_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age17_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age18_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age19_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age20_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age21_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age22_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age23_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age24_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age25_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age26_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age27_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age28_q = 5'd0;
reg [4:0] capture_b3_c1_s6_enable_source_r0_age29_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_next_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age0_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age1_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age2_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age3_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age4_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age5_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age6_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age7_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age8_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age9_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age10_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age11_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age12_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age13_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age14_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age15_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age16_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age17_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age18_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age19_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age20_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age21_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age22_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age23_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age24_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age25_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age26_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age27_q = 5'd0;
reg [4:0] capture_b3_c1_s19_enable_source_r0_age28_q = 5'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_next_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age0_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age1_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age2_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age3_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age4_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age5_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age6_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age7_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age8_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age9_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age10_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age11_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age12_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age13_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age14_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age15_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age16_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age17_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age18_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age19_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age20_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age21_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age22_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age23_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age24_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age25_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age26_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age27_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age28_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age29_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age30_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age31_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age32_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age33_q = 6'd0;
reg [5:0] capture_b3_c1_s21_enable_source_r0_age34_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_next_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age0_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age1_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age2_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age3_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age4_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age5_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age6_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age7_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age8_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age9_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age10_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age11_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age12_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age13_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age14_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age15_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age16_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age17_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age18_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age19_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age20_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age21_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age22_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age23_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age24_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age25_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age26_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age27_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age28_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age29_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age30_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age31_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age32_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age33_q = 6'd0;
reg [5:0] capture_b3_c1_s22_enable_source_r0_age34_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_next_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age0_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age1_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age2_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age3_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age4_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age5_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age6_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age7_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age8_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age9_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age10_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age11_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age12_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age13_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age14_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age15_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age16_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age17_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age18_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age19_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age20_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age21_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age22_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age23_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age24_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age25_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age26_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age27_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age28_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age29_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age30_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age31_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age32_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age33_q = 6'd0;
reg [5:0] capture_b3_c1_s24_enable_source_r0_age34_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_next_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age0_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age1_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age2_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age3_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age4_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age5_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age6_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age7_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age8_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age9_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age10_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age11_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age12_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age13_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age14_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age15_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age16_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age17_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age18_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age19_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age20_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age21_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age22_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age23_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age24_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age25_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age26_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age27_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age28_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age29_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age30_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age31_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age32_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age33_q = 6'd0;
reg [5:0] capture_b3_c1_s25_enable_source_r0_age34_q = 6'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_next_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age0_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age1_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age2_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age3_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age4_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age5_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age6_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age7_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age8_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age9_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age10_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age11_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age12_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age13_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age14_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age15_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age16_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age17_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age18_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age19_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age20_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age21_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age22_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age23_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age24_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age25_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age26_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age27_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age28_q = 5'd0;
reg [4:0] capture_b3_c2_s5_enable_source_r0_age29_q = 5'd0;
reg capture_b3_c3_s14_enable_source_r0_next_q = 1'd0;
reg capture_b3_c3_s14_enable_source_r0_age0_q = 1'd0;
reg capture_b3_c3_s14_enable_source_r0_age1_q = 1'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_next_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age0_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age1_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age2_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age3_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age4_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age5_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age6_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age7_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age8_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age9_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age10_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age11_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age12_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age13_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age14_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age15_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age16_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age17_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age18_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age19_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age20_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age21_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age22_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age23_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age24_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age25_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age26_q = 5'd0;
reg [4:0] capture_b3_c4_s0_enable_source_r0_age27_q = 5'd0;
reg capture_b3_c4_s13_enable_source_r0_next_q = 1'd0;
reg capture_b3_c4_s13_enable_source_r0_age0_q = 1'd0;
reg capture_b3_c4_s13_enable_source_r0_age1_q = 1'd0;
reg capture_b3_c4_s14_enable_source_r0_next_q = 1'd0;
reg capture_b3_c4_s14_enable_source_r0_age0_q = 1'd0;
reg capture_b3_c4_s14_enable_source_r0_age1_q = 1'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_next_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age0_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age1_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age2_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age3_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age4_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age5_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age6_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age7_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age8_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age9_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age10_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age11_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age12_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age13_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age14_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age15_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age16_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age17_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age18_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age19_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age20_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age21_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age22_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age23_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age24_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age25_q = 5'd0;
reg [4:0] capture_b3_c5_s2_enable_source_r0_age26_q = 5'd0;
reg capture_b3_c5_s5_enable_source_r0_next_q = 1'd0;
reg capture_b3_c5_s5_enable_source_r0_age0_q = 1'd0;
reg capture_b3_c5_s5_enable_source_r0_age1_q = 1'd0;
reg capture_b3_c5_s6_enable_source_r0_next_q = 1'd0;
reg capture_b3_c5_s6_enable_source_r0_age0_q = 1'd0;
reg capture_b3_c5_s6_enable_source_r0_age1_q = 1'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_next_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age0_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age1_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age2_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age3_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age4_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age5_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age6_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age7_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age8_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age9_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age10_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age11_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age12_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age13_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age14_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age15_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age16_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age17_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age18_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age19_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age20_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age21_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age22_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age23_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age24_q = 5'd0;
reg [4:0] capture_b3_c5_s8_enable_source_r0_age25_q = 5'd0;
reg capture_b3_c6_s11_enable_source_r0_next_q = 1'd0;
reg capture_b3_c6_s11_enable_source_r0_age0_q = 1'd0;
reg capture_b3_c6_s11_enable_source_r0_age1_q = 1'd0;
reg capture_b3_c6_s12_enable_source_r0_next_q = 1'd0;
reg capture_b3_c6_s12_enable_source_r0_age0_q = 1'd0;
reg capture_b3_c6_s12_enable_source_r0_age1_q = 1'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_next_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age0_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age1_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age2_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age3_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age4_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age5_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age6_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age7_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age8_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age9_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age10_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age11_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age12_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age13_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age14_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age15_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age16_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age17_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age18_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age19_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age20_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age21_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age22_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age23_q = 5'd0;
reg [4:0] capture_b3_c7_s1_enable_source_r0_age24_q = 5'd0;
reg capture_b3_c7_s4_enable_source_r0_next_q = 1'd0;
reg capture_b3_c7_s4_enable_source_r0_age0_q = 1'd0;
reg capture_b3_c7_s4_enable_source_r0_age1_q = 1'd0;
reg capture_b3_c7_s5_enable_source_r0_next_q = 1'd0;
reg capture_b3_c7_s5_enable_source_r0_age0_q = 1'd0;
reg capture_b3_c7_s5_enable_source_r0_age1_q = 1'd0;
reg capture_b3_c7_s10_enable_source_r0_next_q = 1'd0;
reg capture_b3_c7_s10_enable_source_r0_age0_q = 1'd0;
reg capture_b3_c7_s10_enable_source_r0_age1_q = 1'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_next_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age0_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age1_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age2_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age3_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age4_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age5_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age6_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age7_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age8_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age9_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age10_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age11_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age12_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age13_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age14_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age15_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age16_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age17_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age18_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age19_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age20_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age21_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age22_q = 5'd0;
reg [4:0] capture_b3_c9_s1_enable_source_r0_age23_q = 5'd0;
reg capture_b3_c9_s4_enable_source_r0_next_q = 1'd0;
reg capture_b3_c9_s4_enable_source_r0_age0_q = 1'd0;
reg capture_b3_c9_s4_enable_source_r0_age1_q = 1'd0;
reg capture_b3_c9_s5_enable_source_r0_next_q = 1'd0;
reg capture_b3_c9_s5_enable_source_r0_age0_q = 1'd0;
reg capture_b3_c9_s5_enable_source_r0_age1_q = 1'd0;
reg [2:0] capture_b3_c9_s7_enable_source_r0_next_q = 3'd0;
reg [2:0] capture_b3_c9_s7_enable_source_r0_age0_q = 3'd0;
reg [2:0] capture_b3_c9_s7_enable_source_r0_age1_q = 3'd0;
reg [2:0] capture_b3_c9_s7_enable_source_r0_age2_q = 3'd0;
reg [2:0] capture_b3_c9_s7_enable_source_r0_age3_q = 3'd0;
reg [2:0] capture_b3_c9_s7_enable_source_r0_age4_q = 3'd0;
reg [1:0] capture_b3_c9_s14_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b3_c9_s14_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b3_c9_s14_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b3_c9_s14_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b3_c9_s15_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b3_c9_s15_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b3_c9_s15_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b3_c9_s15_enable_source_r0_age2_q = 2'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_next_q = 5'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_age0_q = 5'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_age1_q = 5'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_age2_q = 5'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_age3_q = 5'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_age4_q = 5'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_age5_q = 5'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_age6_q = 5'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_age7_q = 5'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_age8_q = 5'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_age9_q = 5'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_age10_q = 5'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_age11_q = 5'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_age12_q = 5'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_age13_q = 5'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_age14_q = 5'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_age15_q = 5'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_age16_q = 5'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_age17_q = 5'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_age18_q = 5'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_age19_q = 5'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_age20_q = 5'd0;
reg [4:0] capture_b3_c11_s2_enable_source_r0_age21_q = 5'd0;
reg [1:0] capture_b3_c11_s5_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b3_c11_s5_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b3_c11_s5_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b3_c11_s5_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b3_c11_s6_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b3_c11_s6_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b3_c11_s6_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b3_c11_s6_enable_source_r0_age2_q = 2'd0;
reg capture_b3_c12_s10_enable_source_r0_next_q = 1'd0;
reg capture_b3_c12_s10_enable_source_r0_age0_q = 1'd0;
reg capture_b3_c12_s10_enable_source_r0_age1_q = 1'd0;
reg capture_b3_c12_s11_enable_source_r0_next_q = 1'd0;
reg capture_b3_c12_s11_enable_source_r0_age0_q = 1'd0;
reg capture_b3_c12_s11_enable_source_r0_age1_q = 1'd0;
reg [4:0] capture_b3_c14_s0_enable_source_r0_next_q = 5'd0;
reg [4:0] capture_b3_c14_s0_enable_source_r0_age0_q = 5'd0;
reg [4:0] capture_b3_c14_s0_enable_source_r0_age1_q = 5'd0;
reg [4:0] capture_b3_c14_s0_enable_source_r0_age2_q = 5'd0;
reg [4:0] capture_b3_c14_s0_enable_source_r0_age3_q = 5'd0;
reg [4:0] capture_b3_c14_s0_enable_source_r0_age4_q = 5'd0;
reg [4:0] capture_b3_c14_s0_enable_source_r0_age5_q = 5'd0;
reg [4:0] capture_b3_c14_s0_enable_source_r0_age6_q = 5'd0;
reg [4:0] capture_b3_c14_s0_enable_source_r0_age7_q = 5'd0;
reg [4:0] capture_b3_c14_s0_enable_source_r0_age8_q = 5'd0;
reg [4:0] capture_b3_c14_s0_enable_source_r0_age9_q = 5'd0;
reg [4:0] capture_b3_c14_s0_enable_source_r0_age10_q = 5'd0;
reg [4:0] capture_b3_c14_s0_enable_source_r0_age11_q = 5'd0;
reg [4:0] capture_b3_c14_s0_enable_source_r0_age12_q = 5'd0;
reg [4:0] capture_b3_c14_s0_enable_source_r0_age13_q = 5'd0;
reg [4:0] capture_b3_c14_s0_enable_source_r0_age14_q = 5'd0;
reg [4:0] capture_b3_c14_s0_enable_source_r0_age15_q = 5'd0;
reg [4:0] capture_b3_c14_s0_enable_source_r0_age16_q = 5'd0;
reg [4:0] capture_b3_c14_s0_enable_source_r0_age17_q = 5'd0;
reg [4:0] capture_b3_c14_s0_enable_source_r0_age18_q = 5'd0;
reg capture_b3_c14_s3_enable_source_r0_next_q = 1'd0;
reg capture_b3_c14_s3_enable_source_r0_age0_q = 1'd0;
reg capture_b3_c14_s3_enable_source_r0_age1_q = 1'd0;
reg [1:0] capture_b3_c14_s4_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b3_c14_s4_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b3_c14_s4_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b3_c14_s4_enable_source_r0_age2_q = 2'd0;
reg [3:0] capture_b3_c14_s8_enable_source_r0_next_q = 4'd0;
reg [3:0] capture_b3_c14_s8_enable_source_r0_age0_q = 4'd0;
reg [3:0] capture_b3_c14_s8_enable_source_r0_age1_q = 4'd0;
reg [3:0] capture_b3_c14_s8_enable_source_r0_age2_q = 4'd0;
reg [3:0] capture_b3_c14_s8_enable_source_r0_age3_q = 4'd0;
reg [3:0] capture_b3_c14_s8_enable_source_r0_age4_q = 4'd0;
reg [3:0] capture_b3_c14_s8_enable_source_r0_age5_q = 4'd0;
reg [3:0] capture_b3_c14_s8_enable_source_r0_age6_q = 4'd0;
reg [3:0] capture_b3_c14_s8_enable_source_r0_age7_q = 4'd0;
reg [3:0] capture_b3_c14_s8_enable_source_r0_age8_q = 4'd0;
reg [3:0] capture_b3_c14_s8_enable_source_r0_age9_q = 4'd0;
reg [3:0] capture_b3_c14_s8_enable_source_r0_age10_q = 4'd0;
reg [3:0] capture_b3_c14_s8_enable_source_r0_age11_q = 4'd0;
reg [3:0] capture_b3_c14_s8_enable_source_r0_age12_q = 4'd0;
reg [3:0] capture_b3_c14_s8_enable_source_r0_age13_q = 4'd0;
reg [3:0] capture_b3_c14_s8_enable_source_r0_age14_q = 4'd0;
reg [3:0] capture_b3_c14_s8_enable_source_r0_age15_q = 4'd0;
reg [1:0] capture_b3_c14_s15_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b3_c14_s15_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b3_c14_s15_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b3_c14_s15_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b3_c14_s16_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b3_c14_s16_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b3_c14_s16_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b3_c14_s16_enable_source_r0_age2_q = 2'd0;
reg [4:0] capture_b3_c16_s3_enable_source_r0_next_q = 5'd0;
reg [4:0] capture_b3_c16_s3_enable_source_r0_age0_q = 5'd0;
reg [4:0] capture_b3_c16_s3_enable_source_r0_age1_q = 5'd0;
reg [4:0] capture_b3_c16_s3_enable_source_r0_age2_q = 5'd0;
reg [4:0] capture_b3_c16_s3_enable_source_r0_age3_q = 5'd0;
reg [4:0] capture_b3_c16_s3_enable_source_r0_age4_q = 5'd0;
reg [4:0] capture_b3_c16_s3_enable_source_r0_age5_q = 5'd0;
reg [4:0] capture_b3_c16_s3_enable_source_r0_age6_q = 5'd0;
reg [4:0] capture_b3_c16_s3_enable_source_r0_age7_q = 5'd0;
reg [4:0] capture_b3_c16_s3_enable_source_r0_age8_q = 5'd0;
reg [4:0] capture_b3_c16_s3_enable_source_r0_age9_q = 5'd0;
reg [4:0] capture_b3_c16_s3_enable_source_r0_age10_q = 5'd0;
reg [4:0] capture_b3_c16_s3_enable_source_r0_age11_q = 5'd0;
reg [4:0] capture_b3_c16_s3_enable_source_r0_age12_q = 5'd0;
reg [4:0] capture_b3_c16_s3_enable_source_r0_age13_q = 5'd0;
reg [4:0] capture_b3_c16_s3_enable_source_r0_age14_q = 5'd0;
reg [4:0] capture_b3_c16_s3_enable_source_r0_age15_q = 5'd0;
reg [4:0] capture_b3_c16_s3_enable_source_r0_age16_q = 5'd0;
reg [1:0] capture_b3_c16_s6_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b3_c16_s6_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b3_c16_s6_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b3_c16_s6_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b3_c16_s6_enable_source_r0_age3_q = 2'd0;
reg [1:0] capture_b3_c17_s0_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b3_c17_s0_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b3_c17_s0_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b3_c17_s0_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b3_c17_s10_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b3_c17_s10_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b3_c17_s10_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b3_c17_s10_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b3_c17_s11_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b3_c17_s11_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b3_c17_s11_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b3_c17_s11_enable_source_r0_age2_q = 2'd0;
reg [3:0] capture_b3_c19_s3_enable_source_r0_next_q = 4'd0;
reg [3:0] capture_b3_c19_s3_enable_source_r0_age0_q = 4'd0;
reg [3:0] capture_b3_c19_s3_enable_source_r0_age1_q = 4'd0;
reg [3:0] capture_b3_c19_s3_enable_source_r0_age2_q = 4'd0;
reg [3:0] capture_b3_c19_s3_enable_source_r0_age3_q = 4'd0;
reg [3:0] capture_b3_c19_s3_enable_source_r0_age4_q = 4'd0;
reg [3:0] capture_b3_c19_s3_enable_source_r0_age5_q = 4'd0;
reg [3:0] capture_b3_c19_s3_enable_source_r0_age6_q = 4'd0;
reg [3:0] capture_b3_c19_s3_enable_source_r0_age7_q = 4'd0;
reg [3:0] capture_b3_c19_s3_enable_source_r0_age8_q = 4'd0;
reg [3:0] capture_b3_c19_s3_enable_source_r0_age9_q = 4'd0;
reg [3:0] capture_b3_c19_s3_enable_source_r0_age10_q = 4'd0;
reg [3:0] capture_b3_c19_s3_enable_source_r0_age11_q = 4'd0;
reg [3:0] capture_b3_c19_s3_enable_source_r0_age12_q = 4'd0;
reg [3:0] capture_b3_c19_s3_enable_source_r0_age13_q = 4'd0;
reg [3:0] capture_b3_c19_s3_enable_source_r0_age14_q = 4'd0;
reg [1:0] capture_b3_c19_s6_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b3_c19_s6_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b3_c19_s6_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b3_c19_s6_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b3_c19_s6_enable_source_r0_age3_q = 2'd0;
reg [1:0] capture_b3_c20_s0_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b3_c20_s0_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b3_c20_s0_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b3_c20_s0_enable_source_r0_age2_q = 2'd0;
reg [3:0] capture_b3_c20_s4_enable_source_r0_next_q = 4'd0;
reg [3:0] capture_b3_c20_s4_enable_source_r0_age0_q = 4'd0;
reg [3:0] capture_b3_c20_s4_enable_source_r0_age1_q = 4'd0;
reg [3:0] capture_b3_c20_s4_enable_source_r0_age2_q = 4'd0;
reg [3:0] capture_b3_c20_s4_enable_source_r0_age3_q = 4'd0;
reg [3:0] capture_b3_c20_s4_enable_source_r0_age4_q = 4'd0;
reg [3:0] capture_b3_c20_s4_enable_source_r0_age5_q = 4'd0;
reg [3:0] capture_b3_c20_s4_enable_source_r0_age6_q = 4'd0;
reg [3:0] capture_b3_c20_s4_enable_source_r0_age7_q = 4'd0;
reg [3:0] capture_b3_c20_s4_enable_source_r0_age8_q = 4'd0;
reg [3:0] capture_b3_c20_s4_enable_source_r0_age9_q = 4'd0;
reg [1:0] capture_b3_c20_s11_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b3_c20_s11_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b3_c20_s11_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b3_c20_s11_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b3_c20_s12_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b3_c20_s12_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b3_c20_s12_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b3_c20_s12_enable_source_r0_age2_q = 2'd0;
reg [3:0] capture_b3_c23_s0_enable_source_r0_next_q = 4'd0;
reg [3:0] capture_b3_c23_s0_enable_source_r0_age0_q = 4'd0;
reg [3:0] capture_b3_c23_s0_enable_source_r0_age1_q = 4'd0;
reg [3:0] capture_b3_c23_s0_enable_source_r0_age2_q = 4'd0;
reg [3:0] capture_b3_c23_s0_enable_source_r0_age3_q = 4'd0;
reg [3:0] capture_b3_c23_s0_enable_source_r0_age4_q = 4'd0;
reg [3:0] capture_b3_c23_s0_enable_source_r0_age5_q = 4'd0;
reg [3:0] capture_b3_c23_s0_enable_source_r0_age6_q = 4'd0;
reg [3:0] capture_b3_c23_s0_enable_source_r0_age7_q = 4'd0;
reg [3:0] capture_b3_c23_s0_enable_source_r0_age8_q = 4'd0;
reg [3:0] capture_b3_c23_s0_enable_source_r0_age9_q = 4'd0;
reg [3:0] capture_b3_c23_s0_enable_source_r0_age10_q = 4'd0;
reg [2:0] capture_b3_c23_s3_enable_source_r0_next_q = 3'd0;
reg [2:0] capture_b3_c23_s3_enable_source_r0_age0_q = 3'd0;
reg [2:0] capture_b3_c23_s3_enable_source_r0_age1_q = 3'd0;
reg [2:0] capture_b3_c23_s3_enable_source_r0_age2_q = 3'd0;
reg [2:0] capture_b3_c23_s3_enable_source_r0_age3_q = 3'd0;
reg [2:0] capture_b3_c23_s3_enable_source_r0_age4_q = 3'd0;
reg [2:0] capture_b3_c23_s3_enable_source_r0_age5_q = 3'd0;
reg [2:0] capture_b3_c23_s3_enable_source_r0_age6_q = 3'd0;
reg [1:0] capture_b3_c23_s4_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b3_c23_s4_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b3_c23_s4_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b3_c23_s4_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b3_c23_s13_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b3_c23_s13_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b3_c23_s13_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b3_c23_s13_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b3_c23_s13_enable_source_r0_age3_q = 2'd0;
reg [1:0] capture_b3_c23_s14_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b3_c23_s14_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b3_c23_s14_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b3_c23_s14_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b3_c23_s14_enable_source_r0_age3_q = 2'd0;
reg [2:0] capture_b3_c26_s2_enable_source_r0_next_q = 3'd0;
reg [2:0] capture_b3_c26_s2_enable_source_r0_age0_q = 3'd0;
reg [2:0] capture_b3_c26_s2_enable_source_r0_age1_q = 3'd0;
reg [2:0] capture_b3_c26_s2_enable_source_r0_age2_q = 3'd0;
reg [2:0] capture_b3_c26_s2_enable_source_r0_age3_q = 3'd0;
reg [2:0] capture_b3_c26_s2_enable_source_r0_age4_q = 3'd0;
reg [2:0] capture_b3_c26_s2_enable_source_r0_age5_q = 3'd0;
reg [2:0] capture_b3_c26_s2_enable_source_r0_age6_q = 3'd0;
reg [2:0] capture_b3_c26_s2_enable_source_r0_age7_q = 3'd0;
reg [1:0] capture_b3_c26_s5_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b3_c26_s5_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b3_c26_s5_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b3_c26_s5_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b3_c26_s5_enable_source_r0_age3_q = 2'd0;
reg [1:0] capture_b3_c27_s10_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b3_c27_s10_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b3_c27_s10_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b3_c27_s10_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b3_c27_s11_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b3_c27_s11_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b3_c27_s11_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b3_c27_s11_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b3_c30_s1_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b3_c30_s1_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b3_c30_s1_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b3_c30_s1_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b3_c30_s1_enable_source_r0_age3_q = 2'd0;
reg [2:0] capture_b3_c30_s18_enable_source_r0_next_q = 3'd0;
reg [2:0] capture_b3_c30_s18_enable_source_r0_age0_q = 3'd0;
reg [2:0] capture_b3_c30_s18_enable_source_r0_age1_q = 3'd0;
reg [2:0] capture_b3_c30_s18_enable_source_r0_age2_q = 3'd0;
reg [2:0] capture_b3_c30_s18_enable_source_r0_age3_q = 3'd0;
reg [2:0] capture_b3_c30_s18_enable_source_r0_age4_q = 3'd0;
reg [2:0] capture_b3_c30_s19_enable_source_r0_next_q = 3'd0;
reg [2:0] capture_b3_c30_s19_enable_source_r0_age0_q = 3'd0;
reg [2:0] capture_b3_c30_s19_enable_source_r0_age1_q = 3'd0;
reg [2:0] capture_b3_c30_s19_enable_source_r0_age2_q = 3'd0;
reg [2:0] capture_b3_c30_s19_enable_source_r0_age3_q = 3'd0;
reg [2:0] capture_b3_c30_s19_enable_source_r0_age4_q = 3'd0;
reg [31:0] pipeline_b3_v4106_g0_q = 32'd0;
reg [24:0] pipeline_b3_v4107_g0_q = 25'd0;
reg [3:0] pipeline_b3_v4108_g0_q = 4'd0;
reg [31:0] pipeline_b3_v4109_g0_q = 32'd0;
reg [31:0] pipeline_b3_v4110_g0_q = 32'd0;
reg [31:0] pipeline_b3_v4111_g0_q = 32'd0;
reg [31:0] pipeline_b3_v4112_g0_q = 32'd0;
reg [31:0] pipeline_b3_v4113_g0_q = 32'd0;
reg [31:0] pipeline_b3_v4114_g0_q = 32'd0;
reg [31:0] pipeline_b3_v4115_g0_q = 32'd0;
reg [31:0] pipeline_b3_v4116_g0_q = 32'd0;
reg [31:0] pipeline_b3_v4117_g0_q = 32'd0;
reg [31:0] pipeline_b3_v4118_g0_q = 32'd0;
reg [31:0] pipeline_b3_v4119_g0_q = 32'd0;
reg [31:0] pipeline_b3_v4120_g0_q = 32'd0;
reg [31:0] pipeline_b3_v4121_g0_q = 32'd0;
reg [31:0] pipeline_b3_v4122_g0_q = 32'd0;
reg [31:0] pipeline_b3_v4123_g0_q = 32'd0;
reg [31:0] pipeline_b3_v4124_g0_q = 32'd0;
reg [31:0] pipeline_b3_v4197_g0_q = 32'd0;
reg [31:0] pipeline_b3_v4198_g0_q = 32'd0;
wire blk1000001_r0_live = blk1000001_r0_token_q;
wire blk1000001_r0_c0_active = (blk1000001_r0_live & (!scalar_stage_r0[0]));
wire blk1000001_r0_c1_active = (blk1000001_r0_live & ($unsigned({{63{1'b0}}, scalar_stage_r0[0]}) == $unsigned(64'd1)));
wire blk1000001_r0_c2_active = (blk1000001_r0_live & ($unsigned({{63{1'b0}}, scalar_stage_r0[0]}) == $unsigned(64'd2)));
wire blk1000001_r0_c0_commit;
wire blk1000001_r0_c1_commit;
wire [2:0] blk1000001_commit = {blk1000001_r0_c2_active, blk1000001_r0_c1_commit, blk1000001_r0_c0_commit};
wire [7:0] direct_out_b1000001_c1_s0_use_e1_exclude_c1_s0;
wire [23:0] direct_out_b1000001_c1_s1_use_e1_exclude_c1_s1;
wire [24:0] direct_out_b1000001_c1_s2_use_e1_exclude_c1_s2 = ({{17{1'b0}}, direct_out_b1000001_c1_s0_use_e1_exclude_c1_s0} + {{1{1'b0}}, direct_out_b1000001_c1_s1_use_e1_exclude_c1_s1});
wire blk1000001_c1_branch_use_e1 = (!(|{{7{1'b0}}, direct_out_b1000001_c1_s2_use_e1_exclude_c1_s2}));
wire blk1000002_r0_live = blk1000002_r0_token_q;
wire [1:0] blk1000002_commit = {1'd0, blk1000002_r0_live};
wire [1:0] direct_out_b1000002_c0_s0_use_e0_exclude_c0_s0;
wire direct_out_b1000002_c0_s1_use_e0_exclude_c0_s1;
wire direct_out_b1000002_c0_s2_use_e0_exclude_c0_s2;
wire direct_out_b1000002_c0_s3_use_e0_exclude_c0_s3 = (direct_out_b1000002_c0_s2_use_e0_exclude_c0_s2 & direct_out_b1000002_c0_s1_use_e0_exclude_c0_s1);
wire direct_out_b1000002_c0_s4_use_e0_exclude_c0_s4 = (!(|{{30{1'b0}}, direct_out_b1000002_c0_s0_use_e0_exclude_c0_s0}));
wire direct_out_b1000002_c0_s5_use_e0_exclude_c0_s5 = (direct_out_b1000002_c0_s3_use_e0_exclude_c0_s3 & direct_out_b1000002_c0_s4_use_e0_exclude_c0_s4);
wire [30:0] direct_out_b1000002_c0_s6_use_e0_exclude_c0_s6;
wire direct_out_b1000002_c0_s7_use_e0_exclude_c0_s7 = direct_out_b1000002_c0_s6_use_e0_exclude_c0_s6[0];
wire direct_out_b1000002_c0_s8_use_e0_exclude_c0_s8 = (direct_out_b1000002_c0_s3_use_e0_exclude_c0_s3 & direct_out_b1000002_c0_s7_use_e0_exclude_c0_s7);
wire [15:0] direct_out_b1000002_c0_s11_use_e0_exclude_c0_s11;
wire [14:0] direct_out_b1000002_c0_s12_use_e0_exclude_c0_s12 = direct_out_b1000002_c0_s11_use_e0_exclude_c0_s11[14:0];
wire [24:0] blk1000003_admission_next_use_e0 = ((blk1000003_admission_started_q ? blk1000003_admission_index_q : 25'd0) + 25'd1);
wire blk1000003_admission_first = blk1000003_admission_first_q;
wire blk1000003_r0_preparation;
wire blk1000003_r0_admit;
wire blk1000003_r0_preparation_next;
wire blk1000003_r0_drain_last = blk1000003_token_last_token_s38;
wire blk1000003_r0_live = blk1000003_r0_token_q;
wire blk1000003_r0_c1_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd0) & 1'b1) != 1'b0));
wire blk1000003_r0_c2_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd1) & 1'b1) != 1'b0));
wire blk1000003_r0_c3_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd2) & 1'b1) != 1'b0));
wire blk1000003_r0_c4_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd3) & 1'b1) != 1'b0));
wire blk1000003_r0_c5_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd4) & 1'b1) != 1'b0));
wire blk1000003_r0_c6_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd5) & 1'b1) != 1'b0));
wire blk1000003_r0_c7_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd6) & 1'b1) != 1'b0));
wire blk1000003_r0_c8_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd7) & 1'b1) != 1'b0));
wire blk1000003_r0_c9_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd8) & 1'b1) != 1'b0));
wire blk1000003_r0_c10_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd9) & 1'b1) != 1'b0));
wire blk1000003_r0_c11_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd10) & 1'b1) != 1'b0));
wire blk1000003_r0_c12_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd11) & 1'b1) != 1'b0));
wire blk1000003_r0_c13_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd12) & 1'b1) != 1'b0));
wire blk1000003_r0_c14_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd13) & 1'b1) != 1'b0));
wire blk1000003_r0_c15_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd14) & 1'b1) != 1'b0));
wire blk1000003_r0_c16_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd15) & 1'b1) != 1'b0));
wire blk1000003_r0_c17_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd16) & 1'b1) != 1'b0));
wire blk1000003_r0_c18_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd17) & 1'b1) != 1'b0));
wire blk1000003_r0_c19_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd18) & 1'b1) != 1'b0));
wire blk1000003_r0_c20_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd19) & 1'b1) != 1'b0));
wire blk1000003_r0_c21_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd20) & 1'b1) != 1'b0));
wire blk1000003_r0_c22_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd21) & 1'b1) != 1'b0));
wire blk1000003_r0_c23_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd22) & 1'b1) != 1'b0));
wire blk1000003_r0_c24_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd23) & 1'b1) != 1'b0));
wire blk1000003_r0_c25_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd24) & 1'b1) != 1'b0));
wire blk1000003_r0_c26_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd25) & 1'b1) != 1'b0));
wire blk1000003_r0_c27_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd26) & 1'b1) != 1'b0));
wire blk1000003_r0_c28_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd27) & 1'b1) != 1'b0));
wire blk1000003_r0_c29_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd28) & 1'b1) != 1'b0));
wire blk1000003_r0_c30_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd29) & 1'b1) != 1'b0));
wire blk1000003_r0_c31_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd30) & 1'b1) != 1'b0));
wire blk1000003_r0_c32_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd31) & 1'b1) != 1'b0));
wire blk1000003_r0_c33_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd32) & 1'b1) != 1'b0));
wire blk1000003_r0_c34_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd33) & 1'b1) != 1'b0));
wire blk1000003_r0_c35_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd34) & 1'b1) != 1'b0));
wire blk1000003_r0_c36_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd35) & 1'b1) != 1'b0));
wire blk1000003_r0_c37_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd36) & 1'b1) != 1'b0));
wire blk1000003_r0_c38_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd37) & 1'b1) != 1'b0));
wire blk1000003_r0_c39_active = (blk1000003_r0_live & (((blk1000003_valid_q >> 6'd38) & 1'b1) != 1'b0));
wire blk1000003_r0_c0_selected = (blk1000003_r0_admit & blk1000003_r0_live);
wire blk1000003_c1_token_first = blk1000003_token_first_s0;
wire blk1000003_r0_c1_selected = (blk1000003_r0_c1_active & blk1000003_r0_live);
wire blk1000003_r0_c2_selected = (blk1000003_r0_c2_active & blk1000003_r0_live);
wire blk1000003_r0_c3_selected = (blk1000003_r0_c3_active & blk1000003_r0_live);
wire blk1000003_r0_c4_selected = (blk1000003_r0_c4_active & blk1000003_r0_live);
wire blk1000003_r0_c5_selected = (blk1000003_r0_c5_active & blk1000003_r0_live);
wire blk1000003_r0_c6_selected = (blk1000003_r0_c6_active & blk1000003_r0_live);
wire blk1000003_r0_c7_selected = (blk1000003_r0_c7_active & blk1000003_r0_live);
wire blk1000003_r0_c8_selected = (blk1000003_r0_c8_active & blk1000003_r0_live);
wire blk1000003_r0_c9_selected = (blk1000003_r0_c9_active & blk1000003_r0_live);
wire blk1000003_r0_c10_selected = (blk1000003_r0_c10_active & blk1000003_r0_live);
wire blk1000003_r0_c11_selected = (blk1000003_r0_c11_active & blk1000003_r0_live);
wire blk1000003_r0_c12_selected = (blk1000003_r0_c12_active & blk1000003_r0_live);
wire blk1000003_r0_c13_selected = (blk1000003_r0_c13_active & blk1000003_r0_live);
wire blk1000003_r0_c14_selected = (blk1000003_r0_c14_active & blk1000003_r0_live);
wire blk1000003_r0_c15_selected = (blk1000003_r0_c15_active & blk1000003_r0_live);
wire blk1000003_r0_c16_selected = (blk1000003_r0_c16_active & blk1000003_r0_live);
wire blk1000003_r0_c17_selected = (blk1000003_r0_c17_active & blk1000003_r0_live);
wire blk1000003_r0_c18_selected = (blk1000003_r0_c18_active & blk1000003_r0_live);
wire blk1000003_r0_c19_selected = (blk1000003_r0_c19_active & blk1000003_r0_live);
wire blk1000003_r0_c20_selected = (blk1000003_r0_c20_active & blk1000003_r0_live);
wire blk1000003_r0_c21_selected = (blk1000003_r0_c21_active & blk1000003_r0_live);
wire blk1000003_r0_c22_selected = (blk1000003_r0_c22_active & blk1000003_r0_live);
wire blk1000003_r0_c23_selected = (blk1000003_r0_c23_active & blk1000003_r0_live);
wire blk1000003_r0_c24_selected = (blk1000003_r0_c24_active & blk1000003_r0_live);
wire blk1000003_r0_c25_selected = (blk1000003_r0_c25_active & blk1000003_r0_live);
wire blk1000003_r0_c26_selected = (blk1000003_r0_c26_active & blk1000003_r0_live);
wire blk1000003_r0_c27_selected = (blk1000003_r0_c27_active & blk1000003_r0_live);
wire blk1000003_r0_c28_selected = (blk1000003_r0_c28_active & blk1000003_r0_live);
wire blk1000003_r0_c29_selected = (blk1000003_r0_c29_active & blk1000003_r0_live);
wire blk1000003_r0_c30_selected = (blk1000003_r0_c30_active & blk1000003_r0_live);
wire blk1000003_r0_c31_selected = (blk1000003_r0_c31_active & blk1000003_r0_live);
wire blk1000003_r0_c32_selected = (blk1000003_r0_c32_active & blk1000003_r0_live);
wire blk1000003_r0_c33_selected = (blk1000003_r0_c33_active & blk1000003_r0_live);
wire blk1000003_r0_c34_selected = (blk1000003_r0_c34_active & blk1000003_r0_live);
wire blk1000003_c35_token_first = blk1000003_token_first_s34;
wire blk1000003_r0_c35_selected = (blk1000003_r0_c35_active & blk1000003_r0_live);
wire blk1000003_r0_c36_selected = (blk1000003_r0_c36_active & blk1000003_r0_live);
wire blk1000003_r0_c37_selected = (blk1000003_r0_c37_active & blk1000003_r0_live);
wire blk1000003_c38_token_first = blk1000003_token_first_s37;
wire blk1000003_r0_c38_selected = (blk1000003_r0_c38_active & blk1000003_r0_live);
wire blk1000003_r0_c39_selected = (blk1000003_r0_c39_active & blk1000003_r0_live);
wire [39:0] blk1000003_commit = {blk1000003_r0_c39_selected, blk1000003_r0_c38_selected, blk1000003_r0_c37_selected, blk1000003_r0_c36_selected, blk1000003_r0_c35_selected, blk1000003_r0_c34_selected, blk1000003_r0_c33_selected, blk1000003_r0_c32_selected, blk1000003_r0_c31_selected, blk1000003_r0_c30_selected, blk1000003_r0_c29_selected, blk1000003_r0_c28_selected, blk1000003_r0_c27_selected, blk1000003_r0_c26_selected, blk1000003_r0_c25_selected, blk1000003_r0_c24_selected, blk1000003_r0_c23_selected, blk1000003_r0_c22_selected, blk1000003_r0_c21_selected, blk1000003_r0_c20_selected, blk1000003_r0_c19_selected, blk1000003_r0_c18_selected, blk1000003_r0_c17_selected, blk1000003_r0_c16_selected, blk1000003_r0_c15_selected, blk1000003_r0_c14_selected, blk1000003_r0_c13_selected, blk1000003_r0_c12_selected, blk1000003_r0_c11_selected, blk1000003_r0_c10_selected, blk1000003_r0_c9_selected, blk1000003_r0_c8_selected, blk1000003_r0_c7_selected, blk1000003_r0_c6_selected, blk1000003_r0_c5_selected, blk1000003_r0_c4_selected, blk1000003_r0_c3_selected, blk1000003_r0_c2_selected, blk1000003_r0_c1_selected, blk1000003_r0_c0_selected};
wire direct_out_b1000003_c0_s0_use_e0_exclude_c0_s0;
wire [31:0] direct_out_b1000003_c0_s1_use_e0_exclude_c0_s1 = (direct_out_b1000003_c0_s0_use_e0_exclude_c0_s0 ? 32'd2147483648 : 32'd0);
wire [31:0] direct_out_b1000003_c0_s2_use_e0_exclude_c0_s2;
wire [31:0] direct_out_b1000003_c0_s3_use_e0_exclude_c0_s3 = (direct_out_b1000003_c0_s1_use_e0_exclude_c0_s1 + direct_out_b1000003_c0_s2_use_e0_exclude_c0_s2);
wire direct_out_b1000003_c0_s4_use_e0_exclude_c0_s4 = $unsigned($signed(direct_out_b1000003_c0_s3_use_e0_exclude_c0_s3) >>> 31);
wire [31:0] direct_out_b1000003_c0_s5_use_e0_exclude_c0_s5 = (direct_out_b1000003_c0_s1_use_e0_exclude_c0_s1 + {{31{(($signed(direct_out_b1000003_c0_s4_use_e0_exclude_c0_s4) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c0_s4_use_e0_exclude_c0_s4});
wire [30:0] direct_out_b1000003_c1_s0_use_e1_exclude_c1_s0;
wire [31:0] direct_out_b1000003_c1_s2_use_e1_exclude_c1_s2;
wire direct_out_b1000003_c1_s3_use_e1_exclude_c1_s3 = $unsigned($signed(direct_out_b1000003_c1_s2_use_e1_exclude_c1_s2) >>> 31);
wire [31:0] direct_out_b1000003_c1_s4_use_e1_exclude_c1_s4;
wire [31:0] direct_out_b1000003_c1_s5_use_e1_exclude_c1_s5 = (direct_out_b1000003_c1_s4_use_e1_exclude_c1_s4 - {{1{(($signed(direct_out_b1000003_c1_s0_use_e1_exclude_c1_s0) < 31'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s0_use_e1_exclude_c1_s0});
wire [29:0] direct_out_b1000003_c1_s6_use_e1_exclude_c1_s6 = ({{29{(($signed(direct_out_b1000003_c1_s3_use_e1_exclude_c1_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s3_use_e1_exclude_c1_s3} ^ 30'd316933406);
wire [31:0] direct_out_b1000003_c1_s7_use_e1_exclude_c1_s7 = (direct_out_b1000003_c1_s5_use_e1_exclude_c1_s5 - {{2{(($signed(direct_out_b1000003_c1_s6_use_e1_exclude_c1_s6) < 30'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s6_use_e1_exclude_c1_s6});
wire [14:0] direct_out_b1000003_c1_s8_use_e1_exclude_c1_s8;
wire [15:0] direct_out_b1000003_c1_s10_use_e1_exclude_c1_s10;
wire [14:0] direct_out_b1000003_c1_s11_use_e1_exclude_c1_s11 = $unsigned($signed(direct_out_b1000003_c1_s10_use_e1_exclude_c1_s10) >>> 1);
wire [14:0] direct_out_b1000003_c1_s12_use_e1_exclude_c1_s12 = ({{14{(($signed(direct_out_b1000003_c1_s3_use_e1_exclude_c1_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s3_use_e1_exclude_c1_s3} ^ direct_out_b1000003_c1_s11_use_e1_exclude_c1_s11);
wire [13:0] direct_out_b1000003_c1_s13_use_e1_exclude_c1_s13 = $unsigned($signed(direct_out_b1000003_c1_s8_use_e1_exclude_c1_s8) >>> 1);
wire [13:0] direct_out_b1000003_c1_s14_use_e1_exclude_c1_s14 = ({{13{(($signed(direct_out_b1000003_c1_s3_use_e1_exclude_c1_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s3_use_e1_exclude_c1_s3} ^ direct_out_b1000003_c1_s13_use_e1_exclude_c1_s13);
wire [15:0] direct_out_b1000003_c1_s15_use_e1_exclude_c1_s15 = ({{15{(($signed(direct_out_b1000003_c1_s3_use_e1_exclude_c1_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s3_use_e1_exclude_c1_s3} - {{1{(($signed(direct_out_b1000003_c1_s12_use_e1_exclude_c1_s12) < 15'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s12_use_e1_exclude_c1_s12});
wire [14:0] direct_out_b1000003_c1_s16_use_e1_exclude_c1_s16 = ({{1{(($signed(direct_out_b1000003_c1_s14_use_e1_exclude_c1_s14) < 14'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s14_use_e1_exclude_c1_s14} - {{14{(($signed(direct_out_b1000003_c1_s3_use_e1_exclude_c1_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s3_use_e1_exclude_c1_s3});
wire [15:0] direct_out_b1000003_c1_s17_use_e1_exclude_c1_s17 = (direct_out_b1000003_c1_s15_use_e1_exclude_c1_s15 + {{1{(($signed(direct_out_b1000003_c1_s8_use_e1_exclude_c1_s8) < 15'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s8_use_e1_exclude_c1_s8});
wire [15:0] direct_out_b1000003_c1_s18_use_e1_exclude_c1_s18 = ({{1{(($signed(direct_out_b1000003_c1_s16_use_e1_exclude_c1_s16) < 15'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s16_use_e1_exclude_c1_s16} + direct_out_b1000003_c1_s10_use_e1_exclude_c1_s10);
wire [31:0] direct_out_b1000003_c1_s20_use_e1_exclude_c1_s20;
wire [15:0] direct_out_b1000003_c1_s21_use_e1_exclude_c1_s21 = $unsigned($signed(direct_out_b1000003_c1_s20_use_e1_exclude_c1_s20) >>> 16);
wire [15:0] direct_out_b1000003_c1_s22_use_e1_exclude_c1_s22;
wire [31:0] direct_out_b1000003_c1_s23_use_e1_exclude_c1_s23;
wire [15:0] direct_out_b1000003_c1_s24_use_e1_exclude_c1_s24 = $unsigned($signed(direct_out_b1000003_c1_s23_use_e1_exclude_c1_s23) >>> 16);
wire [15:0] direct_out_b1000003_c1_s25_use_e1_exclude_c1_s25;
wire [16:0] direct_out_b1000003_c1_s26_use_e1_exclude_c1_s26 = ({{1{(($signed(direct_out_b1000003_c1_s22_use_e1_exclude_c1_s22) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s22_use_e1_exclude_c1_s22} + 17'd98308);
wire [16:0] direct_out_b1000003_c1_s27_use_e1_exclude_c1_s27 = ({{1{(($signed(direct_out_b1000003_c1_s24_use_e1_exclude_c1_s24) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s24_use_e1_exclude_c1_s24} + 17'd98308);
wire [16:0] direct_out_b1000003_c1_s28_use_e1_exclude_c1_s28 = ({{1{(($signed(direct_out_b1000003_c1_s25_use_e1_exclude_c1_s25) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s25_use_e1_exclude_c1_s25} + 17'd98308);
wire [16:0] direct_out_b1000003_c1_s29_use_e1_exclude_c1_s29 = ({{1{(($signed(direct_out_b1000003_c1_s21_use_e1_exclude_c1_s21) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s21_use_e1_exclude_c1_s21} + 17'd98308);
wire direct_out_b1000003_c1_s30_use_e1_exclude_c1_s30 = ($unsigned({{15{(($signed(direct_out_b1000003_c1_s26_use_e1_exclude_c1_s26) < 17'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s26_use_e1_exclude_c1_s26}) < $unsigned(32'd4294901765));
wire direct_out_b1000003_c1_s31_use_e1_exclude_c1_s31 = ($unsigned({{15{(($signed(direct_out_b1000003_c1_s27_use_e1_exclude_c1_s27) < 17'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s27_use_e1_exclude_c1_s27}) < $unsigned(32'd4294901765));
wire direct_out_b1000003_c1_s32_use_e1_exclude_c1_s32 = ($unsigned({{15{(($signed(direct_out_b1000003_c1_s28_use_e1_exclude_c1_s28) < 17'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s28_use_e1_exclude_c1_s28}) < $unsigned(32'd4294901765));
wire direct_out_b1000003_c1_s33_use_e1_exclude_c1_s33 = ($unsigned({{15{(($signed(direct_out_b1000003_c1_s29_use_e1_exclude_c1_s29) < 17'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s29_use_e1_exclude_c1_s29}) < $unsigned(32'd4294901765));
wire [1:0] direct_out_b1000003_c1_s34_use_e1_exclude_c1_s34 = (direct_out_b1000003_c1_s30_use_e1_exclude_c1_s30 ? 2'd2 : 2'd0);
wire [2:0] direct_out_b1000003_c1_s35_use_e1_exclude_c1_s35 = (direct_out_b1000003_c1_s31_use_e1_exclude_c1_s31 ? 3'd4 : 3'd0);
wire [3:0] direct_out_b1000003_c1_s36_use_e1_exclude_c1_s36 = (direct_out_b1000003_c1_s32_use_e1_exclude_c1_s32 ? 4'd8 : 4'd0);
wire [3:0] direct_out_b1000003_c1_s37_use_e1_exclude_c1_s37 = (direct_out_b1000003_c1_s36_use_e1_exclude_c1_s36 | {{2{1'b0}}, direct_out_b1000003_c1_s34_use_e1_exclude_c1_s34});
wire [2:0] direct_out_b1000003_c1_s38_use_e1_exclude_c1_s38 = ({{2{1'b0}}, direct_out_b1000003_c1_s33_use_e1_exclude_c1_s33} | direct_out_b1000003_c1_s35_use_e1_exclude_c1_s35);
wire [3:0] direct_out_b1000003_c1_s39_use_e1_exclude_c1_s39 = (direct_out_b1000003_c1_s37_use_e1_exclude_c1_s37 | {{1{1'b0}}, direct_out_b1000003_c1_s38_use_e1_exclude_c1_s38});
wire [31:0] direct_out_b1000003_c2_s0_use_e2_exclude_c2_s0;
wire direct_out_b1000003_c2_s1_use_e2_exclude_c2_s1 = $unsigned($signed(direct_out_b1000003_c2_s0_use_e2_exclude_c2_s0) >>> 31);
wire [31:0] direct_out_b1000003_c2_s4_use_e2_exclude_c2_s4;
wire [28:0] direct_out_b1000003_c2_s5_use_e2_exclude_c2_s5 = ({{28{(($signed(direct_out_b1000003_c2_s1_use_e2_exclude_c2_s1) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c2_s1_use_e2_exclude_c2_s1} ^ 29'd167458907);
wire [31:0] direct_out_b1000003_c2_s6_use_e2_exclude_c2_s6 = (direct_out_b1000003_c2_s4_use_e2_exclude_c2_s4 - {{3{(($signed(direct_out_b1000003_c2_s5_use_e2_exclude_c2_s5) < 29'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c2_s5_use_e2_exclude_c2_s5});
wire [13:0] direct_out_b1000003_c2_s7_use_e2_exclude_c2_s7;
wire [29:0] direct_out_b1000003_c2_s8_use_e2_exclude_c2_s8 = ({{16{(($signed(direct_out_b1000003_c2_s7_use_e2_exclude_c2_s7) < 14'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c2_s7_use_e2_exclude_c2_s7} ^ {{29{(($signed(direct_out_b1000003_c2_s1_use_e2_exclude_c2_s1) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c2_s1_use_e2_exclude_c2_s1});
wire [13:0] direct_out_b1000003_c2_s9_use_e2_exclude_c2_s9;
wire [29:0] direct_out_b1000003_c2_s10_use_e2_exclude_c2_s10 = ({{16{(($signed(direct_out_b1000003_c2_s9_use_e2_exclude_c2_s9) < 14'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c2_s9_use_e2_exclude_c2_s9} ^ {{29{(($signed(direct_out_b1000003_c2_s1_use_e2_exclude_c2_s1) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c2_s1_use_e2_exclude_c2_s1});
wire [30:0] direct_out_b1000003_c2_s11_use_e2_exclude_c2_s11 = ({{1{(($signed(direct_out_b1000003_c2_s8_use_e2_exclude_c2_s8) < 30'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c2_s8_use_e2_exclude_c2_s8} - {{30{(($signed(direct_out_b1000003_c2_s1_use_e2_exclude_c2_s1) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c2_s1_use_e2_exclude_c2_s1});
wire [30:0] direct_out_b1000003_c2_s12_use_e2_exclude_c2_s12 = ({{30{(($signed(direct_out_b1000003_c2_s1_use_e2_exclude_c2_s1) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c2_s1_use_e2_exclude_c2_s1} - {{1{(($signed(direct_out_b1000003_c2_s10_use_e2_exclude_c2_s10) < 30'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c2_s10_use_e2_exclude_c2_s10});
wire [31:0] direct_out_b1000003_c3_s0_use_e3_exclude_c3_s0;
wire direct_out_b1000003_c3_s1_use_e3_exclude_c3_s1 = $unsigned($signed(direct_out_b1000003_c3_s0_use_e3_exclude_c3_s0) >>> 31);
wire [27:0] direct_out_b1000003_c3_s6_use_e3_exclude_c3_s6;
wire [28:0] direct_out_b1000003_c3_s7_use_e3_exclude_c3_s7 = ({{1{(($signed(direct_out_b1000003_c3_s6_use_e3_exclude_c3_s6) < 28'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c3_s6_use_e3_exclude_c3_s6} ^ {{28{(($signed(direct_out_b1000003_c3_s1_use_e3_exclude_c3_s1) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c3_s1_use_e3_exclude_c3_s1});
wire [27:0] direct_out_b1000003_c3_s8_use_e3_exclude_c3_s8;
wire [28:0] direct_out_b1000003_c3_s9_use_e3_exclude_c3_s9 = ({{1{(($signed(direct_out_b1000003_c3_s8_use_e3_exclude_c3_s8) < 28'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c3_s8_use_e3_exclude_c3_s8} ^ {{28{(($signed(direct_out_b1000003_c3_s1_use_e3_exclude_c3_s1) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c3_s1_use_e3_exclude_c3_s1});
wire [29:0] direct_out_b1000003_c3_s10_use_e3_exclude_c3_s10 = ({{29{(($signed(direct_out_b1000003_c3_s1_use_e3_exclude_c3_s1) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c3_s1_use_e3_exclude_c3_s1} - {{1{(($signed(direct_out_b1000003_c3_s7_use_e3_exclude_c3_s7) < 29'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c3_s7_use_e3_exclude_c3_s7});
wire [29:0] direct_out_b1000003_c3_s11_use_e3_exclude_c3_s11 = ({{1{(($signed(direct_out_b1000003_c3_s9_use_e3_exclude_c3_s9) < 29'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c3_s9_use_e3_exclude_c3_s9} - {{29{(($signed(direct_out_b1000003_c3_s1_use_e3_exclude_c3_s1) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c3_s1_use_e3_exclude_c3_s1});
wire [31:0] direct_out_b1000003_c4_s2_use_e4_exclude_c4_s2;
wire direct_out_b1000003_c4_s3_use_e4_exclude_c4_s3 = $unsigned($signed(direct_out_b1000003_c4_s2_use_e4_exclude_c4_s2) >>> 31);
wire [26:0] direct_out_b1000003_c4_s7_use_e4_exclude_c4_s7;
wire [27:0] direct_out_b1000003_c4_s8_use_e4_exclude_c4_s8 = ({{1{(($signed(direct_out_b1000003_c4_s7_use_e4_exclude_c4_s7) < 27'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c4_s7_use_e4_exclude_c4_s7} ^ {{27{(($signed(direct_out_b1000003_c4_s3_use_e4_exclude_c4_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c4_s3_use_e4_exclude_c4_s3});
wire [26:0] direct_out_b1000003_c4_s9_use_e4_exclude_c4_s9;
wire [27:0] direct_out_b1000003_c4_s10_use_e4_exclude_c4_s10 = ({{1{(($signed(direct_out_b1000003_c4_s9_use_e4_exclude_c4_s9) < 27'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c4_s9_use_e4_exclude_c4_s9} ^ {{27{(($signed(direct_out_b1000003_c4_s3_use_e4_exclude_c4_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c4_s3_use_e4_exclude_c4_s3});
wire [28:0] direct_out_b1000003_c4_s11_use_e4_exclude_c4_s11 = ({{1{(($signed(direct_out_b1000003_c4_s8_use_e4_exclude_c4_s8) < 28'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c4_s8_use_e4_exclude_c4_s8} - {{28{(($signed(direct_out_b1000003_c4_s3_use_e4_exclude_c4_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c4_s3_use_e4_exclude_c4_s3});
wire [28:0] direct_out_b1000003_c4_s12_use_e4_exclude_c4_s12 = ({{28{(($signed(direct_out_b1000003_c4_s3_use_e4_exclude_c4_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c4_s3_use_e4_exclude_c4_s3} - {{1{(($signed(direct_out_b1000003_c4_s10_use_e4_exclude_c4_s10) < 28'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c4_s10_use_e4_exclude_c4_s10});
wire [31:0] direct_out_b1000003_c5_s1_use_e5_exclude_c5_s1;
wire [26:0] direct_out_b1000003_c5_s2_use_e5_exclude_c5_s2;
wire [31:0] direct_out_b1000003_c5_s3_use_e5_exclude_c5_s3 = (direct_out_b1000003_c5_s1_use_e5_exclude_c5_s1 - {{5{(($signed(direct_out_b1000003_c5_s2_use_e5_exclude_c5_s2) < 27'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c5_s2_use_e5_exclude_c5_s2});
wire [31:0] direct_out_b1000003_c5_s4_use_e5_exclude_c5_s4;
wire direct_out_b1000003_c5_s5_use_e5_exclude_c5_s5 = $unsigned($signed(direct_out_b1000003_c5_s4_use_e5_exclude_c5_s4) >>> 31);
wire [30:0] direct_out_b1000003_c6_s10_use_e6_exclude_c6_s10;
wire [24:0] direct_out_b1000003_c6_s11_use_e6_exclude_c6_s11 = $unsigned($signed(direct_out_b1000003_c6_s10_use_e6_exclude_c6_s10) >>> 6);
wire [31:0] direct_out_b1000003_c7_s0_use_e7_exclude_c7_s0;
wire [25:0] direct_out_b1000003_c7_s1_use_e7_exclude_c7_s1;
wire [31:0] direct_out_b1000003_c7_s2_use_e7_exclude_c7_s2 = (direct_out_b1000003_c7_s0_use_e7_exclude_c7_s0 - {{6{(($signed(direct_out_b1000003_c7_s1_use_e7_exclude_c7_s1) < 26'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c7_s1_use_e7_exclude_c7_s1});
wire [31:0] direct_out_b1000003_c7_s3_use_e7_exclude_c7_s3;
wire direct_out_b1000003_c7_s4_use_e7_exclude_c7_s4 = $unsigned($signed(direct_out_b1000003_c7_s3_use_e7_exclude_c7_s3) >>> 31);
wire [24:0] direct_out_b1000003_c7_s7_use_e7_exclude_c7_s7;
wire [25:0] direct_out_b1000003_c7_s8_use_e7_exclude_c7_s8 = ({{1{(($signed(direct_out_b1000003_c7_s7_use_e7_exclude_c7_s7) < 25'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c7_s7_use_e7_exclude_c7_s7} ^ {{25{(($signed(direct_out_b1000003_c7_s4_use_e7_exclude_c7_s4) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c7_s4_use_e7_exclude_c7_s4});
wire [26:0] direct_out_b1000003_c7_s9_use_e7_exclude_c7_s9 = ({{26{(($signed(direct_out_b1000003_c7_s4_use_e7_exclude_c7_s4) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c7_s4_use_e7_exclude_c7_s4} - {{1{(($signed(direct_out_b1000003_c7_s8_use_e7_exclude_c7_s8) < 26'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c7_s8_use_e7_exclude_c7_s8});
wire [31:0] direct_out_b1000003_c9_s0_use_e9_exclude_c9_s0;
wire [24:0] direct_out_b1000003_c9_s1_use_e9_exclude_c9_s1;
wire [31:0] direct_out_b1000003_c9_s2_use_e9_exclude_c9_s2 = (direct_out_b1000003_c9_s0_use_e9_exclude_c9_s0 - {{7{(($signed(direct_out_b1000003_c9_s1_use_e9_exclude_c9_s1) < 25'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c9_s1_use_e9_exclude_c9_s1});
wire [31:0] direct_out_b1000003_c9_s3_use_e9_exclude_c9_s3;
wire direct_out_b1000003_c9_s4_use_e9_exclude_c9_s4 = $unsigned($signed(direct_out_b1000003_c9_s3_use_e9_exclude_c9_s3) >>> 31);
wire [23:0] direct_out_b1000003_c9_s8_use_e9_exclude_c9_s8;
wire [24:0] direct_out_b1000003_c9_s9_use_e9_exclude_c9_s9 = ({{1{(($signed(direct_out_b1000003_c9_s8_use_e9_exclude_c9_s8) < 24'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c9_s8_use_e9_exclude_c9_s8} ^ {{24{(($signed(direct_out_b1000003_c9_s4_use_e9_exclude_c9_s4) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c9_s4_use_e9_exclude_c9_s4});
wire [23:0] direct_out_b1000003_c9_s10_use_e9_exclude_c9_s10;
wire [24:0] direct_out_b1000003_c9_s11_use_e9_exclude_c9_s11 = ({{1{(($signed(direct_out_b1000003_c9_s10_use_e9_exclude_c9_s10) < 24'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c9_s10_use_e9_exclude_c9_s10} ^ {{24{(($signed(direct_out_b1000003_c9_s4_use_e9_exclude_c9_s4) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c9_s4_use_e9_exclude_c9_s4});
wire [25:0] direct_out_b1000003_c9_s12_use_e9_exclude_c9_s12 = ({{25{(($signed(direct_out_b1000003_c9_s4_use_e9_exclude_c9_s4) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c9_s4_use_e9_exclude_c9_s4} - {{1{(($signed(direct_out_b1000003_c9_s9_use_e9_exclude_c9_s9) < 25'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c9_s9_use_e9_exclude_c9_s9});
wire [25:0] direct_out_b1000003_c9_s13_use_e9_exclude_c9_s13 = ({{1{(($signed(direct_out_b1000003_c9_s11_use_e9_exclude_c9_s11) < 25'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c9_s11_use_e9_exclude_c9_s11} - {{25{(($signed(direct_out_b1000003_c9_s4_use_e9_exclude_c9_s4) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c9_s4_use_e9_exclude_c9_s4});
wire [31:0] direct_out_b1000003_c11_s1_use_e11_exclude_c11_s1;
wire [23:0] direct_out_b1000003_c11_s2_use_e11_exclude_c11_s2;
wire [31:0] direct_out_b1000003_c11_s3_use_e11_exclude_c11_s3 = (direct_out_b1000003_c11_s1_use_e11_exclude_c11_s1 - {{8{(($signed(direct_out_b1000003_c11_s2_use_e11_exclude_c11_s2) < 24'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c11_s2_use_e11_exclude_c11_s2});
wire [31:0] direct_out_b1000003_c11_s4_use_e11_exclude_c11_s4;
wire direct_out_b1000003_c11_s5_use_e11_exclude_c11_s5 = $unsigned($signed(direct_out_b1000003_c11_s4_use_e11_exclude_c11_s4) >>> 31);
wire [31:0] direct_out_b1000003_c14_s2_use_e14_exclude_c14_s2;
wire direct_out_b1000003_c14_s3_use_e14_exclude_c14_s3 = $unsigned($signed(direct_out_b1000003_c14_s2_use_e14_exclude_c14_s2) >>> 31);
wire [21:0] direct_out_b1000003_c14_s9_use_e14_exclude_c14_s9;
wire [21:0] direct_out_b1000003_c14_s10_use_e14_exclude_c14_s10;
wire [22:0] direct_out_b1000003_c14_s11_use_e14_exclude_c14_s11 = ({{1{(($signed(direct_out_b1000003_c14_s9_use_e14_exclude_c14_s9) < 22'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c14_s9_use_e14_exclude_c14_s9} ^ {{22{(($signed(direct_out_b1000003_c14_s3_use_e14_exclude_c14_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c14_s3_use_e14_exclude_c14_s3});
wire [22:0] direct_out_b1000003_c14_s12_use_e14_exclude_c14_s12 = ({{1{(($signed(direct_out_b1000003_c14_s10_use_e14_exclude_c14_s10) < 22'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c14_s10_use_e14_exclude_c14_s10} ^ {{22{(($signed(direct_out_b1000003_c14_s3_use_e14_exclude_c14_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c14_s3_use_e14_exclude_c14_s3});
wire [23:0] direct_out_b1000003_c14_s13_use_e14_exclude_c14_s13 = ({{23{(($signed(direct_out_b1000003_c14_s3_use_e14_exclude_c14_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c14_s3_use_e14_exclude_c14_s3} - {{1{(($signed(direct_out_b1000003_c14_s12_use_e14_exclude_c14_s12) < 23'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c14_s12_use_e14_exclude_c14_s12});
wire [23:0] direct_out_b1000003_c14_s14_use_e14_exclude_c14_s14 = ({{1{(($signed(direct_out_b1000003_c14_s11_use_e14_exclude_c14_s11) < 23'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c14_s11_use_e14_exclude_c14_s11} - {{23{(($signed(direct_out_b1000003_c14_s3_use_e14_exclude_c14_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c14_s3_use_e14_exclude_c14_s3});
wire [31:0] direct_out_b1000003_c16_s2_use_e16_exclude_c16_s2;
wire [21:0] direct_out_b1000003_c16_s3_use_e16_exclude_c16_s3;
wire [31:0] direct_out_b1000003_c16_s4_use_e16_exclude_c16_s4 = (direct_out_b1000003_c16_s2_use_e16_exclude_c16_s2 - {{10{(($signed(direct_out_b1000003_c16_s3_use_e16_exclude_c16_s3) < 22'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c16_s3_use_e16_exclude_c16_s3});
wire [31:0] direct_out_b1000003_c16_s5_use_e16_exclude_c16_s5;
wire direct_out_b1000003_c16_s6_use_e16_exclude_c16_s6 = $unsigned($signed(direct_out_b1000003_c16_s5_use_e16_exclude_c16_s5) >>> 31);
wire [31:0] direct_out_b1000003_c19_s2_use_e19_exclude_c19_s2;
wire [20:0] direct_out_b1000003_c19_s3_use_e19_exclude_c19_s3;
wire [31:0] direct_out_b1000003_c19_s4_use_e19_exclude_c19_s4 = (direct_out_b1000003_c19_s2_use_e19_exclude_c19_s2 - {{11{(($signed(direct_out_b1000003_c19_s3_use_e19_exclude_c19_s3) < 21'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c19_s3_use_e19_exclude_c19_s3});
wire [31:0] direct_out_b1000003_c19_s5_use_e19_exclude_c19_s5;
wire direct_out_b1000003_c19_s6_use_e19_exclude_c19_s6 = $unsigned($signed(direct_out_b1000003_c19_s5_use_e19_exclude_c19_s5) >>> 31);
wire [31:0] direct_out_b1000003_c23_s2_use_e23_exclude_c23_s2;
wire direct_out_b1000003_c23_s3_use_e23_exclude_c23_s3 = $unsigned($signed(direct_out_b1000003_c23_s2_use_e23_exclude_c23_s2) >>> 31);
wire [18:0] direct_out_b1000003_c23_s7_use_e23_exclude_c23_s7;
wire [19:0] direct_out_b1000003_c23_s8_use_e23_exclude_c23_s8 = ({{1{(($signed(direct_out_b1000003_c23_s7_use_e23_exclude_c23_s7) < 19'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c23_s7_use_e23_exclude_c23_s7} ^ {{19{(($signed(direct_out_b1000003_c23_s3_use_e23_exclude_c23_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c23_s3_use_e23_exclude_c23_s3});
wire [18:0] direct_out_b1000003_c23_s9_use_e23_exclude_c23_s9;
wire [19:0] direct_out_b1000003_c23_s10_use_e23_exclude_c23_s10 = ({{1{(($signed(direct_out_b1000003_c23_s9_use_e23_exclude_c23_s9) < 19'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c23_s9_use_e23_exclude_c23_s9} ^ {{19{(($signed(direct_out_b1000003_c23_s3_use_e23_exclude_c23_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c23_s3_use_e23_exclude_c23_s3});
wire [20:0] direct_out_b1000003_c23_s11_use_e23_exclude_c23_s11 = ({{1{(($signed(direct_out_b1000003_c23_s8_use_e23_exclude_c23_s8) < 20'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c23_s8_use_e23_exclude_c23_s8} - {{20{(($signed(direct_out_b1000003_c23_s3_use_e23_exclude_c23_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c23_s3_use_e23_exclude_c23_s3});
wire [20:0] direct_out_b1000003_c23_s12_use_e23_exclude_c23_s12 = ({{20{(($signed(direct_out_b1000003_c23_s3_use_e23_exclude_c23_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c23_s3_use_e23_exclude_c23_s3} - {{1{(($signed(direct_out_b1000003_c23_s10_use_e23_exclude_c23_s10) < 20'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c23_s10_use_e23_exclude_c23_s10});
wire [31:0] direct_out_b1000003_c26_s1_use_e26_exclude_c26_s1;
wire [18:0] direct_out_b1000003_c26_s2_use_e26_exclude_c26_s2;
wire [31:0] direct_out_b1000003_c26_s3_use_e26_exclude_c26_s3 = (direct_out_b1000003_c26_s1_use_e26_exclude_c26_s1 - {{13{(($signed(direct_out_b1000003_c26_s2_use_e26_exclude_c26_s2) < 19'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c26_s2_use_e26_exclude_c26_s2});
wire [31:0] direct_out_b1000003_c26_s4_use_e26_exclude_c26_s4;
wire direct_out_b1000003_c26_s5_use_e26_exclude_c26_s5 = $unsigned($signed(direct_out_b1000003_c26_s4_use_e26_exclude_c26_s4) >>> 31);
wire [31:0] direct_out_b1000003_c30_s0_use_e30_exclude_c30_s0;
wire [17:0] direct_out_b1000003_c30_s1_use_e30_exclude_c30_s1;
wire [31:0] direct_out_b1000003_c30_s2_use_e30_exclude_c30_s2 = (direct_out_b1000003_c30_s0_use_e30_exclude_c30_s0 - {{14{(($signed(direct_out_b1000003_c30_s1_use_e30_exclude_c30_s1) < 18'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c30_s1_use_e30_exclude_c30_s1});
wire [31:0] direct_out_b1000003_c30_s3_use_e30_exclude_c30_s3;
wire direct_out_b1000003_c30_s4_use_e30_exclude_c30_s4 = $unsigned($signed(direct_out_b1000003_c30_s3_use_e30_exclude_c30_s3) >>> 31);
wire [16:0] direct_out_b1000003_c30_s5_use_e30_exclude_c30_s5 = ({{16{(($signed(direct_out_b1000003_c30_s4_use_e30_exclude_c30_s4) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c30_s4_use_e30_exclude_c30_s4} ^ 17'd89349);
wire [16:0] direct_out_b1000003_c30_s12_use_e30_exclude_c30_s12;
wire [17:0] direct_out_b1000003_c30_s13_use_e30_exclude_c30_s13 = ({{1{(($signed(direct_out_b1000003_c30_s12_use_e30_exclude_c30_s12) < 17'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c30_s12_use_e30_exclude_c30_s12} ^ {{17{(($signed(direct_out_b1000003_c30_s4_use_e30_exclude_c30_s4) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c30_s4_use_e30_exclude_c30_s4});
wire [16:0] direct_out_b1000003_c30_s14_use_e30_exclude_c30_s14;
wire [17:0] direct_out_b1000003_c30_s15_use_e30_exclude_c30_s15 = ({{1{(($signed(direct_out_b1000003_c30_s14_use_e30_exclude_c30_s14) < 17'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c30_s14_use_e30_exclude_c30_s14} ^ {{17{(($signed(direct_out_b1000003_c30_s4_use_e30_exclude_c30_s4) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c30_s4_use_e30_exclude_c30_s4});
wire [18:0] direct_out_b1000003_c30_s16_use_e30_exclude_c30_s16 = ({{1{(($signed(direct_out_b1000003_c30_s13_use_e30_exclude_c30_s13) < 18'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c30_s13_use_e30_exclude_c30_s13} - {{18{(($signed(direct_out_b1000003_c30_s4_use_e30_exclude_c30_s4) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c30_s4_use_e30_exclude_c30_s4});
wire [18:0] direct_out_b1000003_c30_s17_use_e30_exclude_c30_s17 = ({{18{(($signed(direct_out_b1000003_c30_s4_use_e30_exclude_c30_s4) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c30_s4_use_e30_exclude_c30_s4} - {{1{(($signed(direct_out_b1000003_c30_s15_use_e30_exclude_c30_s15) < 18'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c30_s15_use_e30_exclude_c30_s15});
wire [31:0] direct_out_b1000003_c35_s0_use_e35_exclude_c35_s0;
wire [31:0] direct_out_b1000003_c35_s1_use_e35_exclude_c35_s1 = (direct_out_b1000003_c35_s0_use_e35_exclude_c35_s0 + 32'd1073741826);
wire direct_out_b1000003_c35_s2_use_e35_exclude_c35_s2 = $unsigned($signed(direct_out_b1000003_c35_s1_use_e35_exclude_c35_s1) >>> 31);
wire [30:0] direct_out_b1000003_c35_s3_use_e35_exclude_c35_s3;
wire [15:0] direct_out_b1000003_c35_s4_use_e35_exclude_c35_s4;
wire [16:0] direct_out_b1000003_c35_s5_use_e35_exclude_c35_s5 = ({{1{(($signed(direct_out_b1000003_c35_s4_use_e35_exclude_c35_s4) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c35_s4_use_e35_exclude_c35_s4} ^ {{16{(($signed(direct_out_b1000003_c35_s2_use_e35_exclude_c35_s2) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c35_s2_use_e35_exclude_c35_s2});
wire [30:0] direct_out_b1000003_c35_s6_use_e35_exclude_c35_s6 = (direct_out_b1000003_c35_s3_use_e35_exclude_c35_s3 - {{14{(($signed(direct_out_b1000003_c35_s5_use_e35_exclude_c35_s5) < 17'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c35_s5_use_e35_exclude_c35_s5});
wire [15:0] direct_out_b1000003_c35_s7_use_e35_exclude_c35_s7;
wire [16:0] direct_out_b1000003_c35_s8_use_e35_exclude_c35_s8 = ({{1{(($signed(direct_out_b1000003_c35_s7_use_e35_exclude_c35_s7) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c35_s7_use_e35_exclude_c35_s7} ^ {{16{(($signed(direct_out_b1000003_c35_s2_use_e35_exclude_c35_s2) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c35_s2_use_e35_exclude_c35_s2});
wire direct_out_b1000003_c35_s9_use_e35_exclude_c35_s9 = (direct_out_b1000003_c35_s1_use_e35_exclude_c35_s1 >> 31);
wire [30:0] direct_out_b1000003_c35_s10_use_e35_exclude_c35_s10;
wire [30:0] direct_out_b1000003_c35_s11_use_e35_exclude_c35_s11 = ({{30{1'b0}}, direct_out_b1000003_c35_s9_use_e35_exclude_c35_s9} + direct_out_b1000003_c35_s10_use_e35_exclude_c35_s10);
wire [31:0] product_word_b3_c36_s1_use_e38_exclude_c36_s1;
wire [30:0] direct_out_b1000003_c36_s2_use_e36_exclude_c36_s2;
wire [31:0] direct_out_b1000003_c38_s0_use_e38_exclude_c38_s0 = ({{18{(($signed(product_word_b3_c36_s1_use_e38_exclude_c36_s1[13:0]) < 14'sd0) ? 1'b1 : 1'b0)}}, product_word_b3_c36_s1_use_e38_exclude_c36_s1[13:0]} << 18);
wire [17:0] direct_out_b1000003_c38_s1_use_e38_exclude_c38_s1;
wire [31:0] direct_out_b1000003_c38_s2_use_e38_exclude_c38_s2 = ({{14{1'b0}}, direct_out_b1000003_c38_s1_use_e38_exclude_c38_s1} | direct_out_b1000003_c38_s0_use_e38_exclude_c38_s0);
wire direct_out_b1000003_c38_s3_use_e38_exclude_c38_s3 = ($signed(32'd4294934528) < $signed(direct_out_b1000003_c38_s2_use_e38_exclude_c38_s2));
wire [31:0] direct_out_b1000003_c38_s4_use_e38_exclude_c38_s4 = (direct_out_b1000003_c38_s3_use_e38_exclude_c38_s3 ? direct_out_b1000003_c38_s2_use_e38_exclude_c38_s2 : 32'd4294934528);
wire direct_out_b1000003_c38_s5_use_e38_exclude_c38_s5 = ($signed(direct_out_b1000003_c38_s4_use_e38_exclude_c38_s4) < $signed(32'd32767));
wire [15:0] direct_out_b1000003_c38_s6_use_e38_exclude_c38_s6 = (direct_out_b1000003_c38_s5_use_e38_exclude_c38_s5 ? direct_out_b1000003_c38_s4_use_e38_exclude_c38_s4[15:0] : 16'd32767);
wire [31:0] direct_out_b1000003_c38_s8_use_e38_exclude_c38_s8 = ({{16{(($signed(direct_out_b1000003_c38_s6_use_e38_exclude_c38_s6) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c38_s6_use_e38_exclude_c38_s6} << 16);
wire [15:0] direct_out_b1000003_c38_s9_use_e38_exclude_c38_s9;
wire [31:0] direct_out_b1000003_c38_s10_use_e38_exclude_c38_s10;
wire [31:0] direct_out_b1000003_c38_s11_use_e38_exclude_c38_s11 = (direct_out_b1000003_c38_s10_use_e38_exclude_c38_s10 | {{16{1'b0}}, direct_out_b1000003_c38_s9_use_e38_exclude_c38_s9});
wire [31:0] direct_out_b1000003_c38_s16_use_e38_exclude_c38_s16;
wire [31:0] direct_out_b1000003_c38_s17_use_e38_exclude_c38_s17;
wire [31:0] direct_out_b1000003_c38_s18_use_e38_exclude_c38_s18;
wire [31:0] direct_out_b1000003_c38_s19_use_e38_exclude_c38_s19;
wire [31:0] direct_out_b1000003_c38_s20_use_e38_exclude_c38_s20;
wire [31:0] direct_out_b1000003_c38_s21_use_e38_exclude_c38_s21;
wire [31:0] direct_out_b1000003_c38_s22_use_e38_exclude_c38_s22;
wire [31:0] direct_out_b1000003_c38_s23_use_e38_exclude_c38_s23;
wire direct_out_b1000003_c38_s24_use_e38_exclude_c38_s24;
wire direct_out_b1000003_c38_s25_use_e38_exclude_c38_s25;
wire direct_out_b1000003_c38_s26_use_e38_exclude_c38_s26;
wire direct_out_b1000003_c38_s27_use_e38_exclude_c38_s27;
wire direct_out_b1000003_c38_s28_use_e38_exclude_c38_s28;
wire direct_out_b1000003_c38_s29_use_e38_exclude_c38_s29;
wire direct_out_b1000003_c38_s30_use_e38_exclude_c38_s30;
wire direct_out_b1000003_c38_s31_use_e38_exclude_c38_s31;
wire [31:0] direct_out_b1000003_c38_s32_use_e38_exclude_c38_s32 = (direct_out_b1000003_c38_s16_use_e38_exclude_c38_s16 + {{31{1'b0}}, direct_out_b1000003_c38_s24_use_e38_exclude_c38_s24});
wire [31:0] direct_out_b1000003_c38_s33_use_e38_exclude_c38_s33 = (direct_out_b1000003_c38_s17_use_e38_exclude_c38_s17 - {{31{1'b0}}, direct_out_b1000003_c38_s25_use_e38_exclude_c38_s25});
wire [31:0] direct_out_b1000003_c38_s35_use_e38_exclude_c38_s35 = (direct_out_b1000003_c38_s18_use_e38_exclude_c38_s18 + {{31{1'b0}}, direct_out_b1000003_c38_s26_use_e38_exclude_c38_s26});
wire [31:0] direct_out_b1000003_c38_s36_use_e38_exclude_c38_s36 = (direct_out_b1000003_c38_s19_use_e38_exclude_c38_s19 - {{31{1'b0}}, direct_out_b1000003_c38_s27_use_e38_exclude_c38_s27});
wire [31:0] direct_out_b1000003_c38_s38_use_e38_exclude_c38_s38 = (direct_out_b1000003_c38_s20_use_e38_exclude_c38_s20 + {{31{1'b0}}, direct_out_b1000003_c38_s28_use_e38_exclude_c38_s28});
wire [31:0] direct_out_b1000003_c38_s39_use_e38_exclude_c38_s39 = (direct_out_b1000003_c38_s21_use_e38_exclude_c38_s21 - {{31{1'b0}}, direct_out_b1000003_c38_s29_use_e38_exclude_c38_s29});
wire [31:0] direct_out_b1000003_c38_s41_use_e38_exclude_c38_s41 = (direct_out_b1000003_c38_s22_use_e38_exclude_c38_s22 + {{31{1'b0}}, direct_out_b1000003_c38_s30_use_e38_exclude_c38_s30});
wire [31:0] direct_out_b1000003_c38_s42_use_e38_exclude_c38_s42 = (direct_out_b1000003_c38_s23_use_e38_exclude_c38_s23 - {{31{1'b0}}, direct_out_b1000003_c38_s31_use_e38_exclude_c38_s31});
wire [39:0] blk1000003_valid_next_use_e0 = (((blk1000003_valid_q & (40'd1099511627775 ^ ({{39{1'b0}}, blk1000003_r0_c39_selected} << 38))) << 1) | {{39{1'b0}}, blk1000003_r0_admit});
wire blk1000004_r0_live = blk1000004_r0_token_q;
wire blk1000005_r0_live = blk1000005_r0_token_q;
wire blk1000005_r0_c0_active = (blk1000005_r0_live & (!(|scalar_stage_r0)));
wire blk1000005_r0_c1_active = (blk1000005_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd1)));
wire blk1000005_r0_c2_active = (blk1000005_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd2)));
wire blk1000005_r0_c3_active = (blk1000005_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd3)));
wire blk1000005_r0_c4_active = (blk1000005_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd4)));
wire blk1000005_r0_c5_active = (blk1000005_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd5)));
wire blk1000005_r0_c6_active = (blk1000005_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd6)));
wire blk1000005_r0_c7_active = (blk1000005_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd7)));
wire blk1000005_r0_c8_active = (blk1000005_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd8)));
wire blk1000005_r0_c9_active = (blk1000005_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd9)));
wire blk1000005_r0_c10_active = (blk1000005_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd10)));
wire blk1000005_r0_c11_active = (blk1000005_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd11)));
wire blk1000005_r0_c12_active = (blk1000005_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd12)));
wire blk1000005_r0_c13_active = (blk1000005_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd13)));
wire blk1000005_r0_c14_active = (blk1000005_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd14)));
wire blk1000005_r0_c15_active = (blk1000005_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd15)));
wire blk1000005_r0_c16_active = (blk1000005_r0_live & ($unsigned({{59{1'b0}}, scalar_stage_r0}) == $unsigned(64'd16)));
wire blk1000005_r0_c0_commit = (blk1000005_r0_c0_active & stream_pin_endpoint3_available);
wire blk1000005_r0_c1_commit = (blk1000005_r0_c1_active & stream_pin_endpoint3_available);
wire blk1000005_r0_c2_commit = (blk1000005_r0_c2_active & stream_pin_endpoint3_available);
wire blk1000005_r0_c3_commit = (blk1000005_r0_c3_active & stream_pin_endpoint3_available);
wire blk1000005_r0_c4_commit = (blk1000005_r0_c4_active & stream_pin_endpoint3_available);
wire blk1000005_r0_c5_commit = (blk1000005_r0_c5_active & stream_pin_endpoint3_available);
wire blk1000005_r0_c6_commit = (blk1000005_r0_c6_active & stream_pin_endpoint3_available);
wire blk1000005_r0_c7_commit = (blk1000005_r0_c7_active & stream_pin_endpoint3_available);
wire blk1000005_r0_c8_commit = (blk1000005_r0_c8_active & stream_pin_endpoint3_available);
wire blk1000005_r0_c9_commit = (blk1000005_r0_c9_active & stream_pin_endpoint3_available);
wire blk1000005_r0_c10_commit = (blk1000005_r0_c10_active & stream_pin_endpoint3_available);
wire blk1000005_r0_c11_commit = (blk1000005_r0_c11_active & stream_pin_endpoint3_available);
wire blk1000005_r0_c12_commit = (blk1000005_r0_c12_active & stream_pin_endpoint3_available);
wire blk1000005_r0_c13_commit = (blk1000005_r0_c13_active & stream_pin_endpoint3_available);
wire blk1000005_r0_c14_commit = (blk1000005_r0_c14_active & stream_pin_endpoint3_available);
wire blk1000005_r0_c15_commit = (blk1000005_r0_c15_active & stream_pin_endpoint3_available);
wire blk1000005_r0_c16_commit = (blk1000005_r0_c16_active & stream_pin_endpoint3_available);
wire blk1000005_r0_step = (((((((((((((((((blk1000005_r0_live & ((!blk1000005_r0_c0_active) | stream_pin_endpoint3_available)) & ((!blk1000005_r0_c1_active) | stream_pin_endpoint3_available)) & ((!blk1000005_r0_c2_active) | stream_pin_endpoint3_available)) & ((!blk1000005_r0_c3_active) | stream_pin_endpoint3_available)) & ((!blk1000005_r0_c4_active) | stream_pin_endpoint3_available)) & ((!blk1000005_r0_c5_active) | stream_pin_endpoint3_available)) & ((!blk1000005_r0_c6_active) | stream_pin_endpoint3_available)) & ((!blk1000005_r0_c7_active) | stream_pin_endpoint3_available)) & ((!blk1000005_r0_c8_active) | stream_pin_endpoint3_available)) & ((!blk1000005_r0_c9_active) | stream_pin_endpoint3_available)) & ((!blk1000005_r0_c10_active) | stream_pin_endpoint3_available)) & ((!blk1000005_r0_c11_active) | stream_pin_endpoint3_available)) & ((!blk1000005_r0_c12_active) | stream_pin_endpoint3_available)) & ((!blk1000005_r0_c13_active) | stream_pin_endpoint3_available)) & ((!blk1000005_r0_c14_active) | stream_pin_endpoint3_available)) & ((!blk1000005_r0_c15_active) | stream_pin_endpoint3_available)) & ((!blk1000005_r0_c16_active) | stream_pin_endpoint3_available));
wire [31:0] pipeline_b3_v4106_g0_read_e0_w32s = (blk1000003_admission_first ? 32'd3221225471 : pipeline_b3_v4106_g0_q);
wire [31:0] pipeline_b3_v4106_g35_read_e35_w32s = (blk1000003_c35_token_first ? 32'd3221225471 : pipeline_b3_v4106_g35_q);
wire [24:0] pipeline_b3_v4107_g0_read_e0_w25u = (blk1000003_admission_first ? 25'd0 : pipeline_b3_v4107_g0_q);
wire [3:0] pipeline_b3_v4108_g0_read_e1_w4u = (blk1000003_c1_token_first ? 4'd0 : pipeline_b3_v4108_g0_q);
wire [31:0] pipeline_b3_v4109_g0_read_e38_w32s = (blk1000003_c38_token_first ? 32'd0 : pipeline_b3_v4109_g0_q);
wire [31:0] pipeline_b3_v4110_g0_read_e38_w32s = (blk1000003_c38_token_first ? 32'd0 : pipeline_b3_v4110_g0_q);
wire [31:0] pipeline_b3_v4111_g0_read_e38_w32s = (blk1000003_c38_token_first ? 32'd0 : pipeline_b3_v4111_g0_q);
wire [31:0] pipeline_b3_v4112_g0_read_e38_w32s = (blk1000003_c38_token_first ? 32'd0 : pipeline_b3_v4112_g0_q);
wire [31:0] pipeline_b3_v4113_g0_read_e38_w32s = (blk1000003_c38_token_first ? 32'd0 : pipeline_b3_v4113_g0_q);
wire [31:0] pipeline_b3_v4114_g0_read_e38_w32s = (blk1000003_c38_token_first ? 32'd0 : pipeline_b3_v4114_g0_q);
wire [31:0] pipeline_b3_v4115_g0_read_e38_w32s = (blk1000003_c38_token_first ? 32'd0 : pipeline_b3_v4115_g0_q);
wire [31:0] pipeline_b3_v4116_g0_read_e38_w32s = (blk1000003_c38_token_first ? 32'd0 : pipeline_b3_v4116_g0_q);
wire [31:0] pipeline_b3_v4117_g0_read_e38_w32s = (blk1000003_c38_token_first ? 32'd0 : pipeline_b3_v4117_g0_q);
wire [31:0] pipeline_b3_v4118_g0_read_e38_w32s = (blk1000003_c38_token_first ? 32'd0 : pipeline_b3_v4118_g0_q);
wire [31:0] pipeline_b3_v4119_g0_read_e38_w32s = (blk1000003_c38_token_first ? 32'd0 : pipeline_b3_v4119_g0_q);
wire [31:0] pipeline_b3_v4120_g0_read_e38_w32s = (blk1000003_c38_token_first ? 32'd0 : pipeline_b3_v4120_g0_q);
wire [31:0] pipeline_b3_v4121_g0_read_e38_w32s = (blk1000003_c38_token_first ? 32'd0 : pipeline_b3_v4121_g0_q);
wire [31:0] pipeline_b3_v4122_g0_read_e38_w32s = (blk1000003_c38_token_first ? 32'd0 : pipeline_b3_v4122_g0_q);
wire [31:0] pipeline_b3_v4123_g0_read_e38_w32s = (blk1000003_c38_token_first ? 32'd0 : pipeline_b3_v4123_g0_q);
wire [31:0] pipeline_b3_v4124_g0_read_e38_w32s = (blk1000003_c38_token_first ? 32'd0 : pipeline_b3_v4124_g0_q);
wire [15:0] pipeline_b3_v4197_g0_read_e1_w16s = pipeline_b3_v4197_g0_q;
wire [31:0] pipeline_b3_v4197_g0_read_e1_w32s = pipeline_b3_v4197_g0_q;
wire [15:0] pipeline_b3_v4198_g0_read_e1_w16s = pipeline_b3_v4198_g0_q;
wire [31:0] pipeline_b3_v4198_g0_read_e1_w32s = pipeline_b3_v4198_g0_q;
wire blk1000001_r0_take_0 = (blk1000001_r0_c1_commit & blk1000001_c1_branch_use_e1);
wire blk1000001_r0_take_1 = (blk1000001_r0_c1_commit & (!blk1000001_c1_branch_use_e1));
wire blk1000003_r0_take_0 = (blk1000003_r0_c39_selected & blk1000003_r0_drain_last);
wire blk1000001_r0_reset = (blk1000005_r0_c16_commit | (blk1000001_r0_take_0 | blk1000001_r0_take_1));
wire blk1000003_r0_reset = (blk1000002_r0_live | blk1000003_r0_take_0);
wire blk1000003_r0_live_next = (blk1000002_r0_live | (blk1000003_r0_token_q & (!blk1000003_r0_take_0)));
wire blk1000005_r0_reset = ((blk1000001_r0_take_0 | blk1000004_r0_live) | blk1000005_r0_c16_commit);
wire input_home_p0_pop = (blk1000001_r0_c0_commit | blk1000001_r0_c1_commit);
wire input_home_p0_present = (|input_home_p0_count);
wire [1:0] input_home_p0_remaining = (input_home_p0_count - {{1{1'b0}}, input_home_p0_pop});
wire [31:0] input_home_p0_head0 = input_home_p0_f0_r0;
wire [31:0] input_home_p0_head1 = input_home_p0_f1_r0;
wire endpoint0_ready = endpoint0_ready_q;
wire endpoint0_valid = (input_home_p0_present | stream_pin_endpoint0_peer);
wire endpoint0_handshake = (stream_pin_endpoint0_peer & endpoint0_ready);
wire stream_capture_b3_c0_p1_take_r0;
wire stream_capture_b3_c0_p1_admission_ready_r0 = (stream_capture_b3_c0_p1_full_r0 | stream_capture_b3_c0_p1_take_r0);
wire input_capture_p1_next_owner = (((blk1000003_r0_preparation_next & stream_pin_endpoint2_available_next) & (!((stream_capture_b3_c0_p1_full_r0 | stream_capture_b3_c0_p1_take_r0) & (!blk1000003_r0_admit)))) ? 1'd0 : input_capture_p1_owner_q);
wire endpoint1_ready = endpoint1_ready_q;
wire endpoint1_handshake = (stream_pin_endpoint1_peer & endpoint1_ready);
wire [5:0] stream_reserved_p2_next = ((stream_reserved_p2 + {{5{1'b0}}, blk1000003_r0_admit}) - {{5{1'b0}}, blk1000003_r0_c38_selected});
wire [5:0] endpoint2_reserved = stream_reserved_p2;
wire [31:0] stream_payload_b5_c0_p3_r0_f0;
wire [31:0] stream_payload_b5_c1_p3_r0_f0;
wire [31:0] stream_payload_b5_c2_p3_r0_f0;
wire [31:0] stream_payload_b5_c3_p3_r0_f0;
wire [31:0] stream_payload_b5_c4_p3_r0_f0;
wire [31:0] stream_payload_b5_c5_p3_r0_f0;
wire [31:0] stream_payload_b5_c6_p3_r0_f0;
wire [31:0] stream_payload_b5_c7_p3_r0_f0;
wire [31:0] stream_payload_b5_c8_p3_r0_f0;
wire [31:0] stream_payload_b5_c9_p3_r0_f0;
wire [31:0] stream_payload_b5_c10_p3_r0_f0;
wire [31:0] stream_payload_b5_c11_p3_r0_f0;
wire [31:0] stream_payload_b5_c12_p3_r0_f0;
wire [31:0] stream_payload_b5_c13_p3_r0_f0;
wire [31:0] stream_payload_b5_c14_p3_r0_f0;
wire [31:0] stream_payload_b5_c15_p3_r0_f0;
wire [31:0] stream_payload_b5_c16_p3_r0_f0;
wire [31:0] stream_enqueue_p3_field0 = ((((((blk1000005_r0_c0_commit ? stream_payload_b5_c0_p3_r0_f0 : 32'd0) | (blk1000005_r0_c1_commit ? stream_payload_b5_c1_p3_r0_f0 : 32'd0)) | ((blk1000005_r0_c2_commit ? stream_payload_b5_c2_p3_r0_f0 : 32'd0) | (blk1000005_r0_c3_commit ? stream_payload_b5_c3_p3_r0_f0 : 32'd0))) | (((blk1000005_r0_c4_commit ? stream_payload_b5_c4_p3_r0_f0 : 32'd0) | (blk1000005_r0_c5_commit ? stream_payload_b5_c5_p3_r0_f0 : 32'd0)) | ((blk1000005_r0_c6_commit ? stream_payload_b5_c6_p3_r0_f0 : 32'd0) | (blk1000005_r0_c7_commit ? stream_payload_b5_c7_p3_r0_f0 : 32'd0)))) | ((((blk1000005_r0_c8_commit ? stream_payload_b5_c8_p3_r0_f0 : 32'd0) | (blk1000005_r0_c9_commit ? stream_payload_b5_c9_p3_r0_f0 : 32'd0)) | ((blk1000005_r0_c10_commit ? stream_payload_b5_c10_p3_r0_f0 : 32'd0) | (blk1000005_r0_c11_commit ? stream_payload_b5_c11_p3_r0_f0 : 32'd0))) | (((blk1000005_r0_c12_commit ? stream_payload_b5_c12_p3_r0_f0 : 32'd0) | (blk1000005_r0_c13_commit ? stream_payload_b5_c13_p3_r0_f0 : 32'd0)) | ((blk1000005_r0_c14_commit ? stream_payload_b5_c14_p3_r0_f0 : 32'd0) | (blk1000005_r0_c15_commit ? stream_payload_b5_c15_p3_r0_f0 : 32'd0))))) | (blk1000005_r0_c16_commit ? stream_payload_b5_c16_p3_r0_f0 : 32'd0));
wire endpoint3_quota = ((((((((((((((((blk1000005_r0_c0_active | blk1000005_r0_c1_active) | blk1000005_r0_c2_active) | blk1000005_r0_c3_active) | blk1000005_r0_c4_active) | blk1000005_r0_c5_active) | blk1000005_r0_c6_active) | blk1000005_r0_c7_active) | blk1000005_r0_c8_active) | blk1000005_r0_c9_active) | blk1000005_r0_c10_active) | blk1000005_r0_c11_active) | blk1000005_r0_c12_active) | blk1000005_r0_c13_active) | blk1000005_r0_c14_active) | blk1000005_r0_c15_active) | blk1000005_r0_c16_active);
wire endpoint3_enqueue = ((((((((((((((((blk1000005_r0_c0_commit | blk1000005_r0_c1_commit) | blk1000005_r0_c2_commit) | blk1000005_r0_c3_commit) | blk1000005_r0_c4_commit) | blk1000005_r0_c5_commit) | blk1000005_r0_c6_commit) | blk1000005_r0_c7_commit) | blk1000005_r0_c8_commit) | blk1000005_r0_c9_commit) | blk1000005_r0_c10_commit) | blk1000005_r0_c11_commit) | blk1000005_r0_c12_commit) | blk1000005_r0_c13_commit) | blk1000005_r0_c14_commit) | blk1000005_r0_c15_commit) | blk1000005_r0_c16_commit);
wire capture_b3_c0_s1_enable_source_issue = blk1000003_commit[0];
wire [4:0] capture_b3_c0_s1_enable_source_r0_next = capture_b3_c0_s1_enable_source_r0_next_q;
wire [4:0] capture_b3_c0_s1_row_read_e30_age30_r0 = capture_b3_c0_s1_enable_source_r0_age29_q;
wire [4:0] capture_b3_c0_s1_enable_source_allocated = (capture_b3_c0_s1_enable_source_issue ? capture_b3_c0_s1_enable_source_r0_next : 5'd0);
wire capture_b3_c0_s2_enable_source_issue = blk1000003_commit[0];
wire [4:0] capture_b3_c0_s2_enable_source_r0_next = capture_b3_c0_s2_enable_source_r0_next_q;
wire [4:0] capture_b3_c0_s2_row_read_e1_age1_r0 = capture_b3_c0_s2_enable_source_r0_age0_q;
wire [4:0] capture_b3_c0_s2_row_read_e2_age2_r0 = capture_b3_c0_s2_enable_source_r0_age1_q;
wire [4:0] capture_b3_c0_s2_row_read_e3_age3_r0 = capture_b3_c0_s2_enable_source_r0_age2_q;
wire [4:0] capture_b3_c0_s2_row_read_e4_age4_r0 = capture_b3_c0_s2_enable_source_r0_age3_q;
wire [4:0] capture_b3_c0_s2_row_read_e5_age5_r0 = capture_b3_c0_s2_enable_source_r0_age4_q;
wire [4:0] capture_b3_c0_s2_row_read_e7_age7_r0 = capture_b3_c0_s2_enable_source_r0_age6_q;
wire [4:0] capture_b3_c0_s2_row_read_e9_age9_r0 = capture_b3_c0_s2_enable_source_r0_age8_q;
wire [4:0] capture_b3_c0_s2_row_read_e11_age11_r0 = capture_b3_c0_s2_enable_source_r0_age10_q;
wire [4:0] capture_b3_c0_s2_row_read_e14_age14_r0 = capture_b3_c0_s2_enable_source_r0_age13_q;
wire [4:0] capture_b3_c0_s2_row_read_e16_age16_r0 = capture_b3_c0_s2_enable_source_r0_age15_q;
wire [4:0] capture_b3_c0_s2_row_read_e19_age19_r0 = capture_b3_c0_s2_enable_source_r0_age18_q;
wire [4:0] capture_b3_c0_s2_row_read_e23_age23_r0 = capture_b3_c0_s2_enable_source_r0_age22_q;
wire [4:0] capture_b3_c0_s2_row_read_e26_age26_r0 = capture_b3_c0_s2_enable_source_r0_age25_q;
wire [4:0] capture_b3_c0_s2_row_read_e30_age30_r0 = capture_b3_c0_s2_enable_source_r0_age29_q;
wire [4:0] capture_b3_c0_s2_enable_source_allocated = (capture_b3_c0_s2_enable_source_issue ? capture_b3_c0_s2_enable_source_r0_next : 5'd0);
wire capture_b3_c0_s6_enable_source_issue = blk1000003_commit[0];
wire [5:0] capture_b3_c0_s6_enable_source_r0_next = capture_b3_c0_s6_enable_source_r0_next_q;
wire [5:0] capture_b3_c0_s6_row_read_e1_age1_r0 = capture_b3_c0_s6_enable_source_r0_age0_q;
wire [5:0] capture_b3_c0_s6_row_read_e35_age35_r0 = capture_b3_c0_s6_enable_source_r0_age34_q;
wire [5:0] capture_b3_c0_s6_row_read_e36_age36_r0 = capture_b3_c0_s6_enable_source_r0_age35_q;
wire [5:0] capture_b3_c0_s6_enable_source_allocated = (capture_b3_c0_s6_enable_source_issue ? capture_b3_c0_s6_enable_source_r0_next : 6'd0);
wire capture_b3_c1_s0_enable_source_issue = blk1000003_commit[1];
wire [4:0] capture_b3_c1_s0_enable_source_r0_next = capture_b3_c1_s0_enable_source_r0_next_q;
wire [4:0] capture_b3_c1_s0_row_read_e2_age1_r0 = capture_b3_c1_s0_enable_source_r0_age0_q;
wire [4:0] capture_b3_c1_s0_row_read_e3_age2_r0 = capture_b3_c1_s0_enable_source_r0_age1_q;
wire [4:0] capture_b3_c1_s0_row_read_e4_age3_r0 = capture_b3_c1_s0_enable_source_r0_age2_q;
wire [4:0] capture_b3_c1_s0_row_read_e6_age5_r0 = capture_b3_c1_s0_enable_source_r0_age4_q;
wire [4:0] capture_b3_c1_s0_row_read_e7_age6_r0 = capture_b3_c1_s0_enable_source_r0_age5_q;
wire [4:0] capture_b3_c1_s0_row_read_e9_age8_r0 = capture_b3_c1_s0_enable_source_r0_age7_q;
wire [4:0] capture_b3_c1_s0_row_read_e12_age11_r0 = capture_b3_c1_s0_enable_source_r0_age10_q;
wire [4:0] capture_b3_c1_s0_row_read_e14_age13_r0 = capture_b3_c1_s0_enable_source_r0_age12_q;
wire [4:0] capture_b3_c1_s0_row_read_e17_age16_r0 = capture_b3_c1_s0_enable_source_r0_age15_q;
wire [4:0] capture_b3_c1_s0_row_read_e20_age19_r0 = capture_b3_c1_s0_enable_source_r0_age18_q;
wire [4:0] capture_b3_c1_s0_row_read_e23_age22_r0 = capture_b3_c1_s0_enable_source_r0_age21_q;
wire [4:0] capture_b3_c1_s0_row_read_e27_age26_r0 = capture_b3_c1_s0_enable_source_r0_age25_q;
wire [4:0] capture_b3_c1_s0_row_read_e31_age30_r0 = capture_b3_c1_s0_enable_source_r0_age29_q;
wire [4:0] capture_b3_c1_s0_enable_source_allocated = (capture_b3_c1_s0_enable_source_issue ? capture_b3_c1_s0_enable_source_r0_next : 5'd0);
wire capture_b3_c1_s6_enable_source_issue = blk1000003_commit[1];
wire [4:0] capture_b3_c1_s6_enable_source_r0_next = capture_b3_c1_s6_enable_source_r0_next_q;
wire [4:0] capture_b3_c1_s6_row_read_e2_age1_r0 = capture_b3_c1_s6_enable_source_r0_age0_q;
wire [4:0] capture_b3_c1_s6_row_read_e3_age2_r0 = capture_b3_c1_s6_enable_source_r0_age1_q;
wire [4:0] capture_b3_c1_s6_row_read_e4_age3_r0 = capture_b3_c1_s6_enable_source_r0_age2_q;
wire [4:0] capture_b3_c1_s6_row_read_e6_age5_r0 = capture_b3_c1_s6_enable_source_r0_age4_q;
wire [4:0] capture_b3_c1_s6_row_read_e8_age7_r0 = capture_b3_c1_s6_enable_source_r0_age6_q;
wire [4:0] capture_b3_c1_s6_row_read_e10_age9_r0 = capture_b3_c1_s6_enable_source_r0_age8_q;
wire [4:0] capture_b3_c1_s6_row_read_e12_age11_r0 = capture_b3_c1_s6_enable_source_r0_age10_q;
wire [4:0] capture_b3_c1_s6_row_read_e14_age13_r0 = capture_b3_c1_s6_enable_source_r0_age12_q;
wire [4:0] capture_b3_c1_s6_row_read_e17_age16_r0 = capture_b3_c1_s6_enable_source_r0_age15_q;
wire [4:0] capture_b3_c1_s6_row_read_e20_age19_r0 = capture_b3_c1_s6_enable_source_r0_age18_q;
wire [4:0] capture_b3_c1_s6_row_read_e23_age22_r0 = capture_b3_c1_s6_enable_source_r0_age21_q;
wire [4:0] capture_b3_c1_s6_row_read_e27_age26_r0 = capture_b3_c1_s6_enable_source_r0_age25_q;
wire [4:0] capture_b3_c1_s6_row_read_e31_age30_r0 = capture_b3_c1_s6_enable_source_r0_age29_q;
wire [4:0] capture_b3_c1_s6_enable_source_allocated = (capture_b3_c1_s6_enable_source_issue ? capture_b3_c1_s6_enable_source_r0_next : 5'd0);
wire capture_b3_c1_s19_enable_source_issue = blk1000003_commit[1];
wire [4:0] capture_b3_c1_s19_enable_source_r0_next = capture_b3_c1_s19_enable_source_r0_next_q;
wire [4:0] capture_b3_c1_s19_row_read_e30_age29_r0 = capture_b3_c1_s19_enable_source_r0_age28_q;
wire [4:0] capture_b3_c1_s19_enable_source_allocated = (capture_b3_c1_s19_enable_source_issue ? capture_b3_c1_s19_enable_source_r0_next : 5'd0);
wire capture_b3_c1_s21_enable_source_issue = blk1000003_commit[1];
wire [5:0] capture_b3_c1_s21_enable_source_r0_next = capture_b3_c1_s21_enable_source_r0_next_q;
wire [5:0] capture_b3_c1_s21_row_read_e36_age35_r0 = capture_b3_c1_s21_enable_source_r0_age34_q;
wire [5:0] capture_b3_c1_s21_enable_source_allocated = (capture_b3_c1_s21_enable_source_issue ? capture_b3_c1_s21_enable_source_r0_next : 6'd0);
wire capture_b3_c1_s22_enable_source_issue = blk1000003_commit[1];
wire [5:0] capture_b3_c1_s22_enable_source_r0_next = capture_b3_c1_s22_enable_source_r0_next_q;
wire [5:0] capture_b3_c1_s22_row_read_e36_age35_r0 = capture_b3_c1_s22_enable_source_r0_age34_q;
wire [5:0] capture_b3_c1_s22_enable_source_allocated = (capture_b3_c1_s22_enable_source_issue ? capture_b3_c1_s22_enable_source_r0_next : 6'd0);
wire capture_b3_c1_s24_enable_source_issue = blk1000003_commit[1];
wire [5:0] capture_b3_c1_s24_enable_source_r0_next = capture_b3_c1_s24_enable_source_r0_next_q;
wire [5:0] capture_b3_c1_s24_row_read_e36_age35_r0 = capture_b3_c1_s24_enable_source_r0_age34_q;
wire [5:0] capture_b3_c1_s24_enable_source_allocated = (capture_b3_c1_s24_enable_source_issue ? capture_b3_c1_s24_enable_source_r0_next : 6'd0);
wire capture_b3_c1_s25_enable_source_issue = blk1000003_commit[1];
wire [5:0] capture_b3_c1_s25_enable_source_r0_next = capture_b3_c1_s25_enable_source_r0_next_q;
wire [5:0] capture_b3_c1_s25_row_read_e36_age35_r0 = capture_b3_c1_s25_enable_source_r0_age34_q;
wire [5:0] capture_b3_c1_s25_enable_source_allocated = (capture_b3_c1_s25_enable_source_issue ? capture_b3_c1_s25_enable_source_r0_next : 6'd0);
wire capture_b3_c2_s5_enable_source_issue = blk1000003_commit[2];
wire [4:0] capture_b3_c2_s5_enable_source_r0_next = capture_b3_c2_s5_enable_source_r0_next_q;
wire [4:0] capture_b3_c2_s5_row_read_e3_age1_r0 = capture_b3_c2_s5_enable_source_r0_age0_q;
wire [4:0] capture_b3_c2_s5_row_read_e5_age3_r0 = capture_b3_c2_s5_enable_source_r0_age2_q;
wire [4:0] capture_b3_c2_s5_row_read_e6_age4_r0 = capture_b3_c2_s5_enable_source_r0_age3_q;
wire [4:0] capture_b3_c2_s5_row_read_e8_age6_r0 = capture_b3_c2_s5_enable_source_r0_age5_q;
wire [4:0] capture_b3_c2_s5_row_read_e10_age8_r0 = capture_b3_c2_s5_enable_source_r0_age7_q;
wire [4:0] capture_b3_c2_s5_row_read_e12_age10_r0 = capture_b3_c2_s5_enable_source_r0_age9_q;
wire [4:0] capture_b3_c2_s5_row_read_e15_age13_r0 = capture_b3_c2_s5_enable_source_r0_age12_q;
wire [4:0] capture_b3_c2_s5_row_read_e17_age15_r0 = capture_b3_c2_s5_enable_source_r0_age14_q;
wire [4:0] capture_b3_c2_s5_row_read_e20_age18_r0 = capture_b3_c2_s5_enable_source_r0_age17_q;
wire [4:0] capture_b3_c2_s5_row_read_e24_age22_r0 = capture_b3_c2_s5_enable_source_r0_age21_q;
wire [4:0] capture_b3_c2_s5_row_read_e27_age25_r0 = capture_b3_c2_s5_enable_source_r0_age24_q;
wire [4:0] capture_b3_c2_s5_row_read_e32_age30_r0 = capture_b3_c2_s5_enable_source_r0_age29_q;
wire [4:0] capture_b3_c2_s5_enable_source_allocated = (capture_b3_c2_s5_enable_source_issue ? capture_b3_c2_s5_enable_source_r0_next : 5'd0);
wire capture_b3_c3_s14_enable_source_issue = blk1000003_commit[3];
wire capture_b3_c3_s14_enable_source_r0_next = capture_b3_c3_s14_enable_source_r0_next_q;
wire capture_b3_c3_s14_row_read_e5_age2_r0 = capture_b3_c3_s14_enable_source_r0_age1_q;
wire capture_b3_c3_s14_enable_source_allocated = (capture_b3_c3_s14_enable_source_issue ? capture_b3_c3_s14_enable_source_r0_next : 1'd0);
wire capture_b3_c4_s0_enable_source_issue = blk1000003_commit[4];
wire [4:0] capture_b3_c4_s0_enable_source_r0_next = capture_b3_c4_s0_enable_source_r0_next_q;
wire [4:0] capture_b3_c4_s0_row_read_e5_age1_r0 = capture_b3_c4_s0_enable_source_r0_age0_q;
wire [4:0] capture_b3_c4_s0_row_read_e6_age2_r0 = capture_b3_c4_s0_enable_source_r0_age1_q;
wire [4:0] capture_b3_c4_s0_row_read_e8_age4_r0 = capture_b3_c4_s0_enable_source_r0_age3_q;
wire [4:0] capture_b3_c4_s0_row_read_e10_age6_r0 = capture_b3_c4_s0_enable_source_r0_age5_q;
wire [4:0] capture_b3_c4_s0_row_read_e12_age8_r0 = capture_b3_c4_s0_enable_source_r0_age7_q;
wire [4:0] capture_b3_c4_s0_row_read_e15_age11_r0 = capture_b3_c4_s0_enable_source_r0_age10_q;
wire [4:0] capture_b3_c4_s0_row_read_e18_age14_r0 = capture_b3_c4_s0_enable_source_r0_age13_q;
wire [4:0] capture_b3_c4_s0_row_read_e21_age17_r0 = capture_b3_c4_s0_enable_source_r0_age16_q;
wire [4:0] capture_b3_c4_s0_row_read_e24_age20_r0 = capture_b3_c4_s0_enable_source_r0_age19_q;
wire [4:0] capture_b3_c4_s0_row_read_e27_age23_r0 = capture_b3_c4_s0_enable_source_r0_age22_q;
wire [4:0] capture_b3_c4_s0_row_read_e32_age28_r0 = capture_b3_c4_s0_enable_source_r0_age27_q;
wire [4:0] capture_b3_c4_s0_enable_source_allocated = (capture_b3_c4_s0_enable_source_issue ? capture_b3_c4_s0_enable_source_r0_next : 5'd0);
wire capture_b3_c4_s13_enable_source_issue = blk1000003_commit[4];
wire capture_b3_c4_s13_enable_source_r0_next = capture_b3_c4_s13_enable_source_r0_next_q;
wire capture_b3_c4_s13_row_read_e6_age2_r0 = capture_b3_c4_s13_enable_source_r0_age1_q;
wire capture_b3_c4_s13_enable_source_allocated = (capture_b3_c4_s13_enable_source_issue ? capture_b3_c4_s13_enable_source_r0_next : 1'd0);
wire capture_b3_c4_s14_enable_source_issue = blk1000003_commit[4];
wire capture_b3_c4_s14_enable_source_r0_next = capture_b3_c4_s14_enable_source_r0_next_q;
wire capture_b3_c4_s14_row_read_e6_age2_r0 = capture_b3_c4_s14_enable_source_r0_age1_q;
wire capture_b3_c4_s14_enable_source_allocated = (capture_b3_c4_s14_enable_source_issue ? capture_b3_c4_s14_enable_source_r0_next : 1'd0);
wire capture_b3_c5_s2_enable_source_issue = blk1000003_commit[5];
wire [4:0] capture_b3_c5_s2_enable_source_r0_next = capture_b3_c5_s2_enable_source_r0_next_q;
wire [4:0] capture_b3_c5_s2_row_read_e7_age2_r0 = capture_b3_c5_s2_enable_source_r0_age1_q;
wire [4:0] capture_b3_c5_s2_row_read_e8_age3_r0 = capture_b3_c5_s2_enable_source_r0_age2_q;
wire [4:0] capture_b3_c5_s2_row_read_e10_age5_r0 = capture_b3_c5_s2_enable_source_r0_age4_q;
wire [4:0] capture_b3_c5_s2_row_read_e13_age8_r0 = capture_b3_c5_s2_enable_source_r0_age7_q;
wire [4:0] capture_b3_c5_s2_row_read_e15_age10_r0 = capture_b3_c5_s2_enable_source_r0_age9_q;
wire [4:0] capture_b3_c5_s2_row_read_e18_age13_r0 = capture_b3_c5_s2_enable_source_r0_age12_q;
wire [4:0] capture_b3_c5_s2_row_read_e21_age16_r0 = capture_b3_c5_s2_enable_source_r0_age15_q;
wire [4:0] capture_b3_c5_s2_row_read_e24_age19_r0 = capture_b3_c5_s2_enable_source_r0_age18_q;
wire [4:0] capture_b3_c5_s2_row_read_e28_age23_r0 = capture_b3_c5_s2_enable_source_r0_age22_q;
wire [4:0] capture_b3_c5_s2_row_read_e32_age27_r0 = capture_b3_c5_s2_enable_source_r0_age26_q;
wire [4:0] capture_b3_c5_s2_enable_source_allocated = (capture_b3_c5_s2_enable_source_issue ? capture_b3_c5_s2_enable_source_r0_next : 5'd0);
wire capture_b3_c5_s5_enable_source_issue = blk1000003_commit[5];
wire capture_b3_c5_s5_enable_source_r0_next = capture_b3_c5_s5_enable_source_r0_next_q;
wire capture_b3_c5_s5_row_read_e6_age1_r0 = capture_b3_c5_s5_enable_source_r0_age0_q;
wire capture_b3_c5_s5_row_read_e7_age2_r0 = capture_b3_c5_s5_enable_source_r0_age1_q;
wire capture_b3_c5_s5_enable_source_allocated = (capture_b3_c5_s5_enable_source_issue ? capture_b3_c5_s5_enable_source_r0_next : 1'd0);
wire capture_b3_c5_s6_enable_source_issue = blk1000003_commit[5];
wire capture_b3_c5_s6_enable_source_r0_next = capture_b3_c5_s6_enable_source_r0_next_q;
wire capture_b3_c5_s6_row_read_e6_age1_r0 = capture_b3_c5_s6_enable_source_r0_age0_q;
wire capture_b3_c5_s6_row_read_e7_age2_r0 = capture_b3_c5_s6_enable_source_r0_age1_q;
wire capture_b3_c5_s6_enable_source_allocated = (capture_b3_c5_s6_enable_source_issue ? capture_b3_c5_s6_enable_source_r0_next : 1'd0);
wire capture_b3_c5_s8_enable_source_issue = blk1000003_commit[5];
wire [4:0] capture_b3_c5_s8_enable_source_r0_next = capture_b3_c5_s8_enable_source_r0_next_q;
wire [4:0] capture_b3_c5_s8_row_read_e31_age26_r0 = capture_b3_c5_s8_enable_source_r0_age25_q;
wire [4:0] capture_b3_c5_s8_enable_source_allocated = (capture_b3_c5_s8_enable_source_issue ? capture_b3_c5_s8_enable_source_r0_next : 5'd0);
wire capture_b3_c6_s11_enable_source_issue = blk1000003_commit[6];
wire capture_b3_c6_s11_enable_source_r0_next = capture_b3_c6_s11_enable_source_r0_next_q;
wire capture_b3_c6_s11_row_read_e8_age2_r0 = capture_b3_c6_s11_enable_source_r0_age1_q;
wire capture_b3_c6_s11_enable_source_allocated = (capture_b3_c6_s11_enable_source_issue ? capture_b3_c6_s11_enable_source_r0_next : 1'd0);
wire capture_b3_c6_s12_enable_source_issue = blk1000003_commit[6];
wire capture_b3_c6_s12_enable_source_r0_next = capture_b3_c6_s12_enable_source_r0_next_q;
wire capture_b3_c6_s12_row_read_e7_age1_r0 = capture_b3_c6_s12_enable_source_r0_age0_q;
wire capture_b3_c6_s12_row_read_e8_age2_r0 = capture_b3_c6_s12_enable_source_r0_age1_q;
wire capture_b3_c6_s12_enable_source_allocated = (capture_b3_c6_s12_enable_source_issue ? capture_b3_c6_s12_enable_source_r0_next : 1'd0);
wire capture_b3_c7_s1_enable_source_issue = blk1000003_commit[7];
wire [4:0] capture_b3_c7_s1_enable_source_r0_next = capture_b3_c7_s1_enable_source_r0_next_q;
wire [4:0] capture_b3_c7_s1_row_read_e9_age2_r0 = capture_b3_c7_s1_enable_source_r0_age1_q;
wire [4:0] capture_b3_c7_s1_row_read_e11_age4_r0 = capture_b3_c7_s1_enable_source_r0_age3_q;
wire [4:0] capture_b3_c7_s1_row_read_e13_age6_r0 = capture_b3_c7_s1_enable_source_r0_age5_q;
wire [4:0] capture_b3_c7_s1_row_read_e15_age8_r0 = capture_b3_c7_s1_enable_source_r0_age7_q;
wire [4:0] capture_b3_c7_s1_row_read_e18_age11_r0 = capture_b3_c7_s1_enable_source_r0_age10_q;
wire [4:0] capture_b3_c7_s1_row_read_e21_age14_r0 = capture_b3_c7_s1_enable_source_r0_age13_q;
wire [4:0] capture_b3_c7_s1_row_read_e24_age17_r0 = capture_b3_c7_s1_enable_source_r0_age16_q;
wire [4:0] capture_b3_c7_s1_row_read_e28_age21_r0 = capture_b3_c7_s1_enable_source_r0_age20_q;
wire [4:0] capture_b3_c7_s1_row_read_e32_age25_r0 = capture_b3_c7_s1_enable_source_r0_age24_q;
wire [4:0] capture_b3_c7_s1_enable_source_allocated = (capture_b3_c7_s1_enable_source_issue ? capture_b3_c7_s1_enable_source_r0_next : 5'd0);
wire capture_b3_c7_s4_enable_source_issue = blk1000003_commit[7];
wire capture_b3_c7_s4_enable_source_r0_next = capture_b3_c7_s4_enable_source_r0_next_q;
wire capture_b3_c7_s4_row_read_e8_age1_r0 = capture_b3_c7_s4_enable_source_r0_age0_q;
wire capture_b3_c7_s4_row_read_e9_age2_r0 = capture_b3_c7_s4_enable_source_r0_age1_q;
wire capture_b3_c7_s4_enable_source_allocated = (capture_b3_c7_s4_enable_source_issue ? capture_b3_c7_s4_enable_source_r0_next : 1'd0);
wire capture_b3_c7_s5_enable_source_issue = blk1000003_commit[7];
wire capture_b3_c7_s5_enable_source_r0_next = capture_b3_c7_s5_enable_source_r0_next_q;
wire capture_b3_c7_s5_row_read_e9_age2_r0 = capture_b3_c7_s5_enable_source_r0_age1_q;
wire capture_b3_c7_s5_enable_source_allocated = (capture_b3_c7_s5_enable_source_issue ? capture_b3_c7_s5_enable_source_r0_next : 1'd0);
wire capture_b3_c7_s10_enable_source_issue = blk1000003_commit[7];
wire capture_b3_c7_s10_enable_source_r0_next = capture_b3_c7_s10_enable_source_r0_next_q;
wire capture_b3_c7_s10_row_read_e9_age2_r0 = capture_b3_c7_s10_enable_source_r0_age1_q;
wire capture_b3_c7_s10_enable_source_allocated = (capture_b3_c7_s10_enable_source_issue ? capture_b3_c7_s10_enable_source_r0_next : 1'd0);
wire capture_b3_c9_s1_enable_source_issue = blk1000003_commit[9];
wire [4:0] capture_b3_c9_s1_enable_source_r0_next = capture_b3_c9_s1_enable_source_r0_next_q;
wire [4:0] capture_b3_c9_s1_row_read_e11_age2_r0 = capture_b3_c9_s1_enable_source_r0_age1_q;
wire [4:0] capture_b3_c9_s1_row_read_e13_age4_r0 = capture_b3_c9_s1_enable_source_r0_age3_q;
wire [4:0] capture_b3_c9_s1_row_read_e16_age7_r0 = capture_b3_c9_s1_enable_source_r0_age6_q;
wire [4:0] capture_b3_c9_s1_row_read_e18_age9_r0 = capture_b3_c9_s1_enable_source_r0_age8_q;
wire [4:0] capture_b3_c9_s1_row_read_e21_age12_r0 = capture_b3_c9_s1_enable_source_r0_age11_q;
wire [4:0] capture_b3_c9_s1_row_read_e25_age16_r0 = capture_b3_c9_s1_enable_source_r0_age15_q;
wire [4:0] capture_b3_c9_s1_row_read_e28_age19_r0 = capture_b3_c9_s1_enable_source_r0_age18_q;
wire [4:0] capture_b3_c9_s1_row_read_e33_age24_r0 = capture_b3_c9_s1_enable_source_r0_age23_q;
wire [4:0] capture_b3_c9_s1_enable_source_allocated = (capture_b3_c9_s1_enable_source_issue ? capture_b3_c9_s1_enable_source_r0_next : 5'd0);
wire capture_b3_c9_s4_enable_source_issue = blk1000003_commit[9];
wire capture_b3_c9_s4_enable_source_r0_next = capture_b3_c9_s4_enable_source_r0_next_q;
wire capture_b3_c9_s4_row_read_e11_age2_r0 = capture_b3_c9_s4_enable_source_r0_age1_q;
wire capture_b3_c9_s4_enable_source_allocated = (capture_b3_c9_s4_enable_source_issue ? capture_b3_c9_s4_enable_source_r0_next : 1'd0);
wire capture_b3_c9_s5_enable_source_issue = blk1000003_commit[9];
wire capture_b3_c9_s5_enable_source_r0_next = capture_b3_c9_s5_enable_source_r0_next_q;
wire capture_b3_c9_s5_row_read_e11_age2_r0 = capture_b3_c9_s5_enable_source_r0_age1_q;
wire capture_b3_c9_s5_enable_source_allocated = (capture_b3_c9_s5_enable_source_issue ? capture_b3_c9_s5_enable_source_r0_next : 1'd0);
wire capture_b3_c9_s7_enable_source_issue = blk1000003_commit[9];
wire [2:0] capture_b3_c9_s7_enable_source_r0_next = capture_b3_c9_s7_enable_source_r0_next_q;
wire [2:0] capture_b3_c9_s7_row_read_e14_age5_r0 = capture_b3_c9_s7_enable_source_r0_age4_q;
wire [2:0] capture_b3_c9_s7_enable_source_allocated = (capture_b3_c9_s7_enable_source_issue ? capture_b3_c9_s7_enable_source_r0_next : 3'd0);
wire capture_b3_c9_s14_enable_source_issue = blk1000003_commit[9];
wire [1:0] capture_b3_c9_s14_enable_source_r0_next = capture_b3_c9_s14_enable_source_r0_next_q;
wire [1:0] capture_b3_c9_s14_row_read_e12_age3_r0 = capture_b3_c9_s14_enable_source_r0_age2_q;
wire [1:0] capture_b3_c9_s14_enable_source_allocated = (capture_b3_c9_s14_enable_source_issue ? capture_b3_c9_s14_enable_source_r0_next : 2'd0);
wire capture_b3_c9_s15_enable_source_issue = blk1000003_commit[9];
wire [1:0] capture_b3_c9_s15_enable_source_r0_next = capture_b3_c9_s15_enable_source_r0_next_q;
wire [1:0] capture_b3_c9_s15_row_read_e12_age3_r0 = capture_b3_c9_s15_enable_source_r0_age2_q;
wire [1:0] capture_b3_c9_s15_enable_source_allocated = (capture_b3_c9_s15_enable_source_issue ? capture_b3_c9_s15_enable_source_r0_next : 2'd0);
wire capture_b3_c11_s2_enable_source_issue = blk1000003_commit[11];
wire [4:0] capture_b3_c11_s2_enable_source_r0_next = capture_b3_c11_s2_enable_source_r0_next_q;
wire [4:0] capture_b3_c11_s2_row_read_e13_age2_r0 = capture_b3_c11_s2_enable_source_r0_age1_q;
wire [4:0] capture_b3_c11_s2_row_read_e16_age5_r0 = capture_b3_c11_s2_enable_source_r0_age4_q;
wire [4:0] capture_b3_c11_s2_row_read_e19_age8_r0 = capture_b3_c11_s2_enable_source_r0_age7_q;
wire [4:0] capture_b3_c11_s2_row_read_e22_age11_r0 = capture_b3_c11_s2_enable_source_r0_age10_q;
wire [4:0] capture_b3_c11_s2_row_read_e25_age14_r0 = capture_b3_c11_s2_enable_source_r0_age13_q;
wire [4:0] capture_b3_c11_s2_row_read_e28_age17_r0 = capture_b3_c11_s2_enable_source_r0_age16_q;
wire [4:0] capture_b3_c11_s2_row_read_e33_age22_r0 = capture_b3_c11_s2_enable_source_r0_age21_q;
wire [4:0] capture_b3_c11_s2_enable_source_allocated = (capture_b3_c11_s2_enable_source_issue ? capture_b3_c11_s2_enable_source_r0_next : 5'd0);
wire capture_b3_c11_s5_enable_source_issue = blk1000003_commit[11];
wire [1:0] capture_b3_c11_s5_enable_source_r0_next = capture_b3_c11_s5_enable_source_r0_next_q;
wire [1:0] capture_b3_c11_s5_row_read_e12_age1_r0 = capture_b3_c11_s5_enable_source_r0_age0_q;
wire [1:0] capture_b3_c11_s5_row_read_e14_age3_r0 = capture_b3_c11_s5_enable_source_r0_age2_q;
wire [1:0] capture_b3_c11_s5_enable_source_allocated = (capture_b3_c11_s5_enable_source_issue ? capture_b3_c11_s5_enable_source_r0_next : 2'd0);
wire capture_b3_c11_s6_enable_source_issue = blk1000003_commit[11];
wire [1:0] capture_b3_c11_s6_enable_source_r0_next = capture_b3_c11_s6_enable_source_r0_next_q;
wire [1:0] capture_b3_c11_s6_row_read_e12_age1_r0 = capture_b3_c11_s6_enable_source_r0_age0_q;
wire [1:0] capture_b3_c11_s6_row_read_e14_age3_r0 = capture_b3_c11_s6_enable_source_r0_age2_q;
wire [1:0] capture_b3_c11_s6_enable_source_allocated = (capture_b3_c11_s6_enable_source_issue ? capture_b3_c11_s6_enable_source_r0_next : 2'd0);
wire capture_b3_c12_s10_enable_source_issue = blk1000003_commit[12];
wire capture_b3_c12_s10_enable_source_r0_next = capture_b3_c12_s10_enable_source_r0_next_q;
wire capture_b3_c12_s10_row_read_e14_age2_r0 = capture_b3_c12_s10_enable_source_r0_age1_q;
wire capture_b3_c12_s10_enable_source_allocated = (capture_b3_c12_s10_enable_source_issue ? capture_b3_c12_s10_enable_source_r0_next : 1'd0);
wire capture_b3_c12_s11_enable_source_issue = blk1000003_commit[12];
wire capture_b3_c12_s11_enable_source_r0_next = capture_b3_c12_s11_enable_source_r0_next_q;
wire capture_b3_c12_s11_row_read_e14_age2_r0 = capture_b3_c12_s11_enable_source_r0_age1_q;
wire capture_b3_c12_s11_enable_source_allocated = (capture_b3_c12_s11_enable_source_issue ? capture_b3_c12_s11_enable_source_r0_next : 1'd0);
wire capture_b3_c14_s0_enable_source_issue = blk1000003_commit[14];
wire [4:0] capture_b3_c14_s0_enable_source_r0_next = capture_b3_c14_s0_enable_source_r0_next_q;
wire [4:0] capture_b3_c14_s0_row_read_e16_age2_r0 = capture_b3_c14_s0_enable_source_r0_age1_q;
wire [4:0] capture_b3_c14_s0_row_read_e19_age5_r0 = capture_b3_c14_s0_enable_source_r0_age4_q;
wire [4:0] capture_b3_c14_s0_row_read_e22_age8_r0 = capture_b3_c14_s0_enable_source_r0_age7_q;
wire [4:0] capture_b3_c14_s0_row_read_e25_age11_r0 = capture_b3_c14_s0_enable_source_r0_age10_q;
wire [4:0] capture_b3_c14_s0_row_read_e29_age15_r0 = capture_b3_c14_s0_enable_source_r0_age14_q;
wire [4:0] capture_b3_c14_s0_row_read_e33_age19_r0 = capture_b3_c14_s0_enable_source_r0_age18_q;
wire [4:0] capture_b3_c14_s0_enable_source_allocated = (capture_b3_c14_s0_enable_source_issue ? capture_b3_c14_s0_enable_source_r0_next : 5'd0);
wire capture_b3_c14_s3_enable_source_issue = blk1000003_commit[14];
wire capture_b3_c14_s3_enable_source_r0_next = capture_b3_c14_s3_enable_source_r0_next_q;
wire capture_b3_c14_s3_row_read_e16_age2_r0 = capture_b3_c14_s3_enable_source_r0_age1_q;
wire capture_b3_c14_s3_enable_source_allocated = (capture_b3_c14_s3_enable_source_issue ? capture_b3_c14_s3_enable_source_r0_next : 1'd0);
wire capture_b3_c14_s4_enable_source_issue = blk1000003_commit[14];
wire [1:0] capture_b3_c14_s4_enable_source_r0_next = capture_b3_c14_s4_enable_source_r0_next_q;
wire [1:0] capture_b3_c14_s4_row_read_e17_age3_r0 = capture_b3_c14_s4_enable_source_r0_age2_q;
wire [1:0] capture_b3_c14_s4_enable_source_allocated = (capture_b3_c14_s4_enable_source_issue ? capture_b3_c14_s4_enable_source_r0_next : 2'd0);
wire capture_b3_c14_s8_enable_source_issue = blk1000003_commit[14];
wire [3:0] capture_b3_c14_s8_enable_source_r0_next = capture_b3_c14_s8_enable_source_r0_next_q;
wire [3:0] capture_b3_c14_s8_row_read_e30_age16_r0 = capture_b3_c14_s8_enable_source_r0_age15_q;
wire [3:0] capture_b3_c14_s8_enable_source_allocated = (capture_b3_c14_s8_enable_source_issue ? capture_b3_c14_s8_enable_source_r0_next : 4'd0);
wire capture_b3_c14_s15_enable_source_issue = blk1000003_commit[14];
wire [1:0] capture_b3_c14_s15_enable_source_r0_next = capture_b3_c14_s15_enable_source_r0_next_q;
wire [1:0] capture_b3_c14_s15_row_read_e17_age3_r0 = capture_b3_c14_s15_enable_source_r0_age2_q;
wire [1:0] capture_b3_c14_s15_enable_source_allocated = (capture_b3_c14_s15_enable_source_issue ? capture_b3_c14_s15_enable_source_r0_next : 2'd0);
wire capture_b3_c14_s16_enable_source_issue = blk1000003_commit[14];
wire [1:0] capture_b3_c14_s16_enable_source_r0_next = capture_b3_c14_s16_enable_source_r0_next_q;
wire [1:0] capture_b3_c14_s16_row_read_e17_age3_r0 = capture_b3_c14_s16_enable_source_r0_age2_q;
wire [1:0] capture_b3_c14_s16_enable_source_allocated = (capture_b3_c14_s16_enable_source_issue ? capture_b3_c14_s16_enable_source_r0_next : 2'd0);
wire capture_b3_c16_s3_enable_source_issue = blk1000003_commit[16];
wire [4:0] capture_b3_c16_s3_enable_source_r0_next = capture_b3_c16_s3_enable_source_r0_next_q;
wire [4:0] capture_b3_c16_s3_row_read_e19_age3_r0 = capture_b3_c16_s3_enable_source_r0_age2_q;
wire [4:0] capture_b3_c16_s3_row_read_e22_age6_r0 = capture_b3_c16_s3_enable_source_r0_age5_q;
wire [4:0] capture_b3_c16_s3_row_read_e25_age9_r0 = capture_b3_c16_s3_enable_source_r0_age8_q;
wire [4:0] capture_b3_c16_s3_row_read_e29_age13_r0 = capture_b3_c16_s3_enable_source_r0_age12_q;
wire [4:0] capture_b3_c16_s3_row_read_e33_age17_r0 = capture_b3_c16_s3_enable_source_r0_age16_q;
wire [4:0] capture_b3_c16_s3_enable_source_allocated = (capture_b3_c16_s3_enable_source_issue ? capture_b3_c16_s3_enable_source_r0_next : 5'd0);
wire capture_b3_c16_s6_enable_source_issue = blk1000003_commit[16];
wire [1:0] capture_b3_c16_s6_enable_source_r0_next = capture_b3_c16_s6_enable_source_r0_next_q;
wire [1:0] capture_b3_c16_s6_row_read_e17_age1_r0 = capture_b3_c16_s6_enable_source_r0_age0_q;
wire [1:0] capture_b3_c16_s6_row_read_e19_age3_r0 = capture_b3_c16_s6_enable_source_r0_age2_q;
wire [1:0] capture_b3_c16_s6_row_read_e20_age4_r0 = capture_b3_c16_s6_enable_source_r0_age3_q;
wire [1:0] capture_b3_c16_s6_enable_source_allocated = (capture_b3_c16_s6_enable_source_issue ? capture_b3_c16_s6_enable_source_r0_next : 2'd0);
wire capture_b3_c17_s0_enable_source_issue = blk1000003_commit[17];
wire [1:0] capture_b3_c17_s0_enable_source_r0_next = capture_b3_c17_s0_enable_source_r0_next_q;
wire [1:0] capture_b3_c17_s0_row_read_e20_age3_r0 = capture_b3_c17_s0_enable_source_r0_age2_q;
wire [1:0] capture_b3_c17_s0_enable_source_allocated = (capture_b3_c17_s0_enable_source_issue ? capture_b3_c17_s0_enable_source_r0_next : 2'd0);
wire capture_b3_c17_s10_enable_source_issue = blk1000003_commit[17];
wire [1:0] capture_b3_c17_s10_enable_source_r0_next = capture_b3_c17_s10_enable_source_r0_next_q;
wire [1:0] capture_b3_c17_s10_row_read_e20_age3_r0 = capture_b3_c17_s10_enable_source_r0_age2_q;
wire [1:0] capture_b3_c17_s10_enable_source_allocated = (capture_b3_c17_s10_enable_source_issue ? capture_b3_c17_s10_enable_source_r0_next : 2'd0);
wire capture_b3_c17_s11_enable_source_issue = blk1000003_commit[17];
wire [1:0] capture_b3_c17_s11_enable_source_r0_next = capture_b3_c17_s11_enable_source_r0_next_q;
wire [1:0] capture_b3_c17_s11_row_read_e20_age3_r0 = capture_b3_c17_s11_enable_source_r0_age2_q;
wire [1:0] capture_b3_c17_s11_enable_source_allocated = (capture_b3_c17_s11_enable_source_issue ? capture_b3_c17_s11_enable_source_r0_next : 2'd0);
wire capture_b3_c19_s3_enable_source_issue = blk1000003_commit[19];
wire [3:0] capture_b3_c19_s3_enable_source_r0_next = capture_b3_c19_s3_enable_source_r0_next_q;
wire [3:0] capture_b3_c19_s3_row_read_e22_age3_r0 = capture_b3_c19_s3_enable_source_r0_age2_q;
wire [3:0] capture_b3_c19_s3_row_read_e26_age7_r0 = capture_b3_c19_s3_enable_source_r0_age6_q;
wire [3:0] capture_b3_c19_s3_row_read_e29_age10_r0 = capture_b3_c19_s3_enable_source_r0_age9_q;
wire [3:0] capture_b3_c19_s3_row_read_e34_age15_r0 = capture_b3_c19_s3_enable_source_r0_age14_q;
wire [3:0] capture_b3_c19_s3_enable_source_allocated = (capture_b3_c19_s3_enable_source_issue ? capture_b3_c19_s3_enable_source_r0_next : 4'd0);
wire capture_b3_c19_s6_enable_source_issue = blk1000003_commit[19];
wire [1:0] capture_b3_c19_s6_enable_source_r0_next = capture_b3_c19_s6_enable_source_r0_next_q;
wire [1:0] capture_b3_c19_s6_row_read_e20_age1_r0 = capture_b3_c19_s6_enable_source_r0_age0_q;
wire [1:0] capture_b3_c19_s6_row_read_e23_age4_r0 = capture_b3_c19_s6_enable_source_r0_age3_q;
wire [1:0] capture_b3_c19_s6_enable_source_allocated = (capture_b3_c19_s6_enable_source_issue ? capture_b3_c19_s6_enable_source_r0_next : 2'd0);
wire capture_b3_c20_s0_enable_source_issue = blk1000003_commit[20];
wire [1:0] capture_b3_c20_s0_enable_source_r0_next = capture_b3_c20_s0_enable_source_r0_next_q;
wire [1:0] capture_b3_c20_s0_row_read_e23_age3_r0 = capture_b3_c20_s0_enable_source_r0_age2_q;
wire [1:0] capture_b3_c20_s0_enable_source_allocated = (capture_b3_c20_s0_enable_source_issue ? capture_b3_c20_s0_enable_source_r0_next : 2'd0);
wire capture_b3_c20_s4_enable_source_issue = blk1000003_commit[20];
wire [3:0] capture_b3_c20_s4_enable_source_r0_next = capture_b3_c20_s4_enable_source_r0_next_q;
wire [3:0] capture_b3_c20_s4_row_read_e30_age10_r0 = capture_b3_c20_s4_enable_source_r0_age9_q;
wire [3:0] capture_b3_c20_s4_enable_source_allocated = (capture_b3_c20_s4_enable_source_issue ? capture_b3_c20_s4_enable_source_r0_next : 4'd0);
wire capture_b3_c20_s11_enable_source_issue = blk1000003_commit[20];
wire [1:0] capture_b3_c20_s11_enable_source_r0_next = capture_b3_c20_s11_enable_source_r0_next_q;
wire [1:0] capture_b3_c20_s11_row_read_e23_age3_r0 = capture_b3_c20_s11_enable_source_r0_age2_q;
wire [1:0] capture_b3_c20_s11_enable_source_allocated = (capture_b3_c20_s11_enable_source_issue ? capture_b3_c20_s11_enable_source_r0_next : 2'd0);
wire capture_b3_c20_s12_enable_source_issue = blk1000003_commit[20];
wire [1:0] capture_b3_c20_s12_enable_source_r0_next = capture_b3_c20_s12_enable_source_r0_next_q;
wire [1:0] capture_b3_c20_s12_row_read_e23_age3_r0 = capture_b3_c20_s12_enable_source_r0_age2_q;
wire [1:0] capture_b3_c20_s12_enable_source_allocated = (capture_b3_c20_s12_enable_source_issue ? capture_b3_c20_s12_enable_source_r0_next : 2'd0);
wire capture_b3_c23_s0_enable_source_issue = blk1000003_commit[23];
wire [3:0] capture_b3_c23_s0_enable_source_r0_next = capture_b3_c23_s0_enable_source_r0_next_q;
wire [3:0] capture_b3_c23_s0_row_read_e26_age3_r0 = capture_b3_c23_s0_enable_source_r0_age2_q;
wire [3:0] capture_b3_c23_s0_row_read_e29_age6_r0 = capture_b3_c23_s0_enable_source_r0_age5_q;
wire [3:0] capture_b3_c23_s0_row_read_e34_age11_r0 = capture_b3_c23_s0_enable_source_r0_age10_q;
wire [3:0] capture_b3_c23_s0_enable_source_allocated = (capture_b3_c23_s0_enable_source_issue ? capture_b3_c23_s0_enable_source_r0_next : 4'd0);
wire capture_b3_c23_s3_enable_source_issue = blk1000003_commit[23];
wire [2:0] capture_b3_c23_s3_enable_source_r0_next = capture_b3_c23_s3_enable_source_r0_next_q;
wire [2:0] capture_b3_c23_s3_row_read_e26_age3_r0 = capture_b3_c23_s3_enable_source_r0_age2_q;
wire [2:0] capture_b3_c23_s3_row_read_e30_age7_r0 = capture_b3_c23_s3_enable_source_r0_age6_q;
wire [2:0] capture_b3_c23_s3_enable_source_allocated = (capture_b3_c23_s3_enable_source_issue ? capture_b3_c23_s3_enable_source_r0_next : 3'd0);
wire capture_b3_c23_s4_enable_source_issue = blk1000003_commit[23];
wire [1:0] capture_b3_c23_s4_enable_source_r0_next = capture_b3_c23_s4_enable_source_r0_next_q;
wire [1:0] capture_b3_c23_s4_row_read_e26_age3_r0 = capture_b3_c23_s4_enable_source_r0_age2_q;
wire [1:0] capture_b3_c23_s4_enable_source_allocated = (capture_b3_c23_s4_enable_source_issue ? capture_b3_c23_s4_enable_source_r0_next : 2'd0);
wire capture_b3_c23_s13_enable_source_issue = blk1000003_commit[23];
wire [1:0] capture_b3_c23_s13_enable_source_r0_next = capture_b3_c23_s13_enable_source_r0_next_q;
wire [1:0] capture_b3_c23_s13_row_read_e27_age4_r0 = capture_b3_c23_s13_enable_source_r0_age3_q;
wire [1:0] capture_b3_c23_s13_enable_source_allocated = (capture_b3_c23_s13_enable_source_issue ? capture_b3_c23_s13_enable_source_r0_next : 2'd0);
wire capture_b3_c23_s14_enable_source_issue = blk1000003_commit[23];
wire [1:0] capture_b3_c23_s14_enable_source_r0_next = capture_b3_c23_s14_enable_source_r0_next_q;
wire [1:0] capture_b3_c23_s14_row_read_e27_age4_r0 = capture_b3_c23_s14_enable_source_r0_age3_q;
wire [1:0] capture_b3_c23_s14_enable_source_allocated = (capture_b3_c23_s14_enable_source_issue ? capture_b3_c23_s14_enable_source_r0_next : 2'd0);
wire capture_b3_c26_s2_enable_source_issue = blk1000003_commit[26];
wire [2:0] capture_b3_c26_s2_enable_source_r0_next = capture_b3_c26_s2_enable_source_r0_next_q;
wire [2:0] capture_b3_c26_s2_row_read_e30_age4_r0 = capture_b3_c26_s2_enable_source_r0_age3_q;
wire [2:0] capture_b3_c26_s2_row_read_e34_age8_r0 = capture_b3_c26_s2_enable_source_r0_age7_q;
wire [2:0] capture_b3_c26_s2_enable_source_allocated = (capture_b3_c26_s2_enable_source_issue ? capture_b3_c26_s2_enable_source_r0_next : 3'd0);
wire capture_b3_c26_s5_enable_source_issue = blk1000003_commit[26];
wire [1:0] capture_b3_c26_s5_enable_source_r0_next = capture_b3_c26_s5_enable_source_r0_next_q;
wire [1:0] capture_b3_c26_s5_row_read_e27_age1_r0 = capture_b3_c26_s5_enable_source_r0_age0_q;
wire [1:0] capture_b3_c26_s5_row_read_e30_age4_r0 = capture_b3_c26_s5_enable_source_r0_age3_q;
wire [1:0] capture_b3_c26_s5_enable_source_allocated = (capture_b3_c26_s5_enable_source_issue ? capture_b3_c26_s5_enable_source_r0_next : 2'd0);
wire capture_b3_c27_s10_enable_source_issue = blk1000003_commit[27];
wire [1:0] capture_b3_c27_s10_enable_source_r0_next = capture_b3_c27_s10_enable_source_r0_next_q;
wire [1:0] capture_b3_c27_s10_row_read_e30_age3_r0 = capture_b3_c27_s10_enable_source_r0_age2_q;
wire [1:0] capture_b3_c27_s10_enable_source_allocated = (capture_b3_c27_s10_enable_source_issue ? capture_b3_c27_s10_enable_source_r0_next : 2'd0);
wire capture_b3_c27_s11_enable_source_issue = blk1000003_commit[27];
wire [1:0] capture_b3_c27_s11_enable_source_r0_next = capture_b3_c27_s11_enable_source_r0_next_q;
wire [1:0] capture_b3_c27_s11_row_read_e30_age3_r0 = capture_b3_c27_s11_enable_source_r0_age2_q;
wire [1:0] capture_b3_c27_s11_enable_source_allocated = (capture_b3_c27_s11_enable_source_issue ? capture_b3_c27_s11_enable_source_r0_next : 2'd0);
wire capture_b3_c30_s1_enable_source_issue = blk1000003_commit[30];
wire [1:0] capture_b3_c30_s1_enable_source_r0_next = capture_b3_c30_s1_enable_source_r0_next_q;
wire [1:0] capture_b3_c30_s1_row_read_e34_age4_r0 = capture_b3_c30_s1_enable_source_r0_age3_q;
wire [1:0] capture_b3_c30_s1_enable_source_allocated = (capture_b3_c30_s1_enable_source_issue ? capture_b3_c30_s1_enable_source_r0_next : 2'd0);
wire capture_b3_c30_s18_enable_source_issue = blk1000003_commit[30];
wire [2:0] capture_b3_c30_s18_enable_source_r0_next = capture_b3_c30_s18_enable_source_r0_next_q;
wire [2:0] capture_b3_c30_s18_row_read_e35_age5_r0 = capture_b3_c30_s18_enable_source_r0_age4_q;
wire [2:0] capture_b3_c30_s18_enable_source_allocated = (capture_b3_c30_s18_enable_source_issue ? capture_b3_c30_s18_enable_source_r0_next : 3'd0);
wire capture_b3_c30_s19_enable_source_issue = blk1000003_commit[30];
wire [2:0] capture_b3_c30_s19_enable_source_r0_next = capture_b3_c30_s19_enable_source_r0_next_q;
wire [2:0] capture_b3_c30_s19_row_read_e35_age5_r0 = capture_b3_c30_s19_enable_source_r0_age4_q;
wire [2:0] capture_b3_c30_s19_enable_source_allocated = (capture_b3_c30_s19_enable_source_issue ? capture_b3_c30_s19_enable_source_r0_next : 3'd0);
wire [31:0] blk1000001_write_1_0_4096_data = input_home_p0_head0[31:0];
wire [31:0] blk1000001_write_1_0_4183_data = input_home_p0_head1[31:0];
wire [31:0] blk1000001_write_1_1_4098_data = input_home_p0_head0[31:0];
wire [31:0] blk1000001_write_1_1_4182_data = input_home_p0_head1[31:0];
wire [31:0] blk1000003_write_1_0_4198_data = stream_pin_endpoint1_ingress0[31:0];
wire [31:0] blk1000003_write_1_0_4197_data = stream_pin_endpoint1_ingress1[31:0];
wire [30:0] fu_c0_int_mul__w31__o46__s31__u15__VDSP2_0_p0_arm0;
wire [14:0] fu_c0_int_mul__w31__o46__s31__u15__VDSP2_0_p1_arm0;
wire [15:0] fu_c0_int_mul__w31__o47__s31__s16__VDSP2_0_p1_arm0;
wire [15:0] fu_c0_int_mul__w31__o47__s31__s16__VDSP2_1_p1_arm0;
wire [15:0] fu_c0_int_mul__w31__o47__s31__s16__VDSP2_2_p1_arm0;
wire [15:0] fu_c0_int_mul__w31__o47__s31__s16__VDSP2_3_p1_arm0;
wire [30:0] fu_c0_int_mul__w31__o47__s31__s16__VDSP2_4_p0_arm0;
wire [15:0] fu_c0_int_mul__w31__o47__s31__s16__VDSP2_4_p1_arm0;
wire [30:0] fu_c0_int_mul__w31__o47__s31__s16__VDSP2_5_p0_arm0;
wire [15:0] fu_c0_int_mul__w31__o47__s31__s16__VDSP2_5_p1_arm0;
wire [30:0] fu_c0_int_mul__w31__o47__s31__s16__VDSP2_6_p0_arm0;
wire [15:0] fu_c0_int_mul__w31__o47__s31__s16__VDSP2_6_p1_arm0;
wire [30:0] fu_c0_int_mul__w31__o47__s31__s16__VDSP2_7_p0_arm0;
wire [15:0] fu_c0_int_mul__w31__o47__s31__s16__VDSP2_7_p1_arm0;
wire [15:0] fu_c0_int_mul__w32__s31__s16__VDSP2_0_p1_arm0;
wire [15:0] fu_c0_int_mul__w32__s31__s16__VDSP2_1_p1_arm0;
wire [15:0] fu_c0_int_mul__w32__s31__s16__VDSP2_2_p1_arm0;
wire [15:0] fu_c0_int_mul__w32__s31__s16__VDSP2_3_p1_arm0;
wire [30:0] fu_c0_int_mul__w32__s31__s16__VDSP2_4_p0_arm0;
wire [15:0] fu_c0_int_mul__w32__s31__s16__VDSP2_4_p1_arm0;
wire [30:0] fu_c0_int_mul__w32__s31__s16__VDSP2_5_p0_arm0;
wire [15:0] fu_c0_int_mul__w32__s31__s16__VDSP2_5_p1_arm0;
wire [30:0] fu_c0_int_mul__w32__s31__s16__VDSP2_6_p0_arm0;
wire [15:0] fu_c0_int_mul__w32__s31__s16__VDSP2_6_p1_arm0;
wire [30:0] fu_c0_int_mul__w32__s31__s16__VDSP2_7_p0_arm0;
wire [15:0] fu_c0_int_mul__w32__s31__s16__VDSP2_7_p1_arm0;
wire [30:0] fu_c0_int_mul__w32__s31__u15__VDSP2_0_p0_arm0;
wire [14:0] fu_c0_int_mul__w32__s31__u15__VDSP2_0_p1_arm0;
// Stationary architectural register homes (one per
// register x invocation context; never per block).
reg [31:0] arch_r4096;
initial arch_r4096 = 0;
reg [31:0] arch_r4098;
initial arch_r4098 = 0;
reg [7:0] arch_r4100;
initial arch_r4100 = 0;
reg [24:0] arch_r4101;
initial arch_r4101 = 0;
reg arch_r4103;
initial arch_r4103 = 0;
reg arch_r4104;
initial arch_r4104 = 0;
reg [14:0] arch_r4105;
initial arch_r4105 = 0;
reg [31:0] arch_r4160;
initial arch_r4160 = 0;
reg [31:0] arch_r4161;
initial arch_r4161 = 0;
reg [31:0] arch_r4162;
initial arch_r4162 = 0;
reg [31:0] arch_r4163;
initial arch_r4163 = 0;
reg [31:0] arch_r4164;
initial arch_r4164 = 0;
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
reg [31:0] arch_r4173;
initial arch_r4173 = 0;
reg [31:0] arch_r4174;
initial arch_r4174 = 0;
reg [31:0] arch_r4175;
initial arch_r4175 = 0;
reg [3:0] arch_r4176;
initial arch_r4176 = 0;
reg [31:0] arch_r4182;
initial arch_r4182 = 0;
reg [31:0] arch_r4183;
initial arch_r4183 = 0;

// FU c0.int_mul__w31__o46__s31__u15__VDSP2[0]
wire [45:0] fu_c0_int_mul__w31__o46__s31__u15__VDSP2_0_y;
(* use_dsp = "yes" *)
siderix_kernel__siderix_int_mul_pipe #(
    .WIDTH(31),
    .A_WIDTH(31),
    .B_WIDTH(15),
    .A_SIGNED(1),
    .B_SIGNED(0),
    .OUT_WIDTH(46),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w31__o46__s31__u15__VDSP2_0 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1000003_r0_live),
    .din0(fu_c0_int_mul__w31__o46__s31__u15__VDSP2_0_p0_arm0),
    .din1(fu_c0_int_mul__w31__o46__s31__u15__VDSP2_0_p1_arm0),
    .dout(fu_c0_int_mul__w31__o46__s31__u15__VDSP2_0_y)
);

// FU c0.int_mul__w31__o47__s31__s16__VDSP2[0]
wire [46:0] fu_c0_int_mul__w31__o47__s31__s16__VDSP2_0_y;
(* use_dsp = "yes" *)
siderix_kernel__siderix_int_mul_pipe #(
    .WIDTH(31),
    .A_WIDTH(31),
    .B_WIDTH(16),
    .A_SIGNED(1),
    .B_SIGNED(1),
    .OUT_WIDTH(47),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w31__o47__s31__s16__VDSP2_0 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1000003_r0_live),
    .din0(direct_out_b1000003_c36_s2_use_e36_exclude_c36_s2),
    .din1(fu_c0_int_mul__w31__o47__s31__s16__VDSP2_0_p1_arm0),
    .dout(fu_c0_int_mul__w31__o47__s31__s16__VDSP2_0_y)
);

// FU c0.int_mul__w31__o47__s31__s16__VDSP2[1]
wire [46:0] fu_c0_int_mul__w31__o47__s31__s16__VDSP2_1_y;
(* use_dsp = "yes" *)
siderix_kernel__siderix_int_mul_pipe #(
    .WIDTH(31),
    .A_WIDTH(31),
    .B_WIDTH(16),
    .A_SIGNED(1),
    .B_SIGNED(1),
    .OUT_WIDTH(47),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w31__o47__s31__s16__VDSP2_1 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1000003_r0_live),
    .din0(direct_out_b1000003_c36_s2_use_e36_exclude_c36_s2),
    .din1(fu_c0_int_mul__w31__o47__s31__s16__VDSP2_1_p1_arm0),
    .dout(fu_c0_int_mul__w31__o47__s31__s16__VDSP2_1_y)
);

// FU c0.int_mul__w31__o47__s31__s16__VDSP2[2]
wire [46:0] fu_c0_int_mul__w31__o47__s31__s16__VDSP2_2_y;
(* use_dsp = "yes" *)
siderix_kernel__siderix_int_mul_pipe #(
    .WIDTH(31),
    .A_WIDTH(31),
    .B_WIDTH(16),
    .A_SIGNED(1),
    .B_SIGNED(1),
    .OUT_WIDTH(47),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w31__o47__s31__s16__VDSP2_2 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1000003_r0_live),
    .din0(direct_out_b1000003_c36_s2_use_e36_exclude_c36_s2),
    .din1(fu_c0_int_mul__w31__o47__s31__s16__VDSP2_2_p1_arm0),
    .dout(fu_c0_int_mul__w31__o47__s31__s16__VDSP2_2_y)
);

// FU c0.int_mul__w31__o47__s31__s16__VDSP2[3]
wire [46:0] fu_c0_int_mul__w31__o47__s31__s16__VDSP2_3_y;
(* use_dsp = "yes" *)
siderix_kernel__siderix_int_mul_pipe #(
    .WIDTH(31),
    .A_WIDTH(31),
    .B_WIDTH(16),
    .A_SIGNED(1),
    .B_SIGNED(1),
    .OUT_WIDTH(47),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w31__o47__s31__s16__VDSP2_3 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1000003_r0_live),
    .din0(direct_out_b1000003_c36_s2_use_e36_exclude_c36_s2),
    .din1(fu_c0_int_mul__w31__o47__s31__s16__VDSP2_3_p1_arm0),
    .dout(fu_c0_int_mul__w31__o47__s31__s16__VDSP2_3_y)
);

// FU c0.int_mul__w31__o47__s31__s16__VDSP2[4]
wire [46:0] fu_c0_int_mul__w31__o47__s31__s16__VDSP2_4_y;
(* use_dsp = "yes" *)
siderix_kernel__siderix_int_mul_pipe #(
    .WIDTH(31),
    .A_WIDTH(31),
    .B_WIDTH(16),
    .A_SIGNED(1),
    .B_SIGNED(1),
    .OUT_WIDTH(47),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w31__o47__s31__s16__VDSP2_4 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1000003_r0_live),
    .din0(fu_c0_int_mul__w31__o47__s31__s16__VDSP2_4_p0_arm0),
    .din1(fu_c0_int_mul__w31__o47__s31__s16__VDSP2_4_p1_arm0),
    .dout(fu_c0_int_mul__w31__o47__s31__s16__VDSP2_4_y)
);

// FU c0.int_mul__w31__o47__s31__s16__VDSP2[5]
wire [46:0] fu_c0_int_mul__w31__o47__s31__s16__VDSP2_5_y;
(* use_dsp = "yes" *)
siderix_kernel__siderix_int_mul_pipe #(
    .WIDTH(31),
    .A_WIDTH(31),
    .B_WIDTH(16),
    .A_SIGNED(1),
    .B_SIGNED(1),
    .OUT_WIDTH(47),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w31__o47__s31__s16__VDSP2_5 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1000003_r0_live),
    .din0(fu_c0_int_mul__w31__o47__s31__s16__VDSP2_5_p0_arm0),
    .din1(fu_c0_int_mul__w31__o47__s31__s16__VDSP2_5_p1_arm0),
    .dout(fu_c0_int_mul__w31__o47__s31__s16__VDSP2_5_y)
);

// FU c0.int_mul__w31__o47__s31__s16__VDSP2[6]
wire [46:0] fu_c0_int_mul__w31__o47__s31__s16__VDSP2_6_y;
(* use_dsp = "yes" *)
siderix_kernel__siderix_int_mul_pipe #(
    .WIDTH(31),
    .A_WIDTH(31),
    .B_WIDTH(16),
    .A_SIGNED(1),
    .B_SIGNED(1),
    .OUT_WIDTH(47),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w31__o47__s31__s16__VDSP2_6 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1000003_r0_live),
    .din0(fu_c0_int_mul__w31__o47__s31__s16__VDSP2_6_p0_arm0),
    .din1(fu_c0_int_mul__w31__o47__s31__s16__VDSP2_6_p1_arm0),
    .dout(fu_c0_int_mul__w31__o47__s31__s16__VDSP2_6_y)
);

// FU c0.int_mul__w31__o47__s31__s16__VDSP2[7]
wire [46:0] fu_c0_int_mul__w31__o47__s31__s16__VDSP2_7_y;
(* use_dsp = "yes" *)
siderix_kernel__siderix_int_mul_pipe #(
    .WIDTH(31),
    .A_WIDTH(31),
    .B_WIDTH(16),
    .A_SIGNED(1),
    .B_SIGNED(1),
    .OUT_WIDTH(47),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w31__o47__s31__s16__VDSP2_7 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1000003_r0_live),
    .din0(fu_c0_int_mul__w31__o47__s31__s16__VDSP2_7_p0_arm0),
    .din1(fu_c0_int_mul__w31__o47__s31__s16__VDSP2_7_p1_arm0),
    .dout(fu_c0_int_mul__w31__o47__s31__s16__VDSP2_7_y)
);

// FU c0.int_mul__w32__s31__s16__VDSP2[0]
wire [31:0] fu_c0_int_mul__w32__s31__s16__VDSP2_0_y;
(* use_dsp = "yes" *)
siderix_kernel__siderix_int_mul_pipe #(
    .WIDTH(32),
    .A_WIDTH(31),
    .B_WIDTH(16),
    .A_SIGNED(1),
    .B_SIGNED(1),
    .OUT_WIDTH(32),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w32__s31__s16__VDSP2_0 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1000003_r0_live),
    .din0(direct_out_b1000003_c36_s2_use_e36_exclude_c36_s2),
    .din1(fu_c0_int_mul__w32__s31__s16__VDSP2_0_p1_arm0),
    .dout(fu_c0_int_mul__w32__s31__s16__VDSP2_0_y)
);

// FU c0.int_mul__w32__s31__s16__VDSP2[1]
wire [31:0] fu_c0_int_mul__w32__s31__s16__VDSP2_1_y;
(* use_dsp = "yes" *)
siderix_kernel__siderix_int_mul_pipe #(
    .WIDTH(32),
    .A_WIDTH(31),
    .B_WIDTH(16),
    .A_SIGNED(1),
    .B_SIGNED(1),
    .OUT_WIDTH(32),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w32__s31__s16__VDSP2_1 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1000003_r0_live),
    .din0(direct_out_b1000003_c36_s2_use_e36_exclude_c36_s2),
    .din1(fu_c0_int_mul__w32__s31__s16__VDSP2_1_p1_arm0),
    .dout(fu_c0_int_mul__w32__s31__s16__VDSP2_1_y)
);

// FU c0.int_mul__w32__s31__s16__VDSP2[2]
wire [31:0] fu_c0_int_mul__w32__s31__s16__VDSP2_2_y;
(* use_dsp = "yes" *)
siderix_kernel__siderix_int_mul_pipe #(
    .WIDTH(32),
    .A_WIDTH(31),
    .B_WIDTH(16),
    .A_SIGNED(1),
    .B_SIGNED(1),
    .OUT_WIDTH(32),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w32__s31__s16__VDSP2_2 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1000003_r0_live),
    .din0(direct_out_b1000003_c36_s2_use_e36_exclude_c36_s2),
    .din1(fu_c0_int_mul__w32__s31__s16__VDSP2_2_p1_arm0),
    .dout(fu_c0_int_mul__w32__s31__s16__VDSP2_2_y)
);

// FU c0.int_mul__w32__s31__s16__VDSP2[3]
wire [31:0] fu_c0_int_mul__w32__s31__s16__VDSP2_3_y;
(* use_dsp = "yes" *)
siderix_kernel__siderix_int_mul_pipe #(
    .WIDTH(32),
    .A_WIDTH(31),
    .B_WIDTH(16),
    .A_SIGNED(1),
    .B_SIGNED(1),
    .OUT_WIDTH(32),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w32__s31__s16__VDSP2_3 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1000003_r0_live),
    .din0(direct_out_b1000003_c36_s2_use_e36_exclude_c36_s2),
    .din1(fu_c0_int_mul__w32__s31__s16__VDSP2_3_p1_arm0),
    .dout(fu_c0_int_mul__w32__s31__s16__VDSP2_3_y)
);

// FU c0.int_mul__w32__s31__s16__VDSP2[4]
wire [31:0] fu_c0_int_mul__w32__s31__s16__VDSP2_4_y;
(* use_dsp = "yes" *)
siderix_kernel__siderix_int_mul_pipe #(
    .WIDTH(32),
    .A_WIDTH(31),
    .B_WIDTH(16),
    .A_SIGNED(1),
    .B_SIGNED(1),
    .OUT_WIDTH(32),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w32__s31__s16__VDSP2_4 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1000003_r0_live),
    .din0(fu_c0_int_mul__w32__s31__s16__VDSP2_4_p0_arm0),
    .din1(fu_c0_int_mul__w32__s31__s16__VDSP2_4_p1_arm0),
    .dout(fu_c0_int_mul__w32__s31__s16__VDSP2_4_y)
);

// FU c0.int_mul__w32__s31__s16__VDSP2[5]
wire [31:0] fu_c0_int_mul__w32__s31__s16__VDSP2_5_y;
(* use_dsp = "yes" *)
siderix_kernel__siderix_int_mul_pipe #(
    .WIDTH(32),
    .A_WIDTH(31),
    .B_WIDTH(16),
    .A_SIGNED(1),
    .B_SIGNED(1),
    .OUT_WIDTH(32),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w32__s31__s16__VDSP2_5 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1000003_r0_live),
    .din0(fu_c0_int_mul__w32__s31__s16__VDSP2_5_p0_arm0),
    .din1(fu_c0_int_mul__w32__s31__s16__VDSP2_5_p1_arm0),
    .dout(fu_c0_int_mul__w32__s31__s16__VDSP2_5_y)
);

// FU c0.int_mul__w32__s31__s16__VDSP2[6]
wire [31:0] fu_c0_int_mul__w32__s31__s16__VDSP2_6_y;
(* use_dsp = "yes" *)
siderix_kernel__siderix_int_mul_pipe #(
    .WIDTH(32),
    .A_WIDTH(31),
    .B_WIDTH(16),
    .A_SIGNED(1),
    .B_SIGNED(1),
    .OUT_WIDTH(32),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w32__s31__s16__VDSP2_6 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1000003_r0_live),
    .din0(fu_c0_int_mul__w32__s31__s16__VDSP2_6_p0_arm0),
    .din1(fu_c0_int_mul__w32__s31__s16__VDSP2_6_p1_arm0),
    .dout(fu_c0_int_mul__w32__s31__s16__VDSP2_6_y)
);

// FU c0.int_mul__w32__s31__s16__VDSP2[7]
wire [31:0] fu_c0_int_mul__w32__s31__s16__VDSP2_7_y;
(* use_dsp = "yes" *)
siderix_kernel__siderix_int_mul_pipe #(
    .WIDTH(32),
    .A_WIDTH(31),
    .B_WIDTH(16),
    .A_SIGNED(1),
    .B_SIGNED(1),
    .OUT_WIDTH(32),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w32__s31__s16__VDSP2_7 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1000003_r0_live),
    .din0(fu_c0_int_mul__w32__s31__s16__VDSP2_7_p0_arm0),
    .din1(fu_c0_int_mul__w32__s31__s16__VDSP2_7_p1_arm0),
    .dout(fu_c0_int_mul__w32__s31__s16__VDSP2_7_y)
);

// FU c0.int_mul__w32__s31__u15__VDSP2[0]
wire [31:0] fu_c0_int_mul__w32__s31__u15__VDSP2_0_y;
(* use_dsp = "yes" *)
siderix_kernel__siderix_int_mul_pipe #(
    .WIDTH(32),
    .A_WIDTH(31),
    .B_WIDTH(15),
    .A_SIGNED(1),
    .B_SIGNED(0),
    .OUT_WIDTH(32),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w32__s31__u15__VDSP2_0 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1000003_r0_live),
    .din0(fu_c0_int_mul__w32__s31__u15__VDSP2_0_p0_arm0),
    .din1(fu_c0_int_mul__w32__s31__u15__VDSP2_0_p1_arm0),
    .dout(fu_c0_int_mul__w32__s31__u15__VDSP2_0_y)
);

// Producer-qualified local completion-value registers
reg lreg_b1000003_c0_s0_0;
reg [31:0] lreg_b1000003_c0_s1_1 [0:29];
reg [31:0] lreg_b1000003_c0_s2_2 [0:29];
reg lreg_b1000003_c0_s4_4;
reg [31:0] lreg_b1000003_c0_s5_5;
reg lreg_b1000003_c0_s6_6 [0:35];
reg [30:0] lreg_b1000003_c1_s0_0 [0:29];
reg [31:0] lreg_b1000003_c1_s4_4;
reg [29:0] lreg_b1000003_c1_s6_6 [0:29];
reg [31:0] lreg_b1000003_c1_s7_7;
reg [15:0] lreg_b1000003_c1_s17_17;
reg [15:0] lreg_b1000003_c1_s18_18;
reg [1:0] lreg_b1000003_c1_s19_19 [0:28];
reg [15:0] lreg_b1000003_c1_s21_21 [0:34];
reg [15:0] lreg_b1000003_c1_s22_22 [0:34];
reg [15:0] lreg_b1000003_c1_s24_24 [0:34];
reg [15:0] lreg_b1000003_c1_s25_25 [0:34];
reg lreg_b1000003_c2_s1_1;
reg [31:0] lreg_b1000003_c2_s2_2;
reg [28:0] lreg_b1000003_c2_s5_5 [0:29];
reg [31:0] lreg_b1000003_c2_s6_6;
reg [30:0] lreg_b1000003_c2_s13_13;
reg [30:0] lreg_b1000003_c2_s14_14;
reg lreg_b1000003_c3_s1_1;
reg [31:0] lreg_b1000003_c3_s2_2;
reg [31:0] lreg_b1000003_c3_s5_5;
reg [30:0] lreg_b1000003_c3_s12_12;
reg [30:0] lreg_b1000003_c3_s13_13;
reg [1:0] lreg_b1000003_c3_s14_14 [0:1];
reg [27:0] lreg_b1000003_c4_s0_0 [0:27];
reg lreg_b1000003_c4_s3_3;
reg [31:0] lreg_b1000003_c4_s4_4;
reg [31:0] lreg_b1000003_c4_s6_6;
reg [30:0] lreg_b1000003_c4_s13_13 [0:1];
reg [30:0] lreg_b1000003_c4_s14_14 [0:1];
reg [26:0] lreg_b1000003_c5_s2_2 [0:26];
reg lreg_b1000003_c5_s5_5 [0:1];
reg [31:0] lreg_b1000003_c5_s6_6 [0:1];
reg [2:0] lreg_b1000003_c5_s8_8 [0:25];
reg [31:0] lreg_b1000003_c6_s3_3;
reg [30:0] lreg_b1000003_c6_s10_10;
reg [24:0] lreg_b1000003_c6_s11_11 [0:1];
reg [30:0] lreg_b1000003_c6_s12_12 [0:1];
reg [25:0] lreg_b1000003_c7_s1_1 [0:24];
reg lreg_b1000003_c7_s4_4 [0:1];
reg [31:0] lreg_b1000003_c7_s5_5 [0:1];
reg [31:0] lreg_b1000003_c7_s6_6;
reg [30:0] lreg_b1000003_c7_s10_10 [0:1];
reg [31:0] lreg_b1000003_c8_s3_3;
reg [30:0] lreg_b1000003_c8_s6_6;
reg [24:0] lreg_b1000003_c9_s1_1 [0:23];
reg lreg_b1000003_c9_s4_4 [0:1];
reg [31:0] lreg_b1000003_c9_s5_5 [0:1];
reg [31:0] lreg_b1000003_c9_s6_6;
reg [1:0] lreg_b1000003_c9_s7_7 [0:4];
reg [30:0] lreg_b1000003_c9_s14_14 [0:2];
reg [30:0] lreg_b1000003_c9_s15_15 [0:2];
reg [31:0] lreg_b1000003_c10_s3_3;
reg [23:0] lreg_b1000003_c11_s2_2 [0:21];
reg lreg_b1000003_c11_s5_5 [0:2];
reg [31:0] lreg_b1000003_c11_s6_6 [0:2];
reg [31:0] lreg_b1000003_c12_s3_3;
reg [30:0] lreg_b1000003_c12_s10_10 [0:1];
reg [30:0] lreg_b1000003_c12_s11_11 [0:1];
reg [31:0] lreg_b1000003_c13_s3_3;
reg [22:0] lreg_b1000003_c14_s0_0 [0:18];
reg lreg_b1000003_c14_s3_3 [0:1];
reg [31:0] lreg_b1000003_c14_s4_4 [0:2];
reg [31:0] lreg_b1000003_c14_s6_6;
reg [2:0] lreg_b1000003_c14_s8_8 [0:15];
reg [30:0] lreg_b1000003_c14_s15_15 [0:2];
reg [30:0] lreg_b1000003_c14_s16_16 [0:2];
reg [31:0] lreg_b1000003_c15_s3_3;
reg [21:0] lreg_b1000003_c16_s3_3 [0:16];
reg lreg_b1000003_c16_s6_6 [0:3];
reg [31:0] lreg_b1000003_c17_s0_0 [0:2];
reg [31:0] lreg_b1000003_c17_s3_3;
reg [30:0] lreg_b1000003_c17_s10_10 [0:2];
reg [30:0] lreg_b1000003_c17_s11_11 [0:2];
reg [31:0] lreg_b1000003_c18_s3_3;
reg [20:0] lreg_b1000003_c19_s3_3 [0:14];
reg lreg_b1000003_c19_s6_6 [0:3];
reg [31:0] lreg_b1000003_c20_s0_0 [0:2];
reg [31:0] lreg_b1000003_c20_s3_3;
reg [1:0] lreg_b1000003_c20_s4_4 [0:9];
reg [30:0] lreg_b1000003_c20_s11_11 [0:2];
reg [30:0] lreg_b1000003_c20_s12_12 [0:2];
reg [31:0] lreg_b1000003_c21_s3_3;
reg [31:0] lreg_b1000003_c22_s3_3;
reg [19:0] lreg_b1000003_c23_s0_0 [0:10];
reg lreg_b1000003_c23_s3_3 [0:6];
reg [31:0] lreg_b1000003_c23_s4_4 [0:2];
reg [31:0] lreg_b1000003_c23_s6_6;
reg [30:0] lreg_b1000003_c23_s13_13 [0:3];
reg [30:0] lreg_b1000003_c23_s14_14 [0:3];
reg [31:0] lreg_b1000003_c24_s3_3;
reg [31:0] lreg_b1000003_c25_s3_3;
reg [18:0] lreg_b1000003_c26_s2_2 [0:7];
reg lreg_b1000003_c26_s5_5 [0:3];
reg [31:0] lreg_b1000003_c26_s6_6;
reg [31:0] lreg_b1000003_c27_s3_3;
reg [30:0] lreg_b1000003_c27_s10_10 [0:2];
reg [30:0] lreg_b1000003_c27_s11_11 [0:2];
reg [31:0] lreg_b1000003_c28_s3_3;
reg [31:0] lreg_b1000003_c29_s3_3;
reg [17:0] lreg_b1000003_c30_s1_1 [0:3];
reg [31:0] lreg_b1000003_c30_s8_8;
reg [4:0] lreg_b1000003_c30_s11_11;
reg [30:0] lreg_b1000003_c30_s18_18 [0:4];
reg [30:0] lreg_b1000003_c30_s19_19 [0:4];
reg [31:0] lreg_b1000003_c31_s3_3;
reg [31:0] lreg_b1000003_c32_s3_3;
reg [31:0] lreg_b1000003_c33_s3_3;
reg [31:0] lreg_b1000003_c34_s3_3;
reg [30:0] lreg_b1000003_c35_s6_6;
reg [30:0] lreg_b1000003_c35_s12_12;
reg [31:0] lreg_b1000005_c0_s0_0;

assign stream_pin_endpoint0_available = endpoint0_valid;
assign stream_pin_endpoint0_handshake = endpoint0_handshake;
assign stream_pin_endpoint0_consume = endpoint0_handshake;
assign stream_pin_endpoint0_drained = 1'd1;
assign stream_pin_endpoint0_valid = endpoint0_valid;
assign stream_pin_endpoint0_ready = endpoint0_ready;
assign stream_pin_endpoint0_field0 = input_home_p0_head0;
assign stream_pin_endpoint0_field1 = input_home_p0_head1;
assign stream_pin_endpoint1_available = stream_pin_endpoint1_peer;
assign stream_pin_endpoint1_handshake = endpoint1_handshake;
assign stream_pin_endpoint1_consume = endpoint1_handshake;
assign stream_pin_endpoint1_drained = 1'd1;
assign stream_pin_endpoint1_valid = stream_pin_endpoint1_peer;
assign stream_pin_endpoint1_ready = endpoint1_ready;
assign stream_pin_endpoint1_field0 = stream_pin_endpoint1_ingress0;
assign stream_pin_endpoint1_field1 = stream_pin_endpoint1_ingress1;
assign stream_pin_endpoint2_consume = 1'd0;
assign stream_pin_endpoint2_ready = 1'd0;
assign stream_pin_endpoint2_reserved = endpoint2_reserved;
assign stream_pin_endpoint2_quota = blk1000003_r0_preparation;
assign stream_pin_endpoint2_enqueue = blk1000003_r0_c38_selected;
assign stream_pin_endpoint2_release = 6'd0;
assign stream_pin_endpoint2_publication = 1'd1;
assign stream_pin_endpoint2_reserved_next = stream_reserved_p2_next;
assign stream_pin_endpoint2_quota_next = blk1000003_r0_preparation_next;
assign stream_pin_endpoint2_field0 = direct_out_b1000003_c38_s11_use_e38_exclude_c38_s11;
assign stream_pin_endpoint3_consume = 1'd0;
assign stream_pin_endpoint3_ready = 1'd0;
assign stream_pin_endpoint3_reserved = 1'd0;
assign stream_pin_endpoint3_quota = endpoint3_quota;
assign stream_pin_endpoint3_enqueue = endpoint3_enqueue;
assign stream_pin_endpoint3_release = 1'd0;
assign stream_pin_endpoint3_publication = 1'd1;
assign stream_pin_endpoint3_field0 = stream_enqueue_p3_field0;
assign stream_pin_endpoint3_field1 = blk1000005_r0_c16_commit;
assign blk1000001_r0_c0_commit = (blk1000001_r0_c0_active & input_home_p0_present);
assign blk1000001_r0_c1_commit = (blk1000001_r0_c1_active & input_home_p0_present);
wire blk1000001_r0_step = ((blk1000001_r0_live & ((!blk1000001_r0_c0_active) | input_home_p0_present)) & ((!blk1000001_r0_c1_active) | input_home_p0_present));
assign direct_out_b1000001_c1_s0_use_e1_exclude_c1_s0 = (blk1000001_write_1_1_4182_data >> 24);
assign direct_out_b1000001_c1_s1_use_e1_exclude_c1_s1 = blk1000001_write_1_1_4182_data[23:0];
assign direct_out_b1000002_c0_s0_use_e0_exclude_c0_s0 = (arch_r4183[1:0] & 2'd2);
assign direct_out_b1000002_c0_s1_use_e0_exclude_c0_s1 = arch_r4183[0];
assign direct_out_b1000002_c0_s2_use_e0_exclude_c0_s2 = ($unsigned(arch_r4096) == $unsigned(32'd1447969108));
assign direct_out_b1000002_c0_s6_use_e0_exclude_c0_s6 = (arch_r4183 >> 1);
assign direct_out_b1000002_c0_s11_use_e0_exclude_c0_s11 = (arch_r4183 >> 16);
wire blk1000003_admission_last_use_e0 = (!($unsigned(blk1000003_admission_next_use_e0) < $unsigned(arch_r4101)));
wire blk1000003_admission_last_token = (blk1000003_r0_admit & blk1000003_admission_last_use_e0);
assign blk1000003_r0_preparation = (blk1000003_r0_live & blk1000003_r0_pending_q);
assign blk1000003_r0_admit = (((blk1000003_r0_live & blk1000003_r0_pending_q) & stream_pin_endpoint2_available) & stream_capture_b3_c0_p1_admission_ready_r0);
assign blk1000003_r0_preparation_next = (blk1000003_r0_live_next & (blk1000003_r0_reset ? 1'd1 : (blk1000003_r0_pending_q & (!(blk1000003_r0_admit & blk1000003_admission_last_use_e0)))));
assign direct_out_b1000003_c0_s0_use_e0_exclude_c0_s0 = ($unsigned(pipeline_b3_v4106_g0_read_e0_w32s) < $unsigned(32'd2147483647));
assign direct_out_b1000003_c0_s2_use_e0_exclude_c0_s2 = (pipeline_b3_v4106_g0_read_e0_w32s + 32'd1073741825);
wire direct_out_b1000003_c0_s6_use_e0_exclude_c0_s6 = ($unsigned({{7{1'b0}}, pipeline_b3_v4107_g0_read_e0_w25u}) < $unsigned({{24{1'b0}}, arch_r4100}));
wire [24:0] direct_out_b1000003_c0_s7_use_e0_exclude_c0_s7 = (pipeline_b3_v4107_g0_read_e0_w25u + 25'd1);
wire [31:0] direct_out_b1000003_c0_s8_use_e0_exclude_c0_s8 = (pipeline_b3_v4106_g0_read_e0_w32s + arch_r4098);
assign direct_out_b1000003_c1_s0_use_e1_exclude_c1_s0 = ({{30{lreg_b1000003_c0_s4_4}}, lreg_b1000003_c0_s4_4} ^ 31'd536870912);
wire [31:0] direct_out_b1000003_c1_s1_use_e1_exclude_c1_s1 = (lreg_b1000003_c0_s5_5 - {{1{(($signed(direct_out_b1000003_c1_s0_use_e1_exclude_c1_s0) < 31'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s0_use_e1_exclude_c1_s0});
assign direct_out_b1000003_c1_s2_use_e1_exclude_c1_s2 = (lreg_b1000003_c0_s2_2[capture_b3_c0_s2_row_read_e1_age1_r0] + direct_out_b1000003_c1_s1_use_e1_exclude_c1_s1);
assign direct_out_b1000003_c1_s4_use_e1_exclude_c1_s4 = (lreg_b1000003_c0_s5_5 + {{31{(($signed(direct_out_b1000003_c1_s3_use_e1_exclude_c1_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s3_use_e1_exclude_c1_s3});
assign direct_out_b1000003_c1_s8_use_e1_exclude_c1_s8 = (lreg_b1000003_c0_s0_0 ? 15'd22819 : 15'd9949);
wire [14:0] direct_out_b1000003_c1_s9_use_e1_exclude_c1_s9 = ({{14{lreg_b1000003_c0_s4_4}}, lreg_b1000003_c0_s4_4} ^ direct_out_b1000003_c1_s8_use_e1_exclude_c1_s8);
assign direct_out_b1000003_c1_s10_use_e1_exclude_c1_s10 = ({{1{(($signed(direct_out_b1000003_c1_s9_use_e1_exclude_c1_s9) < 15'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s9_use_e1_exclude_c1_s9} - {{15{lreg_b1000003_c0_s4_4}}, lreg_b1000003_c0_s4_4});
wire [1:0] direct_out_b1000003_c1_s19_use_e1_exclude_c1_s19 = ({{1{lreg_b1000003_c0_s4_4}}, lreg_b1000003_c0_s4_4} + {{1{(($signed(direct_out_b1000003_c1_s3_use_e1_exclude_c1_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c1_s3_use_e1_exclude_c1_s3});
assign direct_out_b1000003_c1_s20_use_e1_exclude_c1_s20 = ({{16{pipeline_b3_v4198_g0_read_e1_w16s[15]}}, pipeline_b3_v4198_g0_read_e1_w16s} << 16);
assign direct_out_b1000003_c1_s22_use_e1_exclude_c1_s22 = $unsigned($signed(pipeline_b3_v4198_g0_read_e1_w32s) >>> 16);
assign direct_out_b1000003_c1_s23_use_e1_exclude_c1_s23 = ({{16{pipeline_b3_v4197_g0_read_e1_w16s[15]}}, pipeline_b3_v4197_g0_read_e1_w16s} << 16);
assign direct_out_b1000003_c1_s25_use_e1_exclude_c1_s25 = $unsigned($signed(pipeline_b3_v4197_g0_read_e1_w32s) >>> 16);
wire [3:0] direct_out_b1000003_c1_s40_use_e1_exclude_c1_s40 = (lreg_b1000003_c0_s6_6[capture_b3_c0_s6_row_read_e1_age1_r0] ? 4'd0 : direct_out_b1000003_c1_s39_use_e1_exclude_c1_s39);
wire [3:0] direct_out_b1000003_c1_s41_use_e1_exclude_c1_s41 = (direct_out_b1000003_c1_s40_use_e1_exclude_c1_s40 | pipeline_b3_v4108_g0_read_e1_w4u);
assign direct_out_b1000003_c2_s0_use_e2_exclude_c2_s0 = (lreg_b1000003_c0_s2_2[capture_b3_c0_s2_row_read_e2_age2_r0] + lreg_b1000003_c1_s7_7);
wire [31:0] direct_out_b1000003_c2_s2_use_e2_exclude_c2_s2 = (lreg_b1000003_c1_s4_4 + {{31{(($signed(direct_out_b1000003_c2_s1_use_e2_exclude_c2_s1) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c2_s1_use_e2_exclude_c2_s1});
wire [31:0] direct_out_b1000003_c2_s3_use_e2_exclude_c2_s3 = (direct_out_b1000003_c2_s2_use_e2_exclude_c2_s2 - {{1{lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e2_age1_r0][30]}}, lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e2_age1_r0]});
assign direct_out_b1000003_c2_s4_use_e2_exclude_c2_s4 = (direct_out_b1000003_c2_s3_use_e2_exclude_c2_s3 - {{2{lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e2_age1_r0][29]}}, lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e2_age1_r0]});
assign direct_out_b1000003_c2_s7_use_e2_exclude_c2_s7 = $unsigned($signed({lreg_b1000003_c1_s17_17[15:2], {2{1'b0}}}) >>> 2);
assign direct_out_b1000003_c2_s9_use_e2_exclude_c2_s9 = $unsigned($signed({lreg_b1000003_c1_s18_18[15:2], {2{1'b0}}}) >>> 2);
wire [30:0] direct_out_b1000003_c2_s13_use_e2_exclude_c2_s13 = (direct_out_b1000003_c2_s11_use_e2_exclude_c2_s11 + {{15{lreg_b1000003_c1_s18_18[15]}}, lreg_b1000003_c1_s18_18});
wire [30:0] direct_out_b1000003_c2_s14_use_e2_exclude_c2_s14 = (direct_out_b1000003_c2_s12_use_e2_exclude_c2_s12 + {{15{lreg_b1000003_c1_s17_17[15]}}, lreg_b1000003_c1_s17_17});
assign direct_out_b1000003_c3_s0_use_e3_exclude_c3_s0 = (lreg_b1000003_c0_s2_2[capture_b3_c0_s2_row_read_e3_age3_r0] + lreg_b1000003_c2_s6_6);
wire [31:0] direct_out_b1000003_c3_s2_use_e3_exclude_c3_s2 = (lreg_b1000003_c2_s2_2 + {{31{(($signed(direct_out_b1000003_c3_s1_use_e3_exclude_c3_s1) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c3_s1_use_e3_exclude_c3_s1});
wire [31:0] direct_out_b1000003_c3_s3_use_e3_exclude_c3_s3 = (direct_out_b1000003_c3_s2_use_e3_exclude_c3_s2 - {{1{lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e3_age2_r0][30]}}, lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e3_age2_r0]});
wire [31:0] direct_out_b1000003_c3_s4_use_e3_exclude_c3_s4 = (direct_out_b1000003_c3_s3_use_e3_exclude_c3_s3 - {{2{lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e3_age2_r0][29]}}, lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e3_age2_r0]});
wire [31:0] direct_out_b1000003_c3_s5_use_e3_exclude_c3_s5 = (direct_out_b1000003_c3_s4_use_e3_exclude_c3_s4 - {{3{lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e3_age1_r0][28]}}, lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e3_age1_r0]});
assign direct_out_b1000003_c3_s6_use_e3_exclude_c3_s6 = $unsigned($signed({lreg_b1000003_c2_s13_13[30:3], {3{1'b0}}}) >>> 3);
assign direct_out_b1000003_c3_s8_use_e3_exclude_c3_s8 = $unsigned($signed({lreg_b1000003_c2_s14_14[30:3], {3{1'b0}}}) >>> 3);
wire [30:0] direct_out_b1000003_c3_s12_use_e3_exclude_c3_s12 = ({{1{(($signed(direct_out_b1000003_c3_s10_use_e3_exclude_c3_s10) < 30'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c3_s10_use_e3_exclude_c3_s10} + lreg_b1000003_c2_s14_14);
wire [30:0] direct_out_b1000003_c3_s13_use_e3_exclude_c3_s13 = ({{1{(($signed(direct_out_b1000003_c3_s11_use_e3_exclude_c3_s11) < 30'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c3_s11_use_e3_exclude_c3_s11} + lreg_b1000003_c2_s13_13);
wire [1:0] direct_out_b1000003_c3_s14_use_e3_exclude_c3_s14 = ({{1{lreg_b1000003_c2_s1_1}}, lreg_b1000003_c2_s1_1} + {{1{(($signed(direct_out_b1000003_c3_s1_use_e3_exclude_c3_s1) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c3_s1_use_e3_exclude_c3_s1});
wire [27:0] direct_out_b1000003_c4_s0_use_e4_exclude_c4_s0 = ({{27{lreg_b1000003_c3_s1_1}}, lreg_b1000003_c3_s1_1} ^ 28'd85004756);
wire [31:0] direct_out_b1000003_c4_s1_use_e4_exclude_c4_s1 = (lreg_b1000003_c3_s5_5 - {{4{(($signed(direct_out_b1000003_c4_s0_use_e4_exclude_c4_s0) < 28'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c4_s0_use_e4_exclude_c4_s0});
assign direct_out_b1000003_c4_s2_use_e4_exclude_c4_s2 = (lreg_b1000003_c0_s2_2[capture_b3_c0_s2_row_read_e4_age4_r0] + direct_out_b1000003_c4_s1_use_e4_exclude_c4_s1);
wire [31:0] direct_out_b1000003_c4_s4_use_e4_exclude_c4_s4 = (lreg_b1000003_c3_s2_2 + {{31{(($signed(direct_out_b1000003_c4_s3_use_e4_exclude_c4_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c4_s3_use_e4_exclude_c4_s3});
wire [31:0] direct_out_b1000003_c4_s5_use_e4_exclude_c4_s5 = (direct_out_b1000003_c4_s4_use_e4_exclude_c4_s4 - {{1{lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e4_age3_r0][30]}}, lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e4_age3_r0]});
wire [31:0] direct_out_b1000003_c4_s6_use_e4_exclude_c4_s6 = (direct_out_b1000003_c4_s5_use_e4_exclude_c4_s5 - {{2{lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e4_age3_r0][29]}}, lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e4_age3_r0]});
assign direct_out_b1000003_c4_s7_use_e4_exclude_c4_s7 = $unsigned($signed({lreg_b1000003_c3_s12_12[30:4], {4{1'b0}}}) >>> 4);
assign direct_out_b1000003_c4_s9_use_e4_exclude_c4_s9 = $unsigned($signed({lreg_b1000003_c3_s13_13[30:4], {4{1'b0}}}) >>> 4);
wire [30:0] direct_out_b1000003_c4_s13_use_e4_exclude_c4_s13 = ({{2{(($signed(direct_out_b1000003_c4_s11_use_e4_exclude_c4_s11) < 29'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c4_s11_use_e4_exclude_c4_s11} + lreg_b1000003_c3_s13_13);
wire [30:0] direct_out_b1000003_c4_s14_use_e4_exclude_c4_s14 = ({{2{(($signed(direct_out_b1000003_c4_s12_use_e4_exclude_c4_s12) < 29'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c4_s12_use_e4_exclude_c4_s12} + lreg_b1000003_c3_s12_12);
wire [31:0] direct_out_b1000003_c5_s0_use_e5_exclude_c5_s0 = (lreg_b1000003_c4_s6_6 - {{3{lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e5_age3_r0][28]}}, lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e5_age3_r0]});
assign direct_out_b1000003_c5_s1_use_e5_exclude_c5_s1 = (direct_out_b1000003_c5_s0_use_e5_exclude_c5_s0 - {{4{lreg_b1000003_c4_s0_0[capture_b3_c4_s0_row_read_e5_age1_r0][27]}}, lreg_b1000003_c4_s0_0[capture_b3_c4_s0_row_read_e5_age1_r0]});
assign direct_out_b1000003_c5_s2_use_e5_exclude_c5_s2 = ({{26{lreg_b1000003_c4_s3_3}}, lreg_b1000003_c4_s3_3} ^ 27'd42667331);
assign direct_out_b1000003_c5_s4_use_e5_exclude_c5_s4 = (lreg_b1000003_c0_s2_2[capture_b3_c0_s2_row_read_e5_age5_r0] + direct_out_b1000003_c5_s3_use_e5_exclude_c5_s3);
wire [31:0] direct_out_b1000003_c5_s6_use_e5_exclude_c5_s6 = (lreg_b1000003_c4_s4_4 + {{31{(($signed(direct_out_b1000003_c5_s5_use_e5_exclude_c5_s5) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c5_s5_use_e5_exclude_c5_s5});
wire [1:0] direct_out_b1000003_c5_s7_use_e5_exclude_c5_s7 = ({{1{lreg_b1000003_c4_s3_3}}, lreg_b1000003_c4_s3_3} + {{1{(($signed(direct_out_b1000003_c5_s5_use_e5_exclude_c5_s5) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c5_s5_use_e5_exclude_c5_s5});
wire [2:0] direct_out_b1000003_c5_s8_use_e5_exclude_c5_s8 = ({{1{lreg_b1000003_c3_s14_14[capture_b3_c3_s14_row_read_e5_age2_r0][1]}}, lreg_b1000003_c3_s14_14[capture_b3_c3_s14_row_read_e5_age2_r0]} + {{1{(($signed(direct_out_b1000003_c5_s7_use_e5_exclude_c5_s7) < 2'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c5_s7_use_e5_exclude_c5_s7});
wire [31:0] direct_out_b1000003_c6_s0_use_e6_exclude_c6_s0 = (lreg_b1000003_c5_s6_6[capture_b3_c5_s6_row_read_e6_age1_r0] - {{1{lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e6_age5_r0][30]}}, lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e6_age5_r0]});
wire [31:0] direct_out_b1000003_c6_s1_use_e6_exclude_c6_s1 = (direct_out_b1000003_c6_s0_use_e6_exclude_c6_s0 - {{2{lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e6_age5_r0][29]}}, lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e6_age5_r0]});
wire [31:0] direct_out_b1000003_c6_s2_use_e6_exclude_c6_s2 = (direct_out_b1000003_c6_s1_use_e6_exclude_c6_s1 - {{3{lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e6_age4_r0][28]}}, lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e6_age4_r0]});
wire [31:0] direct_out_b1000003_c6_s3_use_e6_exclude_c6_s3 = (direct_out_b1000003_c6_s2_use_e6_exclude_c6_s2 - {{4{lreg_b1000003_c4_s0_0[capture_b3_c4_s0_row_read_e6_age2_r0][27]}}, lreg_b1000003_c4_s0_0[capture_b3_c4_s0_row_read_e6_age2_r0]});
wire [25:0] direct_out_b1000003_c6_s4_use_e6_exclude_c6_s4 = $unsigned($signed({lreg_b1000003_c4_s13_13[capture_b3_c4_s13_row_read_e6_age2_r0][30:5], {5{1'b0}}}) >>> 5);
wire [26:0] direct_out_b1000003_c6_s5_use_e6_exclude_c6_s5 = ({{1{(($signed(direct_out_b1000003_c6_s4_use_e6_exclude_c6_s4) < 26'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c6_s4_use_e6_exclude_c6_s4} ^ {{26{lreg_b1000003_c5_s5_5[capture_b3_c5_s5_row_read_e6_age1_r0]}}, lreg_b1000003_c5_s5_5[capture_b3_c5_s5_row_read_e6_age1_r0]});
wire [25:0] direct_out_b1000003_c6_s6_use_e6_exclude_c6_s6 = $unsigned($signed({lreg_b1000003_c4_s14_14[capture_b3_c4_s14_row_read_e6_age2_r0][30:5], {5{1'b0}}}) >>> 5);
wire [26:0] direct_out_b1000003_c6_s7_use_e6_exclude_c6_s7 = ({{1{(($signed(direct_out_b1000003_c6_s6_use_e6_exclude_c6_s6) < 26'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c6_s6_use_e6_exclude_c6_s6} ^ {{26{lreg_b1000003_c5_s5_5[capture_b3_c5_s5_row_read_e6_age1_r0]}}, lreg_b1000003_c5_s5_5[capture_b3_c5_s5_row_read_e6_age1_r0]});
wire [27:0] direct_out_b1000003_c6_s8_use_e6_exclude_c6_s8 = ({{27{lreg_b1000003_c5_s5_5[capture_b3_c5_s5_row_read_e6_age1_r0]}}, lreg_b1000003_c5_s5_5[capture_b3_c5_s5_row_read_e6_age1_r0]} - {{1{(($signed(direct_out_b1000003_c6_s5_use_e6_exclude_c6_s5) < 27'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c6_s5_use_e6_exclude_c6_s5});
wire [27:0] direct_out_b1000003_c6_s9_use_e6_exclude_c6_s9 = ({{1{(($signed(direct_out_b1000003_c6_s7_use_e6_exclude_c6_s7) < 27'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c6_s7_use_e6_exclude_c6_s7} - {{27{lreg_b1000003_c5_s5_5[capture_b3_c5_s5_row_read_e6_age1_r0]}}, lreg_b1000003_c5_s5_5[capture_b3_c5_s5_row_read_e6_age1_r0]});
assign direct_out_b1000003_c6_s10_use_e6_exclude_c6_s10 = ({{3{(($signed(direct_out_b1000003_c6_s8_use_e6_exclude_c6_s8) < 28'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c6_s8_use_e6_exclude_c6_s8} + lreg_b1000003_c4_s14_14[capture_b3_c4_s14_row_read_e6_age2_r0]);
wire [30:0] direct_out_b1000003_c6_s12_use_e6_exclude_c6_s12 = ({{3{(($signed(direct_out_b1000003_c6_s9_use_e6_exclude_c6_s9) < 28'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c6_s9_use_e6_exclude_c6_s9} + lreg_b1000003_c4_s13_13[capture_b3_c4_s13_row_read_e6_age2_r0]);
assign direct_out_b1000003_c7_s0_use_e7_exclude_c7_s0 = (lreg_b1000003_c6_s3_3 - {{5{lreg_b1000003_c5_s2_2[capture_b3_c5_s2_row_read_e7_age2_r0][26]}}, lreg_b1000003_c5_s2_2[capture_b3_c5_s2_row_read_e7_age2_r0]});
assign direct_out_b1000003_c7_s1_use_e7_exclude_c7_s1 = ({{25{lreg_b1000003_c5_s5_5[capture_b3_c5_s5_row_read_e7_age2_r0]}}, lreg_b1000003_c5_s5_5[capture_b3_c5_s5_row_read_e7_age2_r0]} ^ 26'd21354465);
assign direct_out_b1000003_c7_s3_use_e7_exclude_c7_s3 = (lreg_b1000003_c0_s2_2[capture_b3_c0_s2_row_read_e7_age7_r0] + direct_out_b1000003_c7_s2_use_e7_exclude_c7_s2);
wire [31:0] direct_out_b1000003_c7_s5_use_e7_exclude_c7_s5 = (lreg_b1000003_c5_s6_6[capture_b3_c5_s6_row_read_e7_age2_r0] + {{31{(($signed(direct_out_b1000003_c7_s4_use_e7_exclude_c7_s4) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c7_s4_use_e7_exclude_c7_s4});
wire [31:0] direct_out_b1000003_c7_s6_use_e7_exclude_c7_s6 = (direct_out_b1000003_c7_s5_use_e7_exclude_c7_s5 - {{1{lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e7_age6_r0][30]}}, lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e7_age6_r0]});
assign direct_out_b1000003_c7_s7_use_e7_exclude_c7_s7 = $unsigned($signed({lreg_b1000003_c6_s12_12[capture_b3_c6_s12_row_read_e7_age1_r0][30:6], {6{1'b0}}}) >>> 6);
wire [30:0] direct_out_b1000003_c7_s10_use_e7_exclude_c7_s10 = ({{4{(($signed(direct_out_b1000003_c7_s9_use_e7_exclude_c7_s9) < 27'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c7_s9_use_e7_exclude_c7_s9} + lreg_b1000003_c6_s10_10);
wire [31:0] direct_out_b1000003_c8_s0_use_e8_exclude_c8_s0 = (lreg_b1000003_c7_s6_6 - {{2{lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e8_age7_r0][29]}}, lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e8_age7_r0]});
wire [31:0] direct_out_b1000003_c8_s1_use_e8_exclude_c8_s1 = (direct_out_b1000003_c8_s0_use_e8_exclude_c8_s0 - {{3{lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e8_age6_r0][28]}}, lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e8_age6_r0]});
wire [31:0] direct_out_b1000003_c8_s2_use_e8_exclude_c8_s2 = (direct_out_b1000003_c8_s1_use_e8_exclude_c8_s1 - {{4{lreg_b1000003_c4_s0_0[capture_b3_c4_s0_row_read_e8_age4_r0][27]}}, lreg_b1000003_c4_s0_0[capture_b3_c4_s0_row_read_e8_age4_r0]});
wire [31:0] direct_out_b1000003_c8_s3_use_e8_exclude_c8_s3 = (direct_out_b1000003_c8_s2_use_e8_exclude_c8_s2 - {{5{lreg_b1000003_c5_s2_2[capture_b3_c5_s2_row_read_e8_age3_r0][26]}}, lreg_b1000003_c5_s2_2[capture_b3_c5_s2_row_read_e8_age3_r0]});
wire [25:0] direct_out_b1000003_c8_s4_use_e8_exclude_c8_s4 = ({{1{lreg_b1000003_c6_s11_11[capture_b3_c6_s11_row_read_e8_age2_r0][24]}}, lreg_b1000003_c6_s11_11[capture_b3_c6_s11_row_read_e8_age2_r0]} ^ {{25{lreg_b1000003_c7_s4_4[capture_b3_c7_s4_row_read_e8_age1_r0]}}, lreg_b1000003_c7_s4_4[capture_b3_c7_s4_row_read_e8_age1_r0]});
wire [26:0] direct_out_b1000003_c8_s5_use_e8_exclude_c8_s5 = ({{1{(($signed(direct_out_b1000003_c8_s4_use_e8_exclude_c8_s4) < 26'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c8_s4_use_e8_exclude_c8_s4} - {{26{lreg_b1000003_c7_s4_4[capture_b3_c7_s4_row_read_e8_age1_r0]}}, lreg_b1000003_c7_s4_4[capture_b3_c7_s4_row_read_e8_age1_r0]});
wire [30:0] direct_out_b1000003_c8_s6_use_e8_exclude_c8_s6 = ({{4{(($signed(direct_out_b1000003_c8_s5_use_e8_exclude_c8_s5) < 27'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c8_s5_use_e8_exclude_c8_s5} + lreg_b1000003_c6_s12_12[capture_b3_c6_s12_row_read_e8_age2_r0]);
assign direct_out_b1000003_c9_s0_use_e9_exclude_c9_s0 = (lreg_b1000003_c8_s3_3 - {{6{lreg_b1000003_c7_s1_1[capture_b3_c7_s1_row_read_e9_age2_r0][25]}}, lreg_b1000003_c7_s1_1[capture_b3_c7_s1_row_read_e9_age2_r0]});
assign direct_out_b1000003_c9_s1_use_e9_exclude_c9_s1 = ({{24{lreg_b1000003_c7_s4_4[capture_b3_c7_s4_row_read_e9_age2_r0]}}, lreg_b1000003_c7_s4_4[capture_b3_c7_s4_row_read_e9_age2_r0]} ^ 25'd10679838);
assign direct_out_b1000003_c9_s3_use_e9_exclude_c9_s3 = (lreg_b1000003_c0_s2_2[capture_b3_c0_s2_row_read_e9_age9_r0] + direct_out_b1000003_c9_s2_use_e9_exclude_c9_s2);
wire [31:0] direct_out_b1000003_c9_s5_use_e9_exclude_c9_s5 = (lreg_b1000003_c7_s5_5[capture_b3_c7_s5_row_read_e9_age2_r0] + {{31{(($signed(direct_out_b1000003_c9_s4_use_e9_exclude_c9_s4) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c9_s4_use_e9_exclude_c9_s4});
wire [31:0] direct_out_b1000003_c9_s6_use_e9_exclude_c9_s6 = (direct_out_b1000003_c9_s5_use_e9_exclude_c9_s5 - {{1{lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e9_age8_r0][30]}}, lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e9_age8_r0]});
wire [1:0] direct_out_b1000003_c9_s7_use_e9_exclude_c9_s7 = ({{1{lreg_b1000003_c7_s4_4[capture_b3_c7_s4_row_read_e9_age2_r0]}}, lreg_b1000003_c7_s4_4[capture_b3_c7_s4_row_read_e9_age2_r0]} + {{1{(($signed(direct_out_b1000003_c9_s4_use_e9_exclude_c9_s4) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c9_s4_use_e9_exclude_c9_s4});
assign direct_out_b1000003_c9_s8_use_e9_exclude_c9_s8 = $unsigned($signed({lreg_b1000003_c8_s6_6[30:7], {7{1'b0}}}) >>> 7);
assign direct_out_b1000003_c9_s10_use_e9_exclude_c9_s10 = $unsigned($signed({lreg_b1000003_c7_s10_10[capture_b3_c7_s10_row_read_e9_age2_r0][30:7], {7{1'b0}}}) >>> 7);
wire [30:0] direct_out_b1000003_c9_s14_use_e9_exclude_c9_s14 = ({{5{(($signed(direct_out_b1000003_c9_s12_use_e9_exclude_c9_s12) < 26'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c9_s12_use_e9_exclude_c9_s12} + lreg_b1000003_c7_s10_10[capture_b3_c7_s10_row_read_e9_age2_r0]);
wire [30:0] direct_out_b1000003_c9_s15_use_e9_exclude_c9_s15 = ({{5{(($signed(direct_out_b1000003_c9_s13_use_e9_exclude_c9_s13) < 26'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c9_s13_use_e9_exclude_c9_s13} + lreg_b1000003_c8_s6_6);
wire [31:0] direct_out_b1000003_c10_s0_use_e10_exclude_c10_s0 = (lreg_b1000003_c9_s6_6 - {{2{lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e10_age9_r0][29]}}, lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e10_age9_r0]});
wire [31:0] direct_out_b1000003_c10_s1_use_e10_exclude_c10_s1 = (direct_out_b1000003_c10_s0_use_e10_exclude_c10_s0 - {{3{lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e10_age8_r0][28]}}, lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e10_age8_r0]});
wire [31:0] direct_out_b1000003_c10_s2_use_e10_exclude_c10_s2 = (direct_out_b1000003_c10_s1_use_e10_exclude_c10_s1 - {{4{lreg_b1000003_c4_s0_0[capture_b3_c4_s0_row_read_e10_age6_r0][27]}}, lreg_b1000003_c4_s0_0[capture_b3_c4_s0_row_read_e10_age6_r0]});
wire [31:0] direct_out_b1000003_c10_s3_use_e10_exclude_c10_s3 = (direct_out_b1000003_c10_s2_use_e10_exclude_c10_s2 - {{5{lreg_b1000003_c5_s2_2[capture_b3_c5_s2_row_read_e10_age5_r0][26]}}, lreg_b1000003_c5_s2_2[capture_b3_c5_s2_row_read_e10_age5_r0]});
wire [31:0] direct_out_b1000003_c11_s0_use_e11_exclude_c11_s0 = (lreg_b1000003_c10_s3_3 - {{6{lreg_b1000003_c7_s1_1[capture_b3_c7_s1_row_read_e11_age4_r0][25]}}, lreg_b1000003_c7_s1_1[capture_b3_c7_s1_row_read_e11_age4_r0]});
assign direct_out_b1000003_c11_s1_use_e11_exclude_c11_s1 = (direct_out_b1000003_c11_s0_use_e11_exclude_c11_s0 - {{7{lreg_b1000003_c9_s1_1[capture_b3_c9_s1_row_read_e11_age2_r0][24]}}, lreg_b1000003_c9_s1_1[capture_b3_c9_s1_row_read_e11_age2_r0]});
assign direct_out_b1000003_c11_s2_use_e11_exclude_c11_s2 = ({{23{lreg_b1000003_c9_s4_4[capture_b3_c9_s4_row_read_e11_age2_r0]}}, lreg_b1000003_c9_s4_4[capture_b3_c9_s4_row_read_e11_age2_r0]} ^ 24'd5340245);
assign direct_out_b1000003_c11_s4_use_e11_exclude_c11_s4 = (lreg_b1000003_c0_s2_2[capture_b3_c0_s2_row_read_e11_age11_r0] + direct_out_b1000003_c11_s3_use_e11_exclude_c11_s3);
wire [31:0] direct_out_b1000003_c11_s6_use_e11_exclude_c11_s6 = (lreg_b1000003_c9_s5_5[capture_b3_c9_s5_row_read_e11_age2_r0] + {{31{(($signed(direct_out_b1000003_c11_s5_use_e11_exclude_c11_s5) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c11_s5_use_e11_exclude_c11_s5});
wire [31:0] direct_out_b1000003_c12_s0_use_e12_exclude_c12_s0 = (lreg_b1000003_c11_s6_6[capture_b3_c11_s6_row_read_e12_age1_r0] - {{1{lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e12_age11_r0][30]}}, lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e12_age11_r0]});
wire [31:0] direct_out_b1000003_c12_s1_use_e12_exclude_c12_s1 = (direct_out_b1000003_c12_s0_use_e12_exclude_c12_s0 - {{2{lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e12_age11_r0][29]}}, lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e12_age11_r0]});
wire [31:0] direct_out_b1000003_c12_s2_use_e12_exclude_c12_s2 = (direct_out_b1000003_c12_s1_use_e12_exclude_c12_s1 - {{3{lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e12_age10_r0][28]}}, lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e12_age10_r0]});
wire [31:0] direct_out_b1000003_c12_s3_use_e12_exclude_c12_s3 = (direct_out_b1000003_c12_s2_use_e12_exclude_c12_s2 - {{4{lreg_b1000003_c4_s0_0[capture_b3_c4_s0_row_read_e12_age8_r0][27]}}, lreg_b1000003_c4_s0_0[capture_b3_c4_s0_row_read_e12_age8_r0]});
wire [22:0] direct_out_b1000003_c12_s4_use_e12_exclude_c12_s4 = $unsigned($signed({lreg_b1000003_c9_s14_14[capture_b3_c9_s14_row_read_e12_age3_r0][30:8], {8{1'b0}}}) >>> 8);
wire [23:0] direct_out_b1000003_c12_s5_use_e12_exclude_c12_s5 = ({{1{(($signed(direct_out_b1000003_c12_s4_use_e12_exclude_c12_s4) < 23'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c12_s4_use_e12_exclude_c12_s4} ^ {{23{lreg_b1000003_c11_s5_5[capture_b3_c11_s5_row_read_e12_age1_r0]}}, lreg_b1000003_c11_s5_5[capture_b3_c11_s5_row_read_e12_age1_r0]});
wire [22:0] direct_out_b1000003_c12_s6_use_e12_exclude_c12_s6 = $unsigned($signed({lreg_b1000003_c9_s15_15[capture_b3_c9_s15_row_read_e12_age3_r0][30:8], {8{1'b0}}}) >>> 8);
wire [23:0] direct_out_b1000003_c12_s7_use_e12_exclude_c12_s7 = ({{1{(($signed(direct_out_b1000003_c12_s6_use_e12_exclude_c12_s6) < 23'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c12_s6_use_e12_exclude_c12_s6} ^ {{23{lreg_b1000003_c11_s5_5[capture_b3_c11_s5_row_read_e12_age1_r0]}}, lreg_b1000003_c11_s5_5[capture_b3_c11_s5_row_read_e12_age1_r0]});
wire [24:0] direct_out_b1000003_c12_s8_use_e12_exclude_c12_s8 = ({{1{(($signed(direct_out_b1000003_c12_s5_use_e12_exclude_c12_s5) < 24'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c12_s5_use_e12_exclude_c12_s5} - {{24{lreg_b1000003_c11_s5_5[capture_b3_c11_s5_row_read_e12_age1_r0]}}, lreg_b1000003_c11_s5_5[capture_b3_c11_s5_row_read_e12_age1_r0]});
wire [24:0] direct_out_b1000003_c12_s9_use_e12_exclude_c12_s9 = ({{24{lreg_b1000003_c11_s5_5[capture_b3_c11_s5_row_read_e12_age1_r0]}}, lreg_b1000003_c11_s5_5[capture_b3_c11_s5_row_read_e12_age1_r0]} - {{1{(($signed(direct_out_b1000003_c12_s7_use_e12_exclude_c12_s7) < 24'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c12_s7_use_e12_exclude_c12_s7});
wire [30:0] direct_out_b1000003_c12_s10_use_e12_exclude_c12_s10 = ({{6{(($signed(direct_out_b1000003_c12_s9_use_e12_exclude_c12_s9) < 25'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c12_s9_use_e12_exclude_c12_s9} + lreg_b1000003_c9_s14_14[capture_b3_c9_s14_row_read_e12_age3_r0]);
wire [30:0] direct_out_b1000003_c12_s11_use_e12_exclude_c12_s11 = ({{6{(($signed(direct_out_b1000003_c12_s8_use_e12_exclude_c12_s8) < 25'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c12_s8_use_e12_exclude_c12_s8} + lreg_b1000003_c9_s15_15[capture_b3_c9_s15_row_read_e12_age3_r0]);
wire [31:0] direct_out_b1000003_c13_s0_use_e13_exclude_c13_s0 = (lreg_b1000003_c12_s3_3 - {{5{lreg_b1000003_c5_s2_2[capture_b3_c5_s2_row_read_e13_age8_r0][26]}}, lreg_b1000003_c5_s2_2[capture_b3_c5_s2_row_read_e13_age8_r0]});
wire [31:0] direct_out_b1000003_c13_s1_use_e13_exclude_c13_s1 = (direct_out_b1000003_c13_s0_use_e13_exclude_c13_s0 - {{6{lreg_b1000003_c7_s1_1[capture_b3_c7_s1_row_read_e13_age6_r0][25]}}, lreg_b1000003_c7_s1_1[capture_b3_c7_s1_row_read_e13_age6_r0]});
wire [31:0] direct_out_b1000003_c13_s2_use_e13_exclude_c13_s2 = (direct_out_b1000003_c13_s1_use_e13_exclude_c13_s1 - {{7{lreg_b1000003_c9_s1_1[capture_b3_c9_s1_row_read_e13_age4_r0][24]}}, lreg_b1000003_c9_s1_1[capture_b3_c9_s1_row_read_e13_age4_r0]});
wire [31:0] direct_out_b1000003_c13_s3_use_e13_exclude_c13_s3 = (direct_out_b1000003_c13_s2_use_e13_exclude_c13_s2 - {{8{lreg_b1000003_c11_s2_2[capture_b3_c11_s2_row_read_e13_age2_r0][23]}}, lreg_b1000003_c11_s2_2[capture_b3_c11_s2_row_read_e13_age2_r0]});
wire [22:0] direct_out_b1000003_c14_s0_use_e14_exclude_c14_s0 = ({{22{lreg_b1000003_c11_s5_5[capture_b3_c11_s5_row_read_e14_age3_r0]}}, lreg_b1000003_c11_s5_5[capture_b3_c11_s5_row_read_e14_age3_r0]} ^ 23'd2670163);
wire [31:0] direct_out_b1000003_c14_s1_use_e14_exclude_c14_s1 = (lreg_b1000003_c13_s3_3 - {{9{(($signed(direct_out_b1000003_c14_s0_use_e14_exclude_c14_s0) < 23'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c14_s0_use_e14_exclude_c14_s0});
assign direct_out_b1000003_c14_s2_use_e14_exclude_c14_s2 = (lreg_b1000003_c0_s2_2[capture_b3_c0_s2_row_read_e14_age14_r0] + direct_out_b1000003_c14_s1_use_e14_exclude_c14_s1);
wire [31:0] direct_out_b1000003_c14_s4_use_e14_exclude_c14_s4 = (lreg_b1000003_c11_s6_6[capture_b3_c11_s6_row_read_e14_age3_r0] + {{31{(($signed(direct_out_b1000003_c14_s3_use_e14_exclude_c14_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c14_s3_use_e14_exclude_c14_s3});
wire [31:0] direct_out_b1000003_c14_s5_use_e14_exclude_c14_s5 = (direct_out_b1000003_c14_s4_use_e14_exclude_c14_s4 - {{1{lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e14_age13_r0][30]}}, lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e14_age13_r0]});
wire [31:0] direct_out_b1000003_c14_s6_use_e14_exclude_c14_s6 = (direct_out_b1000003_c14_s5_use_e14_exclude_c14_s5 - {{2{lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e14_age13_r0][29]}}, lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e14_age13_r0]});
wire [1:0] direct_out_b1000003_c14_s7_use_e14_exclude_c14_s7 = ({{1{lreg_b1000003_c11_s5_5[capture_b3_c11_s5_row_read_e14_age3_r0]}}, lreg_b1000003_c11_s5_5[capture_b3_c11_s5_row_read_e14_age3_r0]} + {{1{(($signed(direct_out_b1000003_c14_s3_use_e14_exclude_c14_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c14_s3_use_e14_exclude_c14_s3});
wire [2:0] direct_out_b1000003_c14_s8_use_e14_exclude_c14_s8 = ({{1{lreg_b1000003_c9_s7_7[capture_b3_c9_s7_row_read_e14_age5_r0][1]}}, lreg_b1000003_c9_s7_7[capture_b3_c9_s7_row_read_e14_age5_r0]} + {{1{(($signed(direct_out_b1000003_c14_s7_use_e14_exclude_c14_s7) < 2'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c14_s7_use_e14_exclude_c14_s7});
assign direct_out_b1000003_c14_s9_use_e14_exclude_c14_s9 = $unsigned($signed({lreg_b1000003_c12_s10_10[capture_b3_c12_s10_row_read_e14_age2_r0][30:9], {9{1'b0}}}) >>> 9);
assign direct_out_b1000003_c14_s10_use_e14_exclude_c14_s10 = $unsigned($signed({lreg_b1000003_c12_s11_11[capture_b3_c12_s11_row_read_e14_age2_r0][30:9], {9{1'b0}}}) >>> 9);
wire [30:0] direct_out_b1000003_c14_s15_use_e14_exclude_c14_s15 = ({{7{(($signed(direct_out_b1000003_c14_s13_use_e14_exclude_c14_s13) < 24'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c14_s13_use_e14_exclude_c14_s13} + lreg_b1000003_c12_s10_10[capture_b3_c12_s10_row_read_e14_age2_r0]);
wire [30:0] direct_out_b1000003_c14_s16_use_e14_exclude_c14_s16 = ({{7{(($signed(direct_out_b1000003_c14_s14_use_e14_exclude_c14_s14) < 24'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c14_s14_use_e14_exclude_c14_s14} + lreg_b1000003_c12_s11_11[capture_b3_c12_s11_row_read_e14_age2_r0]);
wire [31:0] direct_out_b1000003_c15_s0_use_e15_exclude_c15_s0 = (lreg_b1000003_c14_s6_6 - {{3{lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e15_age13_r0][28]}}, lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e15_age13_r0]});
wire [31:0] direct_out_b1000003_c15_s1_use_e15_exclude_c15_s1 = (direct_out_b1000003_c15_s0_use_e15_exclude_c15_s0 - {{4{lreg_b1000003_c4_s0_0[capture_b3_c4_s0_row_read_e15_age11_r0][27]}}, lreg_b1000003_c4_s0_0[capture_b3_c4_s0_row_read_e15_age11_r0]});
wire [31:0] direct_out_b1000003_c15_s2_use_e15_exclude_c15_s2 = (direct_out_b1000003_c15_s1_use_e15_exclude_c15_s1 - {{5{lreg_b1000003_c5_s2_2[capture_b3_c5_s2_row_read_e15_age10_r0][26]}}, lreg_b1000003_c5_s2_2[capture_b3_c5_s2_row_read_e15_age10_r0]});
wire [31:0] direct_out_b1000003_c15_s3_use_e15_exclude_c15_s3 = (direct_out_b1000003_c15_s2_use_e15_exclude_c15_s2 - {{6{lreg_b1000003_c7_s1_1[capture_b3_c7_s1_row_read_e15_age8_r0][25]}}, lreg_b1000003_c7_s1_1[capture_b3_c7_s1_row_read_e15_age8_r0]});
wire [31:0] direct_out_b1000003_c16_s0_use_e16_exclude_c16_s0 = (lreg_b1000003_c15_s3_3 - {{7{lreg_b1000003_c9_s1_1[capture_b3_c9_s1_row_read_e16_age7_r0][24]}}, lreg_b1000003_c9_s1_1[capture_b3_c9_s1_row_read_e16_age7_r0]});
wire [31:0] direct_out_b1000003_c16_s1_use_e16_exclude_c16_s1 = (direct_out_b1000003_c16_s0_use_e16_exclude_c16_s0 - {{8{lreg_b1000003_c11_s2_2[capture_b3_c11_s2_row_read_e16_age5_r0][23]}}, lreg_b1000003_c11_s2_2[capture_b3_c11_s2_row_read_e16_age5_r0]});
assign direct_out_b1000003_c16_s2_use_e16_exclude_c16_s2 = (direct_out_b1000003_c16_s1_use_e16_exclude_c16_s1 - {{9{lreg_b1000003_c14_s0_0[capture_b3_c14_s0_row_read_e16_age2_r0][22]}}, lreg_b1000003_c14_s0_0[capture_b3_c14_s0_row_read_e16_age2_r0]});
assign direct_out_b1000003_c16_s3_use_e16_exclude_c16_s3 = ({{21{lreg_b1000003_c14_s3_3[capture_b3_c14_s3_row_read_e16_age2_r0]}}, lreg_b1000003_c14_s3_3[capture_b3_c14_s3_row_read_e16_age2_r0]} ^ 22'd1335087);
assign direct_out_b1000003_c16_s5_use_e16_exclude_c16_s5 = (lreg_b1000003_c0_s2_2[capture_b3_c0_s2_row_read_e16_age16_r0] + direct_out_b1000003_c16_s4_use_e16_exclude_c16_s4);
wire [31:0] direct_out_b1000003_c17_s0_use_e17_exclude_c17_s0 = (lreg_b1000003_c14_s4_4[capture_b3_c14_s4_row_read_e17_age3_r0] + {{31{lreg_b1000003_c16_s6_6[capture_b3_c16_s6_row_read_e17_age1_r0]}}, lreg_b1000003_c16_s6_6[capture_b3_c16_s6_row_read_e17_age1_r0]});
wire [31:0] direct_out_b1000003_c17_s1_use_e17_exclude_c17_s1 = (direct_out_b1000003_c17_s0_use_e17_exclude_c17_s0 - {{1{lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e17_age16_r0][30]}}, lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e17_age16_r0]});
wire [31:0] direct_out_b1000003_c17_s2_use_e17_exclude_c17_s2 = (direct_out_b1000003_c17_s1_use_e17_exclude_c17_s1 - {{2{lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e17_age16_r0][29]}}, lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e17_age16_r0]});
wire [31:0] direct_out_b1000003_c17_s3_use_e17_exclude_c17_s3 = (direct_out_b1000003_c17_s2_use_e17_exclude_c17_s2 - {{3{lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e17_age15_r0][28]}}, lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e17_age15_r0]});
wire [20:0] direct_out_b1000003_c17_s4_use_e17_exclude_c17_s4 = $unsigned($signed({lreg_b1000003_c14_s15_15[capture_b3_c14_s15_row_read_e17_age3_r0][30:10], {10{1'b0}}}) >>> 10);
wire [21:0] direct_out_b1000003_c17_s5_use_e17_exclude_c17_s5 = ({{1{(($signed(direct_out_b1000003_c17_s4_use_e17_exclude_c17_s4) < 21'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c17_s4_use_e17_exclude_c17_s4} ^ {{21{lreg_b1000003_c16_s6_6[capture_b3_c16_s6_row_read_e17_age1_r0]}}, lreg_b1000003_c16_s6_6[capture_b3_c16_s6_row_read_e17_age1_r0]});
wire [20:0] direct_out_b1000003_c17_s6_use_e17_exclude_c17_s6 = $unsigned($signed({lreg_b1000003_c14_s16_16[capture_b3_c14_s16_row_read_e17_age3_r0][30:10], {10{1'b0}}}) >>> 10);
wire [21:0] direct_out_b1000003_c17_s7_use_e17_exclude_c17_s7 = ({{1{(($signed(direct_out_b1000003_c17_s6_use_e17_exclude_c17_s6) < 21'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c17_s6_use_e17_exclude_c17_s6} ^ {{21{lreg_b1000003_c16_s6_6[capture_b3_c16_s6_row_read_e17_age1_r0]}}, lreg_b1000003_c16_s6_6[capture_b3_c16_s6_row_read_e17_age1_r0]});
wire [22:0] direct_out_b1000003_c17_s8_use_e17_exclude_c17_s8 = ({{1{(($signed(direct_out_b1000003_c17_s5_use_e17_exclude_c17_s5) < 22'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c17_s5_use_e17_exclude_c17_s5} - {{22{lreg_b1000003_c16_s6_6[capture_b3_c16_s6_row_read_e17_age1_r0]}}, lreg_b1000003_c16_s6_6[capture_b3_c16_s6_row_read_e17_age1_r0]});
wire [22:0] direct_out_b1000003_c17_s9_use_e17_exclude_c17_s9 = ({{22{lreg_b1000003_c16_s6_6[capture_b3_c16_s6_row_read_e17_age1_r0]}}, lreg_b1000003_c16_s6_6[capture_b3_c16_s6_row_read_e17_age1_r0]} - {{1{(($signed(direct_out_b1000003_c17_s7_use_e17_exclude_c17_s7) < 22'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c17_s7_use_e17_exclude_c17_s7});
wire [30:0] direct_out_b1000003_c17_s10_use_e17_exclude_c17_s10 = ({{8{(($signed(direct_out_b1000003_c17_s9_use_e17_exclude_c17_s9) < 23'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c17_s9_use_e17_exclude_c17_s9} + lreg_b1000003_c14_s15_15[capture_b3_c14_s15_row_read_e17_age3_r0]);
wire [30:0] direct_out_b1000003_c17_s11_use_e17_exclude_c17_s11 = ({{8{(($signed(direct_out_b1000003_c17_s8_use_e17_exclude_c17_s8) < 23'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c17_s8_use_e17_exclude_c17_s8} + lreg_b1000003_c14_s16_16[capture_b3_c14_s16_row_read_e17_age3_r0]);
wire [31:0] direct_out_b1000003_c18_s0_use_e18_exclude_c18_s0 = (lreg_b1000003_c17_s3_3 - {{4{lreg_b1000003_c4_s0_0[capture_b3_c4_s0_row_read_e18_age14_r0][27]}}, lreg_b1000003_c4_s0_0[capture_b3_c4_s0_row_read_e18_age14_r0]});
wire [31:0] direct_out_b1000003_c18_s1_use_e18_exclude_c18_s1 = (direct_out_b1000003_c18_s0_use_e18_exclude_c18_s0 - {{5{lreg_b1000003_c5_s2_2[capture_b3_c5_s2_row_read_e18_age13_r0][26]}}, lreg_b1000003_c5_s2_2[capture_b3_c5_s2_row_read_e18_age13_r0]});
wire [31:0] direct_out_b1000003_c18_s2_use_e18_exclude_c18_s2 = (direct_out_b1000003_c18_s1_use_e18_exclude_c18_s1 - {{6{lreg_b1000003_c7_s1_1[capture_b3_c7_s1_row_read_e18_age11_r0][25]}}, lreg_b1000003_c7_s1_1[capture_b3_c7_s1_row_read_e18_age11_r0]});
wire [31:0] direct_out_b1000003_c18_s3_use_e18_exclude_c18_s3 = (direct_out_b1000003_c18_s2_use_e18_exclude_c18_s2 - {{7{lreg_b1000003_c9_s1_1[capture_b3_c9_s1_row_read_e18_age9_r0][24]}}, lreg_b1000003_c9_s1_1[capture_b3_c9_s1_row_read_e18_age9_r0]});
wire [31:0] direct_out_b1000003_c19_s0_use_e19_exclude_c19_s0 = (lreg_b1000003_c18_s3_3 - {{8{lreg_b1000003_c11_s2_2[capture_b3_c11_s2_row_read_e19_age8_r0][23]}}, lreg_b1000003_c11_s2_2[capture_b3_c11_s2_row_read_e19_age8_r0]});
wire [31:0] direct_out_b1000003_c19_s1_use_e19_exclude_c19_s1 = (direct_out_b1000003_c19_s0_use_e19_exclude_c19_s0 - {{9{lreg_b1000003_c14_s0_0[capture_b3_c14_s0_row_read_e19_age5_r0][22]}}, lreg_b1000003_c14_s0_0[capture_b3_c14_s0_row_read_e19_age5_r0]});
assign direct_out_b1000003_c19_s2_use_e19_exclude_c19_s2 = (direct_out_b1000003_c19_s1_use_e19_exclude_c19_s1 - {{10{lreg_b1000003_c16_s3_3[capture_b3_c16_s3_row_read_e19_age3_r0][21]}}, lreg_b1000003_c16_s3_3[capture_b3_c16_s3_row_read_e19_age3_r0]});
assign direct_out_b1000003_c19_s3_use_e19_exclude_c19_s3 = ({{20{lreg_b1000003_c16_s6_6[capture_b3_c16_s6_row_read_e19_age3_r0]}}, lreg_b1000003_c16_s6_6[capture_b3_c16_s6_row_read_e19_age3_r0]} ^ 21'd667544);
assign direct_out_b1000003_c19_s5_use_e19_exclude_c19_s5 = (lreg_b1000003_c0_s2_2[capture_b3_c0_s2_row_read_e19_age19_r0] + direct_out_b1000003_c19_s4_use_e19_exclude_c19_s4);
wire [31:0] direct_out_b1000003_c20_s0_use_e20_exclude_c20_s0 = (lreg_b1000003_c17_s0_0[capture_b3_c17_s0_row_read_e20_age3_r0] + {{31{lreg_b1000003_c19_s6_6[capture_b3_c19_s6_row_read_e20_age1_r0]}}, lreg_b1000003_c19_s6_6[capture_b3_c19_s6_row_read_e20_age1_r0]});
wire [31:0] direct_out_b1000003_c20_s1_use_e20_exclude_c20_s1 = (direct_out_b1000003_c20_s0_use_e20_exclude_c20_s0 - {{1{lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e20_age19_r0][30]}}, lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e20_age19_r0]});
wire [31:0] direct_out_b1000003_c20_s2_use_e20_exclude_c20_s2 = (direct_out_b1000003_c20_s1_use_e20_exclude_c20_s1 - {{2{lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e20_age19_r0][29]}}, lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e20_age19_r0]});
wire [31:0] direct_out_b1000003_c20_s3_use_e20_exclude_c20_s3 = (direct_out_b1000003_c20_s2_use_e20_exclude_c20_s2 - {{3{lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e20_age18_r0][28]}}, lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e20_age18_r0]});
wire [1:0] direct_out_b1000003_c20_s4_use_e20_exclude_c20_s4 = ({{1{lreg_b1000003_c16_s6_6[capture_b3_c16_s6_row_read_e20_age4_r0]}}, lreg_b1000003_c16_s6_6[capture_b3_c16_s6_row_read_e20_age4_r0]} + {{1{lreg_b1000003_c19_s6_6[capture_b3_c19_s6_row_read_e20_age1_r0]}}, lreg_b1000003_c19_s6_6[capture_b3_c19_s6_row_read_e20_age1_r0]});
wire [19:0] direct_out_b1000003_c20_s5_use_e20_exclude_c20_s5 = $unsigned($signed({lreg_b1000003_c17_s10_10[capture_b3_c17_s10_row_read_e20_age3_r0][30:11], {11{1'b0}}}) >>> 11);
wire [19:0] direct_out_b1000003_c20_s6_use_e20_exclude_c20_s6 = $unsigned($signed({lreg_b1000003_c17_s11_11[capture_b3_c17_s11_row_read_e20_age3_r0][30:11], {11{1'b0}}}) >>> 11);
wire [20:0] direct_out_b1000003_c20_s7_use_e20_exclude_c20_s7 = ({{1{(($signed(direct_out_b1000003_c20_s5_use_e20_exclude_c20_s5) < 20'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c20_s5_use_e20_exclude_c20_s5} ^ {{20{lreg_b1000003_c19_s6_6[capture_b3_c19_s6_row_read_e20_age1_r0]}}, lreg_b1000003_c19_s6_6[capture_b3_c19_s6_row_read_e20_age1_r0]});
wire [20:0] direct_out_b1000003_c20_s8_use_e20_exclude_c20_s8 = ({{1{(($signed(direct_out_b1000003_c20_s6_use_e20_exclude_c20_s6) < 20'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c20_s6_use_e20_exclude_c20_s6} ^ {{20{lreg_b1000003_c19_s6_6[capture_b3_c19_s6_row_read_e20_age1_r0]}}, lreg_b1000003_c19_s6_6[capture_b3_c19_s6_row_read_e20_age1_r0]});
wire [21:0] direct_out_b1000003_c20_s9_use_e20_exclude_c20_s9 = ({{21{lreg_b1000003_c19_s6_6[capture_b3_c19_s6_row_read_e20_age1_r0]}}, lreg_b1000003_c19_s6_6[capture_b3_c19_s6_row_read_e20_age1_r0]} - {{1{(($signed(direct_out_b1000003_c20_s8_use_e20_exclude_c20_s8) < 21'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c20_s8_use_e20_exclude_c20_s8});
wire [21:0] direct_out_b1000003_c20_s10_use_e20_exclude_c20_s10 = ({{1{(($signed(direct_out_b1000003_c20_s7_use_e20_exclude_c20_s7) < 21'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c20_s7_use_e20_exclude_c20_s7} - {{21{lreg_b1000003_c19_s6_6[capture_b3_c19_s6_row_read_e20_age1_r0]}}, lreg_b1000003_c19_s6_6[capture_b3_c19_s6_row_read_e20_age1_r0]});
wire [30:0] direct_out_b1000003_c20_s11_use_e20_exclude_c20_s11 = ({{9{(($signed(direct_out_b1000003_c20_s9_use_e20_exclude_c20_s9) < 22'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c20_s9_use_e20_exclude_c20_s9} + lreg_b1000003_c17_s10_10[capture_b3_c17_s10_row_read_e20_age3_r0]);
wire [30:0] direct_out_b1000003_c20_s12_use_e20_exclude_c20_s12 = ({{9{(($signed(direct_out_b1000003_c20_s10_use_e20_exclude_c20_s10) < 22'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c20_s10_use_e20_exclude_c20_s10} + lreg_b1000003_c17_s11_11[capture_b3_c17_s11_row_read_e20_age3_r0]);
wire [31:0] direct_out_b1000003_c21_s0_use_e21_exclude_c21_s0 = (lreg_b1000003_c20_s3_3 - {{4{lreg_b1000003_c4_s0_0[capture_b3_c4_s0_row_read_e21_age17_r0][27]}}, lreg_b1000003_c4_s0_0[capture_b3_c4_s0_row_read_e21_age17_r0]});
wire [31:0] direct_out_b1000003_c21_s1_use_e21_exclude_c21_s1 = (direct_out_b1000003_c21_s0_use_e21_exclude_c21_s0 - {{5{lreg_b1000003_c5_s2_2[capture_b3_c5_s2_row_read_e21_age16_r0][26]}}, lreg_b1000003_c5_s2_2[capture_b3_c5_s2_row_read_e21_age16_r0]});
wire [31:0] direct_out_b1000003_c21_s2_use_e21_exclude_c21_s2 = (direct_out_b1000003_c21_s1_use_e21_exclude_c21_s1 - {{6{lreg_b1000003_c7_s1_1[capture_b3_c7_s1_row_read_e21_age14_r0][25]}}, lreg_b1000003_c7_s1_1[capture_b3_c7_s1_row_read_e21_age14_r0]});
wire [31:0] direct_out_b1000003_c21_s3_use_e21_exclude_c21_s3 = (direct_out_b1000003_c21_s2_use_e21_exclude_c21_s2 - {{7{lreg_b1000003_c9_s1_1[capture_b3_c9_s1_row_read_e21_age12_r0][24]}}, lreg_b1000003_c9_s1_1[capture_b3_c9_s1_row_read_e21_age12_r0]});
wire [31:0] direct_out_b1000003_c22_s0_use_e22_exclude_c22_s0 = (lreg_b1000003_c21_s3_3 - {{8{lreg_b1000003_c11_s2_2[capture_b3_c11_s2_row_read_e22_age11_r0][23]}}, lreg_b1000003_c11_s2_2[capture_b3_c11_s2_row_read_e22_age11_r0]});
wire [31:0] direct_out_b1000003_c22_s1_use_e22_exclude_c22_s1 = (direct_out_b1000003_c22_s0_use_e22_exclude_c22_s0 - {{9{lreg_b1000003_c14_s0_0[capture_b3_c14_s0_row_read_e22_age8_r0][22]}}, lreg_b1000003_c14_s0_0[capture_b3_c14_s0_row_read_e22_age8_r0]});
wire [31:0] direct_out_b1000003_c22_s2_use_e22_exclude_c22_s2 = (direct_out_b1000003_c22_s1_use_e22_exclude_c22_s1 - {{10{lreg_b1000003_c16_s3_3[capture_b3_c16_s3_row_read_e22_age6_r0][21]}}, lreg_b1000003_c16_s3_3[capture_b3_c16_s3_row_read_e22_age6_r0]});
wire [31:0] direct_out_b1000003_c22_s3_use_e22_exclude_c22_s3 = (direct_out_b1000003_c22_s2_use_e22_exclude_c22_s2 - {{11{lreg_b1000003_c19_s3_3[capture_b3_c19_s3_row_read_e22_age3_r0][20]}}, lreg_b1000003_c19_s3_3[capture_b3_c19_s3_row_read_e22_age3_r0]});
wire [19:0] direct_out_b1000003_c23_s0_use_e23_exclude_c23_s0 = ({{19{lreg_b1000003_c19_s6_6[capture_b3_c19_s6_row_read_e23_age4_r0]}}, lreg_b1000003_c19_s6_6[capture_b3_c19_s6_row_read_e23_age4_r0]} ^ 20'd333772);
wire [31:0] direct_out_b1000003_c23_s1_use_e23_exclude_c23_s1 = (lreg_b1000003_c22_s3_3 - {{12{(($signed(direct_out_b1000003_c23_s0_use_e23_exclude_c23_s0) < 20'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c23_s0_use_e23_exclude_c23_s0});
assign direct_out_b1000003_c23_s2_use_e23_exclude_c23_s2 = (lreg_b1000003_c0_s2_2[capture_b3_c0_s2_row_read_e23_age23_r0] + direct_out_b1000003_c23_s1_use_e23_exclude_c23_s1);
wire [31:0] direct_out_b1000003_c23_s4_use_e23_exclude_c23_s4 = (lreg_b1000003_c20_s0_0[capture_b3_c20_s0_row_read_e23_age3_r0] + {{31{(($signed(direct_out_b1000003_c23_s3_use_e23_exclude_c23_s3) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c23_s3_use_e23_exclude_c23_s3});
wire [31:0] direct_out_b1000003_c23_s5_use_e23_exclude_c23_s5 = (direct_out_b1000003_c23_s4_use_e23_exclude_c23_s4 - {{1{lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e23_age22_r0][30]}}, lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e23_age22_r0]});
wire [31:0] direct_out_b1000003_c23_s6_use_e23_exclude_c23_s6 = (direct_out_b1000003_c23_s5_use_e23_exclude_c23_s5 - {{2{lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e23_age22_r0][29]}}, lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e23_age22_r0]});
assign direct_out_b1000003_c23_s7_use_e23_exclude_c23_s7 = $unsigned($signed({lreg_b1000003_c20_s11_11[capture_b3_c20_s11_row_read_e23_age3_r0][30:12], {12{1'b0}}}) >>> 12);
assign direct_out_b1000003_c23_s9_use_e23_exclude_c23_s9 = $unsigned($signed({lreg_b1000003_c20_s12_12[capture_b3_c20_s12_row_read_e23_age3_r0][30:12], {12{1'b0}}}) >>> 12);
wire [30:0] direct_out_b1000003_c23_s13_use_e23_exclude_c23_s13 = ({{10{(($signed(direct_out_b1000003_c23_s12_use_e23_exclude_c23_s12) < 21'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c23_s12_use_e23_exclude_c23_s12} + lreg_b1000003_c20_s11_11[capture_b3_c20_s11_row_read_e23_age3_r0]);
wire [30:0] direct_out_b1000003_c23_s14_use_e23_exclude_c23_s14 = ({{10{(($signed(direct_out_b1000003_c23_s11_use_e23_exclude_c23_s11) < 21'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c23_s11_use_e23_exclude_c23_s11} + lreg_b1000003_c20_s12_12[capture_b3_c20_s12_row_read_e23_age3_r0]);
wire [31:0] direct_out_b1000003_c24_s0_use_e24_exclude_c24_s0 = (lreg_b1000003_c23_s6_6 - {{3{lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e24_age22_r0][28]}}, lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e24_age22_r0]});
wire [31:0] direct_out_b1000003_c24_s1_use_e24_exclude_c24_s1 = (direct_out_b1000003_c24_s0_use_e24_exclude_c24_s0 - {{4{lreg_b1000003_c4_s0_0[capture_b3_c4_s0_row_read_e24_age20_r0][27]}}, lreg_b1000003_c4_s0_0[capture_b3_c4_s0_row_read_e24_age20_r0]});
wire [31:0] direct_out_b1000003_c24_s2_use_e24_exclude_c24_s2 = (direct_out_b1000003_c24_s1_use_e24_exclude_c24_s1 - {{5{lreg_b1000003_c5_s2_2[capture_b3_c5_s2_row_read_e24_age19_r0][26]}}, lreg_b1000003_c5_s2_2[capture_b3_c5_s2_row_read_e24_age19_r0]});
wire [31:0] direct_out_b1000003_c24_s3_use_e24_exclude_c24_s3 = (direct_out_b1000003_c24_s2_use_e24_exclude_c24_s2 - {{6{lreg_b1000003_c7_s1_1[capture_b3_c7_s1_row_read_e24_age17_r0][25]}}, lreg_b1000003_c7_s1_1[capture_b3_c7_s1_row_read_e24_age17_r0]});
wire [31:0] direct_out_b1000003_c25_s0_use_e25_exclude_c25_s0 = (lreg_b1000003_c24_s3_3 - {{7{lreg_b1000003_c9_s1_1[capture_b3_c9_s1_row_read_e25_age16_r0][24]}}, lreg_b1000003_c9_s1_1[capture_b3_c9_s1_row_read_e25_age16_r0]});
wire [31:0] direct_out_b1000003_c25_s1_use_e25_exclude_c25_s1 = (direct_out_b1000003_c25_s0_use_e25_exclude_c25_s0 - {{8{lreg_b1000003_c11_s2_2[capture_b3_c11_s2_row_read_e25_age14_r0][23]}}, lreg_b1000003_c11_s2_2[capture_b3_c11_s2_row_read_e25_age14_r0]});
wire [31:0] direct_out_b1000003_c25_s2_use_e25_exclude_c25_s2 = (direct_out_b1000003_c25_s1_use_e25_exclude_c25_s1 - {{9{lreg_b1000003_c14_s0_0[capture_b3_c14_s0_row_read_e25_age11_r0][22]}}, lreg_b1000003_c14_s0_0[capture_b3_c14_s0_row_read_e25_age11_r0]});
wire [31:0] direct_out_b1000003_c25_s3_use_e25_exclude_c25_s3 = (direct_out_b1000003_c25_s2_use_e25_exclude_c25_s2 - {{10{lreg_b1000003_c16_s3_3[capture_b3_c16_s3_row_read_e25_age9_r0][21]}}, lreg_b1000003_c16_s3_3[capture_b3_c16_s3_row_read_e25_age9_r0]});
wire [31:0] direct_out_b1000003_c26_s0_use_e26_exclude_c26_s0 = (lreg_b1000003_c25_s3_3 - {{11{lreg_b1000003_c19_s3_3[capture_b3_c19_s3_row_read_e26_age7_r0][20]}}, lreg_b1000003_c19_s3_3[capture_b3_c19_s3_row_read_e26_age7_r0]});
assign direct_out_b1000003_c26_s1_use_e26_exclude_c26_s1 = (direct_out_b1000003_c26_s0_use_e26_exclude_c26_s0 - {{12{lreg_b1000003_c23_s0_0[capture_b3_c23_s0_row_read_e26_age3_r0][19]}}, lreg_b1000003_c23_s0_0[capture_b3_c23_s0_row_read_e26_age3_r0]});
assign direct_out_b1000003_c26_s2_use_e26_exclude_c26_s2 = ({{18{lreg_b1000003_c23_s3_3[capture_b3_c23_s3_row_read_e26_age3_r0]}}, lreg_b1000003_c23_s3_3[capture_b3_c23_s3_row_read_e26_age3_r0]} ^ 19'd166886);
assign direct_out_b1000003_c26_s4_use_e26_exclude_c26_s4 = (lreg_b1000003_c0_s2_2[capture_b3_c0_s2_row_read_e26_age26_r0] + direct_out_b1000003_c26_s3_use_e26_exclude_c26_s3);
wire [31:0] direct_out_b1000003_c26_s6_use_e26_exclude_c26_s6 = (lreg_b1000003_c23_s4_4[capture_b3_c23_s4_row_read_e26_age3_r0] + {{31{(($signed(direct_out_b1000003_c26_s5_use_e26_exclude_c26_s5) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c26_s5_use_e26_exclude_c26_s5});
wire [31:0] direct_out_b1000003_c27_s0_use_e27_exclude_c27_s0 = (lreg_b1000003_c26_s6_6 - {{1{lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e27_age26_r0][30]}}, lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e27_age26_r0]});
wire [31:0] direct_out_b1000003_c27_s1_use_e27_exclude_c27_s1 = (direct_out_b1000003_c27_s0_use_e27_exclude_c27_s0 - {{2{lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e27_age26_r0][29]}}, lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e27_age26_r0]});
wire [31:0] direct_out_b1000003_c27_s2_use_e27_exclude_c27_s2 = (direct_out_b1000003_c27_s1_use_e27_exclude_c27_s1 - {{3{lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e27_age25_r0][28]}}, lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e27_age25_r0]});
wire [31:0] direct_out_b1000003_c27_s3_use_e27_exclude_c27_s3 = (direct_out_b1000003_c27_s2_use_e27_exclude_c27_s2 - {{4{lreg_b1000003_c4_s0_0[capture_b3_c4_s0_row_read_e27_age23_r0][27]}}, lreg_b1000003_c4_s0_0[capture_b3_c4_s0_row_read_e27_age23_r0]});
wire [17:0] direct_out_b1000003_c27_s4_use_e27_exclude_c27_s4 = $unsigned($signed({lreg_b1000003_c23_s13_13[capture_b3_c23_s13_row_read_e27_age4_r0][30:13], {13{1'b0}}}) >>> 13);
wire [17:0] direct_out_b1000003_c27_s5_use_e27_exclude_c27_s5 = $unsigned($signed({lreg_b1000003_c23_s14_14[capture_b3_c23_s14_row_read_e27_age4_r0][30:13], {13{1'b0}}}) >>> 13);
wire [18:0] direct_out_b1000003_c27_s6_use_e27_exclude_c27_s6 = ({{1{(($signed(direct_out_b1000003_c27_s4_use_e27_exclude_c27_s4) < 18'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c27_s4_use_e27_exclude_c27_s4} ^ {{18{lreg_b1000003_c26_s5_5[capture_b3_c26_s5_row_read_e27_age1_r0]}}, lreg_b1000003_c26_s5_5[capture_b3_c26_s5_row_read_e27_age1_r0]});
wire [18:0] direct_out_b1000003_c27_s7_use_e27_exclude_c27_s7 = ({{1{(($signed(direct_out_b1000003_c27_s5_use_e27_exclude_c27_s5) < 18'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c27_s5_use_e27_exclude_c27_s5} ^ {{18{lreg_b1000003_c26_s5_5[capture_b3_c26_s5_row_read_e27_age1_r0]}}, lreg_b1000003_c26_s5_5[capture_b3_c26_s5_row_read_e27_age1_r0]});
wire [19:0] direct_out_b1000003_c27_s8_use_e27_exclude_c27_s8 = ({{19{lreg_b1000003_c26_s5_5[capture_b3_c26_s5_row_read_e27_age1_r0]}}, lreg_b1000003_c26_s5_5[capture_b3_c26_s5_row_read_e27_age1_r0]} - {{1{(($signed(direct_out_b1000003_c27_s7_use_e27_exclude_c27_s7) < 19'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c27_s7_use_e27_exclude_c27_s7});
wire [19:0] direct_out_b1000003_c27_s9_use_e27_exclude_c27_s9 = ({{1{(($signed(direct_out_b1000003_c27_s6_use_e27_exclude_c27_s6) < 19'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c27_s6_use_e27_exclude_c27_s6} - {{19{lreg_b1000003_c26_s5_5[capture_b3_c26_s5_row_read_e27_age1_r0]}}, lreg_b1000003_c26_s5_5[capture_b3_c26_s5_row_read_e27_age1_r0]});
wire [30:0] direct_out_b1000003_c27_s10_use_e27_exclude_c27_s10 = ({{11{(($signed(direct_out_b1000003_c27_s8_use_e27_exclude_c27_s8) < 20'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c27_s8_use_e27_exclude_c27_s8} + lreg_b1000003_c23_s13_13[capture_b3_c23_s13_row_read_e27_age4_r0]);
wire [30:0] direct_out_b1000003_c27_s11_use_e27_exclude_c27_s11 = ({{11{(($signed(direct_out_b1000003_c27_s9_use_e27_exclude_c27_s9) < 20'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c27_s9_use_e27_exclude_c27_s9} + lreg_b1000003_c23_s14_14[capture_b3_c23_s14_row_read_e27_age4_r0]);
wire [31:0] direct_out_b1000003_c28_s0_use_e28_exclude_c28_s0 = (lreg_b1000003_c27_s3_3 - {{5{lreg_b1000003_c5_s2_2[capture_b3_c5_s2_row_read_e28_age23_r0][26]}}, lreg_b1000003_c5_s2_2[capture_b3_c5_s2_row_read_e28_age23_r0]});
wire [31:0] direct_out_b1000003_c28_s1_use_e28_exclude_c28_s1 = (direct_out_b1000003_c28_s0_use_e28_exclude_c28_s0 - {{6{lreg_b1000003_c7_s1_1[capture_b3_c7_s1_row_read_e28_age21_r0][25]}}, lreg_b1000003_c7_s1_1[capture_b3_c7_s1_row_read_e28_age21_r0]});
wire [31:0] direct_out_b1000003_c28_s2_use_e28_exclude_c28_s2 = (direct_out_b1000003_c28_s1_use_e28_exclude_c28_s1 - {{7{lreg_b1000003_c9_s1_1[capture_b3_c9_s1_row_read_e28_age19_r0][24]}}, lreg_b1000003_c9_s1_1[capture_b3_c9_s1_row_read_e28_age19_r0]});
wire [31:0] direct_out_b1000003_c28_s3_use_e28_exclude_c28_s3 = (direct_out_b1000003_c28_s2_use_e28_exclude_c28_s2 - {{8{lreg_b1000003_c11_s2_2[capture_b3_c11_s2_row_read_e28_age17_r0][23]}}, lreg_b1000003_c11_s2_2[capture_b3_c11_s2_row_read_e28_age17_r0]});
wire [31:0] direct_out_b1000003_c29_s0_use_e29_exclude_c29_s0 = (lreg_b1000003_c28_s3_3 - {{9{lreg_b1000003_c14_s0_0[capture_b3_c14_s0_row_read_e29_age15_r0][22]}}, lreg_b1000003_c14_s0_0[capture_b3_c14_s0_row_read_e29_age15_r0]});
wire [31:0] direct_out_b1000003_c29_s1_use_e29_exclude_c29_s1 = (direct_out_b1000003_c29_s0_use_e29_exclude_c29_s0 - {{10{lreg_b1000003_c16_s3_3[capture_b3_c16_s3_row_read_e29_age13_r0][21]}}, lreg_b1000003_c16_s3_3[capture_b3_c16_s3_row_read_e29_age13_r0]});
wire [31:0] direct_out_b1000003_c29_s2_use_e29_exclude_c29_s2 = (direct_out_b1000003_c29_s1_use_e29_exclude_c29_s1 - {{11{lreg_b1000003_c19_s3_3[capture_b3_c19_s3_row_read_e29_age10_r0][20]}}, lreg_b1000003_c19_s3_3[capture_b3_c19_s3_row_read_e29_age10_r0]});
wire [31:0] direct_out_b1000003_c29_s3_use_e29_exclude_c29_s3 = (direct_out_b1000003_c29_s2_use_e29_exclude_c29_s2 - {{12{lreg_b1000003_c23_s0_0[capture_b3_c23_s0_row_read_e29_age6_r0][19]}}, lreg_b1000003_c23_s0_0[capture_b3_c23_s0_row_read_e29_age6_r0]});
assign direct_out_b1000003_c30_s0_use_e30_exclude_c30_s0 = (lreg_b1000003_c29_s3_3 - {{13{lreg_b1000003_c26_s2_2[capture_b3_c26_s2_row_read_e30_age4_r0][18]}}, lreg_b1000003_c26_s2_2[capture_b3_c26_s2_row_read_e30_age4_r0]});
assign direct_out_b1000003_c30_s1_use_e30_exclude_c30_s1 = ({{17{lreg_b1000003_c26_s5_5[capture_b3_c26_s5_row_read_e30_age4_r0]}}, lreg_b1000003_c26_s5_5[capture_b3_c26_s5_row_read_e30_age4_r0]} ^ 18'd83443);
assign direct_out_b1000003_c30_s3_use_e30_exclude_c30_s3 = (lreg_b1000003_c0_s2_2[capture_b3_c0_s2_row_read_e30_age30_r0] + direct_out_b1000003_c30_s2_use_e30_exclude_c30_s2);
wire [31:0] direct_out_b1000003_c30_s6_use_e30_exclude_c30_s6 = (lreg_b1000003_c0_s1_1[capture_b3_c0_s1_row_read_e30_age30_r0] + {{15{(($signed(direct_out_b1000003_c30_s5_use_e30_exclude_c30_s5) < 17'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c30_s5_use_e30_exclude_c30_s5});
wire [1:0] direct_out_b1000003_c30_s7_use_e30_exclude_c30_s7 = ({{1{lreg_b1000003_c26_s5_5[capture_b3_c26_s5_row_read_e30_age4_r0]}}, lreg_b1000003_c26_s5_5[capture_b3_c26_s5_row_read_e30_age4_r0]} + {{1{(($signed(direct_out_b1000003_c30_s4_use_e30_exclude_c30_s4) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c30_s4_use_e30_exclude_c30_s4});
wire [31:0] direct_out_b1000003_c30_s8_use_e30_exclude_c30_s8 = (direct_out_b1000003_c30_s6_use_e30_exclude_c30_s6 + {{30{lreg_b1000003_c1_s19_19[capture_b3_c1_s19_row_read_e30_age29_r0][1]}}, lreg_b1000003_c1_s19_19[capture_b3_c1_s19_row_read_e30_age29_r0]});
wire [2:0] direct_out_b1000003_c30_s9_use_e30_exclude_c30_s9 = ({{2{lreg_b1000003_c23_s3_3[capture_b3_c23_s3_row_read_e30_age7_r0]}}, lreg_b1000003_c23_s3_3[capture_b3_c23_s3_row_read_e30_age7_r0]} + {{1{(($signed(direct_out_b1000003_c30_s7_use_e30_exclude_c30_s7) < 2'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c30_s7_use_e30_exclude_c30_s7});
wire [3:0] direct_out_b1000003_c30_s10_use_e30_exclude_c30_s10 = ({{2{lreg_b1000003_c20_s4_4[capture_b3_c20_s4_row_read_e30_age10_r0][1]}}, lreg_b1000003_c20_s4_4[capture_b3_c20_s4_row_read_e30_age10_r0]} + {{1{(($signed(direct_out_b1000003_c30_s9_use_e30_exclude_c30_s9) < 3'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c30_s9_use_e30_exclude_c30_s9});
wire [4:0] direct_out_b1000003_c30_s11_use_e30_exclude_c30_s11 = ({{2{lreg_b1000003_c14_s8_8[capture_b3_c14_s8_row_read_e30_age16_r0][2]}}, lreg_b1000003_c14_s8_8[capture_b3_c14_s8_row_read_e30_age16_r0]} + {{1{(($signed(direct_out_b1000003_c30_s10_use_e30_exclude_c30_s10) < 4'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c30_s10_use_e30_exclude_c30_s10});
assign direct_out_b1000003_c30_s12_use_e30_exclude_c30_s12 = $unsigned($signed({lreg_b1000003_c27_s10_10[capture_b3_c27_s10_row_read_e30_age3_r0][30:14], {14{1'b0}}}) >>> 14);
assign direct_out_b1000003_c30_s14_use_e30_exclude_c30_s14 = $unsigned($signed({lreg_b1000003_c27_s11_11[capture_b3_c27_s11_row_read_e30_age3_r0][30:14], {14{1'b0}}}) >>> 14);
wire [30:0] direct_out_b1000003_c30_s18_use_e30_exclude_c30_s18 = ({{12{(($signed(direct_out_b1000003_c30_s17_use_e30_exclude_c30_s17) < 19'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c30_s17_use_e30_exclude_c30_s17} + lreg_b1000003_c27_s10_10[capture_b3_c27_s10_row_read_e30_age3_r0]);
wire [30:0] direct_out_b1000003_c30_s19_use_e30_exclude_c30_s19 = ({{12{(($signed(direct_out_b1000003_c30_s16_use_e30_exclude_c30_s16) < 19'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c30_s16_use_e30_exclude_c30_s16} + lreg_b1000003_c27_s11_11[capture_b3_c27_s11_row_read_e30_age3_r0]);
wire [31:0] direct_out_b1000003_c31_s0_use_e31_exclude_c31_s0 = (lreg_b1000003_c30_s8_8 + {{29{lreg_b1000003_c5_s8_8[capture_b3_c5_s8_row_read_e31_age26_r0][2]}}, lreg_b1000003_c5_s8_8[capture_b3_c5_s8_row_read_e31_age26_r0]});
wire [31:0] direct_out_b1000003_c31_s1_use_e31_exclude_c31_s1 = (direct_out_b1000003_c31_s0_use_e31_exclude_c31_s0 + {{27{lreg_b1000003_c30_s11_11[4]}}, lreg_b1000003_c30_s11_11});
wire [31:0] direct_out_b1000003_c31_s2_use_e31_exclude_c31_s2 = (direct_out_b1000003_c31_s1_use_e31_exclude_c31_s1 - {{1{lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e31_age30_r0][30]}}, lreg_b1000003_c1_s0_0[capture_b3_c1_s0_row_read_e31_age30_r0]});
wire [31:0] direct_out_b1000003_c31_s3_use_e31_exclude_c31_s3 = (direct_out_b1000003_c31_s2_use_e31_exclude_c31_s2 - {{2{lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e31_age30_r0][29]}}, lreg_b1000003_c1_s6_6[capture_b3_c1_s6_row_read_e31_age30_r0]});
wire [31:0] direct_out_b1000003_c32_s0_use_e32_exclude_c32_s0 = (lreg_b1000003_c31_s3_3 - {{3{lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e32_age30_r0][28]}}, lreg_b1000003_c2_s5_5[capture_b3_c2_s5_row_read_e32_age30_r0]});
wire [31:0] direct_out_b1000003_c32_s1_use_e32_exclude_c32_s1 = (direct_out_b1000003_c32_s0_use_e32_exclude_c32_s0 - {{4{lreg_b1000003_c4_s0_0[capture_b3_c4_s0_row_read_e32_age28_r0][27]}}, lreg_b1000003_c4_s0_0[capture_b3_c4_s0_row_read_e32_age28_r0]});
wire [31:0] direct_out_b1000003_c32_s2_use_e32_exclude_c32_s2 = (direct_out_b1000003_c32_s1_use_e32_exclude_c32_s1 - {{5{lreg_b1000003_c5_s2_2[capture_b3_c5_s2_row_read_e32_age27_r0][26]}}, lreg_b1000003_c5_s2_2[capture_b3_c5_s2_row_read_e32_age27_r0]});
wire [31:0] direct_out_b1000003_c32_s3_use_e32_exclude_c32_s3 = (direct_out_b1000003_c32_s2_use_e32_exclude_c32_s2 - {{6{lreg_b1000003_c7_s1_1[capture_b3_c7_s1_row_read_e32_age25_r0][25]}}, lreg_b1000003_c7_s1_1[capture_b3_c7_s1_row_read_e32_age25_r0]});
wire [31:0] direct_out_b1000003_c33_s0_use_e33_exclude_c33_s0 = (lreg_b1000003_c32_s3_3 - {{7{lreg_b1000003_c9_s1_1[capture_b3_c9_s1_row_read_e33_age24_r0][24]}}, lreg_b1000003_c9_s1_1[capture_b3_c9_s1_row_read_e33_age24_r0]});
wire [31:0] direct_out_b1000003_c33_s1_use_e33_exclude_c33_s1 = (direct_out_b1000003_c33_s0_use_e33_exclude_c33_s0 - {{8{lreg_b1000003_c11_s2_2[capture_b3_c11_s2_row_read_e33_age22_r0][23]}}, lreg_b1000003_c11_s2_2[capture_b3_c11_s2_row_read_e33_age22_r0]});
wire [31:0] direct_out_b1000003_c33_s2_use_e33_exclude_c33_s2 = (direct_out_b1000003_c33_s1_use_e33_exclude_c33_s1 - {{9{lreg_b1000003_c14_s0_0[capture_b3_c14_s0_row_read_e33_age19_r0][22]}}, lreg_b1000003_c14_s0_0[capture_b3_c14_s0_row_read_e33_age19_r0]});
wire [31:0] direct_out_b1000003_c33_s3_use_e33_exclude_c33_s3 = (direct_out_b1000003_c33_s2_use_e33_exclude_c33_s2 - {{10{lreg_b1000003_c16_s3_3[capture_b3_c16_s3_row_read_e33_age17_r0][21]}}, lreg_b1000003_c16_s3_3[capture_b3_c16_s3_row_read_e33_age17_r0]});
wire [31:0] direct_out_b1000003_c34_s0_use_e34_exclude_c34_s0 = (lreg_b1000003_c33_s3_3 - {{11{lreg_b1000003_c19_s3_3[capture_b3_c19_s3_row_read_e34_age15_r0][20]}}, lreg_b1000003_c19_s3_3[capture_b3_c19_s3_row_read_e34_age15_r0]});
wire [31:0] direct_out_b1000003_c34_s1_use_e34_exclude_c34_s1 = (direct_out_b1000003_c34_s0_use_e34_exclude_c34_s0 - {{12{lreg_b1000003_c23_s0_0[capture_b3_c23_s0_row_read_e34_age11_r0][19]}}, lreg_b1000003_c23_s0_0[capture_b3_c23_s0_row_read_e34_age11_r0]});
wire [31:0] direct_out_b1000003_c34_s2_use_e34_exclude_c34_s2 = (direct_out_b1000003_c34_s1_use_e34_exclude_c34_s1 - {{13{lreg_b1000003_c26_s2_2[capture_b3_c26_s2_row_read_e34_age8_r0][18]}}, lreg_b1000003_c26_s2_2[capture_b3_c26_s2_row_read_e34_age8_r0]});
wire [31:0] direct_out_b1000003_c34_s3_use_e34_exclude_c34_s3 = (direct_out_b1000003_c34_s2_use_e34_exclude_c34_s2 - {{14{lreg_b1000003_c30_s1_1[capture_b3_c30_s1_row_read_e34_age4_r0][17]}}, lreg_b1000003_c30_s1_1[capture_b3_c30_s1_row_read_e34_age4_r0]});
assign direct_out_b1000003_c35_s0_use_e35_exclude_c35_s0 = (lreg_b1000003_c34_s3_3 + pipeline_b3_v4106_g35_read_e35_w32s);
assign direct_out_b1000003_c35_s3_use_e35_exclude_c35_s3 = ({{30{(($signed(direct_out_b1000003_c35_s2_use_e35_exclude_c35_s2) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c35_s2_use_e35_exclude_c35_s2} + lreg_b1000003_c30_s18_18[capture_b3_c30_s18_row_read_e35_age5_r0]);
assign direct_out_b1000003_c35_s4_use_e35_exclude_c35_s4 = $unsigned($signed({lreg_b1000003_c30_s19_19[capture_b3_c30_s19_row_read_e35_age5_r0][30:15], {15{1'b0}}}) >>> 15);
assign direct_out_b1000003_c35_s7_use_e35_exclude_c35_s7 = $unsigned($signed({lreg_b1000003_c30_s18_18[capture_b3_c30_s18_row_read_e35_age5_r0][30:15], {15{1'b0}}}) >>> 15);
assign direct_out_b1000003_c35_s10_use_e35_exclude_c35_s10 = (lreg_b1000003_c30_s19_19[capture_b3_c30_s19_row_read_e35_age5_r0] + {{14{(($signed(direct_out_b1000003_c35_s8_use_e35_exclude_c35_s8) < 17'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000003_c35_s8_use_e35_exclude_c35_s8});
wire [30:0] direct_out_b1000003_c35_s12_use_e35_exclude_c35_s12 = (lreg_b1000003_c0_s6_6[capture_b3_c0_s6_row_read_e35_age35_r0] ? 31'd0 : direct_out_b1000003_c35_s11_use_e35_exclude_c35_s11);
assign product_word_b3_c36_s1_use_e38_exclude_c36_s1 = ({{18{fu_c0_int_mul__w31__o46__s31__u15__VDSP2_0_y[45]}}, fu_c0_int_mul__w31__o46__s31__u15__VDSP2_0_y} >> 32);
assign direct_out_b1000003_c36_s2_use_e36_exclude_c36_s2 = (lreg_b1000003_c0_s6_6[capture_b3_c0_s6_row_read_e36_age36_r0] ? 31'd0 : lreg_b1000003_c35_s6_6);
wire [31:0] product_word_b3_c36_s11_use_e38_exclude_c36_s11 = ({{17{fu_c0_int_mul__w31__o47__s31__s16__VDSP2_0_y[46]}}, fu_c0_int_mul__w31__o47__s31__s16__VDSP2_0_y} >> 32);
wire [31:0] product_word_b3_c36_s12_use_e38_exclude_c36_s12 = ({{17{fu_c0_int_mul__w31__o47__s31__s16__VDSP2_1_y[46]}}, fu_c0_int_mul__w31__o47__s31__s16__VDSP2_1_y} >> 32);
wire [31:0] product_word_b3_c36_s13_use_e38_exclude_c36_s13 = ({{17{fu_c0_int_mul__w31__o47__s31__s16__VDSP2_2_y[46]}}, fu_c0_int_mul__w31__o47__s31__s16__VDSP2_2_y} >> 32);
wire [31:0] product_word_b3_c36_s14_use_e38_exclude_c36_s14 = ({{17{fu_c0_int_mul__w31__o47__s31__s16__VDSP2_3_y[46]}}, fu_c0_int_mul__w31__o47__s31__s16__VDSP2_3_y} >> 32);
wire [31:0] product_word_b3_c36_s15_use_e38_exclude_c36_s15 = ({{17{fu_c0_int_mul__w31__o47__s31__s16__VDSP2_4_y[46]}}, fu_c0_int_mul__w31__o47__s31__s16__VDSP2_4_y} >> 32);
wire [31:0] product_word_b3_c36_s16_use_e38_exclude_c36_s16 = ({{17{fu_c0_int_mul__w31__o47__s31__s16__VDSP2_5_y[46]}}, fu_c0_int_mul__w31__o47__s31__s16__VDSP2_5_y} >> 32);
wire [31:0] product_word_b3_c36_s17_use_e38_exclude_c36_s17 = ({{17{fu_c0_int_mul__w31__o47__s31__s16__VDSP2_6_y[46]}}, fu_c0_int_mul__w31__o47__s31__s16__VDSP2_6_y} >> 32);
wire [31:0] product_word_b3_c36_s18_use_e38_exclude_c36_s18 = ({{17{fu_c0_int_mul__w31__o47__s31__s16__VDSP2_7_y[46]}}, fu_c0_int_mul__w31__o47__s31__s16__VDSP2_7_y} >> 32);
assign direct_out_b1000003_c38_s1_use_e38_exclude_c38_s1 = (fu_c0_int_mul__w32__s31__u15__VDSP2_0_y >> 14);
assign direct_out_b1000003_c38_s9_use_e38_exclude_c38_s9 = (arch_r4103 ? direct_out_b1000003_c38_s6_use_e38_exclude_c38_s6 : 16'd0);
assign direct_out_b1000003_c38_s10_use_e38_exclude_c38_s10 = (arch_r4104 ? direct_out_b1000003_c38_s8_use_e38_exclude_c38_s8 : 32'd0);
wire [31:0] direct_out_b1000003_c38_s12_use_e38_exclude_c38_s12 = (fu_c0_int_mul__w32__s31__s16__VDSP2_0_y + pipeline_b3_v4117_g0_read_e38_w32s);
wire [31:0] direct_out_b1000003_c38_s13_use_e38_exclude_c38_s13 = (fu_c0_int_mul__w32__s31__s16__VDSP2_1_y + pipeline_b3_v4121_g0_read_e38_w32s);
wire [31:0] direct_out_b1000003_c38_s14_use_e38_exclude_c38_s14 = (fu_c0_int_mul__w32__s31__s16__VDSP2_2_y + pipeline_b3_v4115_g0_read_e38_w32s);
wire [31:0] direct_out_b1000003_c38_s15_use_e38_exclude_c38_s15 = (fu_c0_int_mul__w32__s31__s16__VDSP2_3_y + pipeline_b3_v4111_g0_read_e38_w32s);
assign direct_out_b1000003_c38_s16_use_e38_exclude_c38_s16 = (product_word_b3_c36_s11_use_e38_exclude_c36_s11 + pipeline_b3_v4118_g0_read_e38_w32s);
assign direct_out_b1000003_c38_s17_use_e38_exclude_c38_s17 = (pipeline_b3_v4120_g0_read_e38_w32s - product_word_b3_c36_s15_use_e38_exclude_c36_s15);
assign direct_out_b1000003_c38_s18_use_e38_exclude_c38_s18 = (product_word_b3_c36_s12_use_e38_exclude_c36_s12 + pipeline_b3_v4122_g0_read_e38_w32s);
assign direct_out_b1000003_c38_s19_use_e38_exclude_c38_s19 = (pipeline_b3_v4124_g0_read_e38_w32s - product_word_b3_c36_s16_use_e38_exclude_c36_s16);
assign direct_out_b1000003_c38_s20_use_e38_exclude_c38_s20 = (product_word_b3_c36_s13_use_e38_exclude_c36_s13 + pipeline_b3_v4116_g0_read_e38_w32s);
assign direct_out_b1000003_c38_s21_use_e38_exclude_c38_s21 = (pipeline_b3_v4114_g0_read_e38_w32s - product_word_b3_c36_s17_use_e38_exclude_c36_s17);
assign direct_out_b1000003_c38_s22_use_e38_exclude_c38_s22 = (product_word_b3_c36_s14_use_e38_exclude_c36_s14 + pipeline_b3_v4112_g0_read_e38_w32s);
assign direct_out_b1000003_c38_s23_use_e38_exclude_c38_s23 = (pipeline_b3_v4110_g0_read_e38_w32s - product_word_b3_c36_s18_use_e38_exclude_c36_s18);
assign direct_out_b1000003_c38_s24_use_e38_exclude_c38_s24 = ($unsigned(direct_out_b1000003_c38_s12_use_e38_exclude_c38_s12) < $unsigned(fu_c0_int_mul__w32__s31__s16__VDSP2_0_y));
assign direct_out_b1000003_c38_s25_use_e38_exclude_c38_s25 = ($unsigned(pipeline_b3_v4119_g0_read_e38_w32s) < $unsigned(fu_c0_int_mul__w32__s31__s16__VDSP2_4_y));
assign direct_out_b1000003_c38_s26_use_e38_exclude_c38_s26 = ($unsigned(direct_out_b1000003_c38_s13_use_e38_exclude_c38_s13) < $unsigned(fu_c0_int_mul__w32__s31__s16__VDSP2_1_y));
assign direct_out_b1000003_c38_s27_use_e38_exclude_c38_s27 = ($unsigned(pipeline_b3_v4123_g0_read_e38_w32s) < $unsigned(fu_c0_int_mul__w32__s31__s16__VDSP2_5_y));
assign direct_out_b1000003_c38_s28_use_e38_exclude_c38_s28 = ($unsigned(direct_out_b1000003_c38_s14_use_e38_exclude_c38_s14) < $unsigned(fu_c0_int_mul__w32__s31__s16__VDSP2_2_y));
assign direct_out_b1000003_c38_s29_use_e38_exclude_c38_s29 = ($unsigned(pipeline_b3_v4113_g0_read_e38_w32s) < $unsigned(fu_c0_int_mul__w32__s31__s16__VDSP2_6_y));
assign direct_out_b1000003_c38_s30_use_e38_exclude_c38_s30 = ($unsigned(direct_out_b1000003_c38_s15_use_e38_exclude_c38_s15) < $unsigned(fu_c0_int_mul__w32__s31__s16__VDSP2_3_y));
assign direct_out_b1000003_c38_s31_use_e38_exclude_c38_s31 = ($unsigned(pipeline_b3_v4109_g0_read_e38_w32s) < $unsigned(fu_c0_int_mul__w32__s31__s16__VDSP2_7_y));
wire [31:0] direct_out_b1000003_c38_s34_use_e38_exclude_c38_s34 = (pipeline_b3_v4119_g0_read_e38_w32s - fu_c0_int_mul__w32__s31__s16__VDSP2_4_y);
wire [31:0] direct_out_b1000003_c38_s37_use_e38_exclude_c38_s37 = (pipeline_b3_v4123_g0_read_e38_w32s - fu_c0_int_mul__w32__s31__s16__VDSP2_5_y);
wire [31:0] direct_out_b1000003_c38_s40_use_e38_exclude_c38_s40 = (pipeline_b3_v4113_g0_read_e38_w32s - fu_c0_int_mul__w32__s31__s16__VDSP2_6_y);
wire [31:0] direct_out_b1000003_c38_s43_use_e38_exclude_c38_s43 = (pipeline_b3_v4109_g0_read_e38_w32s - fu_c0_int_mul__w32__s31__s16__VDSP2_7_y);
wire [31:0] direct_out_b1000005_c0_s0_use_e0_exclude_c0_s0 = {{28{1'b0}}, arch_r4176};
wire [1:0] input_home_p0_next = ((input_home_p0_count - {{1{1'b0}}, input_home_p0_pop}) + {{1{1'b0}}, endpoint0_handshake});
assign stream_capture_b3_c0_p1_take_r0 = (endpoint1_handshake & (!input_capture_p1_owner_q));
assign stream_payload_b5_c0_p3_r0_f0 = arch_r4166;
assign stream_payload_b5_c1_p3_r0_f0 = arch_r4167;
assign stream_payload_b5_c2_p3_r0_f0 = arch_r4164;
assign stream_payload_b5_c3_p3_r0_f0 = arch_r4165;
assign stream_payload_b5_c4_p3_r0_f0 = arch_r4162;
assign stream_payload_b5_c5_p3_r0_f0 = arch_r4163;
assign stream_payload_b5_c6_p3_r0_f0 = arch_r4160;
assign stream_payload_b5_c7_p3_r0_f0 = arch_r4161;
assign stream_payload_b5_c8_p3_r0_f0 = arch_r4168;
assign stream_payload_b5_c9_p3_r0_f0 = arch_r4169;
assign stream_payload_b5_c10_p3_r0_f0 = arch_r4170;
assign stream_payload_b5_c11_p3_r0_f0 = arch_r4171;
assign stream_payload_b5_c12_p3_r0_f0 = arch_r4172;
assign stream_payload_b5_c13_p3_r0_f0 = arch_r4173;
assign stream_payload_b5_c14_p3_r0_f0 = arch_r4174;
assign stream_payload_b5_c15_p3_r0_f0 = arch_r4175;
assign stream_payload_b5_c16_p3_r0_f0 = lreg_b1000005_c0_s0_0;
assign fu_c0_int_mul__w31__o46__s31__u15__VDSP2_0_p0_arm0 = lreg_b1000003_c35_s6_6;
assign fu_c0_int_mul__w31__o46__s31__u15__VDSP2_0_p1_arm0 = arch_r4105;
assign fu_c0_int_mul__w31__o47__s31__s16__VDSP2_0_p1_arm0 = lreg_b1000003_c1_s21_21[capture_b3_c1_s21_row_read_e36_age35_r0];
assign fu_c0_int_mul__w31__o47__s31__s16__VDSP2_1_p1_arm0 = lreg_b1000003_c1_s22_22[capture_b3_c1_s22_row_read_e36_age35_r0];
assign fu_c0_int_mul__w31__o47__s31__s16__VDSP2_2_p1_arm0 = lreg_b1000003_c1_s24_24[capture_b3_c1_s24_row_read_e36_age35_r0];
assign fu_c0_int_mul__w31__o47__s31__s16__VDSP2_3_p1_arm0 = lreg_b1000003_c1_s25_25[capture_b3_c1_s25_row_read_e36_age35_r0];
assign fu_c0_int_mul__w31__o47__s31__s16__VDSP2_4_p0_arm0 = lreg_b1000003_c35_s12_12;
assign fu_c0_int_mul__w31__o47__s31__s16__VDSP2_4_p1_arm0 = lreg_b1000003_c1_s21_21[capture_b3_c1_s21_row_read_e36_age35_r0];
assign fu_c0_int_mul__w31__o47__s31__s16__VDSP2_5_p0_arm0 = lreg_b1000003_c35_s12_12;
assign fu_c0_int_mul__w31__o47__s31__s16__VDSP2_5_p1_arm0 = lreg_b1000003_c1_s22_22[capture_b3_c1_s22_row_read_e36_age35_r0];
assign fu_c0_int_mul__w31__o47__s31__s16__VDSP2_6_p0_arm0 = lreg_b1000003_c35_s12_12;
assign fu_c0_int_mul__w31__o47__s31__s16__VDSP2_6_p1_arm0 = lreg_b1000003_c1_s24_24[capture_b3_c1_s24_row_read_e36_age35_r0];
assign fu_c0_int_mul__w31__o47__s31__s16__VDSP2_7_p0_arm0 = lreg_b1000003_c35_s12_12;
assign fu_c0_int_mul__w31__o47__s31__s16__VDSP2_7_p1_arm0 = lreg_b1000003_c1_s25_25[capture_b3_c1_s25_row_read_e36_age35_r0];
assign fu_c0_int_mul__w32__s31__s16__VDSP2_0_p1_arm0 = lreg_b1000003_c1_s21_21[capture_b3_c1_s21_row_read_e36_age35_r0];
assign fu_c0_int_mul__w32__s31__s16__VDSP2_1_p1_arm0 = lreg_b1000003_c1_s22_22[capture_b3_c1_s22_row_read_e36_age35_r0];
assign fu_c0_int_mul__w32__s31__s16__VDSP2_2_p1_arm0 = lreg_b1000003_c1_s24_24[capture_b3_c1_s24_row_read_e36_age35_r0];
assign fu_c0_int_mul__w32__s31__s16__VDSP2_3_p1_arm0 = lreg_b1000003_c1_s25_25[capture_b3_c1_s25_row_read_e36_age35_r0];
assign fu_c0_int_mul__w32__s31__s16__VDSP2_4_p0_arm0 = lreg_b1000003_c35_s12_12;
assign fu_c0_int_mul__w32__s31__s16__VDSP2_4_p1_arm0 = lreg_b1000003_c1_s21_21[capture_b3_c1_s21_row_read_e36_age35_r0];
assign fu_c0_int_mul__w32__s31__s16__VDSP2_5_p0_arm0 = lreg_b1000003_c35_s12_12;
assign fu_c0_int_mul__w32__s31__s16__VDSP2_5_p1_arm0 = lreg_b1000003_c1_s22_22[capture_b3_c1_s22_row_read_e36_age35_r0];
assign fu_c0_int_mul__w32__s31__s16__VDSP2_6_p0_arm0 = lreg_b1000003_c35_s12_12;
assign fu_c0_int_mul__w32__s31__s16__VDSP2_6_p1_arm0 = lreg_b1000003_c1_s24_24[capture_b3_c1_s24_row_read_e36_age35_r0];
assign fu_c0_int_mul__w32__s31__s16__VDSP2_7_p0_arm0 = lreg_b1000003_c35_s12_12;
assign fu_c0_int_mul__w32__s31__s16__VDSP2_7_p1_arm0 = lreg_b1000003_c1_s25_25[capture_b3_c1_s25_row_read_e36_age35_r0];
assign fu_c0_int_mul__w32__s31__u15__VDSP2_0_p0_arm0 = lreg_b1000003_c35_s6_6;
assign fu_c0_int_mul__w32__s31__u15__VDSP2_0_p1_arm0 = arch_r4105;
always @(posedge clk) begin
    if (!rst_n) blk1000003_admission_first_q <= 1'd1;
    else blk1000003_admission_first_q <= (blk1000003_r0_admit ? blk1000003_admission_last_token : blk1000003_admission_first_q);
    if (!rst_n) blk1000003_token_first_s0 <= 1'd0;
    else blk1000003_token_first_s0 <= blk1000003_admission_first;
    if (!rst_n) blk1000003_token_first_s1 <= 1'd0;
    else blk1000003_token_first_s1 <= blk1000003_token_first_s0;
    if (!rst_n) blk1000003_token_first_s2 <= 1'd0;
    else blk1000003_token_first_s2 <= blk1000003_token_first_s1;
    if (!rst_n) blk1000003_token_first_s3 <= 1'd0;
    else blk1000003_token_first_s3 <= blk1000003_token_first_s2;
    if (!rst_n) blk1000003_token_first_s4 <= 1'd0;
    else blk1000003_token_first_s4 <= blk1000003_token_first_s3;
    if (!rst_n) blk1000003_token_first_s5 <= 1'd0;
    else blk1000003_token_first_s5 <= blk1000003_token_first_s4;
    if (!rst_n) blk1000003_token_first_s6 <= 1'd0;
    else blk1000003_token_first_s6 <= blk1000003_token_first_s5;
    if (!rst_n) blk1000003_token_first_s7 <= 1'd0;
    else blk1000003_token_first_s7 <= blk1000003_token_first_s6;
    if (!rst_n) blk1000003_token_first_s8 <= 1'd0;
    else blk1000003_token_first_s8 <= blk1000003_token_first_s7;
    if (!rst_n) blk1000003_token_first_s9 <= 1'd0;
    else blk1000003_token_first_s9 <= blk1000003_token_first_s8;
    if (!rst_n) blk1000003_token_first_s10 <= 1'd0;
    else blk1000003_token_first_s10 <= blk1000003_token_first_s9;
    if (!rst_n) blk1000003_token_first_s11 <= 1'd0;
    else blk1000003_token_first_s11 <= blk1000003_token_first_s10;
    if (!rst_n) blk1000003_token_first_s12 <= 1'd0;
    else blk1000003_token_first_s12 <= blk1000003_token_first_s11;
    if (!rst_n) blk1000003_token_first_s13 <= 1'd0;
    else blk1000003_token_first_s13 <= blk1000003_token_first_s12;
    if (!rst_n) blk1000003_token_first_s14 <= 1'd0;
    else blk1000003_token_first_s14 <= blk1000003_token_first_s13;
    if (!rst_n) blk1000003_token_first_s15 <= 1'd0;
    else blk1000003_token_first_s15 <= blk1000003_token_first_s14;
    if (!rst_n) blk1000003_token_first_s16 <= 1'd0;
    else blk1000003_token_first_s16 <= blk1000003_token_first_s15;
    if (!rst_n) blk1000003_token_first_s17 <= 1'd0;
    else blk1000003_token_first_s17 <= blk1000003_token_first_s16;
    if (!rst_n) blk1000003_token_first_s18 <= 1'd0;
    else blk1000003_token_first_s18 <= blk1000003_token_first_s17;
    if (!rst_n) blk1000003_token_first_s19 <= 1'd0;
    else blk1000003_token_first_s19 <= blk1000003_token_first_s18;
    if (!rst_n) blk1000003_token_first_s20 <= 1'd0;
    else blk1000003_token_first_s20 <= blk1000003_token_first_s19;
    if (!rst_n) blk1000003_token_first_s21 <= 1'd0;
    else blk1000003_token_first_s21 <= blk1000003_token_first_s20;
    if (!rst_n) blk1000003_token_first_s22 <= 1'd0;
    else blk1000003_token_first_s22 <= blk1000003_token_first_s21;
    if (!rst_n) blk1000003_token_first_s23 <= 1'd0;
    else blk1000003_token_first_s23 <= blk1000003_token_first_s22;
    if (!rst_n) blk1000003_token_first_s24 <= 1'd0;
    else blk1000003_token_first_s24 <= blk1000003_token_first_s23;
    if (!rst_n) blk1000003_token_first_s25 <= 1'd0;
    else blk1000003_token_first_s25 <= blk1000003_token_first_s24;
    if (!rst_n) blk1000003_token_first_s26 <= 1'd0;
    else blk1000003_token_first_s26 <= blk1000003_token_first_s25;
    if (!rst_n) blk1000003_token_first_s27 <= 1'd0;
    else blk1000003_token_first_s27 <= blk1000003_token_first_s26;
    if (!rst_n) blk1000003_token_first_s28 <= 1'd0;
    else blk1000003_token_first_s28 <= blk1000003_token_first_s27;
    if (!rst_n) blk1000003_token_first_s29 <= 1'd0;
    else blk1000003_token_first_s29 <= blk1000003_token_first_s28;
    if (!rst_n) blk1000003_token_first_s30 <= 1'd0;
    else blk1000003_token_first_s30 <= blk1000003_token_first_s29;
    if (!rst_n) blk1000003_token_first_s31 <= 1'd0;
    else blk1000003_token_first_s31 <= blk1000003_token_first_s30;
    if (!rst_n) blk1000003_token_first_s32 <= 1'd0;
    else blk1000003_token_first_s32 <= blk1000003_token_first_s31;
    if (!rst_n) blk1000003_token_first_s33 <= 1'd0;
    else blk1000003_token_first_s33 <= blk1000003_token_first_s32;
    if (!rst_n) blk1000003_token_first_s34 <= 1'd0;
    else blk1000003_token_first_s34 <= blk1000003_token_first_s33;
    if (!rst_n) blk1000003_token_first_s35 <= 1'd0;
    else blk1000003_token_first_s35 <= blk1000003_token_first_s34;
    if (!rst_n) blk1000003_token_first_s36 <= 1'd0;
    else blk1000003_token_first_s36 <= blk1000003_token_first_s35;
    if (!rst_n) blk1000003_token_first_s37 <= 1'd0;
    else blk1000003_token_first_s37 <= blk1000003_token_first_s36;
    if (!rst_n) blk1000003_token_first_s38 <= 1'd0;
    else blk1000003_token_first_s38 <= blk1000003_token_first_s37;
    if (!rst_n) blk1000003_token_first_s39 <= 1'd0;
    else blk1000003_token_first_s39 <= blk1000003_token_first_s38;
    if (!rst_n) blk1000003_token_last_token_s0 <= 1'd0;
    else blk1000003_token_last_token_s0 <= blk1000003_admission_last_token;
    if (!rst_n) blk1000003_token_last_token_s1 <= 1'd0;
    else blk1000003_token_last_token_s1 <= blk1000003_token_last_token_s0;
    if (!rst_n) blk1000003_token_last_token_s2 <= 1'd0;
    else blk1000003_token_last_token_s2 <= blk1000003_token_last_token_s1;
    if (!rst_n) blk1000003_token_last_token_s3 <= 1'd0;
    else blk1000003_token_last_token_s3 <= blk1000003_token_last_token_s2;
    if (!rst_n) blk1000003_token_last_token_s4 <= 1'd0;
    else blk1000003_token_last_token_s4 <= blk1000003_token_last_token_s3;
    if (!rst_n) blk1000003_token_last_token_s5 <= 1'd0;
    else blk1000003_token_last_token_s5 <= blk1000003_token_last_token_s4;
    if (!rst_n) blk1000003_token_last_token_s6 <= 1'd0;
    else blk1000003_token_last_token_s6 <= blk1000003_token_last_token_s5;
    if (!rst_n) blk1000003_token_last_token_s7 <= 1'd0;
    else blk1000003_token_last_token_s7 <= blk1000003_token_last_token_s6;
    if (!rst_n) blk1000003_token_last_token_s8 <= 1'd0;
    else blk1000003_token_last_token_s8 <= blk1000003_token_last_token_s7;
    if (!rst_n) blk1000003_token_last_token_s9 <= 1'd0;
    else blk1000003_token_last_token_s9 <= blk1000003_token_last_token_s8;
    if (!rst_n) blk1000003_token_last_token_s10 <= 1'd0;
    else blk1000003_token_last_token_s10 <= blk1000003_token_last_token_s9;
    if (!rst_n) blk1000003_token_last_token_s11 <= 1'd0;
    else blk1000003_token_last_token_s11 <= blk1000003_token_last_token_s10;
    if (!rst_n) blk1000003_token_last_token_s12 <= 1'd0;
    else blk1000003_token_last_token_s12 <= blk1000003_token_last_token_s11;
    if (!rst_n) blk1000003_token_last_token_s13 <= 1'd0;
    else blk1000003_token_last_token_s13 <= blk1000003_token_last_token_s12;
    if (!rst_n) blk1000003_token_last_token_s14 <= 1'd0;
    else blk1000003_token_last_token_s14 <= blk1000003_token_last_token_s13;
    if (!rst_n) blk1000003_token_last_token_s15 <= 1'd0;
    else blk1000003_token_last_token_s15 <= blk1000003_token_last_token_s14;
    if (!rst_n) blk1000003_token_last_token_s16 <= 1'd0;
    else blk1000003_token_last_token_s16 <= blk1000003_token_last_token_s15;
    if (!rst_n) blk1000003_token_last_token_s17 <= 1'd0;
    else blk1000003_token_last_token_s17 <= blk1000003_token_last_token_s16;
    if (!rst_n) blk1000003_token_last_token_s18 <= 1'd0;
    else blk1000003_token_last_token_s18 <= blk1000003_token_last_token_s17;
    if (!rst_n) blk1000003_token_last_token_s19 <= 1'd0;
    else blk1000003_token_last_token_s19 <= blk1000003_token_last_token_s18;
    if (!rst_n) blk1000003_token_last_token_s20 <= 1'd0;
    else blk1000003_token_last_token_s20 <= blk1000003_token_last_token_s19;
    if (!rst_n) blk1000003_token_last_token_s21 <= 1'd0;
    else blk1000003_token_last_token_s21 <= blk1000003_token_last_token_s20;
    if (!rst_n) blk1000003_token_last_token_s22 <= 1'd0;
    else blk1000003_token_last_token_s22 <= blk1000003_token_last_token_s21;
    if (!rst_n) blk1000003_token_last_token_s23 <= 1'd0;
    else blk1000003_token_last_token_s23 <= blk1000003_token_last_token_s22;
    if (!rst_n) blk1000003_token_last_token_s24 <= 1'd0;
    else blk1000003_token_last_token_s24 <= blk1000003_token_last_token_s23;
    if (!rst_n) blk1000003_token_last_token_s25 <= 1'd0;
    else blk1000003_token_last_token_s25 <= blk1000003_token_last_token_s24;
    if (!rst_n) blk1000003_token_last_token_s26 <= 1'd0;
    else blk1000003_token_last_token_s26 <= blk1000003_token_last_token_s25;
    if (!rst_n) blk1000003_token_last_token_s27 <= 1'd0;
    else blk1000003_token_last_token_s27 <= blk1000003_token_last_token_s26;
    if (!rst_n) blk1000003_token_last_token_s28 <= 1'd0;
    else blk1000003_token_last_token_s28 <= blk1000003_token_last_token_s27;
    if (!rst_n) blk1000003_token_last_token_s29 <= 1'd0;
    else blk1000003_token_last_token_s29 <= blk1000003_token_last_token_s28;
    if (!rst_n) blk1000003_token_last_token_s30 <= 1'd0;
    else blk1000003_token_last_token_s30 <= blk1000003_token_last_token_s29;
    if (!rst_n) blk1000003_token_last_token_s31 <= 1'd0;
    else blk1000003_token_last_token_s31 <= blk1000003_token_last_token_s30;
    if (!rst_n) blk1000003_token_last_token_s32 <= 1'd0;
    else blk1000003_token_last_token_s32 <= blk1000003_token_last_token_s31;
    if (!rst_n) blk1000003_token_last_token_s33 <= 1'd0;
    else blk1000003_token_last_token_s33 <= blk1000003_token_last_token_s32;
    if (!rst_n) blk1000003_token_last_token_s34 <= 1'd0;
    else blk1000003_token_last_token_s34 <= blk1000003_token_last_token_s33;
    if (!rst_n) blk1000003_token_last_token_s35 <= 1'd0;
    else blk1000003_token_last_token_s35 <= blk1000003_token_last_token_s34;
    if (!rst_n) blk1000003_token_last_token_s36 <= 1'd0;
    else blk1000003_token_last_token_s36 <= blk1000003_token_last_token_s35;
    if (!rst_n) blk1000003_token_last_token_s37 <= 1'd0;
    else blk1000003_token_last_token_s37 <= blk1000003_token_last_token_s36;
    if (!rst_n) blk1000003_token_last_token_s38 <= 1'd0;
    else blk1000003_token_last_token_s38 <= blk1000003_token_last_token_s37;
    if (!rst_n) blk1000003_token_last_token_s39 <= 1'd0;
    else blk1000003_token_last_token_s39 <= blk1000003_token_last_token_s38;
    if (!rst_n) blk1000003_r0_pending_q <= 1'd1;
    else blk1000003_r0_pending_q <= (blk1000003_r0_reset ? 1'd1 : (blk1000003_r0_pending_q & (!(blk1000003_r0_admit & blk1000003_admission_last_use_e0))));
    pipeline_b3_v4106_g1_q <= (blk1000003_r0_c1_selected ? pipeline_b3_v4106_g0_q : pipeline_b3_v4106_g1_q);
    pipeline_b3_v4106_g2_q <= (blk1000003_r0_c2_selected ? pipeline_b3_v4106_g1_q : pipeline_b3_v4106_g2_q);
    pipeline_b3_v4106_g3_q <= (blk1000003_r0_c3_selected ? pipeline_b3_v4106_g2_q : pipeline_b3_v4106_g3_q);
    pipeline_b3_v4106_g4_q <= (blk1000003_r0_c4_selected ? pipeline_b3_v4106_g3_q : pipeline_b3_v4106_g4_q);
    pipeline_b3_v4106_g5_q <= (blk1000003_r0_c5_selected ? pipeline_b3_v4106_g4_q : pipeline_b3_v4106_g5_q);
    pipeline_b3_v4106_g6_q <= (blk1000003_r0_c6_selected ? pipeline_b3_v4106_g5_q : pipeline_b3_v4106_g6_q);
    pipeline_b3_v4106_g7_q <= (blk1000003_r0_c7_selected ? pipeline_b3_v4106_g6_q : pipeline_b3_v4106_g7_q);
    pipeline_b3_v4106_g8_q <= (blk1000003_r0_c8_selected ? pipeline_b3_v4106_g7_q : pipeline_b3_v4106_g8_q);
    pipeline_b3_v4106_g9_q <= (blk1000003_r0_c9_selected ? pipeline_b3_v4106_g8_q : pipeline_b3_v4106_g9_q);
    pipeline_b3_v4106_g10_q <= (blk1000003_r0_c10_selected ? pipeline_b3_v4106_g9_q : pipeline_b3_v4106_g10_q);
    pipeline_b3_v4106_g11_q <= (blk1000003_r0_c11_selected ? pipeline_b3_v4106_g10_q : pipeline_b3_v4106_g11_q);
    pipeline_b3_v4106_g12_q <= (blk1000003_r0_c12_selected ? pipeline_b3_v4106_g11_q : pipeline_b3_v4106_g12_q);
    pipeline_b3_v4106_g13_q <= (blk1000003_r0_c13_selected ? pipeline_b3_v4106_g12_q : pipeline_b3_v4106_g13_q);
    pipeline_b3_v4106_g14_q <= (blk1000003_r0_c14_selected ? pipeline_b3_v4106_g13_q : pipeline_b3_v4106_g14_q);
    pipeline_b3_v4106_g15_q <= (blk1000003_r0_c15_selected ? pipeline_b3_v4106_g14_q : pipeline_b3_v4106_g15_q);
    pipeline_b3_v4106_g16_q <= (blk1000003_r0_c16_selected ? pipeline_b3_v4106_g15_q : pipeline_b3_v4106_g16_q);
    pipeline_b3_v4106_g17_q <= (blk1000003_r0_c17_selected ? pipeline_b3_v4106_g16_q : pipeline_b3_v4106_g17_q);
    pipeline_b3_v4106_g18_q <= (blk1000003_r0_c18_selected ? pipeline_b3_v4106_g17_q : pipeline_b3_v4106_g18_q);
    pipeline_b3_v4106_g19_q <= (blk1000003_r0_c19_selected ? pipeline_b3_v4106_g18_q : pipeline_b3_v4106_g19_q);
    pipeline_b3_v4106_g20_q <= (blk1000003_r0_c20_selected ? pipeline_b3_v4106_g19_q : pipeline_b3_v4106_g20_q);
    pipeline_b3_v4106_g21_q <= (blk1000003_r0_c21_selected ? pipeline_b3_v4106_g20_q : pipeline_b3_v4106_g21_q);
    pipeline_b3_v4106_g22_q <= (blk1000003_r0_c22_selected ? pipeline_b3_v4106_g21_q : pipeline_b3_v4106_g22_q);
    pipeline_b3_v4106_g23_q <= (blk1000003_r0_c23_selected ? pipeline_b3_v4106_g22_q : pipeline_b3_v4106_g23_q);
    pipeline_b3_v4106_g24_q <= (blk1000003_r0_c24_selected ? pipeline_b3_v4106_g23_q : pipeline_b3_v4106_g24_q);
    pipeline_b3_v4106_g25_q <= (blk1000003_r0_c25_selected ? pipeline_b3_v4106_g24_q : pipeline_b3_v4106_g25_q);
    pipeline_b3_v4106_g26_q <= (blk1000003_r0_c26_selected ? pipeline_b3_v4106_g25_q : pipeline_b3_v4106_g26_q);
    pipeline_b3_v4106_g27_q <= (blk1000003_r0_c27_selected ? pipeline_b3_v4106_g26_q : pipeline_b3_v4106_g27_q);
    pipeline_b3_v4106_g28_q <= (blk1000003_r0_c28_selected ? pipeline_b3_v4106_g27_q : pipeline_b3_v4106_g28_q);
    pipeline_b3_v4106_g29_q <= (blk1000003_r0_c29_selected ? pipeline_b3_v4106_g28_q : pipeline_b3_v4106_g29_q);
    pipeline_b3_v4106_g30_q <= (blk1000003_r0_c30_selected ? pipeline_b3_v4106_g29_q : pipeline_b3_v4106_g30_q);
    pipeline_b3_v4106_g31_q <= (blk1000003_r0_c31_selected ? pipeline_b3_v4106_g30_q : pipeline_b3_v4106_g31_q);
    pipeline_b3_v4106_g32_q <= (blk1000003_r0_c32_selected ? pipeline_b3_v4106_g31_q : pipeline_b3_v4106_g32_q);
    pipeline_b3_v4106_g33_q <= (blk1000003_r0_c33_selected ? pipeline_b3_v4106_g32_q : pipeline_b3_v4106_g33_q);
    pipeline_b3_v4106_g34_q <= (blk1000003_r0_c34_selected ? pipeline_b3_v4106_g33_q : pipeline_b3_v4106_g34_q);
    pipeline_b3_v4106_g35_q <= (blk1000003_r0_c35_selected ? pipeline_b3_v4106_g34_q : pipeline_b3_v4106_g35_q);
    if (!rst_n) launch_seen_q <= 1'd0;
    else launch_seen_q <= (launch_seen_q | control_pin_launch_level);
    if (!rst_n) blk1000001_r0_token_q <= 1'd0;
    else blk1000001_r0_token_q <= ((blk1000005_r0_c16_commit | (blk1000001_r0_token_q & (!(blk1000001_r0_take_0 | blk1000001_r0_take_1)))) | (control_pin_launch_level & (!launch_seen_q)));
    if (!rst_n) blk1000002_r0_token_q <= 1'd0;
    else blk1000002_r0_token_q <= (blk1000001_r0_take_1 | (blk1000002_r0_token_q & (!blk1000002_r0_live)));
    if (!rst_n) blk1000003_r0_token_q <= 1'd0;
    else blk1000003_r0_token_q <= (blk1000002_r0_live | (blk1000003_r0_token_q & (!blk1000003_r0_take_0)));
    if (!rst_n) blk1000003_valid_q <= 40'd0;
    else blk1000003_valid_q <= blk1000003_valid_next_use_e0;
    if (!rst_n) blk1000003_admission_index_q <= 25'd0;
    else blk1000003_admission_index_q <= (blk1000003_r0_admit ? blk1000003_admission_next_use_e0 : blk1000003_admission_index_q);
    if (!rst_n) blk1000003_admission_started_q <= 1'd0;
    else blk1000003_admission_started_q <= (blk1000003_r0_admit ? (!blk1000003_admission_last_use_e0) : blk1000003_admission_started_q);
    if (!rst_n) blk1000004_r0_token_q <= 1'd0;
    else blk1000004_r0_token_q <= (blk1000003_r0_take_0 | (blk1000004_r0_token_q & (!blk1000004_r0_live)));
    if (!rst_n) blk1000005_r0_token_q <= 1'd0;
    else blk1000005_r0_token_q <= ((blk1000001_r0_take_0 | blk1000004_r0_live) | (blk1000005_r0_token_q & (!blk1000005_r0_c16_commit)));
    if (!rst_n) input_home_p0_count <= 2'd0;
    else input_home_p0_count <= ((input_home_p0_count - {{1{1'b0}}, input_home_p0_pop}) + {{1{1'b0}}, endpoint0_handshake});
    input_home_p0_f0_r0 <= ((endpoint0_handshake & (!(|input_home_p0_remaining))) ? stream_pin_endpoint0_ingress0 : (input_home_p0_pop ? input_home_p0_f0_r1 : input_home_p0_f0_r0));
    input_home_p0_f0_r1 <= ((endpoint0_handshake & ($unsigned(input_home_p0_remaining) == $unsigned(2'd1))) ? stream_pin_endpoint0_ingress0 : input_home_p0_f0_r1);
    input_home_p0_f1_r0 <= ((endpoint0_handshake & (!(|input_home_p0_remaining))) ? stream_pin_endpoint0_ingress1 : (input_home_p0_pop ? input_home_p0_f1_r1 : input_home_p0_f1_r0));
    input_home_p0_f1_r1 <= ((endpoint0_handshake & ($unsigned(input_home_p0_remaining) == $unsigned(2'd1))) ? stream_pin_endpoint0_ingress1 : input_home_p0_f1_r1);
    if (!rst_n) endpoint0_ready_q <= 1'd0;
    else endpoint0_ready_q <= ($unsigned(input_home_p0_next) < $unsigned(2'd2));
    if (!rst_n) stream_capture_b3_c0_p1_full_r0 <= 1'd0;
    else stream_capture_b3_c0_p1_full_r0 <= ((stream_capture_b3_c0_p1_full_r0 | stream_capture_b3_c0_p1_take_r0) & (!blk1000003_r0_admit));
    if (!rst_n) input_capture_p1_owner_q <= 1'd0;
    else input_capture_p1_owner_q <= input_capture_p1_next_owner;
    if (!rst_n) endpoint1_ready_q <= 1'd0;
    else endpoint1_ready_q <= ((blk1000003_r0_preparation_next & stream_pin_endpoint2_available_next) & (!((stream_capture_b3_c0_p1_full_r0 | stream_capture_b3_c0_p1_take_r0) & (!blk1000003_r0_admit))));
    if (!rst_n) stream_reserved_p2 <= 6'd0;
    else stream_reserved_p2 <= stream_reserved_p2_next;
    if (!rst_n) scalar_stage_r0 <= 5'd0;
    else scalar_stage_r0 <= ((blk1000001_r0_reset | blk1000005_r0_reset) ? 5'd0 : (((blk1000001_r0_live & (blk1000001_r0_step & (!blk1000001_r0_c1_active))) | (blk1000005_r0_live & (blk1000005_r0_step & (!blk1000005_r0_c16_active)))) ? (scalar_stage_r0 + 5'd1) : scalar_stage_r0));
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_next_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_next_q <= (capture_b3_c0_s1_enable_source_issue ? (($unsigned(capture_b3_c0_s1_enable_source_r0_next_q) == $unsigned(5'd29)) ? 5'd0 : (capture_b3_c0_s1_enable_source_r0_next_q + 5'd1)) : capture_b3_c0_s1_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age0_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age0_q <= capture_b3_c0_s1_enable_source_r0_next;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age1_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age1_q <= capture_b3_c0_s1_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age2_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age2_q <= capture_b3_c0_s1_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age3_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age3_q <= capture_b3_c0_s1_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age4_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age4_q <= capture_b3_c0_s1_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age5_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age5_q <= capture_b3_c0_s1_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age6_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age6_q <= capture_b3_c0_s1_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age7_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age7_q <= capture_b3_c0_s1_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age8_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age8_q <= capture_b3_c0_s1_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age9_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age9_q <= capture_b3_c0_s1_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age10_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age10_q <= capture_b3_c0_s1_enable_source_r0_age9_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age11_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age11_q <= capture_b3_c0_s1_enable_source_r0_age10_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age12_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age12_q <= capture_b3_c0_s1_enable_source_r0_age11_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age13_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age13_q <= capture_b3_c0_s1_enable_source_r0_age12_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age14_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age14_q <= capture_b3_c0_s1_enable_source_r0_age13_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age15_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age15_q <= capture_b3_c0_s1_enable_source_r0_age14_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age16_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age16_q <= capture_b3_c0_s1_enable_source_r0_age15_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age17_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age17_q <= capture_b3_c0_s1_enable_source_r0_age16_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age18_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age18_q <= capture_b3_c0_s1_enable_source_r0_age17_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age19_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age19_q <= capture_b3_c0_s1_enable_source_r0_age18_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age20_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age20_q <= capture_b3_c0_s1_enable_source_r0_age19_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age21_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age21_q <= capture_b3_c0_s1_enable_source_r0_age20_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age22_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age22_q <= capture_b3_c0_s1_enable_source_r0_age21_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age23_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age23_q <= capture_b3_c0_s1_enable_source_r0_age22_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age24_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age24_q <= capture_b3_c0_s1_enable_source_r0_age23_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age25_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age25_q <= capture_b3_c0_s1_enable_source_r0_age24_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age26_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age26_q <= capture_b3_c0_s1_enable_source_r0_age25_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age27_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age27_q <= capture_b3_c0_s1_enable_source_r0_age26_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age28_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age28_q <= capture_b3_c0_s1_enable_source_r0_age27_q;
    if (!rst_n) capture_b3_c0_s1_enable_source_r0_age29_q <= 5'd0;
    else capture_b3_c0_s1_enable_source_r0_age29_q <= capture_b3_c0_s1_enable_source_r0_age28_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_next_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_next_q <= (capture_b3_c0_s2_enable_source_issue ? (($unsigned(capture_b3_c0_s2_enable_source_r0_next_q) == $unsigned(5'd29)) ? 5'd0 : (capture_b3_c0_s2_enable_source_r0_next_q + 5'd1)) : capture_b3_c0_s2_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age0_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age0_q <= capture_b3_c0_s2_enable_source_r0_next;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age1_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age1_q <= capture_b3_c0_s2_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age2_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age2_q <= capture_b3_c0_s2_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age3_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age3_q <= capture_b3_c0_s2_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age4_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age4_q <= capture_b3_c0_s2_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age5_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age5_q <= capture_b3_c0_s2_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age6_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age6_q <= capture_b3_c0_s2_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age7_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age7_q <= capture_b3_c0_s2_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age8_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age8_q <= capture_b3_c0_s2_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age9_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age9_q <= capture_b3_c0_s2_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age10_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age10_q <= capture_b3_c0_s2_enable_source_r0_age9_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age11_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age11_q <= capture_b3_c0_s2_enable_source_r0_age10_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age12_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age12_q <= capture_b3_c0_s2_enable_source_r0_age11_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age13_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age13_q <= capture_b3_c0_s2_enable_source_r0_age12_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age14_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age14_q <= capture_b3_c0_s2_enable_source_r0_age13_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age15_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age15_q <= capture_b3_c0_s2_enable_source_r0_age14_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age16_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age16_q <= capture_b3_c0_s2_enable_source_r0_age15_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age17_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age17_q <= capture_b3_c0_s2_enable_source_r0_age16_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age18_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age18_q <= capture_b3_c0_s2_enable_source_r0_age17_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age19_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age19_q <= capture_b3_c0_s2_enable_source_r0_age18_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age20_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age20_q <= capture_b3_c0_s2_enable_source_r0_age19_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age21_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age21_q <= capture_b3_c0_s2_enable_source_r0_age20_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age22_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age22_q <= capture_b3_c0_s2_enable_source_r0_age21_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age23_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age23_q <= capture_b3_c0_s2_enable_source_r0_age22_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age24_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age24_q <= capture_b3_c0_s2_enable_source_r0_age23_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age25_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age25_q <= capture_b3_c0_s2_enable_source_r0_age24_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age26_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age26_q <= capture_b3_c0_s2_enable_source_r0_age25_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age27_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age27_q <= capture_b3_c0_s2_enable_source_r0_age26_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age28_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age28_q <= capture_b3_c0_s2_enable_source_r0_age27_q;
    if (!rst_n) capture_b3_c0_s2_enable_source_r0_age29_q <= 5'd0;
    else capture_b3_c0_s2_enable_source_r0_age29_q <= capture_b3_c0_s2_enable_source_r0_age28_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_next_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_next_q <= (capture_b3_c0_s6_enable_source_issue ? (($unsigned(capture_b3_c0_s6_enable_source_r0_next_q) == $unsigned(6'd35)) ? 6'd0 : (capture_b3_c0_s6_enable_source_r0_next_q + 6'd1)) : capture_b3_c0_s6_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age0_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age0_q <= capture_b3_c0_s6_enable_source_r0_next;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age1_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age1_q <= capture_b3_c0_s6_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age2_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age2_q <= capture_b3_c0_s6_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age3_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age3_q <= capture_b3_c0_s6_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age4_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age4_q <= capture_b3_c0_s6_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age5_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age5_q <= capture_b3_c0_s6_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age6_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age6_q <= capture_b3_c0_s6_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age7_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age7_q <= capture_b3_c0_s6_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age8_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age8_q <= capture_b3_c0_s6_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age9_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age9_q <= capture_b3_c0_s6_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age10_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age10_q <= capture_b3_c0_s6_enable_source_r0_age9_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age11_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age11_q <= capture_b3_c0_s6_enable_source_r0_age10_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age12_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age12_q <= capture_b3_c0_s6_enable_source_r0_age11_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age13_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age13_q <= capture_b3_c0_s6_enable_source_r0_age12_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age14_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age14_q <= capture_b3_c0_s6_enable_source_r0_age13_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age15_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age15_q <= capture_b3_c0_s6_enable_source_r0_age14_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age16_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age16_q <= capture_b3_c0_s6_enable_source_r0_age15_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age17_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age17_q <= capture_b3_c0_s6_enable_source_r0_age16_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age18_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age18_q <= capture_b3_c0_s6_enable_source_r0_age17_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age19_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age19_q <= capture_b3_c0_s6_enable_source_r0_age18_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age20_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age20_q <= capture_b3_c0_s6_enable_source_r0_age19_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age21_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age21_q <= capture_b3_c0_s6_enable_source_r0_age20_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age22_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age22_q <= capture_b3_c0_s6_enable_source_r0_age21_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age23_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age23_q <= capture_b3_c0_s6_enable_source_r0_age22_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age24_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age24_q <= capture_b3_c0_s6_enable_source_r0_age23_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age25_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age25_q <= capture_b3_c0_s6_enable_source_r0_age24_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age26_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age26_q <= capture_b3_c0_s6_enable_source_r0_age25_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age27_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age27_q <= capture_b3_c0_s6_enable_source_r0_age26_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age28_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age28_q <= capture_b3_c0_s6_enable_source_r0_age27_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age29_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age29_q <= capture_b3_c0_s6_enable_source_r0_age28_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age30_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age30_q <= capture_b3_c0_s6_enable_source_r0_age29_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age31_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age31_q <= capture_b3_c0_s6_enable_source_r0_age30_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age32_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age32_q <= capture_b3_c0_s6_enable_source_r0_age31_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age33_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age33_q <= capture_b3_c0_s6_enable_source_r0_age32_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age34_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age34_q <= capture_b3_c0_s6_enable_source_r0_age33_q;
    if (!rst_n) capture_b3_c0_s6_enable_source_r0_age35_q <= 6'd0;
    else capture_b3_c0_s6_enable_source_r0_age35_q <= capture_b3_c0_s6_enable_source_r0_age34_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_next_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_next_q <= (capture_b3_c1_s0_enable_source_issue ? (($unsigned(capture_b3_c1_s0_enable_source_r0_next_q) == $unsigned(5'd29)) ? 5'd0 : (capture_b3_c1_s0_enable_source_r0_next_q + 5'd1)) : capture_b3_c1_s0_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age0_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age0_q <= capture_b3_c1_s0_enable_source_r0_next;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age1_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age1_q <= capture_b3_c1_s0_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age2_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age2_q <= capture_b3_c1_s0_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age3_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age3_q <= capture_b3_c1_s0_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age4_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age4_q <= capture_b3_c1_s0_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age5_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age5_q <= capture_b3_c1_s0_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age6_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age6_q <= capture_b3_c1_s0_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age7_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age7_q <= capture_b3_c1_s0_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age8_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age8_q <= capture_b3_c1_s0_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age9_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age9_q <= capture_b3_c1_s0_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age10_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age10_q <= capture_b3_c1_s0_enable_source_r0_age9_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age11_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age11_q <= capture_b3_c1_s0_enable_source_r0_age10_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age12_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age12_q <= capture_b3_c1_s0_enable_source_r0_age11_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age13_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age13_q <= capture_b3_c1_s0_enable_source_r0_age12_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age14_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age14_q <= capture_b3_c1_s0_enable_source_r0_age13_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age15_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age15_q <= capture_b3_c1_s0_enable_source_r0_age14_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age16_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age16_q <= capture_b3_c1_s0_enable_source_r0_age15_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age17_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age17_q <= capture_b3_c1_s0_enable_source_r0_age16_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age18_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age18_q <= capture_b3_c1_s0_enable_source_r0_age17_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age19_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age19_q <= capture_b3_c1_s0_enable_source_r0_age18_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age20_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age20_q <= capture_b3_c1_s0_enable_source_r0_age19_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age21_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age21_q <= capture_b3_c1_s0_enable_source_r0_age20_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age22_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age22_q <= capture_b3_c1_s0_enable_source_r0_age21_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age23_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age23_q <= capture_b3_c1_s0_enable_source_r0_age22_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age24_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age24_q <= capture_b3_c1_s0_enable_source_r0_age23_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age25_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age25_q <= capture_b3_c1_s0_enable_source_r0_age24_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age26_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age26_q <= capture_b3_c1_s0_enable_source_r0_age25_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age27_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age27_q <= capture_b3_c1_s0_enable_source_r0_age26_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age28_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age28_q <= capture_b3_c1_s0_enable_source_r0_age27_q;
    if (!rst_n) capture_b3_c1_s0_enable_source_r0_age29_q <= 5'd0;
    else capture_b3_c1_s0_enable_source_r0_age29_q <= capture_b3_c1_s0_enable_source_r0_age28_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_next_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_next_q <= (capture_b3_c1_s6_enable_source_issue ? (($unsigned(capture_b3_c1_s6_enable_source_r0_next_q) == $unsigned(5'd29)) ? 5'd0 : (capture_b3_c1_s6_enable_source_r0_next_q + 5'd1)) : capture_b3_c1_s6_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age0_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age0_q <= capture_b3_c1_s6_enable_source_r0_next;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age1_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age1_q <= capture_b3_c1_s6_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age2_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age2_q <= capture_b3_c1_s6_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age3_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age3_q <= capture_b3_c1_s6_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age4_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age4_q <= capture_b3_c1_s6_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age5_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age5_q <= capture_b3_c1_s6_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age6_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age6_q <= capture_b3_c1_s6_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age7_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age7_q <= capture_b3_c1_s6_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age8_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age8_q <= capture_b3_c1_s6_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age9_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age9_q <= capture_b3_c1_s6_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age10_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age10_q <= capture_b3_c1_s6_enable_source_r0_age9_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age11_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age11_q <= capture_b3_c1_s6_enable_source_r0_age10_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age12_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age12_q <= capture_b3_c1_s6_enable_source_r0_age11_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age13_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age13_q <= capture_b3_c1_s6_enable_source_r0_age12_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age14_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age14_q <= capture_b3_c1_s6_enable_source_r0_age13_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age15_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age15_q <= capture_b3_c1_s6_enable_source_r0_age14_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age16_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age16_q <= capture_b3_c1_s6_enable_source_r0_age15_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age17_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age17_q <= capture_b3_c1_s6_enable_source_r0_age16_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age18_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age18_q <= capture_b3_c1_s6_enable_source_r0_age17_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age19_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age19_q <= capture_b3_c1_s6_enable_source_r0_age18_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age20_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age20_q <= capture_b3_c1_s6_enable_source_r0_age19_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age21_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age21_q <= capture_b3_c1_s6_enable_source_r0_age20_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age22_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age22_q <= capture_b3_c1_s6_enable_source_r0_age21_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age23_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age23_q <= capture_b3_c1_s6_enable_source_r0_age22_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age24_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age24_q <= capture_b3_c1_s6_enable_source_r0_age23_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age25_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age25_q <= capture_b3_c1_s6_enable_source_r0_age24_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age26_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age26_q <= capture_b3_c1_s6_enable_source_r0_age25_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age27_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age27_q <= capture_b3_c1_s6_enable_source_r0_age26_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age28_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age28_q <= capture_b3_c1_s6_enable_source_r0_age27_q;
    if (!rst_n) capture_b3_c1_s6_enable_source_r0_age29_q <= 5'd0;
    else capture_b3_c1_s6_enable_source_r0_age29_q <= capture_b3_c1_s6_enable_source_r0_age28_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_next_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_next_q <= (capture_b3_c1_s19_enable_source_issue ? (($unsigned(capture_b3_c1_s19_enable_source_r0_next_q) == $unsigned(5'd28)) ? 5'd0 : (capture_b3_c1_s19_enable_source_r0_next_q + 5'd1)) : capture_b3_c1_s19_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age0_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age0_q <= capture_b3_c1_s19_enable_source_r0_next;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age1_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age1_q <= capture_b3_c1_s19_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age2_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age2_q <= capture_b3_c1_s19_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age3_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age3_q <= capture_b3_c1_s19_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age4_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age4_q <= capture_b3_c1_s19_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age5_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age5_q <= capture_b3_c1_s19_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age6_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age6_q <= capture_b3_c1_s19_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age7_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age7_q <= capture_b3_c1_s19_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age8_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age8_q <= capture_b3_c1_s19_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age9_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age9_q <= capture_b3_c1_s19_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age10_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age10_q <= capture_b3_c1_s19_enable_source_r0_age9_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age11_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age11_q <= capture_b3_c1_s19_enable_source_r0_age10_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age12_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age12_q <= capture_b3_c1_s19_enable_source_r0_age11_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age13_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age13_q <= capture_b3_c1_s19_enable_source_r0_age12_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age14_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age14_q <= capture_b3_c1_s19_enable_source_r0_age13_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age15_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age15_q <= capture_b3_c1_s19_enable_source_r0_age14_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age16_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age16_q <= capture_b3_c1_s19_enable_source_r0_age15_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age17_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age17_q <= capture_b3_c1_s19_enable_source_r0_age16_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age18_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age18_q <= capture_b3_c1_s19_enable_source_r0_age17_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age19_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age19_q <= capture_b3_c1_s19_enable_source_r0_age18_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age20_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age20_q <= capture_b3_c1_s19_enable_source_r0_age19_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age21_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age21_q <= capture_b3_c1_s19_enable_source_r0_age20_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age22_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age22_q <= capture_b3_c1_s19_enable_source_r0_age21_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age23_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age23_q <= capture_b3_c1_s19_enable_source_r0_age22_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age24_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age24_q <= capture_b3_c1_s19_enable_source_r0_age23_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age25_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age25_q <= capture_b3_c1_s19_enable_source_r0_age24_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age26_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age26_q <= capture_b3_c1_s19_enable_source_r0_age25_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age27_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age27_q <= capture_b3_c1_s19_enable_source_r0_age26_q;
    if (!rst_n) capture_b3_c1_s19_enable_source_r0_age28_q <= 5'd0;
    else capture_b3_c1_s19_enable_source_r0_age28_q <= capture_b3_c1_s19_enable_source_r0_age27_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_next_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_next_q <= (capture_b3_c1_s21_enable_source_issue ? (($unsigned(capture_b3_c1_s21_enable_source_r0_next_q) == $unsigned(6'd34)) ? 6'd0 : (capture_b3_c1_s21_enable_source_r0_next_q + 6'd1)) : capture_b3_c1_s21_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age0_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age0_q <= capture_b3_c1_s21_enable_source_r0_next;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age1_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age1_q <= capture_b3_c1_s21_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age2_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age2_q <= capture_b3_c1_s21_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age3_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age3_q <= capture_b3_c1_s21_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age4_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age4_q <= capture_b3_c1_s21_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age5_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age5_q <= capture_b3_c1_s21_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age6_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age6_q <= capture_b3_c1_s21_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age7_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age7_q <= capture_b3_c1_s21_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age8_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age8_q <= capture_b3_c1_s21_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age9_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age9_q <= capture_b3_c1_s21_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age10_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age10_q <= capture_b3_c1_s21_enable_source_r0_age9_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age11_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age11_q <= capture_b3_c1_s21_enable_source_r0_age10_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age12_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age12_q <= capture_b3_c1_s21_enable_source_r0_age11_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age13_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age13_q <= capture_b3_c1_s21_enable_source_r0_age12_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age14_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age14_q <= capture_b3_c1_s21_enable_source_r0_age13_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age15_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age15_q <= capture_b3_c1_s21_enable_source_r0_age14_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age16_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age16_q <= capture_b3_c1_s21_enable_source_r0_age15_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age17_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age17_q <= capture_b3_c1_s21_enable_source_r0_age16_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age18_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age18_q <= capture_b3_c1_s21_enable_source_r0_age17_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age19_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age19_q <= capture_b3_c1_s21_enable_source_r0_age18_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age20_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age20_q <= capture_b3_c1_s21_enable_source_r0_age19_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age21_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age21_q <= capture_b3_c1_s21_enable_source_r0_age20_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age22_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age22_q <= capture_b3_c1_s21_enable_source_r0_age21_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age23_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age23_q <= capture_b3_c1_s21_enable_source_r0_age22_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age24_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age24_q <= capture_b3_c1_s21_enable_source_r0_age23_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age25_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age25_q <= capture_b3_c1_s21_enable_source_r0_age24_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age26_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age26_q <= capture_b3_c1_s21_enable_source_r0_age25_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age27_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age27_q <= capture_b3_c1_s21_enable_source_r0_age26_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age28_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age28_q <= capture_b3_c1_s21_enable_source_r0_age27_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age29_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age29_q <= capture_b3_c1_s21_enable_source_r0_age28_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age30_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age30_q <= capture_b3_c1_s21_enable_source_r0_age29_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age31_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age31_q <= capture_b3_c1_s21_enable_source_r0_age30_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age32_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age32_q <= capture_b3_c1_s21_enable_source_r0_age31_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age33_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age33_q <= capture_b3_c1_s21_enable_source_r0_age32_q;
    if (!rst_n) capture_b3_c1_s21_enable_source_r0_age34_q <= 6'd0;
    else capture_b3_c1_s21_enable_source_r0_age34_q <= capture_b3_c1_s21_enable_source_r0_age33_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_next_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_next_q <= (capture_b3_c1_s22_enable_source_issue ? (($unsigned(capture_b3_c1_s22_enable_source_r0_next_q) == $unsigned(6'd34)) ? 6'd0 : (capture_b3_c1_s22_enable_source_r0_next_q + 6'd1)) : capture_b3_c1_s22_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age0_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age0_q <= capture_b3_c1_s22_enable_source_r0_next;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age1_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age1_q <= capture_b3_c1_s22_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age2_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age2_q <= capture_b3_c1_s22_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age3_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age3_q <= capture_b3_c1_s22_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age4_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age4_q <= capture_b3_c1_s22_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age5_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age5_q <= capture_b3_c1_s22_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age6_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age6_q <= capture_b3_c1_s22_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age7_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age7_q <= capture_b3_c1_s22_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age8_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age8_q <= capture_b3_c1_s22_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age9_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age9_q <= capture_b3_c1_s22_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age10_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age10_q <= capture_b3_c1_s22_enable_source_r0_age9_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age11_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age11_q <= capture_b3_c1_s22_enable_source_r0_age10_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age12_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age12_q <= capture_b3_c1_s22_enable_source_r0_age11_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age13_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age13_q <= capture_b3_c1_s22_enable_source_r0_age12_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age14_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age14_q <= capture_b3_c1_s22_enable_source_r0_age13_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age15_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age15_q <= capture_b3_c1_s22_enable_source_r0_age14_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age16_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age16_q <= capture_b3_c1_s22_enable_source_r0_age15_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age17_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age17_q <= capture_b3_c1_s22_enable_source_r0_age16_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age18_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age18_q <= capture_b3_c1_s22_enable_source_r0_age17_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age19_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age19_q <= capture_b3_c1_s22_enable_source_r0_age18_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age20_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age20_q <= capture_b3_c1_s22_enable_source_r0_age19_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age21_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age21_q <= capture_b3_c1_s22_enable_source_r0_age20_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age22_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age22_q <= capture_b3_c1_s22_enable_source_r0_age21_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age23_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age23_q <= capture_b3_c1_s22_enable_source_r0_age22_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age24_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age24_q <= capture_b3_c1_s22_enable_source_r0_age23_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age25_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age25_q <= capture_b3_c1_s22_enable_source_r0_age24_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age26_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age26_q <= capture_b3_c1_s22_enable_source_r0_age25_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age27_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age27_q <= capture_b3_c1_s22_enable_source_r0_age26_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age28_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age28_q <= capture_b3_c1_s22_enable_source_r0_age27_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age29_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age29_q <= capture_b3_c1_s22_enable_source_r0_age28_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age30_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age30_q <= capture_b3_c1_s22_enable_source_r0_age29_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age31_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age31_q <= capture_b3_c1_s22_enable_source_r0_age30_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age32_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age32_q <= capture_b3_c1_s22_enable_source_r0_age31_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age33_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age33_q <= capture_b3_c1_s22_enable_source_r0_age32_q;
    if (!rst_n) capture_b3_c1_s22_enable_source_r0_age34_q <= 6'd0;
    else capture_b3_c1_s22_enable_source_r0_age34_q <= capture_b3_c1_s22_enable_source_r0_age33_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_next_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_next_q <= (capture_b3_c1_s24_enable_source_issue ? (($unsigned(capture_b3_c1_s24_enable_source_r0_next_q) == $unsigned(6'd34)) ? 6'd0 : (capture_b3_c1_s24_enable_source_r0_next_q + 6'd1)) : capture_b3_c1_s24_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age0_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age0_q <= capture_b3_c1_s24_enable_source_r0_next;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age1_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age1_q <= capture_b3_c1_s24_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age2_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age2_q <= capture_b3_c1_s24_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age3_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age3_q <= capture_b3_c1_s24_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age4_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age4_q <= capture_b3_c1_s24_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age5_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age5_q <= capture_b3_c1_s24_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age6_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age6_q <= capture_b3_c1_s24_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age7_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age7_q <= capture_b3_c1_s24_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age8_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age8_q <= capture_b3_c1_s24_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age9_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age9_q <= capture_b3_c1_s24_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age10_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age10_q <= capture_b3_c1_s24_enable_source_r0_age9_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age11_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age11_q <= capture_b3_c1_s24_enable_source_r0_age10_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age12_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age12_q <= capture_b3_c1_s24_enable_source_r0_age11_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age13_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age13_q <= capture_b3_c1_s24_enable_source_r0_age12_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age14_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age14_q <= capture_b3_c1_s24_enable_source_r0_age13_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age15_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age15_q <= capture_b3_c1_s24_enable_source_r0_age14_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age16_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age16_q <= capture_b3_c1_s24_enable_source_r0_age15_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age17_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age17_q <= capture_b3_c1_s24_enable_source_r0_age16_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age18_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age18_q <= capture_b3_c1_s24_enable_source_r0_age17_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age19_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age19_q <= capture_b3_c1_s24_enable_source_r0_age18_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age20_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age20_q <= capture_b3_c1_s24_enable_source_r0_age19_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age21_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age21_q <= capture_b3_c1_s24_enable_source_r0_age20_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age22_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age22_q <= capture_b3_c1_s24_enable_source_r0_age21_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age23_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age23_q <= capture_b3_c1_s24_enable_source_r0_age22_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age24_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age24_q <= capture_b3_c1_s24_enable_source_r0_age23_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age25_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age25_q <= capture_b3_c1_s24_enable_source_r0_age24_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age26_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age26_q <= capture_b3_c1_s24_enable_source_r0_age25_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age27_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age27_q <= capture_b3_c1_s24_enable_source_r0_age26_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age28_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age28_q <= capture_b3_c1_s24_enable_source_r0_age27_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age29_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age29_q <= capture_b3_c1_s24_enable_source_r0_age28_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age30_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age30_q <= capture_b3_c1_s24_enable_source_r0_age29_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age31_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age31_q <= capture_b3_c1_s24_enable_source_r0_age30_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age32_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age32_q <= capture_b3_c1_s24_enable_source_r0_age31_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age33_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age33_q <= capture_b3_c1_s24_enable_source_r0_age32_q;
    if (!rst_n) capture_b3_c1_s24_enable_source_r0_age34_q <= 6'd0;
    else capture_b3_c1_s24_enable_source_r0_age34_q <= capture_b3_c1_s24_enable_source_r0_age33_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_next_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_next_q <= (capture_b3_c1_s25_enable_source_issue ? (($unsigned(capture_b3_c1_s25_enable_source_r0_next_q) == $unsigned(6'd34)) ? 6'd0 : (capture_b3_c1_s25_enable_source_r0_next_q + 6'd1)) : capture_b3_c1_s25_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age0_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age0_q <= capture_b3_c1_s25_enable_source_r0_next;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age1_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age1_q <= capture_b3_c1_s25_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age2_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age2_q <= capture_b3_c1_s25_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age3_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age3_q <= capture_b3_c1_s25_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age4_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age4_q <= capture_b3_c1_s25_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age5_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age5_q <= capture_b3_c1_s25_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age6_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age6_q <= capture_b3_c1_s25_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age7_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age7_q <= capture_b3_c1_s25_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age8_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age8_q <= capture_b3_c1_s25_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age9_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age9_q <= capture_b3_c1_s25_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age10_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age10_q <= capture_b3_c1_s25_enable_source_r0_age9_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age11_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age11_q <= capture_b3_c1_s25_enable_source_r0_age10_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age12_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age12_q <= capture_b3_c1_s25_enable_source_r0_age11_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age13_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age13_q <= capture_b3_c1_s25_enable_source_r0_age12_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age14_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age14_q <= capture_b3_c1_s25_enable_source_r0_age13_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age15_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age15_q <= capture_b3_c1_s25_enable_source_r0_age14_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age16_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age16_q <= capture_b3_c1_s25_enable_source_r0_age15_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age17_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age17_q <= capture_b3_c1_s25_enable_source_r0_age16_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age18_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age18_q <= capture_b3_c1_s25_enable_source_r0_age17_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age19_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age19_q <= capture_b3_c1_s25_enable_source_r0_age18_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age20_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age20_q <= capture_b3_c1_s25_enable_source_r0_age19_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age21_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age21_q <= capture_b3_c1_s25_enable_source_r0_age20_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age22_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age22_q <= capture_b3_c1_s25_enable_source_r0_age21_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age23_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age23_q <= capture_b3_c1_s25_enable_source_r0_age22_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age24_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age24_q <= capture_b3_c1_s25_enable_source_r0_age23_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age25_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age25_q <= capture_b3_c1_s25_enable_source_r0_age24_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age26_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age26_q <= capture_b3_c1_s25_enable_source_r0_age25_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age27_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age27_q <= capture_b3_c1_s25_enable_source_r0_age26_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age28_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age28_q <= capture_b3_c1_s25_enable_source_r0_age27_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age29_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age29_q <= capture_b3_c1_s25_enable_source_r0_age28_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age30_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age30_q <= capture_b3_c1_s25_enable_source_r0_age29_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age31_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age31_q <= capture_b3_c1_s25_enable_source_r0_age30_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age32_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age32_q <= capture_b3_c1_s25_enable_source_r0_age31_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age33_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age33_q <= capture_b3_c1_s25_enable_source_r0_age32_q;
    if (!rst_n) capture_b3_c1_s25_enable_source_r0_age34_q <= 6'd0;
    else capture_b3_c1_s25_enable_source_r0_age34_q <= capture_b3_c1_s25_enable_source_r0_age33_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_next_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_next_q <= (capture_b3_c2_s5_enable_source_issue ? (($unsigned(capture_b3_c2_s5_enable_source_r0_next_q) == $unsigned(5'd29)) ? 5'd0 : (capture_b3_c2_s5_enable_source_r0_next_q + 5'd1)) : capture_b3_c2_s5_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age0_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age0_q <= capture_b3_c2_s5_enable_source_r0_next;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age1_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age1_q <= capture_b3_c2_s5_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age2_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age2_q <= capture_b3_c2_s5_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age3_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age3_q <= capture_b3_c2_s5_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age4_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age4_q <= capture_b3_c2_s5_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age5_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age5_q <= capture_b3_c2_s5_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age6_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age6_q <= capture_b3_c2_s5_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age7_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age7_q <= capture_b3_c2_s5_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age8_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age8_q <= capture_b3_c2_s5_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age9_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age9_q <= capture_b3_c2_s5_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age10_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age10_q <= capture_b3_c2_s5_enable_source_r0_age9_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age11_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age11_q <= capture_b3_c2_s5_enable_source_r0_age10_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age12_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age12_q <= capture_b3_c2_s5_enable_source_r0_age11_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age13_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age13_q <= capture_b3_c2_s5_enable_source_r0_age12_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age14_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age14_q <= capture_b3_c2_s5_enable_source_r0_age13_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age15_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age15_q <= capture_b3_c2_s5_enable_source_r0_age14_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age16_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age16_q <= capture_b3_c2_s5_enable_source_r0_age15_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age17_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age17_q <= capture_b3_c2_s5_enable_source_r0_age16_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age18_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age18_q <= capture_b3_c2_s5_enable_source_r0_age17_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age19_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age19_q <= capture_b3_c2_s5_enable_source_r0_age18_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age20_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age20_q <= capture_b3_c2_s5_enable_source_r0_age19_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age21_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age21_q <= capture_b3_c2_s5_enable_source_r0_age20_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age22_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age22_q <= capture_b3_c2_s5_enable_source_r0_age21_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age23_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age23_q <= capture_b3_c2_s5_enable_source_r0_age22_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age24_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age24_q <= capture_b3_c2_s5_enable_source_r0_age23_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age25_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age25_q <= capture_b3_c2_s5_enable_source_r0_age24_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age26_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age26_q <= capture_b3_c2_s5_enable_source_r0_age25_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age27_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age27_q <= capture_b3_c2_s5_enable_source_r0_age26_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age28_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age28_q <= capture_b3_c2_s5_enable_source_r0_age27_q;
    if (!rst_n) capture_b3_c2_s5_enable_source_r0_age29_q <= 5'd0;
    else capture_b3_c2_s5_enable_source_r0_age29_q <= capture_b3_c2_s5_enable_source_r0_age28_q;
    if (!rst_n) capture_b3_c3_s14_enable_source_r0_next_q <= 1'd0;
    else capture_b3_c3_s14_enable_source_r0_next_q <= (capture_b3_c3_s14_enable_source_issue ? (($unsigned(capture_b3_c3_s14_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b3_c3_s14_enable_source_r0_next_q + 1'd1)) : capture_b3_c3_s14_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c3_s14_enable_source_r0_age0_q <= 1'd0;
    else capture_b3_c3_s14_enable_source_r0_age0_q <= capture_b3_c3_s14_enable_source_r0_next;
    if (!rst_n) capture_b3_c3_s14_enable_source_r0_age1_q <= 1'd0;
    else capture_b3_c3_s14_enable_source_r0_age1_q <= capture_b3_c3_s14_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_next_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_next_q <= (capture_b3_c4_s0_enable_source_issue ? (($unsigned(capture_b3_c4_s0_enable_source_r0_next_q) == $unsigned(5'd27)) ? 5'd0 : (capture_b3_c4_s0_enable_source_r0_next_q + 5'd1)) : capture_b3_c4_s0_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age0_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age0_q <= capture_b3_c4_s0_enable_source_r0_next;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age1_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age1_q <= capture_b3_c4_s0_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age2_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age2_q <= capture_b3_c4_s0_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age3_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age3_q <= capture_b3_c4_s0_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age4_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age4_q <= capture_b3_c4_s0_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age5_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age5_q <= capture_b3_c4_s0_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age6_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age6_q <= capture_b3_c4_s0_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age7_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age7_q <= capture_b3_c4_s0_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age8_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age8_q <= capture_b3_c4_s0_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age9_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age9_q <= capture_b3_c4_s0_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age10_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age10_q <= capture_b3_c4_s0_enable_source_r0_age9_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age11_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age11_q <= capture_b3_c4_s0_enable_source_r0_age10_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age12_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age12_q <= capture_b3_c4_s0_enable_source_r0_age11_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age13_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age13_q <= capture_b3_c4_s0_enable_source_r0_age12_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age14_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age14_q <= capture_b3_c4_s0_enable_source_r0_age13_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age15_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age15_q <= capture_b3_c4_s0_enable_source_r0_age14_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age16_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age16_q <= capture_b3_c4_s0_enable_source_r0_age15_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age17_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age17_q <= capture_b3_c4_s0_enable_source_r0_age16_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age18_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age18_q <= capture_b3_c4_s0_enable_source_r0_age17_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age19_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age19_q <= capture_b3_c4_s0_enable_source_r0_age18_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age20_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age20_q <= capture_b3_c4_s0_enable_source_r0_age19_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age21_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age21_q <= capture_b3_c4_s0_enable_source_r0_age20_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age22_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age22_q <= capture_b3_c4_s0_enable_source_r0_age21_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age23_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age23_q <= capture_b3_c4_s0_enable_source_r0_age22_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age24_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age24_q <= capture_b3_c4_s0_enable_source_r0_age23_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age25_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age25_q <= capture_b3_c4_s0_enable_source_r0_age24_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age26_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age26_q <= capture_b3_c4_s0_enable_source_r0_age25_q;
    if (!rst_n) capture_b3_c4_s0_enable_source_r0_age27_q <= 5'd0;
    else capture_b3_c4_s0_enable_source_r0_age27_q <= capture_b3_c4_s0_enable_source_r0_age26_q;
    if (!rst_n) capture_b3_c4_s13_enable_source_r0_next_q <= 1'd0;
    else capture_b3_c4_s13_enable_source_r0_next_q <= (capture_b3_c4_s13_enable_source_issue ? (($unsigned(capture_b3_c4_s13_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b3_c4_s13_enable_source_r0_next_q + 1'd1)) : capture_b3_c4_s13_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c4_s13_enable_source_r0_age0_q <= 1'd0;
    else capture_b3_c4_s13_enable_source_r0_age0_q <= capture_b3_c4_s13_enable_source_r0_next;
    if (!rst_n) capture_b3_c4_s13_enable_source_r0_age1_q <= 1'd0;
    else capture_b3_c4_s13_enable_source_r0_age1_q <= capture_b3_c4_s13_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c4_s14_enable_source_r0_next_q <= 1'd0;
    else capture_b3_c4_s14_enable_source_r0_next_q <= (capture_b3_c4_s14_enable_source_issue ? (($unsigned(capture_b3_c4_s14_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b3_c4_s14_enable_source_r0_next_q + 1'd1)) : capture_b3_c4_s14_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c4_s14_enable_source_r0_age0_q <= 1'd0;
    else capture_b3_c4_s14_enable_source_r0_age0_q <= capture_b3_c4_s14_enable_source_r0_next;
    if (!rst_n) capture_b3_c4_s14_enable_source_r0_age1_q <= 1'd0;
    else capture_b3_c4_s14_enable_source_r0_age1_q <= capture_b3_c4_s14_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_next_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_next_q <= (capture_b3_c5_s2_enable_source_issue ? (($unsigned(capture_b3_c5_s2_enable_source_r0_next_q) == $unsigned(5'd26)) ? 5'd0 : (capture_b3_c5_s2_enable_source_r0_next_q + 5'd1)) : capture_b3_c5_s2_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age0_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age0_q <= capture_b3_c5_s2_enable_source_r0_next;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age1_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age1_q <= capture_b3_c5_s2_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age2_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age2_q <= capture_b3_c5_s2_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age3_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age3_q <= capture_b3_c5_s2_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age4_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age4_q <= capture_b3_c5_s2_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age5_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age5_q <= capture_b3_c5_s2_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age6_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age6_q <= capture_b3_c5_s2_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age7_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age7_q <= capture_b3_c5_s2_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age8_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age8_q <= capture_b3_c5_s2_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age9_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age9_q <= capture_b3_c5_s2_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age10_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age10_q <= capture_b3_c5_s2_enable_source_r0_age9_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age11_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age11_q <= capture_b3_c5_s2_enable_source_r0_age10_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age12_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age12_q <= capture_b3_c5_s2_enable_source_r0_age11_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age13_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age13_q <= capture_b3_c5_s2_enable_source_r0_age12_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age14_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age14_q <= capture_b3_c5_s2_enable_source_r0_age13_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age15_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age15_q <= capture_b3_c5_s2_enable_source_r0_age14_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age16_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age16_q <= capture_b3_c5_s2_enable_source_r0_age15_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age17_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age17_q <= capture_b3_c5_s2_enable_source_r0_age16_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age18_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age18_q <= capture_b3_c5_s2_enable_source_r0_age17_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age19_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age19_q <= capture_b3_c5_s2_enable_source_r0_age18_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age20_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age20_q <= capture_b3_c5_s2_enable_source_r0_age19_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age21_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age21_q <= capture_b3_c5_s2_enable_source_r0_age20_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age22_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age22_q <= capture_b3_c5_s2_enable_source_r0_age21_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age23_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age23_q <= capture_b3_c5_s2_enable_source_r0_age22_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age24_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age24_q <= capture_b3_c5_s2_enable_source_r0_age23_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age25_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age25_q <= capture_b3_c5_s2_enable_source_r0_age24_q;
    if (!rst_n) capture_b3_c5_s2_enable_source_r0_age26_q <= 5'd0;
    else capture_b3_c5_s2_enable_source_r0_age26_q <= capture_b3_c5_s2_enable_source_r0_age25_q;
    if (!rst_n) capture_b3_c5_s5_enable_source_r0_next_q <= 1'd0;
    else capture_b3_c5_s5_enable_source_r0_next_q <= (capture_b3_c5_s5_enable_source_issue ? (($unsigned(capture_b3_c5_s5_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b3_c5_s5_enable_source_r0_next_q + 1'd1)) : capture_b3_c5_s5_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c5_s5_enable_source_r0_age0_q <= 1'd0;
    else capture_b3_c5_s5_enable_source_r0_age0_q <= capture_b3_c5_s5_enable_source_r0_next;
    if (!rst_n) capture_b3_c5_s5_enable_source_r0_age1_q <= 1'd0;
    else capture_b3_c5_s5_enable_source_r0_age1_q <= capture_b3_c5_s5_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c5_s6_enable_source_r0_next_q <= 1'd0;
    else capture_b3_c5_s6_enable_source_r0_next_q <= (capture_b3_c5_s6_enable_source_issue ? (($unsigned(capture_b3_c5_s6_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b3_c5_s6_enable_source_r0_next_q + 1'd1)) : capture_b3_c5_s6_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c5_s6_enable_source_r0_age0_q <= 1'd0;
    else capture_b3_c5_s6_enable_source_r0_age0_q <= capture_b3_c5_s6_enable_source_r0_next;
    if (!rst_n) capture_b3_c5_s6_enable_source_r0_age1_q <= 1'd0;
    else capture_b3_c5_s6_enable_source_r0_age1_q <= capture_b3_c5_s6_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_next_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_next_q <= (capture_b3_c5_s8_enable_source_issue ? (($unsigned(capture_b3_c5_s8_enable_source_r0_next_q) == $unsigned(5'd25)) ? 5'd0 : (capture_b3_c5_s8_enable_source_r0_next_q + 5'd1)) : capture_b3_c5_s8_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age0_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age0_q <= capture_b3_c5_s8_enable_source_r0_next;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age1_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age1_q <= capture_b3_c5_s8_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age2_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age2_q <= capture_b3_c5_s8_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age3_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age3_q <= capture_b3_c5_s8_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age4_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age4_q <= capture_b3_c5_s8_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age5_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age5_q <= capture_b3_c5_s8_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age6_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age6_q <= capture_b3_c5_s8_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age7_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age7_q <= capture_b3_c5_s8_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age8_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age8_q <= capture_b3_c5_s8_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age9_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age9_q <= capture_b3_c5_s8_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age10_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age10_q <= capture_b3_c5_s8_enable_source_r0_age9_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age11_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age11_q <= capture_b3_c5_s8_enable_source_r0_age10_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age12_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age12_q <= capture_b3_c5_s8_enable_source_r0_age11_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age13_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age13_q <= capture_b3_c5_s8_enable_source_r0_age12_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age14_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age14_q <= capture_b3_c5_s8_enable_source_r0_age13_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age15_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age15_q <= capture_b3_c5_s8_enable_source_r0_age14_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age16_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age16_q <= capture_b3_c5_s8_enable_source_r0_age15_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age17_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age17_q <= capture_b3_c5_s8_enable_source_r0_age16_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age18_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age18_q <= capture_b3_c5_s8_enable_source_r0_age17_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age19_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age19_q <= capture_b3_c5_s8_enable_source_r0_age18_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age20_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age20_q <= capture_b3_c5_s8_enable_source_r0_age19_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age21_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age21_q <= capture_b3_c5_s8_enable_source_r0_age20_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age22_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age22_q <= capture_b3_c5_s8_enable_source_r0_age21_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age23_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age23_q <= capture_b3_c5_s8_enable_source_r0_age22_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age24_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age24_q <= capture_b3_c5_s8_enable_source_r0_age23_q;
    if (!rst_n) capture_b3_c5_s8_enable_source_r0_age25_q <= 5'd0;
    else capture_b3_c5_s8_enable_source_r0_age25_q <= capture_b3_c5_s8_enable_source_r0_age24_q;
    if (!rst_n) capture_b3_c6_s11_enable_source_r0_next_q <= 1'd0;
    else capture_b3_c6_s11_enable_source_r0_next_q <= (capture_b3_c6_s11_enable_source_issue ? (($unsigned(capture_b3_c6_s11_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b3_c6_s11_enable_source_r0_next_q + 1'd1)) : capture_b3_c6_s11_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c6_s11_enable_source_r0_age0_q <= 1'd0;
    else capture_b3_c6_s11_enable_source_r0_age0_q <= capture_b3_c6_s11_enable_source_r0_next;
    if (!rst_n) capture_b3_c6_s11_enable_source_r0_age1_q <= 1'd0;
    else capture_b3_c6_s11_enable_source_r0_age1_q <= capture_b3_c6_s11_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c6_s12_enable_source_r0_next_q <= 1'd0;
    else capture_b3_c6_s12_enable_source_r0_next_q <= (capture_b3_c6_s12_enable_source_issue ? (($unsigned(capture_b3_c6_s12_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b3_c6_s12_enable_source_r0_next_q + 1'd1)) : capture_b3_c6_s12_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c6_s12_enable_source_r0_age0_q <= 1'd0;
    else capture_b3_c6_s12_enable_source_r0_age0_q <= capture_b3_c6_s12_enable_source_r0_next;
    if (!rst_n) capture_b3_c6_s12_enable_source_r0_age1_q <= 1'd0;
    else capture_b3_c6_s12_enable_source_r0_age1_q <= capture_b3_c6_s12_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_next_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_next_q <= (capture_b3_c7_s1_enable_source_issue ? (($unsigned(capture_b3_c7_s1_enable_source_r0_next_q) == $unsigned(5'd24)) ? 5'd0 : (capture_b3_c7_s1_enable_source_r0_next_q + 5'd1)) : capture_b3_c7_s1_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age0_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age0_q <= capture_b3_c7_s1_enable_source_r0_next;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age1_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age1_q <= capture_b3_c7_s1_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age2_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age2_q <= capture_b3_c7_s1_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age3_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age3_q <= capture_b3_c7_s1_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age4_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age4_q <= capture_b3_c7_s1_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age5_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age5_q <= capture_b3_c7_s1_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age6_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age6_q <= capture_b3_c7_s1_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age7_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age7_q <= capture_b3_c7_s1_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age8_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age8_q <= capture_b3_c7_s1_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age9_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age9_q <= capture_b3_c7_s1_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age10_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age10_q <= capture_b3_c7_s1_enable_source_r0_age9_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age11_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age11_q <= capture_b3_c7_s1_enable_source_r0_age10_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age12_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age12_q <= capture_b3_c7_s1_enable_source_r0_age11_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age13_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age13_q <= capture_b3_c7_s1_enable_source_r0_age12_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age14_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age14_q <= capture_b3_c7_s1_enable_source_r0_age13_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age15_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age15_q <= capture_b3_c7_s1_enable_source_r0_age14_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age16_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age16_q <= capture_b3_c7_s1_enable_source_r0_age15_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age17_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age17_q <= capture_b3_c7_s1_enable_source_r0_age16_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age18_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age18_q <= capture_b3_c7_s1_enable_source_r0_age17_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age19_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age19_q <= capture_b3_c7_s1_enable_source_r0_age18_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age20_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age20_q <= capture_b3_c7_s1_enable_source_r0_age19_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age21_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age21_q <= capture_b3_c7_s1_enable_source_r0_age20_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age22_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age22_q <= capture_b3_c7_s1_enable_source_r0_age21_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age23_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age23_q <= capture_b3_c7_s1_enable_source_r0_age22_q;
    if (!rst_n) capture_b3_c7_s1_enable_source_r0_age24_q <= 5'd0;
    else capture_b3_c7_s1_enable_source_r0_age24_q <= capture_b3_c7_s1_enable_source_r0_age23_q;
    if (!rst_n) capture_b3_c7_s4_enable_source_r0_next_q <= 1'd0;
    else capture_b3_c7_s4_enable_source_r0_next_q <= (capture_b3_c7_s4_enable_source_issue ? (($unsigned(capture_b3_c7_s4_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b3_c7_s4_enable_source_r0_next_q + 1'd1)) : capture_b3_c7_s4_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c7_s4_enable_source_r0_age0_q <= 1'd0;
    else capture_b3_c7_s4_enable_source_r0_age0_q <= capture_b3_c7_s4_enable_source_r0_next;
    if (!rst_n) capture_b3_c7_s4_enable_source_r0_age1_q <= 1'd0;
    else capture_b3_c7_s4_enable_source_r0_age1_q <= capture_b3_c7_s4_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c7_s5_enable_source_r0_next_q <= 1'd0;
    else capture_b3_c7_s5_enable_source_r0_next_q <= (capture_b3_c7_s5_enable_source_issue ? (($unsigned(capture_b3_c7_s5_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b3_c7_s5_enable_source_r0_next_q + 1'd1)) : capture_b3_c7_s5_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c7_s5_enable_source_r0_age0_q <= 1'd0;
    else capture_b3_c7_s5_enable_source_r0_age0_q <= capture_b3_c7_s5_enable_source_r0_next;
    if (!rst_n) capture_b3_c7_s5_enable_source_r0_age1_q <= 1'd0;
    else capture_b3_c7_s5_enable_source_r0_age1_q <= capture_b3_c7_s5_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c7_s10_enable_source_r0_next_q <= 1'd0;
    else capture_b3_c7_s10_enable_source_r0_next_q <= (capture_b3_c7_s10_enable_source_issue ? (($unsigned(capture_b3_c7_s10_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b3_c7_s10_enable_source_r0_next_q + 1'd1)) : capture_b3_c7_s10_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c7_s10_enable_source_r0_age0_q <= 1'd0;
    else capture_b3_c7_s10_enable_source_r0_age0_q <= capture_b3_c7_s10_enable_source_r0_next;
    if (!rst_n) capture_b3_c7_s10_enable_source_r0_age1_q <= 1'd0;
    else capture_b3_c7_s10_enable_source_r0_age1_q <= capture_b3_c7_s10_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_next_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_next_q <= (capture_b3_c9_s1_enable_source_issue ? (($unsigned(capture_b3_c9_s1_enable_source_r0_next_q) == $unsigned(5'd23)) ? 5'd0 : (capture_b3_c9_s1_enable_source_r0_next_q + 5'd1)) : capture_b3_c9_s1_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age0_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age0_q <= capture_b3_c9_s1_enable_source_r0_next;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age1_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age1_q <= capture_b3_c9_s1_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age2_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age2_q <= capture_b3_c9_s1_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age3_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age3_q <= capture_b3_c9_s1_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age4_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age4_q <= capture_b3_c9_s1_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age5_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age5_q <= capture_b3_c9_s1_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age6_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age6_q <= capture_b3_c9_s1_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age7_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age7_q <= capture_b3_c9_s1_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age8_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age8_q <= capture_b3_c9_s1_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age9_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age9_q <= capture_b3_c9_s1_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age10_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age10_q <= capture_b3_c9_s1_enable_source_r0_age9_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age11_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age11_q <= capture_b3_c9_s1_enable_source_r0_age10_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age12_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age12_q <= capture_b3_c9_s1_enable_source_r0_age11_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age13_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age13_q <= capture_b3_c9_s1_enable_source_r0_age12_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age14_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age14_q <= capture_b3_c9_s1_enable_source_r0_age13_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age15_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age15_q <= capture_b3_c9_s1_enable_source_r0_age14_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age16_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age16_q <= capture_b3_c9_s1_enable_source_r0_age15_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age17_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age17_q <= capture_b3_c9_s1_enable_source_r0_age16_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age18_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age18_q <= capture_b3_c9_s1_enable_source_r0_age17_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age19_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age19_q <= capture_b3_c9_s1_enable_source_r0_age18_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age20_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age20_q <= capture_b3_c9_s1_enable_source_r0_age19_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age21_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age21_q <= capture_b3_c9_s1_enable_source_r0_age20_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age22_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age22_q <= capture_b3_c9_s1_enable_source_r0_age21_q;
    if (!rst_n) capture_b3_c9_s1_enable_source_r0_age23_q <= 5'd0;
    else capture_b3_c9_s1_enable_source_r0_age23_q <= capture_b3_c9_s1_enable_source_r0_age22_q;
    if (!rst_n) capture_b3_c9_s4_enable_source_r0_next_q <= 1'd0;
    else capture_b3_c9_s4_enable_source_r0_next_q <= (capture_b3_c9_s4_enable_source_issue ? (($unsigned(capture_b3_c9_s4_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b3_c9_s4_enable_source_r0_next_q + 1'd1)) : capture_b3_c9_s4_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c9_s4_enable_source_r0_age0_q <= 1'd0;
    else capture_b3_c9_s4_enable_source_r0_age0_q <= capture_b3_c9_s4_enable_source_r0_next;
    if (!rst_n) capture_b3_c9_s4_enable_source_r0_age1_q <= 1'd0;
    else capture_b3_c9_s4_enable_source_r0_age1_q <= capture_b3_c9_s4_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c9_s5_enable_source_r0_next_q <= 1'd0;
    else capture_b3_c9_s5_enable_source_r0_next_q <= (capture_b3_c9_s5_enable_source_issue ? (($unsigned(capture_b3_c9_s5_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b3_c9_s5_enable_source_r0_next_q + 1'd1)) : capture_b3_c9_s5_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c9_s5_enable_source_r0_age0_q <= 1'd0;
    else capture_b3_c9_s5_enable_source_r0_age0_q <= capture_b3_c9_s5_enable_source_r0_next;
    if (!rst_n) capture_b3_c9_s5_enable_source_r0_age1_q <= 1'd0;
    else capture_b3_c9_s5_enable_source_r0_age1_q <= capture_b3_c9_s5_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c9_s7_enable_source_r0_next_q <= 3'd0;
    else capture_b3_c9_s7_enable_source_r0_next_q <= (capture_b3_c9_s7_enable_source_issue ? (($unsigned(capture_b3_c9_s7_enable_source_r0_next_q) == $unsigned(3'd4)) ? 3'd0 : (capture_b3_c9_s7_enable_source_r0_next_q + 3'd1)) : capture_b3_c9_s7_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c9_s7_enable_source_r0_age0_q <= 3'd0;
    else capture_b3_c9_s7_enable_source_r0_age0_q <= capture_b3_c9_s7_enable_source_r0_next;
    if (!rst_n) capture_b3_c9_s7_enable_source_r0_age1_q <= 3'd0;
    else capture_b3_c9_s7_enable_source_r0_age1_q <= capture_b3_c9_s7_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c9_s7_enable_source_r0_age2_q <= 3'd0;
    else capture_b3_c9_s7_enable_source_r0_age2_q <= capture_b3_c9_s7_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c9_s7_enable_source_r0_age3_q <= 3'd0;
    else capture_b3_c9_s7_enable_source_r0_age3_q <= capture_b3_c9_s7_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c9_s7_enable_source_r0_age4_q <= 3'd0;
    else capture_b3_c9_s7_enable_source_r0_age4_q <= capture_b3_c9_s7_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c9_s14_enable_source_r0_next_q <= 2'd0;
    else capture_b3_c9_s14_enable_source_r0_next_q <= (capture_b3_c9_s14_enable_source_issue ? (($unsigned(capture_b3_c9_s14_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b3_c9_s14_enable_source_r0_next_q + 2'd1)) : capture_b3_c9_s14_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c9_s14_enable_source_r0_age0_q <= 2'd0;
    else capture_b3_c9_s14_enable_source_r0_age0_q <= capture_b3_c9_s14_enable_source_r0_next;
    if (!rst_n) capture_b3_c9_s14_enable_source_r0_age1_q <= 2'd0;
    else capture_b3_c9_s14_enable_source_r0_age1_q <= capture_b3_c9_s14_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c9_s14_enable_source_r0_age2_q <= 2'd0;
    else capture_b3_c9_s14_enable_source_r0_age2_q <= capture_b3_c9_s14_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c9_s15_enable_source_r0_next_q <= 2'd0;
    else capture_b3_c9_s15_enable_source_r0_next_q <= (capture_b3_c9_s15_enable_source_issue ? (($unsigned(capture_b3_c9_s15_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b3_c9_s15_enable_source_r0_next_q + 2'd1)) : capture_b3_c9_s15_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c9_s15_enable_source_r0_age0_q <= 2'd0;
    else capture_b3_c9_s15_enable_source_r0_age0_q <= capture_b3_c9_s15_enable_source_r0_next;
    if (!rst_n) capture_b3_c9_s15_enable_source_r0_age1_q <= 2'd0;
    else capture_b3_c9_s15_enable_source_r0_age1_q <= capture_b3_c9_s15_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c9_s15_enable_source_r0_age2_q <= 2'd0;
    else capture_b3_c9_s15_enable_source_r0_age2_q <= capture_b3_c9_s15_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_next_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_next_q <= (capture_b3_c11_s2_enable_source_issue ? (($unsigned(capture_b3_c11_s2_enable_source_r0_next_q) == $unsigned(5'd21)) ? 5'd0 : (capture_b3_c11_s2_enable_source_r0_next_q + 5'd1)) : capture_b3_c11_s2_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_age0_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_age0_q <= capture_b3_c11_s2_enable_source_r0_next;
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_age1_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_age1_q <= capture_b3_c11_s2_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_age2_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_age2_q <= capture_b3_c11_s2_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_age3_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_age3_q <= capture_b3_c11_s2_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_age4_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_age4_q <= capture_b3_c11_s2_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_age5_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_age5_q <= capture_b3_c11_s2_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_age6_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_age6_q <= capture_b3_c11_s2_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_age7_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_age7_q <= capture_b3_c11_s2_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_age8_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_age8_q <= capture_b3_c11_s2_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_age9_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_age9_q <= capture_b3_c11_s2_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_age10_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_age10_q <= capture_b3_c11_s2_enable_source_r0_age9_q;
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_age11_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_age11_q <= capture_b3_c11_s2_enable_source_r0_age10_q;
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_age12_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_age12_q <= capture_b3_c11_s2_enable_source_r0_age11_q;
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_age13_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_age13_q <= capture_b3_c11_s2_enable_source_r0_age12_q;
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_age14_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_age14_q <= capture_b3_c11_s2_enable_source_r0_age13_q;
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_age15_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_age15_q <= capture_b3_c11_s2_enable_source_r0_age14_q;
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_age16_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_age16_q <= capture_b3_c11_s2_enable_source_r0_age15_q;
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_age17_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_age17_q <= capture_b3_c11_s2_enable_source_r0_age16_q;
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_age18_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_age18_q <= capture_b3_c11_s2_enable_source_r0_age17_q;
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_age19_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_age19_q <= capture_b3_c11_s2_enable_source_r0_age18_q;
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_age20_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_age20_q <= capture_b3_c11_s2_enable_source_r0_age19_q;
    if (!rst_n) capture_b3_c11_s2_enable_source_r0_age21_q <= 5'd0;
    else capture_b3_c11_s2_enable_source_r0_age21_q <= capture_b3_c11_s2_enable_source_r0_age20_q;
    if (!rst_n) capture_b3_c11_s5_enable_source_r0_next_q <= 2'd0;
    else capture_b3_c11_s5_enable_source_r0_next_q <= (capture_b3_c11_s5_enable_source_issue ? (($unsigned(capture_b3_c11_s5_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b3_c11_s5_enable_source_r0_next_q + 2'd1)) : capture_b3_c11_s5_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c11_s5_enable_source_r0_age0_q <= 2'd0;
    else capture_b3_c11_s5_enable_source_r0_age0_q <= capture_b3_c11_s5_enable_source_r0_next;
    if (!rst_n) capture_b3_c11_s5_enable_source_r0_age1_q <= 2'd0;
    else capture_b3_c11_s5_enable_source_r0_age1_q <= capture_b3_c11_s5_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c11_s5_enable_source_r0_age2_q <= 2'd0;
    else capture_b3_c11_s5_enable_source_r0_age2_q <= capture_b3_c11_s5_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c11_s6_enable_source_r0_next_q <= 2'd0;
    else capture_b3_c11_s6_enable_source_r0_next_q <= (capture_b3_c11_s6_enable_source_issue ? (($unsigned(capture_b3_c11_s6_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b3_c11_s6_enable_source_r0_next_q + 2'd1)) : capture_b3_c11_s6_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c11_s6_enable_source_r0_age0_q <= 2'd0;
    else capture_b3_c11_s6_enable_source_r0_age0_q <= capture_b3_c11_s6_enable_source_r0_next;
    if (!rst_n) capture_b3_c11_s6_enable_source_r0_age1_q <= 2'd0;
    else capture_b3_c11_s6_enable_source_r0_age1_q <= capture_b3_c11_s6_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c11_s6_enable_source_r0_age2_q <= 2'd0;
    else capture_b3_c11_s6_enable_source_r0_age2_q <= capture_b3_c11_s6_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c12_s10_enable_source_r0_next_q <= 1'd0;
    else capture_b3_c12_s10_enable_source_r0_next_q <= (capture_b3_c12_s10_enable_source_issue ? (($unsigned(capture_b3_c12_s10_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b3_c12_s10_enable_source_r0_next_q + 1'd1)) : capture_b3_c12_s10_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c12_s10_enable_source_r0_age0_q <= 1'd0;
    else capture_b3_c12_s10_enable_source_r0_age0_q <= capture_b3_c12_s10_enable_source_r0_next;
    if (!rst_n) capture_b3_c12_s10_enable_source_r0_age1_q <= 1'd0;
    else capture_b3_c12_s10_enable_source_r0_age1_q <= capture_b3_c12_s10_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c12_s11_enable_source_r0_next_q <= 1'd0;
    else capture_b3_c12_s11_enable_source_r0_next_q <= (capture_b3_c12_s11_enable_source_issue ? (($unsigned(capture_b3_c12_s11_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b3_c12_s11_enable_source_r0_next_q + 1'd1)) : capture_b3_c12_s11_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c12_s11_enable_source_r0_age0_q <= 1'd0;
    else capture_b3_c12_s11_enable_source_r0_age0_q <= capture_b3_c12_s11_enable_source_r0_next;
    if (!rst_n) capture_b3_c12_s11_enable_source_r0_age1_q <= 1'd0;
    else capture_b3_c12_s11_enable_source_r0_age1_q <= capture_b3_c12_s11_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c14_s0_enable_source_r0_next_q <= 5'd0;
    else capture_b3_c14_s0_enable_source_r0_next_q <= (capture_b3_c14_s0_enable_source_issue ? (($unsigned(capture_b3_c14_s0_enable_source_r0_next_q) == $unsigned(5'd18)) ? 5'd0 : (capture_b3_c14_s0_enable_source_r0_next_q + 5'd1)) : capture_b3_c14_s0_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c14_s0_enable_source_r0_age0_q <= 5'd0;
    else capture_b3_c14_s0_enable_source_r0_age0_q <= capture_b3_c14_s0_enable_source_r0_next;
    if (!rst_n) capture_b3_c14_s0_enable_source_r0_age1_q <= 5'd0;
    else capture_b3_c14_s0_enable_source_r0_age1_q <= capture_b3_c14_s0_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c14_s0_enable_source_r0_age2_q <= 5'd0;
    else capture_b3_c14_s0_enable_source_r0_age2_q <= capture_b3_c14_s0_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c14_s0_enable_source_r0_age3_q <= 5'd0;
    else capture_b3_c14_s0_enable_source_r0_age3_q <= capture_b3_c14_s0_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c14_s0_enable_source_r0_age4_q <= 5'd0;
    else capture_b3_c14_s0_enable_source_r0_age4_q <= capture_b3_c14_s0_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c14_s0_enable_source_r0_age5_q <= 5'd0;
    else capture_b3_c14_s0_enable_source_r0_age5_q <= capture_b3_c14_s0_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c14_s0_enable_source_r0_age6_q <= 5'd0;
    else capture_b3_c14_s0_enable_source_r0_age6_q <= capture_b3_c14_s0_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c14_s0_enable_source_r0_age7_q <= 5'd0;
    else capture_b3_c14_s0_enable_source_r0_age7_q <= capture_b3_c14_s0_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c14_s0_enable_source_r0_age8_q <= 5'd0;
    else capture_b3_c14_s0_enable_source_r0_age8_q <= capture_b3_c14_s0_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c14_s0_enable_source_r0_age9_q <= 5'd0;
    else capture_b3_c14_s0_enable_source_r0_age9_q <= capture_b3_c14_s0_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c14_s0_enable_source_r0_age10_q <= 5'd0;
    else capture_b3_c14_s0_enable_source_r0_age10_q <= capture_b3_c14_s0_enable_source_r0_age9_q;
    if (!rst_n) capture_b3_c14_s0_enable_source_r0_age11_q <= 5'd0;
    else capture_b3_c14_s0_enable_source_r0_age11_q <= capture_b3_c14_s0_enable_source_r0_age10_q;
    if (!rst_n) capture_b3_c14_s0_enable_source_r0_age12_q <= 5'd0;
    else capture_b3_c14_s0_enable_source_r0_age12_q <= capture_b3_c14_s0_enable_source_r0_age11_q;
    if (!rst_n) capture_b3_c14_s0_enable_source_r0_age13_q <= 5'd0;
    else capture_b3_c14_s0_enable_source_r0_age13_q <= capture_b3_c14_s0_enable_source_r0_age12_q;
    if (!rst_n) capture_b3_c14_s0_enable_source_r0_age14_q <= 5'd0;
    else capture_b3_c14_s0_enable_source_r0_age14_q <= capture_b3_c14_s0_enable_source_r0_age13_q;
    if (!rst_n) capture_b3_c14_s0_enable_source_r0_age15_q <= 5'd0;
    else capture_b3_c14_s0_enable_source_r0_age15_q <= capture_b3_c14_s0_enable_source_r0_age14_q;
    if (!rst_n) capture_b3_c14_s0_enable_source_r0_age16_q <= 5'd0;
    else capture_b3_c14_s0_enable_source_r0_age16_q <= capture_b3_c14_s0_enable_source_r0_age15_q;
    if (!rst_n) capture_b3_c14_s0_enable_source_r0_age17_q <= 5'd0;
    else capture_b3_c14_s0_enable_source_r0_age17_q <= capture_b3_c14_s0_enable_source_r0_age16_q;
    if (!rst_n) capture_b3_c14_s0_enable_source_r0_age18_q <= 5'd0;
    else capture_b3_c14_s0_enable_source_r0_age18_q <= capture_b3_c14_s0_enable_source_r0_age17_q;
    if (!rst_n) capture_b3_c14_s3_enable_source_r0_next_q <= 1'd0;
    else capture_b3_c14_s3_enable_source_r0_next_q <= (capture_b3_c14_s3_enable_source_issue ? (($unsigned(capture_b3_c14_s3_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b3_c14_s3_enable_source_r0_next_q + 1'd1)) : capture_b3_c14_s3_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c14_s3_enable_source_r0_age0_q <= 1'd0;
    else capture_b3_c14_s3_enable_source_r0_age0_q <= capture_b3_c14_s3_enable_source_r0_next;
    if (!rst_n) capture_b3_c14_s3_enable_source_r0_age1_q <= 1'd0;
    else capture_b3_c14_s3_enable_source_r0_age1_q <= capture_b3_c14_s3_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c14_s4_enable_source_r0_next_q <= 2'd0;
    else capture_b3_c14_s4_enable_source_r0_next_q <= (capture_b3_c14_s4_enable_source_issue ? (($unsigned(capture_b3_c14_s4_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b3_c14_s4_enable_source_r0_next_q + 2'd1)) : capture_b3_c14_s4_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c14_s4_enable_source_r0_age0_q <= 2'd0;
    else capture_b3_c14_s4_enable_source_r0_age0_q <= capture_b3_c14_s4_enable_source_r0_next;
    if (!rst_n) capture_b3_c14_s4_enable_source_r0_age1_q <= 2'd0;
    else capture_b3_c14_s4_enable_source_r0_age1_q <= capture_b3_c14_s4_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c14_s4_enable_source_r0_age2_q <= 2'd0;
    else capture_b3_c14_s4_enable_source_r0_age2_q <= capture_b3_c14_s4_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c14_s8_enable_source_r0_next_q <= 4'd0;
    else capture_b3_c14_s8_enable_source_r0_next_q <= (capture_b3_c14_s8_enable_source_issue ? (($unsigned(capture_b3_c14_s8_enable_source_r0_next_q) == $unsigned(4'd15)) ? 4'd0 : (capture_b3_c14_s8_enable_source_r0_next_q + 4'd1)) : capture_b3_c14_s8_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c14_s8_enable_source_r0_age0_q <= 4'd0;
    else capture_b3_c14_s8_enable_source_r0_age0_q <= capture_b3_c14_s8_enable_source_r0_next;
    if (!rst_n) capture_b3_c14_s8_enable_source_r0_age1_q <= 4'd0;
    else capture_b3_c14_s8_enable_source_r0_age1_q <= capture_b3_c14_s8_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c14_s8_enable_source_r0_age2_q <= 4'd0;
    else capture_b3_c14_s8_enable_source_r0_age2_q <= capture_b3_c14_s8_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c14_s8_enable_source_r0_age3_q <= 4'd0;
    else capture_b3_c14_s8_enable_source_r0_age3_q <= capture_b3_c14_s8_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c14_s8_enable_source_r0_age4_q <= 4'd0;
    else capture_b3_c14_s8_enable_source_r0_age4_q <= capture_b3_c14_s8_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c14_s8_enable_source_r0_age5_q <= 4'd0;
    else capture_b3_c14_s8_enable_source_r0_age5_q <= capture_b3_c14_s8_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c14_s8_enable_source_r0_age6_q <= 4'd0;
    else capture_b3_c14_s8_enable_source_r0_age6_q <= capture_b3_c14_s8_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c14_s8_enable_source_r0_age7_q <= 4'd0;
    else capture_b3_c14_s8_enable_source_r0_age7_q <= capture_b3_c14_s8_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c14_s8_enable_source_r0_age8_q <= 4'd0;
    else capture_b3_c14_s8_enable_source_r0_age8_q <= capture_b3_c14_s8_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c14_s8_enable_source_r0_age9_q <= 4'd0;
    else capture_b3_c14_s8_enable_source_r0_age9_q <= capture_b3_c14_s8_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c14_s8_enable_source_r0_age10_q <= 4'd0;
    else capture_b3_c14_s8_enable_source_r0_age10_q <= capture_b3_c14_s8_enable_source_r0_age9_q;
    if (!rst_n) capture_b3_c14_s8_enable_source_r0_age11_q <= 4'd0;
    else capture_b3_c14_s8_enable_source_r0_age11_q <= capture_b3_c14_s8_enable_source_r0_age10_q;
    if (!rst_n) capture_b3_c14_s8_enable_source_r0_age12_q <= 4'd0;
    else capture_b3_c14_s8_enable_source_r0_age12_q <= capture_b3_c14_s8_enable_source_r0_age11_q;
    if (!rst_n) capture_b3_c14_s8_enable_source_r0_age13_q <= 4'd0;
    else capture_b3_c14_s8_enable_source_r0_age13_q <= capture_b3_c14_s8_enable_source_r0_age12_q;
    if (!rst_n) capture_b3_c14_s8_enable_source_r0_age14_q <= 4'd0;
    else capture_b3_c14_s8_enable_source_r0_age14_q <= capture_b3_c14_s8_enable_source_r0_age13_q;
    if (!rst_n) capture_b3_c14_s8_enable_source_r0_age15_q <= 4'd0;
    else capture_b3_c14_s8_enable_source_r0_age15_q <= capture_b3_c14_s8_enable_source_r0_age14_q;
    if (!rst_n) capture_b3_c14_s15_enable_source_r0_next_q <= 2'd0;
    else capture_b3_c14_s15_enable_source_r0_next_q <= (capture_b3_c14_s15_enable_source_issue ? (($unsigned(capture_b3_c14_s15_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b3_c14_s15_enable_source_r0_next_q + 2'd1)) : capture_b3_c14_s15_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c14_s15_enable_source_r0_age0_q <= 2'd0;
    else capture_b3_c14_s15_enable_source_r0_age0_q <= capture_b3_c14_s15_enable_source_r0_next;
    if (!rst_n) capture_b3_c14_s15_enable_source_r0_age1_q <= 2'd0;
    else capture_b3_c14_s15_enable_source_r0_age1_q <= capture_b3_c14_s15_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c14_s15_enable_source_r0_age2_q <= 2'd0;
    else capture_b3_c14_s15_enable_source_r0_age2_q <= capture_b3_c14_s15_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c14_s16_enable_source_r0_next_q <= 2'd0;
    else capture_b3_c14_s16_enable_source_r0_next_q <= (capture_b3_c14_s16_enable_source_issue ? (($unsigned(capture_b3_c14_s16_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b3_c14_s16_enable_source_r0_next_q + 2'd1)) : capture_b3_c14_s16_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c14_s16_enable_source_r0_age0_q <= 2'd0;
    else capture_b3_c14_s16_enable_source_r0_age0_q <= capture_b3_c14_s16_enable_source_r0_next;
    if (!rst_n) capture_b3_c14_s16_enable_source_r0_age1_q <= 2'd0;
    else capture_b3_c14_s16_enable_source_r0_age1_q <= capture_b3_c14_s16_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c14_s16_enable_source_r0_age2_q <= 2'd0;
    else capture_b3_c14_s16_enable_source_r0_age2_q <= capture_b3_c14_s16_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c16_s3_enable_source_r0_next_q <= 5'd0;
    else capture_b3_c16_s3_enable_source_r0_next_q <= (capture_b3_c16_s3_enable_source_issue ? (($unsigned(capture_b3_c16_s3_enable_source_r0_next_q) == $unsigned(5'd16)) ? 5'd0 : (capture_b3_c16_s3_enable_source_r0_next_q + 5'd1)) : capture_b3_c16_s3_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c16_s3_enable_source_r0_age0_q <= 5'd0;
    else capture_b3_c16_s3_enable_source_r0_age0_q <= capture_b3_c16_s3_enable_source_r0_next;
    if (!rst_n) capture_b3_c16_s3_enable_source_r0_age1_q <= 5'd0;
    else capture_b3_c16_s3_enable_source_r0_age1_q <= capture_b3_c16_s3_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c16_s3_enable_source_r0_age2_q <= 5'd0;
    else capture_b3_c16_s3_enable_source_r0_age2_q <= capture_b3_c16_s3_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c16_s3_enable_source_r0_age3_q <= 5'd0;
    else capture_b3_c16_s3_enable_source_r0_age3_q <= capture_b3_c16_s3_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c16_s3_enable_source_r0_age4_q <= 5'd0;
    else capture_b3_c16_s3_enable_source_r0_age4_q <= capture_b3_c16_s3_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c16_s3_enable_source_r0_age5_q <= 5'd0;
    else capture_b3_c16_s3_enable_source_r0_age5_q <= capture_b3_c16_s3_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c16_s3_enable_source_r0_age6_q <= 5'd0;
    else capture_b3_c16_s3_enable_source_r0_age6_q <= capture_b3_c16_s3_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c16_s3_enable_source_r0_age7_q <= 5'd0;
    else capture_b3_c16_s3_enable_source_r0_age7_q <= capture_b3_c16_s3_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c16_s3_enable_source_r0_age8_q <= 5'd0;
    else capture_b3_c16_s3_enable_source_r0_age8_q <= capture_b3_c16_s3_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c16_s3_enable_source_r0_age9_q <= 5'd0;
    else capture_b3_c16_s3_enable_source_r0_age9_q <= capture_b3_c16_s3_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c16_s3_enable_source_r0_age10_q <= 5'd0;
    else capture_b3_c16_s3_enable_source_r0_age10_q <= capture_b3_c16_s3_enable_source_r0_age9_q;
    if (!rst_n) capture_b3_c16_s3_enable_source_r0_age11_q <= 5'd0;
    else capture_b3_c16_s3_enable_source_r0_age11_q <= capture_b3_c16_s3_enable_source_r0_age10_q;
    if (!rst_n) capture_b3_c16_s3_enable_source_r0_age12_q <= 5'd0;
    else capture_b3_c16_s3_enable_source_r0_age12_q <= capture_b3_c16_s3_enable_source_r0_age11_q;
    if (!rst_n) capture_b3_c16_s3_enable_source_r0_age13_q <= 5'd0;
    else capture_b3_c16_s3_enable_source_r0_age13_q <= capture_b3_c16_s3_enable_source_r0_age12_q;
    if (!rst_n) capture_b3_c16_s3_enable_source_r0_age14_q <= 5'd0;
    else capture_b3_c16_s3_enable_source_r0_age14_q <= capture_b3_c16_s3_enable_source_r0_age13_q;
    if (!rst_n) capture_b3_c16_s3_enable_source_r0_age15_q <= 5'd0;
    else capture_b3_c16_s3_enable_source_r0_age15_q <= capture_b3_c16_s3_enable_source_r0_age14_q;
    if (!rst_n) capture_b3_c16_s3_enable_source_r0_age16_q <= 5'd0;
    else capture_b3_c16_s3_enable_source_r0_age16_q <= capture_b3_c16_s3_enable_source_r0_age15_q;
    if (!rst_n) capture_b3_c16_s6_enable_source_r0_next_q <= 2'd0;
    else capture_b3_c16_s6_enable_source_r0_next_q <= (capture_b3_c16_s6_enable_source_issue ? (($unsigned(capture_b3_c16_s6_enable_source_r0_next_q) == $unsigned(2'd3)) ? 2'd0 : (capture_b3_c16_s6_enable_source_r0_next_q + 2'd1)) : capture_b3_c16_s6_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c16_s6_enable_source_r0_age0_q <= 2'd0;
    else capture_b3_c16_s6_enable_source_r0_age0_q <= capture_b3_c16_s6_enable_source_r0_next;
    if (!rst_n) capture_b3_c16_s6_enable_source_r0_age1_q <= 2'd0;
    else capture_b3_c16_s6_enable_source_r0_age1_q <= capture_b3_c16_s6_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c16_s6_enable_source_r0_age2_q <= 2'd0;
    else capture_b3_c16_s6_enable_source_r0_age2_q <= capture_b3_c16_s6_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c16_s6_enable_source_r0_age3_q <= 2'd0;
    else capture_b3_c16_s6_enable_source_r0_age3_q <= capture_b3_c16_s6_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c17_s0_enable_source_r0_next_q <= 2'd0;
    else capture_b3_c17_s0_enable_source_r0_next_q <= (capture_b3_c17_s0_enable_source_issue ? (($unsigned(capture_b3_c17_s0_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b3_c17_s0_enable_source_r0_next_q + 2'd1)) : capture_b3_c17_s0_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c17_s0_enable_source_r0_age0_q <= 2'd0;
    else capture_b3_c17_s0_enable_source_r0_age0_q <= capture_b3_c17_s0_enable_source_r0_next;
    if (!rst_n) capture_b3_c17_s0_enable_source_r0_age1_q <= 2'd0;
    else capture_b3_c17_s0_enable_source_r0_age1_q <= capture_b3_c17_s0_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c17_s0_enable_source_r0_age2_q <= 2'd0;
    else capture_b3_c17_s0_enable_source_r0_age2_q <= capture_b3_c17_s0_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c17_s10_enable_source_r0_next_q <= 2'd0;
    else capture_b3_c17_s10_enable_source_r0_next_q <= (capture_b3_c17_s10_enable_source_issue ? (($unsigned(capture_b3_c17_s10_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b3_c17_s10_enable_source_r0_next_q + 2'd1)) : capture_b3_c17_s10_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c17_s10_enable_source_r0_age0_q <= 2'd0;
    else capture_b3_c17_s10_enable_source_r0_age0_q <= capture_b3_c17_s10_enable_source_r0_next;
    if (!rst_n) capture_b3_c17_s10_enable_source_r0_age1_q <= 2'd0;
    else capture_b3_c17_s10_enable_source_r0_age1_q <= capture_b3_c17_s10_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c17_s10_enable_source_r0_age2_q <= 2'd0;
    else capture_b3_c17_s10_enable_source_r0_age2_q <= capture_b3_c17_s10_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c17_s11_enable_source_r0_next_q <= 2'd0;
    else capture_b3_c17_s11_enable_source_r0_next_q <= (capture_b3_c17_s11_enable_source_issue ? (($unsigned(capture_b3_c17_s11_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b3_c17_s11_enable_source_r0_next_q + 2'd1)) : capture_b3_c17_s11_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c17_s11_enable_source_r0_age0_q <= 2'd0;
    else capture_b3_c17_s11_enable_source_r0_age0_q <= capture_b3_c17_s11_enable_source_r0_next;
    if (!rst_n) capture_b3_c17_s11_enable_source_r0_age1_q <= 2'd0;
    else capture_b3_c17_s11_enable_source_r0_age1_q <= capture_b3_c17_s11_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c17_s11_enable_source_r0_age2_q <= 2'd0;
    else capture_b3_c17_s11_enable_source_r0_age2_q <= capture_b3_c17_s11_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c19_s3_enable_source_r0_next_q <= 4'd0;
    else capture_b3_c19_s3_enable_source_r0_next_q <= (capture_b3_c19_s3_enable_source_issue ? (($unsigned(capture_b3_c19_s3_enable_source_r0_next_q) == $unsigned(4'd14)) ? 4'd0 : (capture_b3_c19_s3_enable_source_r0_next_q + 4'd1)) : capture_b3_c19_s3_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c19_s3_enable_source_r0_age0_q <= 4'd0;
    else capture_b3_c19_s3_enable_source_r0_age0_q <= capture_b3_c19_s3_enable_source_r0_next;
    if (!rst_n) capture_b3_c19_s3_enable_source_r0_age1_q <= 4'd0;
    else capture_b3_c19_s3_enable_source_r0_age1_q <= capture_b3_c19_s3_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c19_s3_enable_source_r0_age2_q <= 4'd0;
    else capture_b3_c19_s3_enable_source_r0_age2_q <= capture_b3_c19_s3_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c19_s3_enable_source_r0_age3_q <= 4'd0;
    else capture_b3_c19_s3_enable_source_r0_age3_q <= capture_b3_c19_s3_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c19_s3_enable_source_r0_age4_q <= 4'd0;
    else capture_b3_c19_s3_enable_source_r0_age4_q <= capture_b3_c19_s3_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c19_s3_enable_source_r0_age5_q <= 4'd0;
    else capture_b3_c19_s3_enable_source_r0_age5_q <= capture_b3_c19_s3_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c19_s3_enable_source_r0_age6_q <= 4'd0;
    else capture_b3_c19_s3_enable_source_r0_age6_q <= capture_b3_c19_s3_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c19_s3_enable_source_r0_age7_q <= 4'd0;
    else capture_b3_c19_s3_enable_source_r0_age7_q <= capture_b3_c19_s3_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c19_s3_enable_source_r0_age8_q <= 4'd0;
    else capture_b3_c19_s3_enable_source_r0_age8_q <= capture_b3_c19_s3_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c19_s3_enable_source_r0_age9_q <= 4'd0;
    else capture_b3_c19_s3_enable_source_r0_age9_q <= capture_b3_c19_s3_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c19_s3_enable_source_r0_age10_q <= 4'd0;
    else capture_b3_c19_s3_enable_source_r0_age10_q <= capture_b3_c19_s3_enable_source_r0_age9_q;
    if (!rst_n) capture_b3_c19_s3_enable_source_r0_age11_q <= 4'd0;
    else capture_b3_c19_s3_enable_source_r0_age11_q <= capture_b3_c19_s3_enable_source_r0_age10_q;
    if (!rst_n) capture_b3_c19_s3_enable_source_r0_age12_q <= 4'd0;
    else capture_b3_c19_s3_enable_source_r0_age12_q <= capture_b3_c19_s3_enable_source_r0_age11_q;
    if (!rst_n) capture_b3_c19_s3_enable_source_r0_age13_q <= 4'd0;
    else capture_b3_c19_s3_enable_source_r0_age13_q <= capture_b3_c19_s3_enable_source_r0_age12_q;
    if (!rst_n) capture_b3_c19_s3_enable_source_r0_age14_q <= 4'd0;
    else capture_b3_c19_s3_enable_source_r0_age14_q <= capture_b3_c19_s3_enable_source_r0_age13_q;
    if (!rst_n) capture_b3_c19_s6_enable_source_r0_next_q <= 2'd0;
    else capture_b3_c19_s6_enable_source_r0_next_q <= (capture_b3_c19_s6_enable_source_issue ? (($unsigned(capture_b3_c19_s6_enable_source_r0_next_q) == $unsigned(2'd3)) ? 2'd0 : (capture_b3_c19_s6_enable_source_r0_next_q + 2'd1)) : capture_b3_c19_s6_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c19_s6_enable_source_r0_age0_q <= 2'd0;
    else capture_b3_c19_s6_enable_source_r0_age0_q <= capture_b3_c19_s6_enable_source_r0_next;
    if (!rst_n) capture_b3_c19_s6_enable_source_r0_age1_q <= 2'd0;
    else capture_b3_c19_s6_enable_source_r0_age1_q <= capture_b3_c19_s6_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c19_s6_enable_source_r0_age2_q <= 2'd0;
    else capture_b3_c19_s6_enable_source_r0_age2_q <= capture_b3_c19_s6_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c19_s6_enable_source_r0_age3_q <= 2'd0;
    else capture_b3_c19_s6_enable_source_r0_age3_q <= capture_b3_c19_s6_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c20_s0_enable_source_r0_next_q <= 2'd0;
    else capture_b3_c20_s0_enable_source_r0_next_q <= (capture_b3_c20_s0_enable_source_issue ? (($unsigned(capture_b3_c20_s0_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b3_c20_s0_enable_source_r0_next_q + 2'd1)) : capture_b3_c20_s0_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c20_s0_enable_source_r0_age0_q <= 2'd0;
    else capture_b3_c20_s0_enable_source_r0_age0_q <= capture_b3_c20_s0_enable_source_r0_next;
    if (!rst_n) capture_b3_c20_s0_enable_source_r0_age1_q <= 2'd0;
    else capture_b3_c20_s0_enable_source_r0_age1_q <= capture_b3_c20_s0_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c20_s0_enable_source_r0_age2_q <= 2'd0;
    else capture_b3_c20_s0_enable_source_r0_age2_q <= capture_b3_c20_s0_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c20_s4_enable_source_r0_next_q <= 4'd0;
    else capture_b3_c20_s4_enable_source_r0_next_q <= (capture_b3_c20_s4_enable_source_issue ? (($unsigned(capture_b3_c20_s4_enable_source_r0_next_q) == $unsigned(4'd9)) ? 4'd0 : (capture_b3_c20_s4_enable_source_r0_next_q + 4'd1)) : capture_b3_c20_s4_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c20_s4_enable_source_r0_age0_q <= 4'd0;
    else capture_b3_c20_s4_enable_source_r0_age0_q <= capture_b3_c20_s4_enable_source_r0_next;
    if (!rst_n) capture_b3_c20_s4_enable_source_r0_age1_q <= 4'd0;
    else capture_b3_c20_s4_enable_source_r0_age1_q <= capture_b3_c20_s4_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c20_s4_enable_source_r0_age2_q <= 4'd0;
    else capture_b3_c20_s4_enable_source_r0_age2_q <= capture_b3_c20_s4_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c20_s4_enable_source_r0_age3_q <= 4'd0;
    else capture_b3_c20_s4_enable_source_r0_age3_q <= capture_b3_c20_s4_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c20_s4_enable_source_r0_age4_q <= 4'd0;
    else capture_b3_c20_s4_enable_source_r0_age4_q <= capture_b3_c20_s4_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c20_s4_enable_source_r0_age5_q <= 4'd0;
    else capture_b3_c20_s4_enable_source_r0_age5_q <= capture_b3_c20_s4_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c20_s4_enable_source_r0_age6_q <= 4'd0;
    else capture_b3_c20_s4_enable_source_r0_age6_q <= capture_b3_c20_s4_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c20_s4_enable_source_r0_age7_q <= 4'd0;
    else capture_b3_c20_s4_enable_source_r0_age7_q <= capture_b3_c20_s4_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c20_s4_enable_source_r0_age8_q <= 4'd0;
    else capture_b3_c20_s4_enable_source_r0_age8_q <= capture_b3_c20_s4_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c20_s4_enable_source_r0_age9_q <= 4'd0;
    else capture_b3_c20_s4_enable_source_r0_age9_q <= capture_b3_c20_s4_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c20_s11_enable_source_r0_next_q <= 2'd0;
    else capture_b3_c20_s11_enable_source_r0_next_q <= (capture_b3_c20_s11_enable_source_issue ? (($unsigned(capture_b3_c20_s11_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b3_c20_s11_enable_source_r0_next_q + 2'd1)) : capture_b3_c20_s11_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c20_s11_enable_source_r0_age0_q <= 2'd0;
    else capture_b3_c20_s11_enable_source_r0_age0_q <= capture_b3_c20_s11_enable_source_r0_next;
    if (!rst_n) capture_b3_c20_s11_enable_source_r0_age1_q <= 2'd0;
    else capture_b3_c20_s11_enable_source_r0_age1_q <= capture_b3_c20_s11_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c20_s11_enable_source_r0_age2_q <= 2'd0;
    else capture_b3_c20_s11_enable_source_r0_age2_q <= capture_b3_c20_s11_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c20_s12_enable_source_r0_next_q <= 2'd0;
    else capture_b3_c20_s12_enable_source_r0_next_q <= (capture_b3_c20_s12_enable_source_issue ? (($unsigned(capture_b3_c20_s12_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b3_c20_s12_enable_source_r0_next_q + 2'd1)) : capture_b3_c20_s12_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c20_s12_enable_source_r0_age0_q <= 2'd0;
    else capture_b3_c20_s12_enable_source_r0_age0_q <= capture_b3_c20_s12_enable_source_r0_next;
    if (!rst_n) capture_b3_c20_s12_enable_source_r0_age1_q <= 2'd0;
    else capture_b3_c20_s12_enable_source_r0_age1_q <= capture_b3_c20_s12_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c20_s12_enable_source_r0_age2_q <= 2'd0;
    else capture_b3_c20_s12_enable_source_r0_age2_q <= capture_b3_c20_s12_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c23_s0_enable_source_r0_next_q <= 4'd0;
    else capture_b3_c23_s0_enable_source_r0_next_q <= (capture_b3_c23_s0_enable_source_issue ? (($unsigned(capture_b3_c23_s0_enable_source_r0_next_q) == $unsigned(4'd10)) ? 4'd0 : (capture_b3_c23_s0_enable_source_r0_next_q + 4'd1)) : capture_b3_c23_s0_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c23_s0_enable_source_r0_age0_q <= 4'd0;
    else capture_b3_c23_s0_enable_source_r0_age0_q <= capture_b3_c23_s0_enable_source_r0_next;
    if (!rst_n) capture_b3_c23_s0_enable_source_r0_age1_q <= 4'd0;
    else capture_b3_c23_s0_enable_source_r0_age1_q <= capture_b3_c23_s0_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c23_s0_enable_source_r0_age2_q <= 4'd0;
    else capture_b3_c23_s0_enable_source_r0_age2_q <= capture_b3_c23_s0_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c23_s0_enable_source_r0_age3_q <= 4'd0;
    else capture_b3_c23_s0_enable_source_r0_age3_q <= capture_b3_c23_s0_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c23_s0_enable_source_r0_age4_q <= 4'd0;
    else capture_b3_c23_s0_enable_source_r0_age4_q <= capture_b3_c23_s0_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c23_s0_enable_source_r0_age5_q <= 4'd0;
    else capture_b3_c23_s0_enable_source_r0_age5_q <= capture_b3_c23_s0_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c23_s0_enable_source_r0_age6_q <= 4'd0;
    else capture_b3_c23_s0_enable_source_r0_age6_q <= capture_b3_c23_s0_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c23_s0_enable_source_r0_age7_q <= 4'd0;
    else capture_b3_c23_s0_enable_source_r0_age7_q <= capture_b3_c23_s0_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c23_s0_enable_source_r0_age8_q <= 4'd0;
    else capture_b3_c23_s0_enable_source_r0_age8_q <= capture_b3_c23_s0_enable_source_r0_age7_q;
    if (!rst_n) capture_b3_c23_s0_enable_source_r0_age9_q <= 4'd0;
    else capture_b3_c23_s0_enable_source_r0_age9_q <= capture_b3_c23_s0_enable_source_r0_age8_q;
    if (!rst_n) capture_b3_c23_s0_enable_source_r0_age10_q <= 4'd0;
    else capture_b3_c23_s0_enable_source_r0_age10_q <= capture_b3_c23_s0_enable_source_r0_age9_q;
    if (!rst_n) capture_b3_c23_s3_enable_source_r0_next_q <= 3'd0;
    else capture_b3_c23_s3_enable_source_r0_next_q <= (capture_b3_c23_s3_enable_source_issue ? (($unsigned(capture_b3_c23_s3_enable_source_r0_next_q) == $unsigned(3'd6)) ? 3'd0 : (capture_b3_c23_s3_enable_source_r0_next_q + 3'd1)) : capture_b3_c23_s3_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c23_s3_enable_source_r0_age0_q <= 3'd0;
    else capture_b3_c23_s3_enable_source_r0_age0_q <= capture_b3_c23_s3_enable_source_r0_next;
    if (!rst_n) capture_b3_c23_s3_enable_source_r0_age1_q <= 3'd0;
    else capture_b3_c23_s3_enable_source_r0_age1_q <= capture_b3_c23_s3_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c23_s3_enable_source_r0_age2_q <= 3'd0;
    else capture_b3_c23_s3_enable_source_r0_age2_q <= capture_b3_c23_s3_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c23_s3_enable_source_r0_age3_q <= 3'd0;
    else capture_b3_c23_s3_enable_source_r0_age3_q <= capture_b3_c23_s3_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c23_s3_enable_source_r0_age4_q <= 3'd0;
    else capture_b3_c23_s3_enable_source_r0_age4_q <= capture_b3_c23_s3_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c23_s3_enable_source_r0_age5_q <= 3'd0;
    else capture_b3_c23_s3_enable_source_r0_age5_q <= capture_b3_c23_s3_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c23_s3_enable_source_r0_age6_q <= 3'd0;
    else capture_b3_c23_s3_enable_source_r0_age6_q <= capture_b3_c23_s3_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c23_s4_enable_source_r0_next_q <= 2'd0;
    else capture_b3_c23_s4_enable_source_r0_next_q <= (capture_b3_c23_s4_enable_source_issue ? (($unsigned(capture_b3_c23_s4_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b3_c23_s4_enable_source_r0_next_q + 2'd1)) : capture_b3_c23_s4_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c23_s4_enable_source_r0_age0_q <= 2'd0;
    else capture_b3_c23_s4_enable_source_r0_age0_q <= capture_b3_c23_s4_enable_source_r0_next;
    if (!rst_n) capture_b3_c23_s4_enable_source_r0_age1_q <= 2'd0;
    else capture_b3_c23_s4_enable_source_r0_age1_q <= capture_b3_c23_s4_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c23_s4_enable_source_r0_age2_q <= 2'd0;
    else capture_b3_c23_s4_enable_source_r0_age2_q <= capture_b3_c23_s4_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c23_s13_enable_source_r0_next_q <= 2'd0;
    else capture_b3_c23_s13_enable_source_r0_next_q <= (capture_b3_c23_s13_enable_source_issue ? (($unsigned(capture_b3_c23_s13_enable_source_r0_next_q) == $unsigned(2'd3)) ? 2'd0 : (capture_b3_c23_s13_enable_source_r0_next_q + 2'd1)) : capture_b3_c23_s13_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c23_s13_enable_source_r0_age0_q <= 2'd0;
    else capture_b3_c23_s13_enable_source_r0_age0_q <= capture_b3_c23_s13_enable_source_r0_next;
    if (!rst_n) capture_b3_c23_s13_enable_source_r0_age1_q <= 2'd0;
    else capture_b3_c23_s13_enable_source_r0_age1_q <= capture_b3_c23_s13_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c23_s13_enable_source_r0_age2_q <= 2'd0;
    else capture_b3_c23_s13_enable_source_r0_age2_q <= capture_b3_c23_s13_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c23_s13_enable_source_r0_age3_q <= 2'd0;
    else capture_b3_c23_s13_enable_source_r0_age3_q <= capture_b3_c23_s13_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c23_s14_enable_source_r0_next_q <= 2'd0;
    else capture_b3_c23_s14_enable_source_r0_next_q <= (capture_b3_c23_s14_enable_source_issue ? (($unsigned(capture_b3_c23_s14_enable_source_r0_next_q) == $unsigned(2'd3)) ? 2'd0 : (capture_b3_c23_s14_enable_source_r0_next_q + 2'd1)) : capture_b3_c23_s14_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c23_s14_enable_source_r0_age0_q <= 2'd0;
    else capture_b3_c23_s14_enable_source_r0_age0_q <= capture_b3_c23_s14_enable_source_r0_next;
    if (!rst_n) capture_b3_c23_s14_enable_source_r0_age1_q <= 2'd0;
    else capture_b3_c23_s14_enable_source_r0_age1_q <= capture_b3_c23_s14_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c23_s14_enable_source_r0_age2_q <= 2'd0;
    else capture_b3_c23_s14_enable_source_r0_age2_q <= capture_b3_c23_s14_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c23_s14_enable_source_r0_age3_q <= 2'd0;
    else capture_b3_c23_s14_enable_source_r0_age3_q <= capture_b3_c23_s14_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c26_s2_enable_source_r0_next_q <= 3'd0;
    else capture_b3_c26_s2_enable_source_r0_next_q <= (capture_b3_c26_s2_enable_source_issue ? (($unsigned(capture_b3_c26_s2_enable_source_r0_next_q) == $unsigned(3'd7)) ? 3'd0 : (capture_b3_c26_s2_enable_source_r0_next_q + 3'd1)) : capture_b3_c26_s2_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c26_s2_enable_source_r0_age0_q <= 3'd0;
    else capture_b3_c26_s2_enable_source_r0_age0_q <= capture_b3_c26_s2_enable_source_r0_next;
    if (!rst_n) capture_b3_c26_s2_enable_source_r0_age1_q <= 3'd0;
    else capture_b3_c26_s2_enable_source_r0_age1_q <= capture_b3_c26_s2_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c26_s2_enable_source_r0_age2_q <= 3'd0;
    else capture_b3_c26_s2_enable_source_r0_age2_q <= capture_b3_c26_s2_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c26_s2_enable_source_r0_age3_q <= 3'd0;
    else capture_b3_c26_s2_enable_source_r0_age3_q <= capture_b3_c26_s2_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c26_s2_enable_source_r0_age4_q <= 3'd0;
    else capture_b3_c26_s2_enable_source_r0_age4_q <= capture_b3_c26_s2_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c26_s2_enable_source_r0_age5_q <= 3'd0;
    else capture_b3_c26_s2_enable_source_r0_age5_q <= capture_b3_c26_s2_enable_source_r0_age4_q;
    if (!rst_n) capture_b3_c26_s2_enable_source_r0_age6_q <= 3'd0;
    else capture_b3_c26_s2_enable_source_r0_age6_q <= capture_b3_c26_s2_enable_source_r0_age5_q;
    if (!rst_n) capture_b3_c26_s2_enable_source_r0_age7_q <= 3'd0;
    else capture_b3_c26_s2_enable_source_r0_age7_q <= capture_b3_c26_s2_enable_source_r0_age6_q;
    if (!rst_n) capture_b3_c26_s5_enable_source_r0_next_q <= 2'd0;
    else capture_b3_c26_s5_enable_source_r0_next_q <= (capture_b3_c26_s5_enable_source_issue ? (($unsigned(capture_b3_c26_s5_enable_source_r0_next_q) == $unsigned(2'd3)) ? 2'd0 : (capture_b3_c26_s5_enable_source_r0_next_q + 2'd1)) : capture_b3_c26_s5_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c26_s5_enable_source_r0_age0_q <= 2'd0;
    else capture_b3_c26_s5_enable_source_r0_age0_q <= capture_b3_c26_s5_enable_source_r0_next;
    if (!rst_n) capture_b3_c26_s5_enable_source_r0_age1_q <= 2'd0;
    else capture_b3_c26_s5_enable_source_r0_age1_q <= capture_b3_c26_s5_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c26_s5_enable_source_r0_age2_q <= 2'd0;
    else capture_b3_c26_s5_enable_source_r0_age2_q <= capture_b3_c26_s5_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c26_s5_enable_source_r0_age3_q <= 2'd0;
    else capture_b3_c26_s5_enable_source_r0_age3_q <= capture_b3_c26_s5_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c27_s10_enable_source_r0_next_q <= 2'd0;
    else capture_b3_c27_s10_enable_source_r0_next_q <= (capture_b3_c27_s10_enable_source_issue ? (($unsigned(capture_b3_c27_s10_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b3_c27_s10_enable_source_r0_next_q + 2'd1)) : capture_b3_c27_s10_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c27_s10_enable_source_r0_age0_q <= 2'd0;
    else capture_b3_c27_s10_enable_source_r0_age0_q <= capture_b3_c27_s10_enable_source_r0_next;
    if (!rst_n) capture_b3_c27_s10_enable_source_r0_age1_q <= 2'd0;
    else capture_b3_c27_s10_enable_source_r0_age1_q <= capture_b3_c27_s10_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c27_s10_enable_source_r0_age2_q <= 2'd0;
    else capture_b3_c27_s10_enable_source_r0_age2_q <= capture_b3_c27_s10_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c27_s11_enable_source_r0_next_q <= 2'd0;
    else capture_b3_c27_s11_enable_source_r0_next_q <= (capture_b3_c27_s11_enable_source_issue ? (($unsigned(capture_b3_c27_s11_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b3_c27_s11_enable_source_r0_next_q + 2'd1)) : capture_b3_c27_s11_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c27_s11_enable_source_r0_age0_q <= 2'd0;
    else capture_b3_c27_s11_enable_source_r0_age0_q <= capture_b3_c27_s11_enable_source_r0_next;
    if (!rst_n) capture_b3_c27_s11_enable_source_r0_age1_q <= 2'd0;
    else capture_b3_c27_s11_enable_source_r0_age1_q <= capture_b3_c27_s11_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c27_s11_enable_source_r0_age2_q <= 2'd0;
    else capture_b3_c27_s11_enable_source_r0_age2_q <= capture_b3_c27_s11_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c30_s1_enable_source_r0_next_q <= 2'd0;
    else capture_b3_c30_s1_enable_source_r0_next_q <= (capture_b3_c30_s1_enable_source_issue ? (($unsigned(capture_b3_c30_s1_enable_source_r0_next_q) == $unsigned(2'd3)) ? 2'd0 : (capture_b3_c30_s1_enable_source_r0_next_q + 2'd1)) : capture_b3_c30_s1_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c30_s1_enable_source_r0_age0_q <= 2'd0;
    else capture_b3_c30_s1_enable_source_r0_age0_q <= capture_b3_c30_s1_enable_source_r0_next;
    if (!rst_n) capture_b3_c30_s1_enable_source_r0_age1_q <= 2'd0;
    else capture_b3_c30_s1_enable_source_r0_age1_q <= capture_b3_c30_s1_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c30_s1_enable_source_r0_age2_q <= 2'd0;
    else capture_b3_c30_s1_enable_source_r0_age2_q <= capture_b3_c30_s1_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c30_s1_enable_source_r0_age3_q <= 2'd0;
    else capture_b3_c30_s1_enable_source_r0_age3_q <= capture_b3_c30_s1_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c30_s18_enable_source_r0_next_q <= 3'd0;
    else capture_b3_c30_s18_enable_source_r0_next_q <= (capture_b3_c30_s18_enable_source_issue ? (($unsigned(capture_b3_c30_s18_enable_source_r0_next_q) == $unsigned(3'd4)) ? 3'd0 : (capture_b3_c30_s18_enable_source_r0_next_q + 3'd1)) : capture_b3_c30_s18_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c30_s18_enable_source_r0_age0_q <= 3'd0;
    else capture_b3_c30_s18_enable_source_r0_age0_q <= capture_b3_c30_s18_enable_source_r0_next;
    if (!rst_n) capture_b3_c30_s18_enable_source_r0_age1_q <= 3'd0;
    else capture_b3_c30_s18_enable_source_r0_age1_q <= capture_b3_c30_s18_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c30_s18_enable_source_r0_age2_q <= 3'd0;
    else capture_b3_c30_s18_enable_source_r0_age2_q <= capture_b3_c30_s18_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c30_s18_enable_source_r0_age3_q <= 3'd0;
    else capture_b3_c30_s18_enable_source_r0_age3_q <= capture_b3_c30_s18_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c30_s18_enable_source_r0_age4_q <= 3'd0;
    else capture_b3_c30_s18_enable_source_r0_age4_q <= capture_b3_c30_s18_enable_source_r0_age3_q;
    if (!rst_n) capture_b3_c30_s19_enable_source_r0_next_q <= 3'd0;
    else capture_b3_c30_s19_enable_source_r0_next_q <= (capture_b3_c30_s19_enable_source_issue ? (($unsigned(capture_b3_c30_s19_enable_source_r0_next_q) == $unsigned(3'd4)) ? 3'd0 : (capture_b3_c30_s19_enable_source_r0_next_q + 3'd1)) : capture_b3_c30_s19_enable_source_r0_next_q);
    if (!rst_n) capture_b3_c30_s19_enable_source_r0_age0_q <= 3'd0;
    else capture_b3_c30_s19_enable_source_r0_age0_q <= capture_b3_c30_s19_enable_source_r0_next;
    if (!rst_n) capture_b3_c30_s19_enable_source_r0_age1_q <= 3'd0;
    else capture_b3_c30_s19_enable_source_r0_age1_q <= capture_b3_c30_s19_enable_source_r0_age0_q;
    if (!rst_n) capture_b3_c30_s19_enable_source_r0_age2_q <= 3'd0;
    else capture_b3_c30_s19_enable_source_r0_age2_q <= capture_b3_c30_s19_enable_source_r0_age1_q;
    if (!rst_n) capture_b3_c30_s19_enable_source_r0_age3_q <= 3'd0;
    else capture_b3_c30_s19_enable_source_r0_age3_q <= capture_b3_c30_s19_enable_source_r0_age2_q;
    if (!rst_n) capture_b3_c30_s19_enable_source_r0_age4_q <= 3'd0;
    else capture_b3_c30_s19_enable_source_r0_age4_q <= capture_b3_c30_s19_enable_source_r0_age3_q;
    pipeline_b3_v4106_g0_q <= (blk1000003_r0_c0_selected ? direct_out_b1000003_c0_s8_use_e0_exclude_c0_s8 : pipeline_b3_v4106_g0_q);
    pipeline_b3_v4107_g0_q <= (blk1000003_r0_c0_selected ? direct_out_b1000003_c0_s7_use_e0_exclude_c0_s7 : pipeline_b3_v4107_g0_q);
    pipeline_b3_v4108_g0_q <= (blk1000003_r0_c1_selected ? direct_out_b1000003_c1_s41_use_e1_exclude_c1_s41 : pipeline_b3_v4108_g0_q);
    pipeline_b3_v4109_g0_q <= (blk1000003_r0_c38_selected ? direct_out_b1000003_c38_s43_use_e38_exclude_c38_s43 : pipeline_b3_v4109_g0_q);
    pipeline_b3_v4110_g0_q <= (blk1000003_r0_c38_selected ? direct_out_b1000003_c38_s42_use_e38_exclude_c38_s42 : pipeline_b3_v4110_g0_q);
    pipeline_b3_v4111_g0_q <= (blk1000003_r0_c38_selected ? direct_out_b1000003_c38_s15_use_e38_exclude_c38_s15 : pipeline_b3_v4111_g0_q);
    pipeline_b3_v4112_g0_q <= (blk1000003_r0_c38_selected ? direct_out_b1000003_c38_s41_use_e38_exclude_c38_s41 : pipeline_b3_v4112_g0_q);
    pipeline_b3_v4113_g0_q <= (blk1000003_r0_c38_selected ? direct_out_b1000003_c38_s40_use_e38_exclude_c38_s40 : pipeline_b3_v4113_g0_q);
    pipeline_b3_v4114_g0_q <= (blk1000003_r0_c38_selected ? direct_out_b1000003_c38_s39_use_e38_exclude_c38_s39 : pipeline_b3_v4114_g0_q);
    pipeline_b3_v4115_g0_q <= (blk1000003_r0_c38_selected ? direct_out_b1000003_c38_s14_use_e38_exclude_c38_s14 : pipeline_b3_v4115_g0_q);
    pipeline_b3_v4116_g0_q <= (blk1000003_r0_c38_selected ? direct_out_b1000003_c38_s38_use_e38_exclude_c38_s38 : pipeline_b3_v4116_g0_q);
    pipeline_b3_v4117_g0_q <= (blk1000003_r0_c38_selected ? direct_out_b1000003_c38_s12_use_e38_exclude_c38_s12 : pipeline_b3_v4117_g0_q);
    pipeline_b3_v4118_g0_q <= (blk1000003_r0_c38_selected ? direct_out_b1000003_c38_s32_use_e38_exclude_c38_s32 : pipeline_b3_v4118_g0_q);
    pipeline_b3_v4119_g0_q <= (blk1000003_r0_c38_selected ? direct_out_b1000003_c38_s34_use_e38_exclude_c38_s34 : pipeline_b3_v4119_g0_q);
    pipeline_b3_v4120_g0_q <= (blk1000003_r0_c38_selected ? direct_out_b1000003_c38_s33_use_e38_exclude_c38_s33 : pipeline_b3_v4120_g0_q);
    pipeline_b3_v4121_g0_q <= (blk1000003_r0_c38_selected ? direct_out_b1000003_c38_s13_use_e38_exclude_c38_s13 : pipeline_b3_v4121_g0_q);
    pipeline_b3_v4122_g0_q <= (blk1000003_r0_c38_selected ? direct_out_b1000003_c38_s35_use_e38_exclude_c38_s35 : pipeline_b3_v4122_g0_q);
    pipeline_b3_v4123_g0_q <= (blk1000003_r0_c38_selected ? direct_out_b1000003_c38_s37_use_e38_exclude_c38_s37 : pipeline_b3_v4123_g0_q);
    pipeline_b3_v4124_g0_q <= (blk1000003_r0_c38_selected ? direct_out_b1000003_c38_s36_use_e38_exclude_c38_s36 : pipeline_b3_v4124_g0_q);
    pipeline_b3_v4197_g0_q <= (stream_capture_b3_c0_p1_take_r0 ? blk1000003_write_1_0_4197_data : pipeline_b3_v4197_g0_q);
    pipeline_b3_v4198_g0_q <= (stream_capture_b3_c0_p1_take_r0 ? blk1000003_write_1_0_4198_data : pipeline_b3_v4198_g0_q);
end
`ifndef SYNTHESIS
`ifndef SIDERIX_DISABLE_SCHEDULE_ASSERTIONS
always @(posedge clk) if (rst_n) begin
    if (!((!($unsigned(5'd1) < $unsigned((((((((((((((((({{4{1'b0}}, blk1000005_r0_c0_commit} + {{4{1'b0}}, blk1000005_r0_c1_commit}) + {{4{1'b0}}, blk1000005_r0_c2_commit}) + {{4{1'b0}}, blk1000005_r0_c3_commit}) + {{4{1'b0}}, blk1000005_r0_c4_commit}) + {{4{1'b0}}, blk1000005_r0_c5_commit}) + {{4{1'b0}}, blk1000005_r0_c6_commit}) + {{4{1'b0}}, blk1000005_r0_c7_commit}) + {{4{1'b0}}, blk1000005_r0_c8_commit}) + {{4{1'b0}}, blk1000005_r0_c9_commit}) + {{4{1'b0}}, blk1000005_r0_c10_commit}) + {{4{1'b0}}, blk1000005_r0_c11_commit}) + {{4{1'b0}}, blk1000005_r0_c12_commit}) + {{4{1'b0}}, blk1000005_r0_c13_commit}) + {{4{1'b0}}, blk1000005_r0_c14_commit}) + {{4{1'b0}}, blk1000005_r0_c15_commit}) + {{4{1'b0}}, blk1000005_r0_c16_commit})))))) $fatal(1, "schedule assertion: stream_enqueue_p3_one_writer");
end
`endif
`endif

// Architectural write networks (one-hot per context row)
wire arch_r4100_c0_we = (blk1000001_r0_live && blk1000001_commit[1]);
wire arch_r4101_c0_we = (blk1000001_r0_live && blk1000001_commit[1]);
wire arch_r4103_c0_we = (blk1000002_r0_live && blk1000002_commit[0]);
wire arch_r4104_c0_we = (blk1000002_r0_live && blk1000002_commit[0]);
wire arch_r4105_c0_we = (blk1000002_r0_live && blk1000002_commit[0]);
wire arch_r4160_c0_we = ((blk1000001_r0_live && blk1000001_r0_take_0) || (blk1000003_r0_live && blk1000003_commit[38]));
reg [31:0] arch_wd_r4160_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000001_r0_live && (blk1000001_r0_take_0))): arch_wd_r4160_c0 = (32'sd0);
        ((blk1000003_r0_live && (blk1000003_commit[38]))): arch_wd_r4160_c0 = (direct_out_b1000003_c38_s37_use_e38_exclude_c38_s37);
        default: arch_wd_r4160_c0 = 'bx;
    endcase
end
wire arch_r4161_c0_we = ((blk1000001_r0_live && blk1000001_r0_take_0) || (blk1000003_r0_live && blk1000003_commit[38]));
reg [31:0] arch_wd_r4161_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000001_r0_live && (blk1000001_r0_take_0))): arch_wd_r4161_c0 = (32'sd0);
        ((blk1000003_r0_live && (blk1000003_commit[38]))): arch_wd_r4161_c0 = (direct_out_b1000003_c38_s36_use_e38_exclude_c38_s36);
        default: arch_wd_r4161_c0 = 'bx;
    endcase
end
wire arch_r4162_c0_we = ((blk1000001_r0_live && blk1000001_r0_take_0) || (blk1000003_r0_live && blk1000003_commit[38]));
reg [31:0] arch_wd_r4162_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000001_r0_live && (blk1000001_r0_take_0))): arch_wd_r4162_c0 = (32'sd0);
        ((blk1000003_r0_live && (blk1000003_commit[38]))): arch_wd_r4162_c0 = (direct_out_b1000003_c38_s13_use_e38_exclude_c38_s13);
        default: arch_wd_r4162_c0 = 'bx;
    endcase
end
wire arch_r4163_c0_we = ((blk1000001_r0_live && blk1000001_r0_take_0) || (blk1000003_r0_live && blk1000003_commit[38]));
reg [31:0] arch_wd_r4163_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000001_r0_live && (blk1000001_r0_take_0))): arch_wd_r4163_c0 = (32'sd0);
        ((blk1000003_r0_live && (blk1000003_commit[38]))): arch_wd_r4163_c0 = (direct_out_b1000003_c38_s35_use_e38_exclude_c38_s35);
        default: arch_wd_r4163_c0 = 'bx;
    endcase
end
wire arch_r4164_c0_we = ((blk1000001_r0_live && blk1000001_r0_take_0) || (blk1000003_r0_live && blk1000003_commit[38]));
reg [31:0] arch_wd_r4164_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000001_r0_live && (blk1000001_r0_take_0))): arch_wd_r4164_c0 = (32'sd0);
        ((blk1000003_r0_live && (blk1000003_commit[38]))): arch_wd_r4164_c0 = (direct_out_b1000003_c38_s34_use_e38_exclude_c38_s34);
        default: arch_wd_r4164_c0 = 'bx;
    endcase
end
wire arch_r4165_c0_we = ((blk1000001_r0_live && blk1000001_r0_take_0) || (blk1000003_r0_live && blk1000003_commit[38]));
reg [31:0] arch_wd_r4165_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000001_r0_live && (blk1000001_r0_take_0))): arch_wd_r4165_c0 = (32'sd0);
        ((blk1000003_r0_live && (blk1000003_commit[38]))): arch_wd_r4165_c0 = (direct_out_b1000003_c38_s33_use_e38_exclude_c38_s33);
        default: arch_wd_r4165_c0 = 'bx;
    endcase
end
wire arch_r4166_c0_we = ((blk1000001_r0_live && blk1000001_r0_take_0) || (blk1000003_r0_live && blk1000003_commit[38]));
reg [31:0] arch_wd_r4166_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000001_r0_live && (blk1000001_r0_take_0))): arch_wd_r4166_c0 = (32'sd0);
        ((blk1000003_r0_live && (blk1000003_commit[38]))): arch_wd_r4166_c0 = (direct_out_b1000003_c38_s12_use_e38_exclude_c38_s12);
        default: arch_wd_r4166_c0 = 'bx;
    endcase
end
wire arch_r4167_c0_we = ((blk1000001_r0_live && blk1000001_r0_take_0) || (blk1000003_r0_live && blk1000003_commit[38]));
reg [31:0] arch_wd_r4167_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000001_r0_live && (blk1000001_r0_take_0))): arch_wd_r4167_c0 = (32'sd0);
        ((blk1000003_r0_live && (blk1000003_commit[38]))): arch_wd_r4167_c0 = (direct_out_b1000003_c38_s32_use_e38_exclude_c38_s32);
        default: arch_wd_r4167_c0 = 'bx;
    endcase
end
wire arch_r4168_c0_we = ((blk1000001_r0_live && blk1000001_r0_take_0) || (blk1000003_r0_live && blk1000003_commit[38]));
reg [31:0] arch_wd_r4168_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000001_r0_live && (blk1000001_r0_take_0))): arch_wd_r4168_c0 = (32'sd0);
        ((blk1000003_r0_live && (blk1000003_commit[38]))): arch_wd_r4168_c0 = (direct_out_b1000003_c38_s14_use_e38_exclude_c38_s14);
        default: arch_wd_r4168_c0 = 'bx;
    endcase
end
wire arch_r4169_c0_we = ((blk1000001_r0_live && blk1000001_r0_take_0) || (blk1000003_r0_live && blk1000003_commit[38]));
reg [31:0] arch_wd_r4169_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000001_r0_live && (blk1000001_r0_take_0))): arch_wd_r4169_c0 = (32'sd0);
        ((blk1000003_r0_live && (blk1000003_commit[38]))): arch_wd_r4169_c0 = (direct_out_b1000003_c38_s38_use_e38_exclude_c38_s38);
        default: arch_wd_r4169_c0 = 'bx;
    endcase
end
wire arch_r4170_c0_we = ((blk1000001_r0_live && blk1000001_r0_take_0) || (blk1000003_r0_live && blk1000003_commit[38]));
reg [31:0] arch_wd_r4170_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000001_r0_live && (blk1000001_r0_take_0))): arch_wd_r4170_c0 = (32'sd0);
        ((blk1000003_r0_live && (blk1000003_commit[38]))): arch_wd_r4170_c0 = (direct_out_b1000003_c38_s40_use_e38_exclude_c38_s40);
        default: arch_wd_r4170_c0 = 'bx;
    endcase
end
wire arch_r4171_c0_we = ((blk1000001_r0_live && blk1000001_r0_take_0) || (blk1000003_r0_live && blk1000003_commit[38]));
reg [31:0] arch_wd_r4171_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000001_r0_live && (blk1000001_r0_take_0))): arch_wd_r4171_c0 = (32'sd0);
        ((blk1000003_r0_live && (blk1000003_commit[38]))): arch_wd_r4171_c0 = (direct_out_b1000003_c38_s39_use_e38_exclude_c38_s39);
        default: arch_wd_r4171_c0 = 'bx;
    endcase
end
wire arch_r4172_c0_we = ((blk1000001_r0_live && blk1000001_r0_take_0) || (blk1000003_r0_live && blk1000003_commit[38]));
reg [31:0] arch_wd_r4172_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000001_r0_live && (blk1000001_r0_take_0))): arch_wd_r4172_c0 = (32'sd0);
        ((blk1000003_r0_live && (blk1000003_commit[38]))): arch_wd_r4172_c0 = (direct_out_b1000003_c38_s15_use_e38_exclude_c38_s15);
        default: arch_wd_r4172_c0 = 'bx;
    endcase
end
wire arch_r4173_c0_we = ((blk1000001_r0_live && blk1000001_r0_take_0) || (blk1000003_r0_live && blk1000003_commit[38]));
reg [31:0] arch_wd_r4173_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000001_r0_live && (blk1000001_r0_take_0))): arch_wd_r4173_c0 = (32'sd0);
        ((blk1000003_r0_live && (blk1000003_commit[38]))): arch_wd_r4173_c0 = (direct_out_b1000003_c38_s41_use_e38_exclude_c38_s41);
        default: arch_wd_r4173_c0 = 'bx;
    endcase
end
wire arch_r4174_c0_we = ((blk1000001_r0_live && blk1000001_r0_take_0) || (blk1000003_r0_live && blk1000003_commit[38]));
reg [31:0] arch_wd_r4174_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000001_r0_live && (blk1000001_r0_take_0))): arch_wd_r4174_c0 = (32'sd0);
        ((blk1000003_r0_live && (blk1000003_commit[38]))): arch_wd_r4174_c0 = (direct_out_b1000003_c38_s43_use_e38_exclude_c38_s43);
        default: arch_wd_r4174_c0 = 'bx;
    endcase
end
wire arch_r4175_c0_we = ((blk1000001_r0_live && blk1000001_r0_take_0) || (blk1000003_r0_live && blk1000003_commit[38]));
reg [31:0] arch_wd_r4175_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000001_r0_live && (blk1000001_r0_take_0))): arch_wd_r4175_c0 = (32'sd0);
        ((blk1000003_r0_live && (blk1000003_commit[38]))): arch_wd_r4175_c0 = (direct_out_b1000003_c38_s42_use_e38_exclude_c38_s42);
        default: arch_wd_r4175_c0 = 'bx;
    endcase
end
wire arch_r4176_c0_we = ((blk1000001_r0_live && blk1000001_r0_take_0) || (blk1000003_r0_live && blk1000003_commit[1]));
reg [3:0] arch_wd_r4176_c0;
always @* begin
    (* parallel_case *) case (1'b1)
        ((blk1000001_r0_live && (blk1000001_r0_take_0))): arch_wd_r4176_c0 = (4'd0);
        ((blk1000003_r0_live && (blk1000003_commit[1]))): arch_wd_r4176_c0 = (direct_out_b1000003_c1_s41_use_e1_exclude_c1_s41);
        default: arch_wd_r4176_c0 = 'bx;
    endcase
end

// Local completion-value write enables

always @(posedge clk) begin
    if (!rst_n) begin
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
        if (blk1000001_r0_take_0) begin
        end
        if (blk1000001_r0_take_1) begin
        end
        if (blk1000002_r0_live) begin
        end
        if (blk1000003_r0_take_0) begin
        end
        if (blk1000004_r0_live) begin
        end
        if (blk1000005_r0_c16_commit) begin
        end
    end
    if (blk1000001_r0_c0_commit) arch_r4096 <= blk1000001_write_1_0_4096_data;
    if (blk1000001_r0_c1_commit) arch_r4098 <= blk1000001_write_1_1_4098_data;
    if (arch_r4100_c0_we) arch_r4100 <= direct_out_b1000001_c1_s0_use_e1_exclude_c1_s0;
    if (arch_r4101_c0_we) arch_r4101 <= direct_out_b1000001_c1_s2_use_e1_exclude_c1_s2;
    if (arch_r4103_c0_we) arch_r4103 <= direct_out_b1000002_c0_s5_use_e0_exclude_c0_s5;
    if (arch_r4104_c0_we) arch_r4104 <= direct_out_b1000002_c0_s8_use_e0_exclude_c0_s8;
    if (arch_r4105_c0_we) arch_r4105 <= direct_out_b1000002_c0_s12_use_e0_exclude_c0_s12;
    if (arch_r4160_c0_we) arch_r4160 <= arch_wd_r4160_c0;
    if (arch_r4161_c0_we) arch_r4161 <= arch_wd_r4161_c0;
    if (arch_r4162_c0_we) arch_r4162 <= arch_wd_r4162_c0;
    if (arch_r4163_c0_we) arch_r4163 <= arch_wd_r4163_c0;
    if (arch_r4164_c0_we) arch_r4164 <= arch_wd_r4164_c0;
    if (arch_r4165_c0_we) arch_r4165 <= arch_wd_r4165_c0;
    if (arch_r4166_c0_we) arch_r4166 <= arch_wd_r4166_c0;
    if (arch_r4167_c0_we) arch_r4167 <= arch_wd_r4167_c0;
    if (arch_r4168_c0_we) arch_r4168 <= arch_wd_r4168_c0;
    if (arch_r4169_c0_we) arch_r4169 <= arch_wd_r4169_c0;
    if (arch_r4170_c0_we) arch_r4170 <= arch_wd_r4170_c0;
    if (arch_r4171_c0_we) arch_r4171 <= arch_wd_r4171_c0;
    if (arch_r4172_c0_we) arch_r4172 <= arch_wd_r4172_c0;
    if (arch_r4173_c0_we) arch_r4173 <= arch_wd_r4173_c0;
    if (arch_r4174_c0_we) arch_r4174 <= arch_wd_r4174_c0;
    if (arch_r4175_c0_we) arch_r4175 <= arch_wd_r4175_c0;
    if (arch_r4176_c0_we) arch_r4176 <= arch_wd_r4176_c0;
    if (blk1000001_r0_c1_commit) arch_r4182 <= blk1000001_write_1_1_4182_data;
    if (blk1000001_r0_c0_commit) arch_r4183 <= blk1000001_write_1_0_4183_data;
end

always @(posedge clk) begin
    lreg_b1000003_c0_s0_0 <= direct_out_b1000003_c0_s0_use_e0_exclude_c0_s0;
    if (capture_b3_c0_s1_enable_source_issue) lreg_b1000003_c0_s1_1[capture_b3_c0_s1_enable_source_allocated] <= direct_out_b1000003_c0_s1_use_e0_exclude_c0_s1;
    if (capture_b3_c0_s2_enable_source_issue) lreg_b1000003_c0_s2_2[capture_b3_c0_s2_enable_source_allocated] <= direct_out_b1000003_c0_s2_use_e0_exclude_c0_s2;
    lreg_b1000003_c0_s4_4 <= direct_out_b1000003_c0_s4_use_e0_exclude_c0_s4;
    lreg_b1000003_c0_s5_5 <= direct_out_b1000003_c0_s5_use_e0_exclude_c0_s5;
    if (capture_b3_c0_s6_enable_source_issue) lreg_b1000003_c0_s6_6[capture_b3_c0_s6_enable_source_allocated] <= direct_out_b1000003_c0_s6_use_e0_exclude_c0_s6;
    if (capture_b3_c1_s0_enable_source_issue) lreg_b1000003_c1_s0_0[capture_b3_c1_s0_enable_source_allocated] <= direct_out_b1000003_c1_s0_use_e1_exclude_c1_s0;
    lreg_b1000003_c1_s4_4 <= direct_out_b1000003_c1_s4_use_e1_exclude_c1_s4;
    if (capture_b3_c1_s6_enable_source_issue) lreg_b1000003_c1_s6_6[capture_b3_c1_s6_enable_source_allocated] <= direct_out_b1000003_c1_s6_use_e1_exclude_c1_s6;
    lreg_b1000003_c1_s7_7 <= direct_out_b1000003_c1_s7_use_e1_exclude_c1_s7;
    lreg_b1000003_c1_s17_17 <= direct_out_b1000003_c1_s17_use_e1_exclude_c1_s17;
    lreg_b1000003_c1_s18_18 <= direct_out_b1000003_c1_s18_use_e1_exclude_c1_s18;
    if (capture_b3_c1_s19_enable_source_issue) lreg_b1000003_c1_s19_19[capture_b3_c1_s19_enable_source_allocated] <= direct_out_b1000003_c1_s19_use_e1_exclude_c1_s19;
    if (capture_b3_c1_s21_enable_source_issue) lreg_b1000003_c1_s21_21[capture_b3_c1_s21_enable_source_allocated] <= direct_out_b1000003_c1_s21_use_e1_exclude_c1_s21;
    if (capture_b3_c1_s22_enable_source_issue) lreg_b1000003_c1_s22_22[capture_b3_c1_s22_enable_source_allocated] <= direct_out_b1000003_c1_s22_use_e1_exclude_c1_s22;
    if (capture_b3_c1_s24_enable_source_issue) lreg_b1000003_c1_s24_24[capture_b3_c1_s24_enable_source_allocated] <= direct_out_b1000003_c1_s24_use_e1_exclude_c1_s24;
    if (capture_b3_c1_s25_enable_source_issue) lreg_b1000003_c1_s25_25[capture_b3_c1_s25_enable_source_allocated] <= direct_out_b1000003_c1_s25_use_e1_exclude_c1_s25;
    lreg_b1000003_c2_s1_1 <= direct_out_b1000003_c2_s1_use_e2_exclude_c2_s1;
    lreg_b1000003_c2_s2_2 <= direct_out_b1000003_c2_s2_use_e2_exclude_c2_s2;
    if (capture_b3_c2_s5_enable_source_issue) lreg_b1000003_c2_s5_5[capture_b3_c2_s5_enable_source_allocated] <= direct_out_b1000003_c2_s5_use_e2_exclude_c2_s5;
    lreg_b1000003_c2_s6_6 <= direct_out_b1000003_c2_s6_use_e2_exclude_c2_s6;
    lreg_b1000003_c2_s13_13 <= direct_out_b1000003_c2_s13_use_e2_exclude_c2_s13;
    lreg_b1000003_c2_s14_14 <= direct_out_b1000003_c2_s14_use_e2_exclude_c2_s14;
    lreg_b1000003_c3_s1_1 <= direct_out_b1000003_c3_s1_use_e3_exclude_c3_s1;
    lreg_b1000003_c3_s2_2 <= direct_out_b1000003_c3_s2_use_e3_exclude_c3_s2;
    lreg_b1000003_c3_s5_5 <= direct_out_b1000003_c3_s5_use_e3_exclude_c3_s5;
    lreg_b1000003_c3_s12_12 <= direct_out_b1000003_c3_s12_use_e3_exclude_c3_s12;
    lreg_b1000003_c3_s13_13 <= direct_out_b1000003_c3_s13_use_e3_exclude_c3_s13;
    if (capture_b3_c3_s14_enable_source_issue) lreg_b1000003_c3_s14_14[capture_b3_c3_s14_enable_source_allocated] <= direct_out_b1000003_c3_s14_use_e3_exclude_c3_s14;
    if (capture_b3_c4_s0_enable_source_issue) lreg_b1000003_c4_s0_0[capture_b3_c4_s0_enable_source_allocated] <= direct_out_b1000003_c4_s0_use_e4_exclude_c4_s0;
    lreg_b1000003_c4_s3_3 <= direct_out_b1000003_c4_s3_use_e4_exclude_c4_s3;
    lreg_b1000003_c4_s4_4 <= direct_out_b1000003_c4_s4_use_e4_exclude_c4_s4;
    lreg_b1000003_c4_s6_6 <= direct_out_b1000003_c4_s6_use_e4_exclude_c4_s6;
    if (capture_b3_c4_s13_enable_source_issue) lreg_b1000003_c4_s13_13[capture_b3_c4_s13_enable_source_allocated] <= direct_out_b1000003_c4_s13_use_e4_exclude_c4_s13;
    if (capture_b3_c4_s14_enable_source_issue) lreg_b1000003_c4_s14_14[capture_b3_c4_s14_enable_source_allocated] <= direct_out_b1000003_c4_s14_use_e4_exclude_c4_s14;
    if (capture_b3_c5_s2_enable_source_issue) lreg_b1000003_c5_s2_2[capture_b3_c5_s2_enable_source_allocated] <= direct_out_b1000003_c5_s2_use_e5_exclude_c5_s2;
    if (capture_b3_c5_s5_enable_source_issue) lreg_b1000003_c5_s5_5[capture_b3_c5_s5_enable_source_allocated] <= direct_out_b1000003_c5_s5_use_e5_exclude_c5_s5;
    if (capture_b3_c5_s6_enable_source_issue) lreg_b1000003_c5_s6_6[capture_b3_c5_s6_enable_source_allocated] <= direct_out_b1000003_c5_s6_use_e5_exclude_c5_s6;
    if (capture_b3_c5_s8_enable_source_issue) lreg_b1000003_c5_s8_8[capture_b3_c5_s8_enable_source_allocated] <= direct_out_b1000003_c5_s8_use_e5_exclude_c5_s8;
    lreg_b1000003_c6_s3_3 <= direct_out_b1000003_c6_s3_use_e6_exclude_c6_s3;
    lreg_b1000003_c6_s10_10 <= direct_out_b1000003_c6_s10_use_e6_exclude_c6_s10;
    if (capture_b3_c6_s11_enable_source_issue) lreg_b1000003_c6_s11_11[capture_b3_c6_s11_enable_source_allocated] <= direct_out_b1000003_c6_s11_use_e6_exclude_c6_s11;
    if (capture_b3_c6_s12_enable_source_issue) lreg_b1000003_c6_s12_12[capture_b3_c6_s12_enable_source_allocated] <= direct_out_b1000003_c6_s12_use_e6_exclude_c6_s12;
    if (capture_b3_c7_s1_enable_source_issue) lreg_b1000003_c7_s1_1[capture_b3_c7_s1_enable_source_allocated] <= direct_out_b1000003_c7_s1_use_e7_exclude_c7_s1;
    if (capture_b3_c7_s4_enable_source_issue) lreg_b1000003_c7_s4_4[capture_b3_c7_s4_enable_source_allocated] <= direct_out_b1000003_c7_s4_use_e7_exclude_c7_s4;
    if (capture_b3_c7_s5_enable_source_issue) lreg_b1000003_c7_s5_5[capture_b3_c7_s5_enable_source_allocated] <= direct_out_b1000003_c7_s5_use_e7_exclude_c7_s5;
    lreg_b1000003_c7_s6_6 <= direct_out_b1000003_c7_s6_use_e7_exclude_c7_s6;
    if (capture_b3_c7_s10_enable_source_issue) lreg_b1000003_c7_s10_10[capture_b3_c7_s10_enable_source_allocated] <= direct_out_b1000003_c7_s10_use_e7_exclude_c7_s10;
    lreg_b1000003_c8_s3_3 <= direct_out_b1000003_c8_s3_use_e8_exclude_c8_s3;
    lreg_b1000003_c8_s6_6 <= direct_out_b1000003_c8_s6_use_e8_exclude_c8_s6;
    if (capture_b3_c9_s1_enable_source_issue) lreg_b1000003_c9_s1_1[capture_b3_c9_s1_enable_source_allocated] <= direct_out_b1000003_c9_s1_use_e9_exclude_c9_s1;
    if (capture_b3_c9_s4_enable_source_issue) lreg_b1000003_c9_s4_4[capture_b3_c9_s4_enable_source_allocated] <= direct_out_b1000003_c9_s4_use_e9_exclude_c9_s4;
    if (capture_b3_c9_s5_enable_source_issue) lreg_b1000003_c9_s5_5[capture_b3_c9_s5_enable_source_allocated] <= direct_out_b1000003_c9_s5_use_e9_exclude_c9_s5;
    lreg_b1000003_c9_s6_6 <= direct_out_b1000003_c9_s6_use_e9_exclude_c9_s6;
    if (capture_b3_c9_s7_enable_source_issue) lreg_b1000003_c9_s7_7[capture_b3_c9_s7_enable_source_allocated] <= direct_out_b1000003_c9_s7_use_e9_exclude_c9_s7;
    if (capture_b3_c9_s14_enable_source_issue) lreg_b1000003_c9_s14_14[capture_b3_c9_s14_enable_source_allocated] <= direct_out_b1000003_c9_s14_use_e9_exclude_c9_s14;
    if (capture_b3_c9_s15_enable_source_issue) lreg_b1000003_c9_s15_15[capture_b3_c9_s15_enable_source_allocated] <= direct_out_b1000003_c9_s15_use_e9_exclude_c9_s15;
    lreg_b1000003_c10_s3_3 <= direct_out_b1000003_c10_s3_use_e10_exclude_c10_s3;
    if (capture_b3_c11_s2_enable_source_issue) lreg_b1000003_c11_s2_2[capture_b3_c11_s2_enable_source_allocated] <= direct_out_b1000003_c11_s2_use_e11_exclude_c11_s2;
    if (capture_b3_c11_s5_enable_source_issue) lreg_b1000003_c11_s5_5[capture_b3_c11_s5_enable_source_allocated] <= direct_out_b1000003_c11_s5_use_e11_exclude_c11_s5;
    if (capture_b3_c11_s6_enable_source_issue) lreg_b1000003_c11_s6_6[capture_b3_c11_s6_enable_source_allocated] <= direct_out_b1000003_c11_s6_use_e11_exclude_c11_s6;
    lreg_b1000003_c12_s3_3 <= direct_out_b1000003_c12_s3_use_e12_exclude_c12_s3;
    if (capture_b3_c12_s10_enable_source_issue) lreg_b1000003_c12_s10_10[capture_b3_c12_s10_enable_source_allocated] <= direct_out_b1000003_c12_s10_use_e12_exclude_c12_s10;
    if (capture_b3_c12_s11_enable_source_issue) lreg_b1000003_c12_s11_11[capture_b3_c12_s11_enable_source_allocated] <= direct_out_b1000003_c12_s11_use_e12_exclude_c12_s11;
    lreg_b1000003_c13_s3_3 <= direct_out_b1000003_c13_s3_use_e13_exclude_c13_s3;
    if (capture_b3_c14_s0_enable_source_issue) lreg_b1000003_c14_s0_0[capture_b3_c14_s0_enable_source_allocated] <= direct_out_b1000003_c14_s0_use_e14_exclude_c14_s0;
    if (capture_b3_c14_s3_enable_source_issue) lreg_b1000003_c14_s3_3[capture_b3_c14_s3_enable_source_allocated] <= direct_out_b1000003_c14_s3_use_e14_exclude_c14_s3;
    if (capture_b3_c14_s4_enable_source_issue) lreg_b1000003_c14_s4_4[capture_b3_c14_s4_enable_source_allocated] <= direct_out_b1000003_c14_s4_use_e14_exclude_c14_s4;
    lreg_b1000003_c14_s6_6 <= direct_out_b1000003_c14_s6_use_e14_exclude_c14_s6;
    if (capture_b3_c14_s8_enable_source_issue) lreg_b1000003_c14_s8_8[capture_b3_c14_s8_enable_source_allocated] <= direct_out_b1000003_c14_s8_use_e14_exclude_c14_s8;
    if (capture_b3_c14_s15_enable_source_issue) lreg_b1000003_c14_s15_15[capture_b3_c14_s15_enable_source_allocated] <= direct_out_b1000003_c14_s15_use_e14_exclude_c14_s15;
    if (capture_b3_c14_s16_enable_source_issue) lreg_b1000003_c14_s16_16[capture_b3_c14_s16_enable_source_allocated] <= direct_out_b1000003_c14_s16_use_e14_exclude_c14_s16;
    lreg_b1000003_c15_s3_3 <= direct_out_b1000003_c15_s3_use_e15_exclude_c15_s3;
    if (capture_b3_c16_s3_enable_source_issue) lreg_b1000003_c16_s3_3[capture_b3_c16_s3_enable_source_allocated] <= direct_out_b1000003_c16_s3_use_e16_exclude_c16_s3;
    if (capture_b3_c16_s6_enable_source_issue) lreg_b1000003_c16_s6_6[capture_b3_c16_s6_enable_source_allocated] <= direct_out_b1000003_c16_s6_use_e16_exclude_c16_s6;
    if (capture_b3_c17_s0_enable_source_issue) lreg_b1000003_c17_s0_0[capture_b3_c17_s0_enable_source_allocated] <= direct_out_b1000003_c17_s0_use_e17_exclude_c17_s0;
    lreg_b1000003_c17_s3_3 <= direct_out_b1000003_c17_s3_use_e17_exclude_c17_s3;
    if (capture_b3_c17_s10_enable_source_issue) lreg_b1000003_c17_s10_10[capture_b3_c17_s10_enable_source_allocated] <= direct_out_b1000003_c17_s10_use_e17_exclude_c17_s10;
    if (capture_b3_c17_s11_enable_source_issue) lreg_b1000003_c17_s11_11[capture_b3_c17_s11_enable_source_allocated] <= direct_out_b1000003_c17_s11_use_e17_exclude_c17_s11;
    lreg_b1000003_c18_s3_3 <= direct_out_b1000003_c18_s3_use_e18_exclude_c18_s3;
    if (capture_b3_c19_s3_enable_source_issue) lreg_b1000003_c19_s3_3[capture_b3_c19_s3_enable_source_allocated] <= direct_out_b1000003_c19_s3_use_e19_exclude_c19_s3;
    if (capture_b3_c19_s6_enable_source_issue) lreg_b1000003_c19_s6_6[capture_b3_c19_s6_enable_source_allocated] <= direct_out_b1000003_c19_s6_use_e19_exclude_c19_s6;
    if (capture_b3_c20_s0_enable_source_issue) lreg_b1000003_c20_s0_0[capture_b3_c20_s0_enable_source_allocated] <= direct_out_b1000003_c20_s0_use_e20_exclude_c20_s0;
    lreg_b1000003_c20_s3_3 <= direct_out_b1000003_c20_s3_use_e20_exclude_c20_s3;
    if (capture_b3_c20_s4_enable_source_issue) lreg_b1000003_c20_s4_4[capture_b3_c20_s4_enable_source_allocated] <= direct_out_b1000003_c20_s4_use_e20_exclude_c20_s4;
    if (capture_b3_c20_s11_enable_source_issue) lreg_b1000003_c20_s11_11[capture_b3_c20_s11_enable_source_allocated] <= direct_out_b1000003_c20_s11_use_e20_exclude_c20_s11;
    if (capture_b3_c20_s12_enable_source_issue) lreg_b1000003_c20_s12_12[capture_b3_c20_s12_enable_source_allocated] <= direct_out_b1000003_c20_s12_use_e20_exclude_c20_s12;
    lreg_b1000003_c21_s3_3 <= direct_out_b1000003_c21_s3_use_e21_exclude_c21_s3;
    lreg_b1000003_c22_s3_3 <= direct_out_b1000003_c22_s3_use_e22_exclude_c22_s3;
    if (capture_b3_c23_s0_enable_source_issue) lreg_b1000003_c23_s0_0[capture_b3_c23_s0_enable_source_allocated] <= direct_out_b1000003_c23_s0_use_e23_exclude_c23_s0;
    if (capture_b3_c23_s3_enable_source_issue) lreg_b1000003_c23_s3_3[capture_b3_c23_s3_enable_source_allocated] <= direct_out_b1000003_c23_s3_use_e23_exclude_c23_s3;
    if (capture_b3_c23_s4_enable_source_issue) lreg_b1000003_c23_s4_4[capture_b3_c23_s4_enable_source_allocated] <= direct_out_b1000003_c23_s4_use_e23_exclude_c23_s4;
    lreg_b1000003_c23_s6_6 <= direct_out_b1000003_c23_s6_use_e23_exclude_c23_s6;
    if (capture_b3_c23_s13_enable_source_issue) lreg_b1000003_c23_s13_13[capture_b3_c23_s13_enable_source_allocated] <= direct_out_b1000003_c23_s13_use_e23_exclude_c23_s13;
    if (capture_b3_c23_s14_enable_source_issue) lreg_b1000003_c23_s14_14[capture_b3_c23_s14_enable_source_allocated] <= direct_out_b1000003_c23_s14_use_e23_exclude_c23_s14;
    lreg_b1000003_c24_s3_3 <= direct_out_b1000003_c24_s3_use_e24_exclude_c24_s3;
    lreg_b1000003_c25_s3_3 <= direct_out_b1000003_c25_s3_use_e25_exclude_c25_s3;
    if (capture_b3_c26_s2_enable_source_issue) lreg_b1000003_c26_s2_2[capture_b3_c26_s2_enable_source_allocated] <= direct_out_b1000003_c26_s2_use_e26_exclude_c26_s2;
    if (capture_b3_c26_s5_enable_source_issue) lreg_b1000003_c26_s5_5[capture_b3_c26_s5_enable_source_allocated] <= direct_out_b1000003_c26_s5_use_e26_exclude_c26_s5;
    lreg_b1000003_c26_s6_6 <= direct_out_b1000003_c26_s6_use_e26_exclude_c26_s6;
    lreg_b1000003_c27_s3_3 <= direct_out_b1000003_c27_s3_use_e27_exclude_c27_s3;
    if (capture_b3_c27_s10_enable_source_issue) lreg_b1000003_c27_s10_10[capture_b3_c27_s10_enable_source_allocated] <= direct_out_b1000003_c27_s10_use_e27_exclude_c27_s10;
    if (capture_b3_c27_s11_enable_source_issue) lreg_b1000003_c27_s11_11[capture_b3_c27_s11_enable_source_allocated] <= direct_out_b1000003_c27_s11_use_e27_exclude_c27_s11;
    lreg_b1000003_c28_s3_3 <= direct_out_b1000003_c28_s3_use_e28_exclude_c28_s3;
    lreg_b1000003_c29_s3_3 <= direct_out_b1000003_c29_s3_use_e29_exclude_c29_s3;
    if (capture_b3_c30_s1_enable_source_issue) lreg_b1000003_c30_s1_1[capture_b3_c30_s1_enable_source_allocated] <= direct_out_b1000003_c30_s1_use_e30_exclude_c30_s1;
    lreg_b1000003_c30_s8_8 <= direct_out_b1000003_c30_s8_use_e30_exclude_c30_s8;
    lreg_b1000003_c30_s11_11 <= direct_out_b1000003_c30_s11_use_e30_exclude_c30_s11;
    if (capture_b3_c30_s18_enable_source_issue) lreg_b1000003_c30_s18_18[capture_b3_c30_s18_enable_source_allocated] <= direct_out_b1000003_c30_s18_use_e30_exclude_c30_s18;
    if (capture_b3_c30_s19_enable_source_issue) lreg_b1000003_c30_s19_19[capture_b3_c30_s19_enable_source_allocated] <= direct_out_b1000003_c30_s19_use_e30_exclude_c30_s19;
    lreg_b1000003_c31_s3_3 <= direct_out_b1000003_c31_s3_use_e31_exclude_c31_s3;
    lreg_b1000003_c32_s3_3 <= direct_out_b1000003_c32_s3_use_e32_exclude_c32_s3;
    lreg_b1000003_c33_s3_3 <= direct_out_b1000003_c33_s3_use_e33_exclude_c33_s3;
    lreg_b1000003_c34_s3_3 <= direct_out_b1000003_c34_s3_use_e34_exclude_c34_s3;
    lreg_b1000003_c35_s6_6 <= direct_out_b1000003_c35_s6_use_e35_exclude_c35_s6;
    lreg_b1000003_c35_s12_12 <= direct_out_b1000003_c35_s12_use_e35_exclude_c35_s12;
    if (blk1000005_r0_c0_commit) lreg_b1000005_c0_s0_0 <= direct_out_b1000005_c0_s0_use_e0_exclude_c0_s0;
end

endmodule

module siderix_kernel (
    input clk,
    input rst_n,
    input [63:0] s_axis_cfg_tdata,
    input s_axis_cfg_tvalid,
    output s_axis_cfg_tready,
    input [63:0] s_axis_adc_tdata,
    input s_axis_adc_tvalid,
    output s_axis_adc_tready,
    output [31:0] m_axis_dac_tdata,
    output m_axis_dac_tvalid,
    input m_axis_dac_tready,
    output [31:0] m_axis_iq_tdata,
    output m_axis_iq_tvalid,
    input m_axis_iq_tready,
    output m_axis_iq_tlast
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
    string siderix_stream_m_axis_dac;
    string siderix_stream_m_axis_iq;
    `endif
    wire [63:0] s_axis_cfg_transfer = ({32'b0, s_axis_cfg_tdata[31:0]} | {s_axis_cfg_tdata[63:32], 32'b0});
    wire [63:0] s_axis_adc_transfer = ({32'b0, s_axis_adc_tdata[31:0]} | {s_axis_adc_tdata[63:32], 32'b0});
    wire [31:0] m_axis_dac_transfer;
    assign m_axis_dac_tdata = m_axis_dac_transfer[31:0];
    wire [31:0] m_axis_iq_transfer;
    assign m_axis_iq_tdata = m_axis_iq_transfer[31:0];
    wire [0:0] ret_q;
    (* DONT_TOUCH = "TRUE" *)
    reg service0_launch_q = 1'd0;
    wire running_q;
    wire done_q;
    wire accept_start;
    wire service0_active;
    wire endpoint0_ready;
    wire endpoint1_ready;
    reg endpoint_i4294967295_p2_c0_has_space_q = 1'd1;
    wire endpoint_i4294967295_p2_c0_valid;
    wire endpoint_i4294967295_p2_c0_available;
    wire endpoint_i4294967295_p2_c0_available_next;
    wire endpoint_i4294967295_p2_c0_handshake;
    wire endpoint_i4294967295_p2_c0_enqueue;
    wire endpoint_i4294967295_p2_c0_drained;
    wire [31:0] endpoint_i4294967295_p2_c0_enqueue_field0;
    wire endpoint_i4294967295_p3_c0_valid;
    wire endpoint_i4294967295_p3_c0_available;
    wire endpoint_i4294967295_p3_c0_handshake;
    wire endpoint_i4294967295_p3_c0_enqueue;
    wire endpoint_i4294967295_p3_c0_drained;
    wire [31:0] endpoint_i4294967295_p3_c0_enqueue_field0;
    wire endpoint_i4294967295_p3_c0_enqueue_field1;
    wire [31:0] endpoint_i4294967295_p2_c0_field0;
    wire [5:0] endpoint_i4294967295_p2_c0_occupancy;
    siderix_kernel__siderix_fifo_ram #(
        .DATA_W(32),
        .DEPTH(40),
        .READ_LATENCY(0),
        .RAM_STYLE("distributed")
    ) endpoint6_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i4294967295_p2_c0_enqueue),
        .pop(endpoint_i4294967295_p2_c0_handshake),
        .din({endpoint_i4294967295_p2_c0_enqueue_field0}),
        .dout({endpoint_i4294967295_p2_c0_field0}),
        .occupancy(endpoint_i4294967295_p2_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i4294967295_p2_c0_enqueue && !endpoint_i4294967295_p2_c0_handshake && endpoint_i4294967295_p2_c0_occupancy >= 40) $fatal(1, "endpoint endpoint_i4294967295_p2_c0_occupancy overflow");
    `endif
    wire [31:0] endpoint_i4294967295_p3_c0_field0;
    wire endpoint_i4294967295_p3_c0_field1;
    wire [1:0] endpoint_i4294967295_p3_c0_occupancy;
    siderix_kernel__siderix_fifo_ram #(
        .DATA_W(33),
        .DEPTH(2),
        .READ_LATENCY(0),
        .RAM_STYLE("distributed")
    ) endpoint7_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i4294967295_p3_c0_enqueue),
        .pop(endpoint_i4294967295_p3_c0_handshake),
        .din({endpoint_i4294967295_p3_c0_enqueue_field1, endpoint_i4294967295_p3_c0_enqueue_field0}),
        .dout({endpoint_i4294967295_p3_c0_field1, endpoint_i4294967295_p3_c0_field0}),
        .occupancy(endpoint_i4294967295_p3_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i4294967295_p3_c0_enqueue && !endpoint_i4294967295_p3_c0_handshake && endpoint_i4294967295_p3_c0_occupancy >= 2) $fatal(1, "endpoint endpoint_i4294967295_p3_c0_occupancy overflow");
    `endif
    wire [31:0] endpoint0_ingress0 = s_axis_cfg_transfer[31:0];
    wire [31:0] endpoint0_ingress1 = s_axis_cfg_transfer[63:32];
    assign s_axis_cfg_tready = endpoint0_ready;
    wire [31:0] endpoint1_ingress0 = s_axis_adc_transfer[31:0];
    wire [31:0] endpoint1_ingress1 = s_axis_adc_transfer[63:32];
    assign s_axis_adc_tready = endpoint1_ready;
    assign m_axis_dac_tvalid = endpoint_i4294967295_p2_c0_valid;
    assign m_axis_dac_transfer = endpoint_i4294967295_p2_c0_field0[31:0];
    assign m_axis_iq_tvalid = endpoint_i4294967295_p3_c0_valid;
    assign m_axis_iq_transfer = endpoint_i4294967295_p3_c0_field0[31:0];
    assign m_axis_iq_tlast = endpoint_i4294967295_p3_c0_field1;
    `ifdef SIDERIX_OBSERVE
    assign u_rr_f0_i0.siderix_observe = siderix_observe;
    assign u_rr_f0_i0.siderix_clock = siderix_clock;
    assign u_rr_f0_i0.siderix_transcript = siderix_transcript;
    always_comb u_rr_f0_i0.siderix_process = {siderix_process, "/0"};
    `endif
    `ifdef SIDERIX_OBSERVE
    always_comb u_rr_f0_i0.siderix_stream_s_axis_cfg = siderix_stream_s_axis_cfg;
    always_comb u_rr_f0_i0.siderix_stream_s_axis_adc = siderix_stream_s_axis_adc;
    always_comb u_rr_f0_i0.siderix_stream_m_axis_dac = siderix_stream_m_axis_dac;
    always_comb u_rr_f0_i0.siderix_stream_m_axis_iq = siderix_stream_m_axis_iq;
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
    wire operator0_endpoint2_consume;
    wire operator0_endpoint2_ready;
    wire [5:0] operator0_endpoint2_reserved;
    wire operator0_endpoint2_quota;
    wire operator0_endpoint2_enqueue;
    wire [5:0] operator0_endpoint2_release;
    wire operator0_endpoint2_publication;
    wire [5:0] operator0_endpoint2_reserved_next;
    wire operator0_endpoint2_quota_next;
    wire [31:0] operator0_endpoint2_field0;
    wire operator0_endpoint3_consume;
    wire operator0_endpoint3_ready;
    wire operator0_endpoint3_reserved;
    wire operator0_endpoint3_quota;
    wire operator0_endpoint3_enqueue;
    wire operator0_endpoint3_release;
    wire operator0_endpoint3_publication;
    wire [31:0] operator0_endpoint3_field0;
    wire operator0_endpoint3_field1;
    siderix_kernel__siderix_operator_f0_d1000000001_service0_start u_rr_f0_i0 (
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
        .stream_pin_endpoint1_ingress0(endpoint1_ingress0),
        .stream_pin_endpoint1_ingress1(endpoint1_ingress1),
        .stream_pin_endpoint2_available(endpoint_i4294967295_p2_c0_available),
        .stream_pin_endpoint2_handshake(endpoint_i4294967295_p2_c0_handshake),
        .stream_pin_endpoint2_consume(operator0_endpoint2_consume),
        .stream_pin_endpoint2_drained(endpoint_i4294967295_p2_c0_drained),
        .stream_pin_endpoint2_valid(endpoint_i4294967295_p2_c0_valid),
        .stream_pin_endpoint2_ready(operator0_endpoint2_ready),
        .stream_pin_endpoint2_reserved(operator0_endpoint2_reserved),
        .stream_pin_endpoint2_quota(operator0_endpoint2_quota),
        .stream_pin_endpoint2_enqueue(operator0_endpoint2_enqueue),
        .stream_pin_endpoint2_release(operator0_endpoint2_release),
        .stream_pin_endpoint2_publication(operator0_endpoint2_publication),
        .stream_pin_endpoint2_available_next(endpoint_i4294967295_p2_c0_available_next),
        .stream_pin_endpoint2_reserved_next(operator0_endpoint2_reserved_next),
        .stream_pin_endpoint2_quota_next(operator0_endpoint2_quota_next),
        .stream_pin_endpoint2_field0(operator0_endpoint2_field0),
        .stream_pin_endpoint3_available(endpoint_i4294967295_p3_c0_available),
        .stream_pin_endpoint3_handshake(endpoint_i4294967295_p3_c0_handshake),
        .stream_pin_endpoint3_consume(operator0_endpoint3_consume),
        .stream_pin_endpoint3_drained(endpoint_i4294967295_p3_c0_drained),
        .stream_pin_endpoint3_valid(endpoint_i4294967295_p3_c0_valid),
        .stream_pin_endpoint3_ready(operator0_endpoint3_ready),
        .stream_pin_endpoint3_reserved(operator0_endpoint3_reserved),
        .stream_pin_endpoint3_quota(operator0_endpoint3_quota),
        .stream_pin_endpoint3_enqueue(operator0_endpoint3_enqueue),
        .stream_pin_endpoint3_release(operator0_endpoint3_release),
        .stream_pin_endpoint3_publication(operator0_endpoint3_publication),
        .stream_pin_endpoint3_field0(operator0_endpoint3_field0),
        .stream_pin_endpoint3_field1(operator0_endpoint3_field1)
    );
    // Architectural write networks (one-hot per context row)

    always @(posedge clk) begin
    end
    assign running_q = rst_n;
    assign done_q = 0;
    assign accept_start = 0;
    assign service0_active = 1'd1;
    assign endpoint0_ready = operator0_endpoint0_ready;
    assign endpoint1_ready = operator0_endpoint1_ready;
    always @(posedge clk) begin
        if (!rst_n) service0_launch_q <= 1'd0;
        else service0_launch_q <= rst_n;
    end
    assign endpoint_i4294967295_p2_c0_valid = (|endpoint_i4294967295_p2_c0_occupancy);
    wire endpoint_i4294967295_p2_c0_has_space_next = ($unsigned(((({{1{1'b0}}, endpoint_i4294967295_p2_c0_occupancy} + {{6{1'b0}}, operator0_endpoint2_enqueue}) - {{6{1'b0}}, endpoint_i4294967295_p2_c0_handshake}) + {{1{1'b0}}, operator0_endpoint2_reserved_next})) < $unsigned(7'd40));
    assign endpoint_i4294967295_p2_c0_available = ((!operator0_endpoint2_quota) | endpoint_i4294967295_p2_c0_has_space_q);
    assign endpoint_i4294967295_p2_c0_available_next = ((!operator0_endpoint2_quota_next) | endpoint_i4294967295_p2_c0_has_space_next);
    assign endpoint_i4294967295_p2_c0_handshake = ((|endpoint_i4294967295_p2_c0_occupancy) & m_axis_dac_tready);
    assign endpoint_i4294967295_p2_c0_enqueue = operator0_endpoint2_enqueue;
    assign endpoint_i4294967295_p2_c0_drained = ((!(|endpoint_i4294967295_p2_c0_occupancy)) & (!(|operator0_endpoint2_reserved)));
    assign endpoint_i4294967295_p2_c0_enqueue_field0 = operator0_endpoint2_field0;
    assign endpoint_i4294967295_p3_c0_valid = (|endpoint_i4294967295_p3_c0_occupancy);
    assign endpoint_i4294967295_p3_c0_available = ((!operator0_endpoint3_quota) | (!endpoint_i4294967295_p3_c0_occupancy[1]));
    assign endpoint_i4294967295_p3_c0_handshake = ((|endpoint_i4294967295_p3_c0_occupancy) & m_axis_iq_tready);
    assign endpoint_i4294967295_p3_c0_enqueue = operator0_endpoint3_enqueue;
    assign endpoint_i4294967295_p3_c0_drained = (!(|endpoint_i4294967295_p3_c0_occupancy));
    assign endpoint_i4294967295_p3_c0_enqueue_field0 = operator0_endpoint3_field0;
    assign endpoint_i4294967295_p3_c0_enqueue_field1 = operator0_endpoint3_field1;
    always @(posedge clk) begin
        if (!rst_n) endpoint_i4294967295_p2_c0_has_space_q <= 1'd1;
        else endpoint_i4294967295_p2_c0_has_space_q <= endpoint_i4294967295_p2_c0_has_space_next;
    end
    assign ret_q = 0;
endmodule

