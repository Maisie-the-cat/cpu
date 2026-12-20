// SPDX-License-Identifier: GPL-3.0-only
// Set-associative write-through, write-allocate cache with combinational
// hit read, designed to sit in the SoC datapath: the core stalls while
// `miss` is asserted and the refill FSM fills the line from backing RAM.
// Default geometry: 256 sets x 4 ways x 64 B lines = 64 KiB. The SoC
// instantiates one for instructions and one for data: 128 KiB total.
// Replacement is round-robin per set. Backing interface: mem_req with
// mem_ready grant in the same cycle (combinational-read RAM); writes are
// presented for one granted cycle.
`timescale 1ns/1ps
module cache #(
    parameter int SETS = 256,
    parameter int WAYS = 4
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        cpu_req,
    input  logic        cpu_we,
    input  logic [63:0] cpu_addr,
    input  logic [63:0] cpu_wdata,
    input  logic [7:0]  cpu_wstrb,
    input  logic [63:0] cpu_req_id,  // changes per request; prevents replay
    output logic        hit,
    output logic        miss,          // req present but not serviceable yet
    output logic [63:0] cpu_rdata,
    output logic        mem_req,
    output logic        mem_we,
    output logic [63:0] mem_addr,
    output logic [63:0] mem_wdata,
    output logic [7:0]  mem_wstrb,
    input  logic        mem_ready,
    input  logic [63:0] mem_rdata,
    input  logic        invalidate_en,
    input  logic [63:0] invalidate_addr,
    input  logic        flush
);
    localparam int IDXW = $clog2(SETS);
    localparam int WAYW = $clog2(WAYS);
    // 64-byte lines: offset [5:0], index [6 +: IDXW], tag above.
    logic              valid [SETS][WAYS];
    logic [63-IDXW-6:0] tag  [SETS][WAYS];
    logic [63:0]       data  [SETS][WAYS][8];
    logic [WAYW-1:0]   victim [SETS];

    wire [IDXW-1:0] idx = cpu_addr[6 +: IDXW];
    wire [63-IDXW-6:0] ctag = cpu_addr[63:6+IDXW];

    logic [WAYW-1:0] hit_way;
    always_comb begin
        hit = 1'b0; hit_way = '0; cpu_rdata = 64'b0;
        for (int w = 0; w < WAYS; w++) begin
            if (valid[idx][w] && tag[idx][w] == ctag) begin
                hit = 1'b1; hit_way = w[WAYW-1:0];
                cpu_rdata = data[idx][w][cpu_addr[5:3]];
            end
        end
    end

    typedef enum logic [1:0] {IDLE, REFILL, WRITE_THROUGH, WAIT_DROP} state_t;
    state_t state;
    logic [63:0] req_addr, req_wdata;
    logic [7:0]  req_wstrb;
    logic        req_we;
    logic [63:0] req_id;
    logic [2:0]  refill_word;
    logic [WAYW-1:0] fill_way;

    wire [IDXW-1:0] ridx = req_addr[6 +: IDXW];
    assign miss = cpu_req && (!hit || state == WRITE_THROUGH ||
                              (cpu_we && state == IDLE && hit) ||
                              (state == WAIT_DROP &&
                               cpu_req_id != req_id));
    // A write hit needs one write-through cycle before the core may retire
    // the store, hence miss during that cycle; WAIT_DROP prevents the held
    // request (core stalled by the other cache) being replayed.

    always_comb begin
        mem_req = 1'b0; mem_we = 1'b0; mem_addr = req_addr;
        mem_wdata = req_wdata; mem_wstrb = req_wstrb;
        if (state == REFILL) begin
            mem_req = 1'b1; mem_we = 1'b0;
            mem_addr = {req_addr[63:6], refill_word, 3'b0};
            mem_wstrb = 8'b0;
        end else if (state == WRITE_THROUGH) begin
            mem_req = 1'b1; mem_we = 1'b1;
        end
    end

    integer s, w, i;
    logic [63:0] merged;
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            state <= IDLE;
            for (s = 0; s < SETS; s = s + 1) begin
                victim[s] = '0;
                for (w = 0; w < WAYS; w = w + 1) valid[s][w] = 1'b0;
            end
        end else if (flush) begin
            for (s = 0; s < SETS; s = s + 1)
                for (w = 0; w < WAYS; w = w + 1) valid[s][w] = 1'b0;
            state <= IDLE;
        end else begin
            if (invalidate_en) begin
                for (w = 0; w < WAYS; w = w + 1)
                    if (valid[invalidate_addr[6 +: IDXW]][w] &&
                        tag[invalidate_addr[6 +: IDXW]][w] ==
                            invalidate_addr[63:6+IDXW])
                        valid[invalidate_addr[6 +: IDXW]][w] <= 1'b0;
            end
            unique case (state)
                IDLE: begin
                    if (cpu_req && !hit) begin
                        req_addr <= cpu_addr; req_wdata <= cpu_wdata;
                        req_wstrb <= cpu_wstrb; req_we <= cpu_we; req_id <= cpu_req_id;
                        refill_word <= 3'b0;
                        fill_way <= victim[idx];
                        victim[idx] <= victim[idx] + 1'b1;
                        state <= REFILL;
                    end else if (cpu_req && cpu_we && hit) begin
                        req_addr <= cpu_addr; req_wdata <= cpu_wdata;
                        req_wstrb <= cpu_wstrb; req_we <= 1'b1; req_id <= cpu_req_id;
                        for (i = 0; i < 8; i = i + 1)
                            if (cpu_wstrb[i])
                                data[idx][hit_way][cpu_addr[5:3]][i*8 +: 8]
                                    <= cpu_wdata[i*8 +: 8];
                        state <= WRITE_THROUGH;
                    end
                end
                REFILL: begin
                    if (mem_ready) begin
                        if (!(refill_word == 3'd7 && req_we &&
                              req_addr[5:3] == 3'd7))
                            data[ridx][fill_way][refill_word] <= mem_rdata;
                        if (refill_word == 3'd7) begin
                            valid[ridx][fill_way] <= 1'b1;
                            tag[ridx][fill_way] <= req_addr[63:6+IDXW];
                            if (req_we) begin
                                // Merge the store into the filled line; if
                                // it targets the last word, mem_rdata is
                                // the base (data[] write above is pending).
                                if (req_addr[5:3] == 3'd7) begin
                                    merged = mem_rdata;
                                    for (i = 0; i < 8; i = i + 1)
                                        if (req_wstrb[i])
                                            merged[i*8 +: 8] =
                                                req_wdata[i*8 +: 8];
                                    data[ridx][fill_way][3'd7] <= merged;
                                end else begin
                                    for (i = 0; i < 8; i = i + 1)
                                        if (req_wstrb[i])
                                            data[ridx][fill_way][req_addr[5:3]][i*8 +: 8]
                                                <= req_wdata[i*8 +: 8];
                                end
                                state <= WRITE_THROUGH;
                            end else begin
                                state <= IDLE;
                            end
                        end else begin
                            refill_word <= refill_word + 3'd1;
                        end
                    end
                end
                WRITE_THROUGH: begin
                    if (mem_ready) state <= WAIT_DROP;
                end
                WAIT_DROP: begin
                    if (!cpu_req || cpu_req_id != req_id)
                        state <= IDLE;
                end
                default: state <= IDLE;
            endcase
        end
    end
endmodule
