// SPDX-License-Identifier: GPL-3.0-only
// Direct-mapped cache, 32-byte lines, write-through with write-no-allocate.
// Backing store interface is one 64-bit word per request (mem_req/mem_rvalid).
// CPU side: assert cpu_req with cpu_addr; cpu_ready pulses when cpu_rdata is
// valid (reads) or the write has been accepted by the backing store (writes).
// This unit is verified standalone; the SoC in this revision runs the core
// against on-chip RAM directly and does not yet insert this cache in the
// pipeline (see README, "Integration boundary").
`timescale 1ns/1ps
module cache #(
    parameter int SETS = 128          // 128 * 32 B = 4 KiB
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        cpu_req,
    input  logic        cpu_we,
    input  logic [63:0] cpu_addr,
    input  logic [63:0] cpu_wdata,
    input  logic [7:0]  cpu_wstrb,
    output logic        cpu_ready,
    output logic [63:0] cpu_rdata,
    output logic        mem_req,
    output logic        mem_we,
    output logic [63:0] mem_addr,
    output logic [63:0] mem_wdata,
    output logic [7:0]  mem_wstrb,
    input  logic        mem_rvalid,
    input  logic [63:0] mem_rdata
);
    localparam int IDXW = $clog2(SETS);
    // line: [valid][tag][4 x 64-bit words]
    logic              valid [SETS];
    logic [63:0]       tag   [SETS];
    logic [63:0]       data  [SETS][4];

    typedef enum logic [1:0] {IDLE, REFILL, REFILL_ISSUE, WRITE_THROUGH} state_t;
    state_t state;
    logic [63:0] req_addr, req_wdata;
    logic [7:0]  req_wstrb;
    logic [1:0]  refill_word;
    integer i;

    wire [IDXW-1:0] idx = cpu_addr[5 +: IDXW];
    wire [IDXW-1:0] ridx = req_addr[5 +: IDXW];
    wire hit = valid[idx] && (tag[idx] == {cpu_addr[63:5+IDXW], {(5+IDXW){1'b0}}});

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            state <= IDLE; cpu_ready <= 1'b0; mem_req <= 1'b0;
            for (i = 0; i < SETS; i = i + 1) valid[i] = 1'b0;
        end else begin
            cpu_ready <= 1'b0;
            unique case (state)
                IDLE: begin
                    mem_req <= 1'b0;
                    if (cpu_req) begin
                        req_addr <= cpu_addr; req_wdata <= cpu_wdata;
                        req_wstrb <= cpu_wstrb;
                        if (cpu_we) begin
                            // Write-through; update line too on hit.
                            if (hit) begin
                                for (i = 0; i < 8; i = i + 1)
                                    if (cpu_wstrb[i])
                                        data[idx][cpu_addr[4:3]][i*8 +: 8] <= cpu_wdata[i*8 +: 8];
                            end
                            mem_req <= 1'b1; mem_we <= 1'b1;
                            mem_addr <= cpu_addr; mem_wdata <= cpu_wdata;
                            mem_wstrb <= cpu_wstrb;
                            state <= WRITE_THROUGH;
                        end else if (hit) begin
                            cpu_rdata <= data[idx][cpu_addr[4:3]];
                            cpu_ready <= 1'b1;
                        end else begin
                            refill_word <= 2'b0;
                            mem_req <= 1'b1; mem_we <= 1'b0;
                            mem_addr <= {cpu_addr[63:5], 5'b0};
                            mem_wstrb <= 8'b0;
                            state <= REFILL;
                        end
                    end
                end
                REFILL: begin
                    if (mem_rvalid) begin
                        data[ridx][refill_word] <= mem_rdata;
                        if (refill_word == 2'd3) begin
                            valid[ridx] <= 1'b1;
                            tag[ridx] <= {req_addr[63:5+IDXW], {(5+IDXW){1'b0}}};
                            cpu_rdata <= (req_addr[4:3] == 2'd3) ? mem_rdata
                                                                 : data[ridx][req_addr[4:3]];
                            cpu_ready <= 1'b1;
                            mem_req <= 1'b0;
                            state <= IDLE;
                        end else begin
                            refill_word <= refill_word + 2'd1;
                            mem_addr <= mem_addr + 64'd8;
                            mem_req <= 1'b0;   // drop req; reissue next cycle
                            state <= REFILL_ISSUE;
                        end
                    end else begin
                        mem_req <= 1'b1;
                    end
                end
                REFILL_ISSUE: begin
                    mem_req <= 1'b1;
                    state <= REFILL;
                end
                WRITE_THROUGH: begin
                    if (mem_rvalid) begin
                        cpu_ready <= 1'b1;
                        mem_req <= 1'b0;
                        state <= IDLE;
                    end else begin
                        mem_req <= 1'b1;
                    end
                end
                default: state <= IDLE;
            endcase
        end
    end
endmodule
