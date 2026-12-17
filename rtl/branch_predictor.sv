// SPDX-License-Identifier: GPL-3.0-only
// 256-entry 2-bit saturating-counter BHT with a 64-entry direct-mapped BTB.
// Prediction is combinational from the fetch PC; update happens at branch
// resolution in EX.
`timescale 1ns/1ps
module branch_predictor (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [63:0] fetch_pc,
    output logic        pred_taken,
    output logic [63:0] pred_target,
    input  logic        update_en,
    input  logic [63:0] update_pc,
    input  logic        update_taken,
    input  logic [63:0] update_target
);
    logic [1:0]  bht [256];
    logic [63:0] btb_target [64];
    logic [57:0] btb_tag [64];
    logic        btb_valid [64];
    integer i;

    wire [7:0] fidx = fetch_pc[9:2];
    wire [5:0] fbidx = fetch_pc[7:2];
    wire btb_hit = btb_valid[fbidx] && (btb_tag[fbidx] == fetch_pc[63:6]);
    assign pred_taken  = btb_hit && bht[fidx][1];
    assign pred_target = btb_target[fbidx];

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            for (i = 0; i < 256; i = i + 1) bht[i] = 2'b01;
            for (i = 0; i < 64; i = i + 1) btb_valid[i] = 1'b0;
        end else if (update_en) begin
            if (update_taken) begin
                if (bht[update_pc[9:2]] != 2'b11)
                    bht[update_pc[9:2]] <= bht[update_pc[9:2]] + 2'd1;
                btb_valid[update_pc[7:2]]  <= 1'b1;
                btb_tag[update_pc[7:2]]    <= update_pc[63:6];
                btb_target[update_pc[7:2]] <= update_target;
            end else begin
                if (bht[update_pc[9:2]] != 2'b00)
                    bht[update_pc[9:2]] <= bht[update_pc[9:2]] - 2'd1;
            end
        end
    end
endmodule
