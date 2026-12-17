// SPDX-License-Identifier: GPL-3.0-only
`timescale 1ns/1ps
module regfile (
    input  logic        clk,
    input  logic        we,
    input  logic [4:0]  waddr,
    input  logic [63:0] wdata,
    input  logic [4:0]  raddr1,
    input  logic [4:0]  raddr2,
    output logic [63:0] rdata1,
    output logic [63:0] rdata2
);
    logic [63:0] regs [32];
    integer i;
    initial for (i = 0; i < 32; i = i + 1) regs[i] = 64'b0;

    always_ff @(posedge clk) begin
        if (we && waddr != 5'b0) regs[waddr] <= wdata;
    end
    // Write-first bypass so ID sees a WB write in the same cycle.
    assign rdata1 = (raddr1 == 5'b0) ? 64'b0 :
                    (we && waddr == raddr1) ? wdata : regs[raddr1];
    assign rdata2 = (raddr2 == 5'b0) ? 64'b0 :
                    (we && waddr == raddr2) ? wdata : regs[raddr2];
endmodule
