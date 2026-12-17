// SPDX-License-Identifier: GPL-3.0-only
// RV64IM ALU. Multiply/divide are combinational in this revision: correct in
// simulation, but a pipelined multiplier and iterative divider are required
// before any timing claim can be made for a physical target.
`timescale 1ns/1ps
module alu (
    input  logic [5:0]  op,
    input  logic [63:0] a,
    input  logic [63:0] b,
    output logic [63:0] y
);
    localparam logic [5:0]
        OP_ADD=0, OP_SUB=1, OP_SLL=2, OP_SLT=3, OP_SLTU=4, OP_XOR=5,
        OP_SRL=6, OP_SRA=7, OP_OR=8, OP_AND=9,
        OP_ADDW=10, OP_SUBW=11, OP_SLLW=12, OP_SRLW=13, OP_SRAW=14,
        OP_MUL=15, OP_MULH=16, OP_MULHSU=17, OP_MULHU=18,
        OP_DIV=19, OP_DIVU=20, OP_REM=21, OP_REMU=22,
        OP_MULW=23, OP_DIVW=24, OP_DIVUW=25, OP_REMW=26, OP_REMUW=27,
        OP_PASSB=28;

    logic signed [63:0] sa, sb;
    logic signed [127:0] prod_ss, prod_su;
    logic [127:0] prod_uu;
    assign sa = a; assign sb = b;
    assign prod_ss = sa * sb;
    assign prod_su = sa * $signed({1'b0, b});
    assign prod_uu = a * b;

    logic [31:0] r32;
    logic signed [31:0] rs32;
    always_comb begin
        r32 = 32'b0; rs32 = 32'sb0;
        unique case (op)
            OP_ADD:  y = a + b;
            OP_SUB:  y = a - b;
            OP_SLL:  y = a << b[5:0];
            OP_SLT:  y = {63'b0, sa < sb};
            OP_SLTU: y = {63'b0, a < b};
            OP_XOR:  y = a ^ b;
            OP_SRL:  y = a >> b[5:0];
            OP_SRA:  y = sa >>> b[5:0];
            OP_OR:   y = a | b;
            OP_AND:  y = a & b;
            OP_ADDW: begin r32 = a[31:0] + b[31:0]; y = {{32{r32[31]}}, r32}; end
            OP_SUBW: begin r32 = a[31:0] - b[31:0]; y = {{32{r32[31]}}, r32}; end
            OP_SLLW: begin r32 = a[31:0] << b[4:0]; y = {{32{r32[31]}}, r32}; end
            OP_SRLW: begin r32 = a[31:0] >> b[4:0]; y = {{32{r32[31]}}, r32}; end
            OP_SRAW: begin rs32 = $signed(a[31:0]) >>> b[4:0]; y = {{32{rs32[31]}}, rs32}; end
            OP_MUL:    y = prod_uu[63:0];
            OP_MULH:   y = prod_ss[127:64];
            OP_MULHSU: y = prod_su[127:64];
            OP_MULHU:  y = prod_uu[127:64];
            OP_DIV:  y = (b == 0) ? {64{1'b1}} :
                         (a == 64'h8000_0000_0000_0000 && b == {64{1'b1}}) ? a :
                         $unsigned(sa / sb);
            OP_DIVU: y = (b == 0) ? {64{1'b1}} : a / b;
            OP_REM:  y = (b == 0) ? a :
                         (a == 64'h8000_0000_0000_0000 && b == {64{1'b1}}) ? 64'b0 :
                         $unsigned(sa % sb);
            OP_REMU: y = (b == 0) ? a : a % b;
            OP_MULW: begin r32 = a[31:0] * b[31:0]; y = {{32{r32[31]}}, r32}; end
            OP_DIVW: begin
                
                if (b[31:0] == 0) rs32 = -32'sd1;
                else if (a[31:0] == 32'h8000_0000 && b[31:0] == 32'hffff_ffff) rs32 = a[31:0];
                else rs32 = $signed(a[31:0]) / $signed(b[31:0]);
                y = {{32{rs32[31]}}, rs32};
            end
            OP_DIVUW: begin
                
                r32 = (b[31:0] == 0) ? 32'hffff_ffff : a[31:0] / b[31:0];
                y = {{32{r32[31]}}, r32};
            end
            OP_REMW: begin
                
                if (b[31:0] == 0) rs32 = a[31:0];
                else if (a[31:0] == 32'h8000_0000 && b[31:0] == 32'hffff_ffff) rs32 = 32'b0;
                else rs32 = $signed(a[31:0]) % $signed(b[31:0]);
                y = {{32{rs32[31]}}, rs32};
            end
            OP_REMUW: begin
                
                r32 = (b[31:0] == 0) ? a[31:0] : a[31:0] % b[31:0];
                y = {{32{r32[31]}}, r32};
            end
            OP_PASSB: y = b;
            default:  y = 64'b0;
        endcase
    end
endmodule
