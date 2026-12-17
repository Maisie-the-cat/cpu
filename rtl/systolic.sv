// SPDX-License-Identifier: GPL-3.0-only
// 8x8 weight-stationary systolic array for INT8 inference.
// Computes y[n] = sum_k W[k][n] * x[k] with INT32 accumulation; a GEMM is a
// stream of matrix-vector products, one vector accepted per cycle once the
// pipeline is full (64 MACs/cycle peak). Activations flow left-to-right,
// partial sums top-to-bottom. The caller skews x by row (x[k] delayed k
// cycles); outputs y[n] emerge skewed by column and are deskewed here, so
// out_valid pulses once per completed vector with all 8 results aligned.
// Latency from first skewed input to out_valid: 15 cycles.
`timescale 1ns/1ps
module systolic_array (
    input  logic               clk,
    input  logic               rst_n,
    // Weight load: one row (8 x INT8) per cycle
    input  logic               w_load,
    input  logic [2:0]         w_row,
    input  logic [63:0]        w_data,  // 8 x INT8, lane n at [n*8 +: 8]
    // Activation stream (skewed by caller)
    input  logic               in_valid,
    input  logic [63:0]        a_in,    // 8 x INT8, lane k at [k*8 +: 8]
    output logic               out_valid,
    output logic [255:0]       y_out,   // 8 x INT32, lane n at [n*32 +: 32]
    output logic [63:0]        mac_count   // total MACs issued, for perf tests
);
    logic signed [7:0]  wgt [8][8];
    logic signed [7:0]  a_reg [8][8];    // activation at PE[k][n], moves right
    logic signed [31:0] psum [8][8];     // partial sum leaving PE[k][n] downward
    integer k, n;

    // Deskew output columns: column n finishes n cycles after column 0.
    logic signed [31:0] deskew [8][8];
    logic [15:0] valid_pipe;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            out_valid <= 1'b0; mac_count <= 64'b0; valid_pipe <= 16'b0;
            for (k = 0; k < 8; k = k + 1) begin
                for (n = 0; n < 8; n = n + 1) begin
                    wgt[k][n] = 8'sb0; a_reg[k][n] = 8'sb0; psum[k][n] = 32'sb0;
                    deskew[k][n] = 32'sb0;
                end
            end
        end else begin
            if (w_load)
                for (n = 0; n < 8; n = n + 1) wgt[w_row][n] <= w_data[n*8 +: 8];

            // PE array
            for (k = 0; k < 8; k = k + 1) begin
                for (n = 0; n < 8; n = n + 1) begin
                    logic signed [7:0]  a_here;
                    logic signed [31:0] p_in;
                    a_here = (n == 0) ? a_in[k*8 +: 8] : a_reg[k][n-1];
                    p_in   = (k == 0) ? 32'sb0 : psum[k-1][n];
                    a_reg[k][n] <= a_here;
                    psum[k][n]  <= p_in + (a_here) * (wgt[k][n]);
                end
            end
            if (in_valid) mac_count <= mac_count + 64'd64;

            // Valid pipeline: input at t, column-0 result leaves bottom row
            // after 8 (rows) + 0 (cols) steps; deskew aligns the rest.
            valid_pipe <= {valid_pipe[14:0], in_valid};
            for (n = 0; n < 8; n = n + 1) begin
                deskew[n][0] <= psum[7][n];
                for (k = 1; k < 8; k = k + 1) deskew[n][k] <= deskew[n][k-1];
            end
            out_valid <= valid_pipe[14];
        end
    end
    // Combinational deskewed outputs (registered psum/deskew are the state).
    always_comb begin
        y_out[0*32 +: 32] = deskew[0][7];
        for (int j = 1; j < 8; j++) y_out[j*32 +: 32] = deskew[j][7-j];
    end
endmodule
