// SPDX-License-Identifier: GPL-3.0-only
// Self-checking testbench for systolic_fp64 (8x8 FP64 systolic array).
// Phases: exact 8x8x8 GEMM (exactly representable fractions/negatives,
// reference computed in real arithmetic, which is exact for these values),
// RNE tie cases, subnormal/overflow, FMA single-rounding vs separate
// multiply-then-add, exact cancellation sign, inf/NaN propagation, a
// finite vector after the specials, and single-element weight reload.
// Every cycle also checks out_valid timing: exactly 15 cycles after the
// in_valid cycle, one pulse per vector, none otherwise. mac_count is
// checked cumulatively. Prints PASS/FAIL and finishes nonzero on failure
// via $fatal.
`timescale 1ns/1ps
module tb_systolic_fp64;
    logic clk = 1'b0, rst_n = 1'b0;
    always #5 clk = ~clk;

    logic        w_load, in_valid, out_valid;
    logic [2:0]  w_row, w_col;
    logic [63:0] w_data;
    logic [511:0] a_in, y_out;
    logic [63:0] mac_count;

    systolic_fp64 dut (.clk(clk), .rst_n(rst_n), .w_load(w_load),
        .w_row(w_row), .w_col(w_col), .w_data(w_data),
        .in_valid(in_valid), .a_in(a_in), .out_valid(out_valid),
        .y_out(y_out), .mac_count(mac_count));

    integer errors = 0;
    integer checks = 0;
    logic [63:0] exp_macs = 64'b0;

    // Current phase data: weights, up to 8 input vectors, expected outputs.
    logic [63:0] Wb [8][8];
    logic [63:0] Xb [8][8];
    logic [63:0] Yb [8][8];

    function automatic logic is_nan(input logic [63:0] v);
        return (v[62:52] == 11'h7ff) && (v[51:0] != 52'b0);
    endfunction

    task automatic clear_all;
        integer kk, nn;
        begin
            for (kk = 0; kk < 8; kk = kk + 1)
                for (nn = 0; nn < 8; nn = nn + 1) begin
                    Wb[kk][nn] = 64'b0;
                    Xb[kk][nn] = 64'b0;
                    Yb[kk][nn] = 64'b0;
                end
        end
    endtask

    // Load all 64 weights, one element per cycle. Caller must have the
    // pipeline flushed; out_valid must stay low throughout.
    task automatic load_weights(input integer phase);
        integer kk, nn;
        begin
            for (kk = 0; kk < 8; kk = kk + 1) begin
                for (nn = 0; nn < 8; nn = nn + 1) begin
                    @(negedge clk);
                    w_load = 1'b1; w_row = kk[2:0]; w_col = nn[2:0];
                    w_data = Wb[kk][nn];
                    in_valid = 1'b0; a_in = 512'b0;
                    @(posedge clk); #1;
                    checks = checks + 1;
                    if (out_valid !== 1'b0) begin
                        $display("FAIL phase=%0d spurious out_valid during weight load", phase);
                        errors = errors + 1;
                    end
                end
            end
            @(negedge clk); w_load = 1'b0; w_data = 64'b0;
        end
    endtask

    // Stream nv vectors back to back, caller-skewed (lane k at cycle t
    // carries Xb[t-k][k]), then drain. Checks out_valid every cycle
    // (high exactly at t = 15 .. 15+nv-1) and every output lane.
    // NaN expectations match any NaN (payload is not propagated).
    task automatic run_stream(input integer phase, input integer nv);
        integer t, kk, nn, vec;
        logic exp_valid;
        logic [63:0] got, exp;
        begin
            for (t = 0; t < nv + 18; t = t + 1) begin
                @(negedge clk);
                w_load = 1'b0;
                in_valid = (t < nv);
                for (kk = 0; kk < 8; kk = kk + 1)
                    a_in[kk*64 +: 64] = ((t - kk >= 0) && (t - kk < nv))
                                        ? Xb[t-kk][kk] : 64'b0;
                @(posedge clk); #1;
                exp_valid = (t >= 15) && (t < 15 + nv);
                checks = checks + 1;
                if (out_valid !== exp_valid) begin
                    $display("FAIL phase=%0d t=%0d out_valid=%b exp %b (latency/throughput)",
                             phase, t, out_valid, exp_valid);
                    errors = errors + 1;
                end
                if (exp_valid && (out_valid === 1'b1)) begin
                    vec = t - 15;
                    for (nn = 0; nn < 8; nn = nn + 1) begin
                        got = y_out[nn*64 +: 64];
                        exp = Yb[vec][nn];
                        checks = checks + 1;
                        if (is_nan(exp)) begin
                            if (!is_nan(got)) begin
                                $display("FAIL phase=%0d vec=%0d y[%0d]=%h exp NaN",
                                         phase, vec, nn, got);
                                errors = errors + 1;
                            end
                        end else if (got !== exp) begin
                            $display("FAIL phase=%0d vec=%0d y[%0d]=%h exp %h",
                                     phase, vec, nn, got, exp);
                            errors = errors + 1;
                        end
                    end
                end
            end
            @(negedge clk); in_valid = 1'b0; a_in = 512'b0;
            exp_macs = exp_macs + nv * 64;
            checks = checks + 1;
            if (mac_count !== exp_macs) begin
                $display("FAIL phase=%0d mac_count=%0d exp %0d",
                         phase, mac_count, exp_macs);
                errors = errors + 1;
            end
        end
    endtask

    integer m, k, n;
    real Wr [8][8];
    real Ar [8][8];
    real acc;
    localparam logic [63:0] QNAN = 64'h7ff8_0000_0000_0000;
    localparam logic [63:0] PINF = 64'h7ff0_0000_0000_0000;
    localparam logic [63:0] NINF = 64'hfff0_0000_0000_0000;

    initial begin
        w_load = 1'b0; in_valid = 1'b0; w_row = 3'b0; w_col = 3'b0;
        w_data = 64'b0; a_in = 512'b0;
        repeat (4) @(posedge clk);
        #1;
        checks = checks + 1;
        if ((out_valid !== 1'b0) || (mac_count !== 64'b0) ||
            (y_out !== 512'b0)) begin
            $display("FAIL reset state out_valid=%b mac_count=%0d y_out=%h",
                     out_valid, mac_count, y_out);
            errors = errors + 1;
        end
        @(negedge clk); rst_n = 1'b1;

        // ---- Phase 1: 8x8x8 GEMM, exact fractions and negatives ----
        // W[k][n] in [-1,1] in quarters, A[m][k] in [-2.5,2.5] in halves;
        // every product and partial sum is exact in FP64, so the real
        // reference and the FMA chain must agree bit for bit.
        clear_all;
        for (k = 0; k < 8; k = k + 1)
            for (n = 0; n < 8; n = n + 1) begin
                Wr[k][n] = (((k*5 + n*3) % 9) - 4) / 4.0;
                Wb[k][n] = $realtobits(Wr[k][n]);
            end
        for (m = 0; m < 8; m = m + 1) begin
            for (k = 0; k < 8; k = k + 1) begin
                Ar[m][k] = (((m*3 + k*7) % 11) - 5) / 2.0;
                Xb[m][k] = $realtobits(Ar[m][k]);
            end
            for (n = 0; n < 8; n = n + 1) begin
                acc = 0.0;
                for (k = 0; k < 8; k = k + 1)
                    acc = acc + Ar[m][k] * Wr[k][n];
                Yb[m][n] = $realtobits(acc);
            end
        end
        // Hardcoded spot checks so a broken reference cannot pass itself:
        // C[0][0] = 2.875, C[3][7] = 0.75.
        checks = checks + 2;
        if (Yb[0][0] !== 64'h4007_0000_0000_0000) begin
            $display("FAIL TB reference C[0][0]=%h exp 4007000000000000", Yb[0][0]);
            errors = errors + 1;
        end
        if (Yb[3][7] !== 64'h3fe8_0000_0000_0000) begin
            $display("FAIL TB reference C[3][7]=%h exp 3fe8000000000000", Yb[3][7]);
            errors = errors + 1;
        end
        load_weights(1);
        run_stream(1, 8);
        $display("phase 1 GEMM 8x8x8 done, mac_count=%0d", mac_count);

        // ---- Phase 2: RNE ties (x0 = 1.5) ----
        // y0 = 1.5*(1+2^-52) = 1.5 + 1.5 ulp: tie, rounds to even (+2 ulp).
        // y1 = 1.5*(1+3*2^-52) = 1.5 + 4.5 ulp: tie, rounds to even (+4 ulp).
        clear_all;
        Xb[0][0] = $realtobits(1.5);
        Wb[0][0] = 64'h3ff0_0000_0000_0001;   // 1 + 2^-52
        Wb[0][1] = 64'h3ff0_0000_0000_0003;   // 1 + 3*2^-52
        Yb[0][0] = 64'h3ff8_0000_0000_0002;
        Yb[0][1] = 64'h3ff8_0000_0000_0004;
        load_weights(2);
        run_stream(2, 1);

        // ---- Phase 3: subnormal results, tie to zero ----
        // y0 = 1.5 * min_subnormal = 1.5 ulp: tie, rounds to even (2 ulp).
        // y1 = 0.5 * min_subnormal = 0.5 ulp: tie, rounds to even (+0).
        // y2 = 0.5 * min_normal = 2^-1023 (subnormal, exact).
        clear_all;
        Xb[0][0] = $realtobits(1.5);
        Xb[0][1] = $realtobits(0.5);
        Wb[0][0] = 64'h0000_0000_0000_0001;   // min subnormal
        Wb[1][1] = 64'h0000_0000_0000_0001;
        Wb[1][2] = 64'h0010_0000_0000_0000;   // min normal
        Yb[0][0] = 64'h0000_0000_0000_0002;
        Yb[0][1] = 64'h0000_0000_0000_0000;
        Yb[0][2] = 64'h0008_0000_0000_0000;   // 2^-1023
        load_weights(3);
        run_stream(3, 1);

        // ---- Phase 4: overflow to inf, finite neighbour unaffected ----
        // y0 = 2 * max_finite = +inf; y1 = 0.5 * min_normal = 2^-1023.
        clear_all;
        Xb[0][0] = $realtobits(2.0);
        Xb[0][1] = $realtobits(0.5);
        Wb[0][0] = 64'h7fef_ffff_ffff_ffff;   // max finite
        Wb[1][1] = 64'h0010_0000_0000_0000;
        Yb[0][0] = PINF;
        Yb[0][1] = 64'h0008_0000_0000_0000;
        load_weights(4);
        run_stream(4, 1);

        // ---- Phase 5: FMA single rounding + exact cancellation ----
        // Column 0: psum after row 0 is -1; row 1 computes
        // FMA(1+2^-52, 1-2^-52, -1) = -2^-104 exactly. A separate
        // multiply (rounds to 1) then add would give 0.
        // Column 2: 1*1 + 0 + 1*(-1) = +0 (exact cancellation sign).
        clear_all;
        Xb[0][0] = $realtobits(1.0);
        Xb[0][1] = 64'h3ff0_0000_0000_0001;   // 1 + 2^-52
        Xb[0][2] = $realtobits(1.0);
        Wb[0][0] = $realtobits(-1.0);
        Wb[1][0] = 64'h3fef_ffff_ffff_fffe;   // 1 - 2^-52
        Wb[0][2] = $realtobits(1.0);
        Wb[2][2] = $realtobits(-1.0);
        Yb[0][0] = 64'hb970_0000_0000_0000;   // -2^-104
        Yb[0][2] = 64'h0000_0000_0000_0000;   // +0
        load_weights(5);
        run_stream(5, 1);

        // ---- Phase 6: inf/NaN propagation ----
        // x = [inf, 2, -0.5, 0, 1, 1, 1, 1]. Any zero weight in row 0
        // gives inf*0 = NaN in that column.
        // y = [inf, NaN, -inf, NaN, NaN, inf, -inf, NaN]:
        //  y1: inf*0;  y3: inf*0 (and 0*inf at row 3);
        //  y4: inf + 2*(-inf);  y7: inf*0.
        clear_all;
        Xb[0][0] = PINF;
        Xb[0][1] = $realtobits(2.0);
        Xb[0][2] = $realtobits(-0.5);
        Xb[0][3] = $realtobits(0.0);
        Xb[0][4] = $realtobits(1.0);
        Xb[0][5] = $realtobits(1.0);
        Xb[0][6] = $realtobits(1.0);
        Xb[0][7] = $realtobits(1.0);
        for (k = 0; k < 8; k = k + 1) Wb[k][k] = $realtobits(1.0);
        Wb[0][1] = 64'b0;
        Wb[0][2] = $realtobits(-1.0);
        Wb[3][3] = PINF;
        Wb[0][4] = $realtobits(1.0);
        Wb[1][4] = NINF;
        Wb[0][5] = $realtobits(2.0);
        Wb[0][6] = $realtobits(-2.0);
        Wb[0][7] = 64'b0;
        Yb[0][0] = PINF;
        Yb[0][1] = QNAN;
        Yb[0][2] = NINF;
        Yb[0][3] = QNAN;
        Yb[0][4] = QNAN;
        Yb[0][5] = PINF;
        Yb[0][6] = NINF;
        Yb[0][7] = QNAN;
        load_weights(6);
        run_stream(6, 1);

        // ---- Phase 7: NaN input poisons every column ----
        // W = I, x[1] = NaN: NaN*1 in column 1, NaN*0 elsewhere.
        clear_all;
        for (k = 0; k < 8; k = k + 1) begin
            Wb[k][k] = $realtobits(1.0);
            Xb[0][k] = $realtobits(k + 1.0);
            Yb[0][k] = QNAN;
        end
        Xb[0][1] = QNAN;
        load_weights(7);
        run_stream(7, 1);

        // ---- Phase 8: finite identity after specials (no state poison) ----
        clear_all;
        for (k = 0; k < 8; k = k + 1) begin
            Wb[k][k] = $realtobits(1.0);
            Xb[0][k] = $realtobits((k - 3) * 0.375);
            Yb[0][k] = Xb[0][k];
        end
        load_weights(8);
        run_stream(8, 1);

        // ---- Phase 9: single-element reload keeps other weights ----
        // Change only W[0][0] from 1 to 2; x = [3,0,...] gives y0 = 6.
        @(negedge clk);
        w_load = 1'b1; w_row = 3'd0; w_col = 3'd0;
        w_data = $realtobits(2.0);
        @(posedge clk); #1;
        @(negedge clk); w_load = 1'b0; w_data = 64'b0;
        clear_all;   // Xb/Yb only; Wb in DUT is untouched
        Xb[0][0] = $realtobits(3.0);
        Yb[0][0] = $realtobits(6.0);
        run_stream(9, 1);

        if (errors == 0) begin
            $display("PASS tb_systolic_fp64 (%0d checks, mac_count=%0d, latency=15 cycles, 1 vector/cycle)",
                     checks, mac_count);
            $finish;
        end else begin
            $display("FAIL tb_systolic_fp64 (%0d errors, %0d checks)",
                     errors, checks);
            $fatal(1, "tb_systolic_fp64 failed");
        end
    end
endmodule
