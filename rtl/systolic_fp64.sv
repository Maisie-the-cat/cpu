// SPDX-License-Identifier: GPL-3.0-only
// 8x8 weight-stationary systolic array for FP64 (IEEE 754 binary64).
// Computes y[n] = sum_k W[k][n] * x[k]; a GEMM is a stream of
// matrix-vector products, one vector accepted per cycle once the pipeline
// is full (64 MACs/cycle peak). Activations flow left-to-right, partial
// sums top-to-bottom, mirroring rtl/systolic.sv (INT8) timing exactly:
// the caller skews x by row (x[k] delayed k cycles, lane k of a_in), and
// outputs y[n] emerge skewed by column and are deskewed here, so
// out_valid pulses once per completed vector with all 8 results aligned
// (lane n of y_out). in_valid is asserted in the cycle the k=0 element of
// a vector is presented (every cycle for back-to-back vectors; for a
// single vector keep presenting the skewed lanes for 7 more cycles with
// in_valid low). Latency from the in_valid cycle to out_valid: 15 cycles.
// y_out is only meaningful when out_valid is high.
//
// Weights load one element per cycle: w_load with (w_row=k, w_col=n,
// w_data=W[k][n]), 64 cycles for a full matrix. Do not load weights while
// vectors are in flight; in-flight results would use a mix of old and new
// weights. Reset is synchronous, active low, and clears weights, pipeline
// state, out_valid and mac_count. mac_count increases by 64 per accepted
// vector (per in_valid cycle) and wraps modulo 2^64.
//
// Each PE is a single-cycle combinational FP64 fused multiply-add
// psum_out = RNE(a * W + psum_in), implemented in integer arithmetic only
// (no real). The partial sum is rounded to FP64 at every row, so a column
// result is a sequence of 8 correctly rounded FMAs, not an exactly rounded
// dot product. Rounding is round-to-nearest-even only. Subnormal inputs
// and results (gradual underflow), overflow to infinity, infinities and
// NaNs are handled per IEEE 754: inf*0 and inf + (-inf) give NaN, any NaN
// input gives a NaN, exact cancellation gives +0. Limitations: no
// exception flags, no other rounding modes, NaN payloads are not
// propagated (a canonical quiet NaN 0x7ff8000000000000 is produced and
// signalling NaNs are quieted), and there is no flush-to-zero mode.
//
// Synthesis note: this is synthesizable RTL, but 64 combinational FP64
// FMAs between registers is very large with a long critical path (53x53
// multiply, wide alignment/normalisation). No clock-frequency, area or
// DSP-mapping claim is made; treat it as a functional / low-clock design
// unless the PE FMA is pipelined (which would change the latency above).
`timescale 1ns/1ps
module systolic_fp64(input logic clk, input logic rst_n, input logic w_load, input logic [2:0] w_row, input logic [2:0] w_col, input logic [63:0] w_data, input logic in_valid, input logic [511:0] a_in, output logic out_valid, output logic [511:0] y_out, output logic [63:0] mac_count);

    // Correctly rounded FP64 FMA: returns RNE(a*b + c).
    //
    // Method: normalise both operands, form the exact 106-bit product,
    // then add the addend in a 128-bit fixed-point frame anchored at the
    // larger operand's MSB. Bits of the smaller operand that fall below
    // the frame are collapsed into one sticky fraction bit below the
    // frame LSB (with a borrow on subtraction, so the represented value
    // is within half a frame ulp of exact and on the correct side of any
    // rounding boundary, which is always far above the frame LSB). When
    // the operands are close enough for deep cancellation both fit the
    // frame exactly, so cancellation is exact. The frame magnitude is
    // then normalised and rounded once, RNE, with subnormal output.
    function automatic logic [63:0] fma64(input logic [63:0] a,
                                          input logic [63:0] b,
                                          input logic [63:0] c);
        logic        sa, sb, sc, sp;
        logic [10:0] ea, eb, ec;
        logic [51:0] fa, fb, fc;
        logic        a_nan, b_nan, c_nan, a_inf, b_inf, c_inf;
        logic        a_zero, b_zero, c_zero;
        logic [52:0] sig_a, sig_b, sig_c;      // implicit bit included
        logic [52:0] sig_a_n, sig_b_n, sig_c_n; // normalised, MSB at [52]
        integer      ea_eff, eb_eff, ec_eff;   // unbiased, subnormal-aware
        integer      ea_val, eb_val, ec_val;   // exponent of normalised sig
        integer      msb_i, i;
        logic [105:0] prod_raw, prod_n;        // normalised, MSB at [105]
        integer      e_p;                      // product value exponent
        logic [127:0] x_op, y_op;              // frame operands
        logic        sign_x, sign_y, sign_r, sticky, frac_sticky;
        integer      anchor, d, sh;
        logic [128:0] mag;
        logic [129:0] mag_ext;                 // {mag, frac_sticky}
        integer      e_lsb, e_res, drop;
        logic [63:0] norm;                     // magnitude, MSB at [63]
        logic        sticky_below, guard, sticky_r, round_up;
        logic [53:0] sig_r;                    // rounded significand
        logic [10:0] exp_f;
        logic        done;
        begin
            done = 1'b0; fma64 = 64'b0;
            sa = a[63]; sb = b[63]; sc = c[63]; sp = sa ^ sb;
            ea = a[62:52]; eb = b[62:52]; ec = c[62:52];
            fa = a[51:0];  fb = b[51:0];  fc = c[51:0];
            a_nan = (ea == 11'h7ff) && (fa != 52'b0);
            b_nan = (eb == 11'h7ff) && (fb != 52'b0);
            c_nan = (ec == 11'h7ff) && (fc != 52'b0);
            a_inf = (ea == 11'h7ff) && (fa == 52'b0);
            b_inf = (eb == 11'h7ff) && (fb == 52'b0);
            c_inf = (ec == 11'h7ff) && (fc == 52'b0);
            a_zero = (ea == 11'b0) && (fa == 52'b0);
            b_zero = (eb == 11'b0) && (fb == 52'b0);
            c_zero = (ec == 11'b0) && (fc == 52'b0);

            if (a_nan || b_nan || c_nan)
                begin fma64 = 64'h7ff8_0000_0000_0000; done = 1'b1; end          // canonical qNaN
            else if (a_inf || b_inf) begin
                if ((a_inf && b_zero) || (b_inf && a_zero))
                    begin fma64 = 64'h7ff8_0000_0000_0000; done = 1'b1; end      // inf * 0
                else if (c_inf && (sc != sp))
                    begin fma64 = 64'h7ff8_0000_0000_0000; done = 1'b1; end      // inf + (-inf)
                else
                    begin fma64 = {sp, 11'h7ff, 52'b0}; done = 1'b1; end
            end else if (c_inf)
                begin fma64 = c; done = 1'b1; end
            else if (a_zero || b_zero) begin
                if (!c_zero)
                    begin fma64 = c; done = 1'b1; end                            // exact addend
                else
                    // (+0)+(-0) = +0 under RNE; same-sign zeros keep sign.
                    begin fma64 = {(sp & sc), 63'b0}; done = 1'b1; end
            end

            if (!done) begin
            // Finite nonzero product; c finite, possibly zero.
            sig_a = {(ea != 11'b0), fa};
            sig_b = {(eb != 11'b0), fb};
            sig_c = {(ec != 11'b0), fc};
            ea_eff = (ea == 11'b0) ? -1022 : ($signed({21'b0, ea}) - 1023);
            eb_eff = (eb == 11'b0) ? -1022 : ($signed({21'b0, eb}) - 1023);
            ec_eff = (ec == 11'b0) ? -1022 : ($signed({21'b0, ec}) - 1023);

            msb_i = 0;
            for (i = 0; i < 53; i = i + 1) if (sig_a[i]) msb_i = i;
            sig_a_n = sig_a << (52 - msb_i);
            ea_val = ea_eff - (52 - msb_i);
            msb_i = 0;
            for (i = 0; i < 53; i = i + 1) if (sig_b[i]) msb_i = i;
            sig_b_n = sig_b << (52 - msb_i);
            eb_val = eb_eff - (52 - msb_i);
            msb_i = 0;
            for (i = 0; i < 53; i = i + 1) if (sig_c[i]) msb_i = i;
            sig_c_n = sig_c << (52 - msb_i);
            ec_val = ec_eff - (52 - msb_i);

            prod_raw = sig_a_n * sig_b_n;
            if (prod_raw[105]) begin
                prod_n = prod_raw;
                e_p = ea_val + eb_val + 1;
            end else begin
                prod_n = {prod_raw[104:0], 1'b0};
                e_p = ea_val + eb_val;
            end

            // Align into the 128-bit frame, anchored at the larger MSB.
            sticky = 1'b0;
            if (c_zero || (e_p >= ec_val)) begin
                anchor = e_p;
                sign_x = sp; sign_y = sc;
                x_op = {prod_n, 22'b0};
                d = e_p - ec_val;
                if (c_zero) begin
                    y_op = 128'b0;
                end else if (d <= 75) begin
                    y_op = {75'b0, sig_c_n} << (75 - d);
                end else begin
                    sh = d - 75;
                    if (sh >= 53) begin
                        y_op = 128'b0;
                        sticky = 1'b1;
                    end else begin
                        y_op = {75'b0, sig_c_n} >> sh;
                        for (i = 0; i < 53; i = i + 1)
                            if ((i < sh) && sig_c_n[i]) sticky = 1'b1;
                    end
                end
            end else begin
                anchor = ec_val;
                sign_x = sc; sign_y = sp;
                x_op = {sig_c_n, 75'b0};
                d = ec_val - e_p;
                if (d <= 22) begin
                    y_op = {22'b0, prod_n} << (22 - d);
                end else begin
                    sh = d - 22;
                    if (sh >= 106) begin
                        y_op = 128'b0;
                        sticky = 1'b1;
                    end else begin
                        y_op = {22'b0, prod_n} >> sh;
                        for (i = 0; i < 106; i = i + 1)
                            if ((i < sh) && prod_n[i]) sticky = 1'b1;
                    end
                end
            end

            // Add magnitudes; sticky is a fraction of a frame ulp in the
            // smaller operand, kept as frac_sticky below the frame LSB.
            frac_sticky = 1'b0;
            if (sign_x == sign_y) begin
                mag = {1'b0, x_op} + {1'b0, y_op};
                frac_sticky = sticky;
                sign_r = sign_x;
            end else if (x_op > y_op) begin
                mag = {1'b0, x_op} - {1'b0, y_op};
                if (sticky) begin
                    mag = mag - 129'd1;   // borrow: value is mag-1 + (1-eps)
                    frac_sticky = 1'b1;
                end
                sign_r = sign_x;
            end else if (y_op > x_op) begin
                mag = {1'b0, y_op} - {1'b0, x_op};
                frac_sticky = sticky;
                sign_r = sign_y;
            end else begin
                mag = 129'b0;
                frac_sticky = sticky;     // true smaller operand wins by eps
                sign_r = sign_y;
            end
            if ((mag == 129'b0) && !frac_sticky)
                begin fma64 = 64'b0; done = 1'b1; end             // exact cancellation: +0 (RNE)

            if (!done) begin
            mag_ext = {mag, frac_sticky};
            e_lsb = anchor - 128;
            msb_i = 0;
            for (i = 0; i < 130; i = i + 1) if (mag_ext[i]) msb_i = i;
            e_res = e_lsb + msb_i;
            if (e_res > 1023)
                begin fma64 = {sign_r, 11'h7ff, 52'b0}; done = 1'b1; end         // overflow
            if (!done) begin
            if (msb_i >= 63) begin
                norm = mag_ext[msb_i -: 64];
                sticky_below = 1'b0;
                for (i = 0; i < 130; i = i + 1)
                    if ((i < msb_i - 63) && mag_ext[i]) sticky_below = 1'b1;
            end else begin
                norm = mag_ext[63:0] << (63 - msb_i);
                sticky_below = 1'b0;
            end

            // Bits to drop from norm: 11 for a normal result (keep 53),
            // more for a subnormal result (fixed quantum 2^-1074).
            drop = (e_res >= -1022) ? 11 : (-1011 - e_res);
            sig_r = 54'b0;
            if (drop < 64)
                sig_r = {1'b0, norm[63:11]} >> (drop - 11);
            guard = 1'b0;
            sticky_r = sticky_below;
            for (i = 0; i < 64; i = i + 1) begin
                if (i == drop - 1) guard = norm[i];
                if (i < drop - 1) sticky_r = sticky_r | norm[i];
            end
            if (drop > 64) begin
                guard = 1'b0;             // whole magnitude below guard bit
                sticky_r = 1'b1;          // (norm is nonzero here)
            end
            round_up = guard & (sticky_r | sig_r[0]);
            if (round_up)
                sig_r = sig_r + 54'd1;

            if (e_res >= -1022) begin
                if (sig_r[53]) begin      // rounded up to a power of two
                    sig_r = sig_r >> 1;
                    e_res = e_res + 1;
                    if (e_res > 1023)
                        begin fma64 = {sign_r, 11'h7ff, 52'b0}; done = 1'b1; end
                end
                if (!done) begin
                    exp_f = e_res[10:0] + 11'd1023;
                    fma64 = {sign_r, exp_f, sig_r[51:0]}; done = 1'b1;
                end
            end else begin
                if (sig_r == 54'b0)
                    begin fma64 = {sign_r, 63'b0}; done = 1'b1; end              // underflow to zero
                else if (sig_r[52])            // rounded up to smallest normal
                    begin fma64 = {sign_r, 11'd1, 52'b0}; done = 1'b1; end
                else
                    begin fma64 = {sign_r, 11'b0, sig_r[51:0]}; done = 1'b1; end     // subnormal
            end
            end
            end
            end
        end
    endfunction

    logic [63:0] wgt   [8][8];
    logic [63:0] a_reg [8][8];    // activation at PE[k][n], moves right
    logic [63:0] psum  [8][8];    // partial sum leaving PE[k][n] downward
    logic [63:0] a_next [8][8];
    logic [63:0] psum_next [8][8];
    logic [63:0] deskew [8][8];   // column n delayed to align with column 7
    logic [14:0] valid_pipe;

    // PE array: one combinational FP64 FMA per PE per cycle.
    genvar gk, gn;
    generate
        for (gk = 0; gk < 8; gk++) begin : pe_row
            for (gn = 0; gn < 8; gn++) begin : pe_col
                if (gn == 0) begin : a_edge
                    assign a_next[gk][gn] = a_in[gk*64 +: 64];
                end else begin : a_fwd
                    assign a_next[gk][gn] = a_reg[gk][gn-1];
                end
                if (gk == 0) begin : p_edge
                    assign psum_next[gk][gn] =
                        fma64(a_next[gk][gn], wgt[gk][gn], 64'b0);
                end else begin : p_fwd
                    assign psum_next[gk][gn] =
                        fma64(a_next[gk][gn], wgt[gk][gn], psum[gk-1][gn]);
                end
            end
        end
    endgenerate

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            out_valid <= 1'b0;
            mac_count <= 64'b0;
            valid_pipe <= 15'b0;
            for (int k = 0; k < 8; k++) begin
                for (int n = 0; n < 8; n++) begin
                    wgt[k][n] <= 64'b0;
                    a_reg[k][n] <= 64'b0;
                    psum[k][n] <= 64'b0;
                    deskew[k][n] <= 64'b0;
                end
            end
        end else begin
            if (w_load)
                wgt[w_row][w_col] <= w_data;
            for (int k = 0; k < 8; k++) begin
                for (int n = 0; n < 8; n++) begin
                    a_reg[k][n] <= a_next[k][n];
                    psum[k][n] <= psum_next[k][n];
                end
            end
            if (in_valid)
                mac_count <= mac_count + 64'd64;

            valid_pipe <= {valid_pipe[13:0], in_valid};
            for (int n = 0; n < 8; n++) begin
                deskew[n][0] <= psum[7][n];
                for (int k = 1; k < 8; k++)
                    deskew[n][k] <= deskew[n][k-1];
            end
            out_valid <= valid_pipe[14];
        end
    end

    // Combinational deskewed outputs (registered psum/deskew are the state).
    always_comb begin
        y_out[0*64 +: 64] = deskew[0][7];
        for (int j = 1; j < 8; j++)
            y_out[j*64 +: 64] = deskew[j][7-j];
    end
endmodule
