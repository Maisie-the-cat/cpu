// SPDX-License-Identifier: GPL-3.0-only
// Standalone combinational RISC-V F/D floating-point unit.
//
// Interface
// ---------
//   op         operation, see table below
//   a, b, c    operands (c is the FMA addend; unused operands are ignored)
//   is_double  1 = IEEE-754 binary64 (D), 0 = binary32 (S)
//   rm         rounding mode: 0 RNE, 1 RTZ, 2 RDN, 3 RUP, 4 RMM.
//              The caller must resolve frm (rm=7) before calling; rm 5/6/7
//              is illegal for every operation that uses a rounding mode
//              (ops 0-8 and 17-25) and is ignored by the others.
//   result     FP result (NaN-boxed when single) or integer result
//   result_is_int  1 when result is an integer (ops 11-13, 17-20, 26, 27)
//   flags      RISC-V fflags layout: {NV, DZ, OF, UF, NX} in bits [4:0]
//              (NV=bit4, DZ=bit3, OF=bit2, UF=bit1, NX=bit0)
//   illegal    1 for op 29-31, or rm 5/6/7 on a rounding-mode operation;
//              result/flags/result_is_int are then zero
//
// Operations
// ----------
//    0 ADD      a + b
//    1 SUB      a - b
//    2 MUL      a * b
//    3 DIV      a / b
//    4 SQRT     sqrt(a)
//    5 FMA      a*b + c          (RISC-V FMADD)
//    6 FMS      a*b - c          (RISC-V FMSUB)
//    7 FNMSUB   -(a*b) + c       (RISC-V FNMSUB)
//    8 FNMADD   -(a*b) - c       (RISC-V FNMADD)
//    9 MIN      RISC-V FMIN (one NaN -> the other operand; -0 < +0)
//   10 MAX      RISC-V FMAX (one NaN -> the other operand; +0 > -0)
//   11 EQ       a == b          (integer 0/1; NV only for sNaN input)
//   12 LT       a <  b          (integer 0/1; NV for any NaN input)
//   13 LE       a <= b          (integer 0/1; NV for any NaN input)
//   14 SGNJ     sign(a) replaced by sign(b), magnitude bits of a
//   15 SGNJN    sign(a) replaced by ~sign(b)
//   16 SGNJX    sign(a) replaced by sign(a) ^ sign(b)
//   17 FCVT.W   FP a -> signed 32-bit int, sign-extended to 64
//   18 FCVT.WU  FP a -> unsigned 32-bit int, sign-extended to 64
//   19 FCVT.L   FP a -> signed 64-bit int
//   20 FCVT.LU  FP a -> unsigned 64-bit int
//   21 FCVT FP<->FP: is_double=1 converts double a to single result
//              (FCVT.S.D, NaN-boxed); is_double=0 converts single a to
//              double result (FCVT.D.S)
//   22 FCVT FP from signed 32-bit int a[31:0]   (result format is_double)
//   23 FCVT FP from unsigned 32-bit int a[31:0]
//   24 FCVT FP from signed 64-bit int a
//   25 FCVT FP from unsigned 64-bit int a
//   26 CLASS    RISC-V FCLASS mask of a (integer): bit0 -inf, 1 -normal,
//              2 -subnormal, 3 -zero, 4 +zero, 5 +subnormal, 6 +normal,
//              7 +inf, 8 sNaN, 9 qNaN
//   27 MV_X     FP bits of a to integer (single: sign-extend a[31:0];
//              double: a unchanged). Raw bits, no NaN-box check.
//   28 MV_F     integer a to FP bits (single: NaN-box a[31:0];
//              double: a unchanged)
//
// Semantics (RISC-V F/D)
// ----------------------
// * Single-precision operands must be NaN-boxed (a[63:32] all ones). An
//   improperly boxed single operand is read as the canonical qNaN by every
//   FP operation except MV_X, which moves the raw low 32 bits. Single
//   results are NaN-boxed.
// * Every NaN result of an arithmetic/conversion/min/max operation is the
//   canonical qNaN (single 32'h7fc0_0000, double 64'h7ff8_0000_0000_0000),
//   regardless of input payload/sign. SGNJ and MV_F/MV_X are bit moves and
//   preserve payloads.
// * sNaN inputs raise NV in arithmetic, min/max, comparisons, and FP
//   conversions (not SGNJ/CLASS/MV). Invalid operations (inf-inf, 0*inf,
//   0/0, inf/inf, sqrt of a negative, FP->int overflow/NaN) raise NV;
//   finite nonzero / 0 raises DZ. Overflow/underflow/inexact follow
//   IEEE-754 with tininess detected after rounding (RISC-V rule), so a
//   tininess is after rounding with unbounded exponent (RISC-V).
// * FP->int conversion saturates on overflow and converts NaN to the
//   largest positive integer of the destination width, raising NV.
// * Exact zero results follow IEEE sign rules (+0 for cancellation and
//   (+0)+(-0), except -0 under RDN; product/quotient zero sign is the xor
//   of operand signs; sqrt(-0) = -0).
//
// Implementation and limitations
// ------------------------------
// Correctness-first, purely combinational, integer arithmetic only (no
// real/$bitstoreal). Add/sub/mul/FMA form the exact result in a 3200-bit
// fixed-point integer (wide enough for the full double FMA exponent span:
// product top exponent <= 2047 down to addend/product quantum >= 2^-2148,
// worst aligned span 3172 bits) and round once through a single shared
// round-and-pack path, so FMA is single-rounded. Division computes a
// p+8-bit quotient plus remainder sticky; sqrt an integer square root
// with remainder sticky; both then use the same rounding path, giving
// correctly rounded results in all five rounding modes, subnormals
// included.
//
// This is synthesizable SystemVerilog in principle, but the unrolled
// 3200-bit datapath, wide divider and iterative-in-a-loop square root are
// far too large/slow to close timing as one combinational block in a real
// core. It is a functional reference for integration: a production version
// needs pipelining (or multi-cycle div/sqrt) and exponent-windowed
// alignment with sticky capture instead of the exact wide datapath. No
// area/timing claim is made.
`timescale 1ns/1ps
module fpu(input logic [4:0] op, input logic [63:0] a,b,c, input logic is_double, input logic [2:0] rm, output logic [63:0] result, output logic result_is_int, output logic [4:0] flags, output logic illegal);

    localparam int W = 3200;              // exact-result integer width

    localparam logic [4:0]
        OP_ADD=0, OP_SUB=1, OP_MUL=2, OP_DIV=3, OP_SQRT=4,
        OP_FMA=5, OP_FMS=6, OP_FNMSUB=7, OP_FNMADD=8,
        OP_MIN=9, OP_MAX=10, OP_EQ=11, OP_LT=12, OP_LE=13,
        OP_SGNJ=14, OP_SGNJN=15, OP_SGNJX=16,
        OP_CVT_W=17, OP_CVT_WU=18, OP_CVT_L=19, OP_CVT_LU=20,
        OP_CVT_FP=21, OP_CVT_IW=22, OP_CVT_IWU=23, OP_CVT_IL=24,
        OP_CVT_ILU=25, OP_CLASS=26, OP_MV_X=27, OP_MV_F=28;

    localparam logic [2:0] RM_RNE=0, RM_RTZ=1, RM_RDN=2, RM_RUP=3, RM_RMM=4;

    // fflags bit positions (RISC-V): NV DZ OF UF NX = bits 4 3 2 1 0.
    localparam logic [4:0] F_NV=5'b10000, F_DZ=5'b01000, F_OF=5'b00100,
                           F_UF=5'b00010, F_NX=5'b00001;

    // Decoded operand classes.
    localparam logic [2:0] CLS_ZERO=0, CLS_SUB=1, CLS_NORM=2, CLS_INF=3,
                           CLS_QNAN=4, CLS_SNAN=5;

    // ---- constant constructors -------------------------------------------
    function automatic [63:0] make_nan(input logic is_d);
        make_nan = is_d ? 64'h7ff8_0000_0000_0000
                        : {32'hffff_ffff, 32'h7fc0_0000};
    endfunction

    function automatic [63:0] make_inf(input logic sign, input logic is_d);
        make_inf = is_d ? {sign, 11'h7ff, 52'b0}
                        : {32'hffff_ffff, sign, 8'hff, 23'b0};
    endfunction

    function automatic [63:0] make_zero(input logic sign, input logic is_d);
        make_zero = is_d ? {sign, 63'b0}
                         : {32'hffff_ffff, sign, 31'b0};
    endfunction

    function automatic [63:0] make_maxfinite(input logic sign, input logic is_d);
        make_maxfinite = is_d ? {sign, 11'h7fe, {52{1'b1}}}
                              : {32'hffff_ffff, sign, 8'hfe, {23{1'b1}}};
    endfunction

    // ---- decode ------------------------------------------------------------
    // Returns {sign, class[2:0], mantissa[52:0], exponent[31:0]} where a
    // finite nonzero value equals mantissa * 2^exponent (mantissa includes
    // the hidden bit for normals). Improperly NaN-boxed single operands
    // decode as the canonical qNaN.
    function automatic [88:0] decode(input logic [63:0] bits, input logic is_d);
        logic        sign;
        logic [2:0]  cls;
        logic [52:0] mant;
        integer      expo;
        integer      expf;
        logic [31:0] ebits;
        begin
            sign = 1'b0; cls = CLS_ZERO; mant = 53'b0; expo = 0; expf = 0;
            if (is_d) begin
                sign = bits[63];
                expf = {21'b0, bits[62:52]};
                if (expf == 2047) begin
                    if (bits[51:0] == 52'b0)   cls = CLS_INF;
                    else if (bits[51])         cls = CLS_QNAN;
                    else                       cls = CLS_SNAN;
                end else if (expf == 0) begin
                    if (bits[51:0] == 52'b0)   cls = CLS_ZERO;
                    else begin
                        cls  = CLS_SUB;
                        mant = {1'b0, bits[51:0]};
                        expo = -1074;
                    end
                end else begin
                    cls  = CLS_NORM;
                    mant = {1'b1, bits[51:0]};
                    expo = expf - 1023 - 52;
                end
            end else if (bits[63:32] != 32'hffff_ffff) begin
                cls = CLS_QNAN;              // improperly boxed -> canonical
            end else begin
                sign = bits[31];
                expf = {24'b0, bits[30:23]};
                if (expf == 255) begin
                    if (bits[22:0] == 23'b0)   cls = CLS_INF;
                    else if (bits[22])         cls = CLS_QNAN;
                    else                       cls = CLS_SNAN;
                end else if (expf == 0) begin
                    if (bits[22:0] == 23'b0)   cls = CLS_ZERO;
                    else begin
                        cls  = CLS_SUB;
                        mant = {30'b0, bits[22:0]};
                        expo = -149;
                    end
                end else begin
                    cls  = CLS_NORM;
                    mant = {29'b0, 1'b1, bits[22:0]};
                    expo = expf - 127 - 23;
                end
            end
            ebits  = expo;
            decode = {sign, cls, mant, ebits};
        end
    endfunction

    // ---- round and pack ----------------------------------------------------
    // Rounds the exact magnitude (n + f) * 2^e, where 0 <= f < 1 and
    // sticky = (f != 0), to the destination format. Callers guarantee that
    // sticky is only set when n has at least p+2 significant bits (div/sqrt
    // quotients), so the guard/round bits are always inside n and the
    // comparison against the halfway point is exact. Returns

    // Would rounding |n * 2^e| (plus sticky tail) to p significant bits
    // with unbounded exponent carry into the next binade? Used for
    // tininess-after-rounding at elead == emin-1.
    function automatic logic unbounded_carry(input logic sign,
                                             input logic [W-1:0] n,
                                             input integer e,
                                             input logic sticky,
                                             input logic is_d,
                                             input logic [2:0] rmode);
        integer p, h, s1, i;
        logic [W-1:0] kept, dropped, halfv;
        logic inexact, inc, gt_half, eq_half;
        begin
            p = is_d ? 53 : 24;
            h = 0;
            for (i = 0; i < W; i = i + 1)
                if (n[i]) h = i;
            s1 = h - (p - 1);
            kept = {W{1'b0}}; dropped = {W{1'b0}}; halfv = {W{1'b0}};
            gt_half = 1'b0; eq_half = 1'b0;
            if (s1 <= 0) begin
                kept = n << (-s1);
                inexact = sticky;
            end else if (s1 >= W) begin
                inexact = 1'b1;
            end else begin
                kept = n >> s1;
                dropped = n & (({{W-1{1'b0}}, 1'b1} << s1) - 1'b1);
                halfv = {{W-1{1'b0}}, 1'b1} << (s1 - 1);
                gt_half = (dropped > halfv) ||
                          ((dropped == halfv) && sticky);
                eq_half = (dropped == halfv) && !sticky;
                inexact = (dropped != {W{1'b0}}) || sticky;
            end
            case (rmode)
                RM_RNE:  inc = gt_half || (eq_half && kept[0]);
                RM_RTZ:  inc = 1'b0;
                RM_RDN:  inc = sign && inexact;
                RM_RUP:  inc = !sign && inexact;
                RM_RMM:  inc = gt_half || eq_half;
                default: inc = 1'b0;
            endcase
            if (inc) kept = kept + 1'b1;
            unbounded_carry = (kept == ({{W-1{1'b0}}, 1'b1} << p));
        end
    endfunction

    // {flags[4:0], result[63:0]}; only OF/UF/NX are produced here.
    function automatic [68:0] round_pack(input logic sign,
                                         input logic [W-1:0] n,
                                         input integer e,
                                         input logic sticky,
                                         input logic is_d,
                                         input logic [2:0] rmode);
        integer      p, emin, emax, bias, qexp;
        integer      h, s, s1, s2, elead, i;
        logic [W-1:0] kept, dropped, halfv;
        logic        inexact, inc, gt_half, eq_half, tiny, overflow, to_inf, uf;
        logic [4:0]  fl;
        logic [63:0] res;
        logic [10:0] expf;
        begin
            p    = is_d ? 53 : 24;
            emin = is_d ? -1022 : -126;
            emax = is_d ? 1023 : 127;
            bias = is_d ? 1023 : 127;
            qexp = emin - (p - 1);           // subnormal quantum exponent
            fl = 5'b0; res = 64'b0;
            kept = {W{1'b0}}; dropped = {W{1'b0}}; halfv = {W{1'b0}};
            inexact = 1'b0; inc = 1'b0; gt_half = 1'b0; eq_half = 1'b0;
            tiny = 1'b0; overflow = 1'b0; to_inf = 1'b0; uf = 1'b0;
            h = 0; s = 0; s1 = 0; s2 = 0; elead = 0; expf = 11'b0;

            if (n == {W{1'b0}}) begin
                // Exact zero (sticky here would be a caller bug; treat a
                // sticky-only magnitude as tiny/inexact defensively).
                res = make_zero(sign, is_d);
                if (sticky) begin
                    fl = F_UF | F_NX;
                    if ((rmode == RM_RUP && !sign) ||
                        (rmode == RM_RDN &&  sign))
                        res = is_d ? {sign, 63'd1}
                                   : {32'hffff_ffff, sign, 31'd1};
                end
            end else begin
                for (i = 0; i < W; i = i + 1)
                    if (n[i]) h = i;
                elead = h + e;
                s1 = h - (p - 1);            // drop to p significant bits
                s2 = qexp - e;               // drop to subnormal quantum
                s  = (s1 > s2) ? s1 : s2;
                if (s <= 0) begin
                    kept    = n << (-s);
                    inexact = sticky;
                end else if (s >= W) begin
                    kept    = {W{1'b0}};
                    dropped = n;
                    inexact = 1'b1;          // far below halfway
                end else begin
                    kept    = n >> s;
                    dropped = n & (({{W-1{1'b0}}, 1'b1} << s) - 1'b1);
                    halfv   = {{W-1{1'b0}}, 1'b1} << (s - 1);
                    gt_half = (dropped > halfv) ||
                              ((dropped == halfv) && sticky);
                    eq_half = (dropped == halfv) && !sticky;
                    inexact = (dropped != {W{1'b0}}) || sticky;
                end

                case (rmode)
                    RM_RNE:  inc = gt_half || (eq_half && kept[0]);
                    RM_RTZ:  inc = 1'b0;
                    RM_RDN:  inc = sign && inexact;
                    RM_RUP:  inc = !sign && inexact;
                    RM_RMM:  inc = gt_half || eq_half;
                    default: inc = 1'b0;
                endcase
                if (inc) kept = kept + 1'b1;

                if (elead >= emin) begin
                    // Normal-range rounding: kept has p bits, maybe carried.
                    if (kept == ({{W-1{1'b0}}, 1'b1} << p)) begin
                        kept  = kept >> 1;
                        elead = elead + 1;
                    end
                    if (elead > emax) overflow = 1'b1;
                end else begin
                    // Subnormal-range rounding: kept counts quanta.
                    // Tininess is after rounding with unbounded exponent:
                    // UF only if that rounding stays below the smallest
                    // normal. That differs from the delivered result when
                    // directed rounding reaches the smallest normal from
                    // just below it (spacing there is half a quantum).
                    uf = inexact && (elead < emin - 1 ||
                         !unbounded_carry(sign, n, e, sticky, is_d, rmode));
                    if (kept == ({{W-1{1'b0}}, 1'b1} << (p - 1)))
                        elead = emin;
                    else
                        tiny = 1'b1;
                end

                if (overflow) begin
                    fl = F_OF | F_NX;
                    to_inf = (rmode == RM_RNE) || (rmode == RM_RMM) ||
                             (rmode == RM_RUP && !sign) ||
                             (rmode == RM_RDN &&  sign);
                    res = to_inf ? make_inf(sign, is_d)
                                 : make_maxfinite(sign, is_d);
                end else if (tiny) begin
                    if (inexact) fl = F_UF | F_NX;
                    res = is_d ? {sign, 11'b0, kept[51:0]}
                               : {32'hffff_ffff, sign, 8'b0, kept[22:0]};
                end else begin
                    if (inexact) fl = uf ? (F_UF | F_NX) : F_NX;
                    expf = 11'(elead + bias);
                    if (is_d)
                        res = {sign, expf, kept[51:0]};
                    else
                        res = {32'hffff_ffff, sign, expf[7:0], kept[22:0]};
                end
            end
            round_pack = {fl, res};
        end
    endfunction

    // ---- exact signed addition ---------------------------------------------
    // Adds sign1*n1*2^e1 + sign2*n2*2^e2 exactly. Returns
    // {sign, n[W-1:0], e[31:0]}. Exact-zero sign: the common sign when both
    // terms are zero with equal signs, otherwise +0 except -0 under RDN
    // (covers cancellation and (+0)+(-0) / FMA zero-product-plus-addend).
    function automatic [W+32:0] signed_add(input logic sign1,
                                           input logic [W-1:0] n1,
                                           input integer e1,
                                           input logic sign2,
                                           input logic [W-1:0] n2,
                                           input integer e2,
                                           input logic [2:0] rmode);
        integer       emin_e;
        logic [W-1:0] x, y, n;
        logic         sign;
        logic [31:0]  ebits;
        begin
            emin_e = (e1 < e2) ? e1 : e2;
            x = n1 << (e1 - emin_e);
            y = n2 << (e2 - emin_e);
            if (sign1 == sign2) begin
                sign = sign1;
                n    = x + y;
            end else if (x >= y) begin
                sign = sign1;
                n    = x - y;
            end else begin
                sign = sign2;
                n    = y - x;
            end
            if (n == {W{1'b0}}) begin
                if (n1 == {W{1'b0}} && n2 == {W{1'b0}} && sign1 == sign2)
                    sign = sign1;
                else
                    sign = (rmode == RM_RDN);
            end
            ebits      = emin_e;
            signed_add = {sign, n, ebits};
        end
    endfunction

    // ---- integer square root (floor) ---------------------------------------
    function automatic [255:0] isqrt(input logic [255:0] x);
        logic [255:0] root, trial;
        integer       i;
        begin
            root = 256'b0;
            for (i = 127; i >= 0; i = i - 1) begin
                trial = root | (256'd1 << i);
                if (trial * trial <= x) root = trial;
            end
            isqrt = root;
        end
    endfunction

    // ---- scratch (combinational; assigned on every path below) -------------
    logic [88:0]  da, db, dc;
    logic         sa, sb, sc;
    logic [2:0]   cla, clb, clc;
    logic [52:0]  ma, mb, mc;
    integer       ea, eb, ec;
    logic [63:0]  eff_a, eff_b;              // NaN-box-canonicalised bits
    logic [63:0]  mag_a, mag_b;
    logic         lt_ab, eq_ab;
    logic         any_snan, any_qnan, any_nan;
    logic [W-1:0] n1, n2, nres;
    integer       e1, e2, eres;
    logic         s1, s2, sres;
    logic [105:0] prod;
    logic [W+32:0] sadd;
    logic [68:0]  rp;
    logic [63:0]  ma64, mb64;
    integer       p_int, h_int, t_int, k_int, i;
    logic [255:0] div_num, div_den, quot, remv, sqrt_x, sqrt_s;
    logic         sticky;
    logic         rm_uses, prod_sign, c_sign;
    // FP -> int conversion scratch
    logic [127:0] kept128;
    logic signed [127:0] r_signed;
    logic [63:0]  dropped64, half64;
    integer       elead_int, s_int;
    logic         inexact_c, inc_c, gt_c, eq_c, cvt_unsigned;
    integer       cvt_width;

    always_comb begin
        da = decode(a, is_double);
        db = decode(b, is_double);
        dc = decode(c, is_double);
        sa = da[88]; cla = da[87:85]; ma = da[84:32]; ea = $signed(da[31:0]);
        sb = db[88]; clb = db[87:85]; mb = db[84:32]; eb = $signed(db[31:0]);
        sc = dc[88]; clc = dc[87:85]; mc = dc[84:32]; ec = $signed(dc[31:0]);

        eff_a = is_double ? a
              : (a[63:32] == 32'hffff_ffff) ? a
              : {32'hffff_ffff, 32'h7fc0_0000};
        eff_b = is_double ? b
              : (b[63:32] == 32'hffff_ffff) ? b
              : {32'hffff_ffff, 32'h7fc0_0000};
        mag_a = is_double ? {1'b0, a[62:0]}     : {33'b0, eff_a[30:0]};
        mag_b = is_double ? {1'b0, b[62:0]}     : {33'b0, eff_b[30:0]};

        // Magnitude/ordering compare (valid when neither operand is NaN;
        // IEEE encodings order monotonically by magnitude, inf included).
        if (cla == CLS_ZERO && clb == CLS_ZERO) begin
            lt_ab = 1'b0; eq_ab = 1'b1;
        end else if (sa != sb) begin
            lt_ab = sa;   eq_ab = 1'b0;
        end else begin
            eq_ab = (mag_a == mag_b);
            lt_ab = sa ? (mag_a > mag_b) : (mag_a < mag_b);
        end

        any_snan = (cla == CLS_SNAN) || (clb == CLS_SNAN);
        any_qnan = (cla == CLS_QNAN) || (clb == CLS_QNAN);
        any_nan  = any_snan || any_qnan;

        result        = 64'b0;
        result_is_int = 1'b0;
        flags         = 5'b0;
        illegal       = 1'b0;

        n1 = {W{1'b0}}; n2 = {W{1'b0}}; nres = {W{1'b0}};
        e1 = 0; e2 = 0; eres = 0; s1 = 1'b0; s2 = 1'b0; sres = 1'b0;
        prod = 106'b0; sadd = {(W+33){1'b0}}; rp = 69'b0;
        ma64 = 64'b0; mb64 = 64'b0;
        p_int = is_double ? 53 : 24;
        h_int = 0; t_int = 0; k_int = 0; i = 0;
        div_num = 256'b0; div_den = 256'b0; quot = 256'b0; remv = 256'b0;
        sqrt_x = 256'b0; sqrt_s = 256'b0; sticky = 1'b0;
        prod_sign = sa ^ sb; c_sign = sc;
        kept128 = 128'b0; r_signed = 128'sb0;
        dropped64 = 64'b0; half64 = 64'b0;
        elead_int = 0; s_int = 0;
        inexact_c = 1'b0; inc_c = 1'b0; gt_c = 1'b0; eq_c = 1'b0;
        cvt_unsigned = 1'b0; cvt_width = 64;

        rm_uses = (op <= OP_FNMADD) || ((op >= OP_CVT_W) && (op <= OP_CVT_ILU));
        if (op > OP_MV_F || (rm_uses && rm >= 3'd5)) begin
            illegal = 1'b1;
        end else begin
            case (op)
            // -------------------------------------------------- add / sub
            OP_ADD, OP_SUB: begin
                if (any_snan) begin
                    result = make_nan(is_double); flags = F_NV;
                end else if (any_qnan) begin
                    result = make_nan(is_double);
                end else if (cla == CLS_INF || clb == CLS_INF) begin
                    if (cla == CLS_INF && clb == CLS_INF &&
                        sa != (sb ^ (op == OP_SUB))) begin
                        result = make_nan(is_double); flags = F_NV;
                    end else if (cla == CLS_INF) begin
                        result = make_inf(sa, is_double);
                    end else begin
                        result = make_inf(sb ^ (op == OP_SUB), is_double);
                    end
                end else begin
                    n1 = {{(W-53){1'b0}}, ma}; e1 = ea; s1 = sa;
                    n2 = {{(W-53){1'b0}}, mb}; e2 = eb;
                    s2 = sb ^ (op == OP_SUB);
                    sadd = signed_add(s1, n1, e1, s2, n2, e2, rm);
                    sres = sadd[W+32]; nres = sadd[W+31:32];
                    eres = $signed(sadd[31:0]);
                    rp = round_pack(sres, nres, eres, 1'b0, is_double, rm);
                    flags = rp[68:64]; result = rp[63:0];
                end
            end
            // -------------------------------------------------- multiply
            OP_MUL: begin
                if (any_snan) begin
                    result = make_nan(is_double); flags = F_NV;
                end else if (any_qnan) begin
                    result = make_nan(is_double);
                end else if ((cla == CLS_INF && clb == CLS_ZERO) ||
                             (clb == CLS_INF && cla == CLS_ZERO)) begin
                    result = make_nan(is_double); flags = F_NV;
                end else if (cla == CLS_INF || clb == CLS_INF) begin
                    result = make_inf(sa ^ sb, is_double);
                end else if (cla == CLS_ZERO || clb == CLS_ZERO) begin
                    result = make_zero(sa ^ sb, is_double);
                end else begin
                    prod = ma * mb;
                    n1 = {{(W-106){1'b0}}, prod};
                    rp = round_pack(sa ^ sb, n1, ea + eb, 1'b0, is_double, rm);
                    flags = rp[68:64]; result = rp[63:0];
                end
            end
            // -------------------------------------------------- divide
            OP_DIV: begin
                if (any_snan) begin
                    result = make_nan(is_double); flags = F_NV;
                end else if (any_qnan) begin
                    result = make_nan(is_double);
                end else if ((cla == CLS_INF && clb == CLS_INF) ||
                             (cla == CLS_ZERO && clb == CLS_ZERO)) begin
                    result = make_nan(is_double); flags = F_NV;
                end else if (cla == CLS_INF) begin
                    result = make_inf(sa ^ sb, is_double);
                end else if (clb == CLS_INF || cla == CLS_ZERO) begin
                    result = make_zero(sa ^ sb, is_double);
                end else if (clb == CLS_ZERO) begin
                    result = make_inf(sa ^ sb, is_double); flags = F_DZ;
                end else begin
                    // Normalise mantissas to p bits (MSB at p-1), then take
                    // a p+8-bit quotient; remainder gives the sticky bit.
                    ma64 = {11'b0, ma}; e1 = ea;
                    h_int = 0;
                    for (i = 0; i < 53; i = i + 1) if (ma[i]) h_int = i;
                    t_int = (p_int - 1) - h_int;
                    ma64 = ma64 << t_int; e1 = e1 - t_int;
                    mb64 = {11'b0, mb}; e2 = eb;
                    h_int = 0;
                    for (i = 0; i < 53; i = i + 1) if (mb[i]) h_int = i;
                    t_int = (p_int - 1) - h_int;
                    mb64 = mb64 << t_int; e2 = e2 - t_int;
                    div_num = {192'b0, ma64} << (p_int + 8);
                    div_den = {192'b0, mb64};
                    quot = div_num / div_den;
                    remv = div_num - quot * div_den;
                    sticky = (remv != 256'b0);
                    n1 = {{(W-256){1'b0}}, quot};
                    rp = round_pack(sa ^ sb, n1, e1 - e2 - (p_int + 8),
                                    sticky, is_double, rm);
                    flags = rp[68:64]; result = rp[63:0];
                end
            end
            // -------------------------------------------------- sqrt
            OP_SQRT: begin
                if (cla == CLS_SNAN) begin
                    result = make_nan(is_double); flags = F_NV;
                end else if (cla == CLS_QNAN) begin
                    result = make_nan(is_double);
                end else if (sa && cla != CLS_ZERO) begin
                    result = make_nan(is_double); flags = F_NV; // incl. -inf
                end else if (cla == CLS_ZERO) begin
                    result = make_zero(sa, is_double);          // sqrt(-0)=-0
                end else if (cla == CLS_INF) begin
                    result = make_inf(1'b0, is_double);
                end else begin
                    // Normalise to p bits, make the exponent even, scale by
                    // 2^(2K) so the integer root has well over p+2 bits.
                    ma64 = {11'b0, ma}; e1 = ea;
                    h_int = 0;
                    for (i = 0; i < 53; i = i + 1) if (ma[i]) h_int = i;
                    t_int = (p_int - 1) - h_int;
                    ma64 = ma64 << t_int; e1 = e1 - t_int;
                    if ((e1 % 2) != 0) begin
                        ma64 = ma64 << 1; e1 = e1 - 1;
                    end
                    k_int  = p_int + 8;
                    sqrt_x = {192'b0, ma64} << (2 * k_int);
                    sqrt_s = isqrt(sqrt_x);
                    sticky = (sqrt_s * sqrt_s != sqrt_x);
                    n1 = {{(W-256){1'b0}}, sqrt_s};
                    rp = round_pack(1'b0, n1, (e1 / 2) - k_int,
                                    sticky, is_double, rm);
                    flags = rp[68:64]; result = rp[63:0];
                end
            end
            // -------------------------------------------------- fused multiply-add
            OP_FMA, OP_FMS, OP_FNMSUB, OP_FNMADD: begin
                prod_sign = sa ^ sb ^ (op == OP_FNMSUB || op == OP_FNMADD);
                c_sign    = sc ^ (op == OP_FMS || op == OP_FNMADD);
                if (cla == CLS_SNAN || clb == CLS_SNAN || clc == CLS_SNAN) begin
                    result = make_nan(is_double); flags = F_NV;
                end else if ((cla == CLS_INF && clb == CLS_ZERO) ||
                             (clb == CLS_INF && cla == CLS_ZERO)) begin
                    // Invalid product, even if c is a qNaN/inf.
                    result = make_nan(is_double); flags = F_NV;
                end else if (cla == CLS_QNAN || clb == CLS_QNAN ||
                             clc == CLS_QNAN) begin
                    result = make_nan(is_double);
                end else if ((cla == CLS_INF || clb == CLS_INF) &&
                             clc == CLS_INF && prod_sign != c_sign) begin
                    result = make_nan(is_double); flags = F_NV;
                end else if (cla == CLS_INF || clb == CLS_INF) begin
                    result = make_inf(prod_sign, is_double);
                end else if (clc == CLS_INF) begin
                    result = make_inf(c_sign, is_double);
                end else begin
                    // Exact product plus exact addend, rounded once.
                    prod = ma * mb;
                    n1 = {{(W-106){1'b0}}, prod}; e1 = ea + eb; s1 = prod_sign;
                    n2 = {{(W-53){1'b0}}, mc};    e2 = ec;      s2 = c_sign;
                    sadd = signed_add(s1, n1, e1, s2, n2, e2, rm);
                    sres = sadd[W+32]; nres = sadd[W+31:32];
                    eres = $signed(sadd[31:0]);
                    rp = round_pack(sres, nres, eres, 1'b0, is_double, rm);
                    flags = rp[68:64]; result = rp[63:0];
                end
            end
            // -------------------------------------------------- min / max
            OP_MIN, OP_MAX: begin
                if (any_snan) flags = F_NV;
                if (any_nan && cla != CLS_ZERO && clb != CLS_ZERO &&
                    (cla == CLS_QNAN || cla == CLS_SNAN) &&
                    (clb == CLS_QNAN || clb == CLS_SNAN)) begin
                    result = make_nan(is_double);
                end else if (cla == CLS_QNAN || cla == CLS_SNAN) begin
                    result = eff_b;
                end else if (clb == CLS_QNAN || clb == CLS_SNAN) begin
                    result = eff_a;
                end else if (cla == CLS_ZERO && clb == CLS_ZERO) begin
                    result = make_zero(op == OP_MIN
                        ? ((is_double ? eff_a[63] : eff_a[31]) |
                           (is_double ? eff_b[63] : eff_b[31]))
                        : ((is_double ? eff_a[63] : eff_a[31]) &
                           (is_double ? eff_b[63] : eff_b[31])),
                        is_double);
                end else if (lt_ab) begin
                    result = (op == OP_MIN) ? eff_a : eff_b;
                end else begin
                    result = (op == OP_MIN) ? eff_b : eff_a;
                end
            end
            // -------------------------------------------------- compare
            OP_EQ, OP_LT, OP_LE: begin
                result_is_int = 1'b1;
                if (any_nan) begin
                    result = 64'b0;
                    if (any_snan || op != OP_EQ) flags = F_NV;
                end else if (op == OP_EQ) begin
                    result = {63'b0, eq_ab};
                end else if (op == OP_LT) begin
                    result = {63'b0, lt_ab};
                end else begin
                    result = {63'b0, lt_ab || eq_ab};
                end
            end
            // -------------------------------------------------- sign injection
            OP_SGNJ, OP_SGNJN, OP_SGNJX: begin
                // Bit operation on the (box-canonicalised) operands; no
                // flags, NaN payloads preserved.
                if (op == OP_SGNJ)       sres = sb;
                else if (op == OP_SGNJN) sres = ~sb;
                else                     sres = sa ^ sb;
                result = is_double ? {sres, eff_a[62:0]}
                                   : {32'hffff_ffff, sres, eff_a[30:0]};
            end
            // -------------------------------------------------- FP -> int
            OP_CVT_W, OP_CVT_WU, OP_CVT_L, OP_CVT_LU: begin
                result_is_int = 1'b1;
                cvt_unsigned = (op == OP_CVT_WU || op == OP_CVT_LU);
                cvt_width    = (op == OP_CVT_W || op == OP_CVT_WU) ? 32 : 64;
                if (cla == CLS_QNAN || cla == CLS_SNAN) begin
                    flags = F_NV;
                    // Largest positive integer of the destination width
                    // (sign-extended for 32-bit destinations).
                    if (cvt_width == 32)
                        result = cvt_unsigned ? 64'hffff_ffff_ffff_ffff
                                              : 64'h0000_0000_7fff_ffff;
                    else
                        result = cvt_unsigned ? 64'hffff_ffff_ffff_ffff
                                              : 64'h7fff_ffff_ffff_ffff;
                end else if (cla == CLS_ZERO) begin
                    result = 64'b0;
                end else begin
                    h_int = 0;
                    for (i = 0; i < 53; i = i + 1) if (ma[i]) h_int = i;
                    elead_int = (cla == CLS_INF) ? 100000 : h_int + ea;
                    if (elead_int >= 64) begin
                        // Magnitude >= 2^64 (or inf): always out of range.
                        flags = F_NV;
                        if (!sa) begin
                            if (cvt_width == 32)
                                result = cvt_unsigned
                                       ? 64'hffff_ffff_ffff_ffff
                                       : 64'h0000_0000_7fff_ffff;
                            else
                                result = cvt_unsigned
                                       ? 64'hffff_ffff_ffff_ffff
                                       : 64'h7fff_ffff_ffff_ffff;
                        end else begin
                            if (cvt_unsigned)
                                result = 64'b0;
                            else if (cvt_width == 32)
                                result = 64'hffff_ffff_8000_0000;
                            else
                                result = 64'h8000_0000_0000_0000;
                        end
                    end else begin
                        // Rounded magnitude in 128 bits, then range-check.
                        if (ea >= 0) begin
                            kept128   = {75'b0, ma} << ea;
                            inexact_c = 1'b0;
                        end else begin
                            s_int = -ea;
                            if (s_int >= 128) kept128 = 128'b0;
                            else kept128 = {75'b0, ma} >> s_int;
                            inexact_c = (ma != 53'b0) &&
                                        ((s_int >= 53) ||
                                         ((ma & ((53'd1 << s_int) - 53'd1))
                                          != 53'b0));
                            if (s_int - 1 <= 52) begin
                                dropped64 = {11'b0, ma} &
                                            ((64'd1 << s_int) - 64'd1);
                                half64    = 64'd1 << (s_int - 1);
                                gt_c = dropped64 > half64;
                                eq_c = dropped64 == half64;
                            end else begin
                                gt_c = 1'b0; eq_c = 1'b0; // below halfway
                            end
                        end
                        case (rm)
                            RM_RNE:  inc_c = gt_c || (eq_c && kept128[0]);
                            RM_RTZ:  inc_c = 1'b0;
                            RM_RDN:  inc_c = sa && inexact_c;
                            RM_RUP:  inc_c = !sa && inexact_c;
                            RM_RMM:  inc_c = gt_c || eq_c;
                            default: inc_c = 1'b0;
                        endcase
                        if (inc_c) kept128 = kept128 + 128'd1;
                        r_signed = sa ? -$signed(kept128)
                                      :  $signed(kept128);
                        if (cvt_width == 32 && !cvt_unsigned &&
                            (r_signed > 128'sd2147483647 ||
                             r_signed < -128'sd2147483648)) begin
                            flags  = F_NV;
                            result = sa ? 64'hffff_ffff_8000_0000
                                        : 64'h0000_0000_7fff_ffff;
                        end else if (cvt_width == 32 && cvt_unsigned &&
                                     (r_signed < 0 ||
                                      r_signed > 128'sd4294967295)) begin
                            flags  = F_NV;
                            result = sa ? 64'b0 : 64'hffff_ffff_ffff_ffff;
                        end else if (cvt_width == 64 && !cvt_unsigned &&
                                     (r_signed >
                                        128'sd9223372036854775807 ||
                                      r_signed <
                                        -128'sd9223372036854775808)) begin
                            flags  = F_NV;
                            result = sa ? 64'h8000_0000_0000_0000
                                        : 64'h7fff_ffff_ffff_ffff;
                        end else if (cvt_width == 64 && cvt_unsigned &&
                                     (r_signed < 0 ||
                                      kept128 > {64'b0, {64{1'b1}}})) begin
                            flags  = F_NV;
                            result = sa ? 64'b0 : 64'hffff_ffff_ffff_ffff;
                        end else begin
                            if (inexact_c) flags = F_NX;
                            result = (cvt_width == 32)
                                   ? {{32{r_signed[31]}}, r_signed[31:0]}
                                   : r_signed[63:0];
                        end
                    end
                end
            end
            // -------------------------------------------------- FP <-> FP
            OP_CVT_FP: begin
                if (cla == CLS_SNAN) begin
                    result = make_nan(!is_double); flags = F_NV;
                end else if (cla == CLS_QNAN) begin
                    result = make_nan(!is_double);
                end else if (cla == CLS_INF) begin
                    result = make_inf(sa, !is_double);
                end else if (cla == CLS_ZERO) begin
                    result = make_zero(sa, !is_double);
                end else begin
                    // is_double=1: D->S (may round/overflow/underflow);
                    // is_double=0: S->D (exact).
                    n1 = {{(W-53){1'b0}}, ma};
                    rp = round_pack(sa, n1, ea, 1'b0, !is_double, rm);
                    flags = rp[68:64]; result = rp[63:0];
                end
            end
            // -------------------------------------------------- int -> FP
            OP_CVT_IW, OP_CVT_IWU, OP_CVT_IL, OP_CVT_ILU: begin
                case (op)
                    OP_CVT_IW: begin
                        sres = a[31];
                        n1 = {{(W-64){1'b0}}, 32'b0,
                              a[31] ? (~a[31:0] + 32'd1) : a[31:0]};
                    end
                    OP_CVT_IWU: begin
                        sres = 1'b0;
                        n1 = {{(W-64){1'b0}}, 32'b0, a[31:0]};
                    end
                    OP_CVT_IL: begin
                        sres = a[63];
                        n1 = {{(W-64){1'b0}}, a[63] ? (~a + 64'd1) : a};
                    end
                    default: begin // OP_CVT_ILU
                        sres = 1'b0;
                        n1 = {{(W-64){1'b0}}, a};
                    end
                endcase
                rp = round_pack(sres, n1, 0, 1'b0, is_double, rm);
                flags = rp[68:64]; result = rp[63:0];
            end
            // -------------------------------------------------- class
            OP_CLASS: begin
                result_is_int = 1'b1;
                case (cla)
                    CLS_INF:  result = sa ? 64'd1   : 64'd128;
                    CLS_NORM: result = sa ? 64'd2   : 64'd64;
                    CLS_SUB:  result = sa ? 64'd4   : 64'd32;
                    CLS_ZERO: result = sa ? 64'd8   : 64'd16;
                    CLS_SNAN: result = 64'd256;
                    default:  result = 64'd512;   // CLS_QNAN
                endcase
            end
            // -------------------------------------------------- moves
            OP_MV_X: begin
                result_is_int = 1'b1;
                result = is_double ? a : {{32{a[31]}}, a[31:0]};
            end
            OP_MV_F: begin
                result = is_double ? a : {32'hffff_ffff, a[31:0]};
            end
            default: begin
                illegal = 1'b1;
            end
            endcase
        end
    end
endmodule
