// SPDX-License-Identifier: GPL-3.0-only
// Combinational Sv39 page-table walker. The SoC provides three
// combinational RAM read ports for the three walk levels (a simulation /
// on-chip-RAM convenience; a physical design would use a PTW FSM + TLB and
// stall on walks). Permissions, superpages, SUM/MXR are checked; A/D bits
// are checked but never updated in hardware (clear A/D faults, as the
// architecture permits). M-mode and satp.MODE=0 are identity-mapped here
// by the caller via `translate_en`.
`timescale 1ns/1ps
module mmu (
    input  logic [63:0] va,
    input  logic [63:0] satp,
    input  logic [1:0]  priv,        // 0=U 1=S (M handled by caller)
    input  logic        is_store,
    input  logic        is_fetch,
    input  logic        sum,         // mstatus.SUM
    input  logic        mxr,         // mstatus.MXR
    input  logic [63:0] pte1,
    input  logic [63:0] pte2,
    input  logic [63:0] pte3,
    output logic [63:0] ptw_addr1,
    output logic [63:0] ptw_addr2,
    output logic [63:0] ptw_addr3,
    output logic [63:0] pa,
    output logic        fault
);
    // PTE fields: [0]V [1]R [2]W [3]X [4]U [5]G [6]A [7]D [53:10]PPN
    wire [43:0] root_ppn = satp[43:0];
    assign ptw_addr1 = {8'b0, root_ppn, va[38:30], 3'b0};
    assign ptw_addr2 = {8'b0, pte1[53:10], va[29:21], 3'b0};
    assign ptw_addr3 = {8'b0, pte2[53:10], va[20:12], 3'b0};

    function automatic logic pte_ok(input logic [63:0] pte,
                                    input logic leaf);
        logic ok;
        ok = pte[0] && !(pte[2] && !pte[1]);       // V, not W-without-R
        if (leaf) begin
            if (is_fetch)      ok = ok && pte[3];
            else if (is_store) ok = ok && pte[2] && pte[7];   // W and D
            else               ok = ok && (pte[1] || (mxr && pte[3]));
            ok = ok && pte[6];                                  // A
            if (priv == 2'd0) ok = ok && pte[4];                // U page
            else if (pte[4])  ok = ok && !is_fetch && sum;      // S vs U page
        end else begin
            ok = ok && !pte[1] && !pte[2] && !pte[3];           // pointer
        end
        pte_ok = ok;
    endfunction

    wire leaf1 = pte1[1] || pte1[2] || pte1[3];
    wire leaf2 = pte2[1] || pte2[2] || pte2[3];
    // Superpage PPN alignment: 1 GiB leaf needs ppn[17:0]=0, 2 MiB ppn[8:0]=0.
    wire align1 = (pte1[27:10] == 18'b0);
    wire align2 = (pte2[18:10] == 9'b0);
    wire va_ok = (va[63:39] == {25{va[38]}});

    always_comb begin
        pa = va; fault = 1'b0;
        if (!va_ok) begin
            fault = 1'b1;
        end else if (leaf1) begin
            if (!pte_ok(pte1, 1'b1) || !align1) fault = 1'b1;
            else pa = {8'b0, pte1[53:28], va[29:0]};
        end else if (!pte_ok(pte1, 1'b0)) begin
            fault = 1'b1;
        end else if (leaf2) begin
            if (!pte_ok(pte2, 1'b1) || !align2) fault = 1'b1;
            else pa = {8'b0, pte2[53:19], va[20:0]};
        end else if (!pte_ok(pte2, 1'b0)) begin
            fault = 1'b1;
        end else if (!pte_ok(pte3, 1'b1) ||
                     !(pte3[1] || pte3[2] || pte3[3])) begin
            fault = 1'b1;
        end else begin
            pa = {8'b0, pte3[53:10], va[11:0]};
        end
    end
endmodule
