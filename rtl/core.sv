// SPDX-License-Identifier: GPL-3.0-only
// 5-stage in-order RISC-V core: IF ID EX MEM WB.
// ISA: RV64IMFD + Zicsr, M/S/U privilege modes, Sv39 MMU (combinational
// walk via SoC RAM ports, no TLB), trap delegation, CLINT-style interrupts.
// NOT implemented: C, A, hypervisor, PMP, vector. FP arithmetic is in
// rtl/fpu.sv (combinational; see its header for exactness limits).
// Memory ports are combinational-read (on-chip RAM style); stores commit in
// MEM. Forwarding EX<-MEM and EX<-WB, load-use stall, branch prediction with
// EX resolution and flush on mispredict.
`timescale 1ns/1ps
module core #(
    parameter logic [63:0] RESET_PC = 64'h0
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        stall_all,     // cache miss: freeze whole pipeline
    output logic [63:0] imem_addr,     // physical
    input  logic [31:0] imem_data,
    input  logic        imem_access_fault,
    output logic [63:0] dmem_addr,     // physical
    output logic [63:0] dmem_wdata,
    output logic [7:0]  dmem_wstrb,
    input  logic [63:0] dmem_rdata,
    input  logic        dmem_access_fault,
    output logic        dmem_req,
    output logic        dmem_we,
    output logic [63:0] dmem_req_id,
    output logic        fence_i,
    input  logic        irq_m_soft,
    input  logic        irq_m_timer,
    input  logic        irq_m_ext,
    input  logic        irq_s_ext,
    // Sv39 page-table walk ports (SoC combinational RAM reads)
    output logic [63:0] ptw_i_addr1, ptw_i_addr2, ptw_i_addr3,
    input  logic [63:0] pte_i1, pte_i2, pte_i3,
    output logic [63:0] ptw_d_addr1, ptw_d_addr2, ptw_d_addr3,
    input  logic [63:0] pte_d1, pte_d2, pte_d3,
    output logic        halted,        // ebreak retired (testbench convention)
    output logic [63:0] dbg_pc,
    output logic [63:0] dbg_cycles,
    output logic [63:0] dbg_retired
);
    // ---------------- IF ----------------
    logic [63:0] pc;
    logic [1:0]  priv;                // 3=M 1=S 0=U
    logic [63:0] csr_mstatus, csr_medeleg, csr_mideleg, csr_mie, csr_mip_sw;
    logic [63:0] csr_mtvec, csr_mscratch, csr_mepc, csr_mcause, csr_mtval;
    logic [63:0] csr_stvec, csr_sscratch, csr_sepc, csr_scause, csr_stval;
    logic [63:0] csr_satp, csr_mcounteren, csr_scounteren;
    logic [63:0] csr_menvcfg, csr_senvcfg, csr_mcountinhibit;
    logic [63:0] cycle_count;
    logic [4:0]  fflags_r;
    logic [2:0]  frm_r;
    wire [63:0] mip_val = csr_mip_sw |
        (irq_m_soft ? 64'h8 : 64'h0) | (irq_m_timer ? 64'h80 : 64'h0) |
        (irq_m_ext ? 64'h800 : 64'h0) | (irq_s_ext ? 64'h200 : 64'h0);
    wire satp_sv39 = (csr_satp[63:60] == 4'd8);
    wire translate_i = (priv != 2'd3) && satp_sv39;
    logic        pred_taken;
    logic [63:0] pred_target;
    logic        ex_redirect;
    logic [63:0] ex_redirect_pc;
    logic        stall;               // load-use
    logic        flush_id;            // kill IF/ID and ID/EX

    branch_predictor bp (
        .clk(clk), .rst_n(rst_n), .fetch_pc(pc),
        .pred_taken(pred_taken), .pred_target(pred_target),
        .update_en(bp_update), .update_pc(ex_pc),
        .update_taken(ex_branch_taken), .update_target(ex_branch_target)
    );
    logic [63:0] fetch_pa; logic fetch_fault_mmu;
    mmu mmu_i (.va(pc), .satp(csr_satp), .priv(priv), .is_store(1'b0),
        .is_fetch(1'b1), .sum(csr_mstatus[18]), .mxr(csr_mstatus[19]),
        .pte1(pte_i1), .pte2(pte_i2), .pte3(pte_i3),
        .ptw_addr1(ptw_i_addr1), .ptw_addr2(ptw_i_addr2),
        .ptw_addr3(ptw_i_addr3), .pa(fetch_pa), .fault(fetch_fault_mmu));
    assign imem_addr = translate_i ? fetch_pa : pc;
    wire fetch_fault = (translate_i && fetch_fault_mmu) || imem_access_fault;
    wire [63:0] fetch_fault_cause = (translate_i && fetch_fault_mmu) ?
                                    64'd12 : 64'd1;
    assign dbg_pc = pc;

    logic [63:0] pc_next;
    always_comb begin
        if (ex_redirect)     pc_next = ex_redirect_pc;
        else if (stall)      pc_next = pc;
        else if (pred_taken) pc_next = pred_target;
        else                 pc_next = pc + 64'd4;
    end

    // IF/ID
    logic [63:0] id_pc;
    logic [31:0] id_inst;
    logic        id_valid, id_pred_taken, id_fault;
    logic [63:0] id_fault_cause;
    logic [63:0] id_pred_target;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            pc <= RESET_PC; id_valid <= 1'b0; id_inst <= 32'h0000_0013;
            dbg_cycles <= 64'b0; id_fault <= 1'b0;
        end else begin
            dbg_cycles <= dbg_cycles + 64'd1;
            if (!stall_all) begin
                pc <= pc_next;
                if (flush_id) begin
                    id_valid <= 1'b0; id_inst <= 32'h0000_0013;
                    id_fault <= 1'b0;
                end else if (!stall) begin
                    id_pc <= pc; id_inst <= imem_data; id_valid <= 1'b1;
                    id_pred_taken <= pred_taken; id_pred_target <= pred_target;
                    id_fault <= fetch_fault;
                    id_fault_cause <= fetch_fault_cause;
                end
            end
        end
    end

    // ---------------- ID ----------------
    wire [6:0] opcode = id_inst[6:0];
    wire [4:0] rd = id_inst[11:7], rs1 = id_inst[19:15], rs2 = id_inst[24:20];
    wire [2:0] funct3 = id_inst[14:12];
    wire [6:0] funct7 = id_inst[31:25];

    logic [63:0] imm_i, imm_s, imm_b, imm_u, imm_j;
    assign imm_i = {{52{id_inst[31]}}, id_inst[31:20]};
    assign imm_s = {{52{id_inst[31]}}, id_inst[31:25], id_inst[11:7]};
    assign imm_b = {{51{id_inst[31]}}, id_inst[31], id_inst[7],
                    id_inst[30:25], id_inst[11:8], 1'b0};
    assign imm_u = {{32{id_inst[31]}}, id_inst[31:12], 12'b0};
    assign imm_j = {{43{id_inst[31]}}, id_inst[31], id_inst[19:12],
                    id_inst[20], id_inst[30:21], 1'b0};

    // Control
    logic        c_reg_write, c_mem_read, c_mem_write, c_branch, c_jump;
    logic        c_jalr, c_alu_src_imm, c_illegal, c_csr, c_ecall, c_ebreak;
    logic        c_mret, c_use_pc_a;   // AUIPC: A operand is PC
    logic        c_sret, c_fp, c_fp_write, c_fp_int_result, c_fp_store;
    logic        c_fp_load, c_fence_i;
    logic [4:0]  c_fpu_op;
    logic        c_is_double;
    logic [5:0]  c_alu_op;
    logic [63:0] c_imm;
    logic [1:0]  c_wb_sel;            // 0 ALU, 1 MEM, 2 PC+4

    localparam logic [5:0]
        OP_ADD=0, OP_SUB=1, OP_SLL=2, OP_SLT=3, OP_SLTU=4, OP_XOR=5,
        OP_SRL=6, OP_SRA=7, OP_OR=8, OP_AND=9,
        OP_ADDW=10, OP_SUBW=11, OP_SLLW=12, OP_SRLW=13, OP_SRAW=14,
        OP_MUL=15, OP_MULH=16, OP_MULHSU=17, OP_MULHU=18,
        OP_DIV=19, OP_DIVU=20, OP_REM=21, OP_REMU=22,
        OP_MULW=23, OP_DIVW=24, OP_DIVUW=25, OP_REMW=26, OP_REMUW=27,
        OP_PASSB=28;

    always_comb begin
        c_reg_write = 0; c_mem_read = 0; c_mem_write = 0; c_branch = 0;
        c_jump = 0; c_jalr = 0; c_alu_src_imm = 0; c_illegal = 0;
        c_csr = 0; c_ecall = 0; c_ebreak = 0; c_mret = 0; c_use_pc_a = 0;
        c_sret = 0; c_fp = 0; c_fp_write = 0; c_fp_int_result = 0;
        c_fp_store = 0; c_fp_load = 0; c_fence_i = 0; c_fpu_op = 5'b0;
        c_is_double = 1'b0;
        c_alu_op = OP_ADD; c_imm = imm_i; c_wb_sel = 2'd0;
        unique case (opcode)
            7'b0110111: begin // LUI
                c_reg_write = 1; c_alu_src_imm = 1; c_alu_op = OP_PASSB;
                c_imm = imm_u;
            end
            7'b0010111: begin // AUIPC
                c_reg_write = 1; c_alu_src_imm = 1; c_use_pc_a = 1;
                c_imm = imm_u;
            end
            7'b1101111: begin // JAL
                c_reg_write = 1; c_jump = 1; c_imm = imm_j; c_wb_sel = 2'd2;
            end
            7'b1100111: begin // JALR
                if (funct3 != 3'b000) c_illegal = 1;
                c_reg_write = 1; c_jump = 1; c_jalr = 1; c_wb_sel = 2'd2;
            end
            7'b1100011: begin // branches
                c_branch = 1; c_imm = imm_b;
                if (funct3 == 3'b010 || funct3 == 3'b011) c_illegal = 1;
            end
            7'b0000011: begin // loads
                c_reg_write = 1; c_mem_read = 1; c_alu_src_imm = 1;
                c_wb_sel = 2'd1;
                if (funct3 == 3'b111) c_illegal = 1;
            end
            7'b0100011: begin // stores
                c_mem_write = 1; c_alu_src_imm = 1; c_imm = imm_s;
                if (funct3 > 3'b011) c_illegal = 1;
            end
            7'b0010011: begin // OP-IMM
                c_reg_write = 1; c_alu_src_imm = 1;
                unique case (funct3)
                    3'b000: c_alu_op = OP_ADD;
                    3'b010: c_alu_op = OP_SLT;
                    3'b011: c_alu_op = OP_SLTU;
                    3'b100: c_alu_op = OP_XOR;
                    3'b110: c_alu_op = OP_OR;
                    3'b111: c_alu_op = OP_AND;
                    3'b001: begin
                        c_alu_op = OP_SLL;
                        if (funct7[6:1] != 6'b0) c_illegal = 1;
                    end
                    3'b101: begin
                        c_alu_op = funct7[5] ? OP_SRA : OP_SRL;
                        if (funct7[6] || funct7[4:1] != 4'b0) c_illegal = 1;
                    end
                endcase
            end
            7'b0011011: begin // OP-IMM-32
                c_reg_write = 1; c_alu_src_imm = 1;
                unique case (funct3)
                    3'b000: c_alu_op = OP_ADDW;
                    3'b001: begin
                        c_alu_op = OP_SLLW;
                        if (funct7 != 7'b0) c_illegal = 1;
                    end
                    3'b101: begin
                        c_alu_op = funct7[5] ? OP_SRAW : OP_SRLW;
                        if (funct7 != 7'b0 && funct7 != 7'b0100000) c_illegal = 1;
                    end
                    default: c_illegal = 1;
                endcase
            end
            7'b0110011: begin // OP
                c_reg_write = 1;
                if (funct7 == 7'b0000001) begin
                    unique case (funct3)
                        3'b000: c_alu_op = OP_MUL;
                        3'b001: c_alu_op = OP_MULH;
                        3'b010: c_alu_op = OP_MULHSU;
                        3'b011: c_alu_op = OP_MULHU;
                        3'b100: c_alu_op = OP_DIV;
                        3'b101: c_alu_op = OP_DIVU;
                        3'b110: c_alu_op = OP_REM;
                        3'b111: c_alu_op = OP_REMU;
                    endcase
                end else if (funct7 == 7'b0 || funct7 == 7'b0100000) begin
                    unique case (funct3)
                        3'b000: c_alu_op = funct7[5] ? OP_SUB : OP_ADD;
                        3'b001: begin c_alu_op = OP_SLL;  if (funct7[5]) c_illegal = 1; end
                        3'b010: begin c_alu_op = OP_SLT;  if (funct7[5]) c_illegal = 1; end
                        3'b011: begin c_alu_op = OP_SLTU; if (funct7[5]) c_illegal = 1; end
                        3'b100: begin c_alu_op = OP_XOR;  if (funct7[5]) c_illegal = 1; end
                        3'b101: c_alu_op = funct7[5] ? OP_SRA : OP_SRL;
                        3'b110: begin c_alu_op = OP_OR;   if (funct7[5]) c_illegal = 1; end
                        3'b111: begin c_alu_op = OP_AND;  if (funct7[5]) c_illegal = 1; end
                    endcase
                end else c_illegal = 1;
            end
            7'b0111011: begin // OP-32
                c_reg_write = 1;
                if (funct7 == 7'b0000001) begin
                    unique case (funct3)
                        3'b000: c_alu_op = OP_MULW;
                        3'b100: c_alu_op = OP_DIVW;
                        3'b101: c_alu_op = OP_DIVUW;
                        3'b110: c_alu_op = OP_REMW;
                        3'b111: c_alu_op = OP_REMUW;
                        default: c_illegal = 1;
                    endcase
                end else if (funct7 == 7'b0 || funct7 == 7'b0100000) begin
                    unique case (funct3)
                        3'b000: c_alu_op = funct7[5] ? OP_SUBW : OP_ADDW;
                        3'b001: begin c_alu_op = OP_SLLW; if (funct7[5]) c_illegal = 1; end
                        3'b101: c_alu_op = funct7[5] ? OP_SRAW : OP_SRLW;
                        default: c_illegal = 1;
                    endcase
                end else c_illegal = 1;
            end
            7'b0001111: begin // FENCE (NOP) / FENCE.I (flush I-cache)
                if (funct3 > 3'b001) c_illegal = 1;
                if (funct3 == 3'b001) c_fence_i = 1;
            end
            7'b0000111: begin // FP loads FLW/FLD
                c_fp = 1; c_fp_load = 1; c_fp_write = 1;
                c_mem_read = 1; c_alu_src_imm = 1; c_wb_sel = 2'd1;
                if (funct3 == 3'b010) c_is_double = 0;
                else if (funct3 == 3'b011) c_is_double = 1;
                else c_illegal = 1;
            end
            7'b0100111: begin // FP stores FSW/FSD
                c_fp = 1; c_fp_store = 1;
                c_mem_write = 1; c_alu_src_imm = 1; c_imm = imm_s;
                if (funct3 == 3'b010) c_is_double = 0;
                else if (funct3 == 3'b011) c_is_double = 1;
                else c_illegal = 1;
            end
            7'b1000011, 7'b1000111, 7'b1001011, 7'b1001111: begin // FMA
                c_fp = 1; c_fp_write = 1;
                c_is_double = id_inst[25];
                if (id_inst[26]) c_illegal = 1;   // only S/D formats
                unique case (opcode)
                    7'b1000011: c_fpu_op = 5'd5;  // FMADD
                    7'b1000111: c_fpu_op = 5'd6;  // FMSUB
                    7'b1001011: c_fpu_op = 5'd7;  // FNMSUB
                    default:    c_fpu_op = 5'd8;  // FNMADD
                endcase
            end
            7'b1010011: begin // OP-FP
                c_fp = 1; c_is_double = funct7[0];
                if (funct7[6:1] == 6'b000000) begin c_fpu_op = 5'd0; c_fp_write = 1; end
                else if (funct7[6:1] == 6'b000010) begin c_fpu_op = 5'd1; c_fp_write = 1; end
                else if (funct7[6:1] == 6'b000100) begin c_fpu_op = 5'd2; c_fp_write = 1; end
                else if (funct7[6:1] == 6'b000110) begin c_fpu_op = 5'd3; c_fp_write = 1; end
                else if (funct7[6:1] == 6'b010110) begin
                    c_fpu_op = 5'd4; c_fp_write = 1;
                    if (rs2 != 5'b0) c_illegal = 1;
                end else if (funct7[6:1] == 6'b001000) begin
                    c_fp_write = 1;
                    unique case (funct3)
                        3'b000: c_fpu_op = 5'd14;
                        3'b001: c_fpu_op = 5'd15;
                        3'b010: c_fpu_op = 5'd16;
                        default: c_illegal = 1;
                    endcase
                end else if (funct7[6:1] == 6'b001010) begin
                    c_fp_write = 1;
                    if (funct3 == 3'b000) c_fpu_op = 5'd9;
                    else if (funct3 == 3'b001) c_fpu_op = 5'd10;
                    else c_illegal = 1;
                end else if (funct7[6:1] == 6'b101000) begin
                    c_reg_write = 1; c_fp_int_result = 1;
                    unique case (funct3)
                        3'b010: c_fpu_op = 5'd11;
                        3'b001: c_fpu_op = 5'd12;
                        3'b000: c_fpu_op = 5'd13;
                        default: c_illegal = 1;
                    endcase
                end else if (funct7[6:1] == 6'b110000) begin // FCVT int<-FP
                    c_reg_write = 1; c_fp_int_result = 1;
                    unique case (rs2)
                        5'd0: c_fpu_op = 5'd17;
                        5'd1: c_fpu_op = 5'd18;
                        5'd2: c_fpu_op = 5'd19;
                        5'd3: c_fpu_op = 5'd20;
                        default: c_illegal = 1;
                    endcase
                end else if (funct7[6:1] == 6'b110100) begin // FCVT FP<-int
                    c_fp_write = 1;
                    unique case (rs2)
                        5'd0: c_fpu_op = 5'd22;
                        5'd1: c_fpu_op = 5'd23;
                        5'd2: c_fpu_op = 5'd24;
                        5'd3: c_fpu_op = 5'd25;
                        default: c_illegal = 1;
                    endcase
                end else if (funct7 == 7'b0100000 && rs2 == 5'd1) begin
                    c_fp_write = 1; c_is_double = 1; c_fpu_op = 5'd21; // FCVT.S.D
                end else if (funct7 == 7'b0100001 && rs2 == 5'd0) begin
                    c_fp_write = 1; c_is_double = 0; c_fpu_op = 5'd21; // FCVT.D.S
                end else if (funct7[6:1] == 6'b111000) begin // FMV.X / FCLASS
                    c_reg_write = 1; c_fp_int_result = 1;
                    if (rs2 != 5'b0) c_illegal = 1;
                    if (funct3 == 3'b000) c_fpu_op = 5'd27;
                    else if (funct3 == 3'b001) c_fpu_op = 5'd26;
                    else c_illegal = 1;
                end else if (funct7[6:1] == 6'b111100) begin // FMV.F.X
                    c_fp_write = 1;
                    if (rs2 != 5'b0 || funct3 != 3'b000) c_illegal = 1;
                    c_fpu_op = 5'd28;
                end else c_illegal = 1;
            end
            7'b1110011: begin // SYSTEM
                if (funct3 == 3'b000) begin
                    unique case (id_inst[31:20])
                        12'h000: c_ecall = 1;
                        12'h001: c_ebreak = 1;
                        12'h302: c_mret = 1;
                        12'h102: c_sret = 1;
                        12'h105: ; // WFI: NOP (no clock gating)
                        default: begin
                            if (funct7 == 7'b0001001) ; // SFENCE.VMA: no TLB
                            else c_illegal = 1;
                        end
                    endcase
                end else if (funct3[1:0] != 2'b00) begin
                    c_csr = 1; c_reg_write = 1;
                end else c_illegal = 1;
            end
            default: c_illegal = 1;
        endcase
        if (!id_valid) begin
            c_reg_write = 0; c_mem_read = 0; c_mem_write = 0; c_branch = 0;
            c_jump = 0; c_illegal = 0; c_csr = 0; c_ecall = 0;
            c_ebreak = 0; c_mret = 0; c_sret = 0; c_fp = 0;
            c_fp_write = 0; c_fp_load = 0; c_fp_store = 0; c_fence_i = 0;
        end
        if (id_fault) begin
            c_reg_write = 0; c_mem_read = 0; c_mem_write = 0; c_branch = 0;
            c_jump = 0; c_csr = 0; c_ecall = 0; c_ebreak = 0; c_mret = 0;
            c_sret = 0; c_fp_write = 0; c_fp_load = 0; c_fp_store = 0;
        end
    end

    logic [63:0] rf_rdata1, rf_rdata2;
    regfile rf (
        .clk(clk), .we(wb_reg_write && !wb_served), .waddr(wb_rd), .wdata(wb_data),
        .raddr1(rs1), .raddr2(rs2), .rdata1(rf_rdata1), .rdata2(rf_rdata2)
    );

    // FP register file (64-bit, NaN-boxed singles), WB write bypass in ID.
    logic [63:0] fp_regs [32];
    wire [4:0] rs3 = id_inst[31:27];
    logic [63:0] id_fp_a, id_fp_b, id_fp_c;
    always_comb begin
        id_fp_a = fp_regs[rs1]; id_fp_b = fp_regs[rs2]; id_fp_c = fp_regs[rs3];
        if (wb_fp_write && wb_rd == rs1) id_fp_a = wb_fp_data;
        if (wb_fp_write && wb_rd == rs2) id_fp_b = wb_fp_data;
        if (wb_fp_write && wb_rd == rs3) id_fp_c = wb_fp_data;
    end
    always_ff @(posedge clk) begin
        if (wb_fp_write && !wb_served) fp_regs[wb_rd] <= wb_fp_data;
    end

    // Load-use hazard: EX holds a load whose rd is read in ID.
    wire id_uses_rs1 = !(opcode == 7'b0110111 || opcode == 7'b0010111 || opcode == 7'b1101111);
    wire id_uses_rs2 = (opcode == 7'b1100011 || opcode == 7'b0100011 ||
                 opcode == 7'b0110011 || opcode == 7'b0111011);
    wire id_uses_fp_rs1 = c_fp && !(opcode == 7'b0000111 ||
        (opcode == 7'b1010011 && (c_fpu_op >= 5'd22 && c_fpu_op <= 5'd25 ||
                                  c_fpu_op == 5'd28)));
    wire id_uses_fp_rs2 = c_fp_store || (c_fp && opcode != 7'b0000111 &&
        !(opcode == 7'b1010011 && (c_fpu_op == 5'd4 || c_fpu_op >= 5'd17)));
    wire id_uses_fp_rs3 = (opcode[6:4] == 3'b100); // FMADD/FMSUB/FNMSUB/FNMADD
    wire fp_raw = (ex_valid && ex_fp_write &&
                   ((id_uses_fp_rs1 && ex_rd == rs1) ||
                    (id_uses_fp_rs2 && ex_rd == rs2) ||
                    (id_uses_fp_rs3 && ex_rd == rs3))) ||
                  (mem_valid && mem_fp_write &&
                   ((id_uses_fp_rs1 && mem_rd == rs1) ||
                    (id_uses_fp_rs2 && mem_rd == rs2) ||
                    (id_uses_fp_rs3 && mem_rd == rs3)));
    // FP int-result / CSR in EX is not forwarded to ID readers; stall.
    wire ex_int_raw = ex_valid && ex_reg_write && ex_rd != 5'b0 &&
        (ex_fp_int_result || ex_csr) &&
        ((id_uses_rs1 && ex_rd == rs1) || (id_uses_rs2 && ex_rd == rs2));
    // FP CSR access must see retired flags.
    wire fp_csr_raw = c_csr && id_inst[31:20] >= 12'h001 &&
                      id_inst[31:20] <= 12'h003 &&
                      ((ex_valid && ex_fp) || (mem_valid && mem_fp));
    assign stall = (ex_mem_read && ex_valid && ex_rd != 5'b0 &&
                   ((id_uses_rs1 && ex_rd == rs1) ||
                    (id_uses_rs2 && ex_rd == rs2))) ||
                   fp_raw || ex_int_raw || fp_csr_raw;

    // ID/EX
    logic [63:0] ex_pc, ex_rs1_data, ex_rs2_data, ex_imm, ex_pred_target;
    logic [31:0] ex_inst;
    logic [4:0]  ex_rd, ex_rs1, ex_rs2;
    logic [2:0]  ex_funct3;
    logic [5:0]  ex_alu_op;
    logic [1:0]  ex_wb_sel;
    logic ex_valid, ex_reg_write, ex_mem_read, ex_mem_write, ex_branch;
    logic ex_jump, ex_jalr, ex_alu_src_imm, ex_illegal, ex_csr;
    logic ex_ecall, ex_ebreak, ex_mret, ex_use_pc_a, ex_pred_taken;
    logic ex_sret, ex_fp, ex_fp_write, ex_fp_int_result, ex_fp_store;
    logic ex_fp_load, ex_fence_i, ex_is_double, ex_fault;
    logic [4:0] ex_fpu_op;
    logic [63:0] ex_fp_a, ex_fp_b, ex_fp_c, ex_fault_cause;

    always_ff @(posedge clk) begin
        if (stall_all) begin
            // freeze ID/EX
        end else if (!rst_n || flush_id || stall) begin
            ex_valid <= 1'b0; ex_reg_write <= 1'b0; ex_mem_read <= 1'b0;
            ex_mem_write <= 1'b0; ex_branch <= 1'b0; ex_jump <= 1'b0;
            ex_illegal <= 1'b0; ex_csr <= 1'b0; ex_ecall <= 1'b0;
            ex_ebreak <= 1'b0; ex_mret <= 1'b0; ex_sret <= 1'b0;
            ex_fp <= 1'b0; ex_fp_write <= 1'b0; ex_fault <= 1'b0;
            ex_fp_store <= 1'b0; ex_fp_load <= 1'b0; ex_fence_i <= 1'b0;
        end else begin
            ex_pc <= id_pc; ex_inst <= id_inst; ex_valid <= id_valid;
            ex_rs1_data <= rf_rdata1; ex_rs2_data <= rf_rdata2;
            ex_imm <= c_imm; ex_rd <= rd; ex_rs1 <= rs1; ex_rs2 <= rs2;
            ex_funct3 <= funct3; ex_alu_op <= c_alu_op; ex_wb_sel <= c_wb_sel;
            ex_reg_write <= c_reg_write; ex_mem_read <= c_mem_read;
            ex_mem_write <= c_mem_write; ex_branch <= c_branch;
            ex_jump <= c_jump; ex_jalr <= c_jalr;
            ex_alu_src_imm <= c_alu_src_imm; ex_illegal <= c_illegal;
            ex_csr <= c_csr; ex_ecall <= c_ecall; ex_ebreak <= c_ebreak;
            ex_mret <= c_mret; ex_use_pc_a <= c_use_pc_a;
            ex_pred_taken <= id_pred_taken; ex_pred_target <= id_pred_target;
            ex_sret <= c_sret; ex_fp <= c_fp; ex_fp_write <= c_fp_write;
            ex_fp_int_result <= c_fp_int_result; ex_fp_store <= c_fp_store;
            ex_fp_load <= c_fp_load; ex_fence_i <= c_fence_i;
            ex_is_double <= c_is_double; ex_fpu_op <= c_fpu_op;
            ex_fp_a <= id_fp_a; ex_fp_b <= id_fp_b; ex_fp_c <= id_fp_c;
            ex_fault <= id_fault; ex_fault_cause <= id_fault_cause;
        end
    end

    // ---------------- EX ----------------
    // Forwarding
    logic [63:0] fwd_a, fwd_b;
    always_comb begin
        fwd_a = ex_rs1_data;
        if (mem_reg_write && mem_valid && mem_rd != 0 && mem_rd == ex_rs1)
            fwd_a = mem_fwd_data;
        else if (wb_reg_write && wb_rd != 0 && wb_rd == ex_rs1)
            fwd_a = wb_data;
        fwd_b = ex_rs2_data;
        if (mem_reg_write && mem_valid && mem_rd != 0 && mem_rd == ex_rs2)
            fwd_b = mem_fwd_data;
        else if (wb_reg_write && wb_rd != 0 && wb_rd == ex_rs2)
            fwd_b = wb_data;
    end

    logic [63:0] alu_a, alu_b, alu_y;
    assign alu_a = ex_use_pc_a ? ex_pc : fwd_a;
    assign alu_b = ex_alu_src_imm ? ex_imm : fwd_b;
    alu alu_i (.op(ex_alu_op), .a(alu_a), .b(alu_b), .y(alu_y));

    // Branch resolution
    logic ex_branch_taken;
    always_comb begin
        unique case (ex_funct3)
            3'b000: ex_branch_taken = (fwd_a == fwd_b);
            3'b001: ex_branch_taken = (fwd_a != fwd_b);
            3'b100: ex_branch_taken = ($signed(fwd_a) < $signed(fwd_b));
            3'b101: ex_branch_taken = ($signed(fwd_a) >= $signed(fwd_b));
            3'b110: ex_branch_taken = (fwd_a < fwd_b);
            3'b111: ex_branch_taken = (fwd_a >= fwd_b);
            default: ex_branch_taken = 1'b0;
        endcase
        if (!ex_branch) ex_branch_taken = 1'b0;
    end
    wire [63:0] ex_branch_target = ex_pc + ex_imm;
    wire [63:0] ex_jump_target = ex_jalr ? ((fwd_a + ex_imm) & ~64'd1)
                                         : (ex_pc + ex_imm);
    wire bp_update = ex_valid && ex_branch && !stall_all && !mem_trap;

    // FPU (combinational)
    wire [2:0] ex_rm = (ex_inst[14:12] == 3'b111) ? frm_r : ex_inst[14:12];
    logic [63:0] fpu_result; logic fpu_is_int, fpu_illegal;
    logic [4:0] fpu_flags;
    wire [63:0] fpu_a = (ex_fpu_op >= 5'd22 && ex_fpu_op <= 5'd25) ||
                        ex_fpu_op == 5'd28 ? fwd_a : ex_fp_a;
    fpu fpu_i (.op(ex_fpu_op), .a(fpu_a), .b(ex_fp_b), .c(ex_fp_c),
        .is_double(ex_is_double), .rm(ex_rm), .result(fpu_result),
        .result_is_int(fpu_is_int), .flags(fpu_flags), .illegal(fpu_illegal));
    assign fence_i = ex_valid && ex_fence_i && !stall_all && !ex_trap;

    // CSR file (M/S/U)
    logic [63:0] csr_rdata;
    wire [11:0] csr_addr = ex_inst[31:20];
    wire [63:0] sstatus_val = csr_mstatus & 64'h8000_0003_000D_E762;
    always_comb begin
        unique case (csr_addr)
            12'h001: csr_rdata = {59'b0, fflags_r |
                                  (wb_fp ? wb_fp_flags : 5'b0)};
            12'h002: csr_rdata = {61'b0, frm_r};
            12'h003: csr_rdata = {56'b0, frm_r, fflags_r |
                                  (wb_fp ? wb_fp_flags : 5'b0)};
            12'h100: csr_rdata = sstatus_val;
            12'h102: csr_rdata = csr_medeleg;
            12'h103: csr_rdata = csr_mideleg;
            12'h104: csr_rdata = csr_mie & csr_mideleg;
            12'h105: csr_rdata = csr_stvec;
            12'h140: csr_rdata = csr_sscratch;
            12'h141: csr_rdata = csr_sepc;
            12'h142: csr_rdata = csr_scause;
            12'h143: csr_rdata = csr_stval;
            12'h144: csr_rdata = mip_val & csr_mideleg;
            12'h106: csr_rdata = csr_scounteren;
            12'h10A: csr_rdata = csr_senvcfg;
            12'h180: csr_rdata = csr_satp;
            12'h300: csr_rdata = csr_mstatus;
            12'h301: csr_rdata = 64'h8000_0000_0014_112D; // RV64IMFDSU
            12'h302: csr_rdata = csr_medeleg;
            12'h303: csr_rdata = csr_mideleg;
            12'h304: csr_rdata = csr_mie;
            12'h305: csr_rdata = csr_mtvec;
            12'h306: csr_rdata = csr_mcounteren;
            12'h30A: csr_rdata = csr_menvcfg;
            12'h340: csr_rdata = csr_mscratch;
            12'h341: csr_rdata = csr_mepc;
            12'h342: csr_rdata = csr_mcause;
            12'h343: csr_rdata = csr_mtval;
            12'h344: csr_rdata = mip_val;
            12'hF14: csr_rdata = 64'b0;
            default: csr_rdata = (csr_addr >= 12'hC00 &&
                                  csr_addr <= 12'hC02) ? cycle_count
                                                       : 64'b0;
        endcase
    end
    wire csr_known = (csr_addr == 12'h001 || csr_addr == 12'h002 ||
        csr_addr == 12'h003 || csr_addr == 12'h100 || csr_addr == 12'h102 ||
        csr_addr == 12'h103 || csr_addr == 12'h104 || csr_addr == 12'h105 ||
        csr_addr == 12'h140 || csr_addr == 12'h141 || csr_addr == 12'h142 ||
        csr_addr == 12'h106 || csr_addr == 12'h10A ||
        csr_addr == 12'h143 || csr_addr == 12'h144 || csr_addr == 12'h180 ||
        csr_addr == 12'h300 || csr_addr == 12'h301 || csr_addr == 12'h302 ||
        csr_addr == 12'h303 || csr_addr == 12'h304 || csr_addr == 12'h305 ||
        csr_addr == 12'h306 || csr_addr == 12'h30A ||
        csr_addr == 12'h340 || csr_addr == 12'h341 || csr_addr == 12'h342 ||
        csr_addr == 12'h320 || csr_addr == 12'h343 ||
        csr_addr == 12'h344 || csr_addr == 12'hF14 ||
        (csr_addr >= 12'h323 && csr_addr <= 12'h33F) ||
        (csr_addr >= 12'hB03 && csr_addr <= 12'hB1F) ||
        (csr_addr >= 12'hC00 && csr_addr <= 12'hC1F));
    wire csr_priv_ok = (csr_addr[9:8] == 2'b00) ||
                       (csr_addr[9:8] == 2'b01 && priv >= 2'd1) ||
                       (csr_addr[9:8] == 2'b11 && priv == 2'd3);
    wire csr_ro = (csr_addr[11:10] == 2'b11);
    wire [63:0] csr_src = ex_funct3[2] ? {59'b0, ex_rs1} : fwd_a;
    logic [63:0] csr_wdata;
    logic csr_write_en;
    always_comb begin
        csr_wdata = csr_rdata; csr_write_en = 1'b0;
        if (ex_csr && ex_valid) begin
            unique case (ex_funct3[1:0])
                2'b01: begin csr_wdata = csr_src; csr_write_en = 1'b1; end
                2'b10: begin
                    csr_wdata = csr_rdata | csr_src;
                    csr_write_en = (ex_rs1 != 5'b0);
                end
                2'b11: begin
                    csr_wdata = csr_rdata & ~csr_src;
                    csr_write_en = (ex_rs1 != 5'b0);
                end
                default: ;
            endcase
        end
    end

    // Trap detection in EX
    wire mem_misaligned = ex_valid && (ex_mem_read || ex_mem_write) &&
        ((ex_funct3[1:0] == 2'b01 && alu_y[0]) ||
         (ex_funct3[1:0] == 2'b10 && alu_y[1:0] != 2'b0) ||
         (ex_funct3[1:0] == 2'b11 && alu_y[2:0] != 3'b0));
    wire fp_disabled = ex_fp && (csr_mstatus[14:13] == 2'b00);
    wire csr_illegal = ex_csr && (!csr_known || !csr_priv_ok ||
                                  (csr_ro && csr_write_en) ||
                                  (csr_addr <= 12'h003 && csr_mstatus[14:13] == 0));
    wire priv_illegal = (ex_mret && priv != 2'd3) ||
                        (ex_sret && priv == 2'd0) ||
                        (ex_inst[31:20] == 12'h105 && ex_inst[6:0] == 7'b1110011 &&
                         ex_funct3 == 0 && priv == 0 && csr_mstatus[21]);
    wire ex_illegal_all = ex_illegal || csr_illegal || priv_illegal ||
                          fp_disabled || (ex_fp && fpu_illegal && !ex_fp_load && !ex_fp_store);
    // Interrupts: pending & enabled, delegation aware.
    wire [63:0] irq_pending = mip_val & csr_mie;
    wire irq_to_s = |(irq_pending & csr_mideleg) &&
                    (priv == 2'd0 || (priv == 2'd1 && csr_mstatus[1]));
    wire irq_to_m = |(irq_pending & ~csr_mideleg) &&
                    (priv != 2'd3 || csr_mstatus[3]);
    wire irq_take = ex_valid && !stall_all && (irq_to_s || irq_to_m) &&
                    !mem_trap;
    function automatic logic [5:0] irq_code(input logic [63:0] p);
        if (p[11]) irq_code = 6'd11; else if (p[3]) irq_code = 6'd3;
        else if (p[7]) irq_code = 6'd7; else if (p[9]) irq_code = 6'd9;
        else if (p[1]) irq_code = 6'd1; else irq_code = 6'd5;
    endfunction
    wire [63:0] irq_cause = {1'b1, 57'b0, irq_code(
        irq_to_s ? (irq_pending & csr_mideleg)
                 : (irq_pending & ~csr_mideleg))};
    wire ex_trap = ex_valid && (ex_ecall || ex_ebreak || ex_illegal_all ||
                                ex_fault || mem_misaligned || irq_take);
    wire [63:0] trap_cause = irq_take ? irq_cause :
                             ex_fault ? ex_fault_cause :
                             ex_illegal_all ? 64'd2 :
                             ex_ebreak ? 64'd3 :
                             mem_misaligned ? (ex_mem_write ? 64'd6 : 64'd4) :
                             (priv == 2'd3 ? 64'd11 :
                              priv == 2'd1 ? 64'd9 : 64'd8);
    wire [63:0] trap_tval = ex_fault ? ex_pc :
                            mem_misaligned ? alu_y :
                            ex_illegal_all ? {32'b0, ex_inst} : 64'b0;
    wire trap_delegate = priv != 2'd3 && !trap_cause[63] &&
                         trap_cause < 64'd16 &&
                         csr_medeleg[trap_cause[3:0]];
    wire trap_to_s = irq_take ? irq_to_s : trap_delegate;
    wire [63:0] trap_vector = trap_to_s ? (csr_stvec & ~64'd3)
                                        : (csr_mtvec & ~64'd3);

    // Redirect logic (MEM trap is older than EX and wins)
    always_comb begin
        ex_redirect = 1'b0; ex_redirect_pc = 64'b0;
        if (mem_trap) begin
            ex_redirect = 1'b1; ex_redirect_pc = mem_trap_vector;
        end else if (ex_valid) begin
            if (ex_trap) begin
                ex_redirect = 1'b1; ex_redirect_pc = trap_vector;
            end else if (ex_mret) begin
                ex_redirect = 1'b1; ex_redirect_pc = csr_mepc;
            end else if (ex_sret) begin
                ex_redirect = 1'b1; ex_redirect_pc = csr_sepc;
            end else if (ex_jump) begin
                ex_redirect = 1'b1; ex_redirect_pc = ex_jump_target;
            end else if (ex_branch) begin
                if (ex_branch_taken &&
                    !(ex_pred_taken && ex_pred_target == ex_branch_target)) begin
                    ex_redirect = 1'b1; ex_redirect_pc = ex_branch_target;
                end else if (!ex_branch_taken && ex_pred_taken) begin
                    ex_redirect = 1'b1; ex_redirect_pc = ex_pc + 64'd4;
                end
            end
        end
    end
    assign flush_id = ex_redirect && !stall_all;

    // Privilege / CSR state updates. MEM trap (older) wins over EX.
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            priv <= 2'd3;
            csr_mstatus <= 64'h0000_0000_0000_2000; // FS=1 (initial)
            csr_medeleg <= 0; csr_mideleg <= 0; csr_mie <= 0;
            csr_mip_sw <= 0; csr_mtvec <= 0; csr_mscratch <= 0;
            csr_mepc <= 0; csr_mcause <= 0; csr_mtval <= 0;
            csr_stvec <= 0; csr_sscratch <= 0; csr_sepc <= 0;
            csr_scause <= 0; csr_stval <= 0; csr_satp <= 0;
            csr_mcounteren <= 0; csr_scounteren <= 0;
            csr_menvcfg <= 0; csr_senvcfg <= 0; csr_mcountinhibit <= 0;
            cycle_count <= 0;
            fflags_r <= 0; frm_r <= 0;
        end else begin
          cycle_count <= cycle_count + 64'd1;
          if (wb_valid && wb_fp && !wb_served) begin
            fflags_r <= fflags_r | wb_fp_flags;
            csr_mstatus[14:13] <= 2'b11;
            csr_mstatus[63] <= 1'b1;
          end
          if (!stall_all) begin
            if (mem_trap) begin
                if (mem_trap_to_s) begin
                    csr_sepc <= mem_pc; csr_scause <= mem_trap_cause;
                    csr_stval <= mem_alu_y;
                    csr_mstatus[5] <= csr_mstatus[1];       // SPIE=SIE
                    csr_mstatus[1] <= 1'b0;                 // SIE=0
                    csr_mstatus[8] <= (priv == 2'd1);       // SPP
                    priv <= 2'd1;
                end else begin
                    csr_mepc <= mem_pc; csr_mcause <= mem_trap_cause;
                    csr_mtval <= mem_alu_y;
                    csr_mstatus[7] <= csr_mstatus[3];       // MPIE=MIE
                    csr_mstatus[3] <= 1'b0;
                    csr_mstatus[12:11] <= priv;             // MPP
                    priv <= 2'd3;
                end
            end else if (ex_trap) begin
                if (trap_to_s) begin
                    csr_sepc <= ex_pc; csr_scause <= trap_cause;
                    csr_stval <= trap_tval;
                    csr_mstatus[5] <= csr_mstatus[1];
                    csr_mstatus[1] <= 1'b0;
                    csr_mstatus[8] <= (priv == 2'd1);
                    priv <= 2'd1;
                end else begin
                    csr_mepc <= ex_pc; csr_mcause <= trap_cause;
                    csr_mtval <= trap_tval;
                    csr_mstatus[7] <= csr_mstatus[3];
                    csr_mstatus[3] <= 1'b0;
                    csr_mstatus[12:11] <= priv;
                    priv <= 2'd3;
                end
            end else if (ex_valid && ex_mret) begin
                priv <= csr_mstatus[12:11];
                csr_mstatus[3] <= csr_mstatus[7];
                csr_mstatus[7] <= 1'b1;
                csr_mstatus[12:11] <= 2'b00;
                if (csr_mstatus[12:11] != 2'd3) csr_mstatus[17] <= 1'b0;
            end else if (ex_valid && ex_sret) begin
                priv <= csr_mstatus[8] ? 2'd1 : 2'd0;
                csr_mstatus[1] <= csr_mstatus[5];
                csr_mstatus[5] <= 1'b1;
                csr_mstatus[8] <= 1'b0;
            end else if (csr_write_en && ex_valid) begin
                unique case (csr_addr)
                    12'h001: fflags_r <= csr_wdata[4:0];
                    12'h002: frm_r <= csr_wdata[2:0];
                    12'h003: begin
                        fflags_r <= csr_wdata[4:0];
                        frm_r <= csr_wdata[7:5];
                    end
                    12'h100: csr_mstatus <= (csr_mstatus &
                        ~64'h8000_0003_000D_E762) |
                        (csr_wdata & 64'h8000_0003_000D_E762);
                    12'h102, 12'h302: csr_medeleg <= csr_wdata & 64'hB3FF;
                    12'h103, 12'h303: csr_mideleg <= csr_wdata & 64'h222;
                    12'h104: csr_mie <= (csr_mie & ~csr_mideleg) |
                                        (csr_wdata & csr_mideleg);
                    12'h105: csr_stvec <= csr_wdata;
                    12'h106: csr_scounteren <= csr_wdata & 64'hFFFF_FFFF;
                    12'h10A: csr_senvcfg <= csr_wdata & 64'hF0;
                    12'h140: csr_sscratch <= csr_wdata;
                    12'h141: csr_sepc <= csr_wdata & ~64'd1;
                    12'h142: csr_scause <= csr_wdata;
                    12'h143: csr_stval <= csr_wdata;
                    12'h144: csr_mip_sw <= (csr_mip_sw & ~64'h2) |
                                           (csr_wdata & 64'h2);
                    12'h180: if (csr_wdata[63:60] == 4'd0 ||
                                 csr_wdata[63:60] == 4'd8)
                                 csr_satp <= csr_wdata;
                    12'h300: csr_mstatus <= csr_wdata;
                    12'h304: csr_mie <= csr_wdata & 64'hAAA;
                    12'h305: csr_mtvec <= csr_wdata;
                    12'h306: csr_mcounteren <= csr_wdata & 64'hFFFF_FFFF;
                    12'h30A: csr_menvcfg <= csr_wdata & 64'hF0;
                    12'h320: csr_mcountinhibit <= csr_wdata;
                    12'h340: csr_mscratch <= csr_wdata;
                    12'h341: csr_mepc <= csr_wdata & ~64'd1;
                    12'h342: csr_mcause <= csr_wdata;
                    12'h343: csr_mtval <= csr_wdata;
                    12'h344: csr_mip_sw <= csr_wdata & 64'h222;
                    default: ;
                endcase
                if (csr_addr <= 12'h003) csr_mstatus[14:13] <= 2'b11;
            end
          end
        end
    end

    // EX/MEM
    logic [63:0] mem_pc, mem_alu_y, mem_store_data, mem_csr_rdata;
    logic [4:0]  mem_rd;
    logic [2:0]  mem_funct3;
    logic [1:0]  mem_wb_sel;
    logic mem_valid, mem_reg_write, mem_mem_read, mem_mem_write, mem_csr;
    logic mem_ebreak, mem_fp, mem_fp_write, mem_fp_load, mem_is_double;
    logic [63:0] mem_fp_result, mem_seq;
    logic [4:0] mem_fp_flags;

    always_ff @(posedge clk) begin
        if (stall_all) begin
            // freeze EX/MEM
        end else if (!rst_n || ex_trap || mem_trap) begin
            mem_valid <= 1'b0; mem_reg_write <= 1'b0; mem_mem_read <= 1'b0;
            mem_mem_write <= 1'b0; mem_ebreak <= 1'b0; mem_csr <= 1'b0;
            mem_fp <= 1'b0; mem_fp_write <= 1'b0; mem_fp_load <= 1'b0;
            if (!rst_n) mem_seq <= 64'b0;
            else mem_seq <= mem_seq + 64'd1;
        end else begin
            mem_pc <= ex_pc; mem_alu_y <= alu_y;
            mem_store_data <= ex_fp_store ? ex_fp_b : fwd_b;
            mem_csr_rdata <= csr_rdata; mem_rd <= ex_rd;
            mem_funct3 <= ex_funct3; mem_wb_sel <= ex_wb_sel;
            mem_valid <= ex_valid; mem_reg_write <= ex_reg_write;
            mem_mem_read <= ex_mem_read; mem_mem_write <= ex_mem_write;
            mem_csr <= ex_csr; mem_ebreak <= ex_ebreak;
            mem_fp <= ex_fp; mem_fp_write <= ex_fp_write;
            mem_fp_load <= ex_fp_load; mem_is_double <= ex_is_double;
            mem_fp_result <= fpu_result;
            mem_fp_flags <= (ex_fp_load || ex_fp_store) ? 5'b0 : fpu_flags;
            mem_seq <= mem_seq + 64'd1;
        end
    end

    // ---------------- MEM ----------------
    wire translate_d = (priv != 2'd3) && satp_sv39 &&
                       (mem_mem_read || mem_mem_write);
    logic [63:0] data_pa; logic data_fault_mmu;
    mmu mmu_d (.va(mem_alu_y), .satp(csr_satp), .priv(priv),
        .is_store(mem_mem_write), .is_fetch(1'b0),
        .sum(csr_mstatus[18]), .mxr(csr_mstatus[19]),
        .pte1(pte_d1), .pte2(pte_d2), .pte3(pte_d3),
        .ptw_addr1(ptw_d_addr1), .ptw_addr2(ptw_d_addr2),
        .ptw_addr3(ptw_d_addr3), .pa(data_pa), .fault(data_fault_mmu));
    assign dmem_addr = translate_d ? data_pa : mem_alu_y;
    assign dmem_req = mem_valid && (mem_mem_read || mem_mem_write);
    assign dmem_we = mem_mem_write;
    assign dmem_req_id = mem_seq;
    wire mem_page_fault = mem_valid && translate_d && data_fault_mmu;
    wire mem_access_fault = mem_valid && dmem_access_fault &&
                            (mem_mem_read || mem_mem_write);
    wire mem_trap = (mem_page_fault || mem_access_fault) && !stall_all;
    wire [63:0] mem_trap_cause = mem_page_fault ?
        (mem_mem_write ? 64'd15 : 64'd13) :
        (mem_mem_write ? 64'd7 : 64'd5);
    wire mem_trap_delegate = priv != 2'd3 &&
        csr_medeleg[mem_trap_cause[3:0]];
    wire mem_trap_to_s = mem_trap_delegate;
    wire [63:0] mem_trap_vector = mem_trap_to_s ? (csr_stvec & ~64'd3)
                                                : (csr_mtvec & ~64'd3);
    always_comb begin
        dmem_wdata = mem_store_data << (mem_alu_y[2:0] * 8);
        dmem_wstrb = 8'b0;
        if (mem_valid && mem_mem_write && !mem_trap) begin
            unique case (mem_funct3[1:0])
                2'b00: dmem_wstrb = 8'b0000_0001 << mem_alu_y[2:0];
                2'b01: dmem_wstrb = 8'b0000_0011 << mem_alu_y[2:0];
                2'b10: dmem_wstrb = 8'b0000_1111 << mem_alu_y[2:0];
                2'b11: dmem_wstrb = 8'b1111_1111;
            endcase
        end
    end

    logic [63:0] load_data;
    always_comb begin
        logic [63:0] shifted;
        shifted = dmem_rdata >> (mem_alu_y[2:0] * 8);
        unique case (mem_funct3)
            3'b000: load_data = {{56{shifted[7]}}, shifted[7:0]};
            3'b001: load_data = {{48{shifted[15]}}, shifted[15:0]};
            3'b010: load_data = {{32{shifted[31]}}, shifted[31:0]};
            3'b011: load_data = shifted;
            3'b100: load_data = {56'b0, shifted[7:0]};
            3'b101: load_data = {48'b0, shifted[15:0]};
            3'b110: load_data = {32'b0, shifted[31:0]};
            default: load_data = shifted;
        endcase
    end

    // Forwarding value from MEM (loads forward their loaded data; a dependent
    // instruction reaches EX only after the load-use stall, when the load is
    // in MEM, so this is correct).
    wire [63:0] mem_fwd_data = mem_csr ? mem_csr_rdata :
                               (mem_fp && !mem_fp_load && !mem_fp_write) ?
                                   mem_fp_result :
                               (mem_wb_sel == 2'd1) ? load_data :
                               (mem_wb_sel == 2'd2) ? (mem_pc + 64'd4) :
                               mem_alu_y;
    wire [63:0] mem_fp_fwd = mem_fp_load ?
        (mem_is_double ? load_data
                       : {32'hFFFF_FFFF, load_data[31:0]}) : mem_fp_result;

    // MEM/WB
    logic [63:0] wb_data, wb_fp_data;
    logic [4:0]  wb_rd, wb_fp_flags;
    logic wb_reg_write, wb_valid, wb_ebreak, wb_fp, wb_fp_write, wb_served;
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            wb_reg_write <= 1'b0; wb_valid <= 1'b0; wb_ebreak <= 1'b0;
            wb_fp <= 1'b0; wb_fp_write <= 1'b0; wb_served <= 1'b0;
            halted <= 1'b0; dbg_retired <= 64'b0;
        end else if (stall_all) begin
            wb_served <= 1'b1;   // freeze MEM/WB; writes happen once
        end else begin
            wb_served <= 1'b0;
            wb_data <= mem_fwd_data; wb_rd <= mem_rd;
            wb_reg_write <= mem_reg_write && mem_valid && !mem_trap;
            wb_valid <= mem_valid && !mem_trap;
            wb_ebreak <= mem_ebreak && mem_valid && !mem_trap;
            wb_fp <= mem_fp && mem_valid && !mem_trap;
            wb_fp_write <= mem_fp_write && mem_valid && !mem_trap;
            wb_fp_data <= mem_fp_fwd;
            wb_fp_flags <= mem_fp_load ? 5'b0 : mem_fp_flags;
            if (mem_valid && !mem_trap) dbg_retired <= dbg_retired + 64'd1;
            if (mem_ebreak && mem_valid && !mem_trap) halted <= 1'b1;
        end
    end
endmodule
