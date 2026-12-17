// SPDX-License-Identifier: GPL-3.0-only
// 5-stage in-order RISC-V core: IF ID EX MEM WB.
// ISA implemented and tested: RV64I + M + Zicsr subset (machine CSRs),
// ecall/ebreak/mret, fence as NOP. NOT implemented: C, F, D, A, supervisor/
// user modes, MMU/virtual memory, interrupts (see README). This is therefore
// an RV64IM core, not a full RV64GC implementation.
// Memory ports are combinational-read (on-chip RAM style); stores commit in
// MEM. Forwarding EX<-MEM and EX<-WB, load-use stall, branch prediction with
// EX resolution and flush on mispredict.
`timescale 1ns/1ps
module core #(
    parameter logic [63:0] RESET_PC = 64'h0
) (
    input  logic        clk,
    input  logic        rst_n,
    output logic [63:0] imem_addr,
    input  logic [31:0] imem_data,
    output logic [63:0] dmem_addr,
    output logic [63:0] dmem_wdata,
    output logic [7:0]  dmem_wstrb,
    input  logic [63:0] dmem_rdata,
    output logic        halted,        // ebreak retired (testbench convention)
    output logic [63:0] dbg_pc,
    output logic [63:0] dbg_cycles,
    output logic [63:0] dbg_retired
);
    // ---------------- IF ----------------
    logic [63:0] pc;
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
    assign imem_addr = pc;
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
    logic        id_valid, id_pred_taken;
    logic [63:0] id_pred_target;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            pc <= RESET_PC; id_valid <= 1'b0; id_inst <= 32'h0000_0013;
            dbg_cycles <= 64'b0;
        end else begin
            dbg_cycles <= dbg_cycles + 64'd1;
            pc <= pc_next;
            if (flush_id) begin
                id_valid <= 1'b0; id_inst <= 32'h0000_0013;
            end else if (!stall) begin
                id_pc <= pc; id_inst <= imem_data; id_valid <= 1'b1;
                id_pred_taken <= pred_taken; id_pred_target <= pred_target;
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
            7'b0001111: begin // FENCE / FENCE.I: NOP in this core
                if (funct3 > 3'b001) c_illegal = 1;
            end
            7'b1110011: begin // SYSTEM
                if (funct3 == 3'b000) begin
                    unique case (id_inst[31:20])
                        12'h000: c_ecall = 1;
                        12'h001: c_ebreak = 1;
                        12'h302: c_mret = 1;
                        default: c_illegal = 1;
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
            c_ebreak = 0; c_mret = 0;
        end
    end

    logic [63:0] rf_rdata1, rf_rdata2;
    regfile rf (
        .clk(clk), .we(wb_reg_write), .waddr(wb_rd), .wdata(wb_data),
        .raddr1(rs1), .raddr2(rs2), .rdata1(rf_rdata1), .rdata2(rf_rdata2)
    );

    // Load-use hazard: EX holds a load whose rd is read in ID.
    wire id_uses_rs1 = !(opcode == 7'b0110111 || opcode == 7'b0010111 || opcode == 7'b1101111);
    wire id_uses_rs2 = (opcode == 7'b1100011 || opcode == 7'b0100011 ||
                 opcode == 7'b0110011 || opcode == 7'b0111011);
    assign stall = ex_mem_read && ex_valid && ex_rd != 5'b0 &&
                   ((id_uses_rs1 && ex_rd == rs1) ||
                    (id_uses_rs2 && ex_rd == rs2));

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

    always_ff @(posedge clk) begin
        if (!rst_n || flush_id || stall) begin
            ex_valid <= 1'b0; ex_reg_write <= 1'b0; ex_mem_read <= 1'b0;
            ex_mem_write <= 1'b0; ex_branch <= 1'b0; ex_jump <= 1'b0;
            ex_illegal <= 1'b0; ex_csr <= 1'b0; ex_ecall <= 1'b0;
            ex_ebreak <= 1'b0; ex_mret <= 1'b0;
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
    wire bp_update = ex_valid && ex_branch;

    // CSR file (machine mode subset)
    logic [63:0] csr_mstatus, csr_mtvec, csr_mepc, csr_mcause, csr_mscratch;
    logic [63:0] csr_rdata;
    wire [11:0] csr_addr = ex_inst[31:20];
    always_comb begin
        unique case (csr_addr)
            12'h300: csr_rdata = csr_mstatus;
            12'h305: csr_rdata = csr_mtvec;
            12'h340: csr_rdata = csr_mscratch;
            12'h341: csr_rdata = csr_mepc;
            12'h342: csr_rdata = csr_mcause;
            12'hF14: csr_rdata = 64'b0;               // mhartid
            12'h301: csr_rdata = 64'h8000_0000_0014_1100; // misa: RV64 IM
            default: csr_rdata = 64'b0;
        endcase
    end
    wire csr_known = (csr_addr == 12'h300 || csr_addr == 12'h305 || csr_addr == 12'h340 ||
                 csr_addr == 12'h341 || csr_addr == 12'h342 || csr_addr == 12'hF14 ||
                 csr_addr == 12'h301);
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
    wire ex_trap = ex_valid && (ex_ecall || ex_ebreak || ex_illegal ||
                                (ex_csr && !csr_known) || mem_misaligned);
    wire [63:0] trap_cause = ex_illegal || (ex_csr && !csr_known) ? 64'd2 :
                             ex_ebreak ? 64'd3 :
                             mem_misaligned ? (ex_mem_write ? 64'd6 : 64'd4) :
                             64'd11;  // ecall from M-mode

    // Redirect logic
    always_comb begin
        ex_redirect = 1'b0; ex_redirect_pc = 64'b0;
        if (ex_valid) begin
            if (ex_trap) begin
                ex_redirect = 1'b1; ex_redirect_pc = csr_mtvec & ~64'd3;
            end else if (ex_mret) begin
                ex_redirect = 1'b1; ex_redirect_pc = csr_mepc;
            end else if (ex_jump) begin
                // Jumps were not predicted in this revision.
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
    assign flush_id = ex_redirect;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            csr_mstatus <= 64'b0; csr_mtvec <= 64'b0; csr_mepc <= 64'b0;
            csr_mcause <= 64'b0; csr_mscratch <= 64'b0;
        end else if (ex_trap) begin
            csr_mepc <= ex_pc; csr_mcause <= trap_cause;
        end else if (csr_write_en) begin
            unique case (csr_addr)
                12'h300: csr_mstatus <= csr_wdata;
                12'h305: csr_mtvec <= csr_wdata;
                12'h340: csr_mscratch <= csr_wdata;
                12'h341: csr_mepc <= csr_wdata;
                12'h342: csr_mcause <= csr_wdata;
                default: ;
            endcase
        end
    end

    // EX/MEM
    logic [63:0] mem_pc, mem_alu_y, mem_store_data, mem_csr_rdata;
    logic [4:0]  mem_rd;
    logic [2:0]  mem_funct3;
    logic [1:0]  mem_wb_sel;
    logic mem_valid, mem_reg_write, mem_mem_read, mem_mem_write, mem_csr;
    logic mem_ebreak;

    always_ff @(posedge clk) begin
        if (!rst_n || ex_trap) begin
            mem_valid <= 1'b0; mem_reg_write <= 1'b0; mem_mem_read <= 1'b0;
            mem_mem_write <= 1'b0; mem_ebreak <= 1'b0; mem_csr <= 1'b0;
        end else begin
            mem_pc <= ex_pc; mem_alu_y <= alu_y; mem_store_data <= fwd_b;
            mem_csr_rdata <= csr_rdata; mem_rd <= ex_rd;
            mem_funct3 <= ex_funct3; mem_wb_sel <= ex_wb_sel;
            mem_valid <= ex_valid; mem_reg_write <= ex_reg_write;
            mem_mem_read <= ex_mem_read; mem_mem_write <= ex_mem_write;
            mem_csr <= ex_csr; mem_ebreak <= ex_ebreak;
        end
    end

    // ---------------- MEM ----------------
    assign dmem_addr = mem_alu_y;
    always_comb begin
        dmem_wdata = mem_store_data << (mem_alu_y[2:0] * 8);
        dmem_wstrb = 8'b0;
        if (mem_valid && mem_mem_write) begin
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
                               (mem_wb_sel == 2'd1) ? load_data :
                               (mem_wb_sel == 2'd2) ? (mem_pc + 64'd4) :
                               mem_alu_y;

    // MEM/WB
    logic [63:0] wb_data;
    logic [4:0]  wb_rd;
    logic wb_reg_write, wb_valid, wb_ebreak;
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            wb_reg_write <= 1'b0; wb_valid <= 1'b0; wb_ebreak <= 1'b0;
            halted <= 1'b0; dbg_retired <= 64'b0;
        end else begin
            wb_data <= mem_fwd_data; wb_rd <= mem_rd;
            wb_reg_write <= mem_reg_write && mem_valid;
            wb_valid <= mem_valid; wb_ebreak <= mem_ebreak && mem_valid;
            if (mem_valid) dbg_retired <= dbg_retired + 64'd1;
            if (mem_ebreak && mem_valid) halted <= 1'b1;
        end
    end
endmodule
