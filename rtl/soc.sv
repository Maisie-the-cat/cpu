// SPDX-License-Identifier: GPL-3.0-only
// SoC: RV64IMFD core (M/S/U, Sv39) + 128 KiB cache (64 KiB I + 64 KiB D,
// 4-way, 64 B lines, write-through) + 8 MiB on-chip RAM + GPU + INT8 and
// FP64 systolic AI accelerators + CLINT-style timer/software interrupts.
//   0x0000_0000  RAM 8 MiB (instructions and data, cached)
//   0x0200_0000  CLINT: +0 msip, +0x4000 mtimecmp, +0xBFF8 mtime,
//                +0xC000 meip, +0xC008 seip (software-set external IRQs)
//   0x4000_0000  GPU registers
//   0x4001_0000  AI INT8: +0 row, +8 weights, +0x10 activations,
//                +0x18 status, +0x20.. results (see README)
//   0x4002_0000  AI FP64: +0 w_row, +8 w_col, +0x10 w_data (loads element),
//                +0x18..+0x50 x[0..7], +0x58 start, +0x60 status,
//                +0x68..+0xA0 y[0..7]
//   0x8000_0000  test exit port
// Cache misses stall the whole pipeline; MMIO bypasses the D-cache.
// Page-table walks use combinational RAM read ports (no TLB).
`timescale 1ns/1ps
module soc #(
    parameter int RAM_WORDS = 1048576,  // 8 MiB of 64-bit words
    parameter int CACHE_SETS = 256      // x4 ways x64 B = 64 KiB per cache
) (
    input  logic        clk,
    input  logic        rst_n,
    output logic        exit_valid,
    output logic [63:0] exit_code,
    output logic [63:0] dbg_cycles,
    output logic [63:0] dbg_retired
);
    logic [63:0] ram [RAM_WORDS];

    logic [63:0] imem_addr, dmem_addr, dmem_wdata, dmem_rdata;
    logic [7:0]  dmem_wstrb;
    logic [31:0] imem_data;
    logic halted, fence_i, dmem_req, dmem_we;
    logic [63:0] dbg_pc, dmem_req_id;
    logic [63:0] ptw_i1, ptw_i2, ptw_i3, ptw_d1, ptw_d2, ptw_d3;

    function automatic logic [63:0] ram_read(input logic [63:0] a);
        ram_read = (a < 64'h80_0000) ? ram[a[22:3]] : 64'b0;
    endfunction

    // CLINT
    logic [63:0] mtime, mtimecmp;
    logic msip, meip, seip;
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            mtime <= 0; mtimecmp <= 64'hFFFF_FFFF_FFFF_FFFF; msip <= 0;
            meip <= 0; seip <= 0;
        end else begin
            mtime <= mtime + 64'd1;
            if (clint_sel && |dmem_wstrb && !stall_all) begin
                if (dmem_addr[15:0] == 16'h0000) msip <= dmem_wdata[0];
                if (dmem_addr[15:0] == 16'h4000) mtimecmp <= dmem_wdata;
                if (dmem_addr[15:0] == 16'hBFF8) mtime <= dmem_wdata;
                if (dmem_addr[15:0] == 16'hC000) meip <= dmem_wdata[0];
                if (dmem_addr[15:0] == 16'hC008) seip <= dmem_wdata[0];
            end
        end
    end
    wire clint_sel = (dmem_addr[63:16] == 48'h0200);
    wire gpu_sel   = (dmem_addr[63:16] == 48'h4000);
    wire ai_sel    = (dmem_addr[63:16] == 48'h4001);
    wire ai64_sel  = (dmem_addr[63:16] == 48'h4002);
    wire exit_sel  = (dmem_addr[31:0] == 32'h8000_0000);
    wire ram_sel   = (dmem_addr < 64'h80_0000);
    wire mmio_sel  = clint_sel || gpu_sel || ai_sel || ai64_sel || exit_sel;

    // Caches
    wire i_req = (imem_addr < 64'h80_0000);
    logic i_hit, i_miss, d_hit, d_miss;
    logic [63:0] i_rdata, d_rdata;
    logic i_mem_req, i_mem_we, d_mem_req, d_mem_we;
    logic [63:0] i_mem_addr, i_mem_wdata, d_mem_addr, d_mem_wdata;
    logic [7:0] i_mem_wstrb, d_mem_wstrb;
    wire d_cache_req = dmem_req && ram_sel;
    // D-cache refill/write-through has priority on the RAM port.
    wire d_grant = d_mem_req;
    wire i_grant = i_mem_req && !d_mem_req;
    wire [63:0] cache_mem_rdata = ram_read(d_grant ? d_mem_addr : i_mem_addr);

    cache #(.SETS(CACHE_SETS), .WAYS(4)) icache (
        .clk(clk), .rst_n(rst_n), .cpu_req(i_req), .cpu_we(1'b0),
        .cpu_addr(imem_addr), .cpu_wdata(64'b0), .cpu_wstrb(8'b0),
        .cpu_req_id(imem_addr), .hit(i_hit), .miss(i_miss),
        .cpu_rdata(i_rdata), .mem_req(i_mem_req), .mem_we(i_mem_we),
        .mem_addr(i_mem_addr), .mem_wdata(i_mem_wdata),
        .mem_wstrb(i_mem_wstrb), .mem_ready(i_grant),
        .mem_rdata(cache_mem_rdata),
        .invalidate_en(d_cache_req && dmem_we && !stall_all),
        .invalidate_addr(dmem_addr), .flush(fence_i));
    cache #(.SETS(CACHE_SETS), .WAYS(4)) dcache (
        .clk(clk), .rst_n(rst_n), .cpu_req(d_cache_req), .cpu_we(dmem_we),
        .cpu_addr(dmem_addr), .cpu_wdata(dmem_wdata),
        .cpu_wstrb(dmem_wstrb), .cpu_req_id(dmem_req_id),
        .hit(d_hit), .miss(d_miss), .cpu_rdata(d_rdata),
        .mem_req(d_mem_req), .mem_we(d_mem_we), .mem_addr(d_mem_addr),
        .mem_wdata(d_mem_wdata), .mem_wstrb(d_mem_wstrb),
        .mem_ready(d_grant), .mem_rdata(cache_mem_rdata),
        .invalidate_en(1'b0), .invalidate_addr(64'b0), .flush(1'b0));

    wire stall_all = i_miss || d_miss;
    assign imem_data = imem_addr[2] ? i_rdata[63:32] : i_rdata[31:0];

    core core_i (
        .clk(clk), .rst_n(rst_n), .stall_all(stall_all),
        .imem_addr(imem_addr), .imem_data(imem_data),
        .imem_access_fault(!i_req),
        .dmem_addr(dmem_addr), .dmem_wdata(dmem_wdata),
        .dmem_wstrb(dmem_wstrb), .dmem_rdata(dmem_rdata),
        .dmem_access_fault(dmem_req && !ram_sel && !mmio_sel),
        .dmem_req(dmem_req), .dmem_we(dmem_we), .dmem_req_id(dmem_req_id),
        .fence_i(fence_i),
        .irq_m_soft(msip), .irq_m_timer(mtime >= mtimecmp),
        .irq_m_ext(meip), .irq_s_ext(seip),
        .ptw_i_addr1(ptw_i1), .ptw_i_addr2(ptw_i2), .ptw_i_addr3(ptw_i3),
        .pte_i1(ram_read(ptw_i1)), .pte_i2(ram_read(ptw_i2)),
        .pte_i3(ram_read(ptw_i3)),
        .ptw_d_addr1(ptw_d1), .ptw_d_addr2(ptw_d2), .ptw_d_addr3(ptw_d3),
        .pte_d1(ram_read(ptw_d1)), .pte_d2(ram_read(ptw_d2)),
        .pte_d3(ram_read(ptw_d3)),
        .halted(halted), .dbg_pc(dbg_pc),
        .dbg_cycles(dbg_cycles), .dbg_retired(dbg_retired)
    );

    // RAM write port: D-cache write-through only (MMIO handled below).
    integer i;
    always_ff @(posedge clk) begin
        if (d_mem_req && d_mem_we && d_grant &&
            d_mem_addr < 64'h80_0000) begin
            for (i = 0; i < 8; i = i + 1)
                if (d_mem_wstrb[i])
                    ram[d_mem_addr[22:3]][i*8 +: 8] <= d_mem_wdata[i*8 +: 8];
        end
    end

    // GPU
    logic [31:0] gpu_rdata;
    logic gpu_busy;
    gpu gpu_i (
        .clk(clk), .rst_n(rst_n),
        .reg_we(gpu_sel && |dmem_wstrb && !stall_all),
        .reg_addr(dmem_addr[14:3]), .reg_wdata(dmem_wdata[31:0]),
        .reg_rdata(gpu_rdata), .busy(gpu_busy)
    );

    // AI INT8
    logic ai_w_load, ai_in_valid, ai_out_valid;
    logic [2:0] ai_w_row;
    logic [63:0] ai_w_data, ai_a_in, ai_macs;
    logic [255:0] ai_y;
    systolic_array ai_i (
        .clk(clk), .rst_n(rst_n), .w_load(ai_w_load), .w_row(ai_w_row),
        .w_data(ai_w_data), .in_valid(ai_in_valid), .a_in(ai_a_in),
        .out_valid(ai_out_valid), .y_out(ai_y), .mac_count(ai_macs)
    );
    logic ai_busy, ai_done;
    logic [3:0] ai_cycle;
    logic signed [7:0] ai_x [8];
    logic signed [31:0] ai_result [8];

    // AI FP64
    logic ai64_w_load, ai64_in_valid, ai64_out_valid;
    logic [2:0] ai64_w_row, ai64_w_col;
    logic [63:0] ai64_w_data, ai64_macs;
    logic [511:0] ai64_a_in, ai64_y;
    systolic_fp64 ai64_i (
        .clk(clk), .rst_n(rst_n), .w_load(ai64_w_load),
        .w_row(ai64_w_row), .w_col(ai64_w_col), .w_data(ai64_w_data),
        .in_valid(ai64_in_valid), .a_in(ai64_a_in),
        .out_valid(ai64_out_valid), .y_out(ai64_y),
        .mac_count(ai64_macs)
    );
    logic ai64_busy, ai64_done;
    logic [3:0] ai64_cycle;
    logic [63:0] ai64_x [8];
    logic [63:0] ai64_result [8];

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            ai_w_load <= 0; ai_in_valid <= 0; ai_busy <= 0; ai_done <= 0;
            ai_cycle <= 0; ai64_w_load <= 0; ai64_in_valid <= 0;
            ai64_busy <= 0; ai64_done <= 0; ai64_cycle <= 0;
            exit_valid <= 0; exit_code <= 0;
        end else begin
            ai_w_load <= 1'b0; ai64_w_load <= 1'b0;
            ai_in_valid <= ai_busy && (ai_cycle < 4'd8);
            for (i = 0; i < 8; i = i + 1)
                ai_a_in[i*8 +: 8] <= (ai_busy && ai_cycle == i[3:0]) ?
                                     ai_x[i] : 8'sb0;
            if (ai_busy) begin
                ai_cycle <= ai_cycle + 4'd1;
                if (ai_out_valid) begin
                    for (i = 0; i < 8; i = i + 1)
                        ai_result[i] <= ai_y[i*32 +: 32];
                    ai_busy <= 1'b0; ai_done <= 1'b1;
                end
            end
            ai64_in_valid <= ai64_busy && (ai64_cycle < 4'd8);
            for (i = 0; i < 8; i = i + 1)
                ai64_a_in[i*64 +: 64] <=
                    (ai64_busy && ai64_cycle == i[3:0]) ? ai64_x[i] : 64'b0;
            if (ai64_busy) begin
                ai64_cycle <= ai64_cycle + 4'd1;
                if (ai64_out_valid) begin
                    for (i = 0; i < 8; i = i + 1)
                        ai64_result[i] <= ai64_y[i*64 +: 64];
                    ai64_busy <= 1'b0; ai64_done <= 1'b1;
                end
            end
            if (!stall_all && |dmem_wstrb) begin
                if (ai_sel) begin
                    unique case (dmem_addr[7:3])
                        5'h00: ai_w_row <= dmem_wdata[2:0];
                        5'h01: begin ai_w_load <= 1'b1; ai_w_data <= dmem_wdata; end
                        5'h02: begin
                            for (i = 0; i < 8; i = i + 1)
                                ai_x[i] <= dmem_wdata[i*8 +: 8];
                            ai_busy <= 1'b1; ai_done <= 1'b0; ai_cycle <= 0;
                        end
                        default: ;
                    endcase
                end
                if (ai64_sel) begin
                    unique case (dmem_addr[7:3])
                        5'h00: ai64_w_row <= dmem_wdata[2:0];
                        5'h01: ai64_w_col <= dmem_wdata[2:0];
                        5'h02: begin
                            ai64_w_load <= 1'b1; ai64_w_data <= dmem_wdata;
                        end
                        5'h03,5'h04,5'h05,5'h06,5'h07,5'h08,5'h09,5'h0A:
                            ai64_x[dmem_addr[5:3] - 3'd3] <= dmem_wdata;
                        5'h0B: begin
                            ai64_busy <= 1'b1; ai64_done <= 1'b0;
                            ai64_cycle <= 0;
                        end
                        default: ;
                    endcase
                end
                if (exit_sel) begin
                    exit_valid <= 1'b1; exit_code <= dmem_wdata;
                end
            end
            if (!stall_all && !(|dmem_wstrb)) begin
                if (ai_sel && dmem_addr[7:3] == 5'h03 && ai_done)
                    ai_done <= 1'b0;
                if (ai64_sel && dmem_addr[7:3] == 5'h0C && ai64_done)
                    ai64_done <= 1'b0;
            end
        end
    end

    always_comb begin
        if (ram_sel) dmem_rdata = d_rdata;
        else if (gpu_sel) dmem_rdata = {32'b0, gpu_rdata};
        else if (clint_sel) begin
            unique case (dmem_addr[15:0])
                16'h0000: dmem_rdata = {63'b0, msip};
                16'h4000: dmem_rdata = mtimecmp;
                16'hBFF8: dmem_rdata = mtime;
                16'hC000: dmem_rdata = {63'b0, meip};
                16'hC008: dmem_rdata = {63'b0, seip};
                default: dmem_rdata = 64'b0;
            endcase
        end else if (ai_sel) begin
            unique case (dmem_addr[7:3])
                5'h03: dmem_rdata = {62'b0, ai_done, ai_busy};
                5'h04,5'h05,5'h06,5'h07,5'h08,5'h09,5'h0A,5'h0B:
                    dmem_rdata = {{32{ai_result[dmem_addr[5:3]-3'd4][31]}},
                                  ai_result[dmem_addr[5:3]-3'd4]};
                default: dmem_rdata = 64'b0;
            endcase
        end else if (ai64_sel) begin
            unique case (dmem_addr[7:3])
                5'h0C: dmem_rdata = {62'b0, ai64_done, ai64_busy};
                5'h0D,5'h0E,5'h0F,5'h10,5'h11,5'h12,5'h13,5'h14:
                    dmem_rdata = ai64_result[dmem_addr[7:3]-5'd13];
                default: dmem_rdata = 64'b0;
            endcase
        end else dmem_rdata = 64'b0;
    end
endmodule
