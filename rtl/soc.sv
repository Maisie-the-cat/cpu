// SPDX-License-Identifier: GPL-3.0-only
// SoC: core + 256 KiB on-chip RAM + GPU + systolic AI accelerator, MMIO.
//   0x0000_0000  RAM (instructions and data)
//   0x4000_0000  GPU registers, one 64-bit slot per GPU register index
//   0x4001_0000  AI accelerator:
//                  +0x00  weight row select: bits[2:0] = row
//                  +0x08  weight row write: 8xINT8 lanes, loads selected row
//                  +0x10  activation vector write: 8xINT8, starts compute
//                  +0x18  status: bit0 busy, bit1 done (read; done clears)
//                  +0x20..+0x58  y[0..7] INT32 results, sign-extended
//   0x8000_0000  test exit port: write value, testbench observes exit_code
// The AI MMIO path processes one vector at a time (skew/deskew in hardware);
// the array itself accepts one vector per cycle when driven directly.
`timescale 1ns/1ps
module soc (
    input  logic        clk,
    input  logic        rst_n,
    output logic        exit_valid,
    output logic [63:0] exit_code,
    output logic [63:0] dbg_cycles,
    output logic [63:0] dbg_retired
);
    localparam int RAM_WORDS = 32768;  // 256 KiB of 64-bit words
    logic [63:0] ram [RAM_WORDS];

    logic [63:0] imem_addr, dmem_addr, dmem_wdata, dmem_rdata;
    logic [7:0]  dmem_wstrb;
    logic [31:0] imem_data;
    logic halted;
    logic [63:0] dbg_pc;

    core core_i (
        .clk(clk), .rst_n(rst_n),
        .imem_addr(imem_addr), .imem_data(imem_data),
        .dmem_addr(dmem_addr), .dmem_wdata(dmem_wdata),
        .dmem_wstrb(dmem_wstrb), .dmem_rdata(dmem_rdata),
        .halted(halted), .dbg_pc(dbg_pc),
        .dbg_cycles(dbg_cycles), .dbg_retired(dbg_retired)
    );

    assign imem_data = imem_addr[2] ? ram[imem_addr[17:3]][63:32]
                                    : ram[imem_addr[17:3]][31:0];

    // GPU
    wire gpu_sel = (dmem_addr[63:16] == 48'h4000);
    logic [31:0] gpu_rdata;
    logic gpu_busy;
    gpu gpu_i (
        .clk(clk), .rst_n(rst_n),
        .reg_we(gpu_sel && |dmem_wstrb),
        .reg_addr(dmem_addr[14:3]), .reg_wdata(dmem_wdata[31:0]),
        .reg_rdata(gpu_rdata), .busy(gpu_busy)
    );

    // AI accelerator with skew sequencer (one vector at a time)
    wire ai_sel = (dmem_addr[63:16] == 48'h4001);
    logic ai_w_load, ai_in_valid, ai_out_valid;
    logic [2:0] ai_w_row;
    logic [63:0] ai_w_data;
    logic [63:0] ai_a_in;
    logic [255:0] ai_y;
    logic [63:0] ai_macs;
    systolic_array ai_i (
        .clk(clk), .rst_n(rst_n),
        .w_load(ai_w_load), .w_row(ai_w_row), .w_data(ai_w_data),
        .in_valid(ai_in_valid), .a_in(ai_a_in),
        .out_valid(ai_out_valid), .y_out(ai_y), .mac_count(ai_macs)
    );

    logic ai_busy, ai_done;
    logic [3:0] ai_cycle;
    logic signed [7:0] ai_x [8];
    logic signed [31:0] ai_result [8];
    integer i;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            ai_w_load <= 1'b0; ai_in_valid <= 1'b0;
            ai_busy <= 1'b0; ai_done <= 1'b0; ai_cycle <= 4'b0;
            exit_valid <= 1'b0; exit_code <= 64'b0;
        end else begin
            ai_w_load <= 1'b0;
            // Skew: at cycle k, row k receives x[k], others zero.
            ai_in_valid <= ai_busy && (ai_cycle < 4'd8);
            for (i = 0; i < 8; i = i + 1)
                ai_a_in[i*8 +: 8] <= (ai_busy && ai_cycle == i[3:0]) ? ai_x[i] : 8'sb0;
            if (ai_busy) begin
                ai_cycle <= ai_cycle + 4'd1;
                if (ai_out_valid) begin
                    for (i = 0; i < 8; i = i + 1) ai_result[i] <= ai_y[i*32 +: 32];
                    ai_busy <= 1'b0; ai_done <= 1'b1;
                end
            end
            if (ai_sel && |dmem_wstrb) begin
                unique case (dmem_addr[7:3])
                    5'h00: ai_w_row <= dmem_wdata[2:0];
                    5'h01: begin
                        ai_w_load <= 1'b1;
                        ai_w_data <= dmem_wdata;
                    end
                    5'h02: begin
                        for (i = 0; i < 8; i = i + 1)
                            ai_x[i] <= dmem_wdata[i*8 +: 8];
                        ai_busy <= 1'b1; ai_done <= 1'b0; ai_cycle <= 4'b0;
                    end
                    default: ;
                endcase
            end
            if (ai_sel && !(|dmem_wstrb) && dmem_addr[7:3] == 5'h03 && ai_done)
                ai_done <= 1'b0;
            if (dmem_addr[31:0] == 32'h8000_0000 && |dmem_wstrb) begin
                exit_valid <= 1'b1; exit_code <= dmem_wdata;
            end
        end
    end

    // Data read mux
    always_comb begin
        if (gpu_sel) dmem_rdata = {32'b0, gpu_rdata};
        else if (ai_sel) begin
            unique case (dmem_addr[7:3])
                5'h03: dmem_rdata = {62'b0, ai_done, ai_busy};
                5'h04: dmem_rdata = {{32{ai_result[0][31]}}, ai_result[0]};
                5'h05: dmem_rdata = {{32{ai_result[1][31]}}, ai_result[1]};
                5'h06: dmem_rdata = {{32{ai_result[2][31]}}, ai_result[2]};
                5'h07: dmem_rdata = {{32{ai_result[3][31]}}, ai_result[3]};
                5'h08: dmem_rdata = {{32{ai_result[4][31]}}, ai_result[4]};
                5'h09: dmem_rdata = {{32{ai_result[5][31]}}, ai_result[5]};
                5'h0A: dmem_rdata = {{32{ai_result[6][31]}}, ai_result[6]};
                5'h0B: dmem_rdata = {{32{ai_result[7][31]}}, ai_result[7]};
                default: dmem_rdata = 64'b0;
            endcase
        end else dmem_rdata = ram[dmem_addr[17:3]];
    end

    // RAM write
    always_ff @(posedge clk) begin
        if (!gpu_sel && !ai_sel && dmem_addr < 64'h4_0000) begin
            for (i = 0; i < 8; i = i + 1)
                if (dmem_wstrb[i])
                    ram[dmem_addr[17:3]][i*8 +: 8] <= dmem_wdata[i*8 +: 8];
        end
    end
endmodule
