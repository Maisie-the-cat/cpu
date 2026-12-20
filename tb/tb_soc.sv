// SPDX-License-Identifier: GPL-3.0-only
// Whole-SoC testbench: loads a hex program (+PROG=path) into RAM, runs until
// the exit port is written or timeout. Exit code 1 = pass.
`timescale 1ns/1ps
module tb_soc;
    logic clk = 0, rst_n = 0;
    logic exit_valid;
    logic [63:0] exit_code, cycles, retired;
    soc dut (.clk(clk), .rst_n(rst_n), .exit_valid(exit_valid),
             .exit_code(exit_code), .dbg_cycles(cycles),
             .dbg_retired(retired));
    always #5 clk = ~clk;
    always @(posedge clk)
        if (trace_from >= 0 && cycles >= trace_from)
            $display("TRACE cyc=%0d pc=%h priv=%0d stall=%b sp=%h s0=%h s1=%h tp=%h fflags=%h expc=%h wbflags=%h wbfp=%b",
                     cycles, dut.dbg_pc, dut.core_i.priv, dut.stall_all,
                     dut.core_i.rf.regs[2], dut.core_i.rf.regs[8],
                     dut.core_i.rf.regs[9], dut.core_i.rf.regs[4],
                     dut.core_i.fflags_r, dut.core_i.ex_pc,
                     dut.core_i.wb_fp_flags, dut.core_i.wb_fp);

    string prog;
    integer timeout_cycles;
    integer dump_addr, dump_len, trace_from;
    logic [31:0] words [0:2097151];
    integer i;
    initial begin
        if (!$value$plusargs("PROG=%s", prog)) prog = "build/core_test.hex";
        if (!$value$plusargs("TIMEOUT=%d", timeout_cycles)) timeout_cycles = 200000;
        if (!$value$plusargs("DUMP_ADDR=%d", dump_addr)) dump_addr = -1;
        if (!$value$plusargs("DUMP_LEN=%d", dump_len)) dump_len = 0;
        if (!$value$plusargs("TRACE_FROM=%d", trace_from)) trace_from = -1;
        for (i = 0; i < 2097152; i = i + 1) words[i] = 32'h00000013;
        $readmemh(prog, words);
        for (i = 0; i < 1048576; i = i + 1) dut.ram[i] = 64'b0;
        for (i = 0; i < 1048576; i = i + 1)
            dut.ram[i] = {words[2*i+1], words[2*i]};
        repeat (4) @(posedge clk);
        rst_n = 1;
        fork
            begin
                wait (exit_valid);
                @(posedge clk);
                $display("EXIT code=%0d cycles=%0d retired=%0d IPC=%0.3f",
                         exit_code, cycles, retired,
                         retired * 1.0 / cycles);
                if (dump_addr >= 0)
                    for (i = 0; i < dump_len; i = i + 1) begin
                        automatic integer a = dump_addr + i*8;
                        automatic integer idx = (a >> 6) & 255;
                        automatic integer w;
                        $display("DUMP %h %h", a, dut.ram[(dump_addr >> 3) + i]);
                        for (w = 0; w < 4; w = w + 1)
                            if (dut.dcache.valid[idx][w] &&
                                dut.dcache.tag[idx][w] == (a >> 14))
                                $display("DCACHE %h way=%0d %h", a, w,
                                    dut.dcache.data[idx][w][(a >> 3) & 7]);
                    end
                if (exit_code == 64'd1) $display("PASS");
                else $display("FAIL code=%0d", exit_code);
                $finish;
            end
            begin
                repeat (timeout_cycles) @(posedge clk);
                $display("FAIL timeout pc=%h cycles=%0d retired=%0d",
                         dut.dbg_pc, cycles, retired);
                $finish;
            end
        join
    end
endmodule
