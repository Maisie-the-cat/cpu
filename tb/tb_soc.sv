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

    string prog;
    integer timeout_cycles;
    logic [31:0] words [0:65535];
    integer i;
    initial begin
        if (!$value$plusargs("PROG=%s", prog)) prog = "build/core_test.hex";
        if (!$value$plusargs("TIMEOUT=%d", timeout_cycles)) timeout_cycles = 200000;
        for (i = 0; i < 65536; i = i + 1) words[i] = 32'h00000013;
        $readmemh(prog, words);
        for (i = 0; i < 32768; i = i + 1)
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
