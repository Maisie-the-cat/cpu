// SPDX-License-Identifier: GPL-3.0-only
// Unit tests: systolic array GEMM vs software reference, GPU golden pixels,
// cache hit/miss/write-through/eviction.
`timescale 1ns/1ps
module tb_units;
    logic clk = 0, rst_n = 0;
    always #5 clk = ~clk;
    integer errors = 0;

    // ---------- systolic ----------
    logic w_load, in_valid, out_valid;
    logic [2:0] w_row;
    logic [63:0] w_data;
    logic [63:0] a_in;
    logic [255:0] y_out;
    logic [63:0] macs;
    systolic_array ai (.clk(clk), .rst_n(rst_n), .w_load(w_load),
        .w_row(w_row), .w_data(w_data), .in_valid(in_valid), .a_in(a_in),
        .out_valid(out_valid), .y_out(y_out), .mac_count(macs));

    // W[k][n] = k - n, A[m][k] = m + k + 1; C = A*W checked in TB.
    integer W [8][8];
    integer A [8][8];
    integer Cexp [8][8];
    integer got [8][8];
    integer m, k, n, t, sum, out_row, start_cycle, cycle_now, first_out;
    initial cycle_now = 0;
    always @(posedge clk) cycle_now = cycle_now + 1;

    // ---------- GPU ----------
    logic gpu_we, gpu_busy;
    logic [11:0] gpu_addr;
    logic [31:0] gpu_wdata, gpu_rdata;
    gpu gpu_i (.clk(clk), .rst_n(rst_n), .reg_we(gpu_we),
        .reg_addr(gpu_addr), .reg_wdata(gpu_wdata),
        .reg_rdata(gpu_rdata), .busy(gpu_busy));

    task gpu_write(input [11:0] a, input [31:0] d);
        @(negedge clk); gpu_addr = a; gpu_wdata = d; gpu_we = 1;
        @(negedge clk); gpu_we = 0;
    endtask
    task gpu_wait;
        while (gpu_busy) @(posedge clk);
        @(posedge clk);
    endtask
    task gpu_pixel(input integer x, input integer y, input [15:0] exp,
                   input integer id);
        gpu_write(12'h002, x); gpu_write(12'h003, y);
        @(negedge clk); gpu_addr = 12'h009;
        #1;
        if (gpu_rdata[15:0] !== exp) begin
            $display("GPU FAIL id=%0d pixel(%0d,%0d)=%h exp %h",
                     id, x, y, gpu_rdata[15:0], exp);
            errors = errors + 1;
        end
    endtask

    // ---------- cache ----------
    logic c_req, c_we, c_ready, m_req, m_we, m_rvalid;
    logic [63:0] c_addr, c_wdata, c_rdata, m_addr, m_wdata, m_rdata;
    logic [7:0] c_wstrb, m_wstrb;
    logic [63:0] backing [0:8191];
    cache cache_i (.clk(clk), .rst_n(rst_n), .cpu_req(c_req),
        .cpu_we(c_we), .cpu_addr(c_addr), .cpu_wdata(c_wdata),
        .cpu_wstrb(c_wstrb), .cpu_ready(c_ready), .cpu_rdata(c_rdata),
        .mem_req(m_req), .mem_we(m_we), .mem_addr(m_addr),
        .mem_wdata(m_wdata), .mem_wstrb(m_wstrb),
        .mem_rvalid(m_rvalid), .mem_rdata(m_rdata));
    integer bi;
    always @(posedge clk) begin
        m_rvalid <= 1'b0;
        if (m_req) begin
            if (m_we) begin
                for (bi = 0; bi < 8; bi = bi + 1)
                    if (m_wstrb[bi])
                        backing[m_addr[15:3]][bi*8 +: 8] <= m_wdata[bi*8 +: 8];
            end else begin
                m_rdata <= backing[m_addr[15:3]];
            end
            m_rvalid <= 1'b1;
        end
    end
    task cache_read(input [63:0] a, input [63:0] exp, input integer id);
        @(negedge clk); c_addr = a; c_we = 0; c_req = 1;
        @(negedge clk); c_req = 0;
        wait (c_ready);
        if (c_rdata !== exp) begin
            $display("CACHE FAIL id=%0d read %h = %h exp %h", id, a, c_rdata, exp);
            errors = errors + 1;
        end
        @(posedge clk);
    endtask
    task cache_write(input [63:0] a, input [63:0] d);
        @(negedge clk); c_addr = a; c_wdata = d; c_wstrb = 8'hFF;
        c_we = 1; c_req = 1;
        @(negedge clk); c_req = 0; c_we = 0;
        wait (c_ready);
        @(posedge clk);
    endtask

    integer i;
    initial begin
        w_load = 0; in_valid = 0; gpu_we = 0; c_req = 0; c_we = 0;
        a_in = 0; w_data = 0;
        for (i = 0; i < 8192; i = i + 1) backing[i] = 64'hA5A5_0000_0000_0000 + i;
        for (k = 0; k < 8; k = k + 1)
            for (n = 0; n < 8; n = n + 1) begin
                W[k][n] = k - n;
                A[k][n] = k + n + 1;
            end
        for (m = 0; m < 8; m = m + 1)
            for (n = 0; n < 8; n = n + 1) begin
                sum = 0;
                for (k = 0; k < 8; k = k + 1) sum = sum + A[m][k] * W[k][n];
                Cexp[m][n] = sum;
            end
        repeat (4) @(posedge clk);
        rst_n = 1;
        @(posedge clk);

        // Load weights
        for (k = 0; k < 8; k = k + 1) begin
            @(negedge clk);
            w_load = 1; w_row = k[2:0];
            for (n = 0; n < 8; n = n + 1) w_data[n*8 +: 8] = W[k][n][7:0];
        end
        @(negedge clk); w_load = 0;

        // Stream A rows, skewed: at cycle t row k gets A[t-k][k] if in range.
        out_row = 0; first_out = -1;
        start_cycle = cycle_now;
        fork
            begin
                for (t = 0; t < 16; t = t + 1) begin
                    @(negedge clk);
                    in_valid = (t < 8);
                    for (k = 0; k < 8; k = k + 1)
                        a_in[k*8 +: 8] = (t - k >= 0 && t - k < 8) ? A[t-k][k][7:0] : 8'sd0;
                end
                @(negedge clk); in_valid = 0;
                a_in = 0;
            end
            begin
                while (out_row < 8) begin
                    @(posedge clk);
                    #1;
                    if (out_valid) begin
                        if (first_out < 0) first_out = cycle_now - start_cycle;
                        for (n = 0; n < 8; n = n + 1) got[out_row][n] = $signed(y_out[n*32 +: 32]);
                        out_row = out_row + 1;
                    end
                end
            end
        join
        for (m = 0; m < 8; m = m + 1)
            for (n = 0; n < 8; n = n + 1)
                if (got[m][n] !== Cexp[m][n]) begin
                    $display("SYSTOLIC FAIL C[%0d][%0d]=%0d exp %0d",
                             m, n, got[m][n], Cexp[m][n]);
                    errors = errors + 1;
                end
        $display("SYSTOLIC 8x8x8 GEMM macs=%0d first_out_latency=%0d cycles",
                 macs, first_out);

        // GPU: clear blue, rect red, triangle green, textured triangle
        gpu_write(12'h001, 32'h001F); gpu_write(12'h000, 1); gpu_wait;
        gpu_pixel(0, 0, 16'h001F, 1);
        gpu_write(12'h001, 32'hF800);
        gpu_write(12'h002, 20); gpu_write(12'h003, 20);
        gpu_write(12'h004, 10); gpu_write(12'h005, 5);
        gpu_write(12'h000, 2); gpu_wait;
        gpu_pixel(25, 22, 16'hF800, 2);
        gpu_pixel(31, 22, 16'h001F, 3);
        gpu_write(12'h001, 32'h07E0);
        gpu_write(12'h002, 60); gpu_write(12'h003, 60);
        gpu_write(12'h004, 100); gpu_write(12'h005, 60);
        gpu_write(12'h006, 60); gpu_write(12'h007, 100);
        gpu_write(12'h000, 3); gpu_wait;
        gpu_pixel(65, 65, 16'h07E0, 4);
        gpu_pixel(95, 95, 16'h001F, 5);
        // texture: all magenta, textured triangle over clear area
        for (i = 0; i < 256; i = i + 1) gpu_write(12'h010 + i[11:0], 32'hF81F);
        gpu_write(12'h002, 110); gpu_write(12'h003, 10);
        gpu_write(12'h004, 150); gpu_write(12'h005, 10);
        gpu_write(12'h006, 110); gpu_write(12'h007, 50);
        gpu_write(12'h000, 4); gpu_wait;
        gpu_pixel(115, 15, 16'hF81F, 6);

        // Cache: miss, hit, write-through, eviction (SETS=128, line 32B:
        // addr 0 and 0x1000 share index 0)
        cache_read(64'h0, backing[0], 1);
        cache_read(64'h8, backing[1], 2);
        cache_write(64'h0, 64'hDEAD_BEEF_CAFE_F00D);
        if (backing[0] !== 64'hDEAD_BEEF_CAFE_F00D) begin
            $display("CACHE FAIL write-through backing=%h", backing[0]);
            errors = errors + 1;
        end
        cache_read(64'h0, 64'hDEAD_BEEF_CAFE_F00D, 3);
        cache_read(64'h1000, backing[64'h200], 4);   // evicts line 0
        cache_read(64'h0, 64'hDEAD_BEEF_CAFE_F00D, 5); // refill from backing

        if (errors == 0) $display("PASS");
        else $display("FAIL errors=%0d", errors);
        $finish;
    end
endmodule
