// SPDX-License-Identifier: GPL-3.0-only
// Basic tile/framebuffer GPU: 160x120 RGB565 framebuffer, solid clear,
// filled rectangle, filled triangle (edge-function rasterisation, one pixel
// per cycle over the bounding box) and textured triangle sampling a 16x16
// RGB565 texture with nearest-neighbour barycentric interpolation.
// Register interface (word-addressed, write-only except STATUS/PIXEL):
//   0x00 CMD      1=clear 2=rect 3=triangle 4=textured triangle
//   0x01 COLOUR   RGB565
//   0x02..0x07    X0 Y0 X1 Y1 X2 Y2  (rect uses X0,Y0,X1,Y1 as x,y,w,h)
//   0x08 STATUS   bit0 busy, bits[31:1] cycles of last command (read)
//   0x09 PIXEL    read: set X0/Y0 first, returns framebuffer pixel
//   0x10..0x10F   texture upload, one RGB565 pixel per write, row-major
// No shaders, no blending, no depth buffer: basic display output only.
`timescale 1ns/1ps
module gpu #(
    parameter int W = 160,
    parameter int H = 120
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        reg_we,
    input  logic [11:0] reg_addr,
    input  logic [31:0] reg_wdata,
    output logic [31:0] reg_rdata,
    output logic        busy
);
    logic [15:0] fb [W*H];
    logic [15:0] tex [256];
    logic [15:0] colour;
    logic signed [15:0] x0, y0, x1, y1, x2, y2;
    logic [31:0] last_cycles, cycle_count;

    typedef enum logic [2:0] {IDLE, CLEAR, RECT, TRI} state_t;
    state_t state;
    logic textured;
    logic signed [15:0] px, py, minx, maxx, miny, maxy;
    logic signed [31:0] area2;
    integer i;

    function automatic logic signed [31:0] edge_fn(
        input logic signed [15:0] ax, input logic signed [15:0] ay,
        input logic signed [15:0] bx, input logic signed [15:0] by,
        input logic signed [15:0] cx, input logic signed [15:0] cy);
        edge_fn = ((bx) - (ax)) * ((cy) - (ay))
                - ((by) - (ay)) * ((cx) - (ax));
    endfunction

    assign busy = (state != IDLE);
    always_comb begin
        unique case (reg_addr)
            12'h008: reg_rdata = {last_cycles[30:0], busy};
            12'h009: reg_rdata = {16'b0, fb[((y0) * W + (x0)) % (W*H)]};
            default: reg_rdata = 32'b0;
        endcase
    end

    // Barycentric weights for current pixel (combinational)
    logic signed [31:0] w0, w1, w2;
    assign w0 = edge_fn(x1, y1, x2, y2, px, py);
    assign w1 = edge_fn(x2, y2, x0, y0, px, py);
    assign w2 = edge_fn(x0, y0, x1, y1, px, py);
    wire in_tri = (area2 > 0) ? (w0 >= 0 && w1 >= 0 && w2 >= 0)
                              : (w0 <= 0 && w1 <= 0 && w2 <= 0);
    // Texture coords: u from w1 (vertex1 weight), v from w2, scaled to 16.
    wire [3:0] tu = (area2 == 0) ? 4'b0 :
        ((w1 * 16) / ((area2 > 0) ? area2 : -area2) *
           ((w1 < 0) ? -1 : 1) * ((area2 > 0) ? 1 : 1));
    wire [3:0] tv = (area2 == 0) ? 4'b0 :
        ((w2 * 16) / ((area2 > 0) ? area2 : -area2) *
           ((w2 < 0) ? -1 : 1));

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            state <= IDLE; colour <= 16'b0; last_cycles <= 32'b0;
            x0 <= 0; y0 <= 0; x1 <= 0; y1 <= 0; x2 <= 0; y2 <= 0;
        end else begin
            if (state != IDLE) cycle_count <= cycle_count + 32'd1;
            unique case (state)
                IDLE: begin
                    if (reg_we) begin
                        unique case (reg_addr)
                            12'h001: colour <= reg_wdata[15:0];
                            12'h002: x0 <= reg_wdata[15:0];
                            12'h003: y0 <= reg_wdata[15:0];
                            12'h004: x1 <= reg_wdata[15:0];
                            12'h005: y1 <= reg_wdata[15:0];
                            12'h006: x2 <= reg_wdata[15:0];
                            12'h007: y2 <= reg_wdata[15:0];
                            12'h000: begin
                                cycle_count <= 32'b0;
                                unique case (reg_wdata[3:0])
                                    4'd1: begin px <= 0; py <= 0; state <= CLEAR; end
                                    4'd2: begin px <= x0; py <= y0; state <= RECT; end
                                    4'd3, 4'd4: begin
                                        textured <= (reg_wdata[3:0] == 4'd4);
                                        area2 <= edge_fn(x0, y0, x1, y1, x2, y2);
                                        minx <= (x0 < x1) ? ((x0 < x2) ? x0 : x2)
                                                          : ((x1 < x2) ? x1 : x2);
                                        maxx <= (x0 > x1) ? ((x0 > x2) ? x0 : x2)
                                                          : ((x1 > x2) ? x1 : x2);
                                        miny <= (y0 < y1) ? ((y0 < y2) ? y0 : y2)
                                                          : ((y1 < y2) ? y1 : y2);
                                        maxy <= (y0 > y1) ? ((y0 > y2) ? y0 : y2)
                                                          : ((y1 > y2) ? y1 : y2);
                                        px <= (x0 < x1) ? ((x0 < x2) ? x0 : x2)
                                                        : ((x1 < x2) ? x1 : x2);
                                        py <= (y0 < y1) ? ((y0 < y2) ? y0 : y2)
                                                        : ((y1 < y2) ? y1 : y2);
                                        state <= TRI;
                                    end
                                    default: ;
                                endcase
                            end
                            default: begin
                                if (reg_addr >= 12'h010 && reg_addr < 12'h110)
                                    tex[reg_addr - 12'h010] <= reg_wdata[15:0];
                            end
                        endcase
                    end
                end
                CLEAR: begin
                    fb[(py) * W + (px)] <= colour;
                    if (px == W - 1) begin
                        px <= 0;
                        if (py == H - 1) begin
                            state <= IDLE; last_cycles <= cycle_count + 32'd1;
                        end else py <= py + 16'sd1;
                    end else px <= px + 16'sd1;
                end
                RECT: begin
                    if (px >= 0 && px < W && py >= 0 && py < H)
                        fb[(py) * W + (px)] <= colour;
                    if (px >= x0 + x1 - 1) begin
                        px <= x0;
                        if (py >= y0 + y1 - 1) begin
                            state <= IDLE; last_cycles <= cycle_count + 32'd1;
                        end else py <= py + 16'sd1;
                    end else px <= px + 16'sd1;
                end
                TRI: begin
                    if (in_tri && px >= 0 && px < W && py >= 0 && py < H)
                        fb[(py) * W + (px)] <= textured ? tex[{tv, tu}] : colour;
                    if (px >= maxx) begin
                        px <= minx;
                        if (py >= maxy) begin
                            state <= IDLE; last_cycles <= cycle_count + 32'd1;
                        end else py <= py + 16'sd1;
                    end else px <= px + 16'sd1;
                end
                default: state <= IDLE;
            endcase
        end
    end
endmodule
