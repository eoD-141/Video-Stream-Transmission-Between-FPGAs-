`timescale 1ns/1ps
// I2S clock generator with an adjustable rate (phase accumulator).
// Each clock, step is added to a 32-bit accumulator; each overflow advances
// BCLK by half a period. step = 2^29 gives exactly 8 clocks per half period,
// the same 3.125 MHz BCLK / 48.828 kHz rate as i2s_clkgen. Larger = faster.
// Same outputs and strobe timing as i2s_clkgen.
module i2s_clkgen_nco (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [31:0] step,
    output wire        bclk,
    output wire        ws,
    output reg         bclk_rise,
    output reg         bclk_fall,
    output wire [5:0]  bit_idx
);
    reg  [31:0] acc;
    reg  [6:0]  half;                 // half-period counter, 128 per frame
    wire [32:0] sum  = {1'b0, acc} + {1'b0, step};
    wire        tick = sum[32];       // accumulator overflowed

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            acc       <= 32'd0;
            half      <= 7'd0;
            bclk_rise <= 1'b0;
            bclk_fall <= 1'b0;
        end else begin
            acc       <= sum[31:0];
            bclk_rise <= tick && !half[0];
            bclk_fall <= tick &&  half[0];
            if (tick) half <= half + 7'd1;
        end
    end

    assign bclk    = half[0];
    assign ws      = half[6];
    assign bit_idx = half[6:1];
endmodule