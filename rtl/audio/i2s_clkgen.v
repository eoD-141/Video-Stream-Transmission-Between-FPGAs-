`timescale 1ns/1ps
// I2S clock generator
// 50 MHz in -> BCLK 3.125 MHz, WS 48.828 kHz, 64 BCLK cycles per frame.
// BCLK and WS go out to the mic and DAC. Inside the FPGA, other modules
// use the bclk_rise / bclk_fall strobes and stay on the 50 MHz clock.
module i2s_clkgen (
    input  wire       clk,        // 50 MHz system clock
    input  wire       rst_n,      // active-low reset
    output wire       bclk,       // I2S bit clock
    output wire       ws,         // word select: 0 = left, 1 = right
    output wire       bclk_rise,  // one-cycle pulse: BCLK has just gone high
    output wire       bclk_fall,  // one-cycle pulse: BCLK has just gone low
    output wire [5:0] bit_idx     // bit position in the frame, 0..63
);
    reg [9:0] cnt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) cnt <= 10'd0;
        else        cnt <= cnt + 10'd1;
    end

    assign bclk      = cnt[3];
    assign ws        = cnt[9];
    assign bit_idx   = cnt[9:4];
    assign bclk_rise = (cnt[3:0] == 4'd8);
    assign bclk_fall = (cnt[3:0] == 4'd0);
endmodule