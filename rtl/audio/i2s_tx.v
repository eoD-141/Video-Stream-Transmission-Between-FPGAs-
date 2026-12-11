`timescale 1ns/1ps
// I2S transmitter for a DAC (e.g. PCM5102A or MAX98357A).
// Sends the same 24-bit sample on left and right (mono to both channels).
// At the start of each frame it latches sample_in and pulses sample_taken,
// asking the upstream logic to present the next sample.
module i2s_tx (
    input  wire        clk,           // 50 MHz system clock
    input  wire        rst_n,         // active-low reset
    input  wire        bclk_fall,     // strobe from i2s_clkgen
    input  wire [5:0]  bit_idx,       // slot in frame from i2s_clkgen
    input  wire [23:0] sample_in,     // next sample to send
    output reg         sample_taken,  // one-cycle pulse: sample_in was latched
    output reg         sd             // serial data to the DAC
);
    reg  [23:0] word;
    wire [4:0]  slot = bit_idx[4:0];  // position inside one channel, 0..31

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            word         <= 24'd0;
            sample_taken <= 1'b0;
            sd           <= 1'b0;
        end else begin
            sample_taken <= 1'b0;
            if (bclk_fall) begin
                if (bit_idx == 6'd0) begin       // frame start: grab next sample
                    word         <= sample_in;
                    sample_taken <= 1'b1;
                end
                if (slot >= 5'd1 && slot <= 5'd24)
                    sd <= word[5'd24 - slot];    // MSB in slot 1, LSB in slot 24
                else
                    sd <= 1'b0;
            end
        end
    end
endmodule