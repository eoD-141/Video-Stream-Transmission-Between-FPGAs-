`timescale 1ns/1ps
// I2S receiver for a 24-bit mic (e.g. INMP441).
// Uses the strobes from i2s_clkgen and stays on the 50 MHz clock.
// Frame: 32 BCLK slots per channel. MSB arrives in slot 1 (one BCLK
// after WS changes), LSB in slot 24, slots 25..31 are ignored.
module i2s_rx (
    input  wire        clk,           // 50 MHz system clock
    input  wire        rst_n,         // active-low reset
    input  wire        bclk_rise,     // strobe from i2s_clkgen
    input  wire [5:0]  bit_idx,       // slot in frame from i2s_clkgen
    input  wire        sd,            // serial data from the mic (outside signal)
    output reg  [23:0] sample,        // last complete sample
    output reg         sample_right,  // 0 = left channel, 1 = right
    output reg         sample_valid   // one-cycle pulse when sample updates
);
    // Two-flop synchronizer for the outside data line
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg sd_meta, sd_sync;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sd_meta <= 1'b0;
            sd_sync <= 1'b0;
        end else begin
            sd_meta <= sd;
            sd_sync <= sd_meta;
        end
    end

    wire [4:0]  slot = bit_idx[4:0];   // position inside one channel, 0..31
    reg  [23:0] shreg;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            shreg        <= 24'd0;
            sample       <= 24'd0;
            sample_right <= 1'b0;
            sample_valid <= 1'b0;
        end else begin
            sample_valid <= 1'b0;
            if (bclk_rise && slot >= 5'd1 && slot <= 5'd24) begin
                shreg <= {shreg[22:0], sd_sync};
                if (slot == 5'd24) begin
                    sample       <= {shreg[22:0], sd_sync};
                    sample_right <= bit_idx[5];
                    sample_valid <= 1'b1;
                end
            end
        end
    end
endmodule