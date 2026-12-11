`timescale 1ns/1ps
// Audio sending side, one block for the video team's top.v (Board A).
//   INMP441 mic -> I2S receiver -> sample FIFO -> audio_pkt_source -> arbiter
// Runs on clk_sys (50 MHz from the pin, no PLL), with top.v's rst_sys.
//
// Mic pins (2x20 header): SCK = pin 31 (GPIO[26]), WS = pin 33 (GPIO[28]),
// SD = pin 35 (GPIO[30]), VDD = pin 29 (3.3 V), GND and L/R = pin 30.
module audio_tx (
    input  wire        clk,            // clk_sys, 50 MHz
    input  wire        rst,            // rst_sys from top.v: active high, synchronous
    // INMP441 microphone
    output wire        mic_sck,
    output wire        mic_ws,
    input  wire        mic_sd,
    // to the arbiter / udp_ip_tx (see audio_pkt_source.v)
    output wire        aud_ready,
    output wire [15:0] aud_seq,
    input  wire        aud_taken,
    input  wire [7:0]  aud_rd_addr,
    output wire [11:0] aud_rd_half,
    // status
    output reg         fifo_overflow,  // sticky: mic samples were lost (should stay 0)
    output wire [15:0] cnt_sent        // audio packets sent
);
    wire rst_n = ~rst;

    // ---------------- audio capture ----------------
    wire       bclk_rise, bclk_fall;
    wire [5:0] bit_idx;

    i2s_clkgen u_clk (
        .clk(clk), .rst_n(rst_n), .bclk(mic_sck), .ws(mic_ws),
        .bclk_rise(bclk_rise), .bclk_fall(bclk_fall), .bit_idx(bit_idx)
    );

    wire [23:0] rx_sample;
    wire        rx_right, rx_valid;

    i2s_rx u_i2s (
        .clk(clk), .rst_n(rst_n), .bclk_rise(bclk_rise), .bit_idx(bit_idx),
        .sd(mic_sd), .sample(rx_sample), .sample_right(rx_right),
        .sample_valid(rx_valid)
    );

    // ---------------- sample FIFO (256 samples, 5.2 ms) ----------------
    wire        wr = rx_valid & ~rx_right;   // left channel only (mic L/R to GND)
    wire        fifo_full, fifo_empty;
    wire        smp_rinc, smp_rvalid;
    wire [23:0] smp_rdata;
    wire [8:0]  smp_avail;

    sync_fifo #(.DW(24), .AW(8)) u_fifo (
        .clk(clk), .rst_n(rst_n),
        .winc(wr), .wdata(rx_sample), .wfull(fifo_full),
        .rinc(smp_rinc), .rdata(smp_rdata), .rvalid(smp_rvalid),
        .rempty(fifo_empty), .count(smp_avail)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)               fifo_overflow <= 1'b0;
        else if (wr && fifo_full) fifo_overflow <= 1'b1;
    end

    // ---------------- packets ----------------
    audio_pkt_source #(.N(80)) u_src (
        .clk(clk), .rst_n(rst_n),
        .smp_avail(smp_avail), .smp_rinc(smp_rinc),
        .smp_rdata(smp_rdata), .smp_rvalid(smp_rvalid),
        .aud_ready(aud_ready), .aud_seq(aud_seq), .aud_taken(aud_taken),
        .aud_rd_addr(aud_rd_addr), .aud_rd_half(aud_rd_half),
        .cnt_sent(cnt_sent)
    );
endmodule
