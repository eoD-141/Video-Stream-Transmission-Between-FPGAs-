`timescale 1ns/1ps
// Audio receiving side, one block for the video team's top.v (Board B).
//   udp_ip_rx (port 5001) -> audio_pkt_sink (with loss concealment) ->
//   jitter buffer -> playback with drift control -> PCM5102A DAC
// Runs on clk_sys (50 MHz from the pin, no PLL), with top.v's rst_sys.
//
// DAC pins (2x20 header): BCK = pin 32 (GPIO[27]), LCK = pin 34 (GPIO[29]),
// DIN = pin 36 (GPIO[31]), VIN = pin 11 (5 V), GND = pin 30, XSMT = pin 29.
// Different pins from the mic, so no pin ever changes direction with SW9.
module audio_rx (
    input  wire        clk,            // clk_sys, 50 MHz
    input  wire        rst,            // rst_sys from top.v: active high, synchronous
    // from udp_ip_rx (see audio_pkt_sink.v)
    input  wire        aud_wr_en,
    input  wire [7:0]  aud_wr_idx,
    input  wire [11:0] aud_wr_half,
    input  wire [15:0] aud_seq,
    // PCM5102A DAC
    output wire        dac_bck,
    output wire        dac_lck,
    output wire        dac_din,
    // status
    output wire        playing,        // LED: audio is playing
    output wire        error,          // LED, sticky: lost packet, buffer ran dry or overflowed
    output wire [15:0] cnt_good,       // audio packets received
    output wire [15:0] cnt_lost,       // audio packets missing
    output wire [15:0] cnt_filled,     // missing packets that were concealed
    output wire [15:0] underruns,      // times the jitter buffer ran dry
    output wire [10:0] level           // samples in the jitter buffer now
);
    wire rst_n = ~rst;

    // ---------------- packets ----------------
    wire [23:0] smp_wdata;
    wire        smp_winc, smp_wfull, pkt_good, buf_overflow;
    wire [15:0] pkt_seq, cnt_broken;

    audio_pkt_sink #(.N(80), .MAX_FILL(2'd2)) u_sink (
        .clk(clk), .rst_n(rst_n),
        .aud_wr_en(aud_wr_en), .aud_wr_idx(aud_wr_idx),
        .aud_wr_half(aud_wr_half), .aud_seq(aud_seq),
        .smp_wdata(smp_wdata), .smp_winc(smp_winc), .smp_wfull(smp_wfull),
        .pkt_good(pkt_good), .pkt_seq(pkt_seq),
        .cnt_good(cnt_good), .cnt_lost(cnt_lost), .cnt_filled(cnt_filled),
        .cnt_broken(cnt_broken), .overflow(buf_overflow)
    );

    // ---------------- jitter buffer (1024 samples) ----------------
    wire        rempty, rvalid, rinc;
    wire [23:0] rdata;

    sync_fifo #(.DW(24), .AW(10)) u_jbuf (
        .clk(clk), .rst_n(rst_n),
        .winc(smp_winc), .wdata(smp_wdata), .wfull(smp_wfull),
        .rinc(rinc), .rdata(rdata), .rvalid(rvalid),
        .rempty(rempty), .count(level)
    );

    // ---------------- playback ----------------
    // Starts at 360 samples (4.5 packets), holds an average of 300.
    wire [10:0]        avg_level;
    wire signed [31:0] rate_adj;

    rx_playback #(.START_LEVEL(11'd360), .TARGET_AVG(11'd300)) u_play (
        .clk(clk), .rst_n(rst_n),
        .level(level), .rempty(rempty), .rinc(rinc), .rdata(rdata), .rvalid(rvalid),
        .bclk(dac_bck), .ws(dac_lck), .dac_sd(dac_din),
        .playing(playing), .underruns(underruns),
        .avg_level(avg_level), .rate_adj(rate_adj)
    );

    assign error = buf_overflow | (underruns != 16'd0) | (cnt_lost != 16'd0)
                 | (cnt_broken != 16'd0);
endmodule
