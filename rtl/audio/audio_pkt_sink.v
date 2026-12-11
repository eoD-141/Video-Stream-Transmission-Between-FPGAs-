`timescale 1ns/1ps
// Audio packet sink for the Ethernet/UDP link (Board B side).
//
// The video team's udp_ip_rx only passes on a packet after the Ethernet CRC,
// the IP checksum and every header field are correct. For an audio packet
// (UDP port 5001) it writes the 160 half samples in order:
//   aud_wr_en, aud_wr_idx = 0..159, aud_wr_half
// with aud_seq (the frame_id header field) held during the writes.
// This module joins each pair of halves back into a 24 bit sample:
//   sample k = {half 2k, half 2k+1}
// and, once all 160 halves of a packet are in, copies the 80 samples into
// the jitter buffer.
//
// Packet loss concealment (same idea as the SPI version): if the sequence
// number shows that 1 or 2 packets went missing, the good packet is written
// that many extra times in their place, so the jitter buffer keeps its level
// and the gap is filled with real neighbouring audio. Bigger gaps are not
// filled. Sequence numbers are 16 bits and wrap after 65535; a jump
// backwards (the sender was reset) is accepted as a fresh start.
//
// Two staging buffers: a new packet can arrive while the previous one is
// still being copied.
module audio_pkt_sink #(
    parameter       N        = 80,      // samples per packet
    parameter [1:0] MAX_FILL = 2'd2     // most missing packets to fill (0..3)
)(
    input  wire        clk,
    input  wire        rst_n,
    // from udp_ip_rx (verified packets only)
    input  wire        aud_wr_en,
    input  wire [7:0]  aud_wr_idx,       // half sample 0..159
    input  wire [11:0] aud_wr_half,
    input  wire [15:0] aud_seq,
    // samples out (to the jitter buffer FIFO write side)
    output reg  [23:0] smp_wdata,
    output reg         smp_winc,
    input  wire        smp_wfull,
    // status
    output reg         pkt_good,         // pulse: a packet was accepted
    output reg  [15:0] pkt_seq,          // its sequence number
    output reg  [15:0] cnt_good,
    output reg  [15:0] cnt_lost,         // packets missing from the sequence
    output reg  [15:0] cnt_filled,       // missing packets that were concealed
    output reg  [15:0] cnt_broken,       // packets whose halves came out of order
    output reg         overflow          // sticky: jitter buffer was full
);
    localparam [7:0] LAST = 2 * N - 1;   // last half index, 159

    function [15:0] inc_sat;             // add one, stop at 65535
        input [15:0] x;
        begin
            inc_sat = (x == 16'hFFFF) ? x : x + 16'd1;
        end
    endfunction

    // ---------------- assembling halves ----------------
    reg  [23:0] stage [0:2*N-1];         // bank b uses words b*N .. b*N+N-1
    reg         wbank;                   // bank being filled
    reg  [11:0] hi;                      // first half of the current sample
    reg  [7:0]  exp_idx;                 // next half index expected
    reg         in_order;                // every half so far came in order
    reg  [15:0] seq_r;                   // sequence number of this packet

    wire first_half = aud_wr_en && (aud_wr_idx == 8'd0);
    wire ok_now     = first_half || (in_order && aud_wr_idx == exp_idx);
    wire pkt_done   = aud_wr_en && (aud_wr_idx == LAST) && ok_now;

    always @(posedge clk) begin
        if (aud_wr_en && aud_wr_idx[0] && aud_wr_idx <= LAST)
            stage[(wbank ? N : 0) + aud_wr_idx[7:1]] <= {hi, aud_wr_half};
    end

    // ---------------- sequence gap ----------------
    reg         have_seq;
    reg  [15:0] last_seq;
    wire [15:0] gap      = seq_r - last_seq - 16'd1;   // packets missing (mod 2^16)
    wire        seq_gap  = have_seq && (gap != 16'd0) && !gap[15];
    wire [16:0] lost_sum = {1'b0, cnt_lost} + {1'b0, gap};
    wire        fill_it  = seq_gap && (gap <= {14'd0, MAX_FILL});

    // ---------------- copying to the jitter buffer ----------------
    reg         copying;
    reg         cbank;
    reg  [6:0]  ci;
    reg  [1:0]  reps;                    // extra copies still to write

    always @(posedge clk) begin
        smp_wdata <= stage[(cbank ? N : 0) + ci];
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wbank      <= 1'b0;
            hi         <= 12'd0;
            exp_idx    <= 8'd0;
            in_order   <= 1'b0;
            seq_r      <= 16'd0;
            have_seq   <= 1'b0;
            last_seq   <= 16'd0;
            copying    <= 1'b0;
            cbank      <= 1'b0;
            ci         <= 7'd0;
            reps       <= 2'd0;
            smp_winc   <= 1'b0;
            pkt_good   <= 1'b0;
            pkt_seq    <= 16'd0;
            cnt_good   <= 16'd0;
            cnt_lost   <= 16'd0;
            cnt_filled <= 16'd0;
            cnt_broken <= 16'd0;
            overflow   <= 1'b0;
        end else begin
            smp_winc <= 1'b0;
            pkt_good <= 1'b0;
            if (smp_winc && smp_wfull) overflow <= 1'b1;

            // ---- each half sample ----
            if (aud_wr_en) begin
                if (!aud_wr_idx[0]) hi <= aud_wr_half;
                if (first_half) seq_r <= aud_seq;
                in_order <= ok_now;
                exp_idx  <= aud_wr_idx + 8'd1;
                if (!ok_now && in_order) cnt_broken <= inc_sat(cnt_broken);
            end

            // ---- whole packet in: accept it ----
            // seq_r was latched at half 0, so it is valid here.
            if (pkt_done) begin
                cnt_good <= inc_sat(cnt_good);
                pkt_good <= 1'b1;
                pkt_seq  <= seq_r;
                if (seq_gap)
                    cnt_lost <= lost_sum[16] ? 16'hFFFF : lost_sum[15:0];
                if (fill_it) begin
                    reps       <= gap[1:0];
                    cnt_filled <= (cnt_filled > 16'hFFFC) ? 16'hFFFF
                                                          : cnt_filled + {14'd0, gap[1:0]};
                end else begin
                    reps       <= 2'd0;
                end
                have_seq <= 1'b1;
                last_seq <= seq_r;
                copying  <= 1'b1;
                cbank    <= wbank;
                ci       <= 7'd0;
                wbank    <= ~wbank;
                in_order <= 1'b0;
            end

            // ---- copy: 1 + reps times ----
            if (copying && !pkt_done) begin
                smp_winc <= 1'b1;
                if (ci == N - 1) begin
                    ci <= 7'd0;
                    if (reps == 2'd0) copying <= 1'b0;
                    else              reps    <= reps - 2'd1;
                end else begin
                    ci <= ci + 7'd1;
                end
            end
        end
    end
endmodule
