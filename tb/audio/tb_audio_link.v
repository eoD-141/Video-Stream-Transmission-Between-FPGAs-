`timescale 1ns/1ps
// Audio over the video team's real Ethernet/UDP link, two boards.
//
// Board A: mic model -> audio_tx -> link arbiter -> udp_ip_tx -> mac_tx ->
//          mii_tx -> 6 jumper wires
// Board B: mii_rx -> mac_rx -> udp_ip_rx -> port demux -> audio_rx -> DAC model
//
// The link modules are this repository's own rtl/ files, unchanged.
// Their final versions will choose UDP port 5001 for audio. Until then this
// test tells audio and video apart by line number instead: audio is sent as
// line 0 and the video stand-in uses lines 1..119. The arbiter and the demux
// here are test models of what top.v will contain; they behave the same way.
//
// Video lines go out every 278 us (the real line_scheduler rate), so audio
// shares the link with full video traffic. Board A's crystal is 100 ppm fast.
// Self-checking: the mic model sends numbered samples and the DAC model
// works out which number it hears, so every played sample is checked.
//
// SCENARIO (vsim -gSCENARIO=n, or iverilog -Ptb_audio_link.SCENARIO=n):
//   0  clean wires: every sample must come out exactly, in order
//   1  noisy wires: one audio packet, then two audio packets in a row, and
//      some video frames are corrupted on the wire. The Ethernet CRC drops
//      them; the 3 missing audio packets must be concealed with no break in
//      playback, and the video errors must not disturb the audio.
module tb_audio_link;
    parameter SCENARIO = 0;
    localparam real SIM_NS = 0.30e9;              // 0.3 s of audio

    `include "project_params.vh"

    // ---------------- clocks ----------------
    reg clk_a = 0, clk_b = 0, eth_a = 0;
    always #9.999  clk_a = ~clk_a;   // Board A clk_sys, 100 ppm fast
    always #10     clk_b = ~clk_b;   // Board B clk_sys
    always #19.998 eth_a = ~eth_a;   // Board A PLL c0, 25 MHz

    reg arst_n = 1'b0;
    wire rst_a, rst_a_tx, rst_b, rst_b_link;
    reset_sync u_ra  (.clk(clk_a), .arst_n(arst_n), .rst(rst_a));
    reset_sync u_rat (.clk(eth_a), .arst_n(arst_n), .rst(rst_a_tx));
    reset_sync u_rb  (.clk(clk_b), .arst_n(arst_n), .rst(rst_b));

    reg [31:0] ts_a = 0, ts_b = 0;                // perf_monitor timestamps
    always @(posedge clk_a) ts_a <= ts_a + 1;
    always @(posedge clk_b) ts_b <= ts_b + 1;

    // =====================================================================
    // Board A
    // =====================================================================
    wire mic_sck, mic_ws, mic_sd;
    wire        aud_ready, aud_taken;
    wire [15:0] aud_seq, cnt_sent;
    wire [11:0] aud_rd_half;
    wire        tx_overflow;
    wire [14:0] rd_addr;
    wire [6:0]  rd_line;

    audio_tx u_atx (
        .clk(clk_a), .rst(rst_a),
        .mic_sck(mic_sck), .mic_ws(mic_ws), .mic_sd(mic_sd),
        .aud_ready(aud_ready), .aud_seq(aud_seq), .aud_taken(aud_taken),
        .aud_rd_addr(rd_addr[7:0]), .aud_rd_half(aud_rd_half),
        .fifo_overflow(tx_overflow), .cnt_sent(cnt_sent)
    );

    // ---- video stand-in: one line ready every 13,889 clocks, lines 1..119 ----
    reg  [13:0] v_tmr  = 0;
    reg         v_ready = 0;
    reg  [6:0]  v_line = 7'd1;
    reg  [15:0] v_frame = 0;
    wire        v_taken;
    always @(posedge clk_a) begin
        if (rst_a) begin
            v_tmr <= 0; v_ready <= 0; v_line <= 7'd1; v_frame <= 0;
        end else begin
            v_tmr <= (v_tmr == LINE_PERIOD_CLKS - 1) ? 14'd0 : v_tmr + 14'd1;
            if (v_tmr == LINE_PERIOD_CLKS - 1) v_ready <= 1'b1;
            if (v_taken) begin
                v_ready <= 1'b0;
                if (v_line == 7'd119) begin v_line <= 7'd1; v_frame <= v_frame + 16'd1; end
                else                         v_line <= v_line + 7'd1;
            end
        end
    end
    reg [11:0] v_pixel = 0;
    always @(posedge clk_a) v_pixel <= rd_addr[11:0] ^ 12'hA5A;

    // ---- link arbiter model: video first, audio in the gaps ----
    reg  offering = 0, off_aud = 0, cur_aud = 0;
    wire line_taken;
    always @(posedge clk_a) begin
        if (rst_a) begin
            offering <= 0; off_aud <= 0; cur_aud <= 0;
        end else if (offering) begin
            if (line_taken) begin offering <= 1'b0; cur_aud <= off_aud; end
        end else if (v_ready) begin
            offering <= 1'b1; off_aud <= 1'b0;
        end else if (aud_ready) begin
            offering <= 1'b1; off_aud <= 1'b1;
        end
    end
    assign aud_taken = line_taken &  off_aud;
    assign v_taken   = line_taken & ~off_aud;
    wire [6:0]  t_line  = off_aud ? 7'd0    : v_line;
    wire [15:0] t_frame = off_aud ? aud_seq : v_frame;
    // read data follows the packet being sent (the take clock included)
    wire        rd_is_aud = line_taken ? off_aud : cur_aud;
    reg         rd_is_aud_d = 0;
    always @(posedge clk_a) rd_is_aud_d <= rd_is_aud;
    wire [11:0] t_pixel = rd_is_aud_d ? aud_rd_half : v_pixel;

    // ---- video team's sending chain (unchanged) ----
    wire [7:0] u_d, m_d;
    wire       u_v, u_s, u_e, u_r, m_v, m_s, m_e, m_r;
    udp_ip_tx u_udp_tx (
        .clk(clk_a), .rst(rst_a), .line_ready(offering), .line_num(t_line), .frame_id(t_frame),
        .line_taken(line_taken), .rd_addr(rd_addr), .rd_line(rd_line), .rd_pixel(t_pixel),
        .timestamp(ts_a), .my_mac(MAC_A), .dest_mac(MAC_B), .my_ip(IP_A), .dest_ip(IP_B),
        .out_data(u_d), .out_valid(u_v), .out_sop(u_s), .out_eop(u_e), .out_ready(u_r));
    mac_tx u_mac_tx (
        .clk(clk_a), .rst(rst_a),
        .in_data(u_d), .in_valid(u_v), .in_sop(u_s), .in_eop(u_e), .in_ready(u_r),
        .out_data(m_d), .out_valid(m_v), .out_sop(m_s), .out_eop(m_e), .out_ready(m_r));
    wire       tx_clk, tx_en, tx_active;
    wire [3:0] txd;
    mii_tx u_mii_tx (
        .clk_sys(clk_a), .rst(rst_a), .clk_eth_tx(eth_a), .rst_tx(rst_a_tx),
        .in_data(m_d), .in_valid(m_v), .in_sop(m_s), .in_eop(m_e), .in_ready(m_r),
        .eth_tx_clk(tx_clk), .eth_tx_en(tx_en), .eth_txd(txd), .tx_active(tx_active));

    // =====================================================================
    // Jumper wires (2 ns), with faults on chosen frames
    // =====================================================================
    // Frames leave in the order they were taken, so a small queue tells
    // which frame on the wire is audio and which audio packet it is.
    reg        q_aud [0:63];
    reg [15:0] q_num [0:63];
    integer    q_wr = 0, q_rd = 0, n_aud_taken = 0;
    always @(posedge clk_a) if (line_taken) begin
        q_aud[q_wr % 64] = off_aud;
        q_num[q_wr % 64] = off_aud ? n_aud_taken : 0;
        if (off_aud) n_aud_taken = n_aud_taken + 1;
        q_wr = q_wr + 1;
    end

    reg        hit = 1'b0;                      // flips one nibble of this frame
    integer    nib = 0, n_vid_hit = 0, n_aud_hit = 0;
    reg        tx_en_d = 1'b0, f_aud = 1'b0;
    reg [15:0] f_num = 0;
    always @(posedge tx_clk) begin
        if (tx_en && !tx_en_d) begin            // a frame starts on the wire
            f_aud = q_aud[q_rd % 64];
            f_num = q_num[q_rd % 64];
            q_rd  = q_rd + 1;
            nib   = 0;
            if (SCENARIO == 1) begin
                hit = f_aud ? (f_num == 40 || f_num == 90 || f_num == 91)
                            : (q_rd % 97 == 0);
                if (hit) begin
                    if (f_aud) n_aud_hit = n_aud_hit + 1;
                    else       n_vid_hit = n_vid_hit + 1;
                end
            end
        end else if (tx_en) begin
            nib = nib + 1;
        end
        tx_en_d = tx_en;
    end
    wire       flip = hit && tx_en && (nib == 300);
    wire       w_clk, w_en;
    wire [3:0] w_d;
    assign #2 w_clk = tx_clk;
    assign #2 w_en  = tx_en;
    assign #2 w_d   = txd ^ {flip, 3'b000};

    // =====================================================================
    // Board B
    // =====================================================================
    reset_sync u_rbl (.clk(w_clk), .arst_n(arst_n), .rst(rst_b_link));

    wire [7:0] mii_byte;
    wire       mii_valid, mii_first, mii_last, link_clk_ok, mii_ovf;
    mii_rx u_mii_rx (
        .eth_rx_clk(w_clk), .eth_rx_dv(w_en), .eth_rxd(w_d), .rst_link(rst_b_link),
        .clk(clk_b), .rst(rst_b), .out_byte(mii_byte), .out_valid(mii_valid),
        .out_first(mii_first), .out_last(mii_last), .link_clk_ok(link_clk_ok), .fifo_overflow(mii_ovf));

    wire [7:0] rx_data;
    wire       rx_valid, rx_sop, rx_eop, frame_good;
    wire       ev_byte, ev_fcs, ev_mac, ev_size, ev_rx, link_up;
    mac_rx u_mac_rx (
        .clk(clk_b), .rst(rst_b), .my_mac(MAC_B),
        .in_byte(mii_byte), .in_valid(mii_valid), .in_first(mii_first), .in_last(mii_last),
        .out_data(rx_data), .out_valid(rx_valid), .out_sop(rx_sop), .out_eop(rx_eop),
        .frame_good(frame_good), .out_ready(1'b1),
        .rx_byte(ev_byte), .fcs_err(ev_fcs), .mac_drop(ev_mac), .size_err(ev_size), .rx_err(ev_rx),
        .link_up(link_up));

    wire        wr_en, frame_commit, frame_ok, ip_err, udp_drop, line_missing, lat_v;
    wire [14:0] wr_addr;
    wire [11:0] wr_pixel;
    wire [31:0] latency;
    udp_ip_rx u_udp_rx (
        .clk(clk_b), .rst(rst_b),
        .in_data(rx_data), .in_valid(rx_valid), .in_sop(rx_sop), .in_eop(rx_eop), .frame_good(frame_good),
        .my_ip(IP_B), .timestamp(ts_b),
        .wr_en(wr_en), .wr_addr(wr_addr), .wr_pixel(wr_pixel), .frame_commit(frame_commit),
        .frame_ok(frame_ok), .ip_err(ip_err), .udp_drop(udp_drop), .line_missing(line_missing),
        .latency(latency), .latency_valid(lat_v));

    // ---- port demux model: audio writes go to audio_rx ----
    // aud_seq is udp_ip_rx's frame ID of the packet being written; the final
    // udp_ip_rx will output it as a port.
    wire aud_wr_en = wr_en && (wr_addr < 15'd160);

    wire dac_bck, dac_lck, dac_din, playing, rx_error;
    wire [15:0] cnt_good, cnt_lost, cnt_filled, underruns;
    wire [10:0] level;
    audio_rx u_arx (
        .clk(clk_b), .rst(rst_b),
        .aud_wr_en(aud_wr_en), .aud_wr_idx(wr_addr[7:0]), .aud_wr_half(wr_pixel),
        .aud_seq(u_udp_rx.cur_frame),
        .dac_bck(dac_bck), .dac_lck(dac_lck), .dac_din(dac_din),
        .playing(playing), .error(rx_error),
        .cnt_good(cnt_good), .cnt_lost(cnt_lost), .cnt_filled(cnt_filled),
        .underruns(underruns), .level(level));

    // =====================================================================
    // Mic model (Board A): sample n = (n * 9E3779B1)[23:0]
    // =====================================================================
    reg        m_ws_last = 1'b1;
    integer    m_pos     = 99;
    reg [31:0] m_n       = 32'd0;
    reg [31:0] m_prod;
    reg [23:0] m_word    = 24'd0;
    reg        m_sd      = 1'b0;
    assign mic_sd = m_sd;

    always @(posedge mic_sck) begin
        if (mic_ws !== m_ws_last) begin
            m_pos = 0;
            if (mic_ws == 1'b0) begin
                m_n    = m_n + 1;
                m_prod = m_n * 32'h9E3779B1;
                m_word = m_prod[23:0];
            end
        end else begin
            m_pos = m_pos + 1;
        end
        m_ws_last = mic_ws;
    end

    always @(negedge mic_sck) begin : mic_out
        integer k;
        k = m_pos + 1;
        if (m_ws_last == 1'b0 && k >= 1 && k <= 24)
            m_sd <= #30 m_word[24 - k];
        else
            m_sd <= #30 1'b0;
    end

    // =====================================================================
    // DAC model and checker (Board B)
    // Sample number n is recovered as (value * 8B2F51) mod 2^24.
    // Allowed steps from one played sample to the next:
    //   +1    normal
    //   +81   start of a packet that stands in for 1 missing packet
    //   +161  start of a packet that stands in for 2 missing packets
    //   -79   the same packet played again (the real copy after a stand-in)
    // =====================================================================
    reg        d_ws_last = 1'b1;
    integer    d_pos     = 99;
    reg [23:0] d_shreg   = 24'd0;
    reg [47:0] d_prod;
    integer    cur, prev = 0, run_ok = 0;
    integer    locked = 0, played = 0, steps_ok = 0;
    integer    fill_pkts = 0, n_back = 0, n_bad = 0, n_silent = 0;
    real       t_lock = 0.0;

    always @(posedge dac_bck) begin
        if (dac_lck !== d_ws_last) d_pos = 0;
        else                       d_pos = d_pos + 1;
        if (d_pos >= 1 && d_pos <= 24)
            d_shreg = {d_shreg[22:0], dac_din};
        if (d_pos == 24 && dac_lck == 1'b0) begin
            d_prod = d_shreg * 48'h8B2F51;
            cur    = d_prod[23:0];
            if (!locked) begin
                if (d_shreg != 24'd0 && run_ok == 1 && cur == prev + 1) begin
                    locked = 1;
                    t_lock = $realtime;
                    $display("playback locked onto the mic stream at %0.4f s (sample %0d)",
                             $realtime * 1.0e-9, cur);
                end
                run_ok = (d_shreg != 24'd0) ? 1 : 0;
                prev   = cur;
            end else begin
                played = played + 1;
                if (d_shreg == 24'd0) begin
                    n_silent = n_silent + 1;
                    if (n_silent <= 3)
                        $display("ERROR: silence in the output at %0.4f s", $realtime * 1.0e-9);
                end else begin
                    if (cur == prev + 1)        steps_ok  = steps_ok + 1;
                    else if (cur == prev + 81)  fill_pkts = fill_pkts + 1;
                    else if (cur == prev + 161) fill_pkts = fill_pkts + 2;
                    else if (cur == prev - 79)  n_back    = n_back + 1;
                    else begin
                        n_bad = n_bad + 1;
                        if (n_bad <= 5)
                            $display("ERROR: played sample %0d right after %0d at %0.4f s",
                                     cur, prev, $realtime * 1.0e-9);
                    end
                    if (cur != prev + 1)
                        $display("  concealment step %0d -> %0d at %0.4f s",
                                 prev, cur, $realtime * 1.0e-9);
                    prev = cur;
                end
            end
        end
        d_ws_last = dac_lck;
    end

    // ---------------- link counters ----------------
    integer n_fcs = 0, n_vid_ok = 0;
    always @(posedge clk_b) begin
        if (ev_fcs) n_fcs = n_fcs + 1;
        if (frame_ok && !(u_udp_rx.cp_line == 7'd0)) n_vid_ok = n_vid_ok + 1;
    end

    // ---------------- run and verdict ----------------
    integer errors = 0;
    real    delay_ms;
    initial begin
        #200 arst_n = 1'b1;
        #(SIM_NS);

        delay_ms = 0.0;
        $display("--- tb_audio_link, scenario %0d ---", SCENARIO);
        $display("audio packets sent %0d, received %0d, lost %0d, concealed %0d",
                 cnt_sent, cnt_good, cnt_lost, cnt_filled);
        $display("video lines received %0d, frames hit on the wire: audio %0d, video %0d, FCS errors %0d",
                 n_vid_ok, n_aud_hit, n_vid_hit, n_fcs);
        $display("played %0d samples after lock: %0d in order, %0d concealed packets, %0d repeats",
                 played, steps_ok, fill_pkts, n_back);
        $display("jitter buffer level %0d, underruns %0d, mic FIFO overflow %0d",
                 level, underruns, tx_overflow);

        if (!locked)                      begin errors = errors + 1; $display("ERROR: playback never locked"); end
        if (played < 12000)               begin errors = errors + 1; $display("ERROR: too few samples played"); end
        if (n_bad != 0 || n_silent != 0)  begin errors = errors + 1; $display("ERROR: wrong or silent samples"); end
        if (underruns != 0)               begin errors = errors + 1; $display("ERROR: playback ran dry"); end
        if (tx_overflow)                  begin errors = errors + 1; $display("ERROR: mic FIFO overflowed"); end
        if (!playing)                     begin errors = errors + 1; $display("ERROR: not playing at the end"); end
        if (n_vid_ok < 900)               begin errors = errors + 1; $display("ERROR: video lines missing"); end
        if (SCENARIO == 0) begin
            if (cnt_lost != 0 || fill_pkts != 0 || n_back != 0 || n_fcs != 0)
                begin errors = errors + 1; $display("ERROR: losses on clean wires"); end
            if (cnt_good + 6 < cnt_sent)
                begin errors = errors + 1; $display("ERROR: audio packets missing"); end
        end else begin
            if (n_aud_hit != 3 || cnt_lost != 3 || cnt_filled != 3 || fill_pkts != 3 || n_back != 3)
                begin errors = errors + 1; $display("ERROR: the 3 lost audio packets were not all concealed"); end
            if (n_vid_hit == 0 || n_fcs != n_aud_hit + n_vid_hit)
                begin errors = errors + 1; $display("ERROR: fault injection did not work as planned"); end
        end

        if (errors == 0)
            $display("PASS: audio over the Ethernet/UDP link, scenario %0d", SCENARIO);
        else
            $display("FAIL: audio over the Ethernet/UDP link, scenario %0d, %0d errors", SCENARIO, errors);
        $finish;
    end
endmodule
