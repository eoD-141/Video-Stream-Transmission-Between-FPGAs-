`timescale 1ns/1ps
// audio_pkt_sink on its own. A writer model plays udp_ip_rx: for each packet
// it writes the 160 halves in order (with random pauses) and holds aud_seq.
// Packet with sequence s carries samples s*80 .. s*80+79, so the checker
// knows exactly what must come out of the sink, copies included.
// Cases, in this order:
//   1  packets 0..9 in order                       -> 10 packets out
//   2  packet 11 missing (one gap)                 -> 12 written twice
//   3  packets 14, 15 missing (two in a row)       -> 16 written three times
//   4  packets 18..22 missing (five, too many)     -> 23 written once
//   5  a packet with half 50 skipped (broken)      -> dropped, counted
//   6  jump to 65534 (counts as a fresh start), then 65535, 0, 1 -> no loss
//   7  1 -> 5 (3 lost, not filled), then back to 2 (sender reset) -> accepted
//   8  jitter buffer full while copying            -> overflow flag
module tb_audio_pkt_sink;
    reg clk = 0, rst_n = 0;
    always #10 clk = ~clk;

    reg         wr_en = 0;
    reg  [7:0]  wr_idx = 0;
    reg  [11:0] wr_half = 0;
    reg  [15:0] seq = 0;
    wire [23:0] smp_wdata;
    wire        smp_winc;
    reg         smp_wfull = 0;
    wire        pkt_good, overflow;
    wire [15:0] pkt_seq, cnt_good, cnt_lost, cnt_filled, cnt_broken;

    audio_pkt_sink #(.N(80), .MAX_FILL(2'd2)) dut (
        .clk(clk), .rst_n(rst_n),
        .aud_wr_en(wr_en), .aud_wr_idx(wr_idx), .aud_wr_half(wr_half), .aud_seq(seq),
        .smp_wdata(smp_wdata), .smp_winc(smp_winc), .smp_wfull(smp_wfull),
        .pkt_good(pkt_good), .pkt_seq(pkt_seq),
        .cnt_good(cnt_good), .cnt_lost(cnt_lost), .cnt_filled(cnt_filled),
        .cnt_broken(cnt_broken), .overflow(overflow));

    function [23:0] smp;                       // sample k of packet s
        input [15:0] s;
        input integer k;
        reg [31:0] p;
        begin p = (s * 80 + k) * 32'h9E3779B1; smp = p[23:0]; end
    endfunction

    // ---------------- expected output queue ----------------
    reg [23:0] expq [0:8191];
    integer    eh = 0, et = 0, errors = 0;
    task expect_pkt;                           // packet s, written n times
        input [15:0] s;
        input integer n;
        integer r, k;
        begin
            for (r = 0; r < n; r = r + 1)
                for (k = 0; k < 80; k = k + 1) begin
                    expq[et] = smp(s, k);
                    et = et + 1;
                end
        end
    endtask

    always @(posedge clk) if (smp_winc) begin
        if (eh >= et) begin
            errors = errors + 1;
            if (errors < 6) $display("ERROR: extra sample %h", smp_wdata);
        end else begin
            if (smp_wdata !== expq[eh]) begin
                errors = errors + 1;
                if (errors < 6) $display("ERROR: output %0d is %h, expected %h", eh, smp_wdata, expq[eh]);
            end
            eh = eh + 1;
        end
    end

    // ---------------- writer (udp_ip_rx model) ----------------
    task send;                                 // skip_half = 999: none skipped
        input [15:0] s;
        input integer skip_half;
        integer i;
        reg [23:0] v;
        begin
            seq = s;
            for (i = 0; i < 160; i = i + 1) begin
                if (i != skip_half) begin
                    v = smp(s, i / 2);
                    @(negedge clk);
                    wr_en   = 1'b1;
                    wr_idx  = i;
                    wr_half = (i % 2 == 0) ? v[23:12] : v[11:0];
                    @(negedge clk);
                    wr_en   = 1'b0;
                    if ($urandom % 10 == 0) repeat ($urandom % 5) @(negedge clk);
                end
            end
            repeat (300) @(negedge clk);       // next packet comes much later
        end
    endtask

    task check;
        input [255:0] what;
        input [15:0] good, lost, filled, broken;
        begin
            repeat (300) @(negedge clk);
            if (cnt_good !== good || cnt_lost !== lost || cnt_filled !== filled || cnt_broken !== broken) begin
                errors = errors + 1;
                $display("ERROR after %0s: good %0d lost %0d filled %0d broken %0d, expected %0d %0d %0d %0d",
                         what, cnt_good, cnt_lost, cnt_filled, cnt_broken, good, lost, filled, broken);
            end
            if (eh != et) begin
                errors = errors + 1;
                $display("ERROR after %0s: %0d samples out, expected %0d", what, eh, et);
            end
        end
    endtask

    integer s;
    initial begin
        #100 rst_n = 1;
        for (s = 0; s <= 9; s = s + 1) begin expect_pkt(s, 1); send(s, 999); end
        check("1 in order", 10, 0, 0, 0);
        expect_pkt(10, 1); send(10, 999);
        expect_pkt(12, 2); send(12, 999);
        check("2 one missing", 12, 1, 1, 0);
        expect_pkt(13, 1); send(13, 999);
        expect_pkt(16, 3); send(16, 999);
        check("3 two missing", 14, 3, 3, 0);
        expect_pkt(17, 1); send(17, 999);
        expect_pkt(23, 1); send(23, 999);
        check("4 five missing", 16, 8, 3, 0);
        send(24, 50);                                      // broken, dropped
        check("5 broken packet", 16, 8, 3, 1);
        expect_pkt(25, 2); send(25, 999);                  // 24 counts as missing
        check("5b after broken", 17, 9, 4, 1);
        expect_pkt(16'd65534, 1); send(16'd65534, 999);    // far jump = backwards: fresh start
        expect_pkt(16'd65535, 1); send(16'd65535, 999);
        expect_pkt(16'd0, 1); send(16'd0, 999);
        expect_pkt(16'd1, 1); send(16'd1, 999);
        check("6 wrap", 21, 9, 4, 1);
        expect_pkt(16'd5, 1); send(16'd5, 999);            // forward gap of 3: lost, not filled
        expect_pkt(16'd2, 1); send(16'd2, 999);            // backwards: sender reset
        expect_pkt(16'd3, 1); send(16'd3, 999);
        check("7 sender reset", 24, 12, 4, 1);
        smp_wfull = 1'b1;
        expect_pkt(16'd4, 1); send(16'd4, 999);
        repeat (300) @(negedge clk);
        if (!overflow) begin errors = errors + 1; $display("ERROR: overflow not flagged"); end

        if (errors == 0)
            $display("PASS: audio_pkt_sink, in order, 1/2/5 missing, broken, wrap, reset, overflow");
        else
            $display("FAIL: audio_pkt_sink, %0d errors", errors);
        $finish;
    end
endmodule
