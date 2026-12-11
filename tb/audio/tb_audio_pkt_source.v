`timescale 1ns/1ps
// audio_pkt_source with the real sample FIFO in front of it.
// Samples arrive faster than real life (one every 40 clocks) so many packets
// fit in a short run. A reader model plays udp_ip_tx: it waits a random
// time, takes the packet, then reads the 160 halves with random pauses,
// starting either on the taken clock or one clock after it (both must work).
// Checks: every sample of every packet, in order, none lost or repeated;
// the halves split as {sample[23:12], sample[11:0]}; sequence numbers count
// 0, 1, 2 ...; a slow reader never sees its packet change under it.
module tb_audio_pkt_source;
    reg clk = 0, rst_n = 0;
    always #10 clk = ~clk;

    // ---------------- sample FIFO ----------------
    reg         winc = 0;
    reg  [23:0] wdata = 0;
    wire        wfull, rempty, rinc, rvalid;
    wire [23:0] rdata;
    wire [8:0]  count;
    sync_fifo #(.DW(24), .AW(8)) u_fifo (
        .clk(clk), .rst_n(rst_n), .winc(winc), .wdata(wdata), .wfull(wfull),
        .rinc(rinc), .rdata(rdata), .rvalid(rvalid), .rempty(rempty), .count(count));

    // ---------------- source ----------------
    wire        aud_ready;
    wire [15:0] aud_seq, cnt_sent;
    reg         aud_taken = 0;
    reg  [7:0]  rd_addr = 0;
    wire [11:0] rd_half;
    audio_pkt_source #(.N(80)) dut (
        .clk(clk), .rst_n(rst_n),
        .smp_avail(count), .smp_rinc(rinc), .smp_rdata(rdata), .smp_rvalid(rvalid),
        .aud_ready(aud_ready), .aud_seq(aud_seq), .aud_taken(aud_taken),
        .aud_rd_addr(rd_addr), .aud_rd_half(rd_half), .cnt_sent(cnt_sent));

    function [23:0] smp;                  // sample number n
        input integer n;
        reg [31:0] p;
        begin p = n * 32'h9E3779B1; smp = p[23:0]; end
    endfunction

    // ---------------- writer: one sample every 40 clocks ----------------
    integer n_wr = 0, overflow = 0;
    always @(posedge clk) begin
        winc <= 1'b0;
        if (rst_n && ($time / 20) % 40 == 0) begin
            winc  <= 1'b1;
            wdata <= smp(n_wr);
            if (wfull) overflow = overflow + 1;
            n_wr = n_wr + 1;
        end
    end

    // ---------------- reader (udp_ip_tx model) ----------------
    integer errors = 0, pkts = 0, n_exp = 0, i, w, same_clk;
    reg [15:0] seq_got;
    reg [11:0] hi;
    initial begin
        #100 rst_n = 1;
        while (pkts < 40) begin
            @(posedge clk);
            if (aud_ready) begin
                repeat ($urandom % 2500) @(posedge clk);     // link busy; often a backlog builds
                seq_got = aud_seq;
                if (seq_got != pkts) begin
                    errors = errors + 1;
                    $display("ERROR: packet %0d has sequence %0d", pkts, seq_got);
                end
                same_clk = $urandom % 2;
                // taken pulse; first read on the same clock or the next one
                aud_taken <= 1'b1;
                if (same_clk) rd_addr <= 8'd0;
                @(posedge clk);
                aud_taken <= 1'b0;
                if (same_clk) begin                      // read issued on the taken clock
                    @(negedge clk);
                    if (rd_half !== smp(n_exp) >> 12) begin
                        errors = errors + 1;
                        $display("ERROR: read on the taken clock gave %h", rd_half);
                    end
                end
                for (i = 0; i < 160; i = i + 1) begin
                    rd_addr <= i;
                    @(posedge clk);                      // address seen here
                    @(negedge clk);                      // data valid after it
                    if (i % 2 == 0) hi = rd_half;
                    else if ({hi, rd_half} !== smp(n_exp)) begin
                        errors = errors + 1;
                        if (errors < 6)
                            $display("ERROR: packet %0d sample %0d is %h, expected %h",
                                     pkts, i / 2, {hi, rd_half}, smp(n_exp));
                        n_exp = n_exp + 1;
                    end else begin
                        n_exp = n_exp + 1;
                    end
                    // slow reader: pauses up to 120 clocks (2 to 3 new samples)
                    if ($urandom % 8 == 0) begin
                        w = $urandom % 120;
                        repeat (w) @(posedge clk);
                    end
                end
                pkts = pkts + 1;
            end
        end
        if (overflow != 0) begin errors = errors + 1; $display("ERROR: FIFO overflow"); end
        if (cnt_sent != 40) begin errors = errors + 1; $display("ERROR: cnt_sent = %0d", cnt_sent); end
        if (errors == 0)
            $display("PASS: audio_pkt_source, 40 packets, 3200 samples in order, split and sequence correct");
        else
            $display("FAIL: audio_pkt_source, %0d errors", errors);
        $finish;
    end
endmodule
