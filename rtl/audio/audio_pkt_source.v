`timescale 1ns/1ps
// Audio packet source for the Ethernet/UDP link (Board A side).
//
// Takes mic samples from the sample FIFO and offers them to the video team's
// udp_ip_tx as one 240 byte payload: 80 samples of 24 bits. udp_ip_tx reads
// 12 bit "pixels", two per 3 bytes, so each sample is read as two halves:
//   half 2k   = sample k [23:12]
//   half 2k+1 = sample k [11:0]
// and the bytes on the wire are the sample MSB first, as before.
//
// Two packet buffers of 80 samples:
//   one is being sent (udp_ip_tx reads it after taking the packet),
//   the other is loaded from the FIFO and then offered (aud_ready).
// A buffer stops being "sent" when the next audio packet is taken, because
// udp_ip_tx only takes a new packet after it has finished the last one.
// While a packet is offered and not taken yet, new samples simply wait in
// the FIFO (256 samples = 3 packets of slack).
//
// Interface to the arbiter / udp_ip_tx (all on clk, the 50 MHz clk_sys):
//   aud_ready    a packet is waiting
//   aud_seq      its sequence number (goes in the frame_id header field)
//   aud_taken    one clock pulse: udp_ip_tx latched the packet
//   aud_rd_addr  half sample 0..159 (= udp_ip_tx rd_addr with line_num 0)
//   aud_rd_half  that half sample, one clock later
module audio_pkt_source #(
    parameter N = 80                     // samples per packet
)(
    input  wire        clk,
    input  wire        rst_n,
    // sample FIFO read side
    input  wire [8:0]  smp_avail,        // samples waiting (FIFO count)
    output reg         smp_rinc,         // read one sample
    input  wire [23:0] smp_rdata,
    input  wire        smp_rvalid,
    // to the arbiter / udp_ip_tx
    output reg         aud_ready,
    output reg  [15:0] aud_seq,
    input  wire        aud_taken,
    input  wire [7:0]  aud_rd_addr,
    output wire [11:0] aud_rd_half,
    // status
    output reg  [15:0] cnt_sent          // packets taken (stops at 65535)
);
    // ---------------- packet memory: buffer b uses words b*N .. b*N+N-1 -----
    reg [23:0] mem [0:2*N-1];

    reg        send_buf;                 // buffer udp_ip_tx is reading
    reg        ready_buf;                // buffer being offered
    reg        loading;
    reg        load_buf;
    reg [6:0]  n_req;                    // FIFO reads issued for this load
    reg [6:0]  n_got;                    // samples written for this load

    // write port
    always @(posedge clk) begin
        if (smp_rvalid && loading)
            mem[(load_buf ? N : 0) + n_got] <= smp_rdata;
    end

    // read port: one clock latency, then pick the half.
    // During the aud_taken clock the packet just taken is already the one
    // read, so a reader may start on the same clock as its taken pulse.
    reg [23:0] q;
    reg        half_lo;
    wire       rd_buf = (aud_taken && aud_ready) ? ready_buf : send_buf;
    always @(posedge clk) begin
        q       <= mem[(rd_buf ? N : 0) + aud_rd_addr[7:1]];
        half_lo <= aud_rd_addr[0];
    end
    assign aud_rd_half = half_lo ? q[11:0] : q[23:12];

    // ---------------- control ----------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aud_ready <= 1'b0;
            aud_seq   <= 16'd0;
            send_buf  <= 1'b1;               // so the first load goes to buffer 0
            ready_buf <= 1'b0;
            loading   <= 1'b0;
            load_buf  <= 1'b0;
            n_req     <= 7'd0;
            n_got     <= 7'd0;
            smp_rinc  <= 1'b0;
            cnt_sent  <= 16'd0;
        end else begin
            smp_rinc <= 1'b0;

            // offered packet taken: it becomes the one being sent
            if (aud_taken && aud_ready) begin
                aud_ready <= 1'b0;
                send_buf  <= ready_buf;
                aud_seq   <= aud_seq + 16'd1;
                if (cnt_sent != 16'hFFFF) cnt_sent <= cnt_sent + 16'd1;
            end

            // start loading the free buffer when a whole packet is waiting
            if (!loading && !aud_ready && smp_avail >= N) begin
                loading  <= 1'b1;
                load_buf <= ~send_buf;
                n_req    <= 7'd0;
                n_got    <= 7'd0;
            end

            // read N samples from the FIFO, one per clock
            if (loading && n_req != N) begin
                smp_rinc <= 1'b1;
                n_req    <= n_req + 7'd1;
            end
            if (loading && smp_rvalid) begin
                if (n_got == N - 1) begin
                    loading   <= 1'b0;
                    aud_ready <= 1'b1;
                    ready_buf <= load_buf;
                end
                n_got <= n_got + 7'd1;
            end
        end
    end
endmodule
