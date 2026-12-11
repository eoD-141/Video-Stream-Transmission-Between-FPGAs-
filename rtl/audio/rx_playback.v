`timescale 1ns/1ps
// Receiving-board playback: reads the jitter buffer, drives the I2S DAC,
// and steers the playback rate so the buffer stays at its target level.
// Starts after START_LEVEL samples are buffered. Once per 120 frames it
// averages the buffer level and runs a PI controller on the rate.
// rate_adj is the step offset: ppm = rate_adj / 536.87.
//
// Hardware settings: the cushion is three packets (start at 360, hold an
// average of 300), so one lost packet still leaves about 120 samples in the
// buffer while the parser fills the gap. The level error fed to the
// controller is limited to +/-16 samples, so a lost packet only nudges the
// rate briefly instead of throwing it to the 5000 ppm limit. Normal clock
// tracking is unchanged (checked in a model up to 3000 ppm of mismatch).
module rx_playback #(
    parameter [10:0] START_LEVEL = 11'd360,  // samples buffered before playing
    parameter [10:0] TARGET_AVG  = 11'd300,  // average level to hold
    parameter        CONTROL     = 1         // 0 = fixed rate, for comparison
)(
    input  wire               clk,           // FPGA-2 board clock
    input  wire               rst_n,
    // jitter buffer read side
    input  wire [10:0]        level,         // FIFO rcount
    input  wire               rempty,
    output wire               rinc,
    input  wire [23:0]        rdata,
    input  wire               rvalid,
    // I2S DAC
    output wire               bclk,
    output wire               ws,
    output wire               dac_sd,
    // status
    output reg                playing,
    output reg  [15:0]        underruns,
    output reg  [10:0]        avg_level,
    output reg  signed [31:0] rate_adj
);
    localparam [31:0]        STEP_NOM = 32'd536870912;  // 2^29, nominal rate
    localparam signed [31:0] KP  = 32'sd107374;         // 200 ppm per sample of error
    localparam signed [31:0] KI  = 32'sd537;            // 1 ppm per sample per update
    localparam signed [31:0] LIM = 32'sd2684355;        // limit: +/- 5000 ppm
    localparam signed [11:0] EMAX = 12'sd16;            // level error limit, samples

    function signed [31:0] clamp;
        input signed [31:0] x;
        begin
            if (x > LIM)       clamp = LIM;
            else if (x < -LIM) clamp = -LIM;
            else               clamp = x;
        end
    endfunction

    // ---------------- clock generator and DAC transmitter ----------------
    reg  [31:0] step;
    wire        bclk_rise, bclk_fall;
    wire [5:0]  bit_idx;

    i2s_clkgen_nco u_clk (
        .clk(clk), .rst_n(rst_n), .step(step),
        .bclk(bclk), .ws(ws), .bclk_rise(bclk_rise),
        .bclk_fall(bclk_fall), .bit_idx(bit_idx)
    );

    reg  [23:0] next_sample;
    wire        taken;

    i2s_tx u_tx (
        .clk(clk), .rst_n(rst_n), .bclk_fall(bclk_fall), .bit_idx(bit_idx),
        .sample_in(next_sample), .sample_taken(taken), .sd(dac_sd)
    );

    assign rinc = taken & playing & ~rempty;

    // ---------------- controller registers ----------------
    reg  [16:0]        lsum;       // sum of levels over 120 frames
    reg  [6:0]         fcnt;
    reg  [2:0]         upd;        // update pipeline stages
    reg  [26:0]        prod_avg;
    reg  signed [11:0] err;
    reg  signed [31:0] p_term, i_new, integ;

    wire signed [11:0] diff = $signed({1'b0, prod_avg[25:15]}) - $signed({1'b0, TARGET_AVG});

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            step        <= STEP_NOM;
            next_sample <= 24'd0;
            playing     <= 1'b0;
            underruns   <= 16'd0;
            avg_level   <= 11'd0;
            rate_adj    <= 32'sd0;
            lsum        <= 17'd0;
            fcnt        <= 7'd0;
            upd         <= 3'd0;
            prod_avg    <= 27'd0;
            err         <= 12'sd0;
            p_term      <= 32'sd0;
            i_new       <= 32'sd0;
            integ       <= 32'sd0;
        end else begin
            // ---- playback ----
            if (rvalid)        next_sample <= rdata;
            else if (!playing) next_sample <= 24'd0;

            if (!playing) begin
                if (level >= START_LEVEL) playing <= 1'b1;   // cushion is ready
            end else if (taken && rempty) begin               // ran dry
                underruns   <= underruns + 16'd1;
                playing     <= 1'b0;
                next_sample <= 24'd0;
            end

            // ---- average the buffer level over 120 frames ----
            upd <= {upd[1:0], 1'b0};
            if (!playing) begin
                lsum <= 17'd0;
                fcnt <= 7'd0;
            end else if (taken) begin
                if (fcnt == 7'd119) begin
                    prod_avg <= (lsum + level) * 27'd273;    // x 273/32768 = /120
                    lsum     <= 17'd0;
                    fcnt     <= 7'd0;
                    upd[0]   <= 1'b1;
                end else begin
                    lsum <= lsum + level;
                    fcnt <= fcnt + 7'd1;
                end
            end

            // ---- PI controller, in three pipeline steps ----
            if (upd[0]) begin
                avg_level <= prod_avg[25:15];
                if (diff > EMAX)       err <= EMAX;
                else if (diff < -EMAX) err <= -EMAX;
                else                   err <= diff;
            end
            if (upd[1]) begin
                p_term <= err * KP;
                i_new  <= clamp(integ + err * KI);
            end
            if (upd[2]) begin
                integ    <= i_new;
                rate_adj <= clamp(p_term + i_new);
                if (CONTROL) step <= STEP_NOM + clamp(p_term + i_new);
            end
        end
    end
endmodule