`timescale 1ns/1ps
// Single-clock FIFO. Each board runs everything on its own 50 MHz clock,
// so no clock-crossing FIFO is needed anywhere in the design.
// Read is registered: data appears on rdata one cycle after rinc, flagged by rvalid.
// count is the exact number of words stored.
module sync_fifo #(
    parameter DW = 24,   // data width in bits
    parameter AW = 10    // address width, depth = 2**AW words
)(
    input  wire          clk,
    input  wire          rst_n,
    // write side
    input  wire          winc,     // write request, ignored when full
    input  wire [DW-1:0] wdata,
    output wire          wfull,
    // read side
    input  wire          rinc,     // read request, ignored when empty
    output reg  [DW-1:0] rdata,
    output reg           rvalid,   // rdata holds a new word this cycle
    output wire          rempty,
    output reg  [AW:0]   count     // words stored
);
    localparam [AW:0] DEPTH = {1'b1, {AW{1'b0}}};   // 2**AW

    reg [DW-1:0] mem [0:(1<<AW)-1];
    reg [AW-1:0] wptr, rptr;

    wire do_w = winc & ~wfull;
    wire do_r = rinc & ~rempty;

    assign wfull  = (count == DEPTH);
    assign rempty = (count == {(AW+1){1'b0}});

    // Memory (becomes a block RAM). A read and a write never use the same
    // address in the same cycle: that would need the FIFO empty or full.
    always @(posedge clk) begin
        if (do_w) mem[wptr] <= wdata;
    end

    always @(posedge clk) begin
        if (do_r) rdata <= mem[rptr];
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wptr   <= {AW{1'b0}};
            rptr   <= {AW{1'b0}};
            count  <= {(AW+1){1'b0}};
            rvalid <= 1'b0;
        end else begin
            rvalid <= do_r;
            if (do_w) wptr <= wptr + 1'b1;
            if (do_r) rptr <= rptr + 1'b1;
            case ({do_w, do_r})
                2'b10:   count <= count + 1'b1;
                2'b01:   count <= count - 1'b1;
                default: count <= count;
            endcase
        end
    end
endmodule
