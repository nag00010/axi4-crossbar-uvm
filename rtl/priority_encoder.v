/*

Copyright (c) 2014-2021 Alex Forencich

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
THE SOFTWARE.

*/

// Language: Verilog 2001

`resetall
`timescale 1ns / 1ps
`default_nettype none

/*
 * PRIORITY ENCODER: given a set of request bits, returns the index of the highest-priority
 * bit that is set. Used twice inside arbiter.v (plain and masked requests).
 *
 * Example (WIDTH = 4, LSB_HIGH_PRIORITY = 1, i.e. bit 0 wins):
 *   input 4'b0110 -> output_valid = 1, output_encoded = 1, output_unencoded = 4'b0010
 *   input 4'b0000 -> output_valid = 0 (the other outputs must then be ignored)
 *
 * It is pure combinational logic built as a binary TREE: pairs of bits are compared first, then
 * pairs of pairs, and so on, so the delay grows with log2(WIDTH) instead of WIDTH.
 */
module priority_encoder #
(
    // WIDTH             : number of input bits (= arbiter PORTS: 2 for the AW/AR arbiters, 3 for the
    //                     B/R arbiters in a 2x2 crossbar)
    // LSB_HIGH_PRIORITY : 1 = bit 0 has the highest priority (used by the crossbar); 0 = top bit wins
    parameter WIDTH = 4,
    // LSB priority selection
    parameter LSB_HIGH_PRIORITY = 0
)
(
    // input_unencoded  : the request bits
    // output_valid     : 1 if any input bit is set
    // output_encoded   : index of the winning bit (binary number)
    // output_unencoded : the winning bit as a one-hot vector
    input  wire [WIDTH-1:0]         input_unencoded,
    output wire                     output_valid,
    output wire [$clog2(WIDTH)-1:0] output_encoded,
    output wire [WIDTH-1:0]         output_unencoded
);

// LEVELS = depth of the tree; W = WIDTH rounded up to a power of two. The input is padded with
// zeros up to W bits so the tree is always complete (e.g. 3 inputs -> padded to 4).
// stage_valid[l] / stage_enc[l] hold the partial results of tree level l.
parameter LEVELS = WIDTH > 2 ? $clog2(WIDTH) : 1;
parameter W = 2**LEVELS;

// pad input to even power of two
wire [W-1:0] input_padded = {{W-WIDTH{1'b0}}, input_unencoded};

wire [W/2-1:0] stage_valid[LEVELS-1:0];
wire [W/2-1:0] stage_enc[LEVELS-1:0];

generate
    genvar l, n;

    // LEVEL 0: look at each PAIR of input bits (2n, 2n+1):
    //   valid = either bit set; encoded bit = which one wins inside the pair
    //   (LSB priority: 0 if bit 2n is set, otherwise 1).
    // process input bits; generate valid bit and encoded bit for each pair
    for (n = 0; n < W/2; n = n + 1) begin : loop_in
        assign stage_valid[0][n] = |input_padded[n*2+1:n*2];
        if (LSB_HIGH_PRIORITY) begin
            // bit 0 is highest priority
            assign stage_enc[0][n] = !input_padded[n*2+0];
        end else begin
            // bit 0 is lowest priority
            assign stage_enc[0][n] = input_padded[n*2+1];
        end
    end

    // LEVELS 1..: combine pairs of results from the level below. The winner is the left (lower)
    // half if it has any request, otherwise the right half; one more index bit is added each level
    // (0 = lower half, 1 = upper half). Index bits therefore build up from LSB to MSB.
    // compress down to single valid bit and encoded bus
    for (l = 1; l < LEVELS; l = l + 1) begin : loop_levels
        for (n = 0; n < W/(2*2**l); n = n + 1) begin : loop_compress
            assign stage_valid[l][n] = |stage_valid[l-1][n*2+1:n*2];
            if (LSB_HIGH_PRIORITY) begin
                // bit 0 is highest priority
                assign stage_enc[l][(n+1)*(l+1)-1:n*(l+1)] = stage_valid[l-1][n*2+0] ? {1'b0, stage_enc[l-1][(n*2+1)*l-1:(n*2+0)*l]} : {1'b1, stage_enc[l-1][(n*2+2)*l-1:(n*2+1)*l]};
            end else begin
                // bit 0 is lowest priority
                assign stage_enc[l][(n+1)*(l+1)-1:n*(l+1)] = stage_valid[l-1][n*2+1] ? {1'b1, stage_enc[l-1][(n*2+2)*l-1:(n*2+1)*l]} : {1'b0, stage_enc[l-1][(n*2+1)*l-1:(n*2+0)*l]};
            end
        end
    end
endgenerate

// The top of the tree is the answer. output_unencoded = 1 << index (one-hot). Note it is not
// gated by output_valid, so when nothing is requested it still shows a bit (with LSB priority the
// index works out to all 1s, e.g. 4'b1000 for 4 inputs) - callers must check
// output_valid first (arbiter.v does).
assign output_valid = stage_valid[LEVELS-1];
assign output_encoded = stage_enc[LEVELS-1];
assign output_unencoded = 1 << output_encoded;

endmodule

`resetall
