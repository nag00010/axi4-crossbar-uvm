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
 * ARBITER: chooses ONE winner when several requesters want the same resource.
 *
 * Used in the crossbar in two places, always with round-robin, blocking-until-acknowledge and
 * lowest-index-first settings:
 *   - one per SUBORDINATE port, PORTS = S_COUNT: which manager may send its AW (or AR) next;
 *   - one per MANAGER port, PORTS = M_COUNT + 1: which response (B or R) goes back next - one
 *     input per subordinate plus one for the crossbar's DECERR responder.
 *
 * How round-robin works here (2 ports, both always requesting):
 *   grant 0 -> mask now favours ports above 0 -> grant 1 -> mask favours nobody -> back to the
 *   lowest requester -> grant 0 -> ...   so the grants ALTERNATE (no starvation).
 * After reset the mask is empty, so port 0 wins the first tie.
 *
 * Timing: the decision is registered - a request seen in one clock cycle is granted in the next.
 * With ARB_BLOCK + ARB_BLOCK_ACK the grant is HELD until the winner's acknowledge (its handshake);
 * only then does the arbiter pick again.
 */
module arbiter #
(
    // PORTS                 : number of requesters
    // ARB_TYPE_ROUND_ROBIN  : 1 = round-robin (rotate the priority after each grant); 0 = fixed priority
    // ARB_BLOCK             : 1 = keep the grant until the winner is finished; 0 = re-decide every cycle
    // ARB_BLOCK_ACK         : with ARB_BLOCK, 1 = "finished" means its acknowledge input pulses;
    //                         0 = "finished" means it drops its request
    // ARB_LSB_HIGH_PRIORITY : 1 = on a tie the LOWEST index wins (port 0 first); 0 = highest index wins
    // The crossbar uses: ROUND_ROBIN = 1, BLOCK = 1, BLOCK_ACK = 1, LSB_HIGH_PRIORITY = 1.
    parameter PORTS = 4,
    // select round robin arbitration
    parameter ARB_TYPE_ROUND_ROBIN = 0,
    // blocking arbiter enable
    parameter ARB_BLOCK = 0,
    // block on acknowledge assert when nonzero, request deassert when 0
    parameter ARB_BLOCK_ACK = 1,
    // LSB priority selection
    parameter ARB_LSB_HIGH_PRIORITY = 0
)
(
    input  wire                     clk,
    input  wire                     rst,

    // INPUTS (from the crossbar logic): one request bit per requester; acknowledge bit = "my granted
    // transfer just completed" (the AW/AR or B/R handshake).
    input  wire [PORTS-1:0]         request,
    input  wire [PORTS-1:0]         acknowledge,

    // OUTPUTS: grant = one-hot winner (bit k set = port k wins); grant_valid = there is a winner;
    // grant_encoded = the winner's number, used by the crossbar to drive its muxes.
    output wire [PORTS-1:0]         grant,
    output wire                     grant_valid,
    output wire [$clog2(PORTS)-1:0] grant_encoded
);

// All outputs come straight from registers, so a decision appears one clock after the requests.
reg [PORTS-1:0] grant_reg = 0, grant_next;
reg grant_valid_reg = 0, grant_valid_next;
reg [$clog2(PORTS)-1:0] grant_encoded_reg = 0, grant_encoded_next;

assign grant_valid = grant_valid_reg;
assign grant = grant_reg;
assign grant_encoded = grant_encoded_reg;

// ENCODER 1 (plain): looks at ALL requests and finds the lowest-numbered one.
//   request_valid = somebody is requesting, request_index / request_mask = who (number / one-hot).
wire request_valid;
wire [$clog2(PORTS)-1:0] request_index;
wire [PORTS-1:0] request_mask;

priority_encoder #(
    .WIDTH(PORTS),
    .LSB_HIGH_PRIORITY(ARB_LSB_HIGH_PRIORITY)
)
priority_encoder_inst (
    .input_unencoded(request),
    .output_valid(request_valid),
    .output_encoded(request_index),
    .output_unencoded(request_mask)
);

// ROUND-ROBIN MASK: after port k wins, mask_reg has 1s only ABOVE k (ports k+1, k+2, ...).
// ENCODER 2 (masked): finds the lowest-numbered request among those ports, i.e. the next port
// "after" the last winner. If nobody above k is requesting, encoder 1 is used (wrap around).
reg [PORTS-1:0] mask_reg = 0, mask_next;

wire masked_request_valid;
wire [$clog2(PORTS)-1:0] masked_request_index;
wire [PORTS-1:0] masked_request_mask;

priority_encoder #(
    .WIDTH(PORTS),
    .LSB_HIGH_PRIORITY(ARB_LSB_HIGH_PRIORITY)
)
priority_encoder_masked (
    .input_unencoded(request & mask_reg),
    .output_valid(masked_request_valid),
    .output_encoded(masked_request_index),
    .output_unencoded(masked_request_mask)
);

// ---------------- DECISION LOGIC ----------------
// Default: no grant. Then, in order of priority:
//   1. (ARB_BLOCK, not ACK mode) winner still requesting   -> keep the grant   [not used here]
//   2. (ARB_BLOCK, ACK mode) winner not acknowledged yet   -> keep the grant   [used here]
//   3. otherwise, if anybody requests                     -> choose a new winner
always @* begin
    grant_next = 0;
    grant_valid_next = 0;
    grant_encoded_next = 0;
    mask_next = mask_reg;

    if (ARB_BLOCK && !ARB_BLOCK_ACK && grant_reg & request) begin
        // granted request still asserted; hold it
        grant_valid_next = grant_valid_reg;
        grant_next = grant_reg;
        grant_encoded_next = grant_encoded_reg;
    end else if (ARB_BLOCK && ARB_BLOCK_ACK && grant_valid && !(grant_reg & acknowledge)) begin
        // granted request not yet acknowledged; hold it
        grant_valid_next = grant_valid_reg;
        grant_next = grant_reg;
        grant_encoded_next = grant_encoded_reg;
    end else if (request_valid) begin
        // ROUND-ROBIN: prefer the next port after the last winner (masked encoder); if there is none,
        // wrap around to the lowest requester (plain encoder). Either way, move the mask to just above
        // the new winner. Example with 2 ports: winner 0 -> mask = 2'b10; winner 1 -> mask = 2'b00.
        if (ARB_TYPE_ROUND_ROBIN) begin
            if (masked_request_valid) begin
                grant_valid_next = 1;
                grant_next = masked_request_mask;
                grant_encoded_next = masked_request_index;
                if (ARB_LSB_HIGH_PRIORITY) begin
                    mask_next = {PORTS{1'b1}} << (masked_request_index + 1);
                end else begin
                    mask_next = {PORTS{1'b1}} >> (PORTS - masked_request_index);
                end
            end else begin
                grant_valid_next = 1;
                grant_next = request_mask;
                grant_encoded_next = request_index;
                if (ARB_LSB_HIGH_PRIORITY) begin
                    mask_next = {PORTS{1'b1}} << (request_index + 1);
                end else begin
                    mask_next = {PORTS{1'b1}} >> (PORTS - request_index);
                end
            end
        end else begin
            grant_valid_next = 1;
            grant_next = request_mask;
            grant_encoded_next = request_index;
        end
    end
end

// REGISTERS: synchronous reset clears the grant and the mask (so port 0 wins the first tie).
always @(posedge clk) begin
    if (rst) begin
        grant_reg <= 0;
        grant_valid_reg <= 0;
        grant_encoded_reg <= 0;
        mask_reg <= 0;
    end else begin
        grant_reg <= grant_next;
        grant_valid_reg <= grant_valid_next;
        grant_encoded_reg <= grant_encoded_next;
        mask_reg <= mask_next;
    end
end

endmodule

`resetall
