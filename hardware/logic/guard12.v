// SPDX-License-Identifier: GPL-3.0-or-later
// Experimental synchronous contracts at external module boundaries.
// No vendor primitives, pin assignments, reset conditioner or CDC credit.
`timescale 1ns/1ps
`default_nettype none

module ot12_frame(
    input wire tick, reset_n, arm, health, mon_allow, done_tgl, window_in,
    output wire frame_ok, fault
);
    localparam WAIT_LOW=2'd0, WAIT_ARM=2'd1, RUN=2'd2, LOCK=2'd3;
    reg [1:0] state;
    reg [5:0] phase;
    reg previous, seen, open_q;
    wire valid = health && mon_allow;
    wire edge_seen = previous ^ done_tgl;
    wire outside = (phase < 2) || (phase > 31);
    wire missing = (phase >= 31) && !(seen || edge_seen);
    wire wrong_window = (window_in && phase >= 4 && phase <= 26) || (!window_in && phase == 34);
    wire rejected = arm || !valid || wrong_window || (edge_seen && (seen || outside)) || missing || phase >= 50;
    assign fault = state == LOCK;
    assign frame_ok = reset_n && valid && !arm && (state == RUN) && open_q;

    always @(posedge tick or negedge reset_n) begin
        if (!reset_n) begin
            state <= WAIT_LOW;
            phase <= 0;
            previous <= 0;
            seen <= 0;
            open_q <= 0;
        end else begin
            open_q <= 0;
            case (state)
                WAIT_LOW: if (valid && !arm) begin
                    previous <= done_tgl;
                    state <= WAIT_ARM;
                end
                WAIT_ARM: if (!valid) state <= WAIT_LOW;
                          else if (edge_seen) state <= LOCK;
                          else if (arm) state <= RUN;
                RUN: if (rejected) state <= LOCK;
                     else begin
                         phase <= phase == 49 ? 0 : phase + 1'b1;
                         previous <= done_tgl;
                         seen <= phase != 49 && (seen || edge_seen);
                         open_q <= seen && (phase >= 32) && (phase <= 34);
                     end
                default: state <= LOCK;
            endcase
        end
    end

`ifdef FORMAL
    reg history_valid = 0;
    always @(posedge tick) begin
        history_valid <= 1;
        if (history_valid && reset_n && $past(reset_n)) begin
            if ($past(fault)) assert(fault && !frame_ok);
            if ($past(state == RUN && rejected)) assert(fault);
            if ($past(state == RUN && !rejected && phase == 49)) assert(!seen && phase == 0);
            if ($past(state == RUN && !rejected && phase == 31)) assert(seen);
            if (frame_ok) begin
                assert($past(state == RUN && !rejected && seen && phase >= 32 && phase <= 34));
                assert(seen && phase >= 33 && phase <= 35);
            end
            if ($past(state == WAIT_LOW)) assert(state != RUN);
        end
    end
    always @* if (frame_ok) assert(reset_n && valid && !arm && !fault);
`endif
endmodule

module ot12_window(
    input wire watch_tick, reset_n, arm, observed,
    output wire window_ok, win_fault
);
    localparam WAIT_LOW=2'd0, WAIT_ARM=2'd1, RUN=2'd2, LOCK=2'd3;
    reg [1:0] state;
    reg [5:0] phase;
    reg open_q;
    wire stale = (observed && phase >= 4 && phase <= 26) || (!observed && phase == 34);
    assign win_fault = state == LOCK;
    assign window_ok = reset_n && !arm && state == RUN && open_q;
    always @(posedge watch_tick or negedge reset_n) begin
        if (!reset_n) begin
            state <= WAIT_LOW;
            phase <= 0;
            open_q <= 0;
        end else begin
            open_q <= 0;
            case (state)
                WAIT_LOW: if (!arm && !observed) state <= WAIT_ARM;
                WAIT_ARM: if (observed) state <= LOCK;
                          else if (arm) state <= RUN;
                RUN: if (arm || stale || phase >= 50) state <= LOCK;
                     else begin
                         phase <= phase == 49 ? 0 : phase + 1'b1;
                         open_q <= phase >= 32 && phase <= 34;
                     end
                default: state <= LOCK;
            endcase
        end
    end
`ifdef FORMAL
    reg history_valid = 0;
    always @(posedge watch_tick) begin
        history_valid <= 1;
        if (history_valid && reset_n && $past(reset_n)) begin
            if ($past(win_fault)) assert(win_fault && !window_ok);
            if ($past(state == RUN && stale)) assert(win_fault);
            if (window_ok) assert($past(state == RUN && !stale && phase >= 32 && phase <= 34));
        end
    end
`endif
endmodule

// Matches the combinational gates on Lane U1..4, U10, U20 and Link U3..5.
// Packed input order agrees with guard12.h. Pins 9 and 10 are independent clocks.
module ot12_carrier(input wire [10:0] pins, output wire [7:0] result);
    wire reset_n=pins[0], arm=pins[1], healthy=pins[2] && pins[3], mon=pins[4];
    wire frame_ok, fault, window_ok, win_fault;
    ot12_frame f(pins[9], reset_n, arm, healthy, mon, pins[5], window_ok, frame_ok, fault);
    ot12_window w(pins[10], reset_n, arm, frame_ok, window_ok, win_fault);
    wire qual = healthy && mon && frame_ok && window_ok;
    assign result = {win_fault, qual && pins[7], qual && pins[6], qual && healthy && pins[8],
                     qual, window_ok, frame_ok, fault};
`ifdef FORMAL
    always @* begin
        if (qual) assert(reset_n && healthy && mon && frame_ok && window_ok && !arm && !fault && !win_fault);
        if (result[6]) assert(qual && pins[7]);
        if (result[5]) assert(qual && pins[6]);
        if (result[4]) assert(qual && pins[8]);
    end
`endif
endmodule
`default_nettype wire
