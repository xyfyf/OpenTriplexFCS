// SPDX-License-Identifier: GPL-3.0-or-later
`timescale 1ns/1ps
`default_nettype none
module compare12;
    reg [10:0] pins, stimulus;
    reg [7:0] expected;
    wire [7:0] got;
    integer source, words, line_no;
    ot12_carrier dut(pins, got);
    initial begin
        source=$fopen("vectors.txt","r");
        if (!source) $fatal(1,"missing vectors");
        line_no=0;
        pins=11'h001;
        #1;
        while (!$feof(source)) begin
            words=$fscanf(source,"%h %h\n",stimulus,expected);
            if (words!=2) $fatal(1,"unexpected vector length");
            line_no=line_no+1;
            // Stable inputs followed by simultaneous, separate or omitted edges.
            pins=stimulus & 11'h1ff;
            #1;
            pins=stimulus;
            #1;
            if (got!==expected)
                $fatal(1,"line %0d input %03h RTL %02h reference %02h",line_no,stimulus,got,expected);
            pins[10:9]=0;
            #1;
        end
        if (line_no<200000) $fatal(1,"incomplete case file");
        $display("guard comparisons %0d",line_no);
        $fclose(source);
        $finish;
    end
endmodule
`default_nettype wire
