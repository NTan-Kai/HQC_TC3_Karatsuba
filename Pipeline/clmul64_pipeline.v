`timescale 1ns/1ps
// Fixed-latency carry-less 64x64 multiplier. No data-dependent control.
// An input valid at edge e produces out_valid/product after edge e+2.
module clmul64_pipeline(
    input wire CLK, RST, valid_i,
    input wire [63:0] a_i, b_i,
    output reg valid_o,
    output reg [127:0] c_o
);
    reg v1, v2;
    reg [127:0] p [0:7];
    reg [127:0] q [0:1];
    function [127:0] mul8;
        input [63:0] a;
        input [7:0] b;
        integer k;
        begin
            mul8=0;
            for(k=0;k<8;k=k+1)
                mul8=mul8 ^ (({64'b0,a} & {128{b[k]}}) << k);
        end
    endfunction
    genvar g;
    generate for(g=0;g<8;g=g+1) begin : PART
        always @(posedge CLK) if(valid_i)
            p[g] <= mul8(a_i,b_i[8*g+:8]) << (8*g);
    end endgenerate
    always @(posedge CLK) begin
        if(v1) begin
            q[0] <= (p[0]^p[1])^(p[2]^p[3]);
            q[1] <= (p[4]^p[5])^(p[6]^p[7]);
        end
        if(v2) c_o <= q[0]^q[1];
    end
    always @(posedge CLK or negedge RST) begin
        if(!RST) begin v1<=0; v2<=0; valid_o<=0; end
        else begin v1<=valid_i; v2<=v1; valid_o<=v2; end
    end
endmodule
