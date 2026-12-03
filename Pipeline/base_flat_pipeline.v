`timescale 1ns/1ps
`include "common.vh"
// Streaming load and output; same flat Karatsuba products (1/3/6/9).
// Input RAM contract: one synchronous read edge. Start accepted only in IDLE.
module base_flat_pipeline #(parameter integer SIZE=4)(
 input wire CLK,RST,start_i,
 output wire a_rd_req_o, output wire [`SAFE_CLOG2(SIZE)-1:0] a_rd_addr_o,
 input wire [63:0] a_rd_data_i,
 output wire b_rd_req_o, output wire [`SAFE_CLOG2(SIZE)-1:0] b_rd_addr_o,
 input wire [63:0] b_rd_data_i,
 output wire c_wr_en_o, output wire [`SAFE_CLOG2(2*SIZE)-1:0] c_wr_addr_o,
 output wire [63:0] c_wr_data_o, output reg done_o, output wire [3:0] debug_state_o
);
 localparam AI=`SAFE_CLOG2(SIZE), AO=`SAFE_CLOG2(2*SIZE);
 localparam IDLE=0,LOAD=1,EVAL=2,MUL=3,WAIT_MUL=4,ASSEMBLE=5,MERGE=6,WRITE=7;
 localparam P=(SIZE==1)?1:(SIZE==2)?3:(SIZE==3)?6:9;
 reg [3:0] state;
 reg [AI-1:0] issue_idx, load_tag;
 reg issued, load_v;
 reg [AO-1:0] wr_idx;
 reg [63:0] a[0:SIZE-1],b[0:SIZE-1];
 reg [63:0] ea[0:P-1],eb[0:P-1];
 wire [127:0] prod[0:P-1];
 wire [P-1:0] pv;
 reg [2*SIZE*64-1:0] result;
 wire [255:0] k1_w,k2_w,k3_w;
 reg [255:0] k1,k2,k3;
 function [255:0] ka2;
   input [127:0] x,y,z;
   reg [127:0] mid;
   begin mid=x^y^z; ka2={y,x} ^ ({128'b0,mid}<<64); end
 endfunction
 assign a_rd_req_o=(state==LOAD)&&!issued;
 assign b_rd_req_o=a_rd_req_o;
 assign a_rd_addr_o=issue_idx;
 assign b_rd_addr_o=issue_idx;
 assign c_wr_en_o=(state==WRITE);
 assign c_wr_addr_o=wr_idx;
 assign c_wr_data_o=result[64*wr_idx+:64];
 assign debug_state_o=state;
 genvar g;
 generate for(g=0;g<P;g=g+1) begin : G_MUL
   clmul64_pipeline u(.CLK(CLK),.RST(RST),.valid_i(state==MUL),
    .a_i(ea[g]),.b_i(eb[g]),.valid_o(pv[g]),.c_o(prod[g]));
 end endgenerate
 generate
 if(SIZE==1) begin : G_1
  always @(posedge CLK) if(state==EVAL) begin
   ea[0] <= a[0];
   eb[0] <= b[0];
  end
  assign k1_w={128'b0,prod[0]};
  assign k2_w=256'b0;
  assign k3_w=256'b0;
 end
 if(SIZE==2) begin : G_2
  always @(posedge CLK) if(state==EVAL) begin
   ea[0] <= a[0];
   eb[0] <= b[0];
   ea[1] <= a[1];
   eb[1] <= b[1];
   ea[2] <= a[0] ^ a[1];
   eb[2] <= b[0] ^ b[1];
  end
  assign k1_w={128'b0,prod[0]};
  assign k2_w={128'b0,prod[1]};
  assign k3_w={128'b0,prod[2]};
 end
 if(SIZE==3) begin : G_3
  always @(posedge CLK) if(state==EVAL) begin
   ea[0] <= a[0];
   eb[0] <= b[0];
   ea[1] <= a[1];
   eb[1] <= b[1];
   ea[2] <= a[0] ^ a[1];
   eb[2] <= b[0] ^ b[1];
   ea[3] <= a[2];
   eb[3] <= b[2];
   ea[4] <= a[0] ^ a[2];
   eb[4] <= b[0] ^ b[2];
   ea[5] <= a[0] ^ a[1] ^ a[2];
   eb[5] <= b[0] ^ b[1] ^ b[2];
  end
  assign k1_w=ka2(prod[0],prod[1],prod[2]);
  assign k2_w={128'b0,prod[3]};
  assign k3_w=ka2(prod[4],prod[1],prod[5]);
 end
 if(SIZE==4) begin : G_4
  always @(posedge CLK) if(state==EVAL) begin
   ea[0] <= a[0];
   eb[0] <= b[0];
   ea[1] <= a[1];
   eb[1] <= b[1];
   ea[2] <= a[0] ^ a[1];
   eb[2] <= b[0] ^ b[1];
   ea[3] <= a[2];
   eb[3] <= b[2];
   ea[4] <= a[3];
   eb[4] <= b[3];
   ea[5] <= a[2] ^ a[3];
   eb[5] <= b[2] ^ b[3];
   ea[6] <= a[0] ^ a[2];
   eb[6] <= b[0] ^ b[2];
   ea[7] <= a[1] ^ a[3];
   eb[7] <= b[1] ^ b[3];
   ea[8] <= a[0] ^ a[1] ^ a[2] ^ a[3];
   eb[8] <= b[0] ^ b[1] ^ b[2] ^ b[3];
  end
  assign k1_w=ka2(prod[0],prod[1],prod[2]);
  assign k2_w=ka2(prod[3],prod[4],prod[5]);
  assign k3_w=ka2(prod[6],prod[7],prod[8]);
 end
 endgenerate
 // Fixed shifts; truncation to 2*SIZE words is intentional for odd SIZE.
 localparam L=(SIZE+1)/2;
 wire [511:0] full_merge = (SIZE==1) ? {256'b0,k1} :
    ({256'b0,k1} ^ ({256'b0,(k1^k2^k3)} << (64*L)) ^ ({256'b0,k2} << (128*L)));
 always @(posedge CLK) begin
   if(load_v) begin a[load_tag]<=a_rd_data_i; b[load_tag]<=b_rd_data_i; end
   if(state==ASSEMBLE) begin k1<=k1_w; k2<=k2_w; k3<=k3_w; end
   if(state==MERGE) result<=full_merge[2*SIZE*64-1:0];
 end
 always @(posedge CLK or negedge RST) begin
   if(!RST) begin state<=IDLE; issue_idx<=0; load_tag<=0; issued<=0; load_v<=0; wr_idx<=0; done_o<=0; end
   else begin
     done_o<=0; load_v<=a_rd_req_o;
     if(a_rd_req_o) load_tag<=issue_idx;
     case(state)
       IDLE: if(start_i) begin state<=LOAD; issue_idx<=0; issued<=0; end
       LOAD: begin
         if(a_rd_req_o) begin if(issue_idx==SIZE-1) issued<=1; else issue_idx<=issue_idx+1'b1; end
         if(load_v && load_tag==SIZE-1) state<=EVAL;
       end
       EVAL: state<=MUL;
       MUL: state<=WAIT_MUL;
       WAIT_MUL: if(&pv) state<=ASSEMBLE;
       ASSEMBLE: state<=MERGE;
       MERGE: begin wr_idx<=0; state<=WRITE; end
       WRITE: if(wr_idx==2*SIZE-1) begin done_o<=1; state<=IDLE; end else wr_idx<=wr_idx+1'b1;
       default: state<=IDLE;
     endcase
   end
 end
endmodule
