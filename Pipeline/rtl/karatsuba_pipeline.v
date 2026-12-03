`timescale 1ns/1ps
`include "common.vh"
// Recursive 4Flat Karatsuba: 3 children while PAR_LEVELS>0, otherwise one
// reused child, exactly as the original. Every RAM stream has tagged valid.
module karatsuba_pipeline #(
 parameter integer SIZE=`VEC_N_SIZE_64, PAR_LEVELS=2
)(
 input wire CLK,RST,start_i,
 output wire a_rd_req_o, output wire [`SAFE_CLOG2(SIZE)-1:0] a_rd_addr_o,
 input wire [63:0] a_rd_data_i,
 output wire b_rd_req_o, output wire [`SAFE_CLOG2(SIZE)-1:0] b_rd_addr_o,
 input wire [63:0] b_rd_data_i,
 output wire c_wr_en_o, output wire [`SAFE_CLOG2(2*SIZE)-1:0] c_wr_addr_o,
 output wire [63:0] c_wr_data_o, output wire done_o, output wire [3:0] debug_state_o
);
 generate if(SIZE<=4) begin : LEAF
   base_flat_pipeline #(.SIZE(SIZE)) u(
    .CLK(CLK),.RST(RST),.start_i(start_i),
    .a_rd_req_o(a_rd_req_o),.a_rd_addr_o(a_rd_addr_o),.a_rd_data_i(a_rd_data_i),
    .b_rd_req_o(b_rd_req_o),.b_rd_addr_o(b_rd_addr_o),.b_rd_data_i(b_rd_data_i),
    .c_wr_en_o(c_wr_en_o),.c_wr_addr_o(c_wr_addr_o),.c_wr_data_o(c_wr_data_o),
    .done_o(done_o),.debug_state_o(debug_state_o));
 end else begin : NODE
   localparam L=(SIZE+1)/2,H=SIZE/2, AI=`SAFE_CLOG2(SIZE), AO=`SAFE_CLOG2(2*SIZE),
              AL=`SAFE_CLOG2(L), AC=`SAFE_CLOG2(2*L), NCH=(PAR_LEVELS>0)?3:1;
   localparam IDLE=0,LOAD=1,PREP=2,LAUNCH=3,RUN=4,MID=5,OUT=6,FINISH=7;
   reg [3:0] state;
   reg [AO-1:0] idx, tag, wr_tag;
   reg issued, rv, wv;
   reg [1:0] point;
   reg [NCH-1:0] seen;
   wire phase=(state==LOAD || state==PREP || state==MID || state==OUT);
   wire req=phase && !issued;
   wire [AO-1:0] limit=(state==LOAD)?SIZE-1:(state==PREP)?L-1:(state==MID)?2*L-1:2*SIZE-1;
   assign a_rd_req_o=req && state==LOAD;
   assign b_rd_req_o=a_rd_req_o;
   assign a_rd_addr_o=idx[AI-1:0]; assign b_rd_addr_o=a_rd_addr_o;
   assign debug_state_o=state;
   assign done_o=(state==FINISH);
   // Split memories are written in LOAD and read simultaneously in PREP.
   // Padding of high half is explicit (never reads unwritten data as valid).
   reg [63:0] alo[0:L-1],blo[0:L-1],ahi[0:L-1],bhi[0:L-1];
   reg [63:0] la,lb,ha,hb;
   reg high_ok;
   wire [AL-1:0] high_wr_addr=tag-L;
   always @(posedge CLK) begin
     if(state==LOAD && rv) begin
       if(tag<L) begin alo[tag[AL-1:0]]<=a_rd_data_i; blo[tag[AL-1:0]]<=b_rd_data_i; end
       else begin ahi[high_wr_addr]<=a_rd_data_i; bhi[high_wr_addr]<=b_rd_data_i; end
     end
     if(state==PREP && req) begin
       la<=alo[idx[AL-1:0]]; lb<=blo[idx[AL-1:0]];
       ha<=ahi[idx[AL-1:0]]; hb<=bhi[idx[AL-1:0]];
       high_ok<=idx<H;
     end
   end
   wire [63:0] haz=high_ok?ha:64'b0,hbz=high_ok?hb:64'b0;
   // Operand stage: register XOR and address before child memory write.
   wire [NCH-1:0] ar,br,cwe,cdone;
   wire [AL-1:0] aa[0:NCH-1],ba[0:NCH-1];
   wire [AC-1:0] ca[0:NCH-1];
   wire [63:0] ad[0:NCH-1],bd[0:NCH-1],cd[0:NCH-1];
   genvar g;
   for(g=0;g<NCH;g=g+1) begin : CHILD
     wire [1:0] sel=(NCH==3)?g:point;
     reg [63:0] pa,pb;
     always @(posedge CLK) if(state==PREP && rv) begin
       case(sel)
         0: begin pa<=la; pb<=lb; end
         1: begin pa<=haz; pb<=hbz; end
         default: begin pa<=la^haz; pb<=lb^hbz; end
       endcase
     end
     dual_port_ram #(.AWIDTH(AL),.DWIDTH(64)) a_mem(
       .clka(CLK),.ena(state==PREP && wv),.wea(state==PREP && wv),.addra(wr_tag[AL-1:0]),.dina(pa),.douta(),
       .clkb(CLK),.enb(ar[g]),.web(1'b0),.addrb(aa[g]),.dinb(64'b0),.doutb(ad[g]));
     dual_port_ram #(.AWIDTH(AL),.DWIDTH(64)) b_mem(
       .clka(CLK),.ena(state==PREP && wv),.wea(state==PREP && wv),.addra(wr_tag[AL-1:0]),.dina(pb),.douta(),
       .clkb(CLK),.enb(br[g]),.web(1'b0),.addrb(ba[g]),.dinb(64'b0),.doutb(bd[g]));
     karatsuba_pipeline #(.SIZE(L),.PAR_LEVELS((PAR_LEVELS>0)?PAR_LEVELS-1:0)) child(
       .CLK(CLK),.RST(RST),.start_i(state==LAUNCH),
       .a_rd_req_o(ar[g]),.a_rd_addr_o(aa[g]),.a_rd_data_i(ad[g]),
       .b_rd_req_o(br[g]),.b_rd_addr_o(ba[g]),.b_rd_data_i(bd[g]),
       .c_wr_en_o(cwe[g]),.c_wr_addr_o(ca[g]),.c_wr_data_o(cd[g]),.done_o(cdone[g]),.debug_state_o());
   end
   // Result banks: K1,K2,K3. Sequential child multiplexes writes by point.
   wire [63:0] kd[0:2];
   wire k1_ok=idx<2*L;
   wire k2_ok=(idx>=2*L)&&(idx<2*SIZE);
   wire mid_ok=(idx>=L)&&(idx<3*L);
   wire [AC-1:0] k2_out_addr=idx-2*L, mid_out_addr=idx-L;
   for(g=0;g<3;g=g+1) begin : RES
     localparam J=(NCH==3)?g:0;
     wire we=(state==RUN)&&cwe[J]&&((NCH==3)||(point==g));
     wire re=req && ((state==MID)||((state==OUT)&&((g==0&&k1_ok)||(g==1&&k2_ok))));
     wire [AC-1:0] ra=(state==OUT && g==1)?k2_out_addr:idx[AC-1:0];
     dual_port_ram #(.AWIDTH(AC),.DWIDTH(64)) m(
       .clka(CLK),.ena(we),.wea(we),.addra(ca[J]),.dina(cd[J]),.douta(),
       .clkb(CLK),.enb(re),.web(1'b0),.addrb(ra),.dinb(64'b0),.doutb(kd[g]));
   end
   reg [63:0] mid_data,out_data;
   wire [63:0] md;
   reg [2:0] out_mask;
   always @(posedge CLK) begin
     if(state==MID && rv) mid_data<=kd[0]^kd[2]^((tag<2*H)?kd[1]:64'b0);
     if(state==OUT && req) out_mask<={mid_ok,k2_ok,k1_ok};
     if(state==OUT && rv) out_data <= (out_mask[0]?kd[0]:64'b0) ^
       (out_mask[1]?kd[1]:64'b0) ^ (out_mask[2]?md:64'b0);
   end
   dual_port_ram #(.AWIDTH(AC),.DWIDTH(64)) mid_mem(
     .clka(CLK),.ena(state==MID && wv),.wea(state==MID && wv),.addra(wr_tag[AC-1:0]),.dina(mid_data),.douta(),
     .clkb(CLK),.enb(state==OUT && req && mid_ok),.web(1'b0),.addrb(mid_out_addr),.dinb(64'b0),.doutb(md));
   assign c_wr_en_o=(state==OUT)&&wv;
   assign c_wr_addr_o=wr_tag; assign c_wr_data_o=out_data;
   always @(posedge CLK or negedge RST) begin
     if(!RST) begin state<=IDLE; idx<=0; tag<=0; wr_tag<=0; issued<=0; rv<=0; wv<=0; point<=0; seen<=0; end
     else begin
       rv<=req; wv<=rv && (state!=LOAD);
       if(req) begin tag<=idx; if(idx==limit) issued<=1; else idx<=idx+1'b1; end
       if(rv) wr_tag<=tag;
       case(state)
         IDLE: if(start_i) begin state<=LOAD; idx<=0; issued<=0; point<=0; end
         LOAD: if(rv && tag==SIZE-1) begin state<=PREP; idx<=0; issued<=0; end
         PREP: if(wv && wr_tag==L-1) begin state<=LAUNCH; seen<=0; end
         LAUNCH: state<=RUN;
         RUN: begin
           seen<=seen|cdone;
           if(&(seen|cdone)) begin
             idx<=0; issued<=0;
             if(NCH==1 && point<2) begin point<=point+1'b1; state<=PREP; end
             else state<=MID;
           end
         end
         MID: if(wv && wr_tag==2*L-1) begin state<=OUT; idx<=0; issued<=0; end
         OUT: if(wv && wr_tag==2*SIZE-1) state<=FINISH;
         FINISH: state<=IDLE;
         default: state<=IDLE;
       endcase
     end
   end
 end endgenerate
endmodule
