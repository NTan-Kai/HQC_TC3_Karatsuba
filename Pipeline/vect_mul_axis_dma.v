`timescale 1ns/1ps
`include "common.vh"

// V4: one unchanged V3 core, two input packet slots, two output packet slots.
// Fixed packet: A[0..PACKS-1], B[0..PACKS-1], all beats 128 bits, TLAST on B end.
// Output: C[0..PACKS-1], TLAST on last beat. Full TKEEP; padding bits zero.
module vect_mul_axis_dma #(
    parameter integer PARAM_N_BITS = `PARAM_N,
    parameter integer TC_CHILD_PAR_LEVELS = 2
)(
    (* X_INTERFACE_INFO="xilinx.com:signal:clock:1.0 aclk CLK" *)
    (* X_INTERFACE_PARAMETER="XIL_INTERFACENAME aclk, ASSOCIATED_BUSIF S_AXIS:M_AXIS, ASSOCIATED_RESET aresetn" *)
    input wire aclk,
    (* X_INTERFACE_INFO="xilinx.com:signal:reset:1.0 aresetn RST" *)
    (* X_INTERFACE_PARAMETER="XIL_INTERFACENAME aresetn, POLARITY ACTIVE_LOW" *)
    input wire aresetn,
    (* X_INTERFACE_INFO="xilinx.com:interface:axis:1.0 S_AXIS TDATA" *)
    input wire [127:0] s_axis_tdata,
    (* X_INTERFACE_INFO="xilinx.com:interface:axis:1.0 S_AXIS TKEEP" *)
    input wire [15:0] s_axis_tkeep,
    (* X_INTERFACE_INFO="xilinx.com:interface:axis:1.0 S_AXIS TLAST" *)
    input wire s_axis_tlast,
    (* X_INTERFACE_INFO="xilinx.com:interface:axis:1.0 S_AXIS TVALID" *)
    input wire s_axis_tvalid,
    (* X_INTERFACE_INFO="xilinx.com:interface:axis:1.0 S_AXIS TREADY" *)
    output wire s_axis_tready,
    (* X_INTERFACE_INFO="xilinx.com:interface:axis:1.0 M_AXIS TDATA" *)
    output reg [127:0] m_axis_tdata,
    (* X_INTERFACE_INFO="xilinx.com:interface:axis:1.0 M_AXIS TKEEP" *)
    output wire [15:0] m_axis_tkeep,
    (* X_INTERFACE_INFO="xilinx.com:interface:axis:1.0 M_AXIS TLAST" *)
    output reg m_axis_tlast,
    (* X_INTERFACE_INFO="xilinx.com:interface:axis:1.0 M_AXIS TVALID" *)
    output reg m_axis_tvalid,
    (* X_INTERFACE_INFO="xilinx.com:interface:axis:1.0 M_AXIS TREADY" *)
    input wire m_axis_tready,
    output reg protocol_error_o,
    output wire busy_o,
    output reg [31:0] jobs_completed_o
);
    localparam integer SIZE=(PARAM_N_BITS+63)/64;
    localparam integer PACKS=(SIZE+1)/2;
    localparam integer IN_BEATS=2*PACKS;
    localparam integer IW=(IN_BEATS<=1)?1:$clog2(IN_BEATS);
    localparam integer OW=(PACKS<=1)?1:$clog2(PACKS);
    localparam integer AW=`ADDR_WIDTH, MW=`MODE_ADDR_WIDTH, BUS_AW=AW+MW;
    localparam [127:0] LAST_MASK={128{1'b1}} >> ((128-(PARAM_N_BITS%128))%128);
    localparam [2:0] IDLE=0, LOAD=1, START=2, ARM1=3, ARM2=4, POLL=5, DRAIN=6;
    reg [2:0] state;
    // Flatten bank+index into RAM address. No array reset: BRAM inference friendly.
    (* ram_style="block" *) reg [127:0] in_mem [0:(2**(IW+1))-1];
    (* ram_style="block" *) reg [127:0] out_mem [0:(2**(OW+1))-1];
    reg [1:0] in_full, out_full;
    reg in_wr_bank, in_rd_bank, out_wr_bank, out_rd_bank;
    reg [IW-1:0] rx_idx;
    reg rx_drop;
    wire rx_fire=s_axis_tvalid && s_axis_tready;
    wire rx_last_expected=(rx_idx==IN_BEATS-1);
    wire rx_good=(s_axis_tkeep==16'hffff) && (s_axis_tlast==rx_last_expected);
    wire rx_commit=rx_fire && !rx_drop && rx_good && rx_last_expected;
    assign s_axis_tready=aresetn && (rx_drop || !in_full[in_wr_bank]);
    wire [127:0] rx_data=((rx_idx==PACKS-1)||rx_last_expected)?(s_axis_tdata & LAST_MASK):s_axis_tdata;
    always @(posedge aclk) if(rx_fire && !rx_drop && rx_good)
        in_mem[{in_wr_bank,rx_idx}] <= rx_data;

    // RX malformed frames are discarded; resync on TLAST, sticky error until reset.
    always @(posedge aclk or negedge aresetn) begin
        if(!aresetn) begin rx_idx<=0; rx_drop<=0; in_wr_bank<=0; protocol_error_o<=0; end
        else if(rx_fire) begin
            if(rx_drop) begin if(s_axis_tlast) begin rx_drop<=0; rx_idx<=0; end end
            else if(!rx_good) begin
                protocol_error_o<=1; rx_idx<=0; rx_drop<=!s_axis_tlast;
            end else if(rx_commit) begin rx_idx<=0; in_wr_bank<=~in_wr_bank; end
            else rx_idx<=rx_idx+1'b1;
        end
    end

    // Host port interface of V3 (not AXI memory mapped).
    reg [127:0] host_din;
    reg [BUS_AW-1:0] host_addr;
    reg host_en, host_we;
    wire [127:0] host_dout;
    function [BUS_AW-1:0] data_addr;
        input [1:0] bank; input integer idx;
        begin data_addr=0; data_addr[AW-1:AW-2]=bank; data_addr[AW-3:0]=idx; end
    endfunction
    localparam [BUS_AW-1:0] CTRL_ADDR = ({{(BUS_AW-1){1'b0}},1'b1} << AW);
    vect_mul_top #(.PARAM_N_BITS(PARAM_N_BITS), .SIZE(SIZE),
        .TC_CHILD_PAR_LEVELS(TC_CHILD_PAR_LEVELS)) u_core (
        .CLK(aclk), .RST(aresetn), .dina_i(host_din), .wstrb_i(16'hffff),
        .addra_i(host_addr), .wea_i(host_we), .ena_i(host_en), .douta_o(host_dout));

    // Input RAM synchronous read -> V3 host write (one word/clock).
    reg [IW:0] load_count;
    reg [IW-1:0] load_tag;
    reg [127:0] load_data;
    reg load_valid;
    wire load_req=(state==LOAD)&&(load_count<IN_BEATS);
    wire load_last=(state==LOAD)&&load_valid&&(load_tag==IN_BEATS-1);
    always @(posedge aclk) if(load_req)
        load_data <= in_mem[{in_rd_bank,load_count[IW-1:0]}];

    // V3 host output read: request at edge N, douta_o updates at N+1;
    // capture to output RAM at N+2 (two valid/tag registers).
    reg [OW:0] drain_count;
    reg [OW-1:0] drain_tag1, drain_tag2;
    reg drain_v1, drain_v2;
    wire drain_req=(state==DRAIN)&&(drain_count<PACKS);
    wire drain_write=(state==DRAIN)&&drain_v2;
    wire drain_last=drain_write&&(drain_tag2==PACKS-1);
    always @(posedge aclk) if(drain_write)
        out_mem[{out_wr_bank,drain_tag2}] <= (drain_tag2==PACKS-1)?(host_dout & LAST_MASK):host_dout;

    always @* begin
        host_en=0; host_we=0; host_addr=0; host_din=0;
        case(state)
            LOAD: if(load_valid) begin
                host_en=1; host_we=1; host_din=load_data;
                if(load_tag<PACKS) host_addr=data_addr(2'b00,load_tag);
                else host_addr=data_addr(2'b01,load_tag-PACKS);
            end
            START: begin host_en=1; host_we=1; host_addr=CTRL_ADDR; host_din=128'd1; end
            POLL: begin host_en=1; host_addr=CTRL_ADDR; end
            DRAIN: if(drain_req) begin host_en=1; host_addr=data_addr(2'b10,drain_count); end
            default: begin end
        endcase
    end

    // No hierarchical signal references: status via CTRL[0] bit 1 (done).
    // ARM cycles + poll_seen prevent stale DONE from the preceding job.
    reg poll_seen;
    always @(posedge aclk or negedge aresetn) begin
        if(!aresetn) begin
            state<=IDLE; in_rd_bank<=0; out_wr_bank<=0; load_count<=0;
            load_tag<=0; load_valid<=0; drain_count<=0; drain_tag1<=0;
            drain_tag2<=0; drain_v1<=0; drain_v2<=0; poll_seen<=0; jobs_completed_o<=0;
        end else begin
            load_valid<=load_req;
            if(load_req) begin load_tag<=load_count[IW-1:0]; load_count<=load_count+1'b1; end
            drain_v1<=drain_req; drain_v2<=drain_v1;
            if(drain_req) begin drain_tag1<=drain_count[OW-1:0]; drain_count<=drain_count+1'b1; end
            if(drain_v1) drain_tag2<=drain_tag1;
            case(state)
                IDLE: if(in_full[in_rd_bank] && !out_full[out_wr_bank]) begin load_count<=0; state<=LOAD; end
                LOAD: if(load_last) begin in_rd_bank<=~in_rd_bank; state<=START; end
                START: state<=ARM1;
                ARM1: state<=ARM2;
                ARM2: begin poll_seen<=0; state<=POLL; end
                POLL: begin
                    poll_seen<=1;
                    if(poll_seen && host_dout[1]) begin drain_count<=0; state<=DRAIN; end
                end
                DRAIN: if(drain_last) begin
                    out_wr_bank<=~out_wr_bank; jobs_completed_o<=jobs_completed_o+1'b1; state<=IDLE;
                end
                default: state<=IDLE;
            endcase
        end
    end

    // AXIS TX output register doubles as BRAM read register. It is stable under stalls.
    reg [OW-1:0] tx_idx;
    wire tx_fire=m_axis_tvalid && m_axis_tready;
    wire tx_release=tx_fire && m_axis_tlast;
    wire tx_fetch=aresetn && out_full[out_rd_bank] && (!m_axis_tvalid || (m_axis_tready && !m_axis_tlast));
    assign m_axis_tkeep=16'hffff;
    always @(posedge aclk) if(tx_fetch) m_axis_tdata<=out_mem[{out_rd_bank,tx_idx}];
    always @(posedge aclk or negedge aresetn) begin
        if(!aresetn) begin m_axis_tvalid<=0; m_axis_tlast<=0; tx_idx<=0; out_rd_bank<=0; end
        else if(tx_release) begin
            m_axis_tvalid<=0; m_axis_tlast<=0; tx_idx<=0; out_rd_bank<=~out_rd_bank;
        end else if(tx_fetch) begin
            m_axis_tvalid<=1; m_axis_tlast<=(tx_idx==PACKS-1);
            if(tx_idx!=PACKS-1) tx_idx<=tx_idx+1'b1;
        end else if(tx_fire) m_axis_tvalid<=0;
    end

    // Single owner for flags. Simultaneous producer and consumer cannot target same bank.
    always @(posedge aclk or negedge aresetn) begin
        if(!aresetn) begin in_full<=0; out_full<=0; end
        else begin
            if(rx_commit) in_full[in_wr_bank]<=1;
            if(load_last) in_full[in_rd_bank]<=0;
            if(drain_last) out_full[out_wr_bank]<=1;
            if(tx_release) out_full[out_rd_bank]<=0;
        end
    end
    assign busy_o=(state!=IDLE)||(|in_full)||(|out_full)||(rx_idx!=0)||rx_drop||m_axis_tvalid;
endmodule
