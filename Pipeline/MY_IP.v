`timescale 1ns/1ps
`include "common.vh"
module MY_IP #(
    parameter integer C_S_AXI_ID_WIDTH   = 1,
    parameter integer C_S_AXI_DATA_WIDTH = `AXI_DATA_WIDTH,
    parameter integer C_S_AXI_ADDR_WIDTH = 40
) (
    input  wire                              S_AXI_ACLK,
    input  wire                              S_AXI_ARESETN,

    // ---------------- Kênh địa chỉ ghi (AW) ----------------
    input  wire [C_S_AXI_ID_WIDTH-1:0]       S_AXI_AWID,
    input  wire [C_S_AXI_ADDR_WIDTH-1:0]     S_AXI_AWADDR,
    input  wire [7:0]                        S_AXI_AWLEN,
    input  wire [1:0]                        S_AXI_AWBURST,
    input  wire                              S_AXI_AWVALID,
    output wire                              S_AXI_AWREADY,

    // ---------------- Kênh dữ liệu ghi (W) -----------------
    input  wire [C_S_AXI_DATA_WIDTH-1:0]     S_AXI_WDATA,
    input  wire [C_S_AXI_DATA_WIDTH/8-1:0]   S_AXI_WSTRB,
    input  wire                              S_AXI_WLAST,
    input  wire                              S_AXI_WVALID,
    output wire                              S_AXI_WREADY,

    // ---------------- Kênh phản hồi ghi (B) ----------------
    output reg  [C_S_AXI_ID_WIDTH-1:0]       S_AXI_BID,
    output wire [1:0]                        S_AXI_BRESP,
    output reg                               S_AXI_BVALID,
    input  wire                              S_AXI_BREADY,

    // ---------------- Kênh địa chỉ đọc (AR) ----------------
    input  wire [C_S_AXI_ID_WIDTH-1:0]       S_AXI_ARID,
    input  wire [C_S_AXI_ADDR_WIDTH-1:0]     S_AXI_ARADDR,
    input  wire [7:0]                        S_AXI_ARLEN,
    input  wire [1:0]                        S_AXI_ARBURST,
    input  wire                              S_AXI_ARVALID,
    output wire                              S_AXI_ARREADY,

    // ---------------- Kênh dữ liệu đọc (R) -----------------
    output reg  [C_S_AXI_ID_WIDTH-1:0]       S_AXI_RID,
    output wire [C_S_AXI_DATA_WIDTH-1:0]     S_AXI_RDATA,
    output wire [1:0]                        S_AXI_RRESP,
    output wire                              S_AXI_RLAST,
    output wire                              S_AXI_RVALID,
    input  wire                              S_AXI_RREADY
);

    localparam integer DW         = C_S_AXI_DATA_WIDTH;
    localparam integer ADDR_LSB   = $clog2(DW/8);                    // 128 bit -> 4
    localparam integer CORE_AW    = `MODE_ADDR_WIDTH + `ADDR_WIDTH;  // độ rộng addra_i
    localparam integer FIFO_DEPTH = 4;                               // >= độ trễ đọc + 1

    localparam [1:0] S_IDLE  = 2'd0,   // chờ AW hoặc AR
                     S_WDATA = 2'd1,   // nhận các beat W
                     S_WRESP = 2'd2,   // trả B
                     S_RDATA = 2'd3;   // gửi lệnh đọc xuống lõi, trả các beat R

    reg [1:0]         state;
    reg [CORE_AW-1:0] beat_addr;    // địa chỉ beat hiện tại (đã bỏ 4 bit offset byte)
    reg [1:0]         burst_type;   // 00 = FIXED, 01 = INCR, 10 = WRAP (coi như INCR)
    reg               prio_rd;      // 1: lần sau ưu tiên đọc nếu AW và AR cùng chờ

    // ========================================================================
    // 1. Chọn giao dịch (chỉ trong S_IDLE)
    // ========================================================================
    wire aw_go = (state == S_IDLE) && S_AXI_AWVALID && (!S_AXI_ARVALID || !prio_rd);
    wire ar_go = (state == S_IDLE) && S_AXI_ARVALID && !aw_go;

    assign S_AXI_AWREADY = aw_go;
    assign S_AXI_ARREADY = ar_go;

    // ========================================================================
    // 2. Đường ghi
    // ========================================================================
    assign S_AXI_WREADY = (state == S_WDATA);
    wire   w_fire       = S_AXI_WVALID && S_AXI_WREADY;     // một beat W được nhận
    assign S_AXI_BRESP  = 2'b00;                            // luôn OKAY

    // ========================================================================
    // 3. Đường đọc: gửi lệnh -> pipeline valid -> FIFO -> kênh R
    // ========================================================================
    reg  [8:0]    rd_issue_left;    // số beat còn phải gửi xuống lõi (1..256)
    reg  [7:0]    rd_beats_left;    // số beat còn lại sau beat đang ở đầu kênh R
    reg           rd_is_ctrl;       // giao dịch đọc vùng CTRL (độ trễ 1 thay vì 2)
    reg  [2:0]    rd_pipe;          // bit k = 1: lệnh đọc đã gửi được k+1 chu kỳ
    reg  [2:0]    rd_used;          // số chỗ FIFO đã "đặt trước" = trong FIFO + đang bay

    reg  [DW-1:0] fifo_mem [0:FIFO_DEPTH-1];
    reg  [1:0]    fifo_wp, fifo_rp;
    reg  [2:0]    fifo_cnt;

    wire          r_fire   = S_AXI_RVALID && S_AXI_RREADY;  // một beat R được master nhận
    // Chỉ gửi lệnh đọc khi chắc chắn FIFO còn chỗ cho dữ liệu trả về.
    wire          rd_issue = (state == S_RDATA) && (rd_issue_left != 0) &&
                             ((rd_used < FIFO_DEPTH) || r_fire);
    // Thời điểm douta_o của lõi hợp lệ (xem bảng độ trễ ở đầu file).
    wire          rd_push  = rd_is_ctrl ? rd_pipe[1] : rd_pipe[2];

    assign S_AXI_RVALID = (fifo_cnt != 0);
    assign S_AXI_RDATA  = fifo_mem[fifo_rp];
    assign S_AXI_RLAST  = (rd_beats_left == 0);
    assign S_AXI_RRESP  = 2'b00;                            // luôn OKAY

    // ========================================================================
    // 4. FSM chính
    // ========================================================================
    always @(posedge S_AXI_ACLK or negedge S_AXI_ARESETN) begin
        if (!S_AXI_ARESETN) begin
            state         <= S_IDLE;
            beat_addr     <= {CORE_AW{1'b0}};
            burst_type    <= 2'b01;
            prio_rd       <= 1'b0;
            S_AXI_BID     <= {C_S_AXI_ID_WIDTH{1'b0}};
            S_AXI_BVALID  <= 1'b0;
            S_AXI_RID     <= {C_S_AXI_ID_WIDTH{1'b0}};
            rd_issue_left <= 9'd0;
            rd_beats_left <= 8'd0;
            rd_is_ctrl    <= 1'b0;
        end else begin
            case (state)
                S_IDLE: begin
                    if (aw_go) begin
                        beat_addr  <= S_AXI_AWADDR[ADDR_LSB +: CORE_AW];
                        burst_type <= S_AXI_AWBURST;
                        S_AXI_BID  <= S_AXI_AWID;
                        prio_rd    <= 1'b1;
                        state      <= S_WDATA;
                    end else if (ar_go) begin
                        beat_addr     <= S_AXI_ARADDR[ADDR_LSB +: CORE_AW];
                        burst_type    <= S_AXI_ARBURST;
                        S_AXI_RID     <= S_AXI_ARID;
                        rd_issue_left <= {1'b0, S_AXI_ARLEN} + 9'd1;
                        rd_beats_left <= S_AXI_ARLEN;
                        rd_is_ctrl    <= (S_AXI_ARADDR[ADDR_LSB + `ADDR_WIDTH +: `MODE_ADDR_WIDTH] == 1);
                        prio_rd       <= 1'b0;
                        state         <= S_RDATA;
                    end
                end

                S_WDATA: begin
                    if (w_fire) begin
                        if (burst_type != 2'b00) beat_addr <= beat_addr + 1'b1;
                        if (S_AXI_WLAST) begin
                            S_AXI_BVALID <= 1'b1;
                            state        <= S_WRESP;
                        end
                    end
                end

                S_WRESP: begin
                    if (S_AXI_BREADY) begin
                        S_AXI_BVALID <= 1'b0;
                        state        <= S_IDLE;
                    end
                end

                S_RDATA: begin
                    if (rd_issue) begin
                        rd_issue_left <= rd_issue_left - 1'b1;
                        if (burst_type != 2'b00) beat_addr <= beat_addr + 1'b1;
                    end
                    if (r_fire) begin
                        rd_beats_left <= rd_beats_left - 1'b1;
                        if (S_AXI_RLAST) state <= S_IDLE;   // beat cuối đã trả xong
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

    // ========================================================================
    // 5. Pipeline valid đọc và FIFO
    // ========================================================================
    always @(posedge S_AXI_ACLK or negedge S_AXI_ARESETN) begin
        if (!S_AXI_ARESETN) begin
            rd_pipe  <= 3'b000;
            rd_used  <= 3'd0;
            fifo_wp  <= 2'd0;
            fifo_rp  <= 2'd0;
            fifo_cnt <= 3'd0;
        end else begin
            rd_pipe  <= {rd_pipe[1:0], rd_issue};
            rd_used  <= rd_used  + rd_issue - r_fire;
            fifo_cnt <= fifo_cnt + rd_push  - r_fire;
            if (rd_push) fifo_wp <= fifo_wp + 1'b1;
            if (r_fire)  fifo_rp <= fifo_rp + 1'b1;
        end
    end

    wire [DW-1:0] core_dout_w;
    always @(posedge S_AXI_ACLK) begin
        if (rd_push) fifo_mem[fifo_wp] <= core_dout_w;
    end

    // ========================================================================
    // 6. Thanh ghi đưa vào lõi (1 chu kỳ = 1 beat)
    // ========================================================================
    reg               core_ena_r, core_wea_r;
    reg [CORE_AW-1:0] core_addr_r;
    reg [DW-1:0]      core_din_r;
    reg [DW/8-1:0]    core_strb_r;

    always @(posedge S_AXI_ACLK or negedge S_AXI_ARESETN) begin
        if (!S_AXI_ARESETN) begin
            core_ena_r  <= 1'b0;
            core_wea_r  <= 1'b0;
            core_addr_r <= {CORE_AW{1'b0}};
        end else begin
            core_ena_r <= w_fire || rd_issue;
            core_wea_r <= w_fire;
            if (w_fire || rd_issue) core_addr_r <= beat_addr;
        end
    end

    always @(posedge S_AXI_ACLK) begin
        if (w_fire) begin
            core_din_r  <= S_AXI_WDATA;
            core_strb_r <= S_AXI_WSTRB;
        end
    end

    // ========================================================================
    // 7. Lõi tăng tốc
    // ========================================================================
    vect_mul_top #(
        .AXI_DW     (DW),
        .ADDR_W     (`ADDR_WIDTH),
        .MODE_ADDR_W(`MODE_ADDR_WIDTH)
    ) vect_mul_inst (
        .CLK    (S_AXI_ACLK),
        .RST    (S_AXI_ARESETN),
        .dina_i (core_din_r),
        .wstrb_i(core_strb_r),
        .addra_i(core_addr_r),
        .wea_i  (core_wea_r),
        .ena_i  (core_ena_r),
        .douta_o(core_dout_w)
    );

endmodule