`timescale 1ns/1ps
`include "common.vh"

module vect_mul_top #(
    parameter integer AXI_DW = `AXI_DATA_WIDTH,
    parameter integer ADDR_W = `ADDR_WIDTH,
    parameter integer MODE_ADDR_W = `MODE_ADDR_WIDTH,
    parameter integer SIZE = `VEC_N_SIZE_64,
    parameter integer PARAM_N_BITS = `PARAM_N,
    parameter integer TC_CHILD_PAR_LEVELS = 1
) (
    input  wire                             CLK,
    input  wire                             RST,
    input  wire [AXI_DW-1:0]                dina_i,
    input  wire [(AXI_DW/8)-1:0]            wstrb_i,
    input  wire [MODE_ADDR_W+ADDR_W-1:0]    addra_i,
    input  wire                             wea_i,   //1-ghi, 0-đ�?c
    input  wire                             ena_i,   
    output wire [AXI_DW-1:0]                douta_o
);

    localparam integer DW = `DATA_WIDTH;
    localparam integer IN_AW = (SIZE <= 1) ? 1 : $clog2(SIZE); //�?ịa chỉ cho các word đầu vào
    localparam integer PROD_AW = (2*SIZE <= 1) ? 1 : $clog2(2*SIZE); //�?ịa chỉ cho các word tích (2*SIZE)
    localparam integer PACK_DEPTH = (SIZE + 1) / 2;
    localparam integer PACK_AW = (PACK_DEPTH <= 1) ? 1 : $clog2(PACK_DEPTH);

    localparam [1:0] BANK_A = 2'b00;
    localparam [1:0] BANK_B = 2'b01;
    localparam [1:0] BANK_O = 2'b10;

    // Các hằng số cấu hình được xác định khi tổng hợp
    localparam integer REM_BITS_W = PARAM_N_BITS % 64; //Số bit hợp lệ trong word 64 bit cuối cùng
    localparam integer ACTIVE_WORDS_W = SIZE;

    // Các trạng thái FSM
    localparam [2:0] ST_IDLE      = 3'd0;
    localparam [2:0] ST_RUN_CORE  = 3'd1;
    localparam [2:0] ST_RED_RD    = 3'd2;  // �?�?c: đ�?c tích từ RAM, không phát tín hiệu đi�?u khiển khác
    localparam [2:0] ST_RED_WR    = 3'd3;  // Ghi: lưu dữ liệu đã reduction vào bank đầu ra
    localparam [2:0] ST_DONE      = 3'd4;

    // Các bit cao của địa chỉ ch�?n chế độ (dữ liệu hoặc đi�?u khiển)
    wire [MODE_ADDR_W-1:0] mode_w = addra_i[MODE_ADDR_W+ADDR_W-1:ADDR_W];
    wire [ADDR_W-1:0] addr_w = addra_i[ADDR_W-1:0];
    wire [1:0] bank_w = addr_w[ADDR_W-1:ADDR_W-2];
    wire [PACK_AW-1:0] idx_pack_w = addr_w[PACK_AW-1:0];

    wire host_data_mode_w = (mode_w == 0);
    wire host_ctrl_mode_w = (mode_w == 1);

    // Giải mã tín hiệu cho phép ghi
    wire host_a_wr_en_w = ena_i && wea_i && host_data_mode_w && (bank_w == BANK_A);
    wire host_b_wr_en_w = ena_i && wea_i && host_data_mode_w && (bank_w == BANK_B);

    wire host_wr_lo_lane_w = |wstrb_i[(DW/8)-1:0];
    wire host_wr_hi_lane_w = |wstrb_i[(AXI_DW/8)-1:(DW/8)];

    wire host_a_wr_lo_en_w = host_a_wr_en_w && host_wr_lo_lane_w;
    wire host_a_wr_hi_en_w = host_a_wr_en_w && host_wr_hi_lane_w;
    wire host_b_wr_lo_en_w = host_b_wr_en_w && host_wr_lo_lane_w;
    wire host_b_wr_hi_en_w = host_b_wr_en_w && host_wr_hi_lane_w;

    // Giải mã tín hiệu cho phép đ�?c
    wire host_a_rd_en_w = ena_i && (!wea_i) && host_data_mode_w && (bank_w == BANK_A);
    wire host_b_rd_en_w = ena_i && (!wea_i) && host_data_mode_w && (bank_w == BANK_B);
    wire host_o_rd_en_w = ena_i && (!wea_i) && host_data_mode_w && (bank_w == BANK_O);

    // Bộ ch�?n đầu ra (được pipeline để bù độ trễ BRAM)
    reg [AXI_DW-1:0] douta_r;
    assign douta_o = douta_r;

    // Các thanh ghi trạng thái và đi�?u khiển
    reg start_cmd_r;
    reg done_r;
    reg [2:0] state_r, next_state_r;
    reg [IN_AW-1:0] red_idx_r;
    reg core_start_r;

    // Bộ đếm hiệu năng cho từng phép chạy
    reg [63:0] cyc_total_r;
    reg [63:0] cyc_run_core_r;
    reg [63:0] cyc_reduce_r;

    // Các tín hiệu giải mã đi�?u khiển FSM
    reg ctrl_store_red_word_w; // Cho phép ghi dữ liệu đã reduction vào bank O
    reg ctrl_red_idx_clr_w; // Xóa chỉ số reduction (đặt v�? 0)
    reg ctrl_red_idx_inc_w; // Tăng chỉ số reduction (tăng 1)
    reg ctrl_done_set_w; // �?ặt c�? done_r = 1

    // Cổng đầu vào A của core
    wire core_a_rd_req_w;  // Yêu cầu đ�?c từ bank A
    wire [IN_AW-1:0] core_a_rd_addr_w; // �?ịa chỉ đ�?c từ bank A
    reg  [DW-1:0] core_a_rd_data_r; // Dữ liệu đ�?c từ bank A 
    reg  core_a_hi_sel_r; //0-bit thấp, 1-bit cao
    reg  core_a_in_range_r; 

    // Cổng đầu vào B của core
    wire core_b_rd_req_w;
    wire [IN_AW-1:0] core_b_rd_addr_w;
    reg  [DW-1:0] core_b_rd_data_r;
    reg  core_b_hi_sel_r;
    reg  core_b_in_range_r;

    // Cổng đầu ra của core
    wire core_c_wr_en_w; // Cho phép ghi vào RAM tích
    wire [PROD_AW-1:0] core_c_wr_addr_w; // �?ịa chỉ ghi vào RAM tích
    wire [DW-1:0] core_c_wr_data_w; // Dữ liệu ghi vào RAM tích
    wire core_done_w;

    // Các ngõ ra của RAM tích
    wire [DW-1:0] prod0_douta_w; 
    wire [DW-1:0] prod0_doutb_w; 
    wire [DW-1:0] prod1_douta_w; 

    // Các ngõ ra của khối reduction
    wire [DW-1:0] reduce_word_w;
    wire red_last_w;
    wire prod_wr_en_w;

    // Tính địa chỉ dùng cho reduction
    wire [PROD_AW-1:0] active_words_ext_w = {{(PROD_AW-IN_AW){1'b0}}, ACTIVE_WORDS_W};
    wire [PROD_AW-1:0] active_words_m1_ext_w = active_words_ext_w - {{(PROD_AW-1){1'b0}}, 1'b1};
    wire [PROD_AW-1:0] red_idx_ext_w = {{(PROD_AW-IN_AW){1'b0}}, red_idx_r};
    wire [PROD_AW-1:0] red_addr_hprev_w = red_idx_ext_w + active_words_m1_ext_w;
    wire [PROD_AW-1:0] red_addr_h_w = red_idx_ext_w + active_words_ext_w;

    // Tính địa chỉ theo gói 128 bit
    wire [PACK_AW-1:0] core_a_pack_idx_w = core_a_rd_addr_w >> 1;
    wire [PACK_AW-1:0] core_b_pack_idx_w = core_b_rd_addr_w >> 1;
    // Pipeline địa chỉ/tag đ�?c, đăng ký dữ liệu đã reduction rồi ghi vào RAM đầu ra.
    reg red_read_v_r, red_write_v_r;
    reg [IN_AW-1:0] red_read_tag_r, red_write_tag_r;
    reg [DW-1:0] red_data_r;
    wire [IN_AW-1:0] red_commit_idx_w = red_write_tag_r;
    wire [DW-1:0] red_commit_data_w = red_data_r;
    wire red_commit_last_w = (red_commit_idx_w == SIZE-1);
    wire [PACK_AW-1:0] red_pack_idx_w = red_commit_idx_w >> 1;
    always @(posedge CLK or negedge RST) begin
        if (!RST) begin
            red_read_v_r<=0; red_write_v_r<=0;
            red_read_tag_r<=0; red_write_tag_r<=0;
        end else begin
            red_read_v_r <= (state_r==ST_RED_RD);
            red_write_v_r <= red_read_v_r;
            if (state_r==ST_RED_RD) red_read_tag_r<=red_idx_r;
            if (red_read_v_r) red_write_tag_r<=red_read_tag_r;
        end
    end
    always @(posedge CLK) if(red_read_v_r) red_data_r<=reduce_word_w;

    // Pipeline đ�?c host (để bù độ trễ BRAM)
    reg host_rd_pending_r;
    reg [1:0] host_rd_bank_r;

    // Các ngõ ra cổng BRAM
    wire [DW-1:0] a_lo_host_dout_w;
    wire [DW-1:0] a_hi_host_dout_w;
    wire [DW-1:0] a_lo_core_dout_w;
    wire [DW-1:0] a_hi_core_dout_w;

    wire [DW-1:0] b_lo_host_dout_w;
    wire [DW-1:0] b_hi_host_dout_w;
    wire [DW-1:0] b_lo_core_dout_w;
    wire [DW-1:0] b_hi_core_dout_w;

    wire [DW-1:0] o_lo_host_dout_w;
    wire [DW-1:0] o_hi_host_dout_w;

    // Tín hiệu cho phép ghi vào bank đầu ra
    wire o_lo_wr_en_w = ctrl_store_red_word_w && (red_commit_idx_w[0] == 1'b0);
    wire o_hi_wr_en_w = ctrl_store_red_word_w && (red_commit_idx_w[0] == 1'b1);

    // Kiểm tra hoàn tất reduction
    assign red_last_w = (red_idx_r == (ACTIVE_WORDS_W - {{(IN_AW-1){1'b0}}, 1'b1}));
    assign prod_wr_en_w = core_c_wr_en_w && (state_r == ST_RUN_CORE);

    // ===== BANK BRAM A (đầu vào A) =====
    dual_port_ram #(.AWIDTH(PACK_AW), .DWIDTH(DW)) a_lo_ram (
        .clka (CLK),
        .ena  (host_a_wr_lo_en_w || host_a_rd_en_w),
        .wea  (host_a_wr_lo_en_w),
        .addra(idx_pack_w),
        .dina (dina_i[DW-1:0]),
        .douta(a_lo_host_dout_w),
        .clkb (CLK),
        .enb  (core_a_rd_req_w),
        .web  (1'b0),
        .addrb(core_a_pack_idx_w),
        .dinb ({DW{1'b0}}),
        .doutb(a_lo_core_dout_w)
    );

    dual_port_ram #(.AWIDTH(PACK_AW), .DWIDTH(DW)) a_hi_ram (
        .clka (CLK),
        .ena  (host_a_wr_hi_en_w || host_a_rd_en_w),
        .wea  (host_a_wr_hi_en_w),
        .addra(idx_pack_w),
        .dina (dina_i[AXI_DW-1:DW]),
        .douta(a_hi_host_dout_w),
        .clkb (CLK),
        .enb  (core_a_rd_req_w),
        .web  (1'b0),
        .addrb(core_a_pack_idx_w),
        .dinb ({DW{1'b0}}),
        .doutb(a_hi_core_dout_w)
    );

    // ===== BANK BRAM B (đầu vào B) =====
    dual_port_ram #(.AWIDTH(PACK_AW), .DWIDTH(DW)) b_lo_ram (
        .clka (CLK),
        .ena  (host_b_wr_lo_en_w || host_b_rd_en_w),
        .wea  (host_b_wr_lo_en_w),
        .addra(idx_pack_w),
        .dina (dina_i[DW-1:0]),
        .douta(b_lo_host_dout_w),
        .clkb (CLK),
        .enb  (core_b_rd_req_w),
        .web  (1'b0),
        .addrb(core_b_pack_idx_w),
        .dinb ({DW{1'b0}}),
        .doutb(b_lo_core_dout_w)
    );

    dual_port_ram #(.AWIDTH(PACK_AW), .DWIDTH(DW)) b_hi_ram (
        .clka (CLK),
        .ena  (host_b_wr_hi_en_w || host_b_rd_en_w),
        .wea  (host_b_wr_hi_en_w),
        .addra(idx_pack_w),
        .dina (dina_i[AXI_DW-1:DW]),
        .douta(b_hi_host_dout_w),
        .clkb (CLK),
        .enb  (core_b_rd_req_w),
        .web  (1'b0),
        .addrb(core_b_pack_idx_w),
        .dinb ({DW{1'b0}}),
        .doutb(b_hi_core_dout_w)
    );

    // ===== BANK BRAM O (đầu ra) =====
    dual_port_ram #(.AWIDTH(PACK_AW), .DWIDTH(DW)) o_lo_ram (
        .clka (CLK),
        .ena  (o_lo_wr_en_w),
        .wea  (o_lo_wr_en_w),
        .addra(red_pack_idx_w),
        .dina (red_commit_data_w),
        .douta(),
        .clkb (CLK),
        .enb  (host_o_rd_en_w),
        .web  (1'b0),
        .addrb(idx_pack_w),
        .dinb ({DW{1'b0}}),
        .doutb(o_lo_host_dout_w)
    );

    dual_port_ram #(.AWIDTH(PACK_AW), .DWIDTH(DW)) o_hi_ram (
        .clka (CLK),
        .ena  (o_hi_wr_en_w),
        .wea  (o_hi_wr_en_w),
        .addra(red_pack_idx_w),
        .dina (red_commit_data_w),
        .douta(),
        .clkb (CLK),
        .enb  (host_o_rd_en_w),
        .web  (1'b0),
        .addrb(idx_pack_w),
        .dinb ({DW{1'b0}}),
        .doutb(o_hi_host_dout_w)
    );

    // Cầu nối 128->64 cho đầu vào A của core (ch�?n lane thấp/cao theo bit thấp địa chỉ)
    always @* begin
        if (!core_a_in_range_r)
            core_a_rd_data_r = {DW{1'b0}};
        else if (core_a_hi_sel_r)
            core_a_rd_data_r = a_hi_core_dout_w;
        else
            core_a_rd_data_r = a_lo_core_dout_w;
    end

    // Cầu nối 128->64 cho đầu vào B của core
    always @* begin
        if (!core_b_in_range_r)
            core_b_rd_data_r = {DW{1'b0}};
        else if (core_b_hi_sel_r)
            core_b_rd_data_r = b_hi_core_dout_w;
        else
            core_b_rd_data_r = b_lo_core_dout_w;
    end

    // RAM tích phục vụ pipeline reduction
    dual_port_ram #(
        .AWIDTH(PROD_AW),
        .DWIDTH(DW)
    ) prod_ram0 (
        .clka (CLK),
        .ena  (prod_wr_en_w || (state_r == ST_RED_RD)),
        .wea  (prod_wr_en_w),
        .addra(prod_wr_en_w ? core_c_wr_addr_w : red_idx_ext_w),
        .dina (core_c_wr_data_w),
        .douta(prod0_douta_w),
        .clkb (CLK),
        .enb  (state_r == ST_RED_RD),
        .web  (1'b0),
        .addrb(red_addr_hprev_w),
        .dinb ({DW{1'b0}}),
        .doutb(prod0_doutb_w)
    );

    dual_port_ram #(
        .AWIDTH(PROD_AW),
        .DWIDTH(DW)
    ) prod_ram1 (
        .clka (CLK),
        .ena  (prod_wr_en_w || (state_r == ST_RED_RD)),
        .wea  (prod_wr_en_w),
        .addra(prod_wr_en_w ? core_c_wr_addr_w : red_addr_h_w),
        .dina (core_c_wr_data_w),
        .douta(prod1_douta_w),
        .clkb (CLK),
        .enb  (1'b0),
        .web  (1'b0),
        .addrb({PROD_AW{1'b0}}),
        .dinb ({DW{1'b0}}),
        .doutb()
    );

    // Tính một word sau reduction
    reduce_word_comb reduce_step_inst (
        .low_i      (prod0_douta_w),
        .high_prev_i(prod0_doutb_w),
        .high_i     (prod1_douta_w),
        .rem_bits_i (REM_BITS_W),
        .is_last_i  (red_read_tag_r == SIZE-1),
        .word_o     (reduce_word_w)
    );

    // Core: Toom-3 (5 tích tại các điểm tính qua MỘT khối con 4Flat
    // Karatsuba pipeline được tái sử dụng). TC_CHILD_PAR_LEVELS là số tầng
    // K1/K2/K3 chạy song song bên trong khối con (mặc định là 2).
    // Khối generate chỉ giữ lại tên phân cấp
    // GEN_TC_PIPELINE.core_inst để tương thích với waveform/script cũ.
    generate
        if (1) begin : GEN_TC_PIPELINE
            toom3_4flat_pipeline #(
                .SIZE(SIZE),
                .CHILD_PAR_LEVELS(TC_CHILD_PAR_LEVELS)
            ) core_inst (
                .CLK        (CLK),
                .RST        (RST),
                .start_i    (core_start_r),
                .a_rd_req_o (core_a_rd_req_w),
                .a_rd_addr_o(core_a_rd_addr_w),
                .a_rd_data_i(core_a_rd_data_r),
                .b_rd_req_o (core_b_rd_req_w),
                .b_rd_addr_o(core_b_rd_addr_w),
                .b_rd_data_i(core_b_rd_data_r),
                .c_wr_en_o  (core_c_wr_en_w),
                .c_wr_addr_o(core_c_wr_addr_w),
                .c_wr_data_o(core_c_wr_data_w),
                .done_o     (core_done_w),
                .debug_state_o()
            );
        end
    endgenerate

    // ===== LOGIC T�?NH TRẠNG TH�?I KẾ TIẾP CỦA FSM =====
    always @* begin
        case (state_r)
            ST_IDLE:     next_state_r = start_cmd_r ? ST_RUN_CORE : ST_IDLE;
            ST_RUN_CORE: next_state_r = core_done_w ? ST_RED_RD : ST_RUN_CORE;
            ST_RED_RD:   next_state_r = (!red_last_w) ? ST_RED_RD : ST_RED_WR;
            ST_RED_WR:   next_state_r = (red_write_v_r && red_commit_last_w) ? ST_DONE : ST_RED_WR;
            ST_DONE:     next_state_r = start_cmd_r ? ST_RUN_CORE : ST_DONE;
            default:     next_state_r = ST_IDLE;
        endcase
    end

    // ===== GIẢI MÃ �?IỀU KHIỂN FSM (gán đầy đủ tín hiệu theo từng trạng thái) =====
    always @* begin
        case (state_r)
            ST_IDLE: begin
                ctrl_store_red_word_w = 1'b0;
                ctrl_red_idx_clr_w    = 1'b0;
                ctrl_red_idx_inc_w    = 1'b0;
                ctrl_done_set_w       = 1'b0;
            end

            ST_RUN_CORE: begin
                ctrl_store_red_word_w = 1'b0;
                ctrl_red_idx_clr_w    = 1'b0;
                ctrl_red_idx_inc_w    = 1'b0;
                ctrl_done_set_w       = 1'b0;
            end

            ST_RED_RD: begin
                // Phát một yêu cầu đ�?c mỗi chu kỳ; word reduction trước đó có thể được ghi ra.
                ctrl_store_red_word_w = red_write_v_r;
                ctrl_red_idx_clr_w    = 1'b0;
                ctrl_red_idx_inc_w    = !red_last_w;
                ctrl_done_set_w       = 1'b0;
            end

            ST_RED_WR: begin
                // Pha ghi: lưu dữ liệu đã reduction và tăng chỉ số
                ctrl_store_red_word_w = red_write_v_r;
                ctrl_red_idx_clr_w    = (red_write_v_r && red_commit_last_w);
                ctrl_red_idx_inc_w    = 1'b0;
                ctrl_done_set_w       = (red_write_v_r && red_commit_last_w);
            end

            ST_DONE: begin
                ctrl_store_red_word_w = 1'b0;
                ctrl_red_idx_clr_w    = 1'b0;
                ctrl_red_idx_inc_w    = 1'b0;
                ctrl_done_set_w       = 1'b0;
            end

            default: begin
                ctrl_store_red_word_w = 1'b0;
                ctrl_red_idx_clr_w    = 1'b0;
                ctrl_red_idx_inc_w    = 1'b0;
                ctrl_done_set_w       = 1'b0;
            end
        endcase
    end

    // ===== LOGIC TUẦN TỰ =====
    always @(posedge CLK or negedge RST) begin
        if (!RST) begin
            state_r <= ST_IDLE;
            red_idx_r <= {IN_AW{1'b0}};
            core_start_r <= 1'b0;
            cyc_total_r <= 64'd0;
            cyc_run_core_r <= 64'd0;
            cyc_reduce_r <= 64'd0;
            core_a_hi_sel_r <= 1'b0;
            core_a_in_range_r <= 1'b0;
            core_b_hi_sel_r <= 1'b0;
            core_b_in_range_r <= 1'b0;
            start_cmd_r <= 1'b0;
            done_r <= 1'b0;
            host_rd_pending_r <= 1'b0;
            host_rd_bank_r <= 2'b00;
            douta_r <= {AXI_DW{1'b0}};
        end else begin
            state_r <= next_state_r;
            core_start_r <= 1'b0;

            // Lưu bit địa chỉ của core để ch�?n lane thấp/cao
            if (core_a_rd_req_w)
                core_a_hi_sel_r <= core_a_rd_addr_w[0];
            if (core_a_rd_req_w)
                core_a_in_range_r <= (core_a_rd_addr_w < ACTIVE_WORDS_W);

            if (core_b_rd_req_w)
                core_b_hi_sel_r <= core_b_rd_addr_w[0];
            if (core_b_rd_req_w)
                core_b_in_range_r <= (core_b_rd_addr_w < ACTIVE_WORDS_W);

            // Pipeline đ�?c host (độ trễ BRAM một chu kỳ)
            if (host_rd_pending_r) begin
                if (host_rd_bank_r == BANK_A)
                    douta_r <= {a_hi_host_dout_w, a_lo_host_dout_w};
                else if (host_rd_bank_r == BANK_B)
                    douta_r <= {b_hi_host_dout_w, b_lo_host_dout_w};
                else if (host_rd_bank_r == BANK_O)
                    douta_r <= {o_hi_host_dout_w, o_lo_host_dout_w};
                else
                    douta_r <= {AXI_DW{1'b0}};

                host_rd_pending_r <= 1'b0;
            end

            // ===== Xử lý bus host =====
            if (ena_i) begin
                if (wea_i) begin
                    if (host_ctrl_mode_w) begin
                        // Chế độ đi�?u khiển: CTRL[0] phát lệnh bắt đầu
                        if ((addr_w[3:0] == 4'h0) && dina_i[0]) begin
                            start_cmd_r <= 1'b1;
                        end
                    end
                end else begin
                    // �?ư�?ng đ�?c
                    if (host_data_mode_w) begin
                        // �?�?c dữ liệu: đặt c�? ch�? để bù độ trễ BRAM một chu kỳ
                        host_rd_pending_r <= 1'b1;
                        host_rd_bank_r <= bank_w;
                    end else if (host_ctrl_mode_w) begin
                        // �?�?c chế độ đi�?u khiển: trả trạng thái/thông tin cấu hình trực tiếp lên douta_r
                        // CTRL[0]: thanh ghi trạng thái
                        // CTRL[1]: thông tin cấu hình (SIZE, REM_BITS)
                        // CTRL[2-7]: bộ đếm hiệu năng
                        if (addr_w[3:0] == 4'h0) begin
                            douta_r <= { {(AXI_DW-5){1'b0}}, state_r, done_r,
                                         ((state_r != ST_IDLE) && (state_r != ST_DONE)) };
                        end else if (addr_w[3:0] == 4'h1) begin
                            // Trả v�? các tham số cấu hình: SIZE và REM_BITS
                            douta_r <= {{(AXI_DW-IN_AW-6){1'b0}}, REM_BITS_W, ACTIVE_WORDS_W};
                        end else if (addr_w[3:0] == 4'h2) begin
                            douta_r <= {{(AXI_DW-32){1'b0}}, cyc_total_r[31:0]};
                        end else if (addr_w[3:0] == 4'h3) begin
                            douta_r <= {{(AXI_DW-32){1'b0}}, cyc_total_r[63:32]};
                        end else if (addr_w[3:0] == 4'h4) begin
                            douta_r <= {{(AXI_DW-32){1'b0}}, cyc_run_core_r[31:0]};
                        end else if (addr_w[3:0] == 4'h5) begin
                            douta_r <= {{(AXI_DW-32){1'b0}}, cyc_run_core_r[63:32]};
                        end else if (addr_w[3:0] == 4'h6) begin
                            douta_r <= {{(AXI_DW-32){1'b0}}, cyc_reduce_r[31:0]};
                        end else if (addr_w[3:0] == 4'h7) begin
                            douta_r <= {{(AXI_DW-32){1'b0}}, cyc_reduce_r[63:32]};
                        end else if (addr_w[3:0] == 4'h8) begin
                            douta_r <= {{(AXI_DW-32){1'b0}}, 32'd0};
                        end else if (addr_w[3:0] == 4'h9) begin
                            douta_r <= {{(AXI_DW-32){1'b0}}, 32'd0};
                        end
                    end
                end
            end

            // ===== Phát xung bắt đầu core khi chuyển trạng thái =====
            if ((state_r == ST_IDLE || state_r == ST_DONE) && start_cmd_r) begin
                core_start_r <= 1'b1;
                start_cmd_r <= 1'b0;
                done_r <= 1'b0;  // Xóa c�? done khi nhận lệnh bắt đầu
                red_idx_r <= {IN_AW{1'b0}};
                cyc_total_r <= 64'd0;
                cyc_run_core_r <= 64'd0;
                cyc_reduce_r <= 64'd0;
            end

            // Cập nhật các bộ đếm hiệu năng
            if (state_r != ST_IDLE && state_r != ST_DONE)
                cyc_total_r <= cyc_total_r + 64'd1;
            if (state_r == ST_RUN_CORE)
                cyc_run_core_r <= cyc_run_core_r + 64'd1;
            if (state_r == ST_RED_RD || state_r == ST_RED_WR)
                cyc_reduce_r <= cyc_reduce_r + 64'd1;

            // Quản lý chỉ số reduction
            if (ctrl_red_idx_clr_w)
                red_idx_r <= {IN_AW{1'b0}};
            else if (ctrl_red_idx_inc_w)
                red_idx_r <= red_idx_r + 1'b1;

            // Cập nhật c�? hoàn tất
            if (ctrl_done_set_w)
                done_r <= 1'b1;
        end
    end

endmodule