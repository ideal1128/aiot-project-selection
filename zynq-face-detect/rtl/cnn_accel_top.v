`timescale 1ns / 1ps
//=============================================================================
// cnn_accel_top.v   (rev B)
//   96x96 灰度人脸检测 CNN 加速核  ——  Zybo Z7-10 / XC7Z010-1CLG400C
//
// 网络 (5 层全卷积, 无全连接, 输出 6x6 网格 + 单 anchor):
//   L0  conv3x3 s2 p1   1 -> 8   ReLU     96x96 -> 48x48
//   L1  conv3x3 s2 p1   8 -> 16  ReLU     48x48 -> 24x24
//   L2  conv3x3 s2 p1  16 -> 32  ReLU     24x24 -> 12x12
//   L3  conv3x3 s2 p1  32 -> 32  ReLU     12x12 ->  6x6
//   L4  conv1x1 s1 p0  32 -> 5   线性      6x6  ->  6x6
//
// 存储布局: 层缓冲为 64bit 字, 一个字 = 一个像素的 8 个通道 (通道组)
//   IC >= 8 : word = (y*W+x)*ceil(IC/8) + (c>>3),  byte = c[2:0]
//   IC == 1 : 8 个像素打包进 1 个字 (L0 输入), word = pix>>3, byte = pix[2:0]
//   最大字数 = 2304 (L0 输出 48*48), 故 MEM_AW = 12
//
// 计算: OC 方向 8 路并行, 每拍发射一组 MAC
//   总周期 = sum(GRP*OH*OW*IC*K*K) = 229,248  ->  @100MHz ≈ 2.3 ms
//
// 权重: 8 个 bank, 每 bank 一个输出通道组
//   addr = W_BASE[L] + grp*(IC*K*K) + ic*(K*K) + ky*K + kx   (<= 1913, 深度 2048)
//
// 量化: W int8 / A int8 / ACC int32 / 输出 = clamp(ACC >>> SHIFT[L]), 可选 ReLU
//=============================================================================

module cnn_accel_top #(
    parameter integer MEM_AW      = 12,     // 2304 words
    parameter integer W_AW        = 11,     // 2048 words / bank
    parameter integer NBEAT_IN    = 2304,   // 96*96/4
    parameter integer NBEAT_OUT   = 72,     // 36 words * 2
    parameter integer WEIGHT_INIT = 1
)(
    input  wire        aclk,
    input  wire        aresetn,

    //----------------- AXI4-Lite slave ----------------
    input  wire [7:0]  s_axi_awaddr,
    input  wire [2:0]  s_axi_awprot,
    input  wire        s_axi_awvalid,
    output wire        s_axi_awready,
    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,
    input  wire        s_axi_wvalid,
    output wire        s_axi_wready,
    output wire [1:0]  s_axi_bresp,
    output wire        s_axi_bvalid,
    input  wire        s_axi_bready,
    input  wire [7:0]  s_axi_araddr,
    input  wire [2:0]  s_axi_arprot,
    input  wire        s_axi_arvalid,
    output wire        s_axi_arready,
    output wire [31:0] s_axi_rdata,
    output wire [1:0]  s_axi_rresp,
    output wire        s_axi_rvalid,
    input  wire        s_axi_rready,

    //----------------- AXI4-Stream slave (图像) ----------------
    input  wire [31:0] s_axis_tdata,
    input  wire [3:0]  s_axis_tkeep,
    input  wire        s_axis_tlast,
    input  wire        s_axis_tvalid,
    output wire        s_axis_tready,

    //----------------- AXI4-Stream master (结果) ----------------
    output wire [31:0] m_axis_tdata,
    output wire [3:0]  m_axis_tkeep,
    output wire        m_axis_tlast,
    output wire        m_axis_tvalid,
    input  wire        m_axis_tready,

    output wire        irq
);

    localparam S_IDLE=3'd0, S_LOAD=3'd1, S_CALC=3'd2, S_STORE=3'd3, S_DONE=3'd4;

    //=========================================================================
    // AXI4-Lite 写
    //=========================================================================
    reg  [7:0]  awaddr_r;  reg awvalid_r;
    reg  [31:0] wdata_r;   reg [3:0] wstrb_r;  reg wvalid_r;
    reg         bvalid_r;
    wire wr_fire = awvalid_r & wvalid_r & ~bvalid_r;

    assign s_axi_awready = ~awvalid_r & ~bvalid_r;
    assign s_axi_wready  = ~wvalid_r  & ~bvalid_r;
    assign s_axi_bvalid  = bvalid_r;
    assign s_axi_bresp   = 2'b00;

    always @(posedge aclk) begin
        if (!aresetn) begin
            awvalid_r<=0; wvalid_r<=0; bvalid_r<=0;
            awaddr_r<=0; wdata_r<=0; wstrb_r<=0;
        end else begin
            if (s_axi_awready && s_axi_awvalid) begin awaddr_r<=s_axi_awaddr; awvalid_r<=1'b1; end
            if (s_axi_wready  && s_axi_wvalid ) begin wdata_r<=s_axi_wdata; wstrb_r<=s_axi_wstrb; wvalid_r<=1'b1; end
            if (wr_fire) begin awvalid_r<=0; wvalid_r<=0; bvalid_r<=1'b1; end
            else if (bvalid_r && s_axi_bready) bvalid_r<=0;
        end
    end

    //=========================================================================
    // AXI4-Lite 读
    //=========================================================================
    reg  [7:0]  araddr_r;  reg arvalid_r;
    reg  [31:0] rdata_r;   reg rvalid_r;
    assign s_axi_arready = ~arvalid_r & ~rvalid_r;
    assign s_axi_rvalid  = rvalid_r;
    assign s_axi_rdata   = rdata_r;
    assign s_axi_rresp   = 2'b00;

    always @(posedge aclk) begin
        if (!aresetn) begin arvalid_r<=0; rvalid_r<=0; araddr_r<=0; end
        else begin
            if (s_axi_arready && s_axi_arvalid) begin araddr_r<=s_axi_araddr; arvalid_r<=1'b1; end
            else if (arvalid_r && !rvalid_r) begin arvalid_r<=0; rvalid_r<=1'b1; end
            if (rvalid_r && s_axi_rready) rvalid_r<=0;
        end
    end

    //=========================================================================
    // 寄存器与存储
    //=========================================================================
    reg  [4:0]  sh0, sh1, sh2, sh3, sh4;   // 每层 requant 右移位数
    reg  [13:0] waddr_r;
    reg         whalf_r;
    reg  [7:0]  baddr_r;

    // 仿真/实现统一按 12-bit 地址深度建数组：2304 词以外的 padding 地址会被
    // 截断到 12-bit，深度 2304 的数组在 xsim 里读越界会返回 x，导致 MAC 污染。
    reg  [63:0] mem_a [0:4095];
    reg  [63:0] mem_b [0:4095];
    reg  [63:0] q_a, q_b;

    reg  [7:0]  wb0 [0:2047];  reg [7:0] wb1 [0:2047];
    reg  [7:0]  wb2 [0:2047];  reg [7:0] wb3 [0:2047];
    reg  [7:0]  wb4 [0:2047];  reg [7:0] wb5 [0:2047];
    reg  [7:0]  wb6 [0:2047];  reg [7:0] wb7 [0:2047];

    reg  [31:0] bb0 [0:15]; reg [31:0] bb1 [0:15];
    reg  [31:0] bb2 [0:15]; reg [31:0] bb3 [0:15];
    reg  [31:0] bb4 [0:15]; reg [31:0] bb5 [0:15];
    reg  [31:0] bb6 [0:15]; reg [31:0] bb7 [0:15];

    generate
    if (WEIGHT_INIT != 0) begin : g_init
        integer i;
        initial begin
            sh0 = 5'd10; sh1 = 5'd10; sh2 = 5'd10; sh3 = 5'd10; sh4 = 5'd10;
            $readmemh("w0.mem", wb0); $readmemh("w1.mem", wb1);
            $readmemh("w2.mem", wb2); $readmemh("w3.mem", wb3);
            $readmemh("w4.mem", wb4); $readmemh("w5.mem", wb5);
            $readmemh("w6.mem", wb6); $readmemh("w7.mem", wb7);
            $readmemh("b0.mem", bb0); $readmemh("b1.mem", bb1);
            $readmemh("b2.mem", bb2); $readmemh("b3.mem", bb3);
            $readmemh("b4.mem", bb4); $readmemh("b5.mem", bb5);
            $readmemh("b6.mem", bb6); $readmemh("b7.mem", bb7);
        end
    end else begin : g_noinit
        initial begin
            sh0 = 5'd10; sh1 = 5'd10; sh2 = 5'd10; sh3 = 5'd10; sh4 = 5'd10;
        end
    end
    endgenerate

    //=========================================================================
    // 层参数
    //=========================================================================
    reg  [2:0]  st;
    reg  [2:0]  layer;
    reg         buf_sel;
    reg         issuing;

    reg [15:0] L_IC, L_OC, L_K, L_S, L_P, L_IN, L_OUT, L_GRP, L_WPPI, L_WBASE, L_BBASE;
    reg  [4:0] L_SHIFT;
    reg        L_RELU, L_PACK8;

    always @(*) begin
        case (layer)
        3'd0: begin L_IC=1;  L_OC=8;  L_K=3; L_S=2; L_P=1; L_IN=96; L_OUT=48;
                    L_GRP=1; L_WPPI=1; L_WBASE=0;    L_BBASE=0;  L_RELU=1; L_PACK8=1; end
        3'd1: begin L_IC=8;  L_OC=16; L_K=3; L_S=2; L_P=1; L_IN=48; L_OUT=24;
                    L_GRP=2; L_WPPI=1; L_WBASE=9;    L_BBASE=1;  L_RELU=1; L_PACK8=0; end
        3'd2: begin L_IC=16; L_OC=32; L_K=3; L_S=2; L_P=1; L_IN=24; L_OUT=12;
                    L_GRP=4; L_WPPI=2; L_WBASE=153;  L_BBASE=3;  L_RELU=1; L_PACK8=0; end
        3'd3: begin L_IC=32; L_OC=32; L_K=3; L_S=2; L_P=1; L_IN=12; L_OUT=6;
                    L_GRP=4; L_WPPI=4; L_WBASE=729;  L_BBASE=7;  L_RELU=1; L_PACK8=0; end
        default: begin
                    L_IC=32; L_OC=5;  L_K=1; L_S=1; L_P=0; L_IN=6;  L_OUT=6;
                    L_GRP=1; L_WPPI=4; L_WBASE=1881; L_BBASE=11; L_RELU=0; L_PACK8=0; end
        endcase
        case (layer)
        3'd0:    L_SHIFT = sh0;
        3'd1:    L_SHIFT = sh1;
        3'd2:    L_SHIFT = sh2;
        3'd3:    L_SHIFT = sh3;
        default: L_SHIFT = sh4;
        endcase
    end

    wire [15:0] KK = L_K * L_K;

    //=========================================================================
    // 计数器
    //=========================================================================
    reg [3:0]  c_grp;
    reg [6:0]  c_y, c_x;
    reg [5:0]  c_ic;
    reg [1:0]  c_ky, c_kx;

    wire signed [16:0] iy_s = $signed({1'b0,c_y}) * $signed({1'b0,L_S})
                            + $signed({2'b0,c_ky}) - $signed({1'b0,L_P});
    wire signed [16:0] ix_s = $signed({1'b0,c_x}) * $signed({1'b0,L_S})
                            + $signed({2'b0,c_kx}) - $signed({1'b0,L_P});
    wire in_ok = (iy_s >= 0) && (iy_s < $signed({1'b0,L_IN}))
              && (ix_s >= 0) && (ix_s < $signed({1'b0,L_IN}));

    wire [31:0] pix_idx  = iy_s[15:0] * L_IN + ix_s[15:0];
    wire [31:0] ird_addr = L_PACK8 ? (pix_idx >> 3)
                                   : (pix_idx * L_WPPI + {29'd0, c_ic[5:3]});
    wire [2:0]  ird_byte = L_PACK8 ? pix_idx[2:0] : c_ic[2:0];

    wire [15:0] w_addr   = L_WBASE + c_grp*(L_IC*KK) + c_ic*KK + c_ky*L_K + c_kx;
    wire [15:0] owr_addr = ((c_y * L_OUT) + c_x) * L_GRP + c_grp;

    wire last_k     = (c_kx == L_K[1:0]-1) && (c_ky == L_K[1:0]-1);
    wire first_step = (c_ic == 0) && (c_ky == 0) && (c_kx == 0);
    wire last_step  = (c_ic == L_IC[5:0]-1) && last_k;
    wire last_pix   = last_step && (c_x == L_OUT[6:0]-1) && (c_y == L_OUT[6:0]-1)
                                && (c_grp == L_GRP[3:0]-1);

    wire step_fire = (st == S_CALC) && issuing;

    //=========================================================================
    // 流水线 (只有两级寄存器, 因为 MAC 的累加器本身就是一个寄存器)
    //   A 级(组合) : 用计数器算地址, 打到 BRAM 地址端
    //   B 级(+1拍) : q_a/q_b 与权重数据就绪 -> 乘法器采样, acc 在本拍末尾更新
    //   W 级(+2拍) : acc 已经含完整累加结果 -> requant 并写回 mem
    //=========================================================================
    wire vld_a = step_fire;
    reg  vld_b, vld_w;
    reg  fs_b;
    reg  ls_b, ls_w;
    reg  lp1, lp2;
    reg [15:0] owr_b, owr_w;
    reg [3:0]  grp_b, grp_w;
    reg [4:0]  shf_b, shf_w;
    reg        rlu_b, rlu_w;

    always @(posedge aclk) begin
        if (!aresetn) begin
            vld_b<=0; vld_w<=0; fs_b<=0; ls_b<=0; ls_w<=0; lp1<=0; lp2<=0;
            owr_b<=0; owr_w<=0; grp_b<=0; grp_w<=0;
            shf_b<=0; shf_w<=0; rlu_b<=0; rlu_w<=0;
        end else begin
            vld_b <= vld_a;  vld_w <= vld_b;

            fs_b  <= first_step & vld_a;
            ls_b  <= last_step  & vld_a;  ls_w  <= ls_b;
            lp1   <= last_pix   & vld_a;  lp2   <= lp1;

            owr_b <= owr_addr; owr_w <= owr_b;
            grp_b <= c_grp;    grp_w <= grp_b;
            shf_b <= L_SHIFT;  shf_w <= shf_b;
            rlu_b <= L_RELU;   rlu_w <= rlu_b;
        end
    end

    //=========================================================================
    // 存储读出
    //=========================================================================
    // B 级数据: q_a/q_b 是上一拍按 ird_addr 读出的字, 因此字节选择与 padding
    // 有效位也必须一起打一拍, 否则会用"下一拍计数器"去切"上一拍的字".
    reg [2:0] ird_byte_b;
    reg       in_ok_b;
    always @(posedge aclk) begin
        if (!aresetn) begin
            ird_byte_b <= 3'd0;
            in_ok_b    <= 1'b0;
        end else begin
            ird_byte_b <= ird_byte;
            in_ok_b    <= in_ok;
        end
    end

    wire [63:0] rd_word = (buf_sel == 1'b0) ? q_a : q_b;
    wire [7:0]  in_byte = rd_word[ ird_byte_b*8 +: 8 ];
    wire [7:0]  in_data = in_ok_b ? in_byte : 8'h00;

    reg  [7:0]  w0,w1,w2,w3,w4,w5,w6,w7;
    reg  [31:0] bias_r [0:7];
    wire [10:0] w_addr_l = w_addr[10:0];

    always @(posedge aclk) begin
        w0 <= wb0[w_addr_l]; w1 <= wb1[w_addr_l];
        w2 <= wb2[w_addr_l]; w3 <= wb3[w_addr_l];
        w4 <= wb4[w_addr_l]; w5 <= wb5[w_addr_l];
        w6 <= wb6[w_addr_l]; w7 <= wb7[w_addr_l];
        bias_r[0] <= bb0[L_BBASE+c_grp]; bias_r[1] <= bb1[L_BBASE+c_grp];
        bias_r[2] <= bb2[L_BBASE+c_grp]; bias_r[3] <= bb3[L_BBASE+c_grp];
        bias_r[4] <= bb4[L_BBASE+c_grp]; bias_r[5] <= bb5[L_BBASE+c_grp];
        bias_r[6] <= bb6[L_BBASE+c_grp]; bias_r[7] <= bb7[L_BBASE+c_grp];
    end

    //=========================================================================
    // MAC: B 级采样
    //=========================================================================
    reg signed [31:0] acc [0:7];
    wire signed [7:0] in_s = in_data;
    wire signed [7:0] wv [0:7];
    assign wv[0]=w0; assign wv[1]=w1; assign wv[2]=w2; assign wv[3]=w3;
    assign wv[4]=w4; assign wv[5]=w5; assign wv[6]=w6; assign wv[7]=w7;

    genvar gi;
    generate
        for (gi=0; gi<8; gi=gi+1) begin : g_acc
            always @(posedge aclk) begin
                if (!aresetn) acc[gi] <= 32'sd0;
                else if (vld_b) begin
                    if (fs_b) acc[gi] <= $signed(bias_r[gi]) + $signed(wv[gi]) * $signed(in_s);
                    else      acc[gi] <= acc[gi]    + $signed(wv[gi]) * $signed(in_s);
                end
            end
        end
    endgenerate

    // 量化 / 截断 / ReLU  (W 级)
    reg [7:0] ob [0:7];
    generate
        for (gi=0; gi<8; gi=gi+1) begin : g_q
            wire signed [31:0] sh = acc[gi] >>> shf_w;
            wire signed [31:0] cl = (sh >  32'sd127) ?  32'sd127 :
                                    (sh < -32'sd127) ? -32'sd127 : sh;
            wire signed [31:0] rl = (rlu_w && (cl < 0)) ? 32'sd0 : cl;
            always @(*) ob[gi] = rl[7:0];
        end
    endgenerate

    wire       wr_mem = vld_w && ls_w && (st == S_CALC);
    wire [7:0] wr_be  = { ((grp_w*8+7) < L_OC), ((grp_w*8+6) < L_OC),
                          ((grp_w*8+5) < L_OC), ((grp_w*8+4) < L_OC),
                          ((grp_w*8+3) < L_OC), ((grp_w*8+2) < L_OC),
                          ((grp_w*8+1) < L_OC), ((grp_w*8+0) < L_OC) };
    wire [63:0] wr_word = { ob[7],ob[6],ob[5],ob[4],ob[3],ob[2],ob[1],ob[0] };

    //=========================================================================
    // AXI-Stream 输入
    //=========================================================================
    reg  [11:0] in_beat;
    wire [13:0] ld_word = {3'd0, in_beat[11:1]};
    wire [7:0]  ld_be   = in_beat[0] ? 8'hF0 : 8'h0F;
    // 偶数 beat 落低 4 字节, 奇数 beat 落高 4 字节
    wire [63:0] ld_data = in_beat[0] ? {s_axis_tdata, 32'd0}
                                     : {32'd0, s_axis_tdata};

    assign s_axis_tready = (st == S_LOAD);

    //=========================================================================
    // AXI-Stream 输出
    //   q_b 比当前 beat 早一拍读出, 因此读地址要超前一个字:
    //     owr_rd = (out_beat + 1) >> 1   ->  在 out_beat 前进/停顿时都成立
    //   store_go 让进入 S_STORE 后先空一拍完成首次预取
    //=========================================================================
    reg  [6:0] out_beat;
    reg        st_store_d;
    wire       store_go = (st == S_STORE) && st_store_d;
    wire [6:0] out_p1   = out_beat + 7'd1;
    wire [13:0] owr_rd  = {8'd0, out_p1[6:1]};

    always @(posedge aclk) begin
        if (!aresetn) st_store_d <= 1'b0;
        else          st_store_d <= (st == S_STORE);
    end

    assign m_axis_tdata  = out_beat[0] ? q_b[63:32] : q_b[31:0];
    assign m_axis_tkeep  = 4'hF;
    assign m_axis_tvalid = store_go && (out_beat < NBEAT_OUT);
    assign m_axis_tlast  = store_go && (out_beat == NBEAT_OUT-1);
    assign irq           = (st == S_DONE);

    //=========================================================================
    // 层缓冲端口  (乒乓: buf_sel=0 读A写B, buf_sel=1 读B写A)
    //=========================================================================
    wire        ld_sel = (st == S_LOAD);
    wire        a_we   = ld_sel || ((st == S_CALC) && (buf_sel == 1'b1) && wr_mem);
    wire [11:0] a_wa   = ld_sel ? ld_word[11:0] : owr_w[11:0];
    wire [7:0]  a_be   = ld_sel ? ld_be         : wr_be;
    wire [63:0] a_wd   = ld_sel ? ld_data       : wr_word;
    wire [11:0] a_ra   = ((st == S_CALC) && (buf_sel == 1'b0)) ? ird_addr[11:0] : 12'd0;

    always @(posedge aclk) begin
        if (a_we) begin
            if (a_be[0]) mem_a[a_wa][7:0]   <= a_wd[7:0];
            if (a_be[1]) mem_a[a_wa][15:8]  <= a_wd[15:8];
            if (a_be[2]) mem_a[a_wa][23:16] <= a_wd[23:16];
            if (a_be[3]) mem_a[a_wa][31:24] <= a_wd[31:24];
            if (a_be[4]) mem_a[a_wa][39:32] <= a_wd[39:32];
            if (a_be[5]) mem_a[a_wa][47:40] <= a_wd[47:40];
            if (a_be[6]) mem_a[a_wa][55:48] <= a_wd[55:48];
            if (a_be[7]) mem_a[a_wa][63:56] <= a_wd[63:56];
        end
        q_a <= mem_a[a_ra];
    end

    wire        b_we = (st == S_CALC) && (buf_sel == 1'b0) && wr_mem;
    wire [11:0] b_wa = owr_w[11:0];
    wire [7:0]  b_be = wr_be;
    wire [63:0] b_wd = wr_word;
    wire [11:0] b_ra = (st == S_STORE) ? owr_rd[11:0] :
                       ((buf_sel == 1'b1) ? ird_addr[11:0] : 12'd0);

    always @(posedge aclk) begin
        if (b_we) begin
            if (b_be[0]) mem_b[b_wa][7:0]   <= b_wd[7:0];
            if (b_be[1]) mem_b[b_wa][15:8]  <= b_wd[15:8];
            if (b_be[2]) mem_b[b_wa][23:16] <= b_wd[23:16];
            if (b_be[3]) mem_b[b_wa][31:24] <= b_wd[31:24];
            if (b_be[4]) mem_b[b_wa][39:32] <= b_wd[39:32];
            if (b_be[5]) mem_b[b_wa][47:40] <= b_wd[47:40];
            if (b_be[6]) mem_b[b_wa][55:48] <= b_wd[55:48];
            if (b_be[7]) mem_b[b_wa][63:56] <= b_wd[63:56];
        end
        q_b <= mem_b[b_ra];
    end

    //=========================================================================
    // 主控制
    //=========================================================================
    wire start_pulse = wr_fire && (awaddr_r[7:2] == 6'h00) && wdata_r[0];

    integer k;
    always @(posedge aclk) begin
        if (!aresetn) begin
            st<=S_IDLE; layer<=0; buf_sel<=0; issuing<=0;
            c_grp<=0; c_y<=0; c_x<=0; c_ic<=0; c_ky<=0; c_kx<=0;
            in_beat<=0; out_beat<=0;
            waddr_r<=0; whalf_r<=0; baddr_r<=0;
        end else begin
            // ---- AXI-Lite 写 ----
            if (wr_fire) begin
                case (awaddr_r[7:2])
                6'h02: sh0 <= wdata_r[4:0];
                6'h03: sh1 <= wdata_r[4:0];
                6'h04: sh2 <= wdata_r[4:0];
                6'h05: sh3 <= wdata_r[4:0];
                6'h06: sh4 <= wdata_r[4:0];
                6'h07: begin waddr_r <= wdata_r[13:0]; whalf_r <= wdata_r[16]; end
                6'h08: begin
                    if (!whalf_r) begin
                        wb0[waddr_r[10:0]] <= wdata_r[7:0];
                        wb1[waddr_r[10:0]] <= wdata_r[15:8];
                        wb2[waddr_r[10:0]] <= wdata_r[23:16];
                        wb3[waddr_r[10:0]] <= wdata_r[31:24];
                    end else begin
                        wb4[waddr_r[10:0]] <= wdata_r[7:0];
                        wb5[waddr_r[10:0]] <= wdata_r[15:8];
                        wb6[waddr_r[10:0]] <= wdata_r[23:16];
                        wb7[waddr_r[10:0]] <= wdata_r[31:24];
                    end
                end
                6'h09: baddr_r <= wdata_r[7:0];
                6'h0A: case (baddr_r[2:0])
                       3'd0: bb0[baddr_r[7:3]] <= wdata_r;
                       3'd1: bb1[baddr_r[7:3]] <= wdata_r;
                       3'd2: bb2[baddr_r[7:3]] <= wdata_r;
                       3'd3: bb3[baddr_r[7:3]] <= wdata_r;
                       3'd4: bb4[baddr_r[7:3]] <= wdata_r;
                       3'd5: bb5[baddr_r[7:3]] <= wdata_r;
                       3'd6: bb6[baddr_r[7:3]] <= wdata_r;
                       default: bb7[baddr_r[7:3]] <= wdata_r;
                       endcase
                default: ;
                endcase
            end

            // ---- 状态机 ----
            case (st)
            S_IDLE: if (start_pulse) begin
                layer<=0; buf_sel<=0; in_beat<=0; out_beat<=0;
                c_grp<=0; c_y<=0; c_x<=0; c_ic<=0; c_ky<=0; c_kx<=0;
                issuing<=0; st<=S_LOAD;
            end

            S_LOAD: if (s_axis_tvalid && s_axis_tready) begin
                if (in_beat == NBEAT_IN-1) begin
                    in_beat<=0;
                    c_grp<=0; c_y<=0; c_x<=0; c_ic<=0; c_ky<=0; c_kx<=0;
                    issuing<=1'b1; st<=S_CALC;
                end else in_beat <= in_beat + 12'd1;
            end

            S_CALC: begin
                // 计数器推进
                if (step_fire && !last_pix) begin
                    if (c_kx == L_K[1:0]-1) begin
                        c_kx <= 0;
                        if (c_ky == L_K[1:0]-1) begin
                            c_ky <= 0;
                            if (c_ic == L_IC[5:0]-1) begin
                                c_ic <= 0;
                                if (c_x == L_OUT[6:0]-1) begin
                                    c_x <= 0;
                                    if (c_y == L_OUT[6:0]-1) begin
                                        c_y <= 0;
                                        if (c_grp == L_GRP[3:0]-1) c_grp <= 0;
                                        else c_grp <= c_grp + 1'b1;
                                    end else c_y <= c_y + 1'b1;
                                end else c_x <= c_x + 1'b1;
                            end else c_ic <= c_ic + 1'b1;
                        end else c_ky <= c_ky + 1'b1;
                    end else c_kx <= c_kx + 1'b1;
                end
                if (step_fire && last_pix) issuing <= 1'b0;

                // 层切换 (流水线排空后)
                if (vld_w && lp2) begin
                    if (layer == 3'd4) begin
                        st <= S_STORE; out_beat <= 0;
                    end else begin
                        layer   <= layer + 3'd1;
                        buf_sel <= ~buf_sel;
                        c_grp<=0; c_y<=0; c_x<=0; c_ic<=0; c_ky<=0; c_kx<=0;
                        issuing<=1'b1;
                    end
                end
            end

            S_STORE: if (m_axis_tvalid && m_axis_tready) begin
                if (out_beat == NBEAT_OUT-1) begin out_beat<=0; st<=S_DONE; end
                else out_beat <= out_beat + 1'b1;
            end

            S_DONE: if (start_pulse) begin
                layer<=0; buf_sel<=0; in_beat<=0; out_beat<=0;
                c_grp<=0; c_y<=0; c_x<=0; c_ic<=0; c_ky<=0; c_kx<=0;
                issuing<=0; st<=S_LOAD;
            end
            default: st <= S_IDLE;
            endcase
        end
    end

    //=========================================================================
    // AXI-Lite 读数据
    //=========================================================================
    // 注意: rdata_r 只能在本 always 块里驱动, 读状态机那个 always 块不能再碰它,
    //       否则综合报 [Synth 8-6859] multi-driven net
    always @(posedge aclk) begin
        if (!aresetn) rdata_r <= 32'd0;
        else case (araddr_r[7:2])
        6'h00: rdata_r <= 32'd0;
        6'h01: rdata_r <= {29'd0, (st==S_DONE),
                                   (st==S_LOAD)||(st==S_CALC)||(st==S_STORE),
                                   (st!=S_IDLE)};
        6'h02: rdata_r <= {27'd0, sh0};
        6'h03: rdata_r <= {27'd0, sh1};
        6'h04: rdata_r <= {27'd0, sh2};
        6'h05: rdata_r <= {27'd0, sh3};
        6'h06: rdata_r <= {27'd0, sh4};
        6'h0F: rdata_r <= 32'h0102_0001;
        default: rdata_r <= 32'hDEAD_BEEF;
        endcase
    end

endmodule
