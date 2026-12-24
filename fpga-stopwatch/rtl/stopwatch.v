`timescale 1ns / 1ps
//高闻博 2451279 自动化
module stopwatch (
    input  wire        clk,        // 100MHz (P17)
    input  wire        rst_n,      // S6 复位, 低有效 (P15)
    input  wire        btn_start,  // S2 启动 (R15)
    input  wire        btn_stop,   // S0 停止/查阅 (R11)
    input  wire        btn_lap,    // S4 跑圈 (U4)
    input  wire [7:0]  dip_sw,     // SW7-0 开关输入
    output reg  [7:0]  led,
    output reg  [7:0]  seg_cs_n,
    output reg  [7:0]  seg_a,
    output reg  [7:0]  seg_b
);
    // SW7拨码开关统一取反：往上拨(ON) = 1 (有效)； 往下拨(OFF) = 0 (无效)
    //SW0-SW6拨码开关统一往上拨= 0 (无效)； 往下拨=1 (有效)
    // 这样 sw[7] 上拨开启倒计时，sw[5:0] 下拨代表对应的二进制时间数值
    wire [7:0] sw = ~dip_sw;
    reg [19:0] cnt_s, cnt_t, cnt_l;
    reg db_s, db_t, db_l;
    reg db_s_r, db_t_r, db_l_r;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt_s<=0; cnt_t<=0; cnt_l<=0;
            db_s<=0; db_t<=0; db_l<=0;
            db_s_r<=0; db_t_r<=0; db_l_r<=0;
        end else begin
            if (btn_start==db_s) cnt_s<=0;
            else if (cnt_s>=999_999) begin db_s<=btn_start; cnt_s<=0; end
            else cnt_s<=cnt_s+1;
            db_s_r<=db_s;

            if (btn_stop==db_t) cnt_t<=0;
            else if (cnt_t>=999_999) begin db_t<=btn_stop; cnt_t<=0; end
            else cnt_t<=cnt_t+1;
            db_t_r<=db_t;

            if (btn_lap==db_l) cnt_l<=0;
            else if (cnt_l>=999_999) begin db_l<=btn_lap; cnt_l<=0; end
            else cnt_l<=cnt_l+1;
            db_l_r<=db_l;
        end
    end

    wire pe_start = db_s & ~db_s_r;
    wire pe_stop  = db_t & ~db_t_r;
    wire pe_lap   = db_l & ~db_l_r;

    //============================================================
    //时基发生器
    //============================================================
    reg [19:0] tick_cnt;
    reg tick_10ms;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin tick_cnt<=0; tick_10ms<=0; end
        else if (tick_cnt==999_999) begin tick_cnt<=0; tick_10ms<=1; end
        else begin tick_cnt<=tick_cnt+1; tick_10ms<=0; end
    end

    reg [25:0] blink_cnt;
    reg blink_1hz;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin blink_cnt<=0; blink_1hz<=0; end
        else if (blink_cnt==49_999_999) begin blink_cnt<=0; blink_1hz<=~blink_1hz; end
        else blink_cnt<=blink_cnt+1;
    end

    reg [23:0] flow_cnt;
    reg [2:0]  flow_pos;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin flow_cnt<=0; flow_pos<=0; end
        else if (flow_cnt==9_999_999) begin flow_cnt<=0; flow_pos<=flow_pos+1; end
        else flow_cnt<=flow_cnt+1;
    end

    //============================================================
    // 显式状态机
    //============================================================
    localparam S_IDLE = 3'd0;
    localparam S_RUN  = 3'd1;
    localparam S_TMR  = 3'd2;
    localparam S_STOP = 3'd3;
    localparam S_VIEW = 3'd4;
    reg [2:0]  state;
    reg [6:0]  r_cs;
    reg [5:0]  r_sc, r_mc;
    // 跑圈存储
    reg [5:0]  lap_mc [0:3];
    reg [5:0]  lap_sc [0:3];
    reg [6:0]  lap_cs [0:3];
    reg [2:0]  lap_rp;
    reg [2:0]  lap_cnt;
    reg        timer_done;
    integer k;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_IDLE;
            r_cs<=0; r_sc<=0; r_mc<=0;
            lap_rp<=0; lap_cnt<=0; timer_done<=0;
            for (k=0; k<4; k=k+1) begin
                lap_mc[k]<=0; lap_sc[k]<=0; lap_cs[k]<=0;
            end
        end else begin
            case (state)
            //==== 待机状态 ====
            S_IDLE: begin
                timer_done <= 0;
                if (pe_start) begin
                    if (sw[7] && sw[5:0] == 6'd0) begin
                    end else if (sw[7]) begin
                        state   <= S_TMR;
                        r_cs    <= 7'd99;    // 倒计时从 .99 开始
                        r_mc    <= 6'd0;     // 分钟 0
                        r_sc    <= 6'd59;    // 秒 59
                        lap_cnt <= 0;
                        for (k=0; k<4; k=k+1) begin
                            lap_mc[k]<=0; lap_sc[k]<=0; lap_cs[k]<=0;
                        end
                    end else begin
                        state   <= S_RUN;
                        r_cs<=0; r_sc<=0; r_mc<=0;
                        lap_cnt <= 0;
                        for (k=0; k<4; k=k+1) begin
                            lap_mc[k]<=0; lap_sc[k]<=0; lap_cs[k]<=0;
                        end
                    end
                end
            end

            //==== 正计时运行状态 ====
            S_RUN: begin
                if (pe_stop) begin
                    state <= S_STOP; 
                end

                if (pe_lap && (lap_cnt < 3'd4)) begin
                    lap_mc[lap_cnt[1:0]] <= r_mc;
                    lap_sc[lap_cnt[1:0]] <= r_sc;
                    lap_cs[lap_cnt[1:0]] <= r_cs;
                    lap_cnt <= lap_cnt + 3'd1;
                end

                if (tick_10ms) begin
                    if (r_cs==7'd99) begin
                        r_cs <= 0;
                        if (r_sc==6'd59) begin
                            r_sc <= 0;
                            r_mc <= (r_mc==6'd59) ? 6'd0 : r_mc + 6'd1;
                        end else
                            r_sc <= r_sc + 6'd1;
                    end else
                        r_cs <= r_cs + 7'd1;
                end
            end

            //==== 倒计时运行状态 ====
            S_TMR: begin
                if (pe_stop) begin
                    state <= S_STOP; 
                end

                if (pe_lap && (lap_cnt < 3'd4)) begin
                    lap_mc[lap_cnt[1:0]] <= r_mc;
                    lap_sc[lap_cnt[1:0]] <= r_sc;
                    lap_cs[lap_cnt[1:0]] <= r_cs;
                    lap_cnt <= lap_cnt + 3'd1;
                end

                if (tick_10ms) begin
                    if (r_cs==0 && r_sc==0 && r_mc==0) begin
                        state <= S_STOP;  
                        timer_done <= 1;  
                    end else if (r_cs==0) begin
                        r_cs <= 7'd99;    // 毫秒借位从 99 开始
                        if (r_sc==0) begin
                            r_sc <= 6'd59;
                            r_mc <= r_mc - 6'd1;
                        end else
                            r_sc <= r_sc - 6'd1;
                    end else
                        r_cs <= r_cs - 7'd1;
                end
            end

            //==== 停止/结束状态 ====
            S_STOP: begin
                if (pe_start) begin
                    timer_done <= 0;
                    if (sw[7] && sw[5:0] != 6'd0) begin
                        state <= S_TMR;
                        r_cs <= 7'd99;
                        r_mc <= 6'd0;
                        r_sc <= 6'd59;
                        lap_cnt <= 0;
                        for (k=0; k<4; k=k+1) begin
                            lap_mc[k]<=0; lap_sc[k]<=0; lap_cs[k]<=0;
                        end
                    end else if (!sw[7]) begin
                        state <= S_RUN;
                        r_cs<=0; r_sc<=0; r_mc<=0;
                        lap_cnt <= 0;
                        for (k=0; k<4; k=k+1) begin
                            lap_mc[k]<=0; lap_sc[k]<=0; lap_cs[k]<=0;
                        end
                    end
                end

                if (pe_stop && (lap_cnt > 3'd0)) begin
                    state  <= S_VIEW;
                    lap_rp <= 3'd0; 
                end
            end

            //==== 查看跑圈读数状态 ====
            S_VIEW: begin
                if (pe_stop) begin
                    if (lap_rp == lap_cnt - 3'd1)
                        state <= S_STOP;         
                    else
                        lap_rp <= lap_rp + 3'd1; 
                end

                if (pe_start) begin
                    timer_done <= 0;
                    if (sw[7] && sw[5:0] != 6'd0) begin
                        state <= S_TMR;
                        r_cs <= 7'd99;
                        r_mc <= 6'd0;
                        r_sc <= 6'd59;
                    end else begin
                        state <= S_RUN;
                        r_cs<=0; r_sc<=0; r_mc<=0;
                    end
                    lap_cnt <= 0;
                    for (k=0; k<4; k=k+1) begin
                        lap_mc[k]<=0; lap_sc[k]<=0; lap_cs[k]<=0;
                    end
                end
            end

            default: state <= S_IDLE;
            endcase
        end
    end

    //============================================================
    // 显示数据多路选择与数码管译码逻辑
    //============================================================
    reg [5:0] d_mc, d_sc;
    reg [6:0] d_cs;

    always @(*) begin
        if (state == S_VIEW) begin
            d_mc = lap_mc[lap_rp[1:0]];
            d_sc = lap_sc[lap_rp[1:0]];
            d_cs = lap_cs[lap_rp[1:0]];
        end else begin
            d_mc = r_mc;
            d_sc = r_sc;
            d_cs = r_cs;
        end
    end

    reg [3:0] bcd_cs_h, bcd_cs_l;
    reg [3:0] bcd_sc_h, bcd_sc_l;
    reg [3:0] bcd_mc_h, bcd_mc_l;

    always @(*) begin
        if      (d_cs<7'd10) begin bcd_cs_h=0; bcd_cs_l=d_cs[3:0];  end
        else if (d_cs<7'd20) begin bcd_cs_h=1; bcd_cs_l=d_cs-7'd10; end
        else if (d_cs<7'd30) begin bcd_cs_h=2; bcd_cs_l=d_cs-7'd20; end
        else if (d_cs<7'd40) begin bcd_cs_h=3; bcd_cs_l=d_cs-7'd30; end
        else if (d_cs<7'd50) begin bcd_cs_h=4; bcd_cs_l=d_cs-7'd40; end
        else if (d_cs<7'd60) begin bcd_cs_h=5; bcd_cs_l=d_cs-7'd50; end
        else if (d_cs<7'd70) begin bcd_cs_h=6; bcd_cs_l=d_cs-7'd60; end
        else if (d_cs<7'd80) begin bcd_cs_h=7; bcd_cs_l=d_cs-7'd70; end
        else if (d_cs<7'd90) begin bcd_cs_h=8; bcd_cs_l=d_cs-7'd80; end
        else                 begin bcd_cs_h=9; bcd_cs_l=d_cs-7'd90; end

        if      (d_sc<6'd10) begin bcd_sc_h=0; bcd_sc_l=d_sc[3:0];  end
        else if (d_sc<6'd20) begin bcd_sc_h=1; bcd_sc_l=d_sc-6'd10; end
        else if (d_sc<6'd30) begin bcd_sc_h=2; bcd_sc_l=d_sc-6'd20; end
        else if (d_sc<6'd40) begin bcd_sc_h=3; bcd_sc_l=d_sc-6'd30; end
        else if (d_sc<6'd50) begin bcd_sc_h=4; bcd_sc_l=d_sc-6'd40; end
        else if (d_sc<6'd60) begin bcd_sc_h=5; bcd_sc_l=d_sc-6'd50; end
        else                 begin bcd_sc_h=6; bcd_sc_l=d_sc-6'd60; end

        if      (d_mc<6'd10) begin bcd_mc_h=0; bcd_mc_l=d_mc[3:0];  end
        else if (d_mc<6'd20) begin bcd_mc_h=1; bcd_mc_l=d_mc-6'd10; end
        else if (d_mc<6'd30) begin bcd_mc_h=2; bcd_mc_l=d_mc-6'd20; end
        else if (d_mc<6'd40) begin bcd_mc_h=3; bcd_mc_l=d_mc-6'd30; end
        else if (d_mc<6'd50) begin bcd_mc_h=4; bcd_mc_l=d_mc-6'd40; end
        else                 begin bcd_mc_h=5; bcd_mc_l=d_mc-6'd50; end
    end

    //============================================================
    // 数码管扫描驱动
    //============================================================
    reg [16:0] scan_cnt;
    reg [2:0]  scan_pos;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin scan_cnt<=0; scan_pos<=0; end
        else if (scan_cnt==99_999) begin
            scan_cnt <= 0;
            scan_pos <= (scan_pos==3'd5) ? 3'd0 : scan_pos + 3'd1;
        end else
            scan_cnt <= scan_cnt+1;
    end

    function [7:0] seg_enc;
        input [3:0] val;
        input dot;
        begin
            case (val)
                4'd0: seg_enc={dot,7'h3F}; 4'd1: seg_enc={dot,7'h06};
                4'd2: seg_enc={dot,7'h5B}; 4'd3: seg_enc={dot,7'h4F};
                4'd4: seg_enc={dot,7'h66}; 4'd5: seg_enc={dot,7'h6D};
                4'd6: seg_enc={dot,7'h7D}; 4'd7: seg_enc={dot,7'h07};
                4'd8: seg_enc={dot,7'h7F}; 4'd9: seg_enc={dot,7'h6F};
                default: seg_enc={dot,7'h00};
            endcase
        end
    endfunction

    reg [7:0] seg_val;
    always @(*) begin
        case (scan_pos)
            3'd0: seg_val=seg_enc(bcd_mc_h, 1'b0);
            3'd1: seg_val=seg_enc(bcd_mc_l, 1'b1);
            3'd2: seg_val=seg_enc(bcd_sc_h, 1'b0);
            3'd3: seg_val=seg_enc(bcd_sc_l, 1'b1);
            3'd4: seg_val=seg_enc(bcd_cs_h, 1'b0);
            3'd5: seg_val=seg_enc(bcd_cs_l, 1'b0);
            default: seg_val=8'h00;
        endcase
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            seg_cs_n<=8'hFF; seg_a<=8'h00; seg_b<=8'h00;
        end else begin
            seg_cs_n <= (8'h01 << scan_pos);
            if (scan_pos<=3'd3) begin
                seg_a <= seg_val;
                seg_b <= 8'h00;
            end else begin
                seg_a <= 8'h00;
                seg_b <= seg_val;
            end
        end
    end

    //============================================================
    //  LED指示
    //============================================================
    wire [7:0] flow_led = (8'h01 << flow_pos);

    always @(*) begin
        case (state)
            S_IDLE:  led = 8'h55;
            S_RUN:   led = flow_led;
            S_TMR:   led = {8{blink_1hz}} & 8'hAA;
            S_STOP:  led = timer_done ? {8{blink_1hz}} : 8'h55;
            S_VIEW:  led = (8'h01 << lap_rp[1:0]); 
            default: led = 8'h55;
        endcase
    end

endmodule