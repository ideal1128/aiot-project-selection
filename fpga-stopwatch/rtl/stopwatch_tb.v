`timescale 1ns / 1ps
//2451279 高闻博 自动化
module stopwatch_tb;

    reg clk;
    reg rst_n;
    reg btn_start;
    reg btn_stop;
    reg btn_lap;
    reg [7:0] dip_sw;

    wire [7:0] led;
    wire [7:0] seg_cs_n;
    wire [7:0] seg_a;
    wire [7:0] seg_b;

    stopwatch uut (
        .clk(clk),
        .rst_n(rst_n),
        .btn_start(btn_start),
        .btn_stop(btn_stop),
        .btn_lap(btn_lap),
        .dip_sw(dip_sw),
        .led(led),
        .seg_cs_n(seg_cs_n),
        .seg_a(seg_a),
        .seg_b(seg_b)
    );

    initial begin
        clk = 0;
        forever #5 clk = ~clk;
    end

    task press_start;
        begin
            btn_start = 1;
            #20000000;
            btn_start = 0;
        end
    endtask

    task press_stop;
        begin
            btn_stop = 1;
            #20000000;
            btn_stop = 0;
        end
    endtask

    task press_lap;
        begin
            btn_lap = 1;
            #20000000;
            btn_lap = 0;
        end
    endtask

    initial begin
        rst_n = 0;
        btn_start = 0;
        btn_stop = 0;
        btn_lap = 0;
        dip_sw = 8'hFF;
        #1000;
        
        rst_n = 1;
        #1000;

        $display("===== 正计时测试 =====");
        press_start;
        #1000000000;

        $display("===== 记录跑圈 =====");
        press_lap;
        #500000000;
        press_lap;
        #500000000;
        press_lap;
        #500000000;
        press_lap;
        #500000000;

        $display("===== 停止 =====");
        press_stop;
        #1000000;

        $display("===== 查看跑圈 =====");
        press_stop;
        #500000;
        press_stop;
        #500000;
        press_stop;
        #500000;
        press_stop;
        #500000;

        $display("===== 倒计时测试 =====");
        rst_n = 0;
        #1000;
        rst_n = 1;
        #1000;
        
        dip_sw = 8'h7F;
        press_start;
        #2000000000;

        $display("===== 测试完成 =====");
        #1000;
        $finish;
    end

endmodule