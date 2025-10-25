/*-----------------------------------------------------------------------
                                 \\\|///
                               \\  - -  //
                                (  @ @  )
+-----------------------------oOOo-(_)-oOOo-----------------------------+
CONFIDENTIAL IN CONFIDENCE
This confidential and proprietary software may be only used as authorized
by a licensing agreement from CrazyBingo (Thereturnofbingo).
In the event of publication, the following notice is applicable:
Copyright (C) 2013-20xx CrazyBingo Corporation
The entire notice above must be reproduced on all authorized copies.
Author              :       CrazyBingo
Technology blogs    :       www.crazyfpga.com
Email Address       :       crazyfpga@vip.qq.com
Filename            :       VIP_YCbCr444_RGB888.v
Date                :       2014-05-03
Description         :       The testbench of VIP_YCbCr444_RGB888.
Modification History    :
Date            By          Version         Change Description
=========================================================================
14/05/03        CrazyBingo  1.0             Original
-------------------------------------------------------------------------
|                                     Oooo                              |
+-------------------------------oooO--(   )-----------------------------+
                               (   )   ) /
                                \ (   (_/
                                 \_)
-----------------------------------------------------------------------*/

`timescale 1ns/1ns
module VIP_RAW8_RGB888
#(
    parameter   [13:0]  IMG_HDISP = 640,    //640*480
    parameter   [13:0]  IMG_VDISP = 480
)
(
    //全局时钟
    input               clk,                // CMOS视频像素时钟
    input               rst_n,              // 全局复位
    
    input       [1:0]   mirror,             // 镜像控制

    // CMOS YCbCr444 数据输出
    input               per_frame_vsync,    // 准备图像数据的垂直同步有效信号
    input               per_frame_href,     // 准备图像数据的行有效信号
    input               per_frame_hsync, 
    input       [7:0]   per_img_RAW,        // 准备图像数据8位RAW数据

    
    // CMOS RGB888 数据输出
    output              post_frame_vsync,   // 处理后图像数据的垂直同步有效信号
    output              post_frame_href,    // 处理后图像数据的行有效信号
    output              post_frame_hsync,   // 处理后图像数据的行有效信号
    output reg  [7:0]   post_img_red,       // 准备处理的红色数据
    output reg  [7:0]   post_img_green,     // 准备处理的绿色数据
    output reg  [7:0]   post_img_blue       // 准备处理的蓝色数据
);

//----------------------------------------------------
// 生成8位3x3矩阵用于视频图像处理
    // 图像数据已被处理
wire                matrix_frame_vsync; // 准备图像数据的垂直同步有效信号
wire                matrix_frame_href;  // 准备图像数据的行有效信号
wire                matrix_frame_hsync; // 准备图像数据的行有效信号
wire        [7:0]   matrix_p11, matrix_p12, matrix_p13; // 3x3矩阵输出
wire        [7:0]   matrix_p21, matrix_p22, matrix_p23;
wire        [7:0]   matrix_p31, matrix_p32, matrix_p33;
VIP_Matrix_Generate_3X3_8Bit    
#(
    .IMG_HDISP  (IMG_HDISP),    //640*480
    .IMG_VDISP  (IMG_VDISP)
)
u_VIP_Matrix_Generate_3X3_8Bit
(
    //全局时钟
    .clk                    (clk),                  // CMOS视频像素时钟
    .rst_n                  (rst_n),                // 全局复位

    // 准备处理的图像数据
    .per_frame_vsync        (per_frame_vsync),      // 准备图像数据的垂直同步有效信号
    .per_frame_href         (per_frame_href),       // 准备图像数据的行有效信号
    .per_frame_hsync        (per_frame_hsync),      // 准备图像数据的行有效信号
    .per_img_Y              (per_img_RAW),          // 准备图像亮度输入

    // 图像数据已被处理
    .matrix_frame_vsync     (matrix_frame_vsync),   // 处理后图像数据的垂直同步有效信号
    .matrix_frame_href      (matrix_frame_href),    // 处理后图像数据的行有效信号
    .matrix_frame_hsync     (matrix_frame_hsync),   // 处理后图像数据的行有效信号
    .matrix_p11(matrix_p11),    .matrix_p12(matrix_p12),    .matrix_p13(matrix_p13),    // 3x3矩阵输出
    .matrix_p21(matrix_p21),    .matrix_p22(matrix_p22),    .matrix_p23(matrix_p23),
    .matrix_p31(matrix_p31),    .matrix_p32(matrix_p32),    .matrix_p33(matrix_p33)
);


//-------------------------------------------------------------
// 同步帧的垂直同步和行有效信号，并生成帧开始和结束信号
reg     matrix_frame_href_r;
always@(posedge clk or negedge rst_n)
begin
    if(!rst_n)
        matrix_frame_href_r <= 0;
    else
        matrix_frame_href_r <= matrix_frame_href;
end
wire    matrix_frame_href_end   =   (matrix_frame_href_r & ~matrix_frame_href) ? 1'b1 : 1'b0;   // 行结束信号

//----------------------------------------
// 计数帧行
reg [10:0]  line_cnt;
always@(posedge clk or negedge rst_n)
begin
    if(!rst_n)
        line_cnt <= 0;
    else if(matrix_frame_vsync == 1'b1) // 帧有效
            begin
            if(matrix_frame_href_end)
                line_cnt <= (line_cnt < IMG_VDISP - 1'b1) ? line_cnt + 1'b1 : 11'd0;
            else
                line_cnt <= line_cnt;
            end
        else
            line_cnt <= 0;
    end

    //----------------------------------------
    // 计数像素
    reg [13:0]  point_cnt;
    always@(posedge clk or negedge rst_n)
    begin
        if(!rst_n)
            point_cnt <= 0;
        else if(matrix_frame_href == 1'b1)  // 行有效
            point_cnt <= (line_cnt < IMG_HDISP - 1'b1) ? point_cnt + 1'b1 : 11'd0;
        else
            point_cnt <= 0;
    end

    //--------------------------------------
    // 将 RAW 转换为 RGB888 格式
    //
    localparam  OddLINE_OddPOINT    =   2'b11;  // 奇数行 + 奇数点
    localparam  OddLINE_Even_POINT  =   2'b10;  // 奇数行 + 偶数点
    localparam  EvenLINE_OddPOINT   =   2'b01;  // 偶数行 + 奇数点
    localparam  EvenLINE_EvenPOINT  =   2'b00;  // 偶数行 + 偶数点
    reg [9:0]   post_img_red_r;
    reg [9:0]   post_img_green_r;
    reg [9:0]   post_img_blue_r;
    always@(posedge clk or negedge rst_n)
    begin
        if(!rst_n)
        begin
            post_img_red_r  <=  0;
            post_img_green_r<=  0;
            post_img_blue_r <=  0;
        end
        else
        begin
            case(mirror)
                2'b10 : 
                begin
                    case({line_cnt[0], point_cnt[0]})
                        //-------------------------GRGR...GRGR--------------------//
                        OddLINE_OddPOINT:   // 奇数行 + 奇数点
                        begin   // 中心红色
                            post_img_red_r  <=  matrix_p22;
                            post_img_green_r<=  (matrix_p12 + matrix_p21 + matrix_p23 + matrix_p32)>>2;
                            post_img_blue_r <=  (matrix_p11 + matrix_p13 + matrix_p31 + matrix_p33)>>2;
                        end
                        OddLINE_Even_POINT: // 奇数行 + 偶数点
                        begin   // 中心绿色  
                            post_img_red_r  <=  (matrix_p21 + matrix_p23)>>1;
                            post_img_green_r<=  matrix_p22;
                            post_img_blue_r <=  (matrix_p12 + matrix_p32)>>1;
                        end
                        //-------------------------BGBG...BGBG--------------------//
                        EvenLINE_OddPOINT:  // 偶数行 + 奇数点
                        begin   // 中心绿色
                            post_img_red_r  <=  (matrix_p12 + matrix_p32)>>1;
                            post_img_green_r<=  matrix_p22;
                            post_img_blue_r <=  (matrix_p21 + matrix_p23)>>1;
                        end
                        EvenLINE_EvenPOINT: // 偶数行 + 偶数点
                        begin   // 中心蓝色
                            post_img_red_r  <=  (matrix_p11 + matrix_p13 + matrix_p31 + matrix_p33)>>2;
                            post_img_green_r<=  (matrix_p12 + matrix_p21 + matrix_p23 + matrix_p32)>>2;
                            post_img_blue_r <=  matrix_p22;     
                        end
                    endcase
                end
                2'b11 : 
                begin
                    case({line_cnt[0], point_cnt[0]})
                       //-------------------------GRGR...GRGR--------------------//
                       OddLINE_OddPOINT:   // 奇数行 + 奇数点
                       begin   // 中心绿色  
                           post_img_red_r  <=  (matrix_p21 + matrix_p23)>>1;
                           post_img_green_r<=  matrix_p22;
                           post_img_blue_r <=  (matrix_p12 + matrix_p32)>>1;
                       end
                       OddLINE_Even_POINT: // 奇数行 + 偶数点
                       begin   // 中心红色
                           post_img_red_r  <=  matrix_p22;
                           post_img_green_r<=  (matrix_p12 + matrix_p21 + matrix_p23 + matrix_p32)>>2;
                           post_img_blue_r <=  (matrix_p11 + matrix_p13 + matrix_p31 + matrix_p33)>>2;
                       end
                       //-------------------------BGBG...BGBG--------------------//
                       EvenLINE_OddPOINT:  // 偶数行 + 奇数点
                       begin   // 中心蓝色
                           post_img_red_r  <=  (matrix_p11 + matrix_p13 + matrix_p31 + matrix_p33)>>2;
                           post_img_green_r<=  (matrix_p12 + matrix_p21 + matrix_p23 + matrix_p32)>>2;
                           post_img_blue_r <=  matrix_p22;     
                       end
                       EvenLINE_EvenPOINT: // 偶数行 + 偶数点
                       begin   // 中心绿色
                           post_img_red_r  <=  (matrix_p12 + matrix_p32)>>1;
                           post_img_green_r<=  matrix_p22;
                           post_img_blue_r <=  (matrix_p21 + matrix_p23)>>1;
                       end
                    endcase
                end
                2'b00 : 
                begin
                    case({line_cnt[0], point_cnt[0]})
                        //-------------------------GBGB...GBGB--------------------//
                        OddLINE_OddPOINT:   // 奇数行 + 奇数点
                        begin   // 中心绿色
                            post_img_red_r  <=  (matrix_p12 + matrix_p32)>>1;
                            post_img_green_r<=  matrix_p22;
                            post_img_blue_r <=  (matrix_p21 + matrix_p23)>>1;
                        end
                        OddLINE_Even_POINT: // 奇数行 + 偶数点
                        begin   // 中心蓝色
                            post_img_red_r  <=  (matrix_p11 + matrix_p13 + matrix_p31 + matrix_p33)>>2;
                            post_img_green_r<=  (matrix_p12 + matrix_p21 + matrix_p23 + matrix_p32)>>2;
                            post_img_blue_r <=  matrix_p22;
                        end
                        //-------------------------RGRG...RGRG--------------------//
                        EvenLINE_OddPOINT:  // 偶数行 + 奇数点
                        begin   // 中心红色
                            post_img_red_r  <=  matrix_p22;
                            post_img_green_r<=  (matrix_p12 + matrix_p21 + matrix_p23 + matrix_p32)>>2;
                            post_img_blue_r <=  (matrix_p11 + matrix_p13 + matrix_p31 + matrix_p33)>>2;
                        end
                        EvenLINE_EvenPOINT: // 偶数行 + 偶数点
                        begin   // 中心绿色  
                            post_img_red_r  <=  (matrix_p21 + matrix_p23)>>1;
                            post_img_green_r<=  matrix_p22;
                            post_img_blue_r <=  (matrix_p12 + matrix_p32)>>1;
                        end
                    endcase
                end
                2'b01 : 
                begin
                    case({line_cnt[0], point_cnt[0]})
                        //-------------------------BGBG...BGBG--------------------//
                        OddLINE_OddPOINT:   // 奇数行 + 奇数点
                        begin   // 中心蓝色
                            post_img_red_r  <=  (matrix_p11 + matrix_p13 + matrix_p31 + matrix_p33)>>2;
                            post_img_green_r<=  (matrix_p12 + matrix_p21 + matrix_p23 + matrix_p32)>>2;
                            post_img_blue_r <=  matrix_p22;     
                        end
                        OddLINE_Even_POINT: // 奇数行 + 偶数点
                        begin   // 中心绿色
                            post_img_red_r  <=  (matrix_p12 + matrix_p32)>>1;
                            post_img_green_r<=  matrix_p22;
                            post_img_blue_r <=  (matrix_p21 + matrix_p23)>>1;
                        end
                        //-------------------------GRGR...GRGR--------------------//
                        EvenLINE_OddPOINT:  // 偶数行 + 奇数点
                        begin   // 中心绿色  
                            post_img_red_r  <=  (matrix_p21 + matrix_p23)>>1;
                            post_img_green_r<=  matrix_p22;
                            post_img_blue_r <=  (matrix_p12 + matrix_p32)>>1;
                        end
                        EvenLINE_EvenPOINT: // 偶数行 + 偶数点
                        begin   // 中心红色
                            post_img_red_r  <=  matrix_p22;
                            post_img_green_r<=  (matrix_p12 + matrix_p21 + matrix_p23 + matrix_p32)>>2;
                            post_img_blue_r <=  (matrix_p11 + matrix_p13 + matrix_p31 + matrix_p33)>>2;
                        end
                    endcase
                end
            endcase
        end
    end

    // assign  post_img_red    =   post_img_red_r[7:0];
    // assign  post_img_green  =   post_img_green_r[7:0];
    // assign  post_img_blue   =   post_img_blue_r[7:0];

    always@(posedge clk or negedge rst_n)
    begin
        if(!rst_n)
        begin
            post_img_red <= 8'b0;
            post_img_green <= 8'b0;
            post_img_blue <= 8'b0;
        end
        else
        begin
            post_img_red <= post_img_red_r[7:0];
            post_img_green <= post_img_green_r[7:0];
            post_img_blue <= post_img_blue_r[7:0];
        end
    end

    //------------------------------------------
    // 信号同步延迟 n 个时钟      
    reg [1:0]   post_frame_vsync_r;
    reg [1:0]   post_frame_href_r;
    reg [1:0]   post_frame_hsync_r;
    always@(posedge clk or negedge rst_n)
    begin
        if(!rst_n)
            begin
            post_frame_vsync_r  <=  0;
            post_frame_href_r   <=  0;
            post_frame_hsync_r  <=  0;
            end
        else
            begin
            post_frame_vsync_r  <=  {post_frame_vsync_r[0], matrix_frame_vsync};
            post_frame_href_r   <=  {post_frame_href_r[0],  matrix_frame_href};
            post_frame_hsync_r  <=  {post_frame_hsync_r[0], matrix_frame_hsync};
            end
    end
    assign  post_frame_vsync    =   post_frame_vsync_r[1];
    assign  post_frame_href     =   post_frame_href_r[1];
    assign  post_frame_hsync    =   post_frame_hsync_r[1];

    endmodule
