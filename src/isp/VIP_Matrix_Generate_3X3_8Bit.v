/*-----------------------------------------------------------------------
                                 \\\|///
                               \\  - -  //
                                (  @ @  )
+-----------------------------oOOo-(_)-oOOo-----------------------------+
CONFIDENTIAL IN CONFIDENCE
This confidential and proprietary software may be only used as authorized
by a licensing agreement from CrazyBingo (Thereturnofbingo).
In the event of publication, the following notice is applicable:
Copyright (C) 2011-20xx CrazyBingo Corporation
The entire notice above must be reproduced on all authorized copies.
Author              :       CrazyBingo
Technology blogs    :       www.crazyfpga.com
Email Address       :       crazyfpga@vip.qq.com
Filename            :       VIP_Matrix_Generate_3X3_8Bit.v
Date                :       2014-03-19
Description         :       Generate 8Bit 3X3 Matrix for Video Image Processor.
                            Give up the 1th and 2th row edge data caculate for simple process
                            Give up the 1th and 2th point of 1 line for simple process
Modification History    :
Date            By          Version         Change Description
=========================================================================
13/05/26        CrazyBingo  1.0             Original
14/03/16        CrazyBingo  2.0             Modification
22/07/04        CrazyBird   3.0             Modification
-------------------------------------------------------------------------
|                                     Oooo                              |
+-------------------------------oooO--(   )-----------------------------+
                               (   )   ) /
                                \ (   (_/
                                 \_)
-----------------------------------------------------------------------*/ 

`timescale 1ns/1ns
// 定义时间单位和精度

module VIP_Matrix_Generate_3X3_8Bit
#(
    parameter   [13:0]  IMG_HDISP = 11'd640,    // 图像水平分辨率，默认640
    parameter   [13:0]  IMG_VDISP = 11'd480     // 图像垂直分辨率，默认480
)
(
    //global clock
    input               clk,                // CMOS视频像素时钟
    input               rst_n,              // 全局复位信号，低电平有效

    //Image data prepred to be processd
    input               per_frame_vsync,    // 预处理图像数据的垂直同步信号
    input               per_frame_href,     // 预处理图像数据的行有效信号  
    input               per_frame_hsync,    // 预处理图像数据的行同步信号
    input       [7:0]   per_img_Y,          // 预处理图像亮度输入(8位)

    //Image data has been processd
    output              matrix_frame_vsync, // 处理后图像的垂直同步信号
    output              matrix_frame_href,  // 处理后图像的行有效信号
    output              matrix_frame_hsync, // 处理后图像的行同步信号

    // 3x3矩阵输出，p11-p33表示3x3矩阵的各个像素位置
    output  reg [7:0]   matrix_p11, matrix_p12, matrix_p13,
    output  reg [7:0]   matrix_p21, matrix_p22, matrix_p23,
    output  reg [7:0]   matrix_p31, matrix_p32, matrix_p33
);


// 生成3x3矩阵的核心逻辑
//--------------------------------------------------------------------------
// sync row3_data with per_frame_clken & row1_data & raw2_data
wire    [7:0]   row1_data;  // 第1行帧数据（最早的行）
wire    [7:0]   row2_data;  // 第2行帧数据（中间行）
reg     [7:0]   row3_data;  // 第3行帧数据（当前行）

// 当前行数据寄存器
always@(posedge clk or negedge rst_n)
begin
    if(!rst_n)
        row3_data <= 0;                    // 复位时清零
    else 
    begin
        if(per_frame_href)
            row3_data <= per_img_Y;        // 行有效时锁存当前像素
        else
            row3_data <= row3_data;        // 保持当前值
    end 
end

//---------------------------------------
// 行移位RAM模块实例化
wire    shift_clk_en = per_frame_href;     // 移位使能信号

// 第一个行缓存：延迟一行
Line_Shift_RAM_8Bit
#(
    .DATA_WIDTH (8          ),             // 数据宽度8位
    .ADDR_WIDTH (11         ),             // 地址宽度11位
    .DATA_DEPTH (IMG_HDISP  ),             // 数据深度=水平分辨率
    .DELAY_NUM  (0          )              // 延迟数量
)
u0_Line_Shift_RAM_8Bit
(
    .clk    (clk            ),             // 时钟
    .rst_n  (rst_n          ),             // 复位
    .clken  (shift_clk_en   ),             // 时钟使能
    .din    (per_img_Y      ),             // 输入：当前像素
    .dout   (row2_data      )              // 输出：延迟一行的数据
);

// 第二个行缓存：再延迟一行（总共延迟两行）
Line_Shift_RAM_8Bit
#(
    .DATA_WIDTH (8          ),
    .ADDR_WIDTH (11         ), 
    .DATA_DEPTH (IMG_HDISP  ),
    .DELAY_NUM  (1          )              // 延迟数量为1
)
u1_Line_Shift_RAM_8Bit
(
    .clk    (clk            ),
    .rst_n  (rst_n          ),
    .clken  (shift_clk_en   ),
    .din    (row2_data      ),             // 输入：第一级延迟后的数据
    .dout   (row1_data      )              // 输出：延迟两行的数据
);

//------------------------------------------
// 延迟2个时钟周期的信号同步
reg [2:0]   per_frame_vsync_r;    // 垂直同步延迟寄存器
reg [2:0]   per_frame_href_r;     // 行有效延迟寄存器
reg [2:0]   per_frame_hsync_r;    // 行同步延迟寄存器

always@(posedge clk or negedge rst_n)
begin
    if(!rst_n)
        begin
        per_frame_vsync_r <= 0;
        per_frame_href_r <= 0;
        per_frame_hsync_r <= 0; 
        end
    else
        begin
        // 移位寄存器实现2个时钟延迟
        per_frame_vsync_r   <=  {per_frame_vsync_r[1:0],    per_frame_vsync};
        per_frame_href_r    <=  {per_frame_href_r[1:0],     per_frame_href};
        per_frame_hsync_r   <=  {per_frame_hsync_r[1:0],    per_frame_hsync}; 
        end
end

// 为了简化处理，放弃第1、2行边缘数据的计算
// 放弃每行第1、2个像素点的计算
wire    read_frame_href     =   per_frame_href_r[0]|per_frame_href_r[1]; // RAM读取行同步信号
assign  matrix_frame_vsync  =   per_frame_vsync_r[2];  // 输出延迟2个周期的垂直同步
assign  matrix_frame_href   =   per_frame_href_r[2];   // 输出延迟2个周期的行有效
assign  matrix_frame_hsync  =   per_frame_hsync_r[2];  // 输出延迟2个周期的行同步

/******************************************************************************
                    矩阵转换说明：
                [ P31 -> P32 -> P33 -> ]    --->    [ P11 P12 P13 ] 
                [ P21 -> P22 -> P23 -> ]    --->    [ P21 P22 P23 ]
                [ P11 -> P12 -> P11 -> ]    --->    [ P31 P32 P33 ]
******************************************************************************/

// 像素计数器和数据移位寄存器
reg     [13:0]  pixel_cnt;        // 像素位置计数器
reg     [7:0]   row1_data0, row1_data1;  // 第1行数据移位寄存器
reg     [7:0]   row2_data0, row2_data1;  // 第2行数据移位寄存器  
reg     [7:0]   row3_data0, row3_data1;  // 第3行数据移位寄存器

always@(posedge clk or negedge rst_n)
begin
    if(!rst_n)
        begin
        // 复位时初始化所有寄存器
        pixel_cnt <= 0;
        row1_data0 <= 0; row1_data1 <= 0;
        row2_data0 <= 0; row2_data1 <= 0;
        row3_data0 <= 0; row3_data1 <= 0;
        {matrix_p11, matrix_p12, matrix_p13} <= 24'h0;
        {matrix_p21, matrix_p22, matrix_p23} <= 24'h0;
        {matrix_p31, matrix_p32, matrix_p33} <= 24'h0;
        end
    else if(read_frame_href)      // 在有效读取期间处理
        begin
        // 像素计数器递增，达到行宽时归零
        pixel_cnt <=  (pixel_cnt < IMG_HDISP) ? pixel_cnt + 1'b1 : 10'd0;
        
        // 数据移位：实现3个连续像素的缓存
        {row1_data1, row1_data0} <= {row1_data0, row1_data};  // 第1行移位
        {row2_data1, row2_data0} <= {row2_data0, row2_data};  // 第2行移位
        {row3_data1, row3_data0} <= {row3_data0, row3_data};  // 第3行移位
        
        // 根据不同像素位置处理边界条件
        if(pixel_cnt == 0)        // 行开始位置
            begin
            {matrix_p11, matrix_p12, matrix_p13} <= 0;
            {matrix_p21, matrix_p22, matrix_p23} <= 0;
            {matrix_p31, matrix_p32, matrix_p33} <= 0;
            end
        else if(pixel_cnt == 1)   // 第一个像素点（边界处理）
            begin   
            // 边界复制：中间像素重复使用
            {matrix_p11, matrix_p12, matrix_p13} <= {row1_data, row1_data0, row1_data};         
            {matrix_p21, matrix_p22, matrix_p23} <= {row2_data, row2_data0, row2_data}; 
            {matrix_p31, matrix_p32, matrix_p33} <= {row3_data, row3_data0, row3_data}; 
            end
        else if(pixel_cnt == IMG_HDISP) // 最后一个像素点（边界处理）
            begin       
            // 边界复制：使用前一像素值
            {matrix_p11, matrix_p12, matrix_p13} <= {row1_data1, row1_data, row1_data1};
            {matrix_p21, matrix_p22, matrix_p23} <= {row2_data1, row2_data, row2_data1};
            {matrix_p31, matrix_p32, matrix_p33} <= {row3_data1, row3_data, row3_data1};
            end
        else                      // 中间像素点（2 ~ IMG_HDISP-1）
            begin
            // 正常情况：输出3x3矩阵
            {matrix_p11, matrix_p12, matrix_p13} <= {row1_data1, row1_data0, row1_data};
            {matrix_p21, matrix_p22, matrix_p23} <= {row2_data1, row2_data0, row2_data};
            {matrix_p31, matrix_p32, matrix_p33} <= {row3_data1, row3_data0, row3_data};
            end
        end
    else  // 非有效读取期间
        begin
        pixel_cnt <= 0;
        {matrix_p11, matrix_p12, matrix_p13} <= 24'h0;
        {matrix_p21, matrix_p22, matrix_p23} <= 24'h0;
        {matrix_p31, matrix_p32, matrix_p33} <= 24'h0;
        end
end

endmodule
