`timescale 1ns/1ps

module SimpleFaceDetectionTest(
    input               clk_i,
    input               rst_i,
    input               vs_i,
    input               hs_i,
    input               de_i,
    input   [23:0]      data_i,
    
    output reg          vs_o,
    output reg          hs_o,
    output reg          de_o,
    output reg [23:0]   data_o,
    
    output reg          face_detected_o,
    output reg [10:0]   face_x_o,
    output reg [10:0]   face_y_o,
    output reg [10:0]   face_width_o,
    output reg [10:0]   face_height_o
);

parameter IMAGE_WIDTH = 1280;
parameter IMAGE_HEIGHT = 720;

// 坐标计数器
reg [10:0] x_pos = 0, y_pos = 0;
reg vs_prev = 0;

always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        x_pos <= 0;
        y_pos <= 0;
        vs_prev <= 0;
    end else begin
        vs_prev <= vs_i;
        
        if (vs_i && !vs_prev) begin
            x_pos <= 0;
            y_pos <= 0;
        end else if (de_i) begin
            x_pos <= x_pos + 1;
            if (x_pos == IMAGE_WIDTH-1) begin
                x_pos <= 0;
                y_pos <= y_pos + 1;
            end
        end
    end
end

// 固定位置的人脸框用于测试
wire [10:0] test_face_x = 11'd400;
wire [10:0] test_face_y = 11'd200;
wire [10:0] test_face_width = 11'd200;
wire [10:0] test_face_height = 11'd250;

// 模拟人脸检测（总是检测到）
always @(posedge clk_i) begin
    face_detected_o <= 1'b1;  // 强制检测到人脸
    face_x_o <= test_face_x;
    face_y_o <= test_face_y;
    face_width_o <= test_face_width;
    face_height_o <= test_face_height;
end

// 人脸框边界
wire on_face_border = ((x_pos >= test_face_x && x_pos < test_face_x + 3) || 
                      (x_pos >= test_face_x + test_face_width - 3 && x_pos < test_face_x + test_face_width) ||
                      (y_pos >= test_face_y && y_pos < test_face_y + 3) ||
                      (y_pos >= test_face_y + test_face_height - 3 && y_pos < test_face_y + test_face_height));

// 输出
always @(posedge clk_i) begin
    vs_o <= vs_i;
    hs_o <= hs_i;
    de_o <= de_i;
    
    if (de_i) begin
        if (on_face_border)
            data_o <= 24'hFF0000; // 红色边框
        else
            data_o <= data_i;     // 原始图像
    end else begin
        data_o <= data_i;
    end
end

endmodule