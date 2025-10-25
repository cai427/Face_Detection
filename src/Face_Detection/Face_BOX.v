`timescale 1ns/1ns

module Face_Box_Overlay
#(
    parameter IMG_WIDTH = 1276,
    parameter IMG_HEIGHT = 716
)
(
    // 全局时钟和复位
    input               clk,
    input               rst_n,
    
    // 原始RGB输入
    input               rgb_vsync_i,
    input               rgb_href_i,
    input               rgb_de_i,
    input       [23:0]  rgb_data_i,
    
    // 人脸检测信息输入
    input               face_detected_i,
    input       [10:0]  face_center_x_i,
    input       [10:0]  face_center_y_i,
    input       [10:0]  face_radius_i,
    input               detection_valid_i,
    
    // 带人脸框的RGB输出
    output reg          rgb_vsync_o,
    output reg          rgb_href_o,
    output reg          rgb_de_o,
    output reg  [23:0]  rgb_data_o
);

    // // 像素坐标计数
    // reg [10:0] pixel_x = 0, pixel_y = 0;
    
    // always @(posedge clk or negedge rst_n) begin
    //     if (!rst_n) begin
    //         pixel_x <= 0;
    //         pixel_y <= 0;
    //     end else if (rgb_de_i) begin
    //         if (pixel_x < IMG_WIDTH - 1) begin
    //             pixel_x <= pixel_x + 1;
    //         end else begin
    //             pixel_x <= 0;
    //             if (pixel_y < IMG_HEIGHT - 1) begin
    //                 pixel_y <= pixel_y + 1;
    //             end else begin
    //                 pixel_y <= 0;
    //             end
    //         end
    //     end else if (rgb_vsync_i) begin
    //         pixel_x <= 0;
    //         pixel_y <= 0;
    //     end
    // end
    
    // // 计算人脸框边界
    // wire [10:0] face_left   = (face_center_x_i > face_radius_i) ? (face_center_x_i - face_radius_i) : 0;
    // wire [10:0] face_right  = (face_center_x_i + face_radius_i < IMG_WIDTH) ? (face_center_x_i + face_radius_i) : IMG_WIDTH - 1;
    // wire [10:0] face_top    = (face_center_y_i > face_radius_i) ? (face_center_y_i - face_radius_i) : 0;
    // wire [10:0] face_bottom = (face_center_y_i + face_radius_i < IMG_HEIGHT) ? (face_center_y_i + face_radius_i) : IMG_HEIGHT - 1;
    
    // // 判断当前像素是否在人脸框边界上
    // wire on_face_box = face_detected_i && 
    //                   (((pixel_x >= face_left && pixel_x <= face_left + 3) || 
    //                     (pixel_x >= face_right - 3 && pixel_x <= face_right) ||
    //                     (pixel_y >= face_top && pixel_y <= face_top + 3) ||
    //                     (pixel_y >= face_bottom - 3 && pixel_y <= face_bottom)) &&
    //                    (pixel_x >= face_left && pixel_x <= face_right &&
    //                     pixel_y >= face_top && pixel_y <= face_bottom));
    
    // always @(posedge clk or negedge rst_n) begin
    //     if (!rst_n) begin
    //         rgb_vsync_o <= 0;
    //         rgb_href_o <= 0;
    //         rgb_de_o <= 0;
    //         rgb_data_o <= 0;
    //     end else begin
    //         rgb_vsync_o <= rgb_vsync_i;
    //         rgb_href_o <= rgb_href_i;
    //         rgb_de_o <= rgb_de_i;
            
    //         if (on_face_box) begin
    //             // 绘制绿色人脸框
    //             rgb_data_o <= {8'd0, 8'd255, 8'd0};  // 绿色框
    //         end else begin
    //             // 保持原始图像
    //             rgb_data_o <= rgb_data_i;
    //         end
    //     end
    // 
    always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        rgb_vsync_o <= 0;
        rgb_href_o <= 0;
        rgb_de_o <= 0;
        rgb_data_o <= 0;
    end else begin
        rgb_vsync_o <= rgb_vsync_i;
        rgb_href_o <= rgb_href_i;
        rgb_de_o <= rgb_de_i;
        rgb_data_o <= rgb_data_i;   // 直接输出输入图像
    end
end

endmodule