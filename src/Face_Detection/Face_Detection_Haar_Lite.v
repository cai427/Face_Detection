`timescale 1ns/1ps

module Face_Detection_Haar_Lite(
    input               clk_i,
    input               rst_i,
    input               vs_i,
    input               hs_i,
    input               de_i,
    input   [23:0]      data_i,
    
    // 调试控制
    input   [2:0]       debug_mode_i,
    input               test_mode_i,
    
    // 输出
    output reg          vs_o,
    output reg          hs_o,
    output reg          de_o,
    output reg [23:0]   data_o,
    
    // 调试输出
    output reg [31:0]   debug_skin_count,
    output reg [7:0]    debug_y_value,
    output reg [7:0]    debug_cb_value,
    output reg [7:0]    debug_cr_value,
    output reg          debug_skin_detected,
    
    // 坐标调试输出
    output reg [10:0]   debug_x_pos,
    output reg [10:0]   debug_y_pos,
    output reg          debug_de_sync
);

// 图像尺寸参数
parameter IMAGE_WIDTH = 1280;
parameter IMAGE_HEIGHT = 720;

// 肤色检测参数
parameter Y_MIN  = 8'd90;
parameter Y_MAX  = 8'd210;
parameter CB_MIN = 8'd98;
parameter CB_MAX = 8'd122;
parameter CR_MIN = 8'd136;
parameter CR_MAX = 8'd150;

// 人脸检测参数
parameter MIN_FACE_WIDTH = 11'd40;
parameter MIN_FACE_HEIGHT = 11'd50;
parameter MAX_FACE_WIDTH = 11'd300;
parameter MAX_FACE_HEIGHT = 11'd400;
parameter SKIN_THRESHOLD = 32'd500;

// 坐标计数器
reg [10:0] x_pos;
reg [10:0] y_pos;
reg vs_prev;
reg de_prev;

// 肤色检测相关
reg skin_detected;
reg [7:0] current_y;
reg [7:0] current_cb;
reg [7:0] current_cr;

// 形态学滤波相关
reg [4:0] skin_line_buffer_0;
reg [4:0] skin_line_buffer_1;
reg [4:0] skin_line_buffer_2;
reg [4:0] skin_line_buffer_3;
reg [4:0] skin_line_buffer_4;
reg [24:0] skin_window_5x5;
reg filtered_skin_enhanced;
reg filtered_skin_corrosion;
reg filtered_skin_dilation;
reg [24:0] corrosion_window_5x5;

// 肤色像素计数
reg [31:0] skin_pixel_counter;
reg frame_active;

// 人脸检测相关
reg [10:0] detected_face_x;
reg [10:0] detected_face_y;
reg [10:0] detected_face_width;
reg [10:0] detected_face_height;
reg face_detected;

// 区域统计
reg [10:0] region_min_x;
reg [10:0] region_max_x;
reg [10:0] region_min_y;
reg [10:0] region_max_y;
reg [31:0] region_pixel_count;
reg region_valid;

// 边框绘制
reg on_face_border;

// 宽高比计算相关
reg [15:0] aspect_ratio;

// 统一的滤波信号选择
wire current_skin_for_detection;
assign current_skin_for_detection = filtered_skin_enhanced;

// 统一的显示滤波信号选择
wire current_skin_for_display;
assign current_skin_for_display = 
    (debug_mode_i == 3'd1) ? skin_detected : 
    filtered_skin_enhanced;

// 简化的测试区域判断
wire in_test_region = (x_pos >= 11'd200) && 
                     (x_pos < 11'd400) && 
                     (y_pos >= 11'd150) && 
                     (y_pos < 11'd300);

wire on_test_border = ((x_pos >= 11'd200 && x_pos < 11'd203) || 
                      (x_pos >= 11'd397 && x_pos < 11'd400) ||
                      (y_pos >= 11'd150 && y_pos < 11'd153) ||
                      (y_pos >= 11'd297 && y_pos < 11'd300));

// 基于DE的坐标计数器
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        x_pos <= 0;
        y_pos <= 0;
        vs_prev <= 0;
        de_prev <= 0;
        debug_x_pos <= 0;
        debug_y_pos <= 0;
        debug_de_sync <= 0;
    end else begin
        vs_prev <= vs_i;
        de_prev <= de_i;
        
        if (vs_i && !vs_prev) begin
            x_pos <= 0;
            y_pos <= 0;
        end
        else if (de_i) begin
            x_pos <= x_pos + 1;
            if (x_pos == IMAGE_WIDTH-1) begin
                x_pos <= 0;
                y_pos <= y_pos + 1;
                if (y_pos >= IMAGE_HEIGHT-1) begin
                    y_pos <= 0;
                end
            end
        end
        
        debug_x_pos <= x_pos;
        debug_y_pos <= y_pos;
        debug_de_sync <= de_i;
    end
end

// RGB转YCbCr函数
function [23:0] rgb_to_ycbcr;
    input [23:0] rgb;
    reg [7:0] r, g, b;
    reg [15:0] y_temp, cb_temp, cr_temp;
    begin
        r = rgb[23:16];
        g = rgb[15:8];
        b = rgb[7:0];
        
        y_temp = (76 * r + 150 * g + 29 * b) >> 8;
        cb_temp = ((-43 * r - 85 * g + 128 * b) >> 8) + 128;
        cr_temp = ((128 * r - 107 * g - 21 * b) >> 8) + 128;
        
        y_temp = (y_temp > 255) ? 255 : y_temp;
        cb_temp = (cb_temp > 255) ? 255 : (cb_temp < 0) ? 0 : cb_temp;
        cr_temp = (cr_temp > 255) ? 255 : (cr_temp < 0) ? 0 : cr_temp;
        
        rgb_to_ycbcr = {y_temp[7:0], cb_temp[7:0], cr_temp[7:0]};
    end
endfunction

// 肤色检测
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        skin_detected <= 0;
        current_y <= 0;
        current_cb <= 0;
        current_cr <= 0;
        debug_y_value <= 0;
        debug_cb_value <= 0;
        debug_cr_value <= 0;
        debug_skin_detected <= 0;
    end else if (de_i) begin
        {current_y, current_cb, current_cr} <= rgb_to_ycbcr(data_i);
        
        skin_detected <= (current_y >= Y_MIN) && (current_y <= Y_MAX) &&
                        (current_cb >= CB_MIN) && (current_cb <= CB_MAX) &&
                        (current_cr >= CR_MIN) && (current_cr <= CR_MAX) &&
                        (current_cr > current_cb + 8'd5);
        
        debug_y_value <= current_y;
        debug_cb_value <= current_cb;
        debug_cr_value <= current_cr;
        debug_skin_detected <= skin_detected;
    end
end

// 形态学滤波 - 行缓存更新
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        skin_line_buffer_0 <= 5'b0;
        skin_line_buffer_1 <= 5'b0;
        skin_line_buffer_2 <= 5'b0;
        skin_line_buffer_3 <= 5'b0;
        skin_line_buffer_4 <= 5'b0;
        skin_window_5x5 <= 25'b0;
    end else if (de_i) begin
        // 移位更新行缓存
        skin_line_buffer_4 <= skin_line_buffer_3;
        skin_line_buffer_3 <= skin_line_buffer_2;
        skin_line_buffer_2 <= skin_line_buffer_1;
        skin_line_buffer_1 <= skin_line_buffer_0;
        skin_line_buffer_0 <= {skin_line_buffer_0[3:0], skin_detected};
        
        if (x_pos >= 4 && y_pos >= 4) begin
            skin_window_5x5 <= {
                skin_line_buffer_4[4], skin_line_buffer_4[3], skin_line_buffer_4[2], skin_line_buffer_4[1], skin_line_buffer_4[0],
                skin_line_buffer_3[4], skin_line_buffer_3[3], skin_line_buffer_3[2], skin_line_buffer_3[1], skin_line_buffer_3[0],
                skin_line_buffer_2[4], skin_line_buffer_2[3], skin_line_buffer_2[2], skin_line_buffer_2[1], skin_line_buffer_2[0],
                skin_line_buffer_1[4], skin_line_buffer_1[3], skin_line_buffer_1[2], skin_line_buffer_1[1], skin_line_buffer_1[0],
                skin_line_buffer_0[4], skin_line_buffer_0[3], skin_line_buffer_0[2], skin_line_buffer_0[1], skin_line_buffer_0[0]
            };
        end
    end
end

// 腐蚀操作
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        filtered_skin_corrosion <= 0;
    end else if (de_i && x_pos >= 4 && y_pos >= 4) begin
        filtered_skin_corrosion <= (skin_window_5x5 == 25'h1FFFFFF);
    end else begin
        filtered_skin_corrosion <= 0;
    end
end

// 膨胀操作
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        corrosion_window_5x5 <= 25'b0;
        filtered_skin_dilation <= 0;
        filtered_skin_enhanced <= 0;
    end else if (de_i) begin
        corrosion_window_5x5 <= {corrosion_window_5x5[23:0], filtered_skin_corrosion};
        filtered_skin_dilation <= (|corrosion_window_5x5);
        filtered_skin_enhanced <= filtered_skin_dilation;
    end
end

// 肤色像素计数
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        skin_pixel_counter <= 0;
        frame_active <= 0;
        debug_skin_count <= 0;
    end else begin
        if (vs_i && !vs_prev) begin
            frame_active <= 1;
            skin_pixel_counter <= 0;
        end
        
        if (de_i && frame_active) begin
            if (skin_detected) begin
                skin_pixel_counter <= skin_pixel_counter + 1;
            end
            
            if (x_pos == IMAGE_WIDTH-1 && y_pos == IMAGE_HEIGHT-1) begin
                frame_active <= 0;
                debug_skin_count <= skin_pixel_counter;
            end
        end
    end
end

// 改进的人脸检测逻辑
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        detected_face_x <= 0;
        detected_face_y <= 0;
        detected_face_width <= 0;
        detected_face_height <= 0;
        face_detected <= 0;
        
        region_min_x <= IMAGE_WIDTH;
        region_max_x <= 0;
        region_min_y <= IMAGE_HEIGHT;
        region_max_y <= 0;
        region_pixel_count <= 0;
        region_valid <= 0;
        
        aspect_ratio <= 0;
    end else begin
        // 新帧开始
        if (vs_i && !vs_prev) begin
            // 检查肤色区域是否满足人脸条件
            if (region_valid && region_pixel_count > SKIN_THRESHOLD) begin
                // 计算区域宽高
                detected_face_x <= region_min_x;
                detected_face_y <= region_min_y;
                detected_face_width <= (region_max_x > region_min_x) ? (region_max_x - region_min_x + 1) : 0;
                detected_face_height <= (region_max_y > region_min_y) ? (region_max_y - region_min_y + 1) : 0;
                
                // 计算宽高比
                if (detected_face_height != 0) begin
                    aspect_ratio <= (detected_face_width * 10) / detected_face_height;
                end else begin
                    aspect_ratio <= 0;
                end
                
                // 检查尺寸是否合理 - 使用更严格的宽高比条件
                if (detected_face_width >= MIN_FACE_WIDTH && 
                    detected_face_width <= MAX_FACE_WIDTH &&
                    detected_face_height >= MIN_FACE_HEIGHT && 
                    detected_face_height <= MAX_FACE_HEIGHT) begin
                    
                    // 宽高比在0.7到1.5之间（乘以10后为7到15）
                    if (aspect_ratio >= 8'd7 && aspect_ratio <= 8'd15) begin
                        face_detected <= 1;
                    end else begin
                        face_detected <= 0;
                    end
                end else begin
                    face_detected <= 0;
                end
            end else begin
                face_detected <= 0;
            end
            
            // 重置当前帧统计
            region_min_x <= IMAGE_WIDTH;
            region_max_x <= 0;
            region_min_y <= IMAGE_HEIGHT;
            region_max_y <= 0;
            region_pixel_count <= 0;
            region_valid <= 0;
        end
        
        // 处理当前像素 - 使用统一的检测信号
        if (de_i) begin
            if (current_skin_for_detection) begin
                // 更新区域边界
                if (x_pos < region_min_x) region_min_x <= x_pos;
                if (x_pos > region_max_x) region_max_x <= x_pos;
                if (y_pos < region_min_y) region_min_y <= y_pos;
                if (y_pos > region_max_y) region_max_y <= y_pos;
                
                region_pixel_count <= region_pixel_count + 1;
                region_valid <= 1;
            end
        end
    end
end

// 人脸边框绘制逻辑
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        on_face_border <= 0;
    end else if (de_i) begin
        on_face_border <= 0;
        
        if (face_detected) begin
            // 检查是否在脸部边框上
            if ((x_pos >= detected_face_x && x_pos < detected_face_x + 3) ||           // 左边框
                (x_pos >= detected_face_x + detected_face_width - 3 && x_pos < detected_face_x + detected_face_width) || // 右边框
                (y_pos >= detected_face_y && y_pos < detected_face_y + 3) ||           // 上边框
                (y_pos >= detected_face_y + detected_face_height - 3 && y_pos < detected_face_y + detected_face_height)) // 下边框
            begin
                on_face_border <= 1;
            end
        end
    end
end

// 输出逻辑
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        vs_o <= 0;
        hs_o <= 0;
        de_o <= 0;
        data_o <= 0;
    end else begin
        vs_o <= vs_i;
        hs_o <= hs_i;
        de_o <= de_i;
        
        data_o <= data_i;
        
        if (de_i) begin
            case(debug_mode_i)
                // 模式0: 原始图像 + 肤色区域 + 人脸红框
                3'd0: begin
                    if (test_mode_i) begin
                        if (on_test_border)
                            data_o <= 24'hFF0000;
                        else if (in_test_region)
                            data_o <= 24'h00FF00;
                    end else begin
                        if (skin_detected)
                            data_o <= 24'h00FF00;
                        if (on_face_border)
                            data_o <= 24'hFF0000;
                    end
                end
                
                // 模式1: 纯二值图像 + 人脸红框
                3'd1: begin
                    if (test_mode_i) 
                        data_o <= in_test_region ? 24'hFFFFFF : 24'h000000;
                    else begin
                        data_o <= current_skin_for_display ? 24'hFFFFFF : 24'h000000;
                        if (on_face_border)
                            data_o <= 24'hFF0000;
                    end
                end
                
                // 模式2: 滤波后二值图像 + 人脸红框 - 关键修复
                3'd2: begin
                    if (test_mode_i) 
                        data_o <= in_test_region ? 24'hFFFFFF : 24'h000000;
                    else begin
                        // 使用增强滤波结果
                        data_o <= filtered_skin_enhanced ? 24'hFFFFFF : 24'h000000;
                        // 显示人脸边框
                        if (on_face_border)
                            data_o <= 24'hFF0000;
                    end
                end
                
                // 模式3: 原始图像 + 人脸红框
                3'd3: begin
                    if (on_face_border)
                        data_o <= 24'hFF0000;
                    else
                        data_o <= data_i;
                end
                
                // 模式4: 对比显示模式
                3'd4: begin
                    if (on_face_border)
                        data_o <= 24'hFF0000;
                    else if (x_pos < IMAGE_WIDTH/2)
                        data_o <= skin_detected ? 24'hFFFFFF : 24'h000000;
                    else
                        data_o <= filtered_skin_enhanced ? 24'hFFFFFF : 24'h000000;
                end
                
                // 模式5: 滤波调试模式
                3'd5: begin
                    if (filtered_skin_enhanced && skin_detected)
                        data_o <= 24'h00FF00;
                    else if (skin_detected && !filtered_skin_enhanced)
                        data_o <= 24'hFF0000;
                    else if (!skin_detected && filtered_skin_enhanced)
                        data_o <= 24'h0000FF;
                    else
                        data_o <= 24'h000000;
                        
                    if (on_face_border)
                        data_o <= 24'hFFFF00;
                end
                
                default: begin
                    if (on_face_border)
                        data_o <= 24'hFF0000;
                    else
                        data_o <= data_i;
                end
            endcase
        end
    end
end

endmodule