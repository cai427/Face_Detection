`timescale 1ns/1ps

module SkinDetectionVerification(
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
    output reg          debug_de_sync,
    
    // 多人脸调试输出
    output reg [2:0]    debug_face_count,
    output reg [10:0]   debug_face0_x,
    output reg [10:0]   debug_face0_y,
    output reg [10:0]   debug_face0_width,
    output reg [10:0]   debug_face0_height,
    output reg [10:0]   debug_face1_x,
    output reg [10:0]   debug_face1_y,
    output reg [10:0]   debug_face1_width,
    output reg [10:0]   debug_face1_height
);

// 图像尺寸参数
parameter IMAGE_WIDTH = 1280;
parameter IMAGE_HEIGHT = 720;

// 肤色检测参数
parameter Y_MIN  = 8'd90;  // Y通道最小值
parameter Y_MAX  = 8'd210;  // Y通道最大值
parameter CB_MIN = 8'd100;  // CB通道最小值
parameter CB_MAX = 8'd120;  // CB通道最大值
parameter CR_MIN = 8'd136;  // CR通道最小值
parameter CR_MAX = 8'd150;  // CR通道最大值

// 人脸检测参数
parameter MIN_FACE_WIDTH = 11'd50;   // 最小人脸宽度
parameter MIN_FACE_HEIGHT = 11'd60;  // 最小人脸高度
parameter MAX_FACE_WIDTH = 11'd300;   // 最大人脸宽度
parameter MAX_FACE_HEIGHT = 11'd400;  // 最大人脸高度
parameter SKIN_THRESHOLD = 32'd500;    // 肤色阈值

// 多人脸检测参数
parameter MAX_FACES = 4;               // 最大人脸数量
parameter REGION_MIN_PIXELS = 32'd100; // 区域最小像素数
parameter MERGE_DISTANCE = 11'd50;      // 区域合并距离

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

// 多人脸检测相关
reg [10:0] detected_face_x_0, detected_face_x_1, detected_face_x_2, detected_face_x_3;
reg [10:0] detected_face_y_0, detected_face_y_1, detected_face_y_2, detected_face_y_3;
reg [10:0] detected_face_width_0, detected_face_width_1, detected_face_width_2, detected_face_width_3;
reg [10:0] detected_face_height_0, detected_face_height_1, detected_face_height_2, detected_face_height_3;
reg face_detected_0, face_detected_1, face_detected_2, face_detected_3;
reg [2:0] face_count;

// 区域统计
reg [10:0] region_min_x_0, region_min_x_1, region_min_x_2, region_min_x_3;
reg [10:0] region_max_x_0, region_max_x_1, region_max_x_2, region_max_x_3;
reg [10:0] region_min_y_0, region_min_y_1, region_min_y_2, region_min_y_3;
reg [10:0] region_max_y_0, region_max_y_1, region_max_y_2, region_max_y_3;
reg [31:0] region_pixel_count_0, region_pixel_count_1, region_pixel_count_2, region_pixel_count_3;
reg region_valid_0, region_valid_1, region_valid_2, region_valid_3;
reg [3:0] current_region_index;

// 边框绘制 - 改为矩形边框
reg on_face_border_0, on_face_border_1, on_face_border_2, on_face_border_3;

// 宽高比计算相关
reg [15:0] aspect_ratio_0, aspect_ratio_1, aspect_ratio_2, aspect_ratio_3;

// 区域合并相关
reg [3:0] merge_region_a;
reg [3:0] merge_region_b;
reg merge_flag;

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

// 检查是否有任意边框被激活
wire any_face_border;
assign any_face_border = on_face_border_0 | on_face_border_1 | on_face_border_2 | on_face_border_3;

// 整数变量声明
integer i;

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

// 检查两个区域是否需要合并
function is_regions_mergeable;
    input [10:0] min_x1, max_x1, min_y1, max_y1;
    input [10:0] min_x2, max_x2, min_y2, max_y2;
    reg [10:0] center_x1, center_y1, center_x2, center_y2;
    reg [10:0] distance_x, distance_y;
    begin
        center_x1 = (min_x1 + max_x1) >> 1;
        center_y1 = (min_y1 + max_y1) >> 1;
        center_x2 = (min_x2 + max_x2) >> 1;
        center_y2 = (min_y2 + max_y2) >> 1;
        
        distance_x = (center_x1 > center_x2) ? (center_x1 - center_x2) : (center_x2 - center_x1);
        distance_y = (center_y1 > center_y2) ? (center_y1 - center_y2) : (center_y2 - center_y1);
        
        is_regions_mergeable = (distance_x < MERGE_DISTANCE) && (distance_y < MERGE_DISTANCE);
    end
endfunction

// 合并两个区域
function [71:0] merge_regions;
    input [10:0] min_x1, max_x1, min_y1, max_y1;
    input [31:0] count1;
    input [10:0] min_x2, max_x2, min_y2, max_y2;
    input [31:0] count2;
    reg [10:0] new_min_x, new_max_x, new_min_y, new_max_y;
    reg [31:0] new_count;
    begin
        new_min_x = (min_x1 < min_x2) ? min_x1 : min_x2;
        new_max_x = (max_x1 > max_x2) ? max_x1 : max_x2;
        new_min_y = (min_y1 < min_y2) ? min_y1 : min_y2;
        new_max_y = (max_y1 > max_y2) ? max_y1 : max_y2;
        new_count = count1 + count2;
        
        merge_regions = {new_min_x, new_max_x, new_min_y, new_max_y, new_count};
    end
endfunction

// 获取区域边界函数
function [10:0] get_region_min_x;
    input [3:0] index;
    begin
        case(index)
            0: get_region_min_x = region_min_x_0;
            1: get_region_min_x = region_min_x_1;
            2: get_region_min_x = region_min_x_2;
            3: get_region_min_x = region_min_x_3;
            default: get_region_min_x = IMAGE_WIDTH;
        endcase
    end
endfunction

function [10:0] get_region_max_x;
    input [3:0] index;
    begin
        case(index)
            0: get_region_max_x = region_max_x_0;
            1: get_region_max_x = region_max_x_1;
            2: get_region_max_x = region_max_x_2;
            3: get_region_max_x = region_max_x_3;
            default: get_region_max_x = 0;
        endcase
    end
endfunction

function [10:0] get_region_min_y;
    input [3:0] index;
    begin
        case(index)
            0: get_region_min_y = region_min_y_0;
            1: get_region_min_y = region_min_y_1;
            2: get_region_min_y = region_min_y_2;
            3: get_region_min_y = region_min_y_3;
            default: get_region_min_y = IMAGE_HEIGHT;
        endcase
    end
endfunction

function [10:0] get_region_max_y;
    input [3:0] index;
    begin
        case(index)
            0: get_region_max_y = region_max_y_0;
            1: get_region_max_y = region_max_y_1;
            2: get_region_max_y = region_max_y_2;
            3: get_region_max_y = region_max_y_3;
            default: get_region_max_y = 0;
        endcase
    end
endfunction

function [31:0] get_region_pixel_count;
    input [3:0] index;
    begin
        case(index)
            0: get_region_pixel_count = region_pixel_count_0;
            1: get_region_pixel_count = region_pixel_count_1;
            2: get_region_pixel_count = region_pixel_count_2;
            3: get_region_pixel_count = region_pixel_count_3;
            default: get_region_pixel_count = 0;
        endcase
    end
endfunction

function get_region_valid;
    input [3:0] index;
    begin
        case(index)
            0: get_region_valid = region_valid_0;
            1: get_region_valid = region_valid_1;
            2: get_region_valid = region_valid_2;
            3: get_region_valid = region_valid_3;
            default: get_region_valid = 0;
        endcase
    end
endfunction

// 设置区域边界函数
task set_region_boundaries;
    input [3:0] index;
    input [10:0] min_x, max_x, min_y, max_y;
    input [31:0] count;
    input valid;
    begin
        case(index)
            0: begin
                region_min_x_0 <= min_x;
                region_max_x_0 <= max_x;
                region_min_y_0 <= min_y;
                region_max_y_0 <= max_y;
                region_pixel_count_0 <= count;
                region_valid_0 <= valid;
            end
            1: begin
                region_min_x_1 <= min_x;
                region_max_x_1 <= max_x;
                region_min_y_1 <= min_y;
                region_max_y_1 <= max_y;
                region_pixel_count_1 <= count;
                region_valid_1 <= valid;
            end
            2: begin
                region_min_x_2 <= min_x;
                region_max_x_2 <= max_x;
                region_min_y_2 <= min_y;
                region_max_y_2 <= max_y;
                region_pixel_count_2 <= count;
                region_valid_2 <= valid;
            end
            3: begin
                region_min_x_3 <= min_x;
                region_max_x_3 <= max_x;
                region_min_y_3 <= min_y;
                region_max_y_3 <= max_y;
                region_pixel_count_3 <= count;
                region_valid_3 <= valid;
            end
        endcase
    end
endtask

reg [3:0] found_region;
reg region_found;
// 改进的多人脸检测逻辑
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        detected_face_x_0 <= 0; detected_face_x_1 <= 0; detected_face_x_2 <= 0; detected_face_x_3 <= 0;
        detected_face_y_0 <= 0; detected_face_y_1 <= 0; detected_face_y_2 <= 0; detected_face_y_3 <= 0;
        detected_face_width_0 <= 0; detected_face_width_1 <= 0; detected_face_width_2 <= 0; detected_face_width_3 <= 0;
        detected_face_height_0 <= 0; detected_face_height_1 <= 0; detected_face_height_2 <= 0; detected_face_height_3 <= 0;
        face_detected_0 <= 0; face_detected_1 <= 0; face_detected_2 <= 0; face_detected_3 <= 0;
        
        region_min_x_0 <= IMAGE_WIDTH; region_min_x_1 <= IMAGE_WIDTH; region_min_x_2 <= IMAGE_WIDTH; region_min_x_3 <= IMAGE_WIDTH;
        region_max_x_0 <= 0; region_max_x_1 <= 0; region_max_x_2 <= 0; region_max_x_3 <= 0;
        region_min_y_0 <= IMAGE_HEIGHT; region_min_y_1 <= IMAGE_HEIGHT; region_min_y_2 <= IMAGE_HEIGHT; region_min_y_3 <= IMAGE_HEIGHT;
        region_max_y_0 <= 0; region_max_y_1 <= 0; region_max_y_2 <= 0; region_max_y_3 <= 0;
        region_pixel_count_0 <= 0; region_pixel_count_1 <= 0; region_pixel_count_2 <= 0; region_pixel_count_3 <= 0;
        region_valid_0 <= 0; region_valid_1 <= 0; region_valid_2 <= 0; region_valid_3 <= 0;
        
        aspect_ratio_0 <= 0; aspect_ratio_1 <= 0; aspect_ratio_2 <= 0; aspect_ratio_3 <= 0;
        
        face_count <= 0;
        current_region_index <= 0;
        merge_flag <= 0;
        merge_region_a <= 0;
        merge_region_b <= 0;
        
        debug_face_count <= 0;
        debug_face0_x <= 0; debug_face0_y <= 0; debug_face0_width <= 0; debug_face0_height <= 0;
        debug_face1_x <= 0; debug_face1_y <= 0; debug_face1_width <= 0; debug_face1_height <= 0;
    end else begin
        // 新帧开始
        if (vs_i && !vs_prev) begin
            // 区域合并阶段
            merge_flag <= 1;
            merge_region_a <= 0;
            merge_region_b <= 1;
        end else if (merge_flag) begin
            // 执行区域合并
            if (merge_region_a < MAX_FACES-1 && merge_region_b < MAX_FACES) begin
                if (get_region_valid(merge_region_a) && get_region_valid(merge_region_b) && 
                    is_regions_mergeable(
                        get_region_min_x(merge_region_a), get_region_max_x(merge_region_a), 
                        get_region_min_y(merge_region_a), get_region_max_y(merge_region_a),
                        get_region_min_x(merge_region_b), get_region_max_x(merge_region_b), 
                        get_region_min_y(merge_region_b), get_region_max_y(merge_region_b)
                    )) begin
                    
                    // 合并区域
                    set_region_boundaries(
                        merge_region_a,
                        merge_regions(
                            get_region_min_x(merge_region_a), get_region_max_x(merge_region_a), 
                            get_region_min_y(merge_region_a), get_region_max_y(merge_region_a),
                            get_region_pixel_count(merge_region_a),
                            get_region_min_x(merge_region_b), get_region_max_x(merge_region_b), 
                            get_region_min_y(merge_region_b), get_region_max_y(merge_region_b),
                            get_region_pixel_count(merge_region_b)
                        )[71:61], // min_x
                        merge_regions(
                            get_region_min_x(merge_region_a), get_region_max_x(merge_region_a), 
                            get_region_min_y(merge_region_a), get_region_max_y(merge_region_a),
                            get_region_pixel_count(merge_region_a),
                            get_region_min_x(merge_region_b), get_region_max_x(merge_region_b), 
                            get_region_min_y(merge_region_b), get_region_max_y(merge_region_b),
                            get_region_pixel_count(merge_region_b)
                        )[60:50], // max_x
                        merge_regions(
                            get_region_min_x(merge_region_a), get_region_max_x(merge_region_a), 
                            get_region_min_y(merge_region_a), get_region_max_y(merge_region_a),
                            get_region_pixel_count(merge_region_a),
                            get_region_min_x(merge_region_b), get_region_max_x(merge_region_b), 
                            get_region_min_y(merge_region_b), get_region_max_y(merge_region_b),
                            get_region_pixel_count(merge_region_b)
                        )[49:39], // min_y
                        merge_regions(
                            get_region_min_x(merge_region_a), get_region_max_x(merge_region_a), 
                            get_region_min_y(merge_region_a), get_region_max_y(merge_region_a),
                            get_region_pixel_count(merge_region_a),
                            get_region_min_x(merge_region_b), get_region_max_x(merge_region_b), 
                            get_region_min_y(merge_region_b), get_region_max_y(merge_region_b),
                            get_region_pixel_count(merge_region_b)
                        )[38:28], // max_y
                        merge_regions(
                            get_region_min_x(merge_region_a), get_region_max_x(merge_region_a), 
                            get_region_min_y(merge_region_a), get_region_max_y(merge_region_a),
                            get_region_pixel_count(merge_region_a),
                            get_region_min_x(merge_region_b), get_region_max_x(merge_region_b), 
                            get_region_min_y(merge_region_b), get_region_max_y(merge_region_b),
                            get_region_pixel_count(merge_region_b)
                        )[27:0],  // count
                        1
                    );
                    
                    set_region_boundaries(merge_region_b, 0, 0, 0, 0, 0, 0);
                end
                
                // 移动到下一对区域
                if (merge_region_b < MAX_FACES-1) begin
                    merge_region_b <= merge_region_b + 1;
                end else begin
                    merge_region_a <= merge_region_a + 1;
                    merge_region_b <= merge_region_a + 2;
                end
            end else begin
                merge_flag <= 0;
                
                // 检查肤色区域是否满足人脸条件
                face_count <= 0;
                
                // 区域0
                if (region_valid_0 && region_pixel_count_0 > SKIN_THRESHOLD) begin
                    detected_face_x_0 <= region_min_x_0;
                    detected_face_y_0 <= region_min_y_0;
                    detected_face_width_0 <= (region_max_x_0 > region_min_x_0) ? 
                                            (region_max_x_0 - region_min_x_0 + 1) : 0;
                    detected_face_height_0 <= (region_max_y_0 > region_min_y_0) ? 
                                             (region_max_y_0 - region_min_y_0 + 1) : 0;
                    
                    if (detected_face_height_0 != 0) begin
                        aspect_ratio_0 <= (detected_face_width_0 * 10) / detected_face_height_0;
                    end else begin
                        aspect_ratio_0 <= 0;
                    end
                    
                    if (detected_face_width_0 >= MIN_FACE_WIDTH && 
                        detected_face_width_0 <= MAX_FACE_WIDTH &&
                        detected_face_height_0 >= MIN_FACE_HEIGHT && 
                        detected_face_height_0 <= MAX_FACE_HEIGHT &&
                        aspect_ratio_0 >= 8'd7 && aspect_ratio_0 <= 8'd15) begin
                        face_detected_0 <= 1;
                        face_count <= face_count + 1;
                    end else begin
                        face_detected_0 <= 0;
                    end
                end else begin
                    face_detected_0 <= 0;
                end
                
                // 区域1
                if (region_valid_1 && region_pixel_count_1 > SKIN_THRESHOLD) begin
                    detected_face_x_1 <= region_min_x_1;
                    detected_face_y_1 <= region_min_y_1;
                    detected_face_width_1 <= (region_max_x_1 > region_min_x_1) ? 
                                            (region_max_x_1 - region_min_x_1 + 1) : 0;
                    detected_face_height_1 <= (region_max_y_1 > region_min_y_1) ? 
                                             (region_max_y_1 - region_min_y_1 + 1) : 0;
                    
                    if (detected_face_height_1 != 0) begin
                        aspect_ratio_1 <= (detected_face_width_1 * 10) / detected_face_height_1;
                    end else begin
                        aspect_ratio_1 <= 0;
                    end
                    
                    if (detected_face_width_1 >= MIN_FACE_WIDTH && 
                        detected_face_width_1 <= MAX_FACE_WIDTH &&
                        detected_face_height_1 >= MIN_FACE_HEIGHT && 
                        detected_face_height_1 <= MAX_FACE_HEIGHT &&
                        aspect_ratio_1 >= 8'd7 && aspect_ratio_1 <= 8'd15) begin
                        face_detected_1 <= 1;
                        face_count <= face_count + 1;
                    end else begin
                        face_detected_1 <= 0;
                    end
                end else begin
                    face_detected_1 <= 0;
                end
                
                // 区域2
                if (region_valid_2 && region_pixel_count_2 > SKIN_THRESHOLD) begin
                    detected_face_x_2 <= region_min_x_2;
                    detected_face_y_2 <= region_min_y_2;
                    detected_face_width_2 <= (region_max_x_2 > region_min_x_2) ? 
                                            (region_max_x_2 - region_min_x_2 + 1) : 0;
                    detected_face_height_2 <= (region_max_y_2 > region_min_y_2) ? 
                                             (region_max_y_2 - region_min_y_2 + 1) : 0;
                    
                    if (detected_face_height_2 != 0) begin
                        aspect_ratio_2 <= (detected_face_width_2 * 10) / detected_face_height_2;
                    end else begin
                        aspect_ratio_2 <= 0;
                    end
                    
                    if (detected_face_width_2 >= MIN_FACE_WIDTH && 
                        detected_face_width_2 <= MAX_FACE_WIDTH &&
                        detected_face_height_2 >= MIN_FACE_HEIGHT && 
                        detected_face_height_2 <= MAX_FACE_HEIGHT &&
                        aspect_ratio_2 >= 8'd7 && aspect_ratio_2 <= 8'd15) begin
                        face_detected_2 <= 1;
                        face_count <= face_count + 1;
                    end else begin
                        face_detected_2 <= 0;
                    end
                end else begin
                    face_detected_2 <= 0;
                end
                
                // 区域3
                if (region_valid_3 && region_pixel_count_3 > SKIN_THRESHOLD) begin
                    detected_face_x_3 <= region_min_x_3;
                    detected_face_y_3 <= region_min_y_3;
                    detected_face_width_3 <= (region_max_x_3 > region_min_x_3) ? 
                                            (region_max_x_3 - region_min_x_3 + 1) : 0;
                    detected_face_height_3 <= (region_max_y_3 > region_min_y_3) ? 
                                             (region_max_y_3 - region_min_y_3 + 1) : 0;
                    
                    if (detected_face_height_3 != 0) begin
                        aspect_ratio_3 <= (detected_face_width_3 * 10) / detected_face_height_3;
                    end else begin
                        aspect_ratio_3 <= 0;
                    end
                    
                    if (detected_face_width_3 >= MIN_FACE_WIDTH && 
                        detected_face_width_3 <= MAX_FACE_WIDTH &&
                        detected_face_height_3 >= MIN_FACE_HEIGHT && 
                        detected_face_height_3 <= MAX_FACE_HEIGHT &&
                        aspect_ratio_3 >= 8'd7 && aspect_ratio_3 <= 8'd15) begin
                        face_detected_3 <= 1;
                        face_count <= face_count + 1;
                    end else begin
                        face_detected_3 <= 0;
                    end
                end else begin
                    face_detected_3 <= 0;
                end
                
                // 更新调试输出
                debug_face_count <= face_count;
                debug_face0_x <= detected_face_x_0;
                debug_face0_y <= detected_face_y_0;
                debug_face0_width <= detected_face_width_0;
                debug_face0_height <= detected_face_height_0;
                debug_face1_x <= detected_face_x_1;
                debug_face1_y <= detected_face_y_1;
                debug_face1_width <= detected_face_width_1;
                debug_face1_height <= detected_face_height_1;
                
                // 重置当前帧统计
                region_min_x_0 <= IMAGE_WIDTH; region_min_x_1 <= IMAGE_WIDTH; region_min_x_2 <= IMAGE_WIDTH; region_min_x_3 <= IMAGE_WIDTH;
                region_max_x_0 <= 0; region_max_x_1 <= 0; region_max_x_2 <= 0; region_max_x_3 <= 0;
                region_min_y_0 <= IMAGE_HEIGHT; region_min_y_1 <= IMAGE_HEIGHT; region_min_y_2 <= IMAGE_HEIGHT; region_min_y_3 <= IMAGE_HEIGHT;
                region_max_y_0 <= 0; region_max_y_1 <= 0; region_max_y_2 <= 0; region_max_y_3 <= 0;
                region_pixel_count_0 <= 0; region_pixel_count_1 <= 0; region_pixel_count_2 <= 0; region_pixel_count_3 <= 0;
                region_valid_0 <= 0; region_valid_1 <= 0; region_valid_2 <= 0; region_valid_3 <= 0;
                current_region_index <= 0;
            end
        end
        
        // 处理当前像素 - 使用统一的检测信号
        if (de_i && !merge_flag) begin
            if (current_skin_for_detection) begin
                // 查找合适的区域索引
                region_found = 0;
                found_region = 0;
                
                // 检查当前像素是否在现有区域的扩展范围内
                for (i = 0; i < MAX_FACES; i = i + 1) begin
                    if (get_region_valid(i) && 
                        x_pos >= (get_region_min_x(i) > MERGE_DISTANCE ? get_region_min_x(i) - MERGE_DISTANCE : 0) && 
                        x_pos <= (get_region_max_x(i) + MERGE_DISTANCE < IMAGE_WIDTH ? get_region_max_x(i) + MERGE_DISTANCE : IMAGE_WIDTH-1) &&
                        y_pos >= (get_region_min_y(i) > MERGE_DISTANCE ? get_region_min_y(i) - MERGE_DISTANCE : 0) && 
                        y_pos <= (get_region_max_y(i) + MERGE_DISTANCE < IMAGE_HEIGHT ? get_region_max_y(i) + MERGE_DISTANCE : IMAGE_HEIGHT-1)) begin
                        found_region = i;
                        region_found = 1;
                    end
                end
                
                if (region_found) begin
                    // 更新现有区域
                    case(found_region)
                        0: begin
                            if (x_pos < region_min_x_0) region_min_x_0 <= x_pos;
                            if (x_pos > region_max_x_0) region_max_x_0 <= x_pos;
                            if (y_pos < region_min_y_0) region_min_y_0 <= y_pos;
                            if (y_pos > region_max_y_0) region_max_y_0 <= y_pos;
                            region_pixel_count_0 <= region_pixel_count_0 + 1;
                        end
                        1: begin
                            if (x_pos < region_min_x_1) region_min_x_1 <= x_pos;
                            if (x_pos > region_max_x_1) region_max_x_1 <= x_pos;
                            if (y_pos < region_min_y_1) region_min_y_1 <= y_pos;
                            if (y_pos > region_max_y_1) region_max_y_1 <= y_pos;
                            region_pixel_count_1 <= region_pixel_count_1 + 1;
                        end
                        2: begin
                            if (x_pos < region_min_x_2) region_min_x_2 <= x_pos;
                            if (x_pos > region_max_x_2) region_max_x_2 <= x_pos;
                            if (y_pos < region_min_y_2) region_min_y_2 <= y_pos;
                            if (y_pos > region_max_y_2) region_max_y_2 <= y_pos;
                            region_pixel_count_2 <= region_pixel_count_2 + 1;
                        end
                        3: begin
                            if (x_pos < region_min_x_3) region_min_x_3 <= x_pos;
                            if (x_pos > region_max_x_3) region_max_x_3 <= x_pos;
                            if (y_pos < region_min_y_3) region_min_y_3 <= y_pos;
                            if (y_pos > region_max_y_3) region_max_y_3 <= y_pos;
                            region_pixel_count_3 <= region_pixel_count_3 + 1;
                        end
                    endcase
                end else if (current_region_index < MAX_FACES) begin
                    // 创建新区域
                    case(current_region_index)
                        0: begin
                            region_min_x_0 <= x_pos;
                            region_max_x_0 <= x_pos;
                            region_min_y_0 <= y_pos;
                            region_max_y_0 <= y_pos;
                            region_pixel_count_0 <= 1;
                            region_valid_0 <= 1;
                        end
                        1: begin
                            region_min_x_1 <= x_pos;
                            region_max_x_1 <= x_pos;
                            region_min_y_1 <= y_pos;
                            region_max_y_1 <= y_pos;
                            region_pixel_count_1 <= 1;
                            region_valid_1 <= 1;
                        end
                        2: begin
                            region_min_x_2 <= x_pos;
                            region_max_x_2 <= x_pos;
                            region_min_y_2 <= y_pos;
                            region_max_y_2 <= y_pos;
                            region_pixel_count_2 <= 1;
                            region_valid_2 <= 1;
                        end
                        3: begin
                            region_min_x_3 <= x_pos;
                            region_max_x_3 <= x_pos;
                            region_min_y_3 <= y_pos;
                            region_max_y_3 <= y_pos;
                            region_pixel_count_3 <= 1;
                            region_valid_3 <= 1;
                        end
                    endcase
                    current_region_index <= current_region_index + 1;
                end
            end
        end
    end
end

// 多人脸矩形边框绘制逻辑 - 只绘制围绕脸的矩形
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        on_face_border_0 <= 0;
        on_face_border_1 <= 0;
        on_face_border_2 <= 0;
        on_face_border_3 <= 0;
    end else if (de_i) begin
        on_face_border_0 <= 0;
        on_face_border_1 <= 0;
        on_face_border_2 <= 0;
        on_face_border_3 <= 0;
        
        // 人脸0矩形边框
        if (face_detected_0) begin
            // 左边框 (x在face_x到face_x+2之间，y在face_y到face_y+height之间)
            if ((x_pos >= detected_face_x_0 && x_pos < detected_face_x_0 + 3) && 
                (y_pos >= detected_face_y_0 && y_pos < detected_face_y_0 + detected_face_height_0)) begin
                on_face_border_0 <= 1;
            end
            // 右边框 (x在face_x+width-3到face_x+width之间，y在face_y到face_y+height之间)
            else if ((x_pos >= detected_face_x_0 + detected_face_width_0 - 3 && x_pos < detected_face_x_0 + detected_face_width_0) && 
                     (y_pos >= detected_face_y_0 && y_pos < detected_face_y_0 + detected_face_height_0)) begin
                on_face_border_0 <= 1;
            end
            // 上边框 (y在face_y到face_y+2之间，x在face_x到face_x+width之间)
            else if ((y_pos >= detected_face_y_0 && y_pos < detected_face_y_0 + 3) && 
                     (x_pos >= detected_face_x_0 && x_pos < detected_face_x_0 + detected_face_width_0)) begin
                on_face_border_0 <= 1;
            end
            // 下边框 (y在face_y+height-3到face_y+height之间，x在face_x到face_x+width之间)
            else if ((y_pos >= detected_face_y_0 + detected_face_height_0 - 3 && y_pos < detected_face_y_0 + detected_face_height_0) && 
                     (x_pos >= detected_face_x_0 && x_pos < detected_face_x_0 + detected_face_width_0)) begin
                on_face_border_0 <= 1;
            end
        end
        
        // 人脸1矩形边框
        if (face_detected_1) begin
            if ((x_pos >= detected_face_x_1 && x_pos < detected_face_x_1 + 3) && 
                (y_pos >= detected_face_y_1 && y_pos < detected_face_y_1 + detected_face_height_1)) begin
                on_face_border_1 <= 1;
            end
            else if ((x_pos >= detected_face_x_1 + detected_face_width_1 - 3 && x_pos < detected_face_x_1 + detected_face_width_1) && 
                     (y_pos >= detected_face_y_1 && y_pos < detected_face_y_1 + detected_face_height_1)) begin
                on_face_border_1 <= 1;
            end
            else if ((y_pos >= detected_face_y_1 && y_pos < detected_face_y_1 + 3) && 
                     (x_pos >= detected_face_x_1 && x_pos < detected_face_x_1 + detected_face_width_1)) begin
                on_face_border_1 <= 1;
            end
            else if ((y_pos >= detected_face_y_1 + detected_face_height_1 - 3 && y_pos < detected_face_y_1 + detected_face_height_1) && 
                     (x_pos >= detected_face_x_1 && x_pos < detected_face_x_1 + detected_face_width_1)) begin
                on_face_border_1 <= 1;
            end
        end
        
        // 人脸2矩形边框
        if (face_detected_2) begin
            if ((x_pos >= detected_face_x_2 && x_pos < detected_face_x_2 + 3) && 
                (y_pos >= detected_face_y_2 && y_pos < detected_face_y_2 + detected_face_height_2)) begin
                on_face_border_2 <= 1;
            end
            else if ((x_pos >= detected_face_x_2 + detected_face_width_2 - 3 && x_pos < detected_face_x_2 + detected_face_width_2) && 
                     (y_pos >= detected_face_y_2 && y_pos < detected_face_y_2 + detected_face_height_2)) begin
                on_face_border_2 <= 1;
            end
            else if ((y_pos >= detected_face_y_2 && y_pos < detected_face_y_2 + 3) && 
                     (x_pos >= detected_face_x_2 && x_pos < detected_face_x_2 + detected_face_width_2)) begin
                on_face_border_2 <= 1;
            end
            else if ((y_pos >= detected_face_y_2 + detected_face_height_2 - 3 && y_pos < detected_face_y_2 + detected_face_height_2) && 
                     (x_pos >= detected_face_x_2 && x_pos < detected_face_x_2 + detected_face_width_2)) begin
                on_face_border_2 <= 1;
            end
        end
        
        // 人脸3矩形边框
        if (face_detected_3) begin
            if ((x_pos >= detected_face_x_3 && x_pos < detected_face_x_3 + 3) && 
                (y_pos >= detected_face_y_3 && y_pos < detected_face_y_3 + detected_face_height_3)) begin
                on_face_border_3 <= 1;
            end
            else if ((x_pos >= detected_face_x_3 + detected_face_width_3 - 3 && x_pos < detected_face_x_3 + detected_face_width_3) && 
                     (y_pos >= detected_face_y_3 && y_pos < detected_face_y_3 + detected_face_height_3)) begin
                on_face_border_3 <= 1;
            end
            else if ((y_pos >= detected_face_y_3 && y_pos < detected_face_y_3 + 3) && 
                     (x_pos >= detected_face_x_3 && x_pos < detected_face_x_3 + detected_face_width_3)) begin
                on_face_border_3 <= 1;
            end
            else if ((y_pos >= detected_face_y_3 + detected_face_height_3 - 3 && y_pos < detected_face_y_3 + detected_face_height_3) && 
                     (x_pos >= detected_face_x_3 && x_pos < detected_face_x_3 + detected_face_width_3)) begin
                on_face_border_3 <= 1;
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
                // 模式0: 原始图像 + 肤色区域 + 多人脸矩形框
                3'd0: begin
                    if (test_mode_i) begin
                        if (on_test_border)
                            data_o <= 24'hFF0000;
                        else if (in_test_region)
                            data_o <= 24'h00FF00;
                    end else begin
                        if (skin_detected)
                            data_o <= 24'h00FF00;
                        // 绘制所有检测到的人脸矩形边框（使用不同颜色）
                        if (on_face_border_0) data_o <= 24'hFF0000; // 红色 - 第一个人脸
                        else if (on_face_border_1) data_o <= 24'h00FF00; // 绿色 - 第二个人脸
                        else if (on_face_border_2) data_o <= 24'h0000FF; // 蓝色 - 第三个人脸
                        else if (on_face_border_3) data_o <= 24'hFFFF00; // 黄色 - 第四个人脸
                    end
                end
                
                // 模式1: 纯二值图像 + 多人脸矩形框
                3'd1: begin
                    if (test_mode_i) 
                        data_o <= in_test_region ? 24'hFFFFFF : 24'h000000;
                    else begin
                        data_o <= current_skin_for_display ? 24'hFFFFFF : 24'h000000;
                        // 绘制所有人脸矩形边框
                        if (on_face_border_0 | on_face_border_1 | on_face_border_2 | on_face_border_3)
                            data_o <= 24'hFF0000;
                    end
                end
                
                // 模式2: 滤波后二值图像 + 多人脸矩形框
                3'd2: begin
                    if (test_mode_i) 
                        data_o <= in_test_region ? 24'hFFFFFF : 24'h000000;
                    else begin
                        // 使用增强滤波结果
                        data_o <= filtered_skin_enhanced ? 24'hFFFFFF : 24'h000000;
                        // 显示所有人脸矩形边框
                        if (on_face_border_0 | on_face_border_1 | on_face_border_2 | on_face_border_3)
                            data_o <= 24'hFF0000;
                    end
                end
                
                // 模式3: 原始图像 + 多人脸矩形框
                3'd3: begin
                    // 绘制所有人脸矩形边框
                    if (on_face_border_0) data_o <= 24'hFF0000; // 红色
                    else if (on_face_border_1) data_o <= 24'h00FF00; // 绿色
                    else if (on_face_border_2) data_o <= 24'h0000FF; // 蓝色
                    else if (on_face_border_3) data_o <= 24'hFFFF00; // 黄色
                end
                
                // 模式4: 对比显示模式
                3'd4: begin
                    // 绘制所有人脸矩形边框
                    if (on_face_border_0 | on_face_border_1 | on_face_border_2 | on_face_border_3)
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
                        
                    // 绘制所有人脸矩形边框
                    if (on_face_border_0 | on_face_border_1 | on_face_border_2 | on_face_border_3)
                        data_o <= 24'hFFFF00;
                end
                
                default: begin
                    // 绘制所有人脸矩形边框
                    if (on_face_border_0 | on_face_border_1 | on_face_border_2 | on_face_border_3)
                        data_o <= 24'hFF0000;
                end
            endcase
        end
    end
end

endmodule