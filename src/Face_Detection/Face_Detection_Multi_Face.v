`timescale 1ns/1ps

module Face_Detection_Multi_Face_Filtered(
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
    output reg [10:0]   debug_face1_height,
    
    // LBP调试输出
    output reg          debug_lbp_eye_detected,
    output reg [7:0]    debug_lbp_value,
    output reg [31:0]   debug_eye_count_0,
    output reg [31:0]   debug_eye_count_1,
    
    // Sobel调试输出
    output reg [7:0]    debug_sobel_strength,
    output reg          debug_sobel_edge_detected,
    output reg [31:0]   debug_edge_count_0,
    output reg [31:0]   debug_edge_count_1
);

// 图像尺寸参数
parameter IMAGE_WIDTH = 1280;
parameter IMAGE_HEIGHT = 720;

// 肤色检测参数
parameter Y_MIN  = 8'd85;
parameter Y_MAX  = 8'd200;
parameter CB_MIN = 8'd90;
parameter CB_MAX = 8'd130;
parameter CR_MIN = 8'd133;
parameter CR_MAX = 8'd160;

// 人脸检测参数
parameter MIN_FACE_WIDTH = 11'd60;      // 最小人脸宽度
parameter MIN_FACE_HEIGHT = 11'd70;     // 最小人脸高度
parameter MAX_FACE_WIDTH = 11'd500;     // 最大人脸宽度
parameter MAX_FACE_HEIGHT = 11'd550;    // 最大人脸高度
parameter SKIN_THRESHOLD = 32'd400;      // 肤色阈值

// 多人脸检测参数
parameter MAX_FACES = 4;                 // 最大检测人脸数量
parameter REGION_MIN_PIXELS = 32'd200;   // 区域最小像素数
parameter MERGE_DISTANCE = 11'd50;        // 合并距离

// 形态学滤波参数
parameter CORROSION_THRESHOLD = 20;  // 7x7窗口中至少25个肤色像素

// LBP眼部检测参数
parameter EYE_DENSITY_THRESHOLD = 1;  // 眼部模式密度阈值（百分比）
parameter EYE_MIN_PIXELS = 5;        // 最小眼部像素数

// Sobel边缘检测参数
parameter SOBEL_THRESHOLD = 8'd50;  // 边缘检测阈值
parameter SOBEL_FACE_EDGE_THRESHOLD = 32'd800;  // 人脸区域边缘阈值
parameter SOBEL_EDGE_DENSITY_THRESHOLD = 5; // 边缘密度阈值（百分比）

// 人脸ID跟踪参数 - 增强稳定性
parameter FACE_ID_CONFIRM_THRESHOLD = 4'd10;    // ID确认阈值（提高）
parameter FACE_ID_RELEASE_THRESHOLD = 4'd8;    // ID释放阈值（提高）
parameter MAX_FACE_IDS = 8;                    // 最大跟踪ID数量
parameter MATCH_DISTANCE_THRESHOLD = 11'd60;   // 匹配距离阈值（降低）
parameter MATCH_SIZE_THRESHOLD = 11'd30;       // 匹配尺寸阈值（降低）
parameter FACE_ID_STABILITY_THRESHOLD = 4'd10; // ID稳定性阈值（新增）
parameter FACE_ID_PROTECTION_FRAMES = 4'd30;   // ID保护帧数（新增）

reg dummy;//虚拟输入

// 坐标计数器
reg [10:0] x_pos;
reg [10:0] y_pos;
reg vs_prev;
reg hs_prev;
reg de_prev;

// 肤色检测相关
reg skin_detected;
reg [7:0] current_y;
reg [7:0] current_cb;
reg [7:0] current_cr;

// 在多人脸检测逻辑中替换原有的区域创建逻辑
reg [3:0] matched_region;
reg region_matched;

// 7x7形态学滤波相关
reg [6:0] skin_line_buffer_0;
reg [6:0] skin_line_buffer_1;
reg [6:0] skin_line_buffer_2;
reg [6:0] skin_line_buffer_3;
reg [6:0] skin_line_buffer_4;
reg [6:0] skin_line_buffer_5;
reg [6:0] skin_line_buffer_6;
reg [48:0] skin_window_7x7;
reg filtered_skin_enhanced;

// 3x3弱形态学滤波相关
reg [2:0] skin_line_buffer_weak_0;
reg [2:0] skin_line_buffer_weak_1;
reg [2:0] skin_line_buffer_weak_2;
reg [8:0] skin_window_3x3;
reg filtered_skin_weak;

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

// 添加区域跟踪寄存器
reg [10:0] prev_region_min_x_0, prev_region_max_x_0, prev_region_min_y_0, prev_region_max_y_0;
reg [10:0] prev_region_min_x_1, prev_region_max_x_1, prev_region_min_y_1, prev_region_max_y_1;
reg [31:0] prev_region_pixel_count_0, prev_region_pixel_count_1;
reg prev_region_valid_0, prev_region_valid_1;

// 面部特征补偿
reg [10:0] face_center_x, face_center_y;
reg [10:0] eye_region_min_x, eye_region_max_x, eye_region_min_y, eye_region_max_y;
reg in_eye_region;
reg [3:0] current_face_for_eye;

// 边框绘制
reg on_face_border_0, on_face_border_1, on_face_border_2, on_face_border_3;

// 宽高比计算相关
reg [15:0] aspect_ratio_0, aspect_ratio_1, aspect_ratio_2, aspect_ratio_3;

// 区域合并相关
reg [3:0] merge_region_a;
reg [3:0] merge_region_b;
reg merge_flag;

// 时序稳定性相关寄存器
reg [3:0] face_confirm_counter_0, face_confirm_counter_1, face_confirm_counter_2, face_confirm_counter_3;
reg stable_face_detected_0, stable_face_detected_1, stable_face_detected_2, stable_face_detected_3;
reg [10:0] smooth_face_x_0, smooth_face_y_0, smooth_face_width_0, smooth_face_height_0;
reg [10:0] smooth_face_x_1, smooth_face_y_1, smooth_face_width_1, smooth_face_height_1;
reg [10:0] smooth_face_x_2, smooth_face_y_2, smooth_face_width_2, smooth_face_height_2;
reg [10:0] smooth_face_x_3, smooth_face_y_3, smooth_face_width_3, smooth_face_height_3;
reg [3:0] output_lag_counter_0,output_lag_counter_1,output_lag_counter_2,output_lag_counter_3;

// ==================== 增强的人脸ID跟踪相关信号 ====================
// 人脸ID分配
reg [3:0] face_id_0, face_id_1, face_id_2, face_id_3;
reg [3:0] next_face_id;

// 增强的历史人脸信息（存储多帧信息用于更稳定的匹配）
reg [10:0] prev_face_center_x_0 [0:1], prev_face_center_y_0 [0:1];
reg [10:0] prev_face_center_x_1 [0:1], prev_face_center_y_1 [0:1];
reg [10:0] prev_face_center_x_2 [0:1], prev_face_center_y_2 [0:1];
reg [10:0] prev_face_center_x_3 [0:1], prev_face_center_y_3 [0:1];
reg [10:0] prev_face_width_0 [0:1], prev_face_height_0 [0:1];
reg [10:0] prev_face_width_1 [0:1], prev_face_height_1 [0:1];
reg [10:0] prev_face_width_2 [0:1], prev_face_height_2 [0:1];
reg [10:0] prev_face_width_3 [0:1], prev_face_height_3 [0:1];
reg prev_face_detected_0 [0:1], prev_face_detected_1 [0:1], prev_face_detected_2 [0:1], prev_face_detected_3 [0:1];

// 增强的ID确认计数器
reg [3:0] id_confirm_counter_0, id_confirm_counter_1, id_confirm_counter_2, id_confirm_counter_3;
reg [3:0] id_stability_counter_0, id_stability_counter_1, id_stability_counter_2, id_stability_counter_3;

// 人脸运动轨迹预测
reg [10:0] predicted_face_x_0, predicted_face_y_0, predicted_face_x_1, predicted_face_y_1;
reg [10:0] predicted_face_x_2, predicted_face_y_2, predicted_face_x_3, predicted_face_y_3;

// ==================== 新增：ID锁定和保护机制 ====================
reg id_locked_0, id_locked_1, id_locked_2, id_locked_3;  // ID锁定标志
reg [4:0] id_protection_counter_0, id_protection_counter_1, id_protection_counter_2, id_protection_counter_3; // ID保护计数器
reg [3:0] available_ids [0:7];  // 可用ID池
reg [7:0] id_occupied;  // ID占用状态
reg [3:0] new_face_candidate_0, new_face_candidate_1, new_face_candidate_2, new_face_candidate_3; // 新人脸候选

// 保护请求中间信号 - 修复多重驱动问题
reg set_protection_0, set_protection_1, set_protection_2, set_protection_3;
reg set_protection_req_0, set_protection_req_1, set_protection_req_2, set_protection_req_3;

// ==================== LBP眼部检测相关信号 ====================
// LBP行缓存
reg [7:0] y_line_buffer_lbp_0 [0:2];
reg [7:0] y_line_buffer_lbp_1 [0:2];
reg [7:0] y_line_buffer_lbp_2 [0:2];
reg [7:0] lbp_window_3x3 [0:8];

// LBP计算相关
reg lbp_eye_detected;
reg [7:0] current_lbp_value;
reg [15:0] lbp_eye_density_0, lbp_eye_density_1, lbp_eye_density_2, lbp_eye_density_3;
reg [31:0] region_eye_count_0, region_eye_count_1, region_eye_count_2, region_eye_count_3;
reg region_has_eyes_0, region_has_eyes_1, region_has_eyes_2, region_has_eyes_3;

// ==================== SOBEL边缘检测相关信号 ====================
// Sobel行缓存
reg [7:0] sobel_line_buffer_0 [0:2];
reg [7:0] sobel_line_buffer_1 [0:2];
reg [7:0] sobel_line_buffer_2 [0:2];
reg [7:0] sobel_window_3x3 [0:8];

// Sobel计算结果
reg [10:0] sobel_gradient_x, sobel_gradient_y;
reg [10:0] sobel_gradient_magnitude;
reg sobel_edge_detected;
reg [7:0] sobel_edge_strength;

// 人脸区域边缘统计
reg [31:0] region_edge_count_0, region_edge_count_1, region_edge_count_2, region_edge_count_3;
reg [15:0] sobel_edge_density_0, sobel_edge_density_1, sobel_edge_density_2, sobel_edge_density_3;
reg region_has_edges_0, region_has_edges_1, region_has_edges_2, region_has_edges_3;

// 多尺度检测信号选择
wire current_skin_for_detection;
assign current_skin_for_detection = filtered_skin_enhanced | 
                                   (filtered_skin_weak & in_eye_region) |
                                   (sobel_edge_detected & in_eye_region);

// 统一的显示滤波信号选择
wire current_skin_for_display;
assign current_skin_for_display = 
    (debug_mode_i == 3'd1) ? skin_detected : 
    (debug_mode_i == 3'd6) ? filtered_skin_weak :
    (debug_mode_i == 3'd8) ? sobel_edge_detected :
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
integer weak_pixel_count;
integer lbp_i;
integer skin_pixel_count;
integer sobel_i;

reg temp_id_0, temp_id_1, temp_id_2, temp_id_3;

// ==================== 信号定义 ==========

// ==================== 初始化ID管理 ====================
initial begin
    // 初始化可用ID池
    for (i = 0; i < 8; i = i + 1) begin
        available_ids[i] = i;
    end
    id_occupied <= 8'b00000000;  // 所有ID初始未占用
end

// ==================== 增强的人脸ID跟踪函数 ====================

// 计算人脸中心点
function [21:0] calculate_face_center;
    input [10:0] face_x, face_y, face_width, face_height;
    reg [10:0] center_x, center_y;
    begin
        center_x = face_x + (face_width >> 1);
        center_y = face_y + (face_height >> 1);
        calculate_face_center = {center_x, center_y};
    end
endfunction

// 计算两个中心点之间的距离 - 使用欧氏距离近似
function [15:0] calculate_center_distance;
    input [10:0] center_x1, center_y1, center_x2, center_y2;
    reg [10:0] dx, dy;
    reg [20:0] distance_sq;
    begin
        dx = (center_x1 > center_x2) ? (center_x1 - center_x2) : (center_x2 - center_x1);
        dy = (center_y1 > center_y2) ? (center_y1 - center_y2) : (center_y2 - center_y1);
        // 使用欧氏距离的平方近似，避免开方运算
        distance_sq = dx * dx + dy * dy;
        calculate_center_distance = (distance_sq > 65535) ? 16'd65535 : distance_sq[15:0];
    end
endfunction

// 增强的尺寸相似度计算
function [7:0] calculate_size_similarity;
    input [10:0] width1, height1, width2, height2;
    reg [10:0] width_diff, height_diff;
    reg [7:0] width_score, height_score;
    begin
        width_diff = (width1 > width2) ? (width1 - width2) : (width2 - width1);
        height_diff = (height1 > height2) ? (height1 - height2) : (height2 - height1);
        
        // 更严格的尺寸匹配
        if (width_diff < MATCH_SIZE_THRESHOLD)
            width_score = 8'd50;
        else if (width_diff < MATCH_SIZE_THRESHOLD * 2)
            width_score = 8'd25;
        else
            width_score = 8'd0;
            
        if (height_diff < MATCH_SIZE_THRESHOLD)
            height_score = 8'd50;
        else if (height_diff < MATCH_SIZE_THRESHOLD * 2)
            height_score = 8'd25;
        else
            height_score = 8'd0;
            
        calculate_size_similarity = width_score + height_score;
    end
endfunction

// 预测人脸位置（简单线性预测）
function [21:0] predict_face_position;
    input [10:0] prev1_x, prev1_y, prev2_x, prev2_y;
    reg [10:0] pred_x, pred_y;
    reg [10:0] dx, dy;
    begin
        // 计算运动向量
        dx = prev1_x - prev2_x;
        dy = prev1_y - prev2_y;
        
        // 预测下一帧位置（考虑运动惯性）
        pred_x = prev1_x + dx;
        pred_y = prev1_y + dy;
        
        // 边界检查
        pred_x = (pred_x < 0) ? 0 : (pred_x >= IMAGE_WIDTH) ? IMAGE_WIDTH - 1 : pred_x;
        pred_y = (pred_y < 0) ? 0 : (pred_y >= IMAGE_HEIGHT) ? IMAGE_HEIGHT - 1 : pred_y;
        
        predict_face_position = {pred_x, pred_y};
    end
endfunction

// ==================== 新增：ID管理函数 ====================

function [3:0] get_available_id;
    input dummy; // 虚拟输入，以满足语法要求
    reg [3:0] found_id;
    integer j;
    reg found;
    begin
        found_id = 4'd15; // 无效ID
        found = 0;
        for (j = 0; j < 8; j = j + 1) begin
            if (!found && !id_occupied[j]) begin
                found_id = j;
                found = 1;
                // 注意：不能在函数内直接修改外部寄存器
                // 标记ID为占用的逻辑需要移到函数外部
            end
        end
        get_available_id = found_id;
    end
endfunction

// 释放ID
task release_id;
    input [3:0] id_to_release;
    begin
        if (id_to_release < 8) begin
            id_occupied[id_to_release] <= 1'b0;
        end
    end
endtask

// 检查ID是否稳定（应该被保护）
function is_id_stable;
    input [3:0] face_index;
    reg [3:0] stability;
    begin
        case(face_index)
            0: stability = id_stability_counter_0;
            1: stability = id_stability_counter_1;
            2: stability = id_stability_counter_2;
            3: stability = id_stability_counter_3;
            default: stability = 0;
        endcase
        is_id_stable = (stability >= FACE_ID_STABILITY_THRESHOLD);
    end
endfunction

// 检查ID是否在保护期内
function is_id_protected;
    input [3:0] face_index;
    reg [4:0] protection;
    begin
        case(face_index)
            0: protection = id_protection_counter_0;
            1: protection = id_protection_counter_1;
            2: protection = id_protection_counter_2;
            3: protection = id_protection_counter_3;
            default: protection = 0;
        endcase
        is_id_protected = (protection > 0);
    end
endfunction

// 增强的人脸匹配函数 - 避免稳定ID被新人脸抢占
function [3:0] find_best_face_match_protected;
    input [10:0] current_x, current_y, current_width, current_height;
    input [3:0] current_region_index;
    input is_new_face;  // 是否是新人脸
    reg [3:0] best_match;
    reg [15:0] best_score, current_score;
    reg [10:0] current_center_x, current_center_y;
    reg [10:0] prev_center_x, prev_center_y, pred_center_x, pred_center_y;
    reg [15:0] distance, pred_distance;
    reg [7:0] size_similarity;
    reg [21:0] pred_position;
    begin
        best_match = 4'd15; // 无效值
        best_score = 0;
        
        current_center_x = (current_x + current_width) >> 1;
        current_center_y = (current_y + current_height) >> 1;
        
        // 如果是新人脸，避免匹配到稳定的ID
        if (is_new_face) begin
            // 新人脸只能匹配不稳定的ID或未占用的ID
            // 检查与历史人脸0的匹配度（如果不稳定）
            if (prev_face_detected_0[0] && !is_id_stable(0)) begin
                // 使用预测位置进行匹配
                if (prev_face_detected_0[1]) begin
                    pred_position = predict_face_position(
                        prev_face_center_x_0[0], prev_face_center_y_0[0],
                        prev_face_center_x_0[1], prev_face_center_y_0[1]
                    );
                    pred_center_x = pred_position[21:11];
                    pred_center_y = pred_position[10:0];
                    pred_distance = calculate_center_distance(current_center_x, current_center_y, pred_center_x, pred_center_y);
                end else begin
                    pred_center_x = prev_face_center_x_0[0];
                    pred_center_y = prev_face_center_y_0[0];
                    pred_distance = calculate_center_distance(current_center_x, current_center_y, pred_center_x, pred_center_y);
                end
                
                prev_center_x = prev_face_center_x_0[0];
                prev_center_y = prev_face_center_y_0[0];
                distance = calculate_center_distance(current_center_x, current_center_y, prev_center_x, prev_center_y);
                
                size_similarity = calculate_size_similarity(current_width, current_height, prev_face_width_0[0], prev_face_height_0[0]);
                
                // 使用预测距离和实际距离的最小值
                if (pred_distance < distance) distance = pred_distance;
                
                if (distance < MATCH_DISTANCE_THRESHOLD * MATCH_DISTANCE_THRESHOLD) begin
                    current_score = (MATCH_DISTANCE_THRESHOLD * MATCH_DISTANCE_THRESHOLD - distance) + size_similarity;
                    
                    if (current_score > best_score) begin
                        best_score = current_score;
                        best_match = face_id_0;
                    end
                end
            end
            
            // 检查与历史人脸1的匹配度（如果不稳定）
            if (prev_face_detected_1[0] && !is_id_stable(1)) begin
                if (prev_face_detected_1[1]) begin
                    pred_position = predict_face_position(
                        prev_face_center_x_1[0], prev_face_center_y_1[0],
                        prev_face_center_x_1[1], prev_face_center_y_1[1]
                    );
                    pred_center_x = pred_position[21:11];
                    pred_center_y = pred_position[10:0];
                    pred_distance = calculate_center_distance(current_center_x, current_center_y, pred_center_x, pred_center_y);
                end else begin
                    pred_center_x = prev_face_center_x_1[0];
                    pred_center_y = prev_face_center_y_1[0];
                    pred_distance = calculate_center_distance(current_center_x, current_center_y, pred_center_x, pred_center_y);
                end
                
                prev_center_x = prev_face_center_x_1[0];
                prev_center_y = prev_face_center_y_1[0];
                distance = calculate_center_distance(current_center_x, current_center_y, prev_center_x, prev_center_y);
                
                size_similarity = calculate_size_similarity(current_width, current_height, prev_face_width_1[0], prev_face_height_1[0]);
                
                if (pred_distance < distance) distance = pred_distance;
                
                if (distance < MATCH_DISTANCE_THRESHOLD * MATCH_DISTANCE_THRESHOLD) begin
                    current_score = (MATCH_DISTANCE_THRESHOLD * MATCH_DISTANCE_THRESHOLD - distance) + size_similarity;
                    
                    if (current_score > best_score) begin
                        best_score = current_score;
                        best_match = face_id_1;
                    end
                end
            end
            
            // 检查与历史人脸2的匹配度（如果不稳定）
            if (prev_face_detected_2[0] && !is_id_stable(2)) begin
                if (prev_face_detected_2[1]) begin
                    pred_position = predict_face_position(
                        prev_face_center_x_2[0], prev_face_center_y_2[0],
                        prev_face_center_x_2[1], prev_face_center_y_2[1]
                    );
                    pred_center_x = pred_position[21:11];
                    pred_center_y = pred_position[10:0];
                    pred_distance = calculate_center_distance(current_center_x, current_center_y, pred_center_x, pred_center_y);
                end else begin
                    pred_center_x = prev_face_center_x_2[0];
                    pred_center_y = prev_face_center_y_2[0];
                    pred_distance = calculate_center_distance(current_center_x, current_center_y, pred_center_x, pred_center_y);
                end
                
                prev_center_x = prev_face_center_x_2[0];
                prev_center_y = prev_face_center_y_2[0];
                distance = calculate_center_distance(current_center_x, current_center_y, prev_center_x, prev_center_y);
                
                size_similarity = calculate_size_similarity(current_width, current_height, prev_face_width_2[0], prev_face_height_2[0]);
                
                if (pred_distance < distance) distance = pred_distance;
                
                if (distance < MATCH_DISTANCE_THRESHOLD * MATCH_DISTANCE_THRESHOLD) begin
                    current_score = (MATCH_DISTANCE_THRESHOLD * MATCH_DISTANCE_THRESHOLD - distance) + size_similarity;
                    
                    if (current_score > best_score) begin
                        best_score = current_score;
                        best_match = face_id_2;
                    end
                end
            end
            
            // 检查与历史人脸3的匹配度（如果不稳定）
            if (prev_face_detected_3[0] && !is_id_stable(3)) begin
                if (prev_face_detected_3[1]) begin
                    pred_position = predict_face_position(
                        prev_face_center_x_3[0], prev_face_center_y_3[0],
                        prev_face_center_x_3[1], prev_face_center_y_3[1]
                    );
                    pred_center_x = pred_position[21:11];
                    pred_center_y = pred_position[10:0];
                    pred_distance = calculate_center_distance(current_center_x, current_center_y, pred_center_x, pred_center_y);
                end else begin
                    pred_center_x = prev_face_center_x_3[0];
                    pred_center_y = prev_face_center_y_3[0];
                    pred_distance = calculate_center_distance(current_center_x, current_center_y, pred_center_x, pred_center_y);
                end
                
                prev_center_x = prev_face_center_x_3[0];
                prev_center_y = prev_face_center_y_3[0];
                distance = calculate_center_distance(current_center_x, current_center_y, prev_center_x, prev_center_y);
                
                size_similarity = calculate_size_similarity(current_width, current_height, prev_face_width_3[0], prev_face_height_3[0]);
                
                if (pred_distance < distance) distance = pred_distance;
                
                if (distance < MATCH_DISTANCE_THRESHOLD * MATCH_DISTANCE_THRESHOLD) begin
                    current_score = (MATCH_DISTANCE_THRESHOLD * MATCH_DISTANCE_THRESHOLD - distance) + size_similarity;
                    
                    if (current_score > best_score) begin
                        best_score = current_score;
                        best_match = face_id_3;
                    end
                end
            end
        end else begin
            // 现有脸可以匹配所有ID（包括稳定的）
            // 检查与历史人脸0的匹配度
            if (prev_face_detected_0[0]) begin
                // 使用预测位置进行匹配
                if (prev_face_detected_0[1]) begin
                    pred_position = predict_face_position(
                        prev_face_center_x_0[0], prev_face_center_y_0[0],
                        prev_face_center_x_0[1], prev_face_center_y_0[1]
                    );
                    pred_center_x = pred_position[21:11];
                    pred_center_y = pred_position[10:0];
                    pred_distance = calculate_center_distance(current_center_x, current_center_y, pred_center_x, pred_center_y);
                end else begin
                    pred_center_x = prev_face_center_x_0[0];
                    pred_center_y = prev_face_center_y_0[0];
                    pred_distance = calculate_center_distance(current_center_x, current_center_y, pred_center_x, pred_center_y);
                end
                
                prev_center_x = prev_face_center_x_0[0];
                prev_center_y = prev_face_center_y_0[0];
                distance = calculate_center_distance(current_center_x, current_center_y, prev_center_x, prev_center_y);
                
                size_similarity = calculate_size_similarity(current_width, current_height, prev_face_width_0[0], prev_face_height_0[0]);
                
                // 使用预测距离和实际距离的最小值
                if (pred_distance < distance) distance = pred_distance;
                
                if (distance < MATCH_DISTANCE_THRESHOLD * MATCH_DISTANCE_THRESHOLD) begin
                    current_score = (MATCH_DISTANCE_THRESHOLD * MATCH_DISTANCE_THRESHOLD - distance) + size_similarity;
                    
                    // 增加稳定性权重
                    if (is_id_stable(0))
                        current_score = current_score + 8'd30;
                        
                    if (current_score > best_score) begin
                        best_score = current_score;
                        best_match = face_id_0;
                    end
                end
            end
            
            // 检查与历史人脸1的匹配度
            if (prev_face_detected_1[0]) begin
                if (prev_face_detected_1[1]) begin
                    pred_position = predict_face_position(
                        prev_face_center_x_1[0], prev_face_center_y_1[0],
                        prev_face_center_x_1[1], prev_face_center_y_1[1]
                    );
                    pred_center_x = pred_position[21:11];
                    pred_center_y = pred_position[10:0];
                    pred_distance = calculate_center_distance(current_center_x, current_center_y, pred_center_x, pred_center_y);
                end else begin
                    pred_center_x = prev_face_center_x_1[0];
                    pred_center_y = prev_face_center_y_1[0];
                    pred_distance = calculate_center_distance(current_center_x, current_center_y, pred_center_x, pred_center_y);
                end
                
                prev_center_x = prev_face_center_x_1[0];
                prev_center_y = prev_face_center_y_1[0];
                distance = calculate_center_distance(current_center_x, current_center_y, prev_center_x, prev_center_y);
                
                size_similarity = calculate_size_similarity(current_width, current_height, prev_face_width_1[0], prev_face_height_1[0]);
                
                if (pred_distance < distance) distance = pred_distance;
                
                if (distance < MATCH_DISTANCE_THRESHOLD * MATCH_DISTANCE_THRESHOLD) begin
                    current_score = (MATCH_DISTANCE_THRESHOLD * MATCH_DISTANCE_THRESHOLD - distance) + size_similarity;
                    
                    if (is_id_stable(1))
                        current_score = current_score + 8'd30;
                        
                    if (current_score > best_score) begin
                        best_score = current_score;
                        best_match = face_id_1;
                    end
                end
            end
            
            // 检查与历史人脸2的匹配度
            if (prev_face_detected_2[0]) begin
                if (prev_face_detected_2[1]) begin
                    pred_position = predict_face_position(
                        prev_face_center_x_2[0], prev_face_center_y_2[0],
                        prev_face_center_x_2[1], prev_face_center_y_2[1]
                    );
                    pred_center_x = pred_position[21:11];
                    pred_center_y = pred_position[10:0];
                    pred_distance = calculate_center_distance(current_center_x, current_center_y, pred_center_x, pred_center_y);
                end else begin
                    pred_center_x = prev_face_center_x_2[0];
                    pred_center_y = prev_face_center_y_2[0];
                    pred_distance = calculate_center_distance(current_center_x, current_center_y, pred_center_x, pred_center_y);
                end
                
                prev_center_x = prev_face_center_x_2[0];
                prev_center_y = prev_face_center_y_2[0];
                distance = calculate_center_distance(current_center_x, current_center_y, prev_center_x, prev_center_y);
                
                size_similarity = calculate_size_similarity(current_width, current_height, prev_face_width_2[0], prev_face_height_2[0]);
                
                if (pred_distance < distance) distance = pred_distance;
                
                if (distance < MATCH_DISTANCE_THRESHOLD * MATCH_DISTANCE_THRESHOLD) begin
                    current_score = (MATCH_DISTANCE_THRESHOLD * MATCH_DISTANCE_THRESHOLD - distance) + size_similarity;
                    
                    if (is_id_stable(2))
                        current_score = current_score + 8'd30;
                        
                    if (current_score > best_score) begin
                        best_score = current_score;
                        best_match = face_id_2;
                    end
                end
            end
            
            // 检查与历史人脸3的匹配度
            if (prev_face_detected_3[0]) begin
                if (prev_face_detected_3[1]) begin
                    pred_position = predict_face_position(
                        prev_face_center_x_3[0], prev_face_center_y_3[0],
                        prev_face_center_x_3[1], prev_face_center_y_3[1]
                    );
                    pred_center_x = pred_position[21:11];
                    pred_center_y = pred_position[10:0];
                    pred_distance = calculate_center_distance(current_center_x, current_center_y, pred_center_x, pred_center_y);
                end else begin
                    pred_center_x = prev_face_center_x_3[0];
                    pred_center_y = prev_face_center_y_3[0];
                    pred_distance = calculate_center_distance(current_center_x, current_center_y, pred_center_x, pred_center_y);
                end
                
                prev_center_x = prev_face_center_x_3[0];
                prev_center_y = prev_face_center_y_3[0];
                distance = calculate_center_distance(current_center_x, current_center_y, prev_center_x, prev_center_y);
                
                size_similarity = calculate_size_similarity(current_width, current_height, prev_face_width_3[0], prev_face_height_3[0]);
                
                if (pred_distance < distance) distance = pred_distance;
                
                if (distance < MATCH_DISTANCE_THRESHOLD * MATCH_DISTANCE_THRESHOLD) begin
                    current_score = (MATCH_DISTANCE_THRESHOLD * MATCH_DISTANCE_THRESHOLD - distance) + size_similarity;
                    
                    if (is_id_stable(3))
                        current_score = current_score + 8'd30;
                        
                    if (current_score > best_score) begin
                        best_score = current_score;
                        best_match = face_id_3;
                    end
                end
            end
        end
        
        find_best_face_match_protected = (best_score > 100) ? best_match : 4'd15;
    end
endfunction

// ==================== LBP眼部检测模块 ====================

// LBP 3x3窗口构建
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        // 初始化LBP行缓存
        for (i = 0; i < 3; i = i + 1) begin
            y_line_buffer_lbp_0[i] <= 0;
            y_line_buffer_lbp_1[i] <= 0;
            y_line_buffer_lbp_2[i] <= 0;
        end
        for (i = 0; i < 9; i = i + 1) begin
            lbp_window_3x3[i] <= 0;
        end
    end else if (de_i) begin
        // 更新LBP行缓存
        for (i = 0; i < 3; i = i + 1) begin
            y_line_buffer_lbp_1[i] <= y_line_buffer_lbp_0[i];
            y_line_buffer_lbp_2[i] <= y_line_buffer_lbp_1[i];
        end
        if (x_pos == 0) begin
            y_line_buffer_lbp_0[0] <= current_y;
            y_line_buffer_lbp_0[1] <= 0;
            y_line_buffer_lbp_0[2] <= 0;
        end else begin
            y_line_buffer_lbp_0[2] <= y_line_buffer_lbp_0[1];
            y_line_buffer_lbp_0[1] <= y_line_buffer_lbp_0[0];
            y_line_buffer_lbp_0[0] <= current_y;
        end
        
        // 构建3x3 LBP窗口
        if (x_pos >= 1 && y_pos >= 1) begin
            lbp_window_3x3[0] <= y_line_buffer_lbp_2[2]; // 左上
            lbp_window_3x3[1] <= y_line_buffer_lbp_2[1]; // 上
            lbp_window_3x3[2] <= y_line_buffer_lbp_2[0]; // 右上
            lbp_window_3x3[3] <= y_line_buffer_lbp_1[2]; // 左
            lbp_window_3x3[4] <= y_line_buffer_lbp_1[1]; // 中心
            lbp_window_3x3[5] <= y_line_buffer_lbp_1[0]; // 右
            lbp_window_3x3[6] <= y_line_buffer_lbp_0[2]; // 左下
            lbp_window_3x3[7] <= y_line_buffer_lbp_0[1]; // 下
            lbp_window_3x3[8] <= y_line_buffer_lbp_0[0]; // 右下
        end
    end
end

// LBP计算和眼部模式检测
reg [7:0] lbp_comparisons;
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        lbp_eye_detected <= 0;
        current_lbp_value <= 0;
        debug_lbp_eye_detected <= 0;
        debug_lbp_value <= 0;
    end else if (de_i && x_pos >= 1 && y_pos >= 1) begin
        // 并行比较计算LBP
        for (lbp_i = 0; lbp_i < 8; lbp_i = lbp_i + 1) begin
            lbp_comparisons[lbp_i] = (lbp_window_3x3[lbp_i] >= lbp_window_3x3[4]);
        end
        
        current_lbp_value <= lbp_comparisons;
        debug_lbp_value <= lbp_comparisons;
        
        // 检测眼部特有模式
        case(lbp_comparisons)
            8'b00000000,  // 瞳孔区域（中心极暗）
            8'b11111111,  // 眼白区域（中心极亮）
            8'b00001111, 8'b11110000:  // 眼部边界
                begin
                    lbp_eye_detected <= 1;
                    debug_lbp_eye_detected <= 1;
                end
            default: 
                begin
                    lbp_eye_detected <= 0;
                    debug_lbp_eye_detected <= 0;
                end
        endcase
    end else begin
        lbp_eye_detected <= 0;
        debug_lbp_eye_detected <= 0;
    end
end

// ==================== SOBEL边缘检测模块 ====================

// Sobel 3x3窗口构建
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        // 初始化Sobel行缓存
        for (i = 0; i < 3; i = i + 1) begin
            sobel_line_buffer_0[i] <= 0;
            sobel_line_buffer_1[i] <= 0;
            sobel_line_buffer_2[i] <= 0;
        end
        for (i = 0; i < 9; i = i + 1) begin
            sobel_window_3x3[i] <= 0;
        end
    end else if (de_i) begin
        // 更新Sobel行缓存
        for (i = 0; i < 3; i = i + 1) begin
            sobel_line_buffer_1[i] <= sobel_line_buffer_0[i];
            sobel_line_buffer_2[i] <= sobel_line_buffer_1[i];
        end
        if (x_pos == 0) begin
            sobel_line_buffer_0[0] <= current_y;
            sobel_line_buffer_0[1] <= 0;
            sobel_line_buffer_0[2] <= 0;
        end else begin
            sobel_line_buffer_0[2] <= sobel_line_buffer_0[1];
            sobel_line_buffer_0[1] <= sobel_line_buffer_0[0];
            sobel_line_buffer_0[0] <= current_y;
        end
        
        // 构建3x3 Sobel窗口
        if (x_pos >= 1 && y_pos >= 1) begin
            sobel_window_3x3[0] <= sobel_line_buffer_2[2]; // 左上
            sobel_window_3x3[1] <= sobel_line_buffer_2[1]; // 上
            sobel_window_3x3[2] <= sobel_line_buffer_2[0]; // 右上
            sobel_window_3x3[3] <= sobel_line_buffer_1[2]; // 左
            sobel_window_3x3[4] <= sobel_line_buffer_1[1]; // 中心
            sobel_window_3x3[5] <= sobel_line_buffer_1[0]; // 右
            sobel_window_3x3[6] <= sobel_line_buffer_0[2]; // 左下
            sobel_window_3x3[7] <= sobel_line_buffer_0[1]; // 下
            sobel_window_3x3[8] <= sobel_line_buffer_0[0]; // 右下
        end
    end
end

// Sobel梯度计算
reg [10:0] gx, gy;
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        sobel_gradient_x <= 0;
        sobel_gradient_y <= 0;
        sobel_gradient_magnitude <= 0;
        sobel_edge_detected <= 0;
        sobel_edge_strength <= 0;
        debug_sobel_strength <= 0;
        debug_sobel_edge_detected <= 0;
    end else if (de_i && x_pos >= 1 && y_pos >= 1) begin
        // Sobel X方向卷积核: [-1, 0, 1; -2, 0, 2; -1, 0, 1]
        gx = (sobel_window_3x3[2] + (sobel_window_3x3[5] << 1) + sobel_window_3x3[8]) -
             (sobel_window_3x3[0] + (sobel_window_3x3[3] << 1) + sobel_window_3x3[6]);
        
        // Sobel Y方向卷积核: [-1, -2, -1; 0, 0, 0; 1, 2, 1]
        gy = (sobel_window_3x3[6] + (sobel_window_3x3[7] << 1) + sobel_window_3x3[8]) -
             (sobel_window_3x3[0] + (sobel_window_3x3[1] << 1) + sobel_window_3x3[2]);
        
        // 取绝对值
        gx = (gx[10]) ? (~gx + 1) : gx;
        gy = (gy[10]) ? (~gy + 1) : gy;
        
        sobel_gradient_x <= gx;
        sobel_gradient_y <= gy;
        
        // 计算梯度幅值 (近似: |Gx| + |Gy|)
        sobel_gradient_magnitude <= gx + gy;
        
        // 限制到8位范围
        sobel_edge_strength <= (sobel_gradient_magnitude > 255) ? 255 : sobel_gradient_magnitude[7:0];
        
        // 边缘检测
        sobel_edge_detected <= (sobel_gradient_magnitude > SOBEL_THRESHOLD);
        
        debug_sobel_strength <= sobel_edge_strength;
        debug_sobel_edge_detected <= sobel_edge_detected;
    end else begin
        sobel_edge_detected <= 0;
        debug_sobel_edge_detected <= 0;
    end
end

// 坐标计数器逻辑
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        x_pos <= 0;
        y_pos <= 0;
        vs_prev <= 0;
        hs_prev <= 0;
        de_prev <= 0;
        debug_x_pos <= 0;
        debug_y_pos <= 0;
        debug_de_sync <= 0;
    end else begin
        vs_prev <= vs_i;
        hs_prev <= hs_i;
        de_prev <= de_i;
        
        if (vs_i && !vs_prev) begin
            x_pos <= 0;
            y_pos <= 0;
        end
        else if (de_i) begin
            if (x_pos == IMAGE_WIDTH - 1) begin
                x_pos <= 0;
                if (y_pos == IMAGE_HEIGHT - 1) begin
                    y_pos <= 0;
                end else begin
                    y_pos <= y_pos + 1;
                end
            end else begin
                x_pos <= x_pos + 1;
            end
        end
        
        debug_x_pos <= x_pos;
        debug_y_pos <= y_pos;
        debug_de_sync <= de_i;
    end
end

// 多帧确认和位置平滑逻辑 - 增强ID稳定性
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        // 初始化所有计数器和平滑寄存器
        face_confirm_counter_0 <= 0; face_confirm_counter_1 <= 0;
        face_confirm_counter_2 <= 0; face_confirm_counter_3 <= 0;
        stable_face_detected_0 <= 0; stable_face_detected_1 <= 0;
        stable_face_detected_2 <= 0; stable_face_detected_3 <= 0;
        smooth_face_x_0 <= 0; smooth_face_y_0 <= 0;
        smooth_face_width_0 <= 0; smooth_face_height_0 <= 0;
        smooth_face_x_1 <= 0; smooth_face_y_1 <= 0;
        smooth_face_width_1 <= 0; smooth_face_height_1 <= 0;
        smooth_face_x_2 <= 0; smooth_face_y_2 <= 0;
        smooth_face_width_2 <= 0; smooth_face_height_2 <= 0;
        smooth_face_x_3 <= 0; smooth_face_y_3 <= 0;
        smooth_face_width_3 <= 0; smooth_face_height_3 <= 0;
        
        // 初始化历史人脸信息
        for (i = 0; i < 2; i = i + 1) begin
            prev_face_detected_0[i] <= 0;
            prev_face_detected_1[i] <= 0;
            prev_face_detected_2[i] <= 0;
            prev_face_detected_3[i] <= 0;
            prev_face_center_x_0[i] <= 0; prev_face_center_y_0[i] <= 0;
            prev_face_center_x_1[i] <= 0; prev_face_center_y_1[i] <= 0;
            prev_face_center_x_2[i] <= 0; prev_face_center_y_2[i] <= 0;
            prev_face_center_x_3[i] <= 0; prev_face_center_y_3[i] <= 0;
            prev_face_width_0[i] <= 0; prev_face_height_0[i] <= 0;
            prev_face_width_1[i] <= 0; prev_face_height_1[i] <= 0;
            prev_face_width_2[i] <= 0; prev_face_height_2[i] <= 0;
            prev_face_width_3[i] <= 0; prev_face_height_3[i] <= 0;
        end

        
        predicted_face_x_0 <= 0; predicted_face_y_0 <= 0;
        predicted_face_x_1 <= 0; predicted_face_y_1 <= 0;
        predicted_face_x_2 <= 0; predicted_face_y_2 <= 0;
        predicted_face_x_3 <= 0; predicted_face_y_3 <= 0;
        
        // 初始化ID保护计数器 - 集中在这里初始化
        id_protection_counter_0 <= 0; id_protection_counter_1 <= 0;
        id_protection_counter_2 <= 0; id_protection_counter_3 <= 0;
        set_protection_req_0 <= 0; set_protection_req_1 <= 0;
        set_protection_req_2 <= 0; set_protection_req_3 <= 0;

        
    end else if (vs_i && !vs_prev) begin
        // 保存历史人脸信息（滑动窗口）
        for (i = 1; i > 0; i = i - 1) begin
            prev_face_detected_0[i] <= prev_face_detected_0[i-1];
            prev_face_detected_1[i] <= prev_face_detected_1[i-1];
            prev_face_detected_2[i] <= prev_face_detected_2[i-1];
            prev_face_detected_3[i] <= prev_face_detected_3[i-1];
            
            prev_face_center_x_0[i] <= prev_face_center_x_0[i-1];
            prev_face_center_y_0[i] <= prev_face_center_y_0[i-1];
            prev_face_center_x_1[i] <= prev_face_center_x_1[i-1];
            prev_face_center_y_1[i] <= prev_face_center_y_1[i-1];
            prev_face_center_x_2[i] <= prev_face_center_x_2[i-1];
            prev_face_center_y_2[i] <= prev_face_center_y_2[i-1];
            prev_face_center_x_3[i] <= prev_face_center_x_3[i-1];
            prev_face_center_y_3[i] <= prev_face_center_y_3[i-1];
            
            prev_face_width_0[i] <= prev_face_width_0[i-1];
            prev_face_height_0[i] <= prev_face_height_0[i-1];
            prev_face_width_1[i] <= prev_face_width_1[i-1];
            prev_face_height_1[i] <= prev_face_height_1[i-1];
            prev_face_width_2[i] <= prev_face_width_2[i-1];
            prev_face_height_2[i] <= prev_face_height_2[i-1];
            prev_face_width_3[i] <= prev_face_width_3[i-1];
            prev_face_height_3[i] <= prev_face_height_3[i-1];
        end
        
        // 保存当前帧信息到历史[0]
        prev_face_detected_0[0] <= stable_face_detected_0;
        prev_face_detected_1[0] <= stable_face_detected_1;
        prev_face_detected_2[0] <= stable_face_detected_2;
        prev_face_detected_3[0] <= stable_face_detected_3;
        
        if (stable_face_detected_0) begin
            prev_face_center_x_0[0] <= calculate_face_center(smooth_face_x_0, smooth_face_y_0, smooth_face_width_0, smooth_face_height_0)[21:11];
            prev_face_center_y_0[0] <= calculate_face_center(smooth_face_x_0, smooth_face_y_0, smooth_face_width_0, smooth_face_height_0)[10:0];
            prev_face_width_0[0] <= smooth_face_width_0;
            prev_face_height_0[0] <= smooth_face_height_0;
        end
        
        if (stable_face_detected_1) begin
            prev_face_center_x_1[0] <= calculate_face_center(smooth_face_x_1, smooth_face_y_1, smooth_face_width_1, smooth_face_height_1)[21:11];
            prev_face_center_y_1[0] <= calculate_face_center(smooth_face_x_1, smooth_face_y_1, smooth_face_width_1, smooth_face_height_1)[10:0];
            prev_face_width_1[0] <= smooth_face_width_1;
            prev_face_height_1[0] <= smooth_face_height_1;
        end
        
        if (stable_face_detected_2) begin
            prev_face_center_x_2[0] <= calculate_face_center(smooth_face_x_2, smooth_face_y_2, smooth_face_width_2, smooth_face_height_2)[21:11];
            prev_face_center_y_2[0] <= calculate_face_center(smooth_face_x_2, smooth_face_y_2, smooth_face_width_2, smooth_face_height_2)[10:0];
            prev_face_width_2[0] <= smooth_face_width_2;
            prev_face_height_2[0] <= smooth_face_height_2;
        end
        
        if (stable_face_detected_3) begin
            prev_face_center_x_3[0] <= calculate_face_center(smooth_face_x_3, smooth_face_y_3, smooth_face_width_3, smooth_face_height_3)[21:11];
            prev_face_center_y_3[0] <= calculate_face_center(smooth_face_x_3, smooth_face_y_3, smooth_face_width_3, smooth_face_height_3)[10:0];
            prev_face_width_3[0] <= smooth_face_width_3;
            prev_face_height_3[0] <= smooth_face_height_3;
        end
        
        // 计算预测位置
        if (prev_face_detected_0[0] && prev_face_detected_0[1]) begin
            {predicted_face_x_0, predicted_face_y_0} <= predict_face_position(
                prev_face_center_x_0[0], prev_face_center_y_0[0],
                prev_face_center_x_0[1], prev_face_center_y_0[1]
            );
        end
        
        if (prev_face_detected_1[0] && prev_face_detected_1[1]) begin
            {predicted_face_x_1, predicted_face_y_1} <= predict_face_position(
                prev_face_center_x_1[0], prev_face_center_y_1[0],
                prev_face_center_x_1[1], prev_face_center_y_1[1]
            );
        end
        
        if (prev_face_detected_2[0] && prev_face_detected_2[1]) begin
            {predicted_face_x_2, predicted_face_y_2} <= predict_face_position(
                prev_face_center_x_2[0], prev_face_center_y_2[0],
                prev_face_center_x_2[1], prev_face_center_y_2[1]
            );
        end
        
        if (prev_face_detected_3[0] && prev_face_detected_3[1]) begin
            {predicted_face_x_3, predicted_face_y_3} <= predict_face_position(
                prev_face_center_x_3[0], prev_face_center_y_3[0],
                prev_face_center_x_3[1], prev_face_center_y_3[1]
            );
        end
        
        // 统一处理保护请求信号 - 修复多重驱动问题
        set_protection_req_0 <= set_protection_0;
        set_protection_req_1 <= set_protection_1;
        set_protection_req_2 <= set_protection_2;
        set_protection_req_3 <= set_protection_3;
        
        // 更新ID保护计数器 - 集中在这里管理
        // 人脸0
        if (set_protection_req_0) begin
            id_protection_counter_0 <= FACE_ID_PROTECTION_FRAMES;
            set_protection_req_0 <= 0;
        end else if (stable_face_detected_0 && id_protection_counter_0 < FACE_ID_PROTECTION_FRAMES) begin
            id_protection_counter_0 <= id_protection_counter_0 + 1;
        end else if (!stable_face_detected_0 && id_protection_counter_0 > 0) begin
            id_protection_counter_0 <= id_protection_counter_0 - 1;
        end
            
        // 人脸1
        if (set_protection_req_1) begin
            id_protection_counter_1 <= FACE_ID_PROTECTION_FRAMES;
            set_protection_req_1 <= 0;
        end else if (stable_face_detected_1 && id_protection_counter_1 < FACE_ID_PROTECTION_FRAMES) begin
            id_protection_counter_1 <= id_protection_counter_1 + 1;
        end else if (!stable_face_detected_1 && id_protection_counter_1 > 0) begin
            id_protection_counter_1 <= id_protection_counter_1 - 1;
        end
            
        // 人脸2
        if (set_protection_req_2) begin
            id_protection_counter_2 <= FACE_ID_PROTECTION_FRAMES;
            set_protection_req_2 <= 0;
        end else if (stable_face_detected_2 && id_protection_counter_2 < FACE_ID_PROTECTION_FRAMES) begin
            id_protection_counter_2 <= id_protection_counter_2 + 1;
        end else if (!stable_face_detected_2 && id_protection_counter_2 > 0) begin
            id_protection_counter_2 <= id_protection_counter_2 - 1;
        end
            
        // 人脸3
        if (set_protection_req_3) begin
            id_protection_counter_3 <= FACE_ID_PROTECTION_FRAMES;
            set_protection_req_3 <= 0;
        end else if (stable_face_detected_3 && id_protection_counter_3 < FACE_ID_PROTECTION_FRAMES) begin
            id_protection_counter_3 <= id_protection_counter_3 + 1;
        end else if (!stable_face_detected_3 && id_protection_counter_3 > 0) begin
            id_protection_counter_3 <= id_protection_counter_3 - 1;
        end
        
        // 增强的人脸0多帧确认
        if (face_detected_0) begin
            if (face_confirm_counter_0 < 4'd15)
                face_confirm_counter_0 <= face_confirm_counter_0 + 1;
        end else begin
            if (face_confirm_counter_0 > 0)
                face_confirm_counter_0 <= face_confirm_counter_0 - 1;
        end
        
        if (face_confirm_counter_0 >= FACE_ID_CONFIRM_THRESHOLD)
            stable_face_detected_0 <= 1;
        else if (face_confirm_counter_0 <= FACE_ID_RELEASE_THRESHOLD)
            stable_face_detected_0 <= 0;
            
        // 增强的人脸1多帧确认
        if (face_detected_1) begin
            if (face_confirm_counter_1 < 4'd15)
                face_confirm_counter_1 <= face_confirm_counter_1 + 1;
        end else begin
            if (face_confirm_counter_1 > 0)
                face_confirm_counter_1 <= face_confirm_counter_1 - 1;
        end
        
        if (face_confirm_counter_1 >= FACE_ID_CONFIRM_THRESHOLD)
            stable_face_detected_1 <= 1;
        else if (face_confirm_counter_1 <= FACE_ID_RELEASE_THRESHOLD)
            stable_face_detected_1 <= 0;

        // 增强的人脸2多帧确认
        if (face_detected_2) begin
            if (face_confirm_counter_2 < 4'd15)
                face_confirm_counter_2 <= face_confirm_counter_2 + 1;
        end else begin
            if (face_confirm_counter_2 > 0)
                face_confirm_counter_2 <= face_confirm_counter_2 - 1;
        end
        
        if (face_confirm_counter_2 >= FACE_ID_CONFIRM_THRESHOLD)
            stable_face_detected_2 <= 1;
        else if (face_confirm_counter_2 <= FACE_ID_RELEASE_THRESHOLD)
            stable_face_detected_2 <= 0;

        // 增强的人脸3多帧确认
        if (face_detected_3) begin
            if (face_confirm_counter_3 < 4'd15)
                face_confirm_counter_3 <= face_confirm_counter_3 + 1;
        end else begin
            if (face_confirm_counter_3 > 0)
                face_confirm_counter_3 <= face_confirm_counter_3 - 1;
        end
        
        if (face_confirm_counter_3 >= FACE_ID_CONFIRM_THRESHOLD)
            stable_face_detected_3 <= 1;
        else if (face_confirm_counter_3 <= FACE_ID_RELEASE_THRESHOLD)
            stable_face_detected_3 <= 0;

        // 位置平滑 - 使用更强的平滑
        if (stable_face_detected_0) begin
            smooth_face_x_0 <= (smooth_face_x_0 * 7 + detected_face_x_0) >> 3;
            smooth_face_y_0 <= (smooth_face_y_0 * 7 + detected_face_y_0) >> 3;
            smooth_face_width_0 <= (smooth_face_width_0 * 7 + detected_face_width_0) >> 3;
            smooth_face_height_0 <= (smooth_face_height_0 * 7 + detected_face_height_0) >> 3;
        end else begin
            smooth_face_x_0 <= detected_face_x_0;
            smooth_face_y_0 <= detected_face_y_0;
            smooth_face_width_0 <= detected_face_width_0;
            smooth_face_height_0 <= detected_face_height_0;
        end
        
        if (stable_face_detected_1) begin
            smooth_face_x_1 <= (smooth_face_x_1 * 7 + detected_face_x_1) >> 3;
            smooth_face_y_1 <= (smooth_face_y_1 * 7 + detected_face_y_1) >> 3;
            smooth_face_width_1 <= (smooth_face_width_1 * 7 + detected_face_width_1) >> 3;
            smooth_face_height_1 <= (smooth_face_height_1 * 7 + detected_face_height_1) >> 3;
        end else begin
            smooth_face_x_1 <= detected_face_x_1;
            smooth_face_y_1 <= detected_face_y_1;
            smooth_face_width_1 <= detected_face_width_1;
            smooth_face_height_1 <= detected_face_height_1;
        end

        // 人脸2位置平滑
        if (stable_face_detected_2) begin
            smooth_face_x_2 <= (smooth_face_x_2 * 7 + detected_face_x_2) >> 3;
            smooth_face_y_2 <= (smooth_face_y_2 * 7 + detected_face_y_2) >> 3;
            smooth_face_width_2 <= (smooth_face_width_2 * 7 + detected_face_width_2) >> 3;
            smooth_face_height_2 <= (smooth_face_height_2 * 7 + detected_face_height_2) >> 3;
        end else begin
            smooth_face_x_2 <= detected_face_x_2;
            smooth_face_y_2 <= detected_face_y_2;
            smooth_face_width_2 <= detected_face_width_2;
            smooth_face_height_2 <= detected_face_height_2;
        end

        // 人脸3位置平滑
        if (stable_face_detected_3) begin
            smooth_face_x_3 <= (smooth_face_x_3 * 7 + detected_face_x_3) >> 3;
            smooth_face_y_3 <= (smooth_face_y_3 * 7 + detected_face_y_3) >> 3;
            smooth_face_width_3 <= (smooth_face_width_3 * 7 + detected_face_width_3) >> 3;
            smooth_face_height_3 <= (smooth_face_height_3 * 7 + detected_face_height_3) >> 3;
        end else begin
            smooth_face_x_3 <= detected_face_x_3;
            smooth_face_y_3 <= detected_face_y_3;
            smooth_face_width_3 <= detected_face_width_3;
            smooth_face_height_3 <= detected_face_height_3;
        end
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
                        (current_cr > current_cb + 8'd8);
        
        debug_y_value <= current_y;
        debug_cb_value <= current_cb;
        debug_cr_value <= current_cr;
        debug_skin_detected <= skin_detected;
    end
end

// 7x7形态学滤波 - 行缓存更新
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        skin_line_buffer_0 <= 7'b0;
        skin_line_buffer_1 <= 7'b0;
        skin_line_buffer_2 <= 7'b0;
        skin_line_buffer_3 <= 7'b0;
        skin_line_buffer_4 <= 7'b0;
        skin_line_buffer_5 <= 7'b0;
        skin_line_buffer_6 <= 7'b0;
        skin_window_7x7 <= 49'b0;
    end else if (de_i) begin
        if (x_pos < IMAGE_WIDTH) begin
            // 移位更新行缓存
            skin_line_buffer_6 <= skin_line_buffer_5;
            skin_line_buffer_5 <= skin_line_buffer_4;
            skin_line_buffer_4 <= skin_line_buffer_3;
            skin_line_buffer_3 <= skin_line_buffer_2;
            skin_line_buffer_2 <= skin_line_buffer_1;
            skin_line_buffer_1 <= skin_line_buffer_0;
            
            if (x_pos == 0) begin
                skin_line_buffer_0 <= {6'b0, skin_detected};
            end else begin
                skin_line_buffer_0 <= {skin_line_buffer_0[5:0], skin_detected};
            end
            
            if (x_pos >= 6 && y_pos >= 6) begin
                skin_window_7x7 <= {
                    skin_line_buffer_6[6], skin_line_buffer_6[5], skin_line_buffer_6[4], skin_line_buffer_6[3], skin_line_buffer_6[2], skin_line_buffer_6[1], skin_line_buffer_6[0],
                    skin_line_buffer_5[6], skin_line_buffer_5[5], skin_line_buffer_5[4], skin_line_buffer_5[3], skin_line_buffer_5[2], skin_line_buffer_5[1], skin_line_buffer_5[0],
                    skin_line_buffer_4[6], skin_line_buffer_4[5], skin_line_buffer_4[4], skin_line_buffer_4[3], skin_line_buffer_4[2], skin_line_buffer_4[1], skin_line_buffer_4[0],
                    skin_line_buffer_3[6], skin_line_buffer_3[5], skin_line_buffer_3[4], skin_line_buffer_3[3], skin_line_buffer_3[2], skin_line_buffer_3[1], skin_line_buffer_3[0],
                    skin_line_buffer_2[6], skin_line_buffer_2[5], skin_line_buffer_2[4], skin_line_buffer_2[3], skin_line_buffer_2[2], skin_line_buffer_2[1], skin_line_buffer_2[0],
                    skin_line_buffer_1[6], skin_line_buffer_1[5], skin_line_buffer_1[4], skin_line_buffer_1[3], skin_line_buffer_1[2], skin_line_buffer_1[1], skin_line_buffer_1[0],
                    skin_line_buffer_0[6], skin_line_buffer_0[5], skin_line_buffer_0[4], skin_line_buffer_0[3], skin_line_buffer_0[2], skin_line_buffer_0[1], skin_line_buffer_0[0]
                };
            end
        end
    end
end

// 3x3弱形态学滤波
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        skin_line_buffer_weak_0 <= 3'b0;
        skin_line_buffer_weak_1 <= 3'b0;
        skin_line_buffer_weak_2 <= 3'b0;
        skin_window_3x3 <= 9'b0;
        filtered_skin_weak <= 0;
    end else if (de_i) begin
        if (x_pos < IMAGE_WIDTH) begin
            // 移位更新弱滤波行缓存
            skin_line_buffer_weak_2 <= skin_line_buffer_weak_1;
            skin_line_buffer_weak_1 <= skin_line_buffer_weak_0;
            
            if (x_pos == 0) begin
                skin_line_buffer_weak_0 <= {2'b0, skin_detected};
            end else begin
                skin_line_buffer_weak_0 <= {skin_line_buffer_weak_0[1:0], skin_detected};
            end
            
            if (x_pos >= 2 && y_pos >= 2) begin
                skin_window_3x3 <= {
                    skin_line_buffer_weak_2[2], skin_line_buffer_weak_2[1], skin_line_buffer_weak_2[0],
                    skin_line_buffer_weak_1[2], skin_line_buffer_weak_1[1], skin_line_buffer_weak_1[0],
                    skin_line_buffer_weak_0[2], skin_line_buffer_weak_0[1], skin_line_buffer_weak_0[0]
                };
                
                // 弱滤波：只需要有少量像素即可
                weak_pixel_count = 0;
                for (i = 0; i < 9; i = i + 1) begin
                    if (skin_window_3x3[i]) weak_pixel_count = weak_pixel_count + 1;
                end
                filtered_skin_weak <= (weak_pixel_count >= 1);
            end
        end
    end
end

// 7x7腐蚀操作
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        filtered_skin_enhanced <= 0;
    end else if (de_i) begin
        // 腐蚀操作
        if (x_pos >= 6 && y_pos >= 6) begin
            // 计算7x7窗口中肤色像素的数量
            skin_pixel_count = 0;
            for (i = 0; i < 49; i = i + 1) begin
                if (skin_window_7x7[i]) skin_pixel_count = skin_pixel_count + 1;
            end
            // 使用参数化的腐蚀阈值
            filtered_skin_enhanced <= (skin_pixel_count >= CORROSION_THRESHOLD);
        end else begin
            // 边缘区域不进行滤波
            filtered_skin_enhanced <= 0;
        end
    end
end

// 区域关联函数
function [3:0] find_best_region_match;
    input [10:0] current_min_x, current_max_x, current_min_y, current_max_y;
    input [31:0] current_pixel_count;
    reg [3:0] best_match;
    reg [15:0] best_score, current_score;
    begin
        best_match = 4'd15; // 无效值
        best_score = 0;
        
        // 检查与上一帧区域0的匹配度
        if (prev_region_valid_0) begin
            current_score = calculate_region_similarity(
                current_min_x, current_max_x, current_min_y, current_max_y, current_pixel_count,
                prev_region_min_x_0, prev_region_max_x_0, prev_region_min_y_0, prev_region_max_y_0, prev_region_pixel_count_0
            );
            if (current_score > best_score) begin
                best_score = current_score;
                best_match = 0;
            end
        end
        
        // 检查与上一帧区域1的匹配度
        if (prev_region_valid_1) begin
            current_score = calculate_region_similarity(
                current_min_x, current_max_x, current_min_y, current_max_y, current_pixel_count,
                prev_region_min_x_1, prev_region_max_x_1, prev_region_min_y_1, prev_region_max_y_1, prev_region_pixel_count_1
            );
            if (current_score > best_score) begin
                best_score = current_score;
                best_match = 1;
            end
        end
        
        find_best_region_match = (best_score > 50) ? best_match : 4'd15;
    end
endfunction


reg [10:0] width1, height1, width2, height2;
// 区域相似度计算函数
function [15:0] calculate_region_similarity;
    input [10:0] min_x1, max_x1, min_y1, max_y1;
    input [31:0] count1;
    input [10:0] min_x2, max_x2, min_y2, max_y2;
    input [31:0] count2;
    reg [10:0] center_x1, center_y1, center_x2, center_y2;
    reg [10:0] distance_x, distance_y;
    reg [15:0] position_score, size_score, count_score;
    begin
        // 计算中心点
        center_x1 = (min_x1 + max_x1) >> 1;
        center_y1 = (min_y1 + max_y1) >> 1;
        center_x2 = (min_x2 + max_x2) >> 1;
        center_y2 = (min_y2 + max_y2) >> 1;
        
        // 位置相似度（距离越小分数越高）
        distance_x = (center_x1 > center_x2) ? (center_x1 - center_x2) : (center_x2 - center_x1);
        distance_y = (center_y1 > center_y2) ? (center_y1 - center_y2) : (center_y2 - center_y1);
        position_score = (distance_x < 20 && distance_y < 20) ? 50 : 
                        (distance_x < 40 && distance_y < 40) ? 30 : 10;
        
        // 尺寸相似度
        width1 = max_x1 - min_x1;
        height1 = max_y1 - min_y1;
        width2 = max_x2 - min_x2;
        height2 = max_y2 - min_y2;
        
        if (width1 < (width2 * 3 / 2) && width1 > (width2 * 2 / 3) &&
            height1 < (height2 * 3 / 2) && height1 > (height2 * 2 / 3))
            size_score = 30;
        else
            size_score = 10;
        
        // 像素计数相似度
        if (count1 < (count2 * 4 / 3) && count1 > (count2 * 3 / 4))
            count_score = 20;
        else
            count_score = 5;
        
        calculate_region_similarity = position_score + size_score + count_score;
    end
endfunction

// 面部特征补偿 - 检测眼睛区域
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        face_center_x <= 0;
        face_center_y <= 0;
        eye_region_min_x <= 0;
        eye_region_max_x <= 0;
        eye_region_min_y <= 0;
        eye_region_max_y <= 0;
        in_eye_region <= 0;
        current_face_for_eye <= 0;
    end else if (de_i) begin
        // 选择最近检测到的人脸进行眼睛区域计算
        if (face_detected_0) current_face_for_eye <= 0;
        else if (face_detected_1) current_face_for_eye <= 1;
        else if (face_detected_2) current_face_for_eye <= 2;
        else if (face_detected_3) current_face_for_eye <= 3;
        
        // 根据选择的人脸计算眼睛区域
        case(current_face_for_eye)
            0: begin
                if (face_detected_0) begin
                    face_center_x <= detected_face_x_0 + (detected_face_width_0 >> 1);
                    face_center_y <= detected_face_y_0 + (detected_face_height_0 >> 1);
                    
                    // 眼睛通常位于面部上半部分
                    eye_region_min_x <= detected_face_x_0 + (detected_face_width_0 >> 3);
                    eye_region_max_x <= detected_face_x_0 + (detected_face_width_0 * 7) >> 3;
                    eye_region_min_y <= detected_face_y_0 + (detected_face_height_0 >> 4);
                    eye_region_max_y <= detected_face_y_0 + (detected_face_height_0 * 3) >> 2;
                    
                    in_eye_region <= (x_pos >= eye_region_min_x) && (x_pos <= eye_region_max_x) &&
                                    (y_pos >= eye_region_min_y) && (y_pos <= eye_region_max_y);
                end else begin
                    in_eye_region <= 0;
                end
            end
            1: begin
                if (face_detected_1) begin
                    face_center_x <= detected_face_x_1 + (detected_face_width_1 >> 1);
                    face_center_y <= detected_face_y_1 + (detected_face_height_1 >> 1);
                    
                    eye_region_min_x <= detected_face_x_1 + (detected_face_width_1 >> 3);
                    eye_region_max_x <= detected_face_x_1 + (detected_face_width_1 * 7) >> 3;
                    eye_region_min_y <= detected_face_y_1 + (detected_face_height_1 >> 4);
                    eye_region_max_y <= detected_face_y_1 + (detected_face_height_1 * 3) >> 2;
                    
                    in_eye_region <= (x_pos >= eye_region_min_x) && (x_pos <= eye_region_max_x) &&
                                    (y_pos >= eye_region_min_y) && (y_pos <= eye_region_max_y);
                end else begin
                    in_eye_region <= 0;
                end
            end
            2: begin
                if (face_detected_2) begin
                    face_center_x <= detected_face_x_2 + (detected_face_width_2 >> 1);
                    face_center_y <= detected_face_y_2 + (detected_face_height_2 >> 1);
                    
                    eye_region_min_x <= detected_face_x_2 + (detected_face_width_2 >> 3);
                    eye_region_max_x <= detected_face_x_2 + (detected_face_width_2 * 7) >> 3;
                    eye_region_min_y <= detected_face_y_2 + (detected_face_height_2 >> 4);
                    eye_region_max_y <= detected_face_y_2 + (detected_face_height_2 * 3) >> 2;
                    
                    in_eye_region <= (x_pos >= eye_region_min_x) && (x_pos <= eye_region_max_x) &&
                                    (y_pos >= eye_region_min_y) && (y_pos <= eye_region_max_y);
                end else begin
                    in_eye_region <= 0;
                end
            end
            3: begin
                if (face_detected_3) begin
                    face_center_x <= detected_face_x_3 + (detected_face_width_3 >> 1);
                    face_center_y <= detected_face_y_3 + (detected_face_height_3 >> 1);
                    
                    eye_region_min_x <= detected_face_x_3 + (detected_face_width_3 >> 3);
                    eye_region_max_x <= detected_face_x_3 + (detected_face_width_3 * 7) >> 3;
                    eye_region_min_y <= detected_face_y_3 + (detected_face_height_3 >> 4);
                    eye_region_max_y <= detected_face_y_3 + (detected_face_height_3 * 3) >> 2;
                    
                    in_eye_region <= (x_pos >= eye_region_min_x) && (x_pos <= eye_region_max_x) &&
                                    (y_pos >= eye_region_min_y) && (y_pos <= eye_region_max_y);
                end else begin
                    in_eye_region <= 0;
                end
            end
            default: in_eye_region <= 0;
        endcase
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
reg is_new_face_0;
reg is_new_face_1;
reg is_new_face_2;
reg is_new_face_3;
// 改进的多人脸检测逻辑（集成增强的人脸ID跟踪和ID保护机制）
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
        
        // LBP眼部检测初始化
        region_eye_count_0 <= 0; region_eye_count_1 <= 0; region_eye_count_2 <= 0; region_eye_count_3 <= 0;
        region_has_eyes_0 <= 0; region_has_eyes_1 <= 0; region_has_eyes_2 <= 0; region_has_eyes_3 <= 0;
        lbp_eye_density_0 <= 0; lbp_eye_density_1 <= 0; lbp_eye_density_2 <= 0; lbp_eye_density_3 <= 0;
        
        // Sobel边缘检测初始化
        region_edge_count_0 <= 0; region_edge_count_1 <= 0; region_edge_count_2 <= 0; region_edge_count_3 <= 0;
        sobel_edge_density_0 <= 0; sobel_edge_density_1 <= 0; sobel_edge_density_2 <= 0; sobel_edge_density_3 <= 0;
        region_has_edges_0 <= 0; region_has_edges_1 <= 0; region_has_edges_2 <= 0; region_has_edges_3 <= 0;
        
        aspect_ratio_0 <= 0; aspect_ratio_1 <= 0; aspect_ratio_2 <= 0; aspect_ratio_3 <= 0;
        
        face_count <= 0;
        current_region_index <= 0;
        merge_flag <= 0;
        merge_region_a <= 0;
        merge_region_b <= 0;
        
        debug_face_count <= 0;
        debug_face0_x <= 0; debug_face0_y <= 0; debug_face0_width <= 0; debug_face0_height <= 0;
        debug_face1_x <= 0; debug_face1_y <= 0; debug_face1_width <= 0; debug_face1_height <= 0;
        debug_eye_count_0 <= 0; debug_eye_count_1 <= 0;
        debug_edge_count_0 <= 0; debug_edge_count_1 <= 0;

        face_id_0 <= 0; face_id_1 <= 1; face_id_2 <= 2; face_id_3 <= 3;
        next_face_id <= 4;

        // 初始化ID占用状态
        id_occupied <= 8'b00001111; // 初始4个ID被占用

        id_confirm_counter_0 <= 0; id_confirm_counter_1 <= 0;
        id_confirm_counter_2 <= 0; id_confirm_counter_3 <= 0;
        id_stability_counter_0 <= 0; id_stability_counter_1 <= 0;
        id_stability_counter_2 <= 0; id_stability_counter_3 <= 0;
        
        // 初始化ID管理相关
        id_locked_0 <= 0; id_locked_1 <= 0; id_locked_2 <= 0; id_locked_3 <= 0;
        // 注意：id_protection_counter_x 已经在上面初始化了，这里不再重复初始化
        new_face_candidate_0 <= 4'd15; new_face_candidate_1 <= 4'd15;
        new_face_candidate_2 <= 4'd15; new_face_candidate_3 <= 4'd15;

        // 初始化保护请求信号
        set_protection_0 <= 0; set_protection_1 <= 0;
        set_protection_2 <= 0; set_protection_3 <= 0;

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
                
                // 检查肤色区域是否满足人脸条件（包含LBP眼部验证、Sobel边缘验证和增强的人脸ID跟踪）
                face_count <= 0;
                
                // 区域0 - 包含LBP眼部验证、Sobel边缘验证和增强的人脸ID跟踪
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
                    
                    // 计算眼部密度
                    if (region_pixel_count_0 > 0) begin
                        lbp_eye_density_0 <= (region_eye_count_0 * 100) / region_pixel_count_0;
                    end else begin
                        lbp_eye_density_0 <= 0;
                    end
                    region_has_eyes_0 <= (region_eye_count_0 >= EYE_MIN_PIXELS) && 
                                         (lbp_eye_density_0 >= EYE_DENSITY_THRESHOLD);
                    
                    // 计算边缘密度
                    if (region_pixel_count_0 > 0) begin
                        sobel_edge_density_0 <= (region_edge_count_0 * 100) / region_pixel_count_0;
                    end else begin
                        sobel_edge_density_0 <= 0;
                    end
                    region_has_edges_0 <= (region_edge_count_0 >= SOBEL_FACE_EDGE_THRESHOLD) && 
                                         (sobel_edge_density_0 >= SOBEL_EDGE_DENSITY_THRESHOLD);
                    
                    if (detected_face_width_0 >= MIN_FACE_WIDTH && 
                        detected_face_width_0 <= MAX_FACE_WIDTH &&
                        detected_face_height_0 >= MIN_FACE_HEIGHT && 
                        detected_face_height_0 <= MAX_FACE_HEIGHT &&
                        aspect_ratio_0 >= 8'd6 && aspect_ratio_0 <= 8'd16 &&
                        region_has_eyes_0 &&
                        region_has_edges_0) begin  // 新增Sobel边缘条件
                        
                        // 判断是否是新人脸
                        is_new_face_0 = !stable_face_detected_0 && (id_stability_counter_0 < 4'd5);
                        
                        // 增强的人脸ID跟踪：为检测到的人脸分配或匹配ID
                        if (!stable_face_detected_0) begin
                            // 新检测到的人脸，尝试匹配已有ID
                            face_id_0 <= find_best_face_match_protected(
                                detected_face_x_0, detected_face_y_0, 
                                detected_face_width_0, detected_face_height_0, 0,
                                is_new_face_0
                            );
                            temp_id_0 = get_available_id(0);
                            if (temp_id_0 != 4'd15) begin
                                face_id_0 <= temp_id_0;
                                id_occupied[temp_id_0] <= 1'b1; // 在函数外部标记ID为占用
                                id_stability_counter_0 <= 0;
                                // 设置保护请求中间信号
                                set_protection_0 <= 1;
                            end else begin
                                // 匹配成功，增加稳定性计数器
                                if (id_stability_counter_0 < 4'd15)
                                    id_stability_counter_0 <= id_stability_counter_0 + 1;
                            end
                        end else begin
                            // 稳定的人脸，保持ID不变
                            if (id_stability_counter_0 < 4'd15)
                                id_stability_counter_0 <= id_stability_counter_0 + 1;
                        end
                        
                        face_detected_0 <= 1;
                        face_count <= face_count + 1;
                    end else begin
                        face_detected_0 <= 0;
                        // 如果不满足条件，减少稳定性计数器
                        if (id_stability_counter_0 > 0)
                            id_stability_counter_0 <= id_stability_counter_0 - 1;
                    end
                end else begin
                    face_detected_0 <= 0;
                    if (id_stability_counter_0 > 0)
                        id_stability_counter_0 <= id_stability_counter_0 - 1;
                        
                    // 如果人脸消失且保护期结束，释放ID
                    if (!stable_face_detected_0 && id_protection_counter_0 == 0 && face_id_0 < 8) begin
                        release_id(face_id_0);
                        face_id_0 <= 4'd15;
                    end
                end
                
                // 在帧结束时更新
                if (stable_face_detected_0) begin
                    output_lag_counter_0 <= 4'd5;
                end else if (output_lag_counter_0 > 0) begin
                    output_lag_counter_0 <= output_lag_counter_0 - 1;
                end
                
                // 区域1 - 包含LBP眼部验证、Sobel边缘验证和增强的人脸ID跟踪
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
                    
                    // 计算眼部密度
                    if (region_pixel_count_1 > 0) begin
                        lbp_eye_density_1 <= (region_eye_count_1 * 100) / region_pixel_count_1;
                    end else begin
                        lbp_eye_density_1 <= 0;
                    end
                    region_has_eyes_1 <= (region_eye_count_1 >= EYE_MIN_PIXELS) && 
                                         (lbp_eye_density_1 >= EYE_DENSITY_THRESHOLD);
                    
                    // 计算边缘密度
                    if (region_pixel_count_1 > 0) begin
                        sobel_edge_density_1 <= (region_edge_count_1 * 100) / region_pixel_count_1;
                    end else begin
                        sobel_edge_density_1 <= 0;
                    end
                    region_has_edges_1 <= (region_edge_count_1 >= SOBEL_FACE_EDGE_THRESHOLD) && 
                                         (sobel_edge_density_1 >= SOBEL_EDGE_DENSITY_THRESHOLD);
                    
                    if (detected_face_width_1 >= MIN_FACE_WIDTH && 
                        detected_face_width_1 <= MAX_FACE_WIDTH &&
                        detected_face_height_1 >= MIN_FACE_HEIGHT && 
                        detected_face_height_1 <= MAX_FACE_HEIGHT &&
                        aspect_ratio_1 >= 8'd6 && aspect_ratio_1 <= 8'd16 &&
                        region_has_eyes_1 &&
                        region_has_edges_1) begin  // 新增Sobel边缘条件
                        
                        // 判断是否是新人脸
                        is_new_face_1 = !stable_face_detected_1 && (id_stability_counter_1 < 4'd5);
                        
                        // 增强的人脸ID跟踪
                        if (!stable_face_detected_1) begin
                            face_id_1 <= find_best_face_match_protected(
                                detected_face_x_1, detected_face_y_1, 
                                detected_face_width_1, detected_face_height_1, 1,
                                is_new_face_1
                            );
                            temp_id_1 = get_available_id(0);
                            if (temp_id_1 != 4'd15) begin
                                face_id_1 <= temp_id_1;
                                id_occupied[temp_id_1] <= 1'b1;
                                id_stability_counter_1 <= 0;
                                set_protection_1 <= 1;
                            end else begin
                                if (id_stability_counter_1 < 4'd15)
                                    id_stability_counter_1 <= id_stability_counter_1 + 1;
                            end
                        end else begin
                            if (id_stability_counter_1 < 4'd15)
                                id_stability_counter_1 <= id_stability_counter_1 + 1;
                        end
                        
                        face_detected_1 <= 1;
                        face_count <= face_count + 1;
                    end else begin
                        face_detected_1 <= 0;
                        if (id_stability_counter_1 > 0)
                            id_stability_counter_1 <= id_stability_counter_1 - 1;
                    end
                end else begin
                    face_detected_1 <= 0;
                    if (id_stability_counter_1 > 0)
                        id_stability_counter_1 <= id_stability_counter_1 - 1;
                        
                    if (!stable_face_detected_1 && id_protection_counter_1 == 0 && face_id_1 < 8) begin
                        release_id(face_id_1);
                        face_id_1 <= 4'd15;
                    end
                end
                
                // 在帧结束时更新
                if (stable_face_detected_1) begin
                    output_lag_counter_1 <= 4'd5;
                end else if (output_lag_counter_1 > 0) begin
                    output_lag_counter_1 <= output_lag_counter_1 - 1;
                end
                
                // 区域2 - 包含LBP眼部验证、Sobel边缘验证和增强的人脸ID跟踪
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
                    // 计算眼部密度
                    if (region_pixel_count_2 > 0) begin
                        lbp_eye_density_2 <= (region_eye_count_2 * 100) / region_pixel_count_2;
                    end else begin
                        lbp_eye_density_2 <= 0;
                    end
                    region_has_eyes_2 <= (region_eye_count_2 >= EYE_MIN_PIXELS) && 
                                         (lbp_eye_density_2 >= EYE_DENSITY_THRESHOLD);
                    
                    // 计算边缘密度
                    if (region_pixel_count_2 > 0) begin
                        sobel_edge_density_2 <= (region_edge_count_2 * 100) / region_pixel_count_2;
                    end else begin
                        sobel_edge_density_2 <= 0;
                    end
                    region_has_edges_2 <= (region_edge_count_2 >= SOBEL_FACE_EDGE_THRESHOLD) && 
                                         (sobel_edge_density_2 >= SOBEL_EDGE_DENSITY_THRESHOLD);
                    
                    if (detected_face_width_2 >= MIN_FACE_WIDTH && 
                        detected_face_width_2 <= MAX_FACE_WIDTH &&
                        detected_face_height_2 >= MIN_FACE_HEIGHT && 
                        detected_face_height_2 <= MAX_FACE_HEIGHT &&
                        aspect_ratio_2 >= 8'd6 && aspect_ratio_2 <= 8'd16 &&
                        region_has_eyes_2 &&
                        region_has_edges_2) begin  // 新增Sobel边缘条件
                        
                        // 判断是否是新人脸
                        is_new_face_2 = !stable_face_detected_2 && (id_stability_counter_2 < 4'd5);
                        
                        // 增强的人脸ID跟踪
                        if (!stable_face_detected_2) begin
                            face_id_2 <= find_best_face_match_protected(
                                detected_face_x_2, detected_face_y_2, 
                                detected_face_width_2, detected_face_height_2, 2,
                                is_new_face_2
                            );
                            temp_id_2 = get_available_id(0);
                            if (temp_id_2 != 4'd15) begin
                                face_id_2 <= temp_id_2;
                                id_occupied[temp_id_2] <= 1'b1;
                                id_stability_counter_2 <= 0;
                                set_protection_2 <= 1;
                            end else begin
                                if (id_stability_counter_2 < 4'd15)
                                    id_stability_counter_2 <= id_stability_counter_2 + 1;
                            end
                        end else begin
                            if (id_stability_counter_2 < 4'd15)
                                id_stability_counter_2 <= id_stability_counter_2 + 1;
                        end
                        
                        face_detected_2 <= 1;
                        face_count <= face_count + 1;
                    end else begin
                        face_detected_2 <= 0;
                        if (id_stability_counter_2 > 0)
                            id_stability_counter_2 <= id_stability_counter_2 - 1;
                    end
                end else begin
                    face_detected_2 <= 0;
                    if (id_stability_counter_2 > 0)
                        id_stability_counter_2 <= id_stability_counter_2 - 1;
                        
                    if (!stable_face_detected_2 && id_protection_counter_2 == 0 && face_id_2 < 8) begin
                        release_id(face_id_2);
                        face_id_2 <= 4'd15;
                    end
                end
                
                // 在帧结束时更新
                if (stable_face_detected_2) begin
                    output_lag_counter_2 <= 4'd5;
                end else if (output_lag_counter_2 > 0) begin
                    output_lag_counter_2 <= output_lag_counter_2 - 1;
                end
                
                // 区域3 - 包含LBP眼部验证、Sobel边缘验证和增强的人脸ID跟踪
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
                    
                    // 计算眼部密度
                    if (region_pixel_count_3 > 0) begin
                        lbp_eye_density_3 <= (region_eye_count_3 * 100) / region_pixel_count_3;
                    end else begin
                        lbp_eye_density_3 <= 0;
                    end
                    region_has_eyes_3 <= (region_eye_count_3 >= EYE_MIN_PIXELS) && 
                                         (lbp_eye_density_3 >= EYE_DENSITY_THRESHOLD);
                    
                    // 计算边缘密度
                    if (region_pixel_count_3 > 0) begin
                        sobel_edge_density_3 <= (region_edge_count_3 * 100) / region_pixel_count_3;
                    end else begin
                        sobel_edge_density_3 <= 0;
                    end
                    region_has_edges_3 <= (region_edge_count_3 >= SOBEL_FACE_EDGE_THRESHOLD) && 
                                         (sobel_edge_density_3 >= SOBEL_EDGE_DENSITY_THRESHOLD);
                    
                    if (detected_face_width_3 >= MIN_FACE_WIDTH && 
                        detected_face_width_3 <= MAX_FACE_WIDTH &&
                        detected_face_height_3 >= MIN_FACE_HEIGHT && 
                        detected_face_height_3 <= MAX_FACE_HEIGHT &&
                        aspect_ratio_3 >= 8'd6 && aspect_ratio_3 <= 8'd16 &&
                        region_has_eyes_3 &&
                        region_has_edges_3) begin  // 新增Sobel边缘条件
                        
                        // 判断是否是新人脸
                        is_new_face_3 = !stable_face_detected_3 && (id_stability_counter_3 < 4'd5);
                        
                        // 增强的人脸ID跟踪
                        if (!stable_face_detected_3) begin
                            face_id_3 <= find_best_face_match_protected(
                                detected_face_x_3, detected_face_y_3, 
                                detected_face_width_3, detected_face_height_3, 3,
                                is_new_face_3
                            );
                            temp_id_3 = get_available_id(0);
                            if (temp_id_3 != 4'd15) begin
                                face_id_3 <= temp_id_3;
                                id_occupied[temp_id_3] <= 1'b1;
                                id_stability_counter_3 <= 0;
                                set_protection_3 <= 1;
                            end else begin
                                if (id_stability_counter_3 < 4'd15)
                                    id_stability_counter_3 <= id_stability_counter_3 + 1;
                            end
                        end else begin
                            if (id_stability_counter_3 < 4'd15)
                                id_stability_counter_3 <= id_stability_counter_3 + 1;
                        end
                        
                        face_detected_3 <= 1;
                        face_count <= face_count + 1;
                    end else begin
                        face_detected_3 <= 0;
                        if (id_stability_counter_3 > 0)
                            id_stability_counter_3 <= id_stability_counter_3 - 1;
                    end
                end else begin
                    face_detected_3 <= 0;
                    if (id_stability_counter_3 > 0)
                        id_stability_counter_3 <= id_stability_counter_3 - 1;
                        
                    if (!stable_face_detected_3 && id_protection_counter_3 == 0 && face_id_3 < 8) begin
                        release_id(face_id_3);
                        face_id_3 <= 4'd15;
                    end
                end
                
                // 在帧结束时更新
                if (stable_face_detected_3) begin
                    output_lag_counter_3 <= 4'd5;
                end else if (output_lag_counter_3 > 0) begin
                    output_lag_counter_3 <= output_lag_counter_3 - 1;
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
                debug_eye_count_0 <= region_eye_count_0;
                debug_eye_count_1 <= region_eye_count_1;
                debug_edge_count_0 <= region_edge_count_0;
                debug_edge_count_1 <= region_edge_count_1;
                
                // 重置当前帧统计
                region_min_x_0 <= IMAGE_WIDTH; region_min_x_1 <= IMAGE_WIDTH; region_min_x_2 <= IMAGE_WIDTH; region_min_x_3 <= IMAGE_WIDTH;
                region_max_x_0 <= 0; region_max_x_1 <= 0; region_max_x_2 <= 0; region_max_x_3 <= 0;
                region_min_y_0 <= IMAGE_HEIGHT; region_min_y_1 <= IMAGE_HEIGHT; region_min_y_2 <= IMAGE_HEIGHT; region_min_y_3 <= IMAGE_HEIGHT;
                region_max_y_0 <= 0; region_max_y_1 <= 0; region_max_y_2 <= 0; region_max_y_3 <= 0;
                region_pixel_count_0 <= 0; region_pixel_count_1 <= 0; region_pixel_count_2 <= 0; region_pixel_count_3 <= 0;
                region_valid_0 <= 0; region_valid_1 <= 0; region_valid_2 <= 0; region_valid_3 <= 0;
                
                // 重置LBP眼部统计
                region_eye_count_0 <= 0; region_eye_count_1 <= 0; region_eye_count_2 <= 0; region_eye_count_3 <= 0;
                
                // 重置Sobel边缘统计
                region_edge_count_0 <= 0; region_edge_count_1 <= 0; region_edge_count_2 <= 0; region_edge_count_3 <= 0;
                
                current_region_index <= 0;
            end
        end
        
        // 处理当前像素 - 使用多尺度检测信号（集成LBP眼部统计和Sobel边缘统计）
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
                            // 统计眼部模式
                            if (lbp_eye_detected) region_eye_count_0 <= region_eye_count_0 + 1;
                            // 统计边缘模式
                            if (sobel_edge_detected) region_edge_count_0 <= region_edge_count_0 + 1;
                        end
                        1: begin
                            if (x_pos < region_min_x_1) region_min_x_1 <= x_pos;
                            if (x_pos > region_max_x_1) region_max_x_1 <= x_pos;
                            if (y_pos < region_min_y_1) region_min_y_1 <= y_pos;
                            if (y_pos > region_max_y_1) region_max_y_1 <= y_pos;
                            region_pixel_count_1 <= region_pixel_count_1 + 1;
                            // 统计眼部模式
                            if (lbp_eye_detected) region_eye_count_1 <= region_eye_count_1 + 1;
                            // 统计边缘模式
                            if (sobel_edge_detected) region_edge_count_1 <= region_edge_count_1 + 1;
                        end
                        2: begin
                            if (x_pos < region_min_x_2) region_min_x_2 <= x_pos;
                            if (x_pos > region_max_x_2) region_max_x_2 <= x_pos;
                            if (y_pos < region_min_y_2) region_min_y_2 <= y_pos;
                            if (y_pos > region_max_y_2) region_max_y_2 <= y_pos;
                            region_pixel_count_2 <= region_pixel_count_2 + 1;
                            // 统计眼部模式
                            if (lbp_eye_detected) region_eye_count_2 <= region_eye_count_2 + 1;
                            // 统计边缘模式
                            if (sobel_edge_detected) region_edge_count_2 <= region_edge_count_2 + 1;
                        end
                        3: begin
                            if (x_pos < region_min_x_3) region_min_x_3 <= x_pos;
                            if (x_pos > region_max_x_3) region_max_x_3 <= x_pos;
                            if (y_pos < region_min_y_3) region_min_y_3 <= y_pos;
                            if (y_pos > region_max_y_3) region_max_y_3 <= y_pos;
                            region_pixel_count_3 <= region_pixel_count_3 + 1;
                            // 统计眼部模式
                            if (lbp_eye_detected) region_eye_count_3 <= region_eye_count_3 + 1;
                            // 统计边缘模式
                            if (sobel_edge_detected) region_edge_count_3 <= region_edge_count_3 + 1;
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
                            // 初始化眼部统计
                            region_eye_count_0 <= lbp_eye_detected ? 1 : 0;
                            // 初始化边缘统计
                            region_edge_count_0 <= sobel_edge_detected ? 1 : 0;
                        end
                        1: begin
                            region_min_x_1 <= x_pos;
                            region_max_x_1 <= x_pos;
                            region_min_y_1 <= y_pos;
                            region_max_y_1 <= y_pos;
                            region_pixel_count_1 <= 1;
                            region_valid_1 <= 1;
                            // 初始化眼部统计
                            region_eye_count_1 <= lbp_eye_detected ? 1 : 0;
                            // 初始化边缘统计
                            region_edge_count_1 <= sobel_edge_detected ? 1 : 0;
                        end
                        2: begin
                            region_min_x_2 <= x_pos;
                            region_max_x_2 <= x_pos;
                            region_min_y_2 <= y_pos;
                            region_max_y_2 <= y_pos;
                            region_pixel_count_2 <= 1;
                            region_valid_2 <= 1;
                            // 初始化眼部统计
                            region_eye_count_2 <= lbp_eye_detected ? 1 : 0;
                            // 初始化边缘统计
                            region_edge_count_2 <= sobel_edge_detected ? 1 : 0;
                        end
                        3: begin
                            region_min_x_3 <= x_pos;
                            region_max_x_3 <= x_pos;
                            region_min_y_3 <= y_pos;
                            region_max_y_3 <= y_pos;
                            region_pixel_count_3 <= 1;
                            region_valid_3 <= 1;
                            // 初始化眼部统计
                            region_eye_count_3 <= lbp_eye_detected ? 1 : 0;
                            // 初始化边缘统计
                            region_edge_count_3 <= sobel_edge_detected ? 1 : 0;
                        end
                    endcase
                    current_region_index <= current_region_index + 1;
                end
            end
        end
    end
end

// 多人脸矩形边框绘制逻辑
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
            
        // 在边框绘制逻辑中，使用平滑后的位置
        // 人脸0矩形边框
        if (stable_face_detected_0) begin
            if ((x_pos >= smooth_face_x_0 && x_pos < smooth_face_x_0 + 5) && 
                (y_pos >= smooth_face_y_0 && y_pos < smooth_face_y_0 + smooth_face_height_0)) begin
                on_face_border_0 <= 1;
            end
            else if ((x_pos >= smooth_face_x_0 + smooth_face_width_0 - 5 && x_pos < smooth_face_x_0 + smooth_face_width_0) && 
                    (y_pos >= smooth_face_y_0 && y_pos < smooth_face_y_0 + smooth_face_height_0)) begin
                on_face_border_0 <= 1;
            end
            else if ((y_pos >= smooth_face_y_0 && y_pos < smooth_face_y_0 + 5) && 
                    (x_pos >= smooth_face_x_0 && x_pos < smooth_face_x_0 + smooth_face_width_0)) begin
                on_face_border_0 <= 1;
            end
            else if ((y_pos >= smooth_face_y_0 + smooth_face_height_0 - 5 && y_pos < smooth_face_y_0 + smooth_face_height_0) && 
                    (x_pos >= smooth_face_x_0 && x_pos < smooth_face_x_0 + smooth_face_width_0)) begin
                on_face_border_0 <= 1;
            end
        end
        
        // 人脸1矩形边框
        if (stable_face_detected_1) begin
            if ((x_pos >= smooth_face_x_1 && x_pos < smooth_face_x_1 + 5) && 
                (y_pos >= smooth_face_y_1 && y_pos < smooth_face_y_1 + smooth_face_height_1)) begin
                on_face_border_1 <= 1;
            end
            else if ((x_pos >= smooth_face_x_1 + smooth_face_width_1 - 5 && x_pos < smooth_face_x_1 + smooth_face_width_1) && 
                     (y_pos >= smooth_face_y_1 && y_pos < smooth_face_y_1 + smooth_face_height_1)) begin
                on_face_border_1 <= 1;
            end
            else if ((y_pos >= smooth_face_y_1 && y_pos < smooth_face_y_1 + 5) && 
                     (x_pos >= smooth_face_x_1 && x_pos < smooth_face_x_1 + smooth_face_width_1)) begin
                on_face_border_1 <= 1;
            end
            else if ((y_pos >= smooth_face_y_1 + smooth_face_height_1 - 5 && y_pos < smooth_face_y_1 + smooth_face_height_1) && 
                     (x_pos >= smooth_face_x_1 && x_pos < smooth_face_x_1 + smooth_face_width_1)) begin
                on_face_border_1 <= 1;
            end
        end
        
        // 人脸2矩形边框
        if (stable_face_detected_2) begin
            if ((x_pos >= smooth_face_x_2 && x_pos < smooth_face_x_2 + 5) && 
                (y_pos >= smooth_face_y_2 && y_pos < smooth_face_y_2 + smooth_face_height_2)) begin
                on_face_border_2 <= 1;
            end
            else if ((x_pos >= smooth_face_x_2 + smooth_face_width_2 - 5 && x_pos < smooth_face_x_2 + smooth_face_width_2) && 
                     (y_pos >= smooth_face_y_2 && y_pos < smooth_face_y_2 + smooth_face_height_2)) begin
                on_face_border_2 <= 1;
            end
            else if ((y_pos >= smooth_face_y_2 && y_pos < smooth_face_y_2 + 5) && 
                     (x_pos >= smooth_face_x_2 && x_pos < smooth_face_x_2 + smooth_face_width_2)) begin
                on_face_border_2 <= 1;
            end
            else if ((y_pos >= smooth_face_y_2 + smooth_face_height_2 - 5 && y_pos < smooth_face_y_2 + smooth_face_height_2) && 
                     (x_pos >= smooth_face_x_2 && x_pos < smooth_face_x_2 + smooth_face_width_2)) begin
                on_face_border_2 <= 1;
            end
        end
        
        // 人脸3矩形边框
        if (stable_face_detected_3) begin
            if ((x_pos >= smooth_face_x_3 && x_pos < smooth_face_x_3 + 5) && 
                (y_pos >= smooth_face_y_3 && y_pos < smooth_face_y_3 + smooth_face_height_3)) begin
                on_face_border_3 <= 1;
            end
            else if ((x_pos >= smooth_face_x_3 + smooth_face_width_3 - 5 && x_pos < smooth_face_x_3 + smooth_face_width_3) && 
                     (y_pos >= smooth_face_y_3 && y_pos < smooth_face_y_3 + smooth_face_height_3)) begin
                on_face_border_3 <= 1;
            end
            else if ((y_pos >= smooth_face_y_3 && y_pos < smooth_face_y_3 + 5) && 
                     (x_pos >= smooth_face_x_3 && x_pos < smooth_face_x_3 + smooth_face_width_3)) begin
                on_face_border_3 <= 1;
            end
            else if ((y_pos >= smooth_face_y_3 + smooth_face_height_3 - 5 && y_pos < smooth_face_y_3 + smooth_face_height_3) && 
                     (x_pos >= smooth_face_x_3 && x_pos < smooth_face_x_3 + smooth_face_width_3)) begin
                on_face_border_3 <= 1;
            end
        end
    end
end

// 输出逻辑 - 根据人脸ID使用不同颜色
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
                // 模式0: 原始图像 + 肤色区域 + 多人脸矩形框（按ID分配颜色）
                3'd0: begin
                    if (test_mode_i) begin
                        if (on_test_border)
                            data_o <= 24'hFF0000;
                        else if (in_test_region)
                            data_o <= 24'h00FF00;
                    end else begin
                        // 根据人脸ID绘制不同颜色的边框
                        if (on_face_border_0) 
                            data_o <= get_face_color(face_id_0);
                        else if (on_face_border_1)
                            data_o <= get_face_color(face_id_1);
                        else if (on_face_border_2)
                            data_o <= get_face_color(face_id_2);
                        else if (on_face_border_3)
                            data_o <= get_face_color(face_id_3);
                    end
                end
                
                // 模式1: 纯二值图像 + 多人脸矩形框
                3'd1: begin
                        if (test_mode_i) 
                            data_o <= in_test_region ? 24'hFFFFFF : 24'h000000;
                        else begin
                            if (filtered_skin_enhanced) begin
                                // 检查当前像素是否在某个稳定检测的人脸区域内
                                if ((stable_face_detected_0 && x_pos >= smooth_face_x_0 && x_pos <= smooth_face_x_0 + smooth_face_width_0 && 
                                    y_pos >= smooth_face_y_0 && y_pos <= smooth_face_y_0 + smooth_face_height_0) ||
                                    (stable_face_detected_1 && x_pos >= smooth_face_x_1 && x_pos <= smooth_face_x_1 + smooth_face_width_1 && 
                                    y_pos >= smooth_face_y_1 && y_pos <= smooth_face_y_1 + smooth_face_height_1) ||
                                     (stable_face_detected_2 && x_pos >= smooth_face_x_2 && x_pos <= smooth_face_x_2 + smooth_face_width_2 &&
                                     y_pos >= smooth_face_y_2 && y_pos <= smooth_face_y_2 + smooth_face_height_2) ||
                                     (stable_face_detected_3 && x_pos >= smooth_face_x_3 && x_pos <= smooth_face_x_3 + smooth_face_width_3 && 
                                     y_pos >= smooth_face_y_3 && y_pos <= smooth_face_y_3 + smooth_face_height_3)) begin
                                    data_o <= 24'hFFFFFF;
                                end else begin
                                    data_o <= 24'h000000;
                                end
                            end else begin
                                data_o <= 24'h000000;
                            end
                            
                            // 显示稳定人脸的矩形边框
                            if (on_face_border_0 | on_face_border_1 | on_face_border_2 | on_face_border_3)
                                data_o <= 24'hFF0000;
                        // 可选：显示LBP眼部检测点（用于调试）
                        if (lbp_eye_detected && debug_mode_i == 3'd1)
                            data_o <= 24'h0000FF;
                        end
                    end
                
                // 模式2: 滤波后二值图像 + LBP眼部验证 + Sobel边缘验证 + 多人脸矩形框
                3'd2: begin
                    if (test_mode_i) 
                        data_o <= in_test_region ? 24'hFFFFFF : 24'h000000;
                    else begin
                        if (filtered_skin_enhanced) begin
                                if ((stable_face_detected_0 && x_pos >= smooth_face_x_0 && x_pos <= smooth_face_x_0 + smooth_face_width_0 && 
                                    y_pos >= smooth_face_y_0 && y_pos <= smooth_face_y_0 + smooth_face_height_0) ||
                                    (stable_face_detected_1 && x_pos >= smooth_face_x_1 && x_pos <= smooth_face_x_1 + smooth_face_width_1 && 
                                    y_pos >= smooth_face_y_1 && y_pos <= smooth_face_y_1 + smooth_face_height_1) ||
                                     (stable_face_detected_2 && x_pos >= smooth_face_x_2 && x_pos <= smooth_face_x_2 + smooth_face_width_2 &&
                                     y_pos >= smooth_face_y_2 && y_pos <= smooth_face_y_2 + smooth_face_height_2) ||
                                     (stable_face_detected_3 && x_pos >= smooth_face_x_3 && x_pos <= smooth_face_x_3 + smooth_face_width_3 && 
                                     y_pos >= smooth_face_y_3 && y_pos <= smooth_face_y_3 + smooth_face_height_3)) begin
                                    data_o <= 24'hFFFFFF;
                            end else begin
                                data_o <= 24'h000000;
                            end
                        end else begin
                            data_o <= 24'h000000;
                        end
                        
                        // 显示人脸矩形边框（只有通过眼部验证和边缘验证的人脸）
                    if (on_face_border_0) 
                        data_o <= get_face_color(face_id_0);
                    else if (on_face_border_1)
                        data_o <= get_face_color(face_id_1);
                    else if (on_face_border_2)
                        data_o <= get_face_color(face_id_2);
                    else if (on_face_border_3)
                        data_o <= get_face_color(face_id_3);
                            
                        // 可选：显示LBP眼部检测点和Sobel边缘点（用于调试）
                        if (lbp_eye_detected && debug_mode_i == 3'd2)
                            data_o <= 24'h0000FF;
                        if (sobel_edge_detected && debug_mode_i == 3'd2)
                            data_o <= 24'h00FF00;
                    end
                end
                
                // 模式3: 原始图像 + 多人脸矩形框
                3'd3: begin
                    // 绘制所有人脸矩形边框
                    if (on_face_border_0) data_o <= get_face_color(face_id_0);
                    else if (on_face_border_1) data_o <= get_face_color(face_id_1);
                    else if (on_face_border_2) data_o <= get_face_color(face_id_2);
                    else if (on_face_border_3) data_o <= get_face_color(face_id_3);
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
                
                // 模式6: 弱滤波结果显示 + LBP眼部显示
                3'd6: begin
                    if (test_mode_i) 
                        data_o <= in_test_region ? 24'hFFFFFF : 24'h000000;
                    else begin
                        data_o <= filtered_skin_weak ? 24'hFFFFFF : 24'h000000;
                        // 显示眼睛区域
                        if (in_eye_region)
                            data_o <= 24'hFF0000;
                        // 显示LBP眼部检测点
                        if (lbp_eye_detected)
                            data_o <= 24'h0000FF;
                        // 显示人脸矩形边框
                        if (on_face_border_0 | on_face_border_1 | on_face_border_2 | on_face_border_3)
                            data_o <= 24'h00FF00;
                    end
                end
                
                // 模式7: 多尺度滤波对比 + LBP显示
                3'd7: begin
                    if (x_pos < IMAGE_WIDTH/3)
                        data_o <= skin_detected ? 24'hFFFFFF : 24'h000000;
                    else if (x_pos < (IMAGE_WIDTH*2)/3)
                        data_o <= filtered_skin_weak ? 24'hFFFFFF : 24'h000000;
                    else
                        data_o <= filtered_skin_enhanced ? 24'hFFFFFF : 24'h000000;
                        
                    // 显示眼睛区域
                    if (in_eye_region && x_pos < IMAGE_WIDTH/3)
                        data_o <= 24'hFF0000;
                    // 显示LBP眼部检测点
                    if (lbp_eye_detected && x_pos >= (IMAGE_WIDTH*2)/3)
                        data_o <= 24'h0000FF;
                end
                
                // 新增模式8: Sobel边缘显示 + 人脸检测
                3'd8: begin
                    if (test_mode_i) 
                        data_o <= in_test_region ? 24'hFFFFFF : 24'h000000;
                    else begin
                        // 显示Sobel边缘强度
                        data_o <= {sobel_edge_strength, sobel_edge_strength, sobel_edge_strength};
                        
                        // 叠加人脸矩形框
                        if (on_face_border_0) 
                            data_o <= get_face_color(face_id_0);
                        else if (on_face_border_1)
                            data_o <= get_face_color(face_id_1);
                        else if (on_face_border_2)
                            data_o <= get_face_color(face_id_2);
                        else if (on_face_border_3)
                            data_o <= get_face_color(face_id_3);
                    end
                end
                
                // 新增模式9: 多特征融合显示
                3'd9: begin
                    if (test_mode_i) 
                        data_o <= in_test_region ? 24'hFFFFFF : 24'h000000;
                    else begin
                        // 三通道显示不同特征
                        // R: 肤色检测, G: Sobel边缘, B: LBP眼部
                        data_o <= {skin_detected ? 8'hFF : 8'h00, 
                                  sobel_edge_detected ? 8'hFF : 8'h00, 
                                  lbp_eye_detected ? 8'hFF : 8'h00};
                        
                        // 叠加人脸矩形框（白色）
                        if (on_face_border_0 | on_face_border_1 | on_face_border_2 | on_face_border_3)
                            data_o <= 24'hFFFFFF;
                    end
                end
                
                default: begin
                    // 默认模式保持不变
                    if (on_face_border_0) 
                        data_o <= get_face_color(face_id_0);
                    else if (on_face_border_1)
                        data_o <= get_face_color(face_id_1);
                    else if (on_face_border_2)
                        data_o <= get_face_color(face_id_2);
                    else if (on_face_border_3)
                        data_o <= get_face_color(face_id_3);
                end
            endcase
        end
    end
end

// 根据人脸ID获取颜色
function [23:0] get_face_color;
    input [3:0] face_id;
    begin
        case(face_id)
            4'd0: get_face_color = 24'hFF0000; // 红色
            4'd1: get_face_color = 24'h00FF00; // 绿色
            4'd2: get_face_color = 24'h0000FF; // 蓝色
            4'd3: get_face_color = 24'hFFFF00; // 黄色
            4'd4: get_face_color = 24'hFF00FF; // 紫色
            4'd5: get_face_color = 24'h00FFFF; // 青色
            4'd6: get_face_color = 24'hFFFFFF; // 白色
            4'd7: get_face_color = 24'hFF8000; // 橙色
            default: get_face_color = 24'h808080; // 灰色
        endcase
    end
endfunction

endmodule