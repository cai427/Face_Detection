`timescale 1ns/1ps

module MultiFeatureSkinDetection(
    input               clk_i,
    input               rst_i,
    input               vs_i,
    input               hs_i,
    input               de_i,
    input   [23:0]      data_i,
    output reg          vs_o,
    output reg          hs_o,
    output reg          de_o,
    output reg [23:0]   data_o
);

// RGB分量
wire [7:0] r_in = data_i[23:16];
wire [7:0] g_in = data_i[15:8];
wire [7:0] b_in = data_i[7:0];

// 特征1: YCbCr空间检测
wire [7:0] y, cb, cr;
RGB2YCbCr rgb2ycbcr(
    .r_in(r_in), .g_in(g_in), .b_in(b_in),
    .y_out(y), .cb_out(cb), .cr_out(cr)
);

// 特征2: HSV空间检测
wire [7:0] h, s, v;
RGB2HSV rgb2hsv(
    .r_in(r_in), .g_in(g_in), .b_in(b_in),
    .h_out(h), .s_out(s), .v_out(v)
);

// 特征3: 归一化RGB检测
wire [15:0] r_norm, g_norm, b_norm;
NormalizedRGB normalizer(
    .r_in(r_in), .g_in(g_in), .b_in(b_in),
    .r_out(r_norm), .g_out(g_norm), .b_out(b_norm)
);

// 多特征融合检测
wire ycbcr_skin, hsv_skin, rgb_skin, texture_skin;
wire final_skin_detected;

// 1. YCbCr肤色检测（改进版）
ImprovedYCbCrSkinDetector ycbcr_detector(
    .y(y), .cb(cb), .cr(cr),
    .skin_out(ycbcr_skin)
);

// 2. HSV肤色检测
HSVSkinDetector hsv_detector(
    .h(h), .s(s), .v(v),
    .skin_out(hsv_skin)
);

// 3. 归一化RGB检测
NormalizedRGBDetector rgb_detector(
    .r_norm(r_norm), .g_norm(g_norm), .b_norm(b_norm),
    .skin_out(rgb_skin)
);

// 4. 纹理特征检测（简化版）
TextureFeatureDetector texture_detector(
    .clk_i(clk_i), .rst_i(rst_i),
    .vs_i(vs_i), .hs_i(hs_i), .de_i(de_i),
    .r_in(r_in), .g_in(g_in), .b_in(b_in),
    .texture_out(texture_skin)
);

// 多特征投票机制
MultiFeatureVoter voter(
    .ycbcr_skin(ycbcr_skin),
    .hsv_skin(hsv_skin),
    .rgb_skin(rgb_skin),
    .texture_skin(texture_skin),
    .final_skin(final_skin_detected)
);

// 时序处理
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        vs_o <= 1'b0;
        hs_o <= 1'b0;
        de_o <= 1'b0;
        data_o <= 24'h0;
    end else begin
        vs_o <= vs_i;
        hs_o <= hs_i;
        de_o <= de_i;
        data_o <= (final_skin_detected && de_i) ? 24'hFFFFFF : 24'h000000;
    end
end

endmodule

// HSV颜色空间转换
module RGB2HSV(
    input  [7:0] r_in, g_in, b_in,
    output [7:0] h_out, s_out, v_out
);

wire [7:0] max_val = (r_in >= g_in && r_in >= b_in) ? r_in :
                    (g_in >= r_in && g_in >= b_in) ? g_in : b_in;
                    
wire [7:0] min_val = (r_in <= g_in && r_in <= b_in) ? r_in :
                    (g_in <= r_in && g_in <= b_in) ? g_in : b_in;

wire [7:0] delta = max_val - min_val;

// 计算Value
assign v_out = max_val;

// 计算Saturation
assign s_out = (max_val == 0) ? 0 : (delta * 255) / max_val;

// 计算Hue（简化版）
reg [7:0] hue_temp;
always @(*) begin
    if (delta == 0) begin
        hue_temp = 0;
    end else if (max_val == r_in) begin
        hue_temp = (g_in - b_in) * 42 / delta; // 42 ≈ 255/6
    end else if (max_val == g_in) begin
        hue_temp = 85 + (b_in - r_in) * 42 / delta;
    end else begin
        hue_temp = 170 + (r_in - g_in) * 42 / delta;
    end
end

assign h_out = (hue_temp < 0) ? hue_temp + 255 : hue_temp;

endmodule

// 归一化RGB
module NormalizedRGB(
    input  [7:0] r_in, g_in, b_in,
    output [15:0] r_out, g_out, b_out
);

wire [15:0] sum = r_in + g_in + b_in;

assign r_out = (sum == 0) ? 0 : (r_in * 255) / sum;
assign g_out = (sum == 0) ? 0 : (g_in * 255) / sum;
assign b_out = (sum == 0) ? 0 : (b_in * 255) / sum;

endmodule

// 改进的YCbCr检测器
module ImprovedYCbCrSkinDetector(
    input  [7:0] y, cb, cr,
    output skin_out
);

// 多区域YCbCr模型
wire skin_region1 = (y > 80) && (y < 200) && 
                   (cb > 85) && (cb < 125) && 
                   (cr > 135) && (cr < 175);

wire skin_region2 = (y > 60) && (y < 180) && 
                   (cb > 90) && (cb < 120) && 
                   (cr > 140) && (cr < 170);

// 动态阈值（根据亮度调整）
wire [7:0] cb_min = (y < 100) ? 85 : 80;
wire [7:0] cb_max = (y < 100) ? 120 : 125;
wire [7:0] cr_min = (y < 100) ? 140 : 135;
wire [7:0] cr_max = (y < 100) ? 170 : 175;

wire skin_dynamic = (cb > cb_min) && (cb < cb_max) && 
                   (cr > cr_min) && (cr < cr_max);

assign skin_out = skin_region1 || skin_region2 || skin_dynamic;

endmodule

// HSV肤色检测器
module HSVSkinDetector(
    input  [7:0] h, s, v,
    output skin_out
);

// 肤色在HSV空间的典型范围
wire hue_in_range = (h < 25) || (h > 230); // 红色和橙红色调
wire saturation_in_range = (s > 50) && (s < 200); // 适中的饱和度
wire value_in_range = (v > 60) && (v < 220); // 适中的亮度

assign skin_out = hue_in_range && saturation_in_range && value_in_range;

endmodule

// 归一化RGB检测器
module NormalizedRGBDetector(
    input  [15:0] r_norm, g_norm, b_norm,
    output skin_out
);

// 肤色在归一化RGB空间的特性
wire r_dominant = (r_norm > g_norm) && (r_norm > b_norm);
wire balanced_g = (g_norm > 80) && (g_norm < 120);
wire low_b = (b_norm < 100);

assign skin_out = r_dominant && balanced_g && low_b;

endmodule

// 纹理特征检测器（简化版）
module TextureFeatureDetector(
    input               clk_i,
    input               rst_i,
    input               vs_i,
    input               hs_i,
    input               de_i,
    input       [7:0]   r_in, g_in, b_in,
    output              texture_out
);

// 局部纹理分析（3x3窗口）
reg [71:0] window_r;
reg [71:0] window_g;
reg [71:0] window_b;

// 计算局部方差（简化）
wire [15:0] local_variance;
LocalVarianceCalculator variance_calc(
    .window_r_packed(window_r),
    .window_g_packed(window_g),
    .window_b_packed(window_b),
    .variance_out(local_variance)
);

// 肤色区域通常具有较低的纹理变化
assign texture_out = (local_variance < 500); // 经验阈值

// 窗口更新逻辑（需要实现行缓存）
// ...

endmodule

// 多特征投票器
module MultiFeatureVoter(
    input ycbcr_skin, hsv_skin, rgb_skin, texture_skin,
    output final_skin
);

// 加权投票
reg [2:0] vote_count;
always @(*) begin
    vote_count = ycbcr_skin + hsv_skin + rgb_skin + texture_skin;
end

// 至少3个特征同意才认为是肤色
assign final_skin = (vote_count >= 3);

endmodule

`timescale 1ns/1ps

`timescale 1ns/1ps

module LocalVarianceCalculator(
    input [71:0] window_r_packed,  // 9个8位R值打包: {pixel8, pixel7, ..., pixel0}
    input [71:0] window_g_packed,  // 9个8位G值打包
    input [71:0] window_b_packed,  // 9个8位B值打包
    output reg [15:0] variance_out
);

// 解包窗口数据
wire [7:0] window_r [0:8];
wire [7:0] window_g [0:8];
wire [7:0] window_b [0:8];

genvar i;
generate
    for (i = 0; i < 9; i = i + 1) begin : unpack
        assign window_r[i] = window_r_packed[i*8 +: 8];
        assign window_g[i] = window_g_packed[i*8 +: 8];
        assign window_b[i] = window_b_packed[i*8 +: 8];
    end
endgenerate

// 计算窗口内像素的亮度值
function [7:0] calculate_luminance;
    input [7:0] r, g, b;
    begin
        // Y = 0.299R + 0.587G + 0.114B
        calculate_luminance = (76 * r + 150 * g + 29 * b) >> 8;
    end
endfunction

// 计算窗口内像素的亮度
reg [7:0] luminance_window [0:8];
integer j;
always @(*) begin
    for (j = 0; j < 9; j = j + 1) begin
        luminance_window[j] = calculate_luminance(window_r[j], window_g[j], window_b[j]);
    end
end

// 计算均值
reg [10:0] mean; // 11位足够存储9个8位数的和
always @(*) begin
    mean = (luminance_window[0] + luminance_window[1] + luminance_window[2] +
            luminance_window[3] + luminance_window[4] + luminance_window[5] +
            luminance_window[6] + luminance_window[7] + luminance_window[8]) / 9;
end

// 计算方差
reg [15:0] variance_sum;
reg [7:0] diff;
integer k;
always @(*) begin
    variance_sum = 0;
    for (k = 0; k < 9; k = k + 1) begin
        diff = (luminance_window[k] > mean[7:0]) ? 
               (luminance_window[k] - mean[7:0]) : 
               (mean[7:0] - luminance_window[k]);
        variance_sum = variance_sum + (diff * diff);
    end
    variance_out = variance_sum / 9;
end

endmodule

module RGB2YCbCr(
    input  [7:0] r_in,
    input  [7:0] g_in,
    input  [7:0] b_in,
    output [7:0] y_out,
    output [7:0] cb_out,
    output [7:0] cr_out
);

// RGB转YCbCr的系数（定点数表示，扩大256倍）
// Y  = 0.299R + 0.587G + 0.114B
// Cb = -0.1687R - 0.3313G + 0.5B + 128
// Cr = 0.5R - 0.4187G - 0.0813B + 128

// 使用整数运算避免浮点数
wire [15:0] y_temp  = (76 * r_in + 150 * g_in + 29 * b_in) >> 8;
wire [15:0] cb_temp = ((-43 * r_in - 85 * g_in + 128 * b_in) >> 8) + 128;
wire [15:0] cr_temp = ((128 * r_in - 107 * g_in - 21 * b_in) >> 8) + 128;

assign y_out  = (y_temp > 255) ? 8'd255 : y_temp[7:0];
assign cb_out = (cb_temp > 255) ? 8'd255 : (cb_temp < 0) ? 8'd0 : cb_temp[7:0];
assign cr_out = (cr_temp > 255) ? 8'd255 : (cr_temp < 0) ? 8'd0 : cr_temp[7:0];

endmodule