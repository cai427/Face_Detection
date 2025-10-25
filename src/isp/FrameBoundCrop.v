module FrameBoundCrop #(
	parameter 	DATA_WIDTH 	= 24,		// 每个像素的数据位宽（RGB888为24位）
			CNT_BITS 	= 12, 		// 行列计数器的位宽
			
			SKIP_ROWS 	= 2, 		// 上下边界要跳过的行数
			SKIP_COLS 	= 2,		// 左右边界要跳过的列数
			TOTAL_ROWS 	= 1080, 	// 输入图像的总行数
			TOTAL_COLS 	= 1920		// 输入图像的总列数
)(
	input 				clk_i,		// 系统时钟输入
	input 				rst_i,		// 系统复位输入（高电平有效）
	
	//	Data Input - 图像数据输入接口
	input 				vs_i,		// 垂直同步信号输入
	input 				hs_i,		// 水平同步信号输入
	input 				de_i,		// 数据有效信号输入
	input 	[DATA_WIDTH-1:0] 	data_i,	// 像素数据输入
	
	//	Data Output - 图像数据输出接口
	output reg				vs_o,		// 垂直同步信号输出
	output reg				hs_o,		// 水平同步信号输出
	output reg				de_o,		// 数据有效信号输出
	output reg	[DATA_WIDTH-1:0] 	data_o	// 裁剪后的像素数据输出
);
	
	// 初始化输出信号
	initial begin
		vs_o <= 0; 	    // 垂直同步输出初始化为0
		hs_o <= 0; 	    // 水平同步输出初始化为0
		de_o <= 0; 	    // 数据有效输出初始化为0
		data_o <= 0; 	// 像素数据输出初始化为0
	end
	
	// 内部寄存器定义
	reg 	[CNT_BITS-1:0] 	rc_w = 0, rc_h = 0; 	// 列计数器(rc_w)和行计数器(rc_h)
	reg 	[1:0] 		r_vs_i = 0, r_hs_i = 0, r_de_i = 0; 	// 输入信号的2级流水线寄存器，用于边沿检测
	
	// 判断当前像素是否在需要裁剪的边界区域内
	// 如果像素位于图像的四个边界区域，则设置为跳过（置为黑色）
	wire 			w_skip = (rc_w < SKIP_COLS) || 			// 左边界：列数小于跳过列数
			       (rc_w >= TOTAL_COLS - SKIP_COLS) || 	// 右边界：列数大于等于总列数减跳过列数
			       (rc_h < SKIP_ROWS) || 			// 上边界：行数小于跳过行数
			       (rc_h >= TOTAL_ROWS - SKIP_ROWS); 	// 下边界：行数大于等于总行数减跳过行数
	
	// 主时序逻辑
	always @(posedge clk_i) begin
		// 输入信号流水线，用于边沿检测
		r_vs_i <= {r_vs_i, vs_i}; 	// 垂直同步信号2级流水线
		r_hs_i <= {r_hs_i, hs_i}; 	// 水平同步信号2级流水线
		r_de_i <= {r_de_i, de_i}; 	// 数据有效信号2级流水线
		
		// 行计数器逻辑：
		// 在垂直同步上升沿（新帧开始）时重置行计数器
		// 在数据有效信号下降沿（行结束）时递增行计数器
		if(r_vs_i == 2'b01) begin			    // 检测垂直同步上升沿（01表示从0到1的跳变）
			rc_h <= 0; 				            // 新帧开始，行计数器清零
		end else if(r_de_i == 2'b10) begin		// 检测数据有效下降沿（10表示从1到0的跳变）
			rc_h <= rc_h + 1; 		         	// 一行结束，行计数器加1
		end else begin
			// 其他情况保持行计数器不变
		end
		
		// 列计数器逻辑：
		// 当数据有效信号为低电平时重置列计数器
		// 当数据有效信号为高电平时递增列计数器
		if(~de_i)					// 数据有效信号为低电平
			rc_w <= 0; 				// 重置列计数器
		else						// 数据有效信号为高电平
			rc_w <= rc_w + 1; 			// 列计数器加1

		// 直接传递时序控制信号（无延迟）
		vs_o <= vs_i; 	// 垂直同步信号直接传递
		hs_o <= hs_i; 	// 水平同步信号直接传递
		de_o <= de_i; 	// 数据有效信号直接传递
		
		// 像素数据处理：
		// 如果当前像素在边界区域内，则输出黑色（全0）
		// 否则直接传递输入像素数据
		data_o <= w_skip ? {DATA_WIDTH{1'b0}} : data_i; 	// 边界像素置黑，其他像素直通
	end

endmodule