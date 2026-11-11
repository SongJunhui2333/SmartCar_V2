#ifndef _IMG_PROCESS_H_
#define _IMG_PROCESS_H_
#include "zf_common_headfile.h"

// 顶部背景不参与阈值统计、寻线和叠线显示；20 对应 120 行图像的前 24 行。
#define IMG_TRACK_IGNORE_TOP_PERCENT 20
#define IMG_TRACK_FIRST_ROW(rows) (((rows) * IMG_TRACK_IGNORE_TOP_PERCENT) / 100)

#if IMG_TRACK_IGNORE_TOP_PERCENT < 0 || IMG_TRACK_IGNORE_TOP_PERCENT >= 100
#error "Invalid track background exclusion"
#endif

// 单位：188×120 原图像素。扫线先局部搜索，失败再按最近赛道宽度扩大范围。
#define IMG_EDGE_SEED_SEARCH_PX       12
// 对侧缺线时，仅过滤超过 60 px 的极大跨越；不再以 12 px 吞掉普通 A 跳变。
// 本行被标缺线也继续扫后续行，估计中线不回画面中心。
#define IMG_EDGE_UNPAIRED_STEP_PX     60

#if IMG_EDGE_SEED_SEARCH_PX < 1 || IMG_EDGE_SEED_SEARCH_PX > 254 || \
    IMG_EDGE_UNPAIRED_STEP_PX < 1 || IMG_EDGE_UNPAIRED_STEP_PX > 254
#error "Invalid edge tracking configuration"
#endif

void get_hist_gram(const unsigned char* _img,
				   const unsigned short _rows, 
				   const unsigned short _cols, 
				   uint32_t* _hist_gram);
unsigned char get_threshold_otsu(const uint32_t* _hist_gram);
void binaryzation_process(unsigned char* _img, 
						  const unsigned short _rows, 
						  const unsigned short _cols, 
						  const unsigned int _threshold_value);
void auxiliary_process(uint8_t* _src_pixel_mat, uint8_t _src_rows, uint8_t _src_cols, 
					   unsigned char _threshold_val, 
					   uint8_t* _left_line, uint8_t* _mid_line, uint8_t* _right_line);


#endif
