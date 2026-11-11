/*
 *@第十九届东南大学智能车竞赛基础四轮组部分开源学习代码
 */


#include "img_process.h"
#include "string.h"

/*
 *@func: 二值化函数
 */
void binaryzation_process(unsigned char* _img, 
                          const unsigned short _rows, 
                          const unsigned short _cols, 
                          const unsigned int _threshold_value)
{
	uint32_t _size = (uint32_t)_rows * _cols;
	for (uint32_t _i = 0; _i < _size; ++_i)
	{
		if (*(_img + _i) > _threshold_value)
			*(_img + _i) = 255;
		else
			*(_img + _i) = 0;
	}
}

/*
 *@func: 获取直方图
 */
void get_hist_gram(const unsigned char* _img,
                   const unsigned short _rows,
                   const unsigned short _cols,
                   uint32_t* _hist_gram)
{
    // 清空全部 256 个计数，不能把元素个数当成字节数。
    memset(_hist_gram, 0, 256u * sizeof(*_hist_gram));
    uint32_t size = (uint32_t)_rows * _cols;
    for (uint32_t i = 0; i < size; ++i)
    {
        ++_hist_gram[_img[i]];
    }
}

/*
 *@func: 大津法求阈值；取最佳分割区间中点，避免阈值紧贴暗部灰度峰。
 */
unsigned char get_threshold_otsu(const uint32_t* _hist_gram)
{
    uint32_t amount = 0, pixel_back = 0;
    uint64_t pixel_integral = 0, pixel_integral_back = 0;
    uint16_t first = 256, last = 0, threshold = 0;
    double best_sigma = -1.0;

    for (uint16_t i = 0; i < 256; ++i)
    {
        if (_hist_gram[i] != 0)
        {
            if (first == 256)
                first = i;
            last = i;
            amount += _hist_gram[i];
            pixel_integral += (uint64_t)_hist_gram[i] * i;
        }
    }
    if (amount == 0)
        return 128;
    if (first == last)
        return (unsigned char)first;

    threshold = first;
    for (uint16_t i = first; i < last; ++i)
    {
        // 空灰度区间不改变分类，只比较实际存在的分割位置。
        if (_hist_gram[i] == 0)
            continue;
        pixel_back += _hist_gram[i];
        pixel_integral_back += (uint64_t)_hist_gram[i] * i;
        uint32_t pixel_fore = amount - pixel_back;
        if (pixel_back == 0 || pixel_fore == 0)
            continue;
        double mean_diff = (double)pixel_integral_back / pixel_back -
                           (double)(pixel_integral - pixel_integral_back) / pixel_fore;
        double sigma = (double)pixel_back * pixel_fore * mean_diff * mean_diff;
        if (sigma > best_sigma)
        {
            best_sigma = sigma;
            threshold = i;
        }
    }

    // 同一空灰度区间内的阈值有相同类间方差，选中点留出噪声余量。
    uint16_t next = threshold + 1;
    while (next < 256 && _hist_gram[next] == 0)
        ++next;
    return (unsigned char)((threshold + next - 1) / 2);
}

/* 从参考点向两侧寻找连续三白种子；搜索半径由当前扫线阶段指定。 */
static int16_t find_white_seed(const uint8_t *row, uint8_t cols,
                               uint8_t threshold, int16_t center, int16_t radius)
{
    for (int16_t d = 0; d <= radius; ++d)
    {
        int16_t x = center - d;
        if (x >= 1 && x + 1 < cols && row[x - 1] > threshold &&
            row[x] > threshold && row[x + 1] > threshold)
            return x;
        x = center + d;
        if (d != 0 && x >= 1 && x + 1 < cols && row[x - 1] > threshold &&
            row[x] > threshold && row[x + 1] > threshold)
            return x;
    }
    return -1;
}

/* 连续逐行扫线：短暂缺线只影响本行，后续行继续尝试，不强制回画面中线。 */
void auxiliary_process(uint8_t* _src_pixel_mat, uint8_t _src_rows, uint8_t _src_cols,
                       unsigned char _threshold_val,
                       uint8_t* _left_line, uint8_t* _mid_line, uint8_t* _right_line)
{
    // 仅主循环调用。缓存的是寻线参考和缺线时的估计中线，不伪造原始边线。
    static uint8_t history_mid[255], history_width[255];
    static uint8_t history_rows, history_cols, history_ready;
    if (!_src_pixel_mat || !_left_line || !_mid_line || !_right_line ||
        _src_rows == 0 || _src_cols < 3)
        return;

    uint8_t use_history = history_ready && history_rows == _src_rows && history_cols == _src_cols;
    uint8_t have_previous = 0, frame_observed = 0;
    int16_t mid_point = use_history ? history_mid[_src_rows - 1] : _src_cols >> 1;
    int16_t lane_width = use_history ? history_width[_src_rows - 1] : 0;
    int16_t previous_left = 0, previous_right = _src_cols - 1;

    const int top_row = IMG_TRACK_FIRST_ROW(_src_rows);
    for (int y = _src_rows - 1; y >= top_row; --y)
    {
        const uint8_t *row = _src_pixel_mat + y * _src_cols;
        if (!have_previous && use_history)
        {
            mid_point = history_mid[y];
            lane_width = history_width[y];
        }
        int16_t seed = find_white_seed(row, _src_cols, _threshold_val, mid_point,
                                      IMG_EDGE_SEED_SEARCH_PX);
        if (seed < 0)
        {
            // 12 px 内没找到也不停止；扩大到最近赛道半宽+余量，避开远处整行乱搜。
            int16_t radius = lane_width / 2 + IMG_EDGE_SEED_SEARCH_PX;
            if (y == _src_rows - 1 || (!have_previous && !use_history)) radius = _src_cols;
            seed = find_white_seed(row, _src_cols, _threshold_val, mid_point, radius);
        }

        int16_t left = 0, right = _src_cols - 1;
        if (seed >= 0)
        {
            for (int16_t x = seed; x >= 2; --x)
            {
                if (row[x] < _threshold_val && row[x - 1] < _threshold_val &&
                    row[x - 2] < _threshold_val)
                {
                    left = x;
                    break;
                }
            }
            for (int16_t x = seed; x + 2 < _src_cols; ++x)
            {
                if (row[x] < _threshold_val && row[x + 1] < _threshold_val &&
                    row[x + 2] < _threshold_val)
                {
                    right = x;
                    break;
                }
            }
            if (have_previous)
            {
                int left_missing = left <= 1 || previous_left <= 1;
                int right_missing = right >= _src_cols - 2 || previous_right >= _src_cols - 2;
                int dl = left - previous_left, dr = right - previous_right;
                // 只挡住对侧缺线时极大的跨路段跳跃，不再用 12 px 抹掉普通 A 特征。
                if (right_missing && (dl > IMG_EDGE_UNPAIRED_STEP_PX || dl < -IMG_EDGE_UNPAIRED_STEP_PX))
                    left = 0;
                if (left_missing && (dr > IMG_EDGE_UNPAIRED_STEP_PX || dr < -IMG_EDGE_UNPAIRED_STEP_PX))
                    right = _src_cols - 1;
            }
        }

        uint8_t left_found = left > 1;
        uint8_t right_found = right < _src_cols - 2;
        if (left_found && right_found)
        {
            lane_width = right - left;
            mid_point = (left + right) >> 1;
        }
        else if (left_found || right_found)
        {
            // 一侧还在时沿该侧与最近宽度继续追踪，避免缺线默认值将中线拉回中心。
            if (use_history && history_width[y] > 0) lane_width = history_width[y];
            if (lane_width == 0) lane_width = right - left; // 冷启动无历史，仅以可见段初始化。
            mid_point = left_found ? left + lane_width / 2 : right - lane_width / 2;
            if (mid_point <= left) mid_point = left + 1;
            if (mid_point >= right) mid_point = right - 1;
        }
        // 两边都没找到时保留已有方向；仍然输出本行并继续扫描下一行。
        _left_line[y] = (uint8_t)left;
        _right_line[y] = (uint8_t)right;
        _mid_line[y] = (uint8_t)mid_point;
        history_mid[y] = _mid_line[y];
        history_width[y] = (uint8_t)lane_width;
        if (left_found || right_found)
        {
            previous_left = left;
            previous_right = right;
            have_previous = frame_observed = 1;
        }
    }
    // 背景区明确标为丢线，不读取其像素，也不将背景写入寻线历史。
    for (int y = 0; y < top_row; ++y)
    {
        _left_line[y] = 0;
        _right_line[y] = _src_cols - 1;
        _mid_line[y] = (uint8_t)mid_point;
    }
    history_rows = _src_rows;
    history_cols = _src_cols;
    history_ready = use_history || frame_observed;
}
