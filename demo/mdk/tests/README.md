# 图像元素离线回归

`track_elements_test.c` 使用实际的 `demo/code/track_elements.c`，环岛和斑马线场景还先运行实际的 `demo/user/src/img_process.c` 中的扫线函数。模拟图像用于检查软件行为，不代表真实赛道识别效果。

从 `demo/mdk` 使用可用的主机 C 编译器构建，例如 GCC：

```powershell
gcc -std=c99 -Wall -Wextra -Werror -I../code -Itests/native_stub -I../user/inc tests/track_elements_test.c ../code/track_elements.c ../user/src/img_process.c -o "$env:TEMP/track_elements_test.exe"
& "$env:TEMP/track_elements_test.exe"
```

2026-10-31 使用临时便携 TinyCC 0.9.27，`-std=c99 -Wall -Werror`，直接编译当前生产源码：元素回归 `PASS`、20,164 帧检查；连续边线回归 `PASS`、2,034 次带哨兵的提取检查。A 阈值为用户当前设置的 30；主元素场景继续使用 60 px 跳变，边线场景额外确认左右 35 px A，包括对侧出画的情况。

新增 `edge_tracking_test.c`，构建方式：

```powershell
gcc -std=c99 -Wall -Wextra -Werror -I../code -Itests/native_stub -I../user/inc tests/edge_tracking_test.c ../code/track_elements.c ../user/src/img_process.c -o "$env:TEMP/edge_tracking_test.exe"
& "$env:TEMP/edge_tracking_test.exe"
```

场景包括左右镜像的弯顶单侧大跨越且对侧出画、黑区种子重定位、黑行隔开的远处无关白区、真实 A 保留及缺线默认值不产生 A、全黑/全白，以及 2,000 组行数 1～255、列数 3～255 的随机二值图。新增连续性场景：单行黑区后上方路线仍检出；种子需横移 22 px（超过原 12 px）仍重定位；底部 10 行或整帧全白时保持已有偏转方向；单边缺失按最近宽度估计，经过 `TrackElements_Process()` 也不被重置为画面中心。上一版未通过单行缺线后继续追踪用例，新版通过。

检查测量边线顺序、列范围、输入只读、数组哨兵；双边有效时验证中线均值，单边/双边缺线时验证估计方向。估计中线可以不等于缺线标记 0/187 的均值；对应调整了原元素模糊测试的均值断言。

目标工程也已实际构建：本机 `D:\AppDownload\keil\UV4\UV4.exe`，Target `nor_sdram_zf_dtcm`，ARMClang 6.21，0 错误、0 警告；本次生成日志 `Objects/agents_continuous_build.log`。未执行烧录、运行和 IAR 验证。

`native_stub/zf_common_headfile.h` 仅为主机测试提供标准整数类型，不加入 Keil 的头文件搜索路径或工程源文件清单。

测试覆盖左右环状态切换和再次识别、A/V 相邻事件、过早出现的入环事件、双侧跳变及单帧噪声拒绝、环岛超时及重启、斑马线三行确认与去重、第二次停车、停止后状态保留、微秒计时器回绕，以及 20,000 组尺寸为 24～255 的随机边线输入。输入图像不应被模块修改，边线数组前后及有效高度以外用哨兵检查越界写入。

这些测试不替代 Keil 构建、时序测量和实车测试。
