# 图像元素与直接打角离线回归

2026-11-12 出环改用横向宽白通路。INSIDE 阶段在原图 1/3～2/3 高度范围内寻找从环岛侧展开的连续宽白带，默认宽度至少占原图 80%、高度至少 5 行。该区域平均白色宽度还需比近处 3/4～5/6 高度道路宽至少 20 像素，并沿环岛侧的两个内部采样列连接到近处道路。近处道路需要可见的对侧黑色边界，整块白屏、长黑色断路和只有局部尖角均不足以触发。
上述尺寸按 188×120 缩放，由 `TRACK_RING_PHOTO_EXIT_WHITE_PERCENT`、`TRACK_RING_PHOTO_EXIT_OPEN_ROWS`、`TRACK_RING_PHOTO_EXIT_WIDTH_GAIN_PX` 调整。入口特征消失、斑马线门控、连通路径与连续三帧确认共同参与出环判断。确认后执行当前配置的出环固定打角 500 ms。当前现场入环固定打角为 800 ms。

修改前已复现将图三下半部对侧边界改为单调轮廓后，尖角为 0、路径有效却停留 INSIDE 的情况。修改后通过原图、移除尖角、上下偏移 ±6 像素、左右镜像和计时回绕，增加保留尖角却缩窄宽白带、近处全白、长黑带隔断及入口残留的拒绝回归。1238 帧序列和 3000 帧随机尺寸噪声边界检查通过，生产转向函数与保留的旧模式回归通过。
Keil Target 构建完成，0 错误、0 警告，日志 `Objects/agents_ring_exit_opening_build.log`。宽白通路阈值是结合单张实拍图及模拟变化选取的初值，连续实车图像中的识别效果待验证，尚未烧录，IAR 未验证。下方尖角出环和 300 ms 参数属于较早记录。

2026-11-12 当前默认流程按用户要求简化为 `FOLLOW → PREVIEW → ENTER → INSIDE → EXIT → FOLLOW`。
图一下方尖角连续两帧进入 PREVIEW，图二入口开口连续两帧启动 ENTER，固定向环岛侧打角 300 ms 后进入 INSIDE。INSIDE 使用原始中线的正常舵机 PID，逐帧等待图三出口确认。图三连续确认三帧后启动 EXIT，固定同方向打角 300 ms，到期直接回到 FOLLOW。

入环与出环时长分别由 `track_elements_config.h` 的 `TRACK_RING_PHOTO_ENTRY_TURN_MS=300`、`TRACK_RING_PHOTO_EXIT_TURN_MS=300` 控制，单位为毫秒，按主循环微秒时钟计时。时长到期后的下一次主循环即结束固定打角。若尚无新图像，则先下发最近一次正常巡线角度，后续图像帧更新该角度。屏幕新增 `RING:INSIDE` 表示环内正常巡线。

当前实拍流程在环内持续巡线至图三出现，已移除该流程旧有的 6 秒强制停车条件。PREVIEW 的同侧有效尖角续期、缺失 6 秒过期、停车清状态和斑马线门控继续参与状态判断。下方持续锁舵、编码器等效保持行程和 GUIDE 过渡属于较早版本记录，旧 A/V 模式仍可通过 `TRACK_RING_PHOTO_ENABLE=0` 回归。

本次通过 984 帧实拍/镜像/偏移/状态序列检查、3000 帧随机尺寸噪声边界检查。新增入环/出环计时到期前一微秒及到期边界、缺少新图像时结束打角、零编码器速度下固定时长、环内巡线超过旧 6 秒门槛、停止与计时回绕检查。生产转向函数在实拍/旧模式和端点正序/倒序下均通过回归，实拍模式检查 INSIDE 跟随传入巡线角、打角到期立即接回巡线角。
Keil Target 构建完成，0 错误、0 警告，日志 `Objects/agents_ring_short_pulses_build.log`。300 ms 为本次选择的初始时长，实际机械动作和完整进出环仍待实车验证，尚未烧录，IAR 未验证。

2026-11-12 PREVIEW 按实车反馈改为下方尖角确认。删除封闭黑色岛体检测及其与尖角的关联条件，使用下方尖角轮廓、周围开口和对侧边界进行确认。连续两帧进入预告，同侧有效尖角刷新预告计时。移除图一椭圆后，回放可进入 PREVIEW 并在图二确认后入环，只有椭圆而无下方尖角时保持巡线。

本次通过 1082 帧序列及 3000 帧随机尺寸噪声检查。Keil Target 构建完成，0 错误、0 警告，日志 `Objects/agents_preview_tip_only_build.log`。新固件尚未烧录，实车识别效果待验证。

2026-11-12 PREVIEW 保持修复。实拍模式此前共用了旧候选的 1500 ms 固定超时，图一持续可见时也会从 PREVIEW 返回 FOLLOW。本次增加 `TRACK_RING_PHOTO_APPROACH_TIMEOUT_MS=6000`，从最近一次同侧、位置关联的预告或有效入口证据开始计时。持续有效预告刷新计时，特征过渡期间保留方向，连续缺失 6 秒才超时清除。旧 A/V 模式继续使用其独立的 1500 ms 候选计时。

修复前已用延长图一停留时间的回放复现退出 PREVIEW。修复后通过 1078 帧序列及 3000 帧随机尺寸噪声检查，新增左右镜像、计时回绕下的持续图一 4 秒、过渡缺失 2 秒后图二入环，以及丢失超时前一微秒/到期边界检查。旧模式 20356 帧回归通过。Keil Target 构建完成，0 错误、0 警告，日志 `Objects/agents_preview_hold_build.log`。实车效果待验证。

2026-11-12 默认环岛逻辑已改为实拍特征序列，`TRACK_RING_PHOTO_ENABLE=1`。下文直接 V、A/V 和旧几何入口记录保留为历史。

`ring_photos_test.c` 联合生产提线器和环岛模块回放用户提供的三张 188×120 二值图，输入像素保存在 `fixtures/ring_photos/camera_1.pgm` 至 `camera_3.pgm`。
图一通过下方尖角连续两帧确认预告，继续巡线。图二通过同侧连边黑区、下方开白和对侧连续边界连续两帧确认入环。图三通过对侧内收尖角、环岛侧开白和连续白色通路连续三帧确认出口，左环继续左打角，右环采用镜像逻辑。
出口同时受入口消失、至少 300 ms 时间、编码器等效行程和斑马线门控约束。实拍模式的 `TRACK_RING_PHOTO_MIN_TRAVEL_MS=300` 是本次初始值，替代旧模式约 1200 ms 的出口行程门槛。出口保持仍采用参考速度下 300 ms 等效行程，之后以 300 ms 过渡到出口目标。恢复连续四帧且过渡完成后返回巡线，6 秒总超时请求停车。

```powershell
gcc -std=c99 -Wall -Werror -I../code -Itests/native_stub -I../user/inc tests/ring_photos_test.c ../code/track_elements.c ../user/src/img_process.c -o "$env:TEMP/ring_photos_test.exe"
& "$env:TEMP/ring_photos_test.exe" tests/fixtures/ring_photos
```

本次通过 440 帧序列检查和 3000 帧不同尺寸随机噪声边界检查，覆盖左右镜像、水平偏移 ±3 像素、孤立岛体/尖角拒绝、顺序错误、候选超时、零速度行程门控、停止重启、计时回绕、图像与三条线只读及数组哨兵。生产转向函数端点正序/倒序回归通过。
旧 `track_elements_test.c`、`edge_tracking_test.c`、`ring_exit_test.c` 使用 `-DTRACK_RING_PHOTO_ENABLE=0` 验证保留的旧模式，分别通过 20356、2044、286 项检查。GCC 编译旧测试时需增加 `-Wno-unused-function`，用于跳过其条件编译分支中保留的未调用测试函数。
Keil Target `nor_sdram_zf_dtcm` 构建完成，ARMClang 6.23，0 错误、0 警告，日志 `Objects/agents_photo_ring_build.log`。图传调用保持注释状态。
静态照片重复回放和镜像/偏移检查覆盖状态逻辑，实际车速、转角持续行程及识别阈值仍需完整行驶图像和实车验证。未烧录，IAR 未验证。

此前版本为直接 V 入环：单侧 V 位置连续确认 2 帧后 S=0→2（CIRCLE）→4（EXIT）→5（GUIDE）→0；关闭 A 识别与几何入口，不经过 CHECK。V 阈值 >20，扫描上沿 34%（120 行图像 y=40..117），取消 65% 门槛。原始三条线只读，持续打角和出口行程门控继续保留。

2026-11-04 回归：20,275 帧元素检查、2,034 次原扫线检查通过。覆盖 V 请求与完成、启动/斑马线门控、持续 V 不重复触发、冷却与重新武装、平滑普通弯道、图像与三条线逐字节不变、停止重启、计时回绕、数组哨兵和 20,000 帧随机输入。

主机编译示例（可用 GCC；本机验证使用已存在的 TinyCC）：

```powershell
gcc -std=c99 -Wall -Werror -I../code -Itests/native_stub -I../user/inc tests/track_elements_test.c ../code/track_elements.c ../user/src/img_process.c -o "$env:TEMP/track_elements_test.exe"
& "$env:TEMP/track_elements_test.exe"
gcc -std=c99 -Wall -Werror -I../code -Itests/native_stub -I../user/inc tests/edge_tracking_test.c ../code/track_elements.c ../user/src/img_process.c -o "$env:TEMP/edge_tracking_test.exe"
& "$env:TEMP/edge_tracking_test.exe"
```

直接打角验证提取生产 main.c 的 apply_steering 函数，使用模拟 PWM/微秒时钟/串口停车，不复制一份转向实现。覆盖左右幅度、500 ms 基础打角、禁止恢复动作前旧角度、新帧到达后才启动 300 ms 过渡、过渡逐帧使用最新目标、停止/重启取消、计时回绕及端点数值颠倒：

```powershell
python tests/direct_turn_test.py --compiler 'C:\path\to\tcc.exe'
```

原扫线回归继续覆盖连续逐行追踪、单行黑区后恢复、白色底部与整帧方向保留、单边宽度估计、左右 35 px A 保留、缺线默认值不制造 A、种子重定位、无关远处区域及 2,000 组随机图像。native_stub 只为主机测试提供类型，不加入 Keil。

Keil Target nor_sdram_zf_dtcm 构建通过，ARMClang 6.21，0 错误、0 警告；本轮日志 Objects/agents_direct_turn_build.log。未烧录、未实车验证、未验证 IAR。50 Hz 舵机的 PWM 为整周期更新，10 ms 软件命令窗口不保证完整物理 PWM 周期或机械动作；主机模拟不能替代硬件验证。

2026-11-10 顶部背景屏蔽：`img_process.h` 中 `IMG_TRACK_IGNORE_TOP_PERCENT=20`，120 行原图的第 0～23 行不参与阈值统计、寻线和叠线显示；下方图像坐标、90～119 行巡线前瞻及环岛参数不变。新增顶部左右杂物交替、多帧历史不受影响和仅赛道区域大津阈值回归；主机 TinyCC 通过 2,044 次带边界保护的扫线和 20,275 帧元素回归。合成场景不能代替实车背景和光照验证。

本次 Keil Target `nor_sdram_zf_dtcm` 构建完成（ARMClang 6.21，0 错误、0 警告），日志 `Objects/agents_background_roi_build.log`；直接打角主机回归也通过（当前配置 500 ms，左右端点正序/倒序）。未烧录、未实车验证、未验证 IAR。

2026-11-10 环岛诊断：`Z` 为累计斑马线次数，不是屏蔽标志；新增屏幕顶部 `B` 显示当前候选/已确认斑马线对环岛的实际屏蔽，`J` 保留最近确认的 A=1/V=2，顶部 `D` 保留其左=1/右=2。原 120 行的 S/D 在定时动作前更新一次，避免只在动作结束清零后才刷新。串口 `elements;` 追加 jump/jump_side/zebra_blocked/transitions，原二进制遥测通道不变；启动、冷却、确认阈值、转角和保持时间不变。

补充左右两侧 Z=1 离开斑马线后恢复 V 触发、候选阶段 B=1 但 present/Z 仍为 0，以及 A/V 事件与方向保留回归。TinyCC 通过 20,295 帧元素、2,044 次扫线及直接打角测试；Keil Target `nor_sdram_zf_dtcm` 构建完成（ARMClang 6.21，0 错误、0 警告），日志 `Objects/agents_ring_diagnostics_build.log`。未烧录、未实车验证、未验证 IAR。当前 500 ms 主循环等待期间不处理新图像，恢复巡线会先使用动作前计算的角度；这是尚未修改的控制限制。

2026-11-10 临时阶段标记：图像左上方第二行（x=0、y=16）显示 `MODE:TURN` / `MODE:FOLLOW`。TURN 在大转角 PWM 下发和计时开始之前刷新，FOLLOW 在恢复巡线 PWM 后立即刷新，并在每帧图像重绘后补画；两段文字等宽，覆盖旧状态。仅增加显示，不改转角、保持时间或识别规则。直接打角主机回归模拟每次 TFT 写入 2 ms，验证整个等待期间显示 TURN、结束/取消后显示 FOLLOW，500 ms PWM 命令窗口不被刷屏延长，左右标定端点正序/倒序均通过。Keil Target `nor_sdram_zf_dtcm` 构建完成（ARMClang 6.21，0 错误、0 警告），日志 `Objects/agents_phase_indicator_build.log`。未烧录、未实车验证、未验证 IAR。

2026-11-10 修复恢复巡线突然收角：`apply_steering()` 在基础打角结束后不再下发入环前图像算出的角度，清掉等待期间的图像完成标志，保持大转角等新帧。首个新帧到达后，从实际打角值向每帧最新巡线目标按时间混合，`TRACK_RING_BLEND_MS=300`，输出继续受原标定端点约束。屏幕阶段为 TURN → BLEND → FOLLOW；A 及舵机角度遥测改为实际下发/保持的角度。500 ms 为基础等待时间，大转角还会延续到新帧接管；无新帧时继续保持最近命令。原 1 s 冷却只屏蔽新的 V 打角请求，不停止巡线或过渡。转角、前瞻、PID、基础保持和冷却原值未改。

主机直接打角回归验证不发送旧角度、延迟新帧不消耗过渡时间、实时变化目标、TURN/BLEND/FOLLOW、TFT 耗时、停止/重启取消、基础及过渡计时回绕和标定端点正序/倒序；20,295 帧元素和 2,044 次扫线回归通过。Keil Target `nor_sdram_zf_dtcm` 构建完成（ARMClang 6.21，0 错误、0 警告），日志 `Objects/agents_steering_handoff_build.log`。未烧录、未实车验证、未验证 IAR；300 ms 是本次初始过渡参数，仍需实车确认。基础打角等待期间仍不处理图像，也未恢复独立的环内/出环控制状态，不能据此保证完整过环。

2026-11-10 持续环岛试验：按用户要求设置最短环内打角 1200 ms、出口确认后继续打角 300 ms；主循环逐帧处理图像，无打角等待循环。出口需入口特征先消失、对侧有效拐点与相连白段开口连续 3 帧满足；选路默认左环选左支、右环选右支，宽白区使用入环前逐行赛道宽度引导，避免对两条岔路求中点。GUIDE 阶段在独立目标与原始扫线一致、边线连续恢复 4 帧且过渡完成后才结束；缺线保留锁定目标。6 秒总超时通过无图像也执行的主循环 Tick 请求停车；实际停车仍由现有 10 ms 电机中断落实，不是主动制动。

新回归：`ring_exit_test.c` 联合真实扫线与元素模块验证 130 帧左右镜像、1200 ms 最短门控、破损拐点排除、出口确认、300 ms 额外保持、原始扫线取错分支时锁定正确出口、恢复、计时回绕及无新帧超时停车。原 20,295 帧元素与 2,044 次扫线回归通过；`direct_turn_test.py` 验证生产控制函数每帧仅一次 PWM 下发、无等待，CIRCLE/EXIT 持续保持、GUIDE 实时过渡、FOLLOW/STOP、停止/重启、回绕及左右端点倒序。Keil `nor_sdram_zf_dtcm` 构建完成，ARMClang 6.21，0 错误、0 警告；日志 `Objects/agents_continuous_ring_build.log`。未烧录、未实车验证、未验证 IAR。回退快照与预览/恢复脚本见 `../backups/README.md`。以下左/右支路规则和出口几何阈值是合成场景验证的试验假设，不能代替实车出口画面验证。

```powershell
gcc -std=c99 -Wall -Werror -I../code -Itests/native_stub -I../user/inc tests/ring_exit_test.c ../code/track_elements.c ../user/src/img_process.c -o "$env:TEMP/ring_exit_test.exe"
& "$env:TEMP/ring_exit_test.exe"
```

2026-11-10 提前入环试验：用户确认舵机左 105/右 81 已为最大可用转角，继续保留 `TRACK_RING_TURN_PERCENT=100`。将 V 阈值 20→16（判定仍为严格大于阈值），新增 `TRACK_JUMP_SCAN_TOP_PERCENT=25`，120 行图像可接受第 30 行及以下的真实跳变，原逻辑为第 41 行及以下。顶部 20% 背景屏蔽、两帧确认、双侧跳变排除和有效边线检查不变；保留用户当前 `TRACK_RING_TURN_MS=800`、出口保持 300 ms、过渡 300 ms 和总超时 6000 ms。此次更早允许空间上较远、幅度较小的 V 触发，提前的毫秒数未做实车测量；不改变最大机械转角。若误触发增多，可先将 V 阈值恢复为 20。

新增左右镜像的第 35 行 V、18 像素 V 两帧触发，以及第 29 行附近的过高特征、丢线和双侧跳变不触发回归；20,337 帧元素、2,044 次扫线、130 帧完整出环和生产舵机控制函数回归通过。`ring_exit_test.c` 的时长断言使用当前配置宏（本次为 800 ms），其历史 PASS 文本仍标为 1200 ms。Keil `nor_sdram_zf_dtcm` 构建完成（ARMClang 6.21，0 错误、0 警告），日志 `Objects/agents_early_ring_entry_build.log`；未烧录、未实车验证、未验证 IAR。此次修改前快照 `../backups/ring_before_early_entry_20261110.zip` 保存两个生产文件、本测试和本说明的原始字节及 SHA-256；原持续环岛试验前的 8 文件备份及回退工具保持原样，不能混作本次两文件回退。

2026-11-11：按用户赛道图（R50=50 cm，通常左侧环入环）修复 CIRCLE/E=0 卡死条件。入口按侧别/坐标判断身份，路径允许连续 2 行/总计 3 行缺失、有效覆盖至少 85%；明确分叉可替代完美拐点作为出口几何证据，普通变宽仍需拐点。修复选定一支后另一支不再被统计为可见分叉的问题。默认按近处道路方向选支，避免左环固定选左支再次绕入圆环。新增 A/C/P/O/F 屏幕诊断，串口 opening/path/blocked/travel/measured。速度门控由最新两轮编码器快照积分估算，PIT 算法和周期不改，两个共享计数增加 volatile，主循环短临界区获取一致快照。V 阈值保留用户当前 19，机械端点、速度目标和 PID 不变。

回归：286 帧真实扫线+环岛流程（含 20/40/60 速度门控、短缺口/长缺口、无拐点分叉、入口身份与前向选路），20,337 帧元素、2,044 次扫线及生产转向函数回归通过。完整参数含义、F 指标及回退快照见 `../backups/README_exit_gate_fix_20261111.md`。Keil Target `nor_sdram_zf_dtcm` 构建通过（ARMClang 6.21，0 错误、0 警告），日志 `Objects/agents_motion_exit_fix_build.log`；未烧录、未硬件验证、未验证 IAR。缺少 cm/s 换算，参考时间仅为试验起点，不能据此保证实际过环。

2026-11-11 入环误判收紧：默认 A→同侧 V 确认（CHECK 不大打角、不清巡线 PID），候选 1500 ms 超时；V 阈值回到 20，检测上沿 34%。斑马线从整行改为估计赛道内部 75% 窗口，减少路外杂物影响；B 取消待确认候选及初始 300 ms 内误入环，取消后直接回本帧巡线角度。J/K 为历史记录，需结合 MODE、底部角度 A、F 判定实际阶段。本轮没有进一步放宽真实环内的出口条件。20,431 帧元素、2,044 次扫线、326 帧出环和生产转向函数回归通过；Keil 构建 0 错误、0 警告，日志 `Objects/agents_entry_stabilize_build.log`。未烧录、未实车验证、未验证 IAR；完整说明与回退快照见 `../backups/README_entry_stabilize_20261111.md`。

2026-11-11 入环位置关联：对比最早提交发现 A=30 后曾降到 18，本轮恢复 A=30/V=20，保持 A→同侧 V。连续帧不再只匹配类型/侧别，而需坐标相近（188×120 基准 x≤12、y≤8）；后续 A/V 不得远离已锁定 A（x/y≤32），其他侧或远处新 A 不覆盖候选，同一 A 缓慢移动可跟踪但不延长 1500 ms 超时。本轮只改两个生产文件，没有更改出口逻辑、PID、硬件标定、图像提线或环内时间。新增 25 px 弱 A 接 V、帧间不同位置 A/V 假连续、相距很远 A/V、远处 A 偷换候选的拒绝回归，以及真实局部 V 小幅移动的通过回归；旧代码已复现第一种误触发，修改后全部通过。20,525 帧元素、2,044 次扫线和 326 帧完整模拟环岛回归通过；Keil 构建 0 错误、0 警告，日志 `Objects/agents_spatial_entry_guard_build.log`。未烧录、未实车验证、未验证 IAR。说明及回退快照见 `../backups/README_spatial_entry_guard_20261111.md`。


2026-11-11 缺边开口入口：用户照片中内侧黑区尖端的上方已丢边，下面轮廓连续，不能要求它一定产生两个有效坐标间的 A/V 跳变。保留 A=30/V=20、同侧与空间关联、普通弯道排除，另加独立的强几何路径：尖端距画面侧边至少 12 px、上方 6 行至少 80% 缺边且开口区域至少 85% 白色、下方 10 行连续平滑向外展开且累计变化至少 4 px、尖端处真实三黑两白边界、对侧 ±20 行窗口至少 90% 可见且相对直线误差不超过 4 px（均按 188×120 缩放）。同侧且位置相近连续 3 帧才开始大打角，断帧或位置跳远清计数；部分几何证据不能充当经典 A 再拼一个 V。几何入口确认后，同类入口消失才允许后续出口门控。原出口行程、时间、方向策略及舵机标定未改。

新增 `ring_geometry_test.c` 使用按 TFT 照片外形构造的示意二值图，联合生产提线器验证无传统 A/V 时的左右入口、连续 3 帧、位置移动、入口残留/消失、普通曲线贴边、无尖端丢边、对侧曲线、黑色遮挡、白屏、空间跳跃、重启及输入只读；不是照片原始摄像头数据回放。入环前第二行 `G` 是几何连续帧数，1/2 尚未大打角，第三帧切为 CIRCLE 和原有出口 `E`。入环前 `F`：N 无合格内部尖端，S 下方轮廓/尖端像素不符，C 对侧边界不够直或不可见，W 非白色开口，X 双侧歧义，- 通过；入环后 F 恢复原出口含义。第三行 A/C/P/O 仍为出口门控，A 不代表入口 A 跳变。传统跳变仍看顶部 J/D，几何路径不会伪造 J=1/2。串口 `elements;` 追加 entry_source（1 经典、2 几何）、geo_frames/side/x/y/reason。

```powershell
gcc -std=c99 -Wall -Werror -I../code -Itests/native_stub -I../user/inc tests/ring_geometry_test.c ../code/track_elements.c ../user/src/img_process.c -o "$env:TEMP/ring_geometry_test.exe"
& "$env:TEMP/ring_geometry_test.exe"
```

本轮最终验证：TinyCC 通过 308 帧新入口回归、20,525 帧元素回归、2,044 次边界提取、326 帧出环生命周期及生产转向函数左右端点正序/倒序回归。Keil Target `nor_sdram_zf_dtcm` 构建完成（本机 ARMClang 6.21，0 错误、0 警告），日志 `Objects/agents_geometry_entry_build.log`；未烧录、未实车验证、未验证 IAR。说明和修改前快照见 `../backups/README_geometry_entry_20261111.md`。


2026-11-11 后续调整：用户反馈在入口 A 附近过早大打角，要求等 V 到画面更下方。本轮新增 `TRACK_JUMP_V_MIN_ROW_PERCENT=65`，仅入环前接受 y≥floor(rows×65/100) 的 V，过高 V 直接跳过并继续寻找 A；经典 A 的扫描上沿仍为 34%。120 行图像下 A 的特征坐标为 y=40..118，V 为 y=78..117，都是从 0 起始。原 125×100 图像显示区域中 V 位于约 y=65 及以下，坐标不指整个 TFT 高度。A/V 均要求相邻行两端存在真实边线，方向归一化后严格 >30/>20 像素；两帧确认和空间关联保留。

同时修正此前几何路径的直接打角行为：G 达到 3 仅锁定入口候选、进入 CHECK/S=1；候选消失后继续等待同侧且位置关联的低位 V（最多 1500 ms），不直接进 CIRCLE。低位 V 连续 2 帧后才进 CIRCLE/S=2、K 增加；此时跟踪真正触发的 V 是否离开。此前“G 第 3 帧直接 CIRCLE”的记录是历史行为，本轮已替换。G 无命中可以为 0，但已确认候选仍在 CHECK 等 V；J 继续只代表经典跳变历史。

回归示意图更新：保留原 A 特征位置，将合法入环 V 移至下方；新增左右镜像 A 和过高 V 同帧出现时只确认 A、V 在门限前一行不触发而恰好到达门限连续两帧触发、V 幅值等于 20 不触发而 21 触发、几何候选独立存在不打角、候选超时和实际 V 残留等检查。参数调节及回退快照见 `../backups/README_lower_v_gate_20261111.md`。

最终验证：386 帧入口位置/候选回归、20,525 帧元素回归、2,044 次提线、326 帧出环和生产转向端点正/倒序回归通过。Keil Target nor_sdram_zf_dtcm 构建完成（ARMClang 6.21，0 错误、0 警告），日志 Objects/agents_lower_v_gate_build.log；未烧录、未实车验证、未验证 IAR。


2026-11-11 直接 V 恢复版：TRACK_RING_REQUIRE_AV=0、TRACK_RING_GEOM_ENABLE=0；A 不再生成跳变结果，较近的 A 也不会覆盖同侧已找到的 V。屏幕恢复 E 出口确认计数，F 为出口原因，撤下 G。V 自身仍需同侧、位置连续两帧，保留双侧 V 排除、缺线排除、起跑/冷却、斑马屏蔽。移除刚加入的 65% 限制，V 入环前的上沿跟随 TRACK_JUMP_SCAN_TOP_PERCENT=34。V=20 和当前 1200/300 行程量及端点继续保留。

track_elements_test.c 新增直接 V 分支，实际提线器联合检查：无 A 即触发、A 单独不识别、几何尖端单独不触发、较近 A 不覆盖 V、阈值 20/21 边界、扫描上沿前一行/恰好到达、两帧与位置连续、双侧排除、冷却与重启、斑马屏蔽、输入只读及随机边界。ring_exit_test.c 在直接 V 配置下不先喂 A，验证完整出环。edge_tracking_test.c 仍验证真实 A 形状的提线保留，同时要求本模式不确认 A。ring_geometry_test.c 为 A/V+几何模式的历史专项，在当前模式明确输出 SKIP，不计入本版通过项。

本版用户说明见 ../README_直接V入环版本说明_20261111.md；修改前 9 文件快照为 ../backups/ring_before_direct_v_restore_20261111.zip（含用户现场 A=10 的配置原文）。此前 A/V 与几何入口记录均为历史记录，以本页顶部和本版说明为准。

本轮最终验证：本机 TinyCC 回归：20,356 帧元素/直接 V 检查、2,044 次带边界保护的实际提线、286 帧出口生命周期通过；生产转向函数正常/倒序端点回归通过。Keil Target nor_sdram_zf_dtcm 构建完成（ARMClang 6.21），0 错误、0 警告；日志 Objects/agents_direct_v_restore_build.log，固件 Objects/rt1064.axf。 未烧录、未实车验证、未验证 IAR。
