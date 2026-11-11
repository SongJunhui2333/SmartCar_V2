# 持续环岛试验的回退备份

`ring_before_continuous_20261110.zip` 保存本次持续环内控制修改前的 8 个源码/测试/说明文件原始字节，并包含 SHA-256 清单。它包含当时已有的未提交修改，不是 Git HEAD；没有暂存、提交或重置 Git。

从 `demo/mdk` 先预览：

```powershell
python .\backups\restore_ring_before_continuous.py
```

确需回到上一个版本时执行：

```powershell
python .\backups\restore_ring_before_continuous.py --apply
```

恢复前会再保存当前版本的这 8 个文件为 `ring_trial_before_restore_时间.zip`；只覆盖清单中的文件，不重置 Git 索引，不操作硬件。恢复完成后需在 Keil 对 `nor_sdram_zf_dtcm` 执行 Rebuild，再自行烧录。新增的 `tests/ring_exit_test.c` 是本次试验专用测试，恢复后不用于旧版回归；它不会加入固件工程。

当前试验：环内持续同方向打角，最短 1200 ms；入口跳变消失后，出口对侧拐点和相连白色支路开口连续 3 帧确认；再保持打角 300 ms，然后按锁定支路引导。出口恢复连续确认后交给普通巡线。总环岛超时 6 秒请求停车，即使没有新图像也检查；显式重新起跑清除本轮状态。

左环选左支、右环选右支是根据本次用户描述采用的试验规则，参数 `TRACK_RING_EXIT_TOWARD_RING=1`，不是所有赛道都通用。1200 ms 是最短保持时间，不是强制结束时间；出口没确认会继续保持直到确认或总超时。转向仍为原标定范围的 100%，机械端点、车速和 PID 未改。

屏幕 `MODE:CIRCLE` / `MODE:EXIT` / `MODE:GUIDE` / `MODE:FOLLOW` 分别表示环内、出口额外保持、出口引导、普通巡线；`MODE:STOP` 表示停止。S 对应 2/4/5/0；D 在环岛处理期间锁定。第二行右侧 E 是出口确认连续帧数，底部 E 仍是控制误差。

已通过主机合成回归与本机 Keil Target 构建（ARMClang 6.21，0 错误、0 警告；日志 `Objects/agents_continuous_ring_build.log`）。尚未烧录、实车验证或验证 IAR；图像选路规则与阈值仍需根据实车出口画面调整。
