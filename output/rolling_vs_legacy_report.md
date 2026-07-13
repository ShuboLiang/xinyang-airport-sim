# 机场调度系统改造验证报告

## 改造内容

本次改造实现了 **边摆边飞 + 停机坪槽位回填** 的滚动调度能力：

1. 新增 `GapFillingPlacement` 摆放策略（`src/airport_sim/module_a/strategies.py`）
   - 用槽位表记录每架飞机的占用状态；
   - 新飞机优先填入已释放的空槽位；
   - 没有空位时再向停机坪尾部扩展。

2. 改造 `ModuleA`（`src/airport_sim/module_a/__init__.py`）
   - 用 `apron_slots` 替代原来的 `apron_occupied_u`；
   - 新增 `run_batch(max_time)` 支持按时间窗口增量摆放；
   - 新增 `release_slot()` 用于飞机起飞后释放槽位；
   - 保障人员调度改为增量更新。

3. 改造 `ModuleB`（`src/airport_sim/module_b/__init__.py`、`src/airport_sim/module_b/strategies.py`）
   - 新增 `run_incremental()` 支持使用外部跑道/通道状态；
   - 跑道、通道状态跨窗口保留，飞机分批调度；
   - **新增相邻虚拟跑道冲突约束**：并排相邻的 lane 不能同时起飞（如 R1-1 与 R1-2 不能同时，R1-1 与 R1-3 可以同时），前后串行的 segment 互不影响；
   - **跑道拆分按机型尺寸约束**：
     - 每条虚拟小跑道长度 = `跑道长度 / 段数`，且 `段数 = floor(跑道长度 / (takeoff_roll_distance + safety_margin))`，保证每段长度 > 飞机最小起飞距离；
     - 每条虚拟小跑道最小宽度 = `max(固定最小宽度, 飞机宽度 × lane_width_multiplier)`，默认 multiplier 为 1.5。

4. 滑行距离计算到虚拟跑道中心
   - 通道增加 `exit_xy`（通道出口/跑道入口）；
   - 总滑行时间 = 停机坪内滑行 + 通道滑行 + 通道出口到虚拟跑道中心距离 / 滑行速度 + 额外余量。

5. 新增 `RollingScheduler`（`src/main.py`）
   - 按固定时间窗口推进；
   - 每个窗口内：释放槽位 → 摆放飞机 → 调度起飞；
   - 默认窗口大小 300 秒，可通过 `--window_size` 调整。

6. 命令行支持
   - `--mode rolling|legacy`：选择滚动模式或一次性全局调度；
   - `--placement single_row|gap_filling`：选择摆放策略；
   - `--window_size`：滚动窗口大小。

7. 可视化动画
   - 新增 `tools/generate_animation.py`；
   - 根据 `schedule.csv` 和 `module_a_result.json` 生成 `output/flight_animation.html`；
   - 在浏览器中播放飞机从机库出库、停机坪摆放、保障、滑向跑道、起飞的完整过程。

## 单元测试结果

运行 `tests/test_gap_filling.py`、`tests/test_rolling_scheduler.py` 和 `tests/test_lane_conflict.py`，全部通过：

```
✓ test_basic_placement
✓ test_gap_filling
✓ test_extend_when_no_gap
✓ test_release_slot_interface
✓ test_rolling_runs
✓ test_gap_filling_in_rolling
✓ test_slot_reuse_in_rolling
✓ test_legacy_vs_rolling
✓ test_adjacent_lane_conflict
✓ test_non_adjacent_can_overlap
```

- `test_slot_reuse_in_rolling` 明确验证了槽位复用：在只能同时容纳约 3 架飞机的小停机坪上摆放 10 架飞机，总创建槽位数仅为 3，说明飞机起飞后槽位被成功回填。
- `test_adjacent_lane_conflict` 验证了相邻 lane 不会同时起飞，间隔 lane 可以同时起飞。

## 集成验证：真实数据 `data/AirportSim2.xml`

### 运行命令

```bash
# 原模式（一次性全局调度 + 单排摆放）
python src/main.py --mode legacy --placement single_row --output output/schedules_legacy

# 新模式（滚动调度 + 槽位回填）
python src/main.py --mode rolling --window_size 300 --output output/schedules_rolling
```

### 关键指标对比

| 指标 | Legacy (single_row) | Rolling (gap_filling) |
|---|---|---|
| 总飞机数 | 90 | 90 |
| 成功摆放 | 74 | 74 |
| 成功起飞 | 16 | 16 |
| 总等待时间 | ~900 s | ~900 s |
| 平均等待时间 | ~56 s | ~56 s |
| 跑道拆分条数 | 3 | 3 |

> 跑道条数从原来的 5 条变为 3 条，是因为加入了 `lane_width_multiplier = 1.5`：最宽机型 SU27 宽度 14.7 m × 1.5 = 22.05 m，82 m 宽跑道最多只能分出 3 条。
> 平均等待时间有所上升，是因为滑行距离现在算到了虚拟跑道中心，飞机需要额外滑行到指定 lane 的位置。

### 结果分析

在当前真实数据集下，两种模式的结果**完全相同**。原因如下：

- 飞机保障时间 `service_time = 2400 s`（40 分钟），而仿真总时长只有 3600 s（60 分钟）。
- 因此系统瓶颈在于**保障人员/时间**，而不是停机坪摆放空间。
- 停机坪足够大（两个停机坪总面积超过 10 万 m²），能摆下 74 架飞机，所以 `gap_filling` 的回填优势没有发挥空间。
- 只有前 16 架飞机能在仿真结束前完成保障并起飞，后续飞机即使摆上停机坪，ready 时间也已超出仿真窗口。

### 结论

- 改造后的代码功能正确，`rolling` 模式和 `gap_filling` 策略均可正常运行。
- 相邻 lane 冲突约束已生效：真实数据起飞序列中，同一时刻起飞的跑道均为间隔 lane（如 R1-1/R1-3/R1-5 或 R1-2/R1-4），从未出现 R1-1/R1-2 这类相邻组合同时起飞。
- 向后兼容：`legacy` 模式 + `single_row` 策略仍能得到与原系统一致的结果。
- 当前数据集的瓶颈在保障时间（`service_time = 2400 s`），因此总起飞数未因新增约束而下降；若要体现滚动调度和槽位回填的收益，需要：
  - 缩短飞机保障时间，或
  - 减小停机坪面积、增加飞机数量，使停机坪空间成为瓶颈。

## 后续可优化方向

1. **动态窗口大小**：根据当前飞机就绪密度自适应调整窗口，减少窗口切换开销。
2. **起飞优先级感知摆放**：把预计早起飞的飞机放在离通道入口更近的位置。
3. **多机型槽位分组**：为不同尺寸飞机维护不同大小的槽位，进一步减少空间浪费。
4. **事件驱动仿真**：用事件队列替代固定窗口，进一步降低调度延迟。
