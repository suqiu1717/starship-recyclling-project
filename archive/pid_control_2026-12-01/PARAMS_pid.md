# 参数归属与 boot 模板

## 原则

- 每个 CPU 的 **boot 文件**拥有自己的参数 lexicon：`GLOBAL SH_PARAMS` /
  `GLOBAL SHIP_PARAMS` 等。不要建共享的 `config.ks`。
- `main/`、`guidance/`、`predict/` 只接收 `params` 参数，不直接读全局参数。
  这样台架测试可以传入合成参数，也不会出现“某个模块偷偷改了全局”。
- `data/` 放**测量值/预设**（sep 模式推力、站点坐标、气动表、下降剖面），
  不放可以现场调的增益。
- 一个 boot profile 对应一个 CPU/任务。星舰本体和 Super Heavy 助推器用不同的
  boot 文件，不要在一个文件里用很多开关堆两套逻辑。

## 参数分组（建议）

| 组 | 键示例 | 说明 |
|---|---|---|
| 运行 | `kOSIPU`、`logPath` | IPU、日志路径 |
| 目标 | `landingSiteUse`、`siteName`、`altitudeOffset` | 站点/塔/落点选择 |
| 发动机 | `engineTags`、`engineMode*` | 标签、SEP 模式索引/数据 |
| 阶段开关 | `enableBoostback`、`enableEntryBurn` | 跳过某段的调试开关 |
| 制导增益 | `verticalKp/Kd`、`horizKp/Kd`、`maxTilt` | 闭环参数（PD） |
| 翻转 | `flipDoneAngle`、`flipMaxStoppingTime`、`flipBudgetTime` | 最快翻转：直接命令竖直；翻转速率/完成角/预算估计 |
| 预测 | `predictPeriod`、`maxAge`、`aeroTable` | 预测周期/有效性/数据源 |
| 再入制导 | `guidancePeriod`、`handoverAGL`、`handoverMissMax`、`bankMax`、`alphaMach/alphaDeg` | 2 s 预测-校正、交接门禁、bank/AoA 包线 |
| 安全 | `minTWR`、`maxAttitudeError`、`abortAltitude` | 中止门限 |

## boot 模板

```kos
// 星舰 / Super Heavy recovery profile.
// 长度 m、时间 s、速度 m/s、质量 t、角度 deg。
GLOBAL SH_PARAMS IS LEXICON(
    "kOSIPU", 2000,
    "logPath", "0:/logs/flight.log",

    // 目标与站点
    "landingSiteUse", "waypoint",
    "landingSiteWaypoint", "VAB",
    "altitudeOffset", 0,

    // 发动机标签（在 VAB 的 kOS Name Tag 设置）
    "engineTags", LIST("raptor1", "raptor2", "raptor3"),

    // 阶段开关
    "enableBoostback", TRUE,
    "enableEntryBurn", TRUE,

    // 制导/预测/安全参数
    "predictPeriod", 0.5,
    "predictMaxAge", 1.0,
    "minTWR", 1.15
).

// 可选的 profile 钩子：只做 SteeringManager/部件字段等载具特定设置。
FUNCTION sh_pre_boostback_hook {
    SET STEERINGMANAGER:PITCHTS TO 8.
    SET STEERINGMANAGER:YAWTS TO 8.
    SET STEERINGMANAGER:ROLLTS TO 2.
}

RUNPATH("0:/main/executive.ks").
```

## 数据 vs 参数

- 从探针/飞行日志测出来的值 → `data/`（例如 `data/engines/sep_modes.ks`）。
- 飞行中要反复试的值 → boot 的 lexicon（例如增益、门限、开关）。
- 同一个值不要在两处各写一份；boot 可以引用 `data/` 里的 lexicon，但不要复制
  后各自修改。

## 校验

- `main/executive.ks` 在开始前调用一次 `main_validate_params(params)`，缺键/越界
  直接打印并返回 FALSE。
- kOS 不保证短路求值；可选键用嵌套 `IF params:HASKEY("x") { ... }`，不要写
  `IF params:HASKEY("x") AND params["x"] > 0`。
- 数值范围检查要包含：质量/推力为正、`maxAge` 为正、门限高度在合理区间、
  增益不为负；失败信息带键名和当前值。

## 再入制导参数（`guidance/reentry.ks`）

`rnt_settings(params)` 会把传入 lexicon 与 `rnt_defaults()` 合并；缺键用默认。
默认值：

| 键 | 默认 | 说明 |
|---|---|---|
| `guidancePeriod` | 2 | 制导/预测周期（s） |
| `guidanceDuty` | 2.0 | 下次预测至少等 `guidanceDuty×predictSeconds`，保证控制窗口 |
| `predictBudget` | 0.85 | 超过这个耗时就不再追加 lateral/footprint 预测（s） |
| `predictGround` | TRUE | TRUE=预测到地面撞击点；FALSE=预测到地面+handoverAGL |
| `handoverAGL` | 600 | 交给 `guidance/landing.ks` 的高度（m AGL） |
| `handoverMissMax` | 200 | 允许干净交接的最大预测 miss（m） |
| `bankMin`/`bankMax` | 0 / 85 | bank 幅度包线（deg） |
| `bankInitial` | 60 | 首次进入制导的 bank 幅度（deg） |
| `bankRate` | 5 | 每个制导周期 bank 幅度最大变化（deg） |
| `rangeGain` | 0.00002 | 还没有 secant 历史时的首周期增益（deg/m） |
| `rangeTol` | 2000 | range 误差死区（m） |
| `lateralDeadband` | 5000 | crossrange 死区（m），小于它不做 cross→bank 修正 |
| `footprintEvery` | 10 | 每 N 个周期做一次可达 range 包线检查 |
| `alphaMach` | `LIST(0,1,5,10,20,40)` | AoA 时间表的 Mach 节点 |
| `alphaDeg` | `LIST(20,30,45,60,70,70)` | 对应名义 AoA（deg，腹部） |
| `alphaBiasMax` | 8 | AoA 偏置限幅（deg） |
| `alphaBiasRate` | 1 | 每周期 AoA 偏置最大变化（deg） |

控制组（详见 `docs/CONTROL.md`）：

| 键 | 默认 | 说明 |
|---|---|---|
| `controlPeriod` | 0.05 | 控制 tick（s） |
| `cmdAoaRate` | 10 | 应用 AoA 目标的平滑速率（deg/s）；太慢会在再入初段追不上发散 |
| `cmdBankRate` | 15 | 应用 bank 目标的平滑速率（deg/s） |
| `ctlSlewDtMax` | 0.2 | 平滑用的最大 dt（s） |
| `armDelay` | 2 | init 后等待多久开始控制（s） |
| `armAGLMin` | 700 | 低于这个 AGL 拒绝接管 |
| `aoaMin`/`aoaMax` | 0 / 80 | 应用 AoA 包线（deg） |
| `bankErrMax` | 45 | bank PID 误差限幅（deg），避免 ±180° 直接满舵 |
| `crossBankGain` | -0.00005 | 横向 crossRange→bank 增益（deg/m，正 cross→负 bank） |
| `rollErrSign` | 1 | bank 误差符号；v39 实测正 roll 输出使 bank 增大，故 +1 |
| `bankAoaMin` | 30 | AoA 低于此值时 bank 无意义，roll 通道不做 bank 跟踪（deg） |
| `bankLiftMin` | 1.0 | 升力加速度低于此值时不控 bank（m/s²） |
| `pitchSign`/`yawSign`/`rollSign` | 1 / -1 / 1 | **直接 SHIP:CONTROL** 的 plant 符号；用 rcp.ks sign 模式标定 |
| `pitchMin/Max` 等 | -0.5 / 0.5 | PIDLOOP 输出限幅（同时用作 SHIP:CONTROL 限幅） |
| `maxControlFail` | 20 | 连续控制失败多少次后释放 |
| `signCalibrated` | FALSE | FALSE 时 `rnt_run` 拒绝接管 |
| `pitchKp/Ki/Kd` | 0.03 / 0.005 / 0.12 | pitch PIDLOOP（P/I）+ 机体角速度 D |
| `yawKp/Ki/Kd` | 0.03 / 0.001 / 0.02 | yaw PIDLOOP（P/I）+ 机体角速度 D |
| `rollKp/Ki/Kd` | 0.02 / 0.005 / 0.01 | roll PIDLOOP（P/I）+ 机体角速度 D |
| `yawAoaMax` | 180 | 保留键；yaw 现在用 AoS，不再按 AoA 门控 |
| `aosErrMax` | 30 | yaw 的侧滑角误差限幅（deg） |
| `wingPitchSign`/`wingYawSign`/`wingRollSign`、`useReactionWheels`、`wingParams` | 旧键 | **已停用**；仅为兼容旧探针保留，控制路径不读 |

注意：

- 这些参数**还没有接进 boot**。当前由 `tools/tests/reentry_probe.ks`（只读）
  和 `tools/tests/rcp.ks`（闭环）传入；接 boot 时把同名键
  放进 boot lexicon 即可。
- `alphaDeg` 是名义腹部 AoA；实际 `aoaCmd = 查表(Mach) + alphaBias`，
  `alphaBias` 只在 bank 饱和时慢调。
- 数千 km 纵向/数百 km 横向误差可能超出升力包线；`footprintEvery` 的
  检查会把 `valid` 置 FALSE，但控制环不会因此释放（保持最后指令）。
- `bankRate` 5°/2 s 是制导层的保守值。
- 直接 SHIP:CONTROL 的原生舵面 + 反作用轮是一个组合 plant；`pitchSign/
  yawSign/rollSign` 必须用 rcp.ks `sign` 模式在襟翼展开后重新测，不能沿用旧
  混控/轮子符号。pitch 看 `aoaSign`（正指令是否让几何 AoA 增大），yaw 看
  `hdgDelta`，roll 用 `hold` 给 ±bank 偏置确认 bank 方向。
- PIDLOOP 只负责 P/I（`Kd` 固定传 0）；D 项在 PID 外直接乘机体角速度
  `rateP/rateR/rateY`，避免把 applied 目标速率当成误差导数。
  积分靠输出限幅、kOS 退积分、小 Ki 和 invalid/handover 重建控制。
- `rollErrSign=+1` 是 v39 实测的 bank 误差方向（正 roll 输出 → bank 增大）；
  若后续 bank 又反向，先确认 `rollSign`，再单独翻 `rollErrSign`。

## 变更记录

| 日期 | 变更 | 原因 |
|---|---|---|
| 2026-11-25 | 初版：参数归 boot，data 只放测量值 | 目录分类规划 |
| 2026-11-29 | 加再入制导参数组（`rnt_defaults()`） | FAR + 3DOF 再入预测-校正 |
| 2026-11-29 | 加控制组（符号/平滑/门禁） | 再入闭环姿态控制 |
