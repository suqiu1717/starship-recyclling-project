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
| `bankMin`/`bankMax` | 0 / 85 | bank 幅度包线（deg）；v7 RCP 对 entry 设 `0/0`，transition 内部覆盖回 `0/0` |
| `bankInitial` | 60 | 首次进入制导的 bank 幅度（deg） |
| `bankRate` | 5 | 每个制导周期 bank 幅度最大变化（deg） |
| `rangeGain` | 0.00002 | 还没有 secant 历史时的首周期增益（deg/m） |
| `rangeTol` | 2000 | range 误差死区（m） |
| `velocityErrorFrame` | FALSE | TRUE=range/cross 用速度基准的预测落点 miss 投影；v7 起 RCP 对 entry 设 TRUE，lowalt/transition 内部也设 TRUE |
| `lateralDeadband` | 5000 | crossrange 死区（m），小于它不做 cross→bank 修正 |
| `footprintEvery` | 10 | 每 N 个周期做一次可达 range 包线检查 |
| `alphaMach` | `LIST(0,1,5,10,20,40)` | AoA 时间表的 Mach 节点 |
| `alphaDeg` | `LIST(20,30,45,60,70,70)` | 对应名义 AoA（deg，腹部） |
| `alphaBiasMax` | 8 | AoA 正向偏置限幅（deg） |
| `alphaBiasMin` | -8 | 负向 bias 下限（deg，独立于正向） |
| `alphaBiasRate` | 1 | 每周期 AoA 偏置最大变化（deg） |
| `alphaBiasSign` | 1 | +1 过冲降 AoA；-1 过冲抬 AoA（旧符号） |
| `lowMachAoaMach` | 2.5 | 低 Mach 保护阈值（Mach） |
| `lowMachAoaMin` | 40 | 低 Mach AoA 指令下限（deg） |
| `lowMachLateralGain` | -0.00015 (v24) | entry 横向 yaw 比例（deg/m） |
| `lowMachLateralYawMax` | 4 (v24) | entry 横向 yaw 上限（deg） |
| `lowMachLateralDeadband` | 1000 (v24) | crossRange 死区（m） |
| `handoverSpeed` | 0 | 0=关闭；速度低于该值且 AGL 高于 `handoverAGLMin` 时结束 entry；v9 起不再要求下沉 |
| `handoverAGLMin` | 0 | 速度交接门限的高度下限（m AGL） |
| `handoverKeepControl` | FALSE | 速度交接时不释放控制/襟翼，交给下一阶段 |
| `entryStartAGL` | 100000 | entry 高于该 AGL 只等待、不初始化控制；低于它才启动 |

高空段参数（`guidance/highalt.ks`）：

| 键 | 默认 | 说明 |
|---|---|---|
| `transitionStartAGL` | 55000 | 高空段接管高度（m AGL）；速度门限已取消 |
| `transitionExitAGL` | 35000 | 保留参数；v19 起高空段固定到25 km 交接 |
| `transitionHandoverError` | 1000 | 保留参数；v19 起不再按 rangeError 提前交接 |
| `transitionHandoverMinAGL` | 25000 | 高空段→低空段固定交接高度（m AGL） |
| `transitionGuidancePeriod` | 1.5 (v27) | 高空段制导周期（s） |
| `transitionAoaMin` | 0 | 过渡段独立 AoA 下限（deg） |
| `transitionAoaMax` | 90 | 过渡段独立 AoA 上限（deg） |
| `transitionRangeSign` | -1 | 过渡段纵向修正符号（alphaBiasSign） |
| `transitionRangeRate` | 1 (v28) | 高空段 alphaBias 每周期步长（deg） |
| `transitionRangeMax` | 19 (v17) | 过渡段 alphaBias 上限（deg） |
| `transitionKeepControl` | FALSE | TRUE=transition 退出保留控制供 lowalt 复用 |
| `transitionFineStep` | 1.0 (v22) | highalt 20–40 km 预测步长（s） |
| `transitionFineAGLMin` | 20000 (v22) | 细步长下限（m AGL） |
| `transitionFineAGLMax` | 40000 (v22) | 细步长上限（m AGL） |
| `transitionPredictionJumpLimit` | 12000 (v26) | highalt range 跳变保持阈值（m）；0=关闭 |
| `transitionPredictionJumpHoldMax` | 2 (v26) | 连续保持的最大周期数 |
| `transitionPredictionJumpAGLMin` | 25000 (v26) | 保持启用下限（m AGL） |
| `transitionPredictionJumpAGLMax` | 35000 (v26) | 保持启用上限（m AGL） |
| `transitionRangeMin` | -10 | 过渡段 alphaBias 下限（deg） |
| `transitionRangeInitial` | 0 | 进入过渡段时 RNT_ALPHA_BIAS 的初值（deg） |
| `transitionYawMax` | 35 | 过渡段偏航横向修正最大偏置（deg） |
| `transitionYawRate` | 4 (v29) | 偏航偏置每制导周期步长（deg） |
| `transitionYawGain` | 0.006 (v34) | highalt cross→yaw 增益（deg/m） |
| `transitionYawDamp` | 0.01 (v34) | highalt crossRate→yaw 阻尼（deg/(m/s)） |
| `transitionYawSign` | -1 | 偏航偏置方向；-1：cross>0 时向左偏航 |
| `transitionYawInitial` | 0 | 进入过渡段时偏航偏置初值（deg） |
| `transitionYawCrossTol` | 500 | 偏航修正的 crossRange 死区（m） |
| `transitionDisableRoll` | FALSE (v17) | TRUE=强制 roll 输出为0 |
| `transitionRollVelocityRef` | TRUE (v13) | TRUE=transition 的 roll0 参考速度坐标 |
| `transitionRollGain` | 0.5 (v17) | FAR bank→rollTrim 闭环增益 |
| `transitionRollMax` | 20 | rollTrim 限幅（deg） |
| `transitionRollSign` | 1 (v11 A/B) | bank→rollTrim 方向 |
| `transitionBank` | 0 | 过渡段 bank 渐隐目标（deg） |

v74 起 transition 不再设置 `transitionAoa`：AoA 由 entry 的 Mach 调度 +
`alphaBias`/落点预测决定；v76 起过渡段用独立 `transitionAoaMin/Max`
覆盖 entry 的 AoA 包线和 low-Mach 下限；`transitionBank` 仍按高度进度
渐隐到0。

预测器可选 `alphaProfile`（`LEXICON(startAgl, exitAgl, startAoa, targetAoa)`）：按高度把未来 nominal AoA 计入积分预测。v74 起 transition 不再设置它，保留给后续需要预测未来剖面的阶段。

rcp transition 模式另用 `entryAimOffset`（m，默认 0；v72/v73 曾用 +50/+70 km 试验）：entry 的瞄准点向 pad 外延伸；transition 仍瞄真实 pad。该参数属于测试/交接调度，不是 `rnt_settings` 的制导增益。

低空段参数（`guidance/lowalt.ks`）：

| 键 | 默认 | 说明 |
|---|---|---|
| `lowAltStartAGL` | 25000 | 低空段起点（m AGL） |
| `lowAltExitAGL` | 1100 (v30) | 低空段结束（m AGL） |
| `autoLanding` | TRUE (v36) | RCP lowalt 退出后自动启动 landing boot |
| `preIgnitionHold` | TRUE (v37) | landing 在 ignitionAGL 前保持预点火姿态 |
| `recoveryMode` | pad (v57) | `pad`=原行为；`tower`=允许分级关机 |
| `postFlipShutdownEnabled` | FALSE (v57) | 仅塔捕时设为 TRUE；pad 忽略 |
| `postFlipShutdownOrder` | raptor1,raptor3,raptor2 (v54) | 关机顺序；最后一台留到 cutoff |
| `postFlipShutdownDv` | 33,36 (v56) | 前两台关机的垂直速度下降量（m/s）；使关机落在最终悬停段 |
| `postFlipShutdownMaxAngle` | 5 (v54) | 允许开始关机的最大竖直夹角（deg） |
| `preIgnitionAoA` | 90 (v39/v51) | 预点火接管瞬间目标 AoA；v51 此后锁定不重算（deg） |
| `preIgnitionStartEngine` | TRUE (v40/v41) | 预点火只点火，不控油门 |
| `flipSlewTime` | 5.0 (v42) | 翻转参考轨迹时间（s）；平滑转入竖直 |
| `landingRefDecel` | 6.2 (v38) | landing burn 参考净减速度（m/s²） |
| `landingRefHT` | 70 (v38) | 参考线性收尾高度（m） |
| `landingRefVT` | 21.2 (v38) | hT 处参考下降速度（m/s） |
| `touchdownSpeed` | 1.0 (v38) | 触地速度参考（m/s）；塔捕可改2.95 |
| `lowAltGuidancePeriod` | 3 | 低空段制导周期（s） |
| `lowAltAoaRate` | 1 | 低空段 AoA 变化率（deg/s）；entry/transition 仍用 `cmdAoaRate` |
| `lowAltAoaBase` | 70 (v31) | AoA 基线（deg）；实际用 Flight16 参考曲线 |
| `lowAltAoaMin` | 60 (v46) | AoA 下界（deg） |
| `lowAltAoaMax` | 88 (v49) | AoA 上界（deg） |
| `latAlphaBiasMax` | 20 (v48) | lowalt alphaBias 上限（deg） |
| `lowAltAoaMax` | 85 (v31) | AoA 上界（deg） |
| `lowAltBankMax` | 20 | 保留参数；v31 横向改用 yaw |
| `latAlphaBiasRate` | 1 (v31) | lowalt 独立 alphaBias 每周期步长（deg） |
| `latAlphaBiasMax` | 10 (v31) | lowalt alphaBias 上限（deg） |
| `latAlphaBiasMin` | -15 (v46) | lowalt alphaBias 下限（deg） |
| `latRangeTol` | 500 (v46) | lowalt 25–20 km AoA 速率误差参考 / 范围死区（m） |
| `latRangeTarget` | -150 (v48) | 10 km 以下 lowalt range 目标（m，负值） |
| `latRangeBand` | 50 (v48) | 上述 range 目标带（m） |
| `latRangeTargetAGL` | 10000 (v47) | 启用负 range 目标的高度（m AGL） |
| `latAoaRateMin` | 0.2 (v35) | 25–20 km 按纵向误差缩放后的 AoA 速率下限（deg/s） |
| `latYawMax` | 90 (v33) | lowalt 目标航向偏移上限（deg） |
| `latYawErrorMax` | 35 (v45) | lowalt 目标方位差前置限幅（deg） |
| `latYawSlewRate` | 5 (v45) | lowalt yaw 指令变化率（deg/s） |
| `latYawRate` | 2 (v31) | 保留参数；v33 直接取目标方位 |
| `latYawSign` | -1 (v31) | cross→yaw 符号 |
| `latYawCrossTol` | 500 (v31) | lowalt yaw 死区（m） |
| `lowAltCrossGain` | -0.001 | crossRange→bank 增益（deg/m） |
| `lowAltCrossDeadband` | 1000 | 横向死区（m） |

`lowAlt*` 是 rcp 测试/交接参数；lowalt 内部预测用 AoA 90°基线+独立包线，控制用同一包线，预测参数调用后恢复。

控制组（详见 `docs/CONTROL.md`）：

| 键 | 默认 | 说明 |
|---|---|---|
| `controlPeriod` | 0.05 | 控制 tick（s） |
| `cmdAoaRate` | 5 | applied AoA 目标的平滑速率（deg/s） |
| `cmdBankRate` | 15 | applied bank 目标的平滑速率（deg/s） |
| `ctlSlewDtMax` | 0.2 | 平滑用的最大 dt（s） |
| `armDelay` | 2 | init 后等待多久开始控制（s） |
| `armAGLMin` | 700 | 低于这个 AGL 拒绝接管 |
| `aoaMin`/`aoaMax` | 0 / 80 | 应用 AoA 包线（deg） |
| `steerBankAoaMin` | 80 | 当前 AoA 低于此值时 targetRoll=0、yaw 不偏；>= 才允许 bank |
| `steerBankSign` | 1 | Euler roll → FAR bank 方向；hold 测试反向时改 -1 |
| `crossBankGain` | -0.00005 | 横向 crossRange→bank 增益（deg/m，正 cross→负 bank） |
| `maxControlFail` | 20 | 连续控制失败多少次后释放 |
| `signCalibrated` | FALSE | **已停用**；LOCK STEERING 不需要直接 plant 符号，键保留兼容 |

旧直接 PID/混控版本的键已停用，仅为旧探针兼容保留，控制路径不读：
`pitchKp/Ki/Kd`、`yawKp/Ki/Kd`、`rollKp/Ki/Kd`、`pitchSign/yawSign/rollSign`、
`pitchMin/Max`、`yawMin/Max`、`rollMin/Max`、`bankErrMax`、`rollErrSign`、
`bankAoaMin`、`bankLiftMin`、`yawAoaMax`、`aosErrMax`、`wingPitchSign/
wingYawSign/wingRollSign`、`useReactionWheels`、`wingParams`。

注意：

- 这些参数**还没有接进 boot**。当前由 `tools/tests/reentry_probe.ks`（只读）
  和 `tools/tests/rcp.ks`（hold/flight）传入；接 boot 时把同名键
  放进 boot lexicon 即可。
- `alphaDeg` 是名义腹部 AoA；实际 `aoaCmd = 查表(Mach) + alphaBias`，
  `alphaBias` 只在 bank 饱和时慢调。
- 数千 km 纵向/数百 km 横向误差可能超出升力包线；`footprintEvery` 的
  检查会把 `valid` 置 FALSE，但控制环不会因此释放（保持最后指令）。
- `bankRate` 5°/2 s 是制导层的保守值。
- LOCK STEERING 的符号由 kOS steering manager 处理；不再标定
  `pitchSign/yawSign/rollSign`。只需用 `hold` 确认 `steerBankSign`。
- `steerBankAoaMin` 用无符号几何 AoA（0–180°）；80° 附近会来回切换
  roll 锁定，必要时后续加回差。
- `targetRoll=0` 是相对当地水平的 wings level，不是相对速度矢量；与 FAR
  bank 的角度定义不完全相同。

## 变更记录

| 日期 | 变更 | 原因 |
|---|---|---|
| 2026-11-25 | 初版：参数归 boot，data 只放测量值 | 目录分类规划 |
| 2026-11-29 | 加再入制导参数组（`rnt_defaults()`） | FAR + 3DOF 再入预测-校正 |
| 2026-11-29 | 加控制组（符号/平滑/门禁） | 再入闭环姿态控制 |
| 2026-12-01 | 控制组改为 LOCK STEERING（`steerBankAoaMin`/`steerBankSign`）；PID/直接符号键停用 | FAR bank 符号随姿态翻转，roll PID 未收敛；旧版归档 |
