# 预测层约定

`main/` 和 `guidance/` 不直接调用任何 addon；所有预测都通过
`predict/interface.ks` 的 lexicon 结果消费。预测源可以替换，接口不变。

## 本机事实

- kOS 1.5.1 的 `kOS.dll` 内置 `kOS.AddOns.TrajectoriesAddon`，即
  `ADDONS:TR`；旧 BORG 已验证 `AVAILABLE` / `HASIMPACT` / `IMPACTPOS`，
  本机 kOS 里还能看到 `TimeTillImpact` / `HasTarget` / `IsVerTwoFour`。
- Trajectories 2.4.5 已安装。使用前仍在终端确认一次 addon 名和后缀，不要凭
  旧安装的记忆写死。
- Trajectories **只对当前活动飞船**有效；只模拟无动力气动段，不建模推力、
  分级、降落伞/襟翼/模式切换。

## 按阶段选预测源

| 阶段 | 预测源 | 用途 |
|---|---|---|
| boostback / entry 点火 | `predict/ballistic.ks` 解析解 | 剩余速度、TGO、点火时长/关机判断 |
| entry 之后 → landing burn 之前（无动力） | `predict/trajectories.ks` | 气动落点、落点误差；再入制导另用 `integrator.ks` 做 AoA/bank 预测 |
| landing burn / 塔捕末段 | `predict/ballistic.ks` 恒定减速度/二次制导 | 点火高度/时间提示 + 闭环；横向转移单独处理 |
| 再入段（纵向数千 km/横向数百 km） | `predict/integrator.ks` + FAR addon | 3DOF 粗步长积分到 handover AGL，供 `guidance/reentry.ks` 预测-校正 |

**不要把气动预测用于点火段**：TR 忽略推力，会给出错误落点。boostback/entry
的关机判断用解析解；关机后再重新验证 TR 样本。

## 统一结果 lexicon

```text
ok, source, sampleTime, age, valid,
impactGeo, impactPos, impactTime, miss, reason
```

- `source`：`"trajectories"` / `"integrator"` / `"ballistic"` / `"none"`。
- `sampleTime`：采样时的 `TIME:SECONDS`；`age` 由消费方现算。
- `impactTime`：预计落地时间（s）；TR 不提供时用 `-1`。
- `miss`：相对目标点的距离（m）；没有目标时为 `-1`。

## Trajectories 样本有效性

消费方只有在全部满足时才采用：

1. `ADDONS:HASADDON("TR")` 且 `ADDONS:TR:AVAILABLE`。
2. `ADDONS:TR:HASIMPACT` 为真；`IMPACTPOS` 是有限值且天体与
   `SHIP:BODY` 一致。
3. 预测时油门实际为 0、发动机已关闭；自采样后没有分级、发动机模式切换、
   起落架/襟翼/降落伞等构型变化。
4. 姿态与 Trajectories 下降剖面设置一致；FAR/stock 气动模型设置与当前
   飞行一致（FAR 装了就选 FAR）。
5. `age` 不超过约 1.5 s（或两个观测更新周期，取小者）；`TIMETILLIMPACT`
   为正且在配置的地平线内。
6. 连续两个样本的落点漂移小于约 100 m，且 time-to-impact 的减少量与
   `age` 大致相符；落点突然跳变、`HASIMPACT` 变假、任何推力/分级/模式
   事件都立即作废，等一两个更新周期再重新信任。

失败/失效时：气动段用 surface retrograde 保姿态，末段进安全兜底；
boostback/entry 用上一有效值，但禁止基于失效预测关机。

## 解析解（点火段）

`predict/ballistic.ks` 用恒定重力/剩余速度公式：

- boostback：由目标点和当前状态求剩余速度方向/大小、TGO。
- entry：由目标垂直速度求 VGO 和点火时长；关机条件用垂直速度，不用 TR。
- 需要考虑：质量流、Isp、spool、最小节流、重力损失；这些是“规划”而不是
  “落点预测”。

## 末段

恒定减速度剖面 `v_ref = sqrt(v_td^2 + 2*a*h)` 只作为点火/参考速度提示；
实际用高度/垂直速度闭环。横向误差单独用 PD/倾角限制，不要混进垂直油门。
塔捕还需要 go/no-go 门限（横向误差、姿态、速度、结构净空），由
`main/safety.ks` 仲裁。

## 升级路径

1. 先用 TR + 解析解跑通全剖面，记录预测误差。
2. 用飞行日志给 TR 结果做经验修正（风/气动偏差）。
3. 如果末段精度不够：加 10–30 s 短时域 2D/3D 点质量积分，拟合 Cd/Cl，
   与 TR 和飞行数据对比。
4. 仍不够再考虑 3DOF 全程积分或安装 kOS-LTR；都接在
   `predict/interface.ks` 后面，不动 guidance。

不要一上来复制旧项目多 MB 的预设/气动表到 volume 0。

## 终端验证

```kos
IF ADDONS:HASADDON("TR") {
    PRINT ADDONS:TR:AVAILABLE.
    PRINT ADDONS:TR:HASIMPACT.
    IF ADDONS:TR:HASIMPACT {
        PRINT ADDONS:TR:IMPACTPOS.
        PRINT ADDONS:TR:TIMETILLIMPACT.
    }
} ELSE {
    PRINT "TR not installed".
}
```

在无动力下降段和点火后各测一次：点火后应看到 `HASIMPACT` 变假或落点明显
漂移；这正是消费方必须门控的原因。`ADDONS:TR` 只对活动飞船有效——助推器
分离后要把它的 CPU 所在飞船设为活动飞船。

## 本期实现（predict/，2026-11-28）

| 文件 | 职责 |
|---|---|
| `predict/trajectories.ks` | TR 能力探测、单帧 `IMPACTPOS`/`TIMETILLIMPACT`、下降剖面读取/写入；逐层 gating，无缓存 |
| `predict/ship_state.ks` | 当前飞船参数快照：底部 AGL、速度、质量、攻角/俯仰、动压、推算密度 |
| `predict/interface.ks` | 统一接口 `pr_sample(params, targetContext)`、自动写当前姿态、有效性门控、最后有效样本缓存 |
| `tools/tests/predict_probe.ks` | 台架/飞行探针；不 LOCK 控制，打印能力/剖面/预测结果/`pWrite` |

调用方式（阶段开始时先 `pr_reset()` 清空缓存/基线；探针已这么做）：

```kos
pr_reset().
LOCAL targetContext IS LEXICON("geo", targetGeo, "altitude", targetAlt).
LOCAL prediction IS pr_sample(params, targetContext).
IF prediction["ok"] AND prediction["valid"] {
    LOCAL miss IS prediction["miss"].
    LOCAL ago IS TIME:SECONDS - prediction["sampleTime"].
}
```

调用方按 `predictPeriod` 调度，不要每物理帧调用：`pr_ship_state` 里的
`BOUNDS`/`LIST ENGINES` 比纯算术重。`boundsUpdatePeriod` 是船底高度缓存的
刷新周期。

`pr_sample` 返回：

```text
ok, source, sampleTime, age, valid,
impactGeo, impactPos, impactTime, miss, reason,
shipAGL, shipVSpeed, shipHSpeed, shipSpeed, shipMass,
shipAoA, shipPitch, shipAirSpeed, shipQ, shipDensity,
profileExpected, profileDelta, profileOk, profileWriteOk
```

- `ok`：结果里有可读的 impact 数据（新样本或最后有效缓存）；**不是**
  “这次调用成功”。
- `valid`：这份 impact 数据**此刻**可信（新鲜 + 全部门控通过）。消费方
  仍然只认 `ok AND valid`，并按 `source`/`age` 判断当前阶段是否适用。
- 失效但已有最后有效样本时，impact 字段回填缓存、`source="trajectories"`、
  `age` 按当前时间重算、`valid=FALSE`、`reason` 说明本帧失败原因。完全没有
  有效样本时 `source="none"`、`impactGeo=""`、`impactTime=-1`、`miss=-1`。
- `impactPos` 是**采样时刻、以飞船中心为原点**的向量；只供当帧使用，不要
  跨帧相减。`miss` 用两端海平面点的水平距离；没有目标时为 `-1`。
  `targetContext["geo"]` 必须与 `SHIP:BODY` 同天体（landing.ks 的 waypoint
  解析已经保证这一点）。
- `shipQ` 单位是 kOS 1.5.1 的 atm；`shipDensity` 由 `2q/v²` 推算。
- `profileWriteOk`：TRUE = 剖面已同步，或 `predictAutoProfile=FALSE`；
  FALSE = 自动写入开启但本帧没写成（推力/构型跳过、无当前姿态、写入或
  读回失败）。

默认参数（`pr_defaults()`，boot 可覆盖）：`predictPeriod=0.5`、
`predictMaxAge=1.0`、`predictDriftLimit=100`、`predictHorizon=3600`、
`predictRequireProfile=FALSE`、`predictProfileTolerance=15`、
`predictAutoProfile=TRUE`、`predictProfileChangeTolerance=2`、
`predictProfileSettle=1.0`、`boundsUpdatePeriod=0.2`。

`predictHorizon` 是可接受的 TTI 上限：`TIMETILLIMPACT` 超过它就把样本判
无效（太远的预测不可信/TR 可能已停止积分）。再入从轨道到落地常在 30–60
分钟，3600 s 对应 Trajectories 约 60 分钟积分上限。再入段预测落点自然漂移
更大，建议把 `predictDriftLimit` 调大（如 1000–5000 m），终端段再收回
~100 m；TTI 一致性容差仍是 `max(0.05, 0.5*dt)`。

### 自动写当前姿态（predictAutoProfile）

`predictAutoProfile=TRUE`（默认）时，每个 `pr_sample` 在无推力、无构型事件、
速度 > 1 m/s 时，把当前实测 AoA（`VANG(fore, surface velocity)`）写进
Trajectories 的 entry/high/low/final 四个节点：

- modes = AoA：`LIST(TRUE,TRUE,TRUE,TRUE)`；
- grades = 当前 AoA > 90° ? Retrograde : Prograde（四节点同 grade）；
- angles = **entry/high 用当前 AoA，low/final 固定 90° AoA**
  （`lockedAoa=90` 在 `interface.ks` 里是常量，改起来方便）。

写入顺序必须是 modes → grades → angles（`set_Retrograde` 会翻转旧角度，
最后写 angles 才能得到目标绝对角）；写完读回校验角度 ±1°/mode/grade，
失败则 `profileWriteOk=FALSE` 且样本 invalid。写 `DESCENTANGLES/MODES/
GRADES` 要求活动飞船且 Trajectories 已 attached；会覆盖 per-vessel 下降
剖面并随 KSP 存档持久化，本模块**不恢复**原剖面。

注意 TR GUI 对 retro 节点显示 `180-存储角`，而 kOS `DESCENTANGLES` 和
探针打印的是原始绝对角（例如存储 110° = GUI 70° retro）。

Trajectories 的预测是增量+双缓冲的，改剖面不会重启进行中的计算，第一次
发布可能是混合轨迹。显著变化（超过 `predictProfileChangeTolerance`，默认
2°）后进入 `profile settling`（`predictProfileSettle`，默认 1.0 s）；
settling 期间不把该帧当作漂移基线，settle 后还需两个新鲜样本确认。

诊断用的高度带（与 Trajectories 2.4.5 一致，ratio = ALTITUDE / ATM:HEIGHT）：

```text
ratio > 0.5:          Lerp(High, Entry, min((ratio-0.5)*2, 1))
0.25 < ratio <= 0.5:  Lerp(Low, High, ratio*4-1)
0.05 < ratio <= 0.25: Lerp(Final, Low, 1.25-5*ratio)
ratio <= 0.05:        Final
```

Horizon 模式节点换算：`VANG(UP, velocity) - 90 + 节点角`。自动写入时
entry/high 跟当前 AoA、low/final=90°，所以高度带插值会把预测姿态从
高空段过渡到低空 90°；`profileDelta` 在当前高度带比较，低空段如果当前
AoA≠90° 会显示这个差，这不是写入失败（写入校验看 `profileWriteOk`/读回）。

TR 的下降剖面只建模 AoA/俯仰，不建模 bank/横向升力；再入段用倾侧做
cross-range 时预测落点会偏。自动写入的假设是“entry/high 保持当前姿态，
low/final 保持 90° 腹部姿态”；如果后续 guidance 会改姿态，预测会
跳变/进入 settling，这不是计划姿态时间表。
`predictAutoProfile=FALSE` 回到只读诊断模式。

已实现的有效性门控：TR 可用/`HASIMPACT`/同天体/lat-lng-地形有限；
`SHIP:CONTROL:MAINTHROTTLE` 约 0 且无发动机点火；级数/点火台数/油门档位/
可选 `targetContext["configToken"]` 不变；自动剖面写入成功
（`predictAutoProfile` 时 `profileWriteOk=TRUE`）且不在 `profile settling`；
`TIMETILLIMPACT` 为正且不超过 `predictHorizon`；连续两帧落点漂移
`< predictDriftLimit` 且 TTI 下降量与 `dt` 一致（容差
`max(0.05, 0.5*dt)`，必须小于 `dt`，否则完全不更新的 TTI 也能通过）；
`age <= predictMaxAge`。
推力/构型事件或显著剖面变化会清空基线，之后要重新等两个新鲜样本才恢复
信任。

`profileExpected`/`profileDelta`/`profileOk` 保留：entry/high 段自动写入后
`profileDelta` 应接近 0；low/final 段期望 90°，当前 AoA 不为 90° 时
`profileDelta` 会反映这个差。`predictRequireProfile` 默认 FALSE，只有显式
打开才把剖面不匹配判失效；低空段如果当前 AoA 不是 90°，打开它会频繁失效
（这是 profile 有意锁 90° 的结果，不是写入错误）。

访问 `ADDONS:TR:AVAILABLE` 会把 Trajectories API 的 `AlwaysUpdate` 设为
true（每帧重算；磁盘 `config.xml` 仍是 0）。`DESCENT*` getter 和
`IMPACTPOS`/`TIMETILLIMPACT` 只对活动飞船有效；`HASIMPACT` 在非活动飞船
返回 false。写剖面会改 `TrajectoriesVesselSettings`（TR GUI 四节点跟着变），
KSP 存档时持久化；本模块不恢复原剖面。TR 不建模推力/分级/襟翼/伞，任何
推力或构型变化都必须让预测失效——这正是上述门控存在的原因。

## 再入 3DOF 预测器 + FAR（2026-11-29）

再入制导需要用数值预测来校正 AoA/bank，TR 不建模 bank（横向升力），所以新增
独立的 3DOF 点质量积分器，气动数据来自 FAR。

| 文件 | 职责 |
|---|---|
| `predict/far_aero.ks` | `pr_far_capabilities()` / `pr_far_state()` / `pr_far_force_at(alt, vRel)`；逐层 gating `ADDONS:HASADDON("FAR")` → `ADDONS:FAR:AVAILABLE` |
| `predict/integrator.ks` | `pr_int_predict(params, targetContext, aoaCmd, bankCmd)`：中心重力 + FAR 气动力，RK4 积分到目标地面 + `handoverAGL` |
| `guidance/reentry.ks` | `rnt_step(params, targetContext)`：2 s 周期的预测-校正，输出 `aoaCmd`/`bankCmd`/footprint/handover 门禁；闭环姿态控制见 `docs/CONTROL.md` |
| `tools/tests/reentry_probe.ks` | 预测-only 探针：不锁 STEERING/THROTTLE、不写 ctl_wing 字段 |

`params["alphaProfile"]` 可选：`LEXICON(startAgl, exitAgl, startAoa, targetAoa)`。
设置后，积分器在每一步按当前高度用 smoothstep 计算预测 AoA，而不是把
`aoaCmd` 当全程常数；当前控制目标不受影响。v71 起 transition 曾用它把
未来 nominal ramp 计入 p0；v74 取消该 ramp 后 transition 不再设置，接口保留。

速度基准误差（`params["velocityErrorFrame"]=TRUE`）时，`rnt_step` 把
预测落点相对目标点的 miss 向量投影到当前空气相对水平速度方向，输出
`rangeError`/`crossRange`；旧定义存入 `rangeErrorOld`/`crossRangeOld`。
v6 起 entry、transition 和 lowalt 全部启用速度基准；RCP 直接对 entry 设
`velocityErrorFrame=TRUE`。

前置依赖是重编译的 kOS-Ferram addon：
`GameData/kOS-Addons/Ferram/kOS-AddOns-Ferram.dll`（源码在
`GameData/kOS-Ferram/Source/`，安装/编译说明见该目录 README）。

### FAR 数据约定

- `ADDONS:FAR:CL/CD/REFAREA/DYNPRES/MACH/AOA/SIDESLIP/AEROFORCE` 只读当前
  活动飞船；力/加速度单位 kN，质量 t，所以 `kN / t = m/s²`。
- `AEROFORCEAT(altitude, airVelocity)` 用**当前姿态**求未来高度/速度上的
  气动力；速度向量是世界 raw 轴、相对空气。kOS-Ferram 对**任何零分量**的
  速度向量直接返回 0，所以传参前必须保证 `vRel` 三个分量都非零（例如用
  `V(100,1,1)` 做单测，不要用 `V(100,0,0)`）。
- 返回的 `AEROFORCE` 与 `AEROFORCEAT` 同符号约定（kOS-Ferram 直接返回
  FARAPI 的力向量）。
- `pr_far_state()` 由气动力反推当前 bank：`liftDir` 与 `eUp` 的夹角，朝
  `eSide` 为正；`eUp`/`eSide` 由 `e_v × (r × vRel)` 构造，和积分器一致。

### 积分器模型与限制

- 状态用惯性 raw 轴：`r = -SHIP:BODY:POSITION`、`v = SHIP:VELOCITY:ORBIT`；
  大气相对速度 `vRel = v - ω × r`，`ω = BODY:ANGULARVEL`，方向用
  `v - SHIP:VELOCITY:SURFACE` 校验符号（kOS 的 ANGULARVEL 方向不可盲信）。
- 每步 `a = -μ r/|r|³ + (drag + lift)/m`。`modelAoA=TRUE`（默认）时，用当前
  机体轴把相对气流改到命令 AoA 后调用 `AEROFORCEAT`，取该 AoA 下的阻力/升力，
  再把升力绕实际 `vRel` 旋转到 `bankCmd`；`modelAoA=FALSE` 时退回旧版，按当前
  姿态求 FAR 力，只按几何旋转升力（`aoaCmd` 只记录）。
- `sepDragFactor`（默认 1.30）把 FAR 阻力分量乘系数，补上 SEP 舵面未进入 FAR
  `AEROFORCE` 的附加阻力。2026-12-20 v62 诊断（AoA70、q≈0.037）测得总气动力
  比 FAR 约多 28%，缺失部分几乎正好是 FAR 阻力 ×1.31（总力方向与 FAR 夹角
  4.4°，与纯阻力叠加一致）；1.0 可关闭。该系数只加阻力，不改变升力。
- v21 起恢复 v19 的固定步长：>40 km 用 10 s，>20 km 用 4 s，>5 km 用 2 s，低空 1 s；最多 400 步；
- v22 起 highalt 单独开启 `fineTransonicStep`：20–40 km 用 1 s，最大步数 600；
  entry/lowalt 不使用；
- v23 先关闭预测跳变保持（`predictionJumpLimit=0`）；
- v26 重新启用 highalt 窄范围 range hold：25–35 km、阈值12 km、连续最多2周期，
  只冻结 range/alphaBias，不冻结 yaw；
  终止高度：`predictGround=TRUE`（默认）时是**目标地面高度**（撞击点），
  `handoverMiss/crossRange/rangeToGo/endLat/endLng` 都是地面点；`FALSE` 时
  保持旧的目标地面 + `handoverAGL`（600 m）。600 m 只作为控制交接门禁。
  `terminalH` 是相对目标地面的 AGL，地面预测时≈0。末步线性插值。
- kOS 1.5.1 的 `GeoCoordinates` **没有 `:ALTITUDE` 后缀**（只有
  `LAT/LNG/TERRAINHEIGHT/ALTITUDEPOSITION`），所以原点判别只用经纬度：把目标
  的 ship-raw 位置 `targetGeo:ALTITUDEPOSITION(handoverAlt)` 传给
  `BODY:GEOPOSITIONOF`，若返回目标经纬度则它接受 ship-raw，传
  `lastR + BODY:POSITION`；否则按 body-centered 直接传 `lastR`。判别结果写进
  结果的 `geoShipRaw`，探针打印 `geoSR=`。
- 预测点经度按 `-spinSign * 360 * tPred / ROTATIONPERIOD` 回退到目标体固连
  时刻。`spinSign` 不再用修正后的 ω 判方向（它在 kOS 左手下会反），而是：
  用 `LATLNG(lat,lng±0.01):ALTITUDEPOSITION(alt)` 的差构造当地东向 `eEast`，
  `vRot = VELOCITY:ORBIT - VELOCITY:SURFACE`，`dot(vRot,eEast) >= 0` 为顺行
  `+1`，否则 `-1`。结果带 `spinSign/vRotEast` 供验证。
- 前视参考点：积分中第一次 `tPred >= refLookahead`（默认 2 s）时记录
  `refR/refV/refTime` 供诊断；`targetHeading` 用当前空气相对速度的水平方向。
- **限制**：新 AoA 模型仍使用当前姿态的机体轴/舵面状态，未建模姿态和舵面响应
  延迟；升力幅值按当前滚转/控制面状态取。v62 诊断证明实际滚转不会让总升力
  bank（滚转 20°、`topB≈38.6°` 时总横向加速度仅约 -0.21 m/s²），所以预测器里
  “按 bankCmd 旋转升力”的项目前只表示理想假设，不能用于实际射程/横向控制。
  后续可重估 Cl(α)/Cd(α) 与 SEP 阻力模型。
- 当前 flight 的 AoA bias 射程试验在 `modelAoA=TRUE` 下直接预测 `aoaCmd`；
  `tools/tests/amp.ks` 用于对照 legacy/model 和不同 AoA/bank 的预测：
  它会先用 `LOCK STEERING` 把飞行器保持到 `holdAoA`（默认 50°）/bank 0，
  稳定后再预测，最后释放；中途 Ctrl+C 需运行 `rcp_release.ks`。
- v20 的 RK4 版本因预测结果与 v19 Euler 相差过大、耗时也过高；v21 已回退，
  v22 只在 highalt 增加细步长，entry/lowalt 仍为 v19。RK4/气动表留作后续验证项。
  这个偏差应该靠
  2 s 周期的反馈/后续偏差标定吸收，而不是当作绝对落点。

### 输出 lexicon

`pr_int_predict` 沿用统一接口键，并附加：

```text
ok, source="integrator", valid, reason, sampleTime, age,
impactGeo, impactPos, impactTime, miss,
rangeToGo, crossRange, handoverMiss,
terminalV, terminalH, predictSeconds, steps, modelAoA, sepDragFactor, endLat, endLng, geoShipRaw,
refR, refV, refTime, spinSign, vRotEast
```

- `rangeToGo`：当前点到目标的水平大圆距离（m）。
- `handoverMiss`：预测 handover 点到目标点的距离（m）。
- `crossRange`：预测 handover 点相对“当前点 → 目标”大圆的带符号偏航距离
  （m，右正）。
- `terminalH`：预测终点相对目标地面的 AGL；地面预测时≈0，`predictGround=FALSE` 时≈`handoverAGL`。
- `impactTime`：`TIME:SECONDS + tPred`；`predictSeconds` 是本次积分的实际
  墙钟耗时（用于 2 s 预算 benchmark）。

### 与制导的接口

`rnt_step` 每 2 s 调用一次。它以当前 bank 预测一次，再用上一周期的
(bank, rangeErr) 做 secant 修正 bank 幅度；横向不再做反号预测，而是把预测
地面 `crossRange` 连续映射到 bank（`bankCmd = bankBase + crossBankGain*crossRange`，
正 cross → 负 bank），roll 通道跟踪；bank 饱和时才慢调 AoA bias。每 `footprintEvery`
周期用 bankMin/bankMax 预测可达 range 包线，超出则 `valid=FALSE`、
`reason="outside footprint"`。footprint 用 `pr_int_along_track` 把预测端点投影
到“当前→目标”大圆，比较沿航迹距离 `a0/aMin/aMax`，不再用当前点到端点的径向
距离（大横向误差时会高估包线）。`handoverReady` 需要同时满足 AGL ≤
`handoverAGL`、**地面预测** `handoverMiss ≤ handoverMissMax`、且正在下沉。

`rnt_step` 还输出 `targetAoA/targetBank/targetHeading/targetHeadingVec/refTime/
refR/refV`；`targetHeading` 是当前空气相对速度的水平方向，heading 只保持
水平正向；横向误差由 `crossRange→bank` 的滚转通道消除。见 `docs/CONTROL.md`。

**AoA 口径**：`rnt_step` 结果里的 `aoa` 是 `ADDONS:FAR:AOA`（带符号，和 FAR
GUI 一致）；`aoaGeom` 是机体 fore/top 平面内的几何带符号角
`atan2(-vT, vF)`；`aoaAbs` 是无符号 `VANG`（TR 下降剖面用）。
`predict/ship_state.ks` 同时返回 `aoa`（无符号）和 `aoaSigned`。

**预测预算**：`p0` 之后若已经耗时超过 `predictBudget`（默认 0.85 s），就
跳过本轮的 lateral/footprint 额外预测，并在结果里置 `budgetSkip=TRUE`；
`p0Seconds` 是基础预测本身的耗时。闭环控制用 `guidanceDuty`（默认 2.0）
安排下一次预测：`next = max(guidancePeriod, guidanceDuty × predictSeconds)`，
保证两次预测之间至少有一个可用的控制窗口。细节见 `docs/CONTROL.md`。

**验证状态**：FAR addon 已在游戏内注册（`HASADDON(FAR)=True`、
`AVAILABLE=True`），预测-only 探针可正常跑完（`geoSR=1`）；实测预测耗时
低空约 0.04–0.4 s、高空最多约 3 s（footprint/lateral 额外预测）。闭环姿态
控制已实现但尚未飞行验证，符号/权限/2 s 预算都需用
`reentry_control_probe.ks` 实测。
