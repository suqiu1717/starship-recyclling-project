# 再入闭环姿态控制（LOCK STEERING）

`guidance/reentry.ks` 在预测-校正之外提供闭环姿态控制：

- `rnt_step` 每 2 s 给出 `targetAoA / targetBank / targetHeading`；
- 控制环每 `controlPeriod`（默认 0.05 s）把目标 AoA/bank 换算成
  **Euler pitch/roll/heading**，组成目标 Direction，再 `LOCK STEERING`；
- 由 kOS steering manager 驱动自动展开的 SEP 舵面 + 反作用轮；
- **不再直接写 `SHIP:CONTROL:PITCH/YAW/ROLL`**，也不再使用
  `lib/ctl_wing.ks` 四翼混控。
- 旧的直接 `SHIP:CONTROL` + PIDLOOP 版本已归档到
  `archive/pid_control_2026-12-01/`，暂缓开发。

不接 boot/main，不自动启动 `landing.ks`。

## 控制链

```text
rnt_run
  ├─ rnt_control_init
  │     ├─ 若已有 steering lock：UNLOCK STEERING
  │     ├─ SAS OFF、SHIP:CONTROL:NEUTRALIZE=TRUE、三轴 trim=0
  │     ├─ rnt_native_flaps_init：
  │     │     SEPFlapTarget Control Enabled=FALSE（释放旧接管）
  │     │     WAIT 0.15 → 捕获 ModuleSEPControlSurface 的
  │     │     deploy/ignorePitch/ignoreYaw/ignoreRoll
  │     │     → deploy=TRUE、ignore*=FALSE → WAIT 1.0 等舵面展开
  │     └─ SET RNT_STEER_TARGET=当前朝向；
  │        LOCK STEERING TO RNT_STEER_TARGET
  ├─ 每 guidancePeriod: rnt_step
  │     → targetAoA / targetBank / targetHeading
  │     → handover / footprint / predictSeconds
  ├─ 每 controlPeriod: rnt_control_step
  │     ├─ applied AoA 从当前几何 AoA 按 cmdAoaRate 平滑
  │     ├─ applied bank 按 cmdBankRate 走最短角路径平滑
  │     ├─ aoaUnsigned = VANG(机头, 速度)，0–180°
  │     ├─ gamma       = ARCSIN(VDOT(vRel, UP)/|vRel|)
  │     ├─ targetPitch = gamma + appliedAoA
  │     ├─ targetRoll  = 0，若 aoaUnsigned >= steerBankAoaMin
  │     │                 则 steerBankSign * appliedBank
  │     ├─ targetHeading = 速度矢量的水平航向（yaw 偏移 0）
  │     ├─ fore = HEADING(targetPitch, targetHeading)
  │     ├─ top0 = VXCL(fore, UP)，退化时用 NORTH/当前 top
  │     ├─ top  = ANGLEAXIS(targetRoll, fore) * top0
  │     └─ RNT_STEER_TARGET = LOOKDIRUP(fore, top)
  └─ 退出: rnt_control_release()
        UNLOCK STEERING
        SHIP:CONTROL 三轴回中 + NEUTRALIZE
        rnt_native_flaps_release（恢复捕获的 deploy/ignore 原值）
        WAIT 0.2 → 回读 SEPFlapTarget 校验
```

- `LOCK STEERING TO RNT_STEER_TARGET` 只建立一次；kOS 的 lock 是惰性表达式，
  steering manager 每 tick 读取 `RNT_STEER_TARGET` 的最新值。
- 当前 AoA **小于 80°** 时 `targetRoll=0`（字面锁定），yaw 只跟速度水平方向；
  **大于等于 80°** 才把预测器的 bank 换到 Euler roll。
- `targetRoll=0` 是“相对当地水平 wings level”，不是相对速度矢量；高 AoA 下
  与 FAR bank 的角度定义不完全相同。
- `steerBankSign` 用于修正 Euler roll → FAR bank 的方向；`hold` 测试发现 bank
  反向时改成 -1。它只修符号，不修角度差。
- HUD/日志里的 `bv=1` 表示当前 AoA 已达到 `steerBankAoaMin`（允许 bank），
  不再表示升力是否足够。
- 不写 `SHIP:CONTROL:PITCH/YAW/ROLL`：写原始轴会让 kOS 进入 raw control，
  和 steering lock 冲突。只写 trim，且 init 先 `NEUTRALIZE` 释放残留。

## 运行方式

编辑 `tools/tests/rcp.ks` 顶部的 `RCP_MODE` 和 `RCP_PARAMS`，然后在活动
飞船终端运行：

```kos
RUNPATH("0:/tools/tests/rcp.ks").
```

`RCP_MODE` 取 `"hold"` / `"flight"` / `"highalt"` / `"lowalt"`。日志写 `0:/logs/rcp.log`。
启动行的 `ctlBuild=` 是 `guidance/reentry.ks` 的构建号（诊断 `RUNONCEPATH`
是否加载旧版）；`build=` 是探针自己的。

v75 起 entry 程序（`rnt_run`）在 **AGL<100 km** 才开始初始化控制；高于100 km
时只等待、不响应控制，也不再有高空 `flightMaxAGL` 拒绝。`entryStartAGL`
默认为100000；rcp 在任意高度都可以发起，实际接管发生在降到门限以下后。

所有控制模式都必须在 **1x 物理**、飞船 unpacked 时运行；时间加速会跳过
PartModule 的 FixedUpdate。

**改了 `guidance/reentry.ks` 后必须重启 kOS CPU（`REBOOT.`）**：
`RUNONCEPATH` 会把旧版留在 CPU 里；不重启文件改动不生效。

## hold 测试

70–75 km、空速 ≥1500 m/s、q ≥0.005 atm，1x 物理。

### A. roll 锁 0

`holdAoa=40`、`holdBank=45`、`steerBankAoaMin=80`：

- 日志 `tr=0`，FAR bank 稳定在 wings-level 配平值，不追 45；
- AoA 收敛到 40 附近，`attErr` 不长期大；
- 释放后 `released>0`、`stuck=0`、`mismatch=0`。

### A2. 高 AoA 保持

`holdAoa=70`、`holdBank=0`、`holdTime=50`、`steerBankAoaMin=80`：

- 覆盖 Mach 20+ 的 70° 调度上限；
- bank 设 0，避免 AoA 超调短暂越过 80° 时 roll 目标切到 45°；
- AoA 收敛到 70°，`tr=0`、`attErr` 收敛、释放 `stuck=0`。

### B. bank 跟踪与方向

2026-12-20 高高度测试（90 km 起，`holdAoa=70`、`holdBank=20`、`steerBankAoaMin=0`）：
roll 目标 20° 能建立（q 低时几何滚转约 20°，稳态窗口 mean≈16.8°），四片舵面
约 44–59°、未饱和；但 **FAR bank 稳态只有约 0.07°（≈0）**。所以高高度下
roll 权限不是唯一问题，`roll 20°` 没有对应成预测器假设的 `lift bank 20°`。

v62 诊断（同工况）：

- `topB`≈38.6°：机体法向投影到垂直速度平面后的 bank 很大，说明滚转是真实的；
- FAR bank≈0.02°；
- 轨道速度差分减重力得到总非引力加速度 43.1 m/s²，FAR 气动加速度 33.8 m/s²，
  两者夹角 4.4°，总加速度在 FAR `sideDir` 的横向分量仅 -0.21 m/s²；
- 结论：**滚转后总气动力仍几乎不 bank**；轴对称机体的升力方向不随绕轴滚转改变，
  SEP 差动舵面主要产生力矩/阻力，不产生足够的净横向力。FAR 少掉的约 9.3 m/s²
  主要沿速度方向，符合 SEP 舵面附加阻力（`ModuleSEPControlSurface` 的
  `dragMultiplier=3`、`liftMultiplier=0` 配置）。
- 因此：bank 作为射程/横向控制量不可行；预测器必须补入 SEP 舵面阻力（否则
  range 预测系统性偏长），AoA 射程权限和基准轨迹都要在正确气动力下重新评估。
- v63 已加入 `sepDragFactor=1.30`（乘在 FAR 阻力上）；amp 复测后的修正版
  90 km flight v63 仍 miss 742 km，AoA 跟踪改善但射程未收敛。
- v64 增加 `alphaBiasSign`（默认 +1；-1 为旧符号），当前 RCP 配置为
  `alphaBiasSign=-1`，做同高度旧符号 A/B。

早期 hold B（AoA 40°、q≈0.1）45° 目标只滚到约 13° 并振荡，前舵两片 78° 饱和；
这是另一种工况的 roll 权限限制。`steerBankSign` 只修符号，不修角度/方向定义。

- `rcp_aoa.py` 现在要求 FAR bank 不仅有正确符号，还要达到
  `max(1°, 25% × holdBank)` 的可用幅度；符号对但幅度≈0 会判 FAIL。
- `rcp.ks` 的 hold 行记录 `gRoll`（几何滚转）、`gStar`、`smAe`/`smRe`、
  `smRo`/`smPo`/`smRx`/`smPx`、`ctlR`、`flaps`，以及 v62 新增的：
  - `topB`：机体 top 投影到垂直速度平面的 bank（若升力跟随机体法向，高 AoA
    下应明显大于几何滚转；用来对比 FAR bank）；
  - `aTot`/`aFar`：轨道速度差分减中心重力得到的总非引力加速度，与 FAR
    `AEROFORCE/mass` 的加速度幅度对比；
  - `aAng`：两者夹角；
  - `aLat`：总非引力加速度在 FAR `sideDir` 上的横向分量。
  这组量用来判断 SEP 舵面力是否没有进入 FAR `AEROFORCE`（若是，`aTot` 会明显
  大于 `aFar`，或 `aAng`/`aLat` 显示 FAR 力只包含轴对称机体部分）。
- 注意 `SHIP:CONTROL:ROLL` 在 LOCK STEERING 下读取为 0，不代表转向管理器没有输出；
  以 `smRo`/`smRx` 为准。

## flight 测试

解析 pad3，调用 `rnt_run`。`rnt_run` 在 AGL ≤ `armAGLMin`（默认 700 m）时
拒绝接管；`signCalibrated` 已停用，不再作为门禁。

## 参数

- 周期/门禁：`controlPeriod`、`armDelay`、`armAGLMin`、`guidanceDuty`、
  `predictBudget`、`maxControlFail`。
- 姿态：`aoaMin/aoaMax`、`bankMin/bankMax`、`cmdAoaRate`、`cmdBankRate`、
  `ctlSlewDtMax`、`steerBankAoaMin`、`steerBankSign`。
- 气动：`modelAoA`、`sepDragFactor`（SEP 舵面附加阻力系数，默认 1.30）。
- 射程 bias：`alphaBiasSign`（+1 过冲降 AoA；-1 过冲抬 AoA，旧符号）。
- 射程 bias 限幅：`alphaBiasMax`（正向）、`alphaBiasMin`（负向）；v66 取
  +15/-10，只提高高 Mach 正 AoA 上限，中低 Mach 负向仍为 -10。
- 高 Mach AoA 上限：`aoaMax`（v66 取 85°、v67 取 89°、v68 取 90°）。
- 低 Mach 保护：`lowMachAoaMach`（默认 2.5）、`lowMachAoaMin`（默认 40°）；
  Mach 低于阈值时 AoA 指令不低于该下限。
- 通用交接：`handoverSpeed`、`handoverAGLMin`、`handoverKeepControl`；v9 起速度
  交接取消了 `verticalSpeed<0` 条件，只要求速度门限和 AGL 下限
  （entry 只负责在门限处结束并可选不释放控制；衔接段参数见
  `guidance/highalt.ks`）。
- 制导/横向：`lateralDeadband`、`crossBankGain`、`rangeGain`、`bankRate` 等
  仍由 `rnt_step` 使用。
- 旧 PID/直接输出键（`pitchKp/Ki/Kd`、`rollSign`、`pitchMin/Max`、
  `bankErrMax`、`rollErrSign`、`aosErrMax`、`bankAoaMin`、`bankLiftMin`、
  `signCalibrated`、`wing*`）已停用，仅为旧探针兼容保留；控制路径不读。

## AoA / heading 定义

- `aoaF` = `ADDONS:FAR:AOA`，与 FAR GUI 一致，带符号（抬头为正）。
- `aoaU` = `VANG(机头, 速度)`，0–180° 无符号；`steerBankAoaMin` 门限用它。
- `heading` = 速度矢量水平分量的当地航向（0=北，90=东）。目标 heading 取
  **当前空气相对速度** `SHIP:VELOCITY:SURFACE` 的水平方向；当前 heading 取机头
  `SHIP:FACING:FOREVECTOR` 的水平方向。不额外加 yaw 偏移。
- 速度接近垂直时水平投影很小，heading 会退化；`rnt_heading_of` 在投影
  过小时返回 0，再入段通常水平速度很大，不触发。
- kOS 的 `HEADING(compass, pitch)` 第一参数是罗盘航向、第二参数是俯仰；
  构造目标方向必须写 `HEADING(targetHeading, targetPitch)`。2026-12-20-a 修复了
  此前参数颠倒导致 AoA 稳定在错误值的问题。

## handover 规则

- `handoverReady`（AGL≤600 m、预测 miss≤200 m、下沉）→ 释放，
  `handoverClean=TRUE`。
- 否则 AGL≤`handoverAGL` 且仍在下降 → **强制释放**，`handoverClean=FALSE`。
- `valid=FALSE` / `outside footprint` **不释放**：保持最后指令继续飞。
- landed/splash/连续 `maxControlFail` 次控制失败 → 释放。
- 释放后 `WAIT 0.2` 并回读；`stuck>0` 会在日志里报告。
- landing 直接写 `ModuleSEPControlSurface`；必须等 release 完成后再启动 landing。

## entry→高空段（`guidance/highalt.ks`，v18 起改名）

- **阶段位置**：entry 结束后到 terminal 前；过渡逻辑和参数全部在新文件
  `guidance/highalt.ks`，不再放进 `reentry.ks`。
- **进入**：entry 在 AGL<`entryStartAGL`（默认100 km）后才初始化控制；
  高于该高度只等待。entry 在速度 < 3000 m/s 且 AGL > 20 km 时结束；由调用方
  （当前 rcp 的 `highalt` 模式）把控制交给 `hat_run`。若
  `handoverKeepControl=TRUE`，entry 不释放控制/襟翼，transition 复用已有
  `LOCK STEERING` 会话；独立启动时 transition 自己 init。
- **退出**：v18 起高空段在 AGL<55 km 接管，速度条件取消；v19 起固定到
  AGL<25 km（`transitionHandoverMinAGL=25000`）才交给 lowalt，不再按
  `rangeError` 提前交接；返回 `transition-exit`。entry 的兜底交接高度跟随
  highalt 起点，避免 speed 门取消后 entry 直接飞过接管高度。
- **制导**：`transitionGuidancePeriod=3` s；仍调用 `rnt_step`。
  **v74 起取消名义 AoA 斜坡到 90°**：不再改写 `alphaMach/alphaDeg`，也不再
  设置 `alphaProfile`；transition 直接沿用 entry 的 Mach 调度 + `alphaBias`，
  让预测落点/射程优先决定 AoA。`alphaBias` 与射程/横向修正保留。
- **目标**：不再强制 AoA≈90°；bank 仍按高度进度混合到 `transitionBank=0°`。
  当前 flight 配置 bank 关闭，bank 实际为0。
- **独立 AoA 包线**：v76 起 transition 使用 `transitionAoaMin=0`、
  `transitionAoaMax=90`；调用 `rnt_step` 时临时覆盖 `aoaMin/aoaMax/
  lowMachAoaMin`，不继承 entry 的 `lowMachAoaMin=40`，调用后恢复。控制
  settings 也同步使用过渡段包线。
- **速度基准**：v80 起 transition 调用 `rnt_step` 时设置
  `velocityErrorFrame=TRUE`，`rangeError/crossRange` 改用预测落点相对目标、
  沿当前空气相对水平速度方向的 miss 投影；调用后恢复。v6 起 RCP 对 entry
  也设置 `velocityErrorFrame=TRUE`。
- **独立纵向修正**：transition 使用自己的 `transitionRangeSign/
  Rate/Max/Min`，进入时把 `RNT_ALPHA_BIAS` 重置为
  `transitionRangeInitial=0`；不再继承 entry 的饱和 bias。该 alphaBias 在
  bank 关闭时是过渡段射程/落点的主纵向修正，由速度基准 `rangeError` 驱动。
  v16 试过 `transitionRangeMax=30`，导致高 AoA/姿态翻转；v17 回退到
  `transitionRangeMax=19`、`transitionRangeRate=2`。
- **偏航横向修正（v2 起，v6 收回幅度）**：
  `transitionYawMax=35°`、`transitionYawRate=4°/制导周期`、
  `transitionYawSign=-1`。预测横向误差
  `crossRange>transitionYawCrossTol` 时向左偏航，`crossRange` 为负时向右偏航；
  `transitionYawSign=-1` 是默认方向映射，若实际侧滑/横向响应相反，翻符号做 A/B。
v34 起 yaw 不再简单按 cross 增量饱和，改为 cross PD：
`transitionYawGain=0.006°/m`、`transitionYawDamp=0.01°/(m/s)`，对 crossRate 做提前制动；
航向仍是速度航向+yaw，不改成目标方位。
  `rnt_control_step` 通过 `cmd["yawCmd"]` 把偏航偏置加到速度水平航向；
  `aos` 是 FAR 侧滑，用于观察偏航是否真的产生侧滑。
- **roll 禁用（v5）**：`transitionDisableRoll=TRUE`，transition 设置
  `cmd["disableRoll"]=TRUE`，控制端强制 `targetRoll=0`。实际 FAR bankF 仍可能
  随偏航侧滑变化，但不再由 transition 的 roll 指令驱动。
- **rollTrim A/B（v17 按 v14 恢复）**：v10/v11 的 FAR bank 闭环 rollTrim 没有把
  bankF 拉回0；v16 曾停用 rollTrim 并把 rangeMax 提到30，结果更差；v17 恢复
  `transitionDisableRoll=FALSE`、`transitionRollGain=0.5`，只保留控制交接
  连续性。历史：v10 roll 闭环 A/B 使用 `transitionDisableRoll=FALSE`，用当前 FAR `bankActual`
  计算 `rollTrim=clamp(rollSign*rollGain*bankActual, ±rollMax)`，控制端将
  `rollTrim` 加到 `targetRoll`；默认 `rollGain=0.5`、`rollMax=20°`、
  `rollSign=-1`。v11 将 `rollSign` 翻为 `+1` 做方向 A/B。目的是尝试把实际
  bankF 拉回0，验证 roll 是否能对抗偏航侧滑诱导的 bank；`TRN` 行增加
  `rtrim=`。
- **roll0 速度参考（v13）**：`transitionRollVelocityRef=TRUE`。控制端使用
  `vRel` 作为 `rollAxis`，`topRef=VXCL(vRel, UP)`；`roll=0` 时顶部对齐速度
  坐标系，而不是原先的当地水平投影。entry/lowalt 的 roll 参考不变。
- **entry 横向权限（v6 试验，v7 收回）**：v6 曾给 entry `bankMax=5°` 并启用速度
  基准，但 bank 未饱和时 alphaBias 的纵向修正被门控，entry 射程控制失效。
  v7 entry 保留速度基准，横向 bank 收回为 `bankMax=0`；transition 调用
  `rnt_step` 时仍覆盖 `bankMin/Max/Initial=0`，lowalt 继续使用自己的20°。
- **瞄准**：v74 起 `entryAimOffset=0`，entry 和 transition 都直接瞄准真实 pad；
  v72/v73 的 +50/+70 km 虚拟瞄准偏移不再默认使用。
- **控制权**：entry 的 `handoverKeepControl` 避免 transition 开始时的
  释放/重新展开襟翼瞬态；transition 退出时统一 release。
- **日志**：`HAT start ... build=HAT_BUILD ...`、`HAT t=... p=... cmd=...`
  和 `HAT done reason=...`；RCP 参数行输出 `hatBuild=`。
- **当前没有 terminal 阶段**：35 km 后由未来的 terminal 接管；entry 正常
  600 m handover 只在非 transition 流程中触发。

首飞 v69（起点 AGL 123.6 km；交接 AGL 62.1 km / speed 2994.5；`released=0`、
armed=1）：52 个 TRN 样本，实际制导间隔平均 3.82 s；AoA 实际 vs 指令
MAE 0.4°、max 1.4°；AGL 19.94 km 退出、`released=4`、stuck/mismatch=0。
问题：终点名义 ramp=90°，但 `alphaBias=-10`，实际 cmd/AoA=80°；
`rangeErr` 从 +26.0 km 变到 -50.8 km，bias 从 +19 打到 -10 并饱和；
实际 AoA 与射程目标尚未达成，不能视为落点闭环。横向 bank 关闭，交接时
entry 的 cross 约 20.6 km，过渡段没有有效横向修正手段。

v70（退出30 km；起点 AGL 128.3 km；交接 AGL 62.2 km / speed 2995.3）：
35 个 TRN 样本，持续 121.2 s，平均间隔 3.56 s；AoA 跟踪 MAE 0.47°、
max 1.1°；AGL 29.94 km 退出、released=4、stuck/mismatch=0、无 invalid。
终点名义 ramp=90°，但 alphaBias=-10，最终实际 cmd/AoA=80.5；`rangeErr`
从 +29.7 km 变到 -53.5 km，bias 仍 +19→-10 饱和。提高到 30 km 退出没有
解决射程：过渡段名义 AoA 在 30 km 前完成到 90°，而负向 bias 仍打满。
v69/v70 起点条件不同，不能做单变量对比；横向 bank 仍关闭、entry cross
约 20.9 km。v71 针对预测器低估未来 ramp 阻力的问题增加 `alphaProfile`，
仅改 p0 预测模型，控制目标不变。

v71（起点 AGL 125.2 km；交接 AGL 62.5 km / speed 2997.8；exit AGL 29.94 km）：
27 个 TRN 样本，持续 108.0 s，平均间隔 4.15 s；AoA 跟踪 MAE 0.71°、
max 1.8°；RangeErr +37.8→-49.0 km，bias +19→-7（未打到 -10），
最终实际 AoA≈84.8°，bankCmd=0；射程仍短约49 km。高 AoA 段（约
AGL46→35 km）9 个样本 FAR bank≈180°，而 bank 目标为0，属于新的
高 AoA 姿态/坐标异常，需要单独检查。退出时 released=4、stuck/mismatch=0、
无 invalid；无 terminal。

v72 增加 entry 瞄准偏移：rcp 在 `entryAimOffset` 下，沿“当前飞船→pad”
的初始方位把 entry 的 targetContext 向 pad 外延伸；transition 仍以真实
pad 为目标。`hat_offset_target` 放在 `guidance/highalt.ks`，entry 本身
仍只接收 targetContext。

v72（offset=+50 km；起点 AGL125.3km；交接 AGL63.0km/speed2999.2）：
29 个 TRN 样本，持续 101.6 s，平均间隔3.63 s；exit AGL29.98km；
`rangeErr` +84.2→-15.3 km（v71 为 -49.0 km，明显改善）；bias +19→+7，
最终实际 AoA≈89.7°；但16个高 AoA 样本 bankF≈179.9°（bankCmd=0），
最终 bankF 仍≈180°，需要确认是 AoA≈90时坐标/升力翻转还是实际滚转异常。
未接 terminal。v73 把 `entryAimOffset` 调到 +70 km。

v73（offset=+70 km；首条 RNT 起点 AGL110.98 km/M21.65；交接 AGL62.93 km/speed2991.5）：
27 个 TRN 样本，持续99.3 s，平均间隔3.82 s；exit AGL29.95 km；`rangeErr`
+71.2→-17.0 km，bias +19→+7，最终实际 AoA≈89.5°；高 AoA 段14个样本
bankF≈179.9°、bankCmd=0。**v73 起点与 v72（125.32 km/M17.02）不同，
不能把 offset 50→70 的收益单独归因**；先锁同一 entry 起点再比较。

注意：bankF≈180° 从 AGL约47 km 一直持续到退出，不只是短暂过零；
若该读数代表真实滚转/升力方向，会直接影响射程预测（预测器仍按 bank=0），
需要在射程闭合前确认。

v74：取消过渡段 AoA≈90 的目标；transition 不再改写 Mach 调度，也不再用
`alphaProfile`；沿用 entry 调度 + `alphaBias`，优先按预测落点/射程控制；
`transitionAoa` 参数移除，`entryAimOffset` 默认回到 0；GTR_BUILD=e、
RCP v74。

v75（entry 等待到 AGL<100km；首飞 waiting at 124.8km、start 99.98km；
交接 AGL62.41km/speed2998.2）：48 个 TRN 样本，持续167.0 s，平均间隔3.55 s；
exit AGL29.98km；rangeErr +34.5→-12.9 km；bias +19→-3；最终实际AoA≈40°；
bankF全程0。**高AoA的 bankF≈180°现象消失**。射程仍短约13km，末段目标
被 lowMachAoaMin=40° 托住；alphaBias=-3 并未饱和。需要下一步决定是否降低
低Mach AoA下限（风险：v64 低Mach失稳）或调整 entry 交接瞄准/目标。

v76：过渡段改为独立 AoA 包线 `transitionAoaMin=0`、`transitionAoaMax=90`，
不再继承 entry 的 `lowMachAoaMin=40`；预测器调用临时覆盖并恢复参数。
`GTR_BUILD=f`、RCP v76。

v76 首飞（entry 等待 129.0km、99.99km 启动；交接 AGL62.36km/speed2997.3）：
52 个 TRN 样本，持续168.2 s，平均间隔3.30 s；exit AGL29.95km；rangeErr
+35.3→-13.4 km；bias +19→-5；最终 cmd/实际≈26.9/28.3°；bankF全程0；
无 invalid、release clean。独立 AoA 下限生效（末段已低于40°），但降低 AoA
没有改善射程：-13.4 km 比 v75 的 -12.9 km 还略差。说明当前不是低 Mach
AoA 下限卡住射程，旧符号下“欠射降 AoA”在低 Mach 段可能不是正确的控制方向。

## 低空段 `guidance/lowalt.ks`（v78 起，v79 速度基准）

- **阶段位置**：25 km（highalt 退出）→ 1.1 km（landing 预点火前）；
  v36 起 RCP lowalt 在 1.1 km release 后自动 `RUNPATH` landing boot；
  v53 起 FAR 返回 NaN/Infinity 时临时关闭安全模式读取并转成 invalid far state，
避免 `Tried to push NaN into the stack` 终止脚本；
v44 起翻转启动时检测预点火引擎实际推力，0 油门点火不响应时自动重新点火；
v37 起 landing 在 1.1→0.9 km 使用预点火姿态保持；v42 翻转使用
smoothstep 参考轨迹（flipSlewTime=5 s），不再直接命令竖直；
v39 目标 AoA=90°，
每 0.2 s 按当前速度重算目标；v40 预点火阶段启动引擎，
v41 只 ACTIVE、不控油门，触发后才锁油门；触发后不再重复点火；v38 起垂直参考改为
  Flight16 landing burn 剖面（aRef=6.2、hT=70、vT=21.2、vTouch=1.0）；
  landing 点火高度 900 m；可由 `RCP_PARAMS["autoLanding"]=FALSE` 关闭。
- **控制交接**：lowalt 默认自己 `rnt_control_init`/`rnt_control_release`；v16 起
  如果 transition 退出时保留控制（`transitionKeepControl=TRUE`），lowalt 检测到
  `RNT_CTL_READY` 后直接复用，不再 release→init；
  highalt 在 25 km 已 release；v16 起可保留控制给 lowalt 复用。
- **AoA**：v31 起使用 Flight16 参考曲线，包线65..85°；通过独立的
  `LAT_ALPHA_BIAS` 修正预测落点 rangeErr，不再调用 entry 的 `rnt_step`。
- **横向**：v33 起航向直接取目标方位；bank 目标固定为0；
  v45 起目标方位差限幅 `latYawErrorMax=35°`、yaw slew `5°/s`，
  绝对上限仍是 `latYawMax=90°`。
- **低空制导**：独立 `lat_step` 直接调用 predictor，维护 `LAT_ALPHA_BIAS` 和
  `LAT_YAW_BIAS`；1.1 km release。
- **AoA 速率（v8）**：lowalt 自己的 `cmdAoaRate` 覆盖为 `lowAltAoaRate=1°/s`，
  不改 entry/transition 的全局 `cmdAoaRate=5°/s`。v7 低空段入口约7秒从67°拉到
  88.5°，过快；v8 放慢到1°/s。
- **误差基准**：v79 起 lowalt 设置 `velocityErrorFrame=TRUE`。`rangeError`/`crossRange`
  改为预测落点相对目标的 miss 向量在当前空气相对水平速度方向上的投影：
  `rangeErr=miss·vHat`（正=目标前方）、`crossErr=miss·sHat`（正=速度右侧）。
  旧定义保存在 `rangeErrorOld`/`crossRangeOld`；v6 起 entry 也使用速度基准。
- **RCP**：默认 `RCP_MODE="lowalt"`；若启动时高于25 km，先用 entry→highalt
  到25 km 再进入 lowalt；若当前已≤25 km，直接 lowalt。启动等待日志为
  `LAT waiting...`，开始为 `LAT start ...`，退出为 `LAT done reason=lowalt-exit`。
- **交接**：v30 起退出时 1.1 km release；v37 起 landing 立即做预点火姿态保持，
  到900 m释放并点火。

历史 v78 首飞（35km→600m）：92 个 LAT 样本/319.1 s；rangeErr -5.5→-19.7 km；
bias -10 饱和；AoA 最终85°；bankCmd 起始-20°、bankF程≈0；预测cross 21km→30m，
但实际FAR bank不响应，不能认定横向修正。v79 先把低空段的误差改成速度基准，待复测。

## AoA 射程控制试验（2026-12-20，flight）

v62 高高度诊断表明 bank 不能改变总升力方向（见 B 与已知限制），flight 保持关闭
bank 射程控制：

- `bankMin=bankMax=bankInitial=0`、`steerBankAoaMin=80`：`bankCmd` 恒为 0，
  roll 锁 0；
- `alphaBiasMax=10`、`alphaBiasRate=2`：现有 alpha bias 饱和分支因
  bankMin=bankMax 恒成立，成为射程主控制；
- 预测器 p0/footprint 都按 bank=0 预测；`modelAoA=TRUE`（默认）时按 `aoaCmd`
  构造相对气流取 FAR 气动，`tools/tests/amp.ks` 可对照新旧模型（先保持
  `holdAoA`/bank 0，再预测并释放）；
- `sepDragFactor=1.30`：预测器在 FAR 阻力上乘系数，补 SEP 舵面未进入 FAR
  `AEROFORCE` 的附加阻力（v62 诊断在 AoA70/q≈0.037 标定约 1.31；1.0 关闭）；
- 本轮暂不做横向控制（cross 会被忽略），先验证沿航迹 `rangeErr` 能否收敛。

首测（2026-12-20，rcp v57）：沿航迹 miss 577→289 km，cross 末值 20 m；alpha bias
打到 +10→-10，末段停在 -10；`rangeErr` 早期峰 3.17e6 m、末段 -289 km；
低 Mach 实际 AoA≈35–39° 而指令 12–21°，出现 3 次 `attitude out of range`。
该次预测器仍是旧模型（不建模 `aoaCmd`），bias 在延迟下过冲/饱和。

受控 amp 复测（2026-12-20，AGL 65.9 km，holdAoA=50，M≈23.6，q≈0.038）：
`model_20/50/80` 的 rangeErr≈168.8/175.3/188.7 km，确认 AoA↑→预测射程↑；
`legacy_cur` 1.93e6 m vs `model_cur` 171.8 km；`bank±30` 的 cross≈17.0/25.5 km。
因此 `modelAoA=TRUE` 下 alpha bias 符号已反转（过冲降 AoA），对应 rcp v59 /
build 2026-12-20-d。低 Mach AoA 权限仍是硬限制。

SEP 阻力修正后 amp（2026-12-20，AGL 64.7 km，holdAoA=50，`sepD=1.30`）：
`model_20/50/80` 的 rangeErr≈139.4/146.9/155.5 km，miss≈132.7/138.2/144.6 km；
与未修正组（AGL 65.9 km）相比整体缩短约 30–34 km。AoA↑→预测射程↑ 仍成立，
敏感度约 0.27 km/°，±10° 仅约 ±2.7 km，仍远不足以修正百 km 级误差。
`legacy_cur` 1.44e6 m vs `model_cur` 137.9 km；bank 结果只代表理想模型，物理上
已证明不成立。

修正后 90 km flight v63（build 2026-12-20-e，`sepDrag=1.3`）：AGL 88.4→0.61 km，
663 s；AoA 跟踪显著改善（vs applied MAE 1.96°，Mach 0–0.5 MAE 6.97°），但
miss 仍 741,789 m、cross 6 m；`rangeErr` +660k→-742k，bias 仍打满 ±10，末段
+10。说明阻力修正改善了姿态跟踪，但未改善射程；当前主因是基准轨迹和
AoA 射程控制权限（以及低 Mach 权限），需要旧符号 A/B 或重设基准/控制权限。

旧符号 A/B 的 90 km flight v64（build 2026-12-20-f，`alphaBiasSign=-1`）：
高 Mach 段旧符号把 bias 抬到 +10、cmd≈80°，避免了 v63 的大跳跃，AGL 从
94.4 km 平稳下降；在 AGL 19.6 km 时 rangeErr≈-254 km（v63 同高度约 -730 km）。
但 Mach<2 后 bias 打到 -10、cmd≈20-23°，低于可实现 AoA，出现 6 次
`attitude out of range`、bank ±179°、attErr 最大 81.5°，飞行未到 600 m。
结论：旧符号对射程更有利，但必须先解决低 Mach 低 AoA 指令导致的姿态失稳。
v65 起保留旧符号，并加 `lowMachAoaMach=2.5`、`lowMachAoaMin=40`：Mach<2.5 时
Alpha 指令下限 40°，避免欠射时负 bias 把指令压到飞行器做不到的 20°。

v65 flight（build 2026-12-20-g）完整飞到 AGL 650 m：miss 237,443 m、cross 20 m；
无 attitude out of range，valid 215/215；AoA MAE 1.39°、p95 7.94°，但 within 5°
仅 86.9%；Mach 2–4 MAE 7.58° 最大。`bias` 高 Mach +10、中低 Mach -10；M<2.5
指令被下限固定在 40°，实际约 40°。结论：低 Mach 下限解决了 v64 的失稳，miss
从 742 km 降到 237 km；剩余短射主要在中/高 Mach 的实际 AoA 下限（M<5 约
34–38°）和基准轨迹，下一步可提高低 Mach 保护覆盖的 Mach 范围或重设基准。

v66 flight（build 2026-12-20-h，`aoaMax=85`、`alphaBiasMax=15`、`alphaBiasMin=-10`）：
高 Mach 实际 AoA 到 85°，miss 降到 83,612 m、cross 42 m；高 Mach 上限 80→85
使 miss 从 237 km 降到 83.6 km。低 Mach 实际 AoA 地板升到约 53°，指令 40°，
0–0.5 Mach MAE 12.31°、总体 MAE 5.70°/p95 13.0°；飞行仍稳定完成，无 invalid。
结论：继续增大高 Mach AoA 对射程有效，但把低 Mach 实际 AoA 也抬高；下一步可
继续提高高 Mach 上限，或单独处理低 Mach AoA 地板/跟踪。
v67 取 `aoaMax=89`、`alphaBiasMax=19`、`alphaBiasMin=-10`，把高 Mach 目标推到
模型/目标俯仰上限 89°，其余低 Mach 下限 40°、旧符号、`sepDrag=1.30` 不变。
但 v67 同时换了新离轨参数：首飞起点 AGL 134.6 km / M15.66，飞行完成、miss 63.2 km；
最大指令 AoA≈82.4°，89° 上限实际未触发。该次与 v66（92.5 km/M26.3）不是同一起始
条件，不能把 miss 改善归因于 89° 上限；需要先确定是否以新离轨为新基线。

随后又换到起点 AGL 106.05 km / M23.5 再飞一次（同一 v67 配置）：complete，
miss 51,807 m、cross 136 m；AoA 跟踪 PASS（MAE 0.24°、p95 0.60°、within5 99.5%），
低 Mach 实际 AoA 40° 与下限一致，v66/v67 首飞的 ~53° 地板问题在这条弹道上消失。
高 Mach 最大指令 80.5°，89° 上限仍未触发；起点又不同，仍不能把这次 miss 改善
归因于 89° 上限。需锁定一条离轨参数作为基线，才能做有效单变量比较。

90 km flight v59（build 2026-12-20-d，modelAoA + 反号 bias）：AGL 88.7 km 起飞，
正常产生 AoA；高 Mach AoA 跟踪优（≥8 MAE 0.46°，1–2 0.18°），Mach<1 退化
（0–0.5 MAE 19.6°）；miss 734 km，cross 8 m；bias 打满 ±10，`rangeErr` 由
+675 km 摆到 -734 km。结合 amp 灵敏度约 0.3 km/°，±10° 仅约 ±3 km，AoA bias
不能作为主射程控制。v62 随后证明 bank 路线不可行（见 B）；下一步先把 SEP
舵面阻力纳入预测器，再重估 AoA 射程权限/基准轨迹/入口。

## Ctrl+C 应急

Ctrl+C 会留下 steering lock、`SHIP:CONTROL` 状态和展开的襟翼。中断后运行：

```kos
RUNPATH("0:/tools/tests/rcp_release.ks").
```

它先 `UNLOCK STEERING`，再回中三轴 + `NEUTRALIZE`，优先用
`rnt_native_flaps_release()` 恢复接管前捕获的 `deploy/ignore` 原值；没有捕获时
退化为收回襟翼、清 ignore。

## 已知限制

- Euler roll 与 FAR bank 不是同一角度定义；`steerBankSign` 只能修符号。
- AoA 在 80° 附近会来回跨过 `steerBankAoaMin`，roll 锁定/解锁可能抖动；
  当前按字面实现，未加回差。
- steering manager 的权限依赖襟翼 `deploy=true`、`ignore*=false` 和部件的
  `controlAuthority`；高攻角、低动压下仍可能权限不足。
- 2026-12-20 hold B 诊断（AoA 40°、q≈0.1）：
  - `holdBank=45`：`ignoreRoll=false`、roll 门限已打开，ROLLPID 输出约
    -139…-161°/s、`ROLLPID:MAXOUTPUT` 约 4.4e3°/s，但几何滚转稳态约 13°
    （瞬态最高约 29°）、FAR bank≈0；
  - `holdBank=20`：几何滚转仍约 13.3°、`smRe`≈-6.6°，四片舵面实际偏角
    （AFT_R/AFT_L/FWD_R/FWD_L）稳态约 5/30/78/78，前舵两片已到 78° 上限。
- 2026-12-20 高高度 hold C（90 km 起，AoA 70°/bank 20°）：几何滚转可达约 20°，
  襟翼 44–59° 未饱和，但 FAR bank 仍≈0.1°；说明“滚转/舵面权限不足”不足以
  解释 bank 不生效。
- v62 诊断进一步确认：`topB`≈38.6° 但 FAR bank≈0.02°；总非引力加速度
  43.1 m/s² vs FAR 33.8 m/s²、夹角 4.4°、横向仅 -0.21 m/s²。滚转不改变总
  升力方向，FAR 少掉约 28% 力（主要沿速度，符合 SEP 舵面阻力）。
  因此 bank 不能当射程/横向控制量；需把 SEP 阻力补进预测器，并重新评估
  AoA 射程权限与基准轨迹。
- 释放时恢复襟翼原状态可能影响 landing；landing 自己会写 SEP 模块，交接前确认。
- 新 AoA 模型（`modelAoA=TRUE`）仍使用当前姿态的机体轴/舵面状态，未建模姿态
  与舵面响应延迟；`modelAoA=FALSE` 可退回旧模型。
- `rnt_run` 仍跑到 600 m；低空段未验证，不做完整落地测试。
