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

`RCP_MODE` 取 `"hold"` / `"flight"`。日志写 `0:/logs/rcp.log`。启动行的
`ctlBuild=` 是 `guidance/reentry.ks` 的构建号（诊断 `RUNONCEPATH` 是否加载
旧版）；`build=` 是探针自己的。`flight` 模式在 `ALT > flightMaxAGL`
（默认 160 km）时拒绝接管。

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

### B. bank 跟踪与方向

把 `RCP_PARAMS["steerBankAoaMin"]` 临时改成 `0`，`holdBank=45`：

- 日志 `tr≈45`，FAR bank 朝同一方向变化；
- 若 bank 往反方向走，把 `steerBankSign` 改成 `-1` 再测；
- `holdUseCurrent=TRUE` 时可从当前 bank 开始，避免大角度阶跃。

## flight 测试

解析 pad3，调用 `rnt_run`。`rnt_run` 在 AGL ≤ `armAGLMin`（默认 700 m）时
拒绝接管；`signCalibrated` 已停用，不再作为门禁。

## 参数

- 周期/门禁：`controlPeriod`、`armDelay`、`armAGLMin`、`guidanceDuty`、
  `predictBudget`、`maxControlFail`。
- 姿态：`aoaMin/aoaMax`、`bankMin/bankMax`、`cmdAoaRate`、`cmdBankRate`、
  `ctlSlewDtMax`、`steerBankAoaMin`、`steerBankSign`。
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

## handover 规则

- `handoverReady`（AGL≤600 m、预测 miss≤200 m、下沉）→ 释放，
  `handoverClean=TRUE`。
- 否则 AGL≤`handoverAGL` 且仍在下降 → **强制释放**，`handoverClean=FALSE`。
- `valid=FALSE` / `outside footprint` **不释放**：保持最后指令继续飞。
- landed/splash/连续 `maxControlFail` 次控制失败 → 释放。
- 释放后 `WAIT 0.2` 并回读；`stuck>0` 会在日志里报告。
- landing 直接写 `ModuleSEPControlSurface`；必须等 release 完成后再启动 landing。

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
- 释放时恢复襟翼原状态可能影响 landing；landing 自己会写 SEP 模块，交接前确认。
- 预测器仍不建模 `aoaCmd` 对 FAR 系数的影响；已知限制。
- `rnt_run` 仍跑到 600 m；低空段未验证，不做完整落地测试。
