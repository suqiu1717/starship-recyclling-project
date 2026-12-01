# 再入闭环姿态控制

`guidance/reentry.ks` 在预测-校正之外提供闭环姿态控制：

- `rnt_step` 每 2 s 给出 `targetAoA / targetBank / targetHeading`；
- 控制环每 `controlPeriod`（默认 0.05 s）按 AoA/bank/heading 三通道误差做 **PID**；
- 输出**直接写 `SHIP:CONTROL`**，由 KSP 原生 pitch/yaw/roll 混控驱动自动展开的
  SEP 舵面 + 反作用轮；
- **不再使用 `lib/ctl_wing.ks` 四翼混控**（该库只留给旧探针/历史）。

不接 boot/main，不自动启动 `landing.ks`。

## 控制链

```text
rnt_run
  ├─ rnt_control_init
  │     ├─ rnt_native_flaps_init：
  │     │     SEPFlapTarget Control Enabled=FALSE（释放可能的旧接管）
  │     │     WAIT 0.15 → 捕获 ModuleSEPControlSurface 的
  │     │     deploy/ignorePitch/ignoreYaw/ignoreRoll
  │     │     → deploy=TRUE、ignore*=FALSE → WAIT 1.0 等舵面展开
  │     ├─ PIDLOOP(Kp,Ki,Kd) x3，SETPOINT=0，MAXOUTPUT/MINOUTPUT
  │     └─ SAS OFF，三轴 trim/control 清零
  ├─ 每 guidancePeriod: rnt_step
  │     → targetAoA / targetBank / targetHeading
  │     → handover / footprint / predictSeconds
  ├─ 每 controlPeriod: rnt_control_step
  │     ├─ currentAoA   = FAR:AOA（无符号几何 AoA >90° 时改用 0–180° aoaU）
  │     ├─ currentBank  = FAR bank（AoA≥bankAoaMin 且 liftAccel>bankLiftMin）
  │     ├─ targetHeading = 当前空气相对速度的水平方向
  │     ├─ currentHeading = 机头 fore 的水平航向
  │     ├─ 目标 AoA 按 cmdAoaRate 平滑；bank 按 cmdBankRate 走最短角路径
  │     ├─ aoaError     = appliedAoa - currentAoA
  │     ├─ bankError    = wrap(appliedBank - currentBank)
  │     │                  appliedBank 来自 bankBase + crossBankGain*crossRange
  │     │                  限幅 ±bankErrMax，再乘 rollErrSign
  │     ├─ headingError = wrap(targetHeading - currentHeading)
  │     │                  yawAoaMax=180°，heading 环始终工作
  │     ├─ PIDLOOP:UPDATE(TIME:SECONDS, 0-error) x3
  │     └─ SHIP:CONTROL:PITCH/YAW/ROLL = sign * pid，再限幅
  └─ 退出: rnt_control_release()
        zero SHIP:CONTROL + NEUTRALIZE
        rnt_native_flaps_release（恢复捕获的 deploy/ignore 原值）
        WAIT 0.2 → 回读 deploy/ignore/SEPFlapTarget 校验
```

- 原生混控是主输出；反作用轮和舵面都响应同一个 `SHIP:CONTROL`。
- 不用 `ctl_wing_command`/`SEPFlapTarget` 混控：`Control Enabled` 会把原生
  pitch/yaw/roll 屏蔽掉，和直接 SHIP:CONTROL 冲突。
- PIDLOOP 只做 P/I：`PIDLOOP(Kp,Ki,0)`；`SETPOINT=0`、`UPDATE(TIME:SECONDS, 0-error)`。
  D 项在 PID 外用 `rateP/rateR/rateY`（机体角速度，测量值）叠加，避免 applied 目标
  的速率被当成误差导数。
- PID 输出先乘直接 plant 符号（`pitchSign/yawSign/rollSign`），再按每轴
  `pitchMin/Max` 等限幅，最后写 `SHIP:CONTROL`。
- 输出限幅 + kOS 退积分；`cmd["valid"]` 从 TRUE 变 FALSE、几何 AoA 越过 90°、
  handover 时重建 PIDLOOP，避免长再入段积分累积。
- 目标 AoA/bank 不会直接阶跃：按 `cmdAoaRate=10°/s`、`cmdBankRate=25°/s` 平滑；
  bank 用 `wrap180` 走最短角路径。
- 横向误差通过滚转通道：`bankCmd = clamp(bankBase + crossBankGain*crossRange,
  ±bankMax)`；`crossBankGain=-0.00005 deg/m`（正 cross → 负 bank）。
- `bankError` 限幅 ±45°（`bankErrMax`）；v39 实测正 roll 输出会让
  FAR bank 增大，所以 `rollErrSign=+1`。
- `bankValid` 需要 `|AoA|≥bankAoaMin(10°)` 且 `liftAccel>bankLiftMin(0.2 m/s²)`；
  无效时不做 bank 跟踪，只输出 0；`appliedBank` 在恢复有效时从实测重置。
- `NEUTRALIZE` 必须设置：只清零 `PITCH/YAW/ROLL` 不会解除 kOS 的控制锁。

## 运行方式

编辑 `tools/tests/rcp.ks` 顶部的 `RCP_MODE`，然后在活动
飞船终端运行：

```kos
RUNPATH("0:/tools/tests/rcp.ks").
```

`RCP_MODE` 取 `"bench"` / `"sign"` / `"hold"` / `"flight"`。日志写
`0:/logs/rcp.log`。启动行的 `ctlBuild=` 是
`guidance/reentry.ks` 的构建号（诊断 `RUNONCEPATH` 是否加载旧版）；`build=` 是
探针自己的。rcp.ks 启动时会把直接符号、PID 增益、`bankLiftMin` 等强制写进
`RCP_PARAMS`。`flight` 模式在 `ALT > flightMaxAGL`（默认 160 km）时拒绝接管。

所有控制模式都必须在 **1x 物理**、飞船 unpacked 时运行；时间加速会跳过
PartModule 的 FixedUpdate。

**改了 `guidance/reentry.ks` 后必须重启 kOS CPU（`REBOOT.`）**：
`RUNONCEPATH` 会把旧版留在 CPU 里；不重启文件改动不生效。

## AoA / heading 定义

- `aoaF` = `ADDONS:FAR:AOA`，与 FAR GUI 一致，带符号（抬头为正）。
- `aoaG` = 几何带符号角 `atan2(-vT, vF)`；在 90° 附近会从 +116° 跳到 −116°，
  不能直接用于过 90° 的控制。
- `aoaU` = `VANG(机头, 速度)`，0–180° 无符号；控制过 90° 用这个，HUD 也打印。
- `heading` = 速度矢量水平分量的当地航向（0=北，90=东）。目标 heading 取
  **当前空气相对速度** `SHIP:VELOCITY:SURFACE` 的水平方向；当前 heading 取机头
  `SHIP:FACING:FOREVECTOR` 的水平方向。yaw 只把机头保持在这个水平航向上；
  `yawAoaMax=180°`：yaw 始终工作，机头水平投影始终跟踪速度水平方向。
  机头接近垂直（AoA→90°+）时投影很小、会抖，yaw 可能较冲；这是已知代价。

## 参数

- 周期/门禁：`controlPeriod`、`armDelay`、`armAGLMin`、`guidanceDuty`、
  `predictBudget`、`maxControlFail`。
- 包线/横向：`aoaMin/aoaMax`、`bankMin/bankMax`、`bankErrMax`、`rollErrSign`、
  `lateralDeadband`、`crossBankGain`、`bankAoaMin`、`bankLiftMin`、`yawAoaMax`。
- 直接符号：`pitchSign/yawSign/rollSign`；`wing*` 与 `useReactionWheels`/
  `wingParams` 已停用，仅为旧探针保留。
- PID：`pitchKp/Ki/Kd`、`yawKp/Ki/Kd`、`rollKp/Ki/Kd`；输出限幅
  `pitchMin/Max` 等。
- 旧的 `ctl_wing` 混控参数/文档不再适用于本控制链。

## 符号标定流程

直接 SHIP:CONTROL 的原生舵面 + 反作用轮是**一个组合 plant**，必须重新标定；
旧混控/轮子的符号不能直接套用。

### 1. 襟翼展开

`rnt_native_flaps_init()` 会先释放 SEPFlapTarget，再设
`ModuleSEPControlSurface` 的 deploy=TRUE、ignorePitch/Yaw/Roll=FALSE。
kOS 的 `HASFIELD/GETFIELD/SETFIELD` 用的是 PAW 的 guiName，不是 C# 字段名；
SEP 这几个字段的 guiName 是本地化字符串（简中：偏转/俯仰/偏航/滚转），所以代码
按 `偏转 → #autoLOC_6001333 → deploy → Deploy → Deflection` 依次找可见字段。
`deployAngle` 保持部件里的基准角（当前 50°）。探针 bench/sign 模式会自动调用。

`rnt_native_flaps_init` 返回的 `reason='deployFields=N'` 表示找到几个可写
deploy 字段：N=4 表示自动展开成功；N=0 表示当前 kOS/语言下看不到 deploy，
需要先手动 Deploy 四片襟翼再跑 `sign`/`hold`/`flight`（脚本仍会清 ignore）。

### 2. `mode="sign"`（70–75 km）

保持姿态稳定，运行 rcp.ks：

- 记录 `direct axis=pitch ... aoa+/- aoaSign=...`：`aoaSign=+1` 表示正 pitch
  指令让几何 AoA 增大，`pitchSign=+1`；否则 -1。
- `axis=yaw` 看 `hdgDelta`：正 yaw 指令让 heading 增大则 `yawSign=+1`。
- `axis=roll` 看 `rate+/-`；bank 方向再用 `hold` 给 ±bank 偏置确认，
  据此设 `rollSign`/`rollErrSign`。

当前测试（bank 0 的 hold 已确认）：`pitchSign=+1`、`yawSign=-1`、
`rollSign=+1`、`rollErrSign=+1`。注意 pitch 符号与 bank 有关：bank≈0 时 +1，
bank≈180 时 -1（之前 sign 测试就是在倒飞姿态下给出 -1）。再入目标 bank 60–85，
v31 用 holdBank=60 验证该姿态下的 pitch 和 roll。把测得的符号写进 rcp.ks
顶部的 `SET RCP_PARAMS[...]` 行（启动会再次强制），并把 `signCalibrated` 保持 TRUE。

### 3. `mode="hold"`

用新 PID 固定当前（或 `holdUseCurrent=FALSE` 时的 `holdAoa/holdBank`）姿态，
跑 `holdTime` 秒。roll 符号可用 `holdUseCurrent=FALSE` + `holdBank=20` 给一个
bank 偏置来确认。检查：

- `aoaF/aoaU`、`bank` 收敛，`err` 不长期大；
- `pid=` 和 `out=` 不长期饱和；
- 积分不持续累积（长 hold 时误差应趋零）；
- 释放后 `released>0`、`stuck=0`、`mismatch=0`。

### 4. `mode="flight"`

解析 pad3，调用 `rnt_run`。它拒绝在 `signCalibrated=FALSE` 或
`AGL <= armAGLMin` 时接管。

## 测试范围（本轮）

**低空段不纳入验证。** `hold`/`sign` 要求 AGL ≥ 50 km、空速 ≥ 1500 m/s；
`sign` 还要求 `0.005 ≤ SHIP:DYNAMICPRESSURE ≤ 0.1 atm`。不满足时打印
`refused/aborted` 并返回，不接管控制。

- 高空但动压太低时 `bankValid=0`，roll 不受控；测试要选在升力足够的高度。
- `mode="flight"` 的验证只覆盖高空/高速段；低空接管/落地留给后续模块。
- `rnt_run` 仍保留 600 m handover/释放逻辑，但在低空段验证之前不要用它做
  完整落地测试。

## handover 规则

- `handoverReady`（AGL≤600 m、预测 miss≤200 m、下沉）→ 释放，
  `handoverClean=TRUE`。
- 否则 AGL≤`handoverAGL` 且仍在下降 → **强制释放**，`handoverClean=FALSE`。
- `valid=FALSE` / `outside footprint` **不释放**：保持最后指令继续飞。
- landed/splash/连续 `maxControlFail` 次控制失败 → 释放。
- 释放后 `WAIT 0.2` 并回读；`stuck>0` 或 `mismatch>0` 会在日志里报告。
- landing 直接写 `ModuleSEPControlSurface`；必须等 release 完成后再启动 landing。

## Ctrl+C 应急

Ctrl+C 会留下 `Control Enabled`/`SHIP:CONTROL` 状态和展开的襟翼。中断后运行：

```kos
RUNPATH("0:/tools/tests/rcp_release.ks").
```

它回中三轴 + `NEUTRALIZE`，优先用 `rnt_native_flaps_release()` 恢复接管前
捕获的 `deploy/ignore` 原值；没有捕获时退化为收回襟翼、清 ignore。

## 已知限制

- 直接 SHIP:CONTROL 的原生舵面 + 轮子组合 plant 符号必须用 rcp.ks 重新标定；
  旧混控/轮子符号不能直接套用。
- PIDLOOP 的 Kd 作用于误差，目标变化/测量噪声会引起微分踢；applied AoA/bank
  仍有速率平滑，必要时减小 Kd。
- 长再入段积分可能累积；靠输出限幅、kOS 退积分、小 Ki 和 invalid/handover
  重建控制。
- 原生襟翼的权限/升力依赖 `deploy=true`、`ignore*=false` 和部件的
  `controlAuthority`；若高攻角权限不足，仍可能姿态发散。
- 释放时恢复襟翼原状态可能影响 landing；landing 自己会写 SEP 模块，交接前确认。
- 预测器仍不建模 `aoaCmd` 对 FAR 系数的影响；已知限制。
- `rnt_run` 仍跑到 600 m；低空段未验证，不做完整落地测试。
