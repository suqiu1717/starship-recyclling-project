# Starship / Super Heavy 回收飞控（kOS）

**当前版本：v52**

基于 kOS 的 Starship 再入、低空接近与末段着陆飞控脚本。目标环境为
KSP 1.12.5 + kOS 1.5.1 + FAR，开发与验证环境为 RSS Earth。

> **项目状态：开发中 / 实验性。**
> 当前只有各飞行阶段脚本和测试入口，没有完整的发射/回收顶层状态机；
> boostback、entry burn 和 `main/` 调度尚未实现。

## 功能概览

| 阶段 | 文件 | 当前状态 |
|---|---|---|
| 再入 | `guidance/reentry.ks` | 预测-校正 + `LOCK STEERING` 姿态控制；AGL<100 km 时启动；完整 entry→highalt 流程可用；v7 起误差使用速度基准，entry 横向 bank 收回为0 |
| 高空段 | `guidance/highalt.ks` | entry 在 AGL<55 km 接管；v19 固定到 AGL<25 km 交给低空段（不再按 rangeError 提前交接）；独立 AoA 包线 0..90°；速度基准误差；独立纵向 alphaBias（从0起算，上限19°）；偏航横向修正（上限35°）；rollTrim A/B；roll=0 参考速度坐标；未接 terminal；待飞行验证 |
| 低空 | `guidance/lowalt.ks` | 25 km→1.1 km 独立低空段；v31 独立制导：Flight16 参考 AoA 曲线、AoA 包线 60..88°、alphaBias 射程修正、**yaw/heading 横向**（bank=0）；独立控制会话；1.1 km 释放；v48 交接目标 range=-150 m、bias上限20；v49 AoA 上限收回88°；v36 RCP `autoLanding=TRUE` 自动接 landing |
| 末段着陆 | `guidance/landing.ks` | 预点火姿态保持（1.1→0.9 km）+ 点火/翻转 + 垂直速度/水平位置 PD + 末端着陆；可由 `boot/ltslanding.ks` 启动 |
| 顶层状态机 | `main/` | 未实现，目前为空 |
| boostback / entry burn | — | 未实现 |
| 旧 PID + 直接 `SHIP:CONTROL` 控制 | `archive/pid_control_2026-12-01/` | 历史归档，不再作为当前入口 |

当前构建标记：

| 文件 | 构建标记 |
|---|---|
| `guidance/reentry.ks` | `RNT_BUILD = v52` |
| `guidance/highalt.ks` | `HAT_BUILD = v52` |
| `guidance/lowalt.ks` | `LAT_BUILD = v52` |
| `tools/tests/rcp.ks` | `RCP_BUILD = v52` |

运行时启动日志中的 `ctlBuild=` / `hatBuild=` / `latBuild=` 应与上述构建标记一致。
`RUNONCEPATH` 不会自动重载脚本，修改 `.ks` 后需要执行 `REBOOT.`。

## 仓库结构

仓库根目录对应 kOS 的 `0:/`，即游戏中的：

```text
Kerbal Space Program/Ships/Script/
```

```text
Ships/Script/
├─ boot/                   # 每个 CPU/任务的入口与参数（当前 ltslanding.ks）
├─ main/                   # 顶层状态机（尚未实现）
├─ guidance/               # reentry.ks、highalt.ks、lowalt.ks、landing.ks
├─ predict/                # 预测接口、FAR 封装、3DOF 积分器、飞船状态
├─ lib/                    # 公共库；ctl_wing.ks 仅旧探针/历史使用
├─ data/                   # 测量值/预设（例如 SEP 模式），不是可调增益
├─ tools/                  # 标定/测试探针，不参与飞控加载
├─ docs/                   # 控制、参数、预测、结构、飞行记录
├─ archive/                # 历史归档，不参与飞控加载
├─ logs/                   # 运行日志（本地生成，不入库）
└─ kOS编程要点.md          # kOS 1.5.1 通用速查
```

## 环境要求

- KSP 1.12.5
- kOS 1.5.1
- FAR：提供气动模型，脚本通过 `ADDONS:FAR` 读取 AoA、bank、升力等
- kOS-Ferram：提供 `ADDONS:FAR`；需要单独安装，**不在本仓库中**
- RSS Earth：当前开发/测试环境；脚本本身不绑定具体天体
- Waypoint Manager：通过 `ALLWAYPOINTS()` 查找着陆点 `pad3`

没有 FAR 或 kOS-Ferram 时，`predict/far_aero.ks` 返回 `ok=FALSE`，再入预测和
制导不会工作。

所有控制测试都应在 **1x 物理**、飞船 unpacked 时进行；时间加速会跳过
PartModule 的 FixedUpdate。

## 安装与快速开始

1. 安装 KSP、kOS、FAR、kOS-Ferram、Waypoint Manager。
2. 在目标天体上创建名为 `pad3` 的 waypoint；按飞船修改 `boot/ltslanding.ks`
   中的发动机 tag、襟翼 tag、落点名称等参数。
3. 把本仓库内容复制到 `Kerbal Space Program/Ships/Script/`，保持目录结构。
4. 若只测试末段着陆，在飞船 kOS CPU 的 Boot File Name 中填入
   `/boot/ltslanding.ks`。
5. 修改任何 `.ks` 后，在 kOS 终端执行 `REBOOT.`。

### 再入 / 低空测试入口

再入相关阶段通过 `tools/tests/rcp.ks` 手动运行：

```kos
RUNPATH("0:/tools/tests/rcp.ks").
```

`RCP_MODE` 支持：

- `hold`：固定 AoA/bank，验证姿态收敛和 roll 方向；
- `flight`：直接运行 `rnt_run` 做再入闭环，在 AGL 600 m 释放；
- `highalt`：entry 在 AGL<55 km 交给高空段，高空段固定到 AGL<25 km 交接；
- `lowalt`：默认模式；若启动时高于 25 km，会先自动运行 entry→highalt 到
  25 km，再进入低空段；若当前已经≤25 km，则直接进入低空段。

v36 起 `lowalt` 模式默认 `autoLanding=TRUE`：lowalt 在 1.1 km 释放后自动
`RUNPATH("0:/boot/ltslanding.ks")`，由 landing 等到 900 m 点火并完成翻转/末段。
中断后需要应急释放时运行：

```kos
RUNPATH("0:/tools/tests/rcp_release.ks").
```

它会 `UNLOCK STEERING`、回中并 `NEUTRALIZE`，然后恢复襟翼。

## 制导与控制

### 再入段

`guidance/reentry.ks` 每 2 s 做一次预测-校正，输出目标 AoA、bank 和航向；
控制环默认 0.05 s，将目标转换为 Euler 姿态后交给 kOS steering manager：

```text
rnt_step（预测-校正）
  → targetAoA / targetBank / targetHeading
  → Euler: pitch = 速度倾角 + AoA，roll = bank（AoA<80° 时 0），
           heading = 速度水平方向
  → LOOKDIRUP → RNT_STEER_TARGET → LOCK STEERING
```

- 控制只使用 `LOCK STEERING`，不直接写
  `SHIP:CONTROL:PITCH/YAW/ROLL`。
- 进入控制时自动展开 SEP 襟翼；退出时恢复原 `deploy/ignore*` 状态。
- 当前 `steerBankAoaMin=80`：AoA<80° 时 `targetRoll=0`，AoA≥80° 才允许把
  预测器 bank 转为滚转。
- entry 使用速度基准误差，但横向 bank 权限收回为0：
  `bankMin=0`、`bankMax=0°`、`bankInitial=0`；highalt 在自己的预测调用中
  也保持 bank=0，lowalt 继续使用自己的 `lowAltBankMax=20°`。
- entry 默认在 AGL<100 km 才开始响应并初始化控制。
- 正常再入流程在 600 m 释放；也可以通过通用交接参数
  `handoverSpeed` / `handoverAGLMin` / `handoverKeepControl` 交给下一阶段。
- v18 起速度门限取消：entry 在 AGL<55 km 且下沉时交给高空段；highalt 起点不再
  要求速度；`verticalSpeed<0` 仍保留，避免上升阶段交接。
- v27 起 entry 全段启用小幅横向 yaw：幅度上限4°、比例
  `-0.00015°/m`、cross 死区1000 m；不再设 Mach 条件，只改航向，
  不改 bank/alphaBias。highalt 仍用自己的 yaw 逻辑。

### 高空段

`guidance/highalt.ks` 位于 entry 和低空段之间：

- v18 起 takeover 高度为 AGL<55 km（`transitionStartAGL=55000`），速度条件取消；
  entry 在 AGL<55 km 且正在下沉时保留控制交给 highalt；v19 起 lowalt 固定从
  AGL<25 km 接入；
- 独立 AoA 包线为 `transitionAoaMin=0`..`transitionAoaMax=90`，覆盖 entry 参数
  后恢复；
- `velocityErrorFrame=TRUE`，高空段使用速度基准误差；
- 高空段有独立纵向修正：`transitionRangeSign=-1`、
  `transitionRangeRate=1`、`transitionRangeMax=19`、`transitionRangeMin=-10`，
  进入时把 `RNT_ALPHA_BIAS` 重置为 `transitionRangeInitial=0`，不再继承
  entry 的饱和 bias；该 alphaBias 由速度基准 `rangeError` 驱动；
- v2 起增加偏航横向修正：`crossRange` 通过 `yawCmd` 加到速度水平航向，
  用偏航/侧滑修正横向落点误差。v6 收回幅度：`transitionYawMax=35°`、
  `transitionYawRate=4°/周期`、`transitionYawSign=-1`、`transitionYawInitial=0`、
  `transitionYawCrossTol=500`。`transitionYawSign=-1` 表示
  `crossRange>0`（落点在速度右侧）时向左偏航；若实际横向响应方向相反，
  用 `transitionYawSign` 做 A/B；
- v34 起 yaw 改为 cross PD + crossRate 提前制动：
  `transitionYawGain=0.006°/m`、`transitionYawDamp=0.01°/(m/s)`，
  仍保持“速度航向+yaw”，不改为目标方位；
- v5 起曾用 `transitionDisableRoll=TRUE` 禁止 roll 输出；实际 FAR bankF 仍会
  由偏航侧滑产生；
- v10/v11 曾 A/B rollTrim（README 历史见 CONTROL）；v16 试过停用 rollTrim
  并把 rangeMax 提到30，导致姿态翻转；v17 回退该组合，只在 v14 基础上保留
  highalt→lowalt 控制交接连续性；
- bank 仍按高度进度混合到 `transitionBank=0°`；当前 flight 配置 bank 关闭；
- v17 起只保留 highalt→lowalt 控制交接连续性：highalt 退出时可通过
  `transitionKeepControl=TRUE` 保留已锁定的控制，让 lowalt 直接复用，避免
  release→rnt_control_init 的空隙；rollTrim/rangeMax 恢复 v14 配置；
- v13 起 `transitionRollVelocityRef=TRUE`：highalt 的 roll=0 参考从当地水平改为
  速度坐标。控制目标使用速度方向作为 rollAxis，顶部参考取 `UP` 中垂直于速度的
  分量；entry/lowalt 仍保持原来的当地水平 roll 参考；
- v19 起高空段不再按 `rangeError` 提前交接；固定到 AGL<25 km
  （`transitionHandoverMinAGL=25000`）才交给 lowalt；
- v22 起只在 highalt 启用预测优化：20–40 km 用
  `transitionFineStep=1 s` 的细步长；
- v23 关闭 v22 的预测跳变保持（`transitionPredictionJumpLimit=0`）：v22 的
  8 km guard 在高空段正常下降时多次误触发，冻结 yaw 并使横向恶化；
- v26 重新启用窄范围 range guard：
  `25–35 km`、`12000 m`、最多连续保持2周期；只冻结 bank/alphaBias 的
  range 通道，**不冻结 yaw**，`valid` 仍为 true；entry/lowalt 不启用；
  当前没有 terminal/landing 接管。

### 低空段

`guidance/lowalt.ks` 是 25 km→1.1 km 的独立阶段：

- 默认执行 `rnt_control_init` / `rnt_control_release`；v16 起若 highalt 保留控制，
  则直接复用该控制会话；
- v31 起 lowalt 制导独立于 entry：自己调用 predictor、维护 `LAT_ALPHA_BIAS`
  和 `LAT_YAW_BIAS`，不再调用 `rnt_step`；
- AoA 参考使用 Flight16 姿态曲线：25 km 约55°，10.5 km 约81°，1.1 km 约71°；
  AoA 包线 60..88°，alphaBias 独立修正 range；v46 起 range 死区500 m、
alphaBias 下限-15°；v48 起 10 km 以下 range 目标为 -150 m（目标带
±50 m），alphaBias 上限20°；v49 把 AoA 上限从90收回到88，
避免5–6 km 附近高 AoA 导致 bank 翻转；
- 横向改为 yaw/heading 朝向目标点，bank 目标0；v33 起航向直接取目标方位
  （`targetBearing - 当前速度航向`），不再按 crossRange 增量摆动；
  v45 起目标方位差先限制在 `latYawErrorMax=35°`，并按
  `latYawSlewRate=5°/s` 渐进，避免大误差时一步打满90°偏航导致失速翻滚；
- v8 起 lowalt 专用 AoA 变化率 `lowAltAoaRate=1°/s`；v35 起在 25–20 km
  按 |rangeError| 缩放：`aoaRate = max(latAoaRateMin, lowAltAoaRate * latRangeTol / |rangeError|)`，
  误差<=latRangeTol（当前500 m）时保持1°/s，误差越大越慢，最低0.2°/s；
- v30 起 1.1 km 释放；v36 起 RCP lowalt 默认自动接 landing；
  landing 点火高度按 Flight16 研究改为 `ignitionAGL=900 m`。

### 误差基准

这是当前版本需要特别注意的地方：

- v6 起 **entry、highalt 和 lowalt 全部使用速度基准**：

```text
e = 预测落点 - 目标点
vHat = 当前空气相对水平速度方向
sHat = 与 vHat 垂直的水平方向

rangeError = e · vHat    # 正=预测落点在速度方向越过目标
crossRange = e · sHat    # 正=预测落点在速度方向右侧
```

entry/highalt/lowalt 使用同一速度基准，交接处不再因基准切换出现
`rangeErr/cross` 定义跳变。水平速度太小时会退回使用“当前→目标”方位。

### 末段着陆

`boot/ltslanding.ks` 定义参数并调用 `guidance/landing.ks` 的 `lts_landing()`：

- v37 起 landing 从 lowalt 交接后会先进入预点火姿态保持；v39 起目标 AoA
  改为 `preIgnitionAoA=90°`，并显示 `Armed...AoA=`；v40 起预点火阶段启动引擎，
  v41 起只 ACTIVE/点火、**不设置或锁定油门**；v51 起预点火只锁定接管瞬间
  计算出的 AoA90 目标，不再每 0.2 s 跟随 FPA 重算，避免无推力时机头随
  FPA 变陡持续下压；到 900 m 后才锁油门进入翻转；
- 船底 AGL 降到 `ignitionAGL`（v30 起默认 900 m）且在下沉时点火；
- v42 起翻转改为平滑参考轨迹：`flipSlewTime=5.0 s`，smoothstep 推进
  “剩余角度”，只绕固定纯俯仰轴旋转；不再每拍直接命令竖直，避免来回振荡；
  `FLIP` 行同时写入 `logs/ship_landing.log`；
- v44 起：进入翻转后检查预点火引擎是否真的产生推力；若 0 油门点火导致
  后续 throttle 不响应，则按当前油门重新点火；同时在日志 `thr=` 输出实际推力；
- 翻转完成后按 `flapAngle` 设定前/后翼；
- v50 起 HOLD 入口按当前 `entrySpeed/entryHeight` 自适应降低参考
  减速度，避免固定 Flight16 `aRef=6.2` 在入口速度偏低时把油门压到0.1、
  并向下压机头追参考速度；
- v49 起 HOLD 阶段的完整 `HOLD H=...` 行也写入 `logs/ship_landing.log`；
- v38 起垂直速度使用 Flight16 landing burn 参考：
  `landingRefDecel=6.2`、`landingRefHT=70 m`、`landingRefVT=21.2 m/s`，
  70 m 以上按 `sqrt(VT²+2*aRef*(h-hT))`，70 m 以下线性收到
  `touchdownSpeed=1.0 m/s`；前馈同步按该剖面计算；
- 发动机通过 kOS Name Tag（默认 `raptor1/2/3`）选择，襟翼通过
  A/B/C/D tag 选择。

## 测试与调试

- 测试日志写入 `0:/logs/`，例如 `logs/rcp.log`；日志只追加以避免覆盖历史。
- `tools/analysis/rcp_aoa.py` 可解析 `hold` 和 `flight` 日志，输出 AoA 跟踪误差、
  `attErr`、roll、FAR bank、制导有效性和释放检查。
  ```text
  python tools/analysis/rcp_aoa.py logs/rcp.log --last --mode flight
  ```
- highalt/lowalt 的 `HAT`/`LAT` 行与 entry 的 `RNT` 行使用同一速度基准，可对比；
  时不要直接比较两者的 `rangeErr`/`cross`。
- `tools/tests/` 中还有 `rcp_flap.ks`、`far_probe.ks`、`predict_probe.ks`、
  `reentry_probe.ks`、`amp.ks` 等探针；部分旧探针仅作历史参考，当前入口是
  `rcp.ks`。
- 更详细的 hold 标定、handover、Ctrl+C 应急流程见 `docs/CONTROL.md`。

## 已知限制

- **没有顶层调度**：`main/` 为空；发射、boostback、entry burn、完整回收流程
  尚未实现。
- **v36 自动接 landing**：RCP lowalt 在 1.1 km 释放后自动执行 landing boot；
- **v37 预点火保持**：landing 在 1.1→0.9 km 接管姿态；v39 把目标 AoA
  抬到90°，避免中间200 m无控制，到900 m释放并点火；
- **v38 landing 垂直参考**：采用 Flight16 的 aRef/hT/vT 分段剖面，touchdown
  速度从1.5降到1.0 m/s（pad 版本；塔捕可另行设为2.95）；
- **v44 翻转油门**：翻转开始后若预点火引擎没有实际推力，会自动重新点火；
  `FLIP` 行增加 `thr=` 实际推力，便于确认油门没有消失；
- **v45 lowalt 偏航保护**：Entry miss 很大、目标在侧后方时，lowalt 不再直接
  输出90°偏航；目标方位差限幅35°、yaw slew 5°/s，避免25 km附近失速翻滚；
- **v48/v49 低空防过冲**：10 km 以下 range 目标 `-150 m`，目标带
  `latRangeBand=50 m`；alphaBias 上限20°；v49 AoA 上限88°，避免 AoA90
  在低空引起 bank 翻转、把不良姿态交给 landing；
- **v50 landing HOLD 参考锚定**：HOLD 入口实际约41 m/s、而固定 Flight16
  剖面要求约85 m/s，导致油门到0.1并压机头追速；v50 改为按入口速度
  自适应降低 `aRef`，使 HOLD 入口参考与当前速度连续；
- **v51 预点火俯仰锁定**：预点火只在接管瞬间按 AoA90 计算一次目标，
  不再随速度方向每周期重算，避免无推力阶段 FPA 变陡时机头下压；
- **v52 快速翻转**：`flipSlewTime` 5→3 s、`flipMaxStoppingTime` 4→3、
  `flipTimeout` 8→6 s；仍用平滑参考轨迹，不回到直接命令竖直的振荡方式；
  alphaBias 下限放到-15°、AoA 下限放到60°，让 lowalt 有更多射程修正权限。
- **roll/bank 横向权限很弱**：历史诊断（v62）表明当前构型中 roll 基本不能改变
  总升力方向；低空段实测 `bankCmd≈-20°` 时 FAR `bankF≈0`，横向误差仍约
  18 km。速度基准只是让误差定义正确，并没有让 roll 生效。
- **高 AoA bank 异常**：低空段在 `aoaF≈87.7°` 时曾出现 `bankF≈179°`，随后在
  较低 AoA 恢复；高 AoA 下 Euler roll 与 FAR bank 的关系尚未解决。
- **低空段纵向尚未完全闭合**：飞行结束预测 `rangeErr≈-7.5 km`，
  `alphaBias=-10` 饱和，AoA 到达 85° 下限；v48 已把 alphaBias 上限放到20°、
AoA 上限放到90°，并把 range 目标设为 -150 m；仍需飞行确认。
- **entry 横向权限已收回**：当前 entry 保持 `bankMax=0°`，横向仍由 highalt
  的偏航和 lowalt 的 bank 通道处理；highalt 的 rollTrim 是历史 A/B 试验，
v13 起其 roll0 参考改为速度坐标。
- `main/`、boostback、entry burn 未实现；`signCalibrated` 已停用。
- 当前配置 `steerBankAoaMin=80` 时，低 AoA 预测器 bank 指令按设计被忽略；
  RCP flight 配置的 bank 关闭，低空段才有自己的 bank 指令。
- 所有控制测试必须在 1x 物理下运行；时间加速会跳过 PartModule 更新。
- `tools/tests/` 保留历史探针；只有 `rcp.ks` 是当前再入测试入口。

## 文档

| 文档 | 内容 |
|---|---|
| [docs/CONTROL.md](docs/CONTROL.md) | 再入控制架构、transition/lowalt、hold 测试、handover、Ctrl+C 应急 |
| [docs/PARAMS.md](docs/PARAMS.md) | 参数归属、再入/控制/低空段参数表 |
| [docs/PREDICTION.md](docs/PREDICTION.md) | 预测接口、积分器约定、速度基准误差 |
| [docs/STRUCTURE.md](docs/STRUCTURE.md) | 目录、命名、加载规则 |
| [docs/FLIGHTLOG.md](docs/FLIGHTLOG.md) | 台架/飞行记录、版本与参数变更历史 |
| [kOS编程要点.md](kOS编程要点.md) | kOS 1.5.1 语法、坐标系、LOCK STEERING 等速查 |
