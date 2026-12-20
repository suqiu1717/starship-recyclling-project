# Starship / Super Heavy 回收飞控（kOS）

在 KSP 1.12.5 + kOS 1.5.1 + FAR 下，用 kOS 脚本实现 Starship 的再入预测-校正、
`LOCK STEERING` 姿态控制和末段翻转着陆。开发与验证环境为 RSS Earth。

> 这不是完整的发射/回收状态机：boostback、entry burn 和 `main/` 顶层调度
> 尚未实现。当前可用的是末段着陆，以及再入段的制导与姿态控制。

## 当前状态

| 模块 | 状态 |
|---|---|
| `guidance/landing.ks` | 已实现：翻转 + 垂直速度/水平位置 PD + 末段着陆，boot 入口可直接运行 |
| `guidance/reentry.ks` | 预测-校正已实现；控制已于 2026-12-01 切换为 `LOCK STEERING` |
| `guidance/transition.ks` | 新建并首飞：entry 后衔接段；速度<3000/AGL>20km 交接、**v70 起 AGL<30km 退出**；v76 过渡段独立AoA包线0..90，待测试 |
| 再入 → 着陆交接 | `rnt_run` 在 600 m AGL 释放襟翼并返回；**不自动启动 landing**，低空段未验证 |
| `main/` 顶层状态机 | 未实现（目录目前为空） |
| boostback / entry burn | 未实现 |
| 旧 PID + 直接 `SHIP:CONTROL` 控制 | 已归档到 `archive/pid_control_2026-12-01/`，暂缓开发 |

当前构建标记：

- `guidance/reentry.ks`：`RNT_BUILD = 2026-12-20-l`
- `guidance/transition.ks`：`GTR_BUILD = 2026-12-20-f`
- `tools/tests/rcp.ks`：`RCP_BUILD = v76-2026-12-20`

运行时启动日志里的 `ctlBuild=` 必须与 `RNT_BUILD` 一致，否则说明 kOS CPU 里
缓存了旧版脚本（`RUNONCEPATH` 不会自动重载）。

## 环境要求

- KSP 1.12.5
- kOS 1.5.1
- FAR（气动模型；脚本通过 `ADDONS:FAR` 读取 AoA/bank/升力等）
- kOS-Ferram addon：提供 `ADDONS:FAR`（安装在本机的
  `GameData/kOS-Ferram/`，不属于本仓库）
- RSS Earth（当前开发/测试环境；脚本本身不绑定具体天体）
- Waypoint Manager（着陆点 `pad3` 通过 `ALLWAYPOINTS()` 查找）

没有 kOS-Ferram/FAR 时，`predict/far_aero.ks` 返回 `ok=FALSE`，再入预测和
制导不会工作。

所有控制测试都应在 **1x 物理**、飞船 unpacked 时进行；时间加速会跳过
PartModule 的 FixedUpdate。

## 目录结构

仓库根目录对应 kOS 的 `0:/`，即游戏里的
`Kerbal Space Program/Ships/Script/`。

```text
Ships/Script/              # 仓库根 = kOS 0:/
├─ boot/                   # 每个 CPU/任务的入口与参数（当前 ltslanding.ks）
├─ main/                   # 顶层状态机（尚未实现）
├─ guidance/               # landing.ks（翻转+末段）、reentry.ks（再入）、transition.ks（entry 后衔接）
├─ predict/                # 统一预测接口、FAR 封装、3DOF 积分器、飞船状态
├─ lib/                    # 公共库；ctl_wing.ks 仅旧探针/历史使用
├─ data/                   # 测量值/预设（SEP 模式等），不是可调增益
├─ tools/                  # 标定/测试探针，不参与飞控加载
├─ docs/                   # 控制、参数、预测、结构、飞行记录
├─ archive/                # 归档版本，不参与飞控加载
├─ logs/                   # 运行日志（本地生成，不入库）
└─ kOS编程要点.md          # kOS 1.5.1 通用速查
```

## 快速开始

1. 安装 KSP、kOS、FAR、kOS-Ferram，并在目标天体上创建名为 `pad3` 的 waypoint。
2. 把本仓库内容复制到 `Kerbal Space Program/Ships/Script/`（保持目录结构）。
3. 在飞船的 kOS CPU 上把 Boot File Name 设为 `/boot/ltslanding.ks`。
4. 按飞船修改 `boot/ltslanding.ks` 里的发动机 tag、襟翼 tag、落点名称等参数。
5. 修改任何 `.ks` 后，在 kOS 终端执行 `REBOOT.`，否则 `RUNONCEPATH` 会继续用旧版。

## 再入制导与控制

`guidance/reentry.ks` 每 2 s 做一次预测-校正，输出目标 AoA/bank；控制环
（默认 0.05 s）把目标换算成 Euler 姿态，再交给 kOS steering manager：

```text
rnt_step（预测-校正）
  → targetAoA / targetBank / targetHeading
  → Euler: pitch = 速度倾角 + AoA，roll = bank（AoA<80° 时 0），
           heading = 速度水平方向
  → LOOKDIRUP → RNT_STEER_TARGET → LOCK STEERING
```

- 当前 AoA **小于 80°** 时 `targetRoll = 0`，yaw 只跟速度水平方向；
  `>= 80°` 才允许把预测器的 bank 换成滚转。门限由 `steerBankAoaMin` 控制。
- `steerBankSign` 用于修正 Euler roll → FAR bank 的方向；hold 测试发现 bank
  反向时改成 `-1`。
- 控制不再写 `SHIP:CONTROL:PITCH/YAW/ROLL`；只 `LOCK STEERING`，由 steering
  manager 驱动展开的 SEP 舵面和反作用轮。
- 进入控制时自动展开 SEP 襟翼（若当前语言/版本下看不到 deploy 字段，需要先手动
  Deploy 四片襟翼），退出时恢复原 `deploy/ignore*` 状态。
- `rnt_run` 在 600 m AGL 释放，返回 `handoverClean`；不会自动调用 landing。
  另提供通用交接参数：`handoverSpeed`/`handoverAGLMin`（速度/高度门限）和
  `handoverKeepControl`（交接时不释放控制，交给下一阶段继续用）。
- 衔接段已独立到 `guidance/transition.ks`，rcp 用 `RCP_MODE="transition"`：
  - v75 起 entry 只在 AGL<100 km 开始响应和控制；高于100 km 时 `rnt_run` 只等待、
    不初始化控制。rcp 不再在高空直接拒绝；
  - entry 在速度<3000 且 AGL>20 km 处交出控制；`handoverKeepControl=TRUE`，
    transition 复用已锁定的 `LOCK STEERING`/襟翼，不重新初始化；
  - transition 到 AGL<30 km 退出，本次不接 landing/terminal；
  - v74 起取消“名义 AoA 近似 90°”的过渡目标：沿用 entry 的 Mach 调度和
    `alphaBias`，由预测落点/射程控制决定 AoA；不再设置 `alphaProfile`；
  - v76 起过渡段使用独立 AoA 包线 `transitionAoaMin=0`、`transitionAoaMax=90`，
    不再继承 entry 的 `lowMachAoaMin=40`；预测与控制调用后恢复 entry 参数；
  - bank 仍在过渡段内按高度进度混合到 0；当前 flight 配置 bank 关闭；
  - `entryAimOffset` 默认改为 0，entry 与 transition 都直接瞄准真实 pad；
  - 后续 terminal 阶段由 30 km 以下接管，尚未实现。
- 2026-12-20 起 flight 试验（rcp v74）关闭 bank：`bankMin=bankMax=bankInitial=0`，
  `alphaBiasRate=2`，射程由 `alphaBias` 慢调；
  当前 `alphaBiasSign=-1` 做旧符号 A/B（过冲抬 AoA、欠射降 AoA）；
  低 Mach 保护 `lowMachAoaMach=2.5`、`lowMachAoaMin=40`；
  v68 提高高 Mach AoA 上限到模型上限：`aoaMax=90`、`alphaBiasMax=19`、`alphaBiasMin=-10`
  （负向保持 v65 的 -10，不放大中低 Mach 权限）；
  `modelAoA=TRUE` 时预测器按 `aoaCmd` 构造相对气流取 FAR 气动，并按
  `sepDragFactor=1.30` 补 SEP 舵面附加阻力；v62 证明 bank 不能改变总升力方向。
  横向控制仍关闭。日志 `bias=` 是当前 AoA bias。

## 末段着陆

`boot/ltslanding.ks` 定义参数并调用 `guidance/landing.ks` 的 `lts_landing()`：

- 船底 AGL 降到 `ignitionAGL`（默认 600 m）且在下沉时点火；
- 保持腹部姿态，随后直接命令竖直，由 steering manager 以
  `flipMaxStoppingTime` 完成翻转；
- 翻转完成后 A/B 前翼锁到 `flapAngle`（默认 78°），C/D 后翼在点火后设定；
- 垂直速度保持（常值减速度前馈 + PD）和水平位置 PD 飞到 cutoff；
- 发动机通过 kOS Name Tag（默认 `raptor1/2/3`）选择，襟翼通过 A/B/C/D tag 选择。

## 测试与标定

当前再入控制入口是 `tools/tests/rcp.ks`：

```kos
RUNPATH("0:/tools/tests/rcp.ks").
```

- `RCP_MODE = "hold"`：固定 `holdAoa/holdBank`，验证 AoA/bank 收敛和 roll 方向。
  - 测试 A：`steerBankAoaMin=80`、`holdAoa=40`、`holdBank=45` → 日志应显示 `tr=0`。
  - 测试 A2：`holdAoa=70`、`holdBank=0`、`holdTime=50` → 覆盖 Mach 20+ 调度上限。
  - 测试 B：`steerBankAoaMin=0`、`holdAoa=40`、`holdBank=20` → 找一般 bank 上限；
    45° 在 AoA 40°、q≈0.1 下保持不住。若 FAR bank 反向，把 `steerBankSign` 改成 `-1` 重测。
  - 测试 C（高高度诊断配置，需把 `RCP_MODE` 设为 hold）：90 km 起、`holdMinQ=0.00005`、
    `holdAoa=70`、`holdBank=20`、`bankMax=20`、`steerBankAoaMin=0`；
    v62 起同时记录 `topB`、`aTot`、`aFar`、`aAng`、`aLat`。
    结论：roll 可实现，但总气动力不随滚转 bank；bank 路线已放弃。
- `RCP_MODE = "flight"`：解析 `pad3`，调用 `rnt_run` 跑完整再入闭环。

Ctrl+C 中断后立即运行应急释放：

```kos
RUNPATH("0:/tools/tests/rcp_release.ks").
```

它会 `UNLOCK STEERING`、回中并 `NEUTRALIZE`，然后恢复襟翼。

其他探针：`rcp_flap.ks`、`far_probe.ks`、`predict_probe.ks`、
`reentry_probe.ks`（只读预测）、`amp.ks`（AoA 模型对照；会临时接管姿态再释放）、
`tools/calibration/sepmodeprobe.ks`。
`tools/tests/reentry_control_probe*.ks` 是旧四翼混控/直接 PID 时期的探针，
仅作历史参考，不是当前入口。

日志写在 `0:/logs/`（例如 `rcp.log`），只追加。

宿主机分析：`python tools/analysis/rcp_aoa.py logs/rcp.log` 解析 `hold` 和
flight（`RNT ...`）日志，给出 AoA 跟踪误差、`attErr`、roll、FAR bank、制导
有效性和释放检查；日志为追加写入，只看最新一次时加 `--last`，只分析某种模式
时加 `--mode hold` 或 `--mode flight`。

## 文档

| 文档 | 内容 |
|---|---|
| [docs/CONTROL.md](docs/CONTROL.md) | 再入控制架构、hold 测试、handover、Ctrl+C 应急 |
| [docs/PARAMS.md](docs/PARAMS.md) | 参数归属、再入/控制参数表、boot 模板 |
| [docs/PREDICTION.md](docs/PREDICTION.md) | 预测接口与积分器约定 |
| [docs/STRUCTURE.md](docs/STRUCTURE.md) | 目录/命名/加载规则 |
| [docs/FLIGHTLOG.md](docs/FLIGHTLOG.md) | 台架/飞行记录与参数变更历史 |
| [kOS编程要点.md](kOS编程要点.md) | kOS 1.5.1 语法、坐标系、LOCK STEERING 等速查 |

## 已知限制

- 再入 → 着陆的低空段尚未验证；当前不要把 `rnt_run` 当成完整落地程序。
- `steerBankAoaMin=80` 时，AoA<80° 的预测器 bank 指令按设计被忽略；
  2026-12-20 flight 首测确认 `bankCmd` 60–85° 全程未生效，射程控制失效（miss 577 km）。
- hold B 诊断：20°/45° bank 目标下前舵 78° 饱和，最大可持续几何滚转约 13°。
- v62 高高度诊断确认 bank 路线不可行：roll 20°、机体法向 `topB≈38.6°` 时，
  FAR bank≈0.02°、总气动横向加速≈-0.21 m/s²；滚动不能把升力方向 bank 出去。
- v62 同时测得 FAR 少约 28% 的总气动力，缺失部分符合 SEP 舵面附加阻力；
  `sepDragFactor=1.30`（v62 在 AoA70/q≈0.037 标定约 1.31）已加入预测器，
  后续射程预测需按含 SEP 阻力的模型重新评估。
- Euler roll 与 FAR bank 不是同一角度定义，`steerBankSign` 只能修符号，
  不能修高 AoA 下的角度差。
- 速度接近垂直时，速度水平投影很小，目标 heading 会退化。
- `main/`、boostback、entry burn 尚未实现；`signCalibrated` 已停用。
- `tools/tests/` 里保留了多个历史探针，当前入口只有 `rcp.ks`。

