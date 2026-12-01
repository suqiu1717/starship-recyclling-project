# Starship / Super Heavy 回收飞控（kOS）

在 KSP 1.12.5 + kOS 1.5.1 + FAR 下，用 kOS 脚本实现 Starship 的再入预测-校正、
`LOCK STEERING` 姿态控制和末段翻转着陆。开发与验证环境为 RSS Earth。

> 这不是完整的发射/回收状态机：boostback、entry burn 和 `main/` 顶层调度
> 尚未实现。当前可用的是末段着陆，以及再入段的制导与姿态控制。

## 当前状态

| 模块 | 状态 |
|---|---|
| `guidance/landing.ks` | 已实现：翻转 + 垂直速度/水平位置 PD + 末段着陆，boot 入口可直接运行 |
| `guidance/reentry.ks` | 预测-校正已实现；控制已于 2026-12-01 切换为 `LOCK STEERING`，待 hold/flight 验证 |
| 再入 → 着陆交接 | `rnt_run` 在 600 m AGL 释放襟翼并返回；**不自动启动 landing**，低空段未验证 |
| `main/` 顶层状态机 | 未实现（目录目前为空） |
| boostback / entry burn | 未实现 |
| 旧 PID + 直接 `SHIP:CONTROL` 控制 | 已归档到 `archive/pid_control_2026-12-01/`，暂缓开发 |

当前构建标记：

- `guidance/reentry.ks`：`RNT_BUILD = 2026-12-01-b`
- `tools/tests/rcp.ks`：`RCP_BUILD = v50-2026-12-01`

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
├─ guidance/               # landing.ks（翻转+末段）、reentry.ks（再入预测-控制）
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
  - 测试 B：把 `steerBankAoaMin` 改成 `0`、`holdBank=45` → `tr≈45`；若 FAR bank
    反向，把 `steerBankSign` 改成 `-1` 重测。
- `RCP_MODE = "flight"`：解析 `pad3`，调用 `rnt_run` 跑完整再入闭环。

Ctrl+C 中断后立即运行应急释放：

```kos
RUNPATH("0:/tools/tests/rcp_release.ks").
```

它会 `UNLOCK STEERING`、回中并 `NEUTRALIZE`，然后恢复襟翼。

其他探针：`rcp_flap.ks`、`far_probe.ks`、`predict_probe.ks`、
`reentry_probe.ks`（只读预测）、`tools/calibration/sepmodeprobe.ks`。
`tools/tests/reentry_control_probe*.ks` 是旧四翼混控/直接 PID 时期的探针，
仅作历史参考，不是当前入口。

日志写在 `0:/logs/`（例如 `rcp.log`），只追加。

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
- `steerBankAoaMin=80` 时，AoA<80° 的预测器 bank 指令按设计被忽略。
- Euler roll 与 FAR bank 不是同一角度定义，`steerBankSign` 只能修符号，
  不能修高 AoA 下的角度差。
- 速度接近垂直时，速度水平投影很小，目标 heading 会退化。
- `main/`、boostback、entry burn 尚未实现；`signCalibrated` 已停用。
- `tools/tests/` 里保留了多个历史探针，当前入口只有 `rcp.ks`。

## 仓库约定

- 注释用中文，标识符/kOS 名称用 English。
- 新脚本用短角色前缀（如 `rcp`），版本号写在脚本内的 build 标记里，
  不要堆进文件名。
- `logs/`、`.claude/`、编译产物 `.ksm` 不入库。
- 修改 `guidance/reentry.ks` 后必须 `REBOOT.` kOS CPU。

## 许可证

尚未指定。正式发布前请补充 `LICENSE`。
