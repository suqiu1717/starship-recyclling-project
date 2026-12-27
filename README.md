# Starship / Super Heavy 回收飞控（kOS）

**当前构建：v58**

基于 kOS 的星舰再入、低空接近与末段回收制导脚本。

开发环境：KSP 1.12.5 + kOS 1.5.1 + FAR 0.16.1.2 + kOS-Ferram + RSS Earth + Waypoint Manager。

> **状态：实验性 / 开发中。**
> pad 回收的 entry → highalt → lowalt → landing 流程已跑通；
> 塔架模式的 1-3-2 分级关机已实现但尚未飞行验证；
> 塔架捕获机构不在本仓库内。
> 顶层状态机、boostback、entry burn 尚未实现。

---

## 当前能力

| 阶段 | 入口文件 | 说明 |
|---|---|---|
| 再入 | `guidance/reentry.ks` | AGL<100 km 启动；预测-校正；速度基准误差；bank 关闭 |
| 高空段 | `guidance/highalt.ks` | AGL<55 km 接管；AGL<25 km 交给低空段；alphaBias 纵向 + yaw 横向 |
| 低空段 | `guidance/lowalt.ks` | 25 km → 1.1 km；独立预测/控制器；Flight16 参考 AoA；目标航向横向 |
| 末段着陆 | `guidance/landing.ks` | 预点火保持、点火、翻转、垂直/水平控制、cutoff |
| 完整测试入口 | `tools/tests/rcp.ks` | 默认 `lowalt`，自动接 landing |
| landing 单独入口 | `boot/ltslanding.ks` | 只运行 landing，参数也在此配置 |

当前构建标记：

```text
RNT_BUILD = v58  (guidance/reentry.ks)
HAT_BUILD = v58  (guidance/highalt.ks)
LAT_BUILD = v58  (guidance/lowalt.ks)
RCP_BUILD = v58  (tools/tests/rcp.ks)
```

修改 `.ks` 后必须执行：

```kos
REBOOT.
```

## 飞行流程

```text
entry（AGL<100 km）
  ↓ AGL<55 km
highalt
  ↓ AGL<25 km
lowalt（25 km → 1.1 km）
  ↓ 释放控制
landing
  ├─ 1.1 km → 0.9 km：预点火姿态保持
  ├─ 0.9 km：点火、翻转
  └─ HOLD：垂直/水平控制 → touchdown cutoff
```

- entry 横向 bank 关闭，误差使用速度基准。
- highalt 固定到 AGL<25 km 交接；20–40 km 使用 1 s 预测步长。
- lowalt 的 AoA 包线为 `60°..88°`；10 km 以下 range 目标为 `-150 m ± 50 m`；横向目标直接指向目标方位，并带 35°/5°/s/90° 安全限制；bank 目标为 0。
- landing 预点火目标 AoA 在接管时计算一次并锁定；翻转使用 `flipSlewTime=3.0 s` 的平滑轨迹；HOLD 垂直参考按入口速度自适应锚定；负高度下参考速度钳位到 `touchdownSpeed`。

## 回收模式

默认是 **pad 回收**：

```text
recoveryMode = "pad"
postFlipShutdownEnabled = FALSE
```

此时三台发动机一起工作到 touchdown cutoff。

**tower** 回收才启用 1-3-2 分级关机：

```text
recoveryMode = "tower"
postFlipShutdownEnabled = TRUE
postFlipShutdownOrder = ["raptor1", "raptor3", "raptor2"]
postFlipShutdownDv = [33, 36]
```

- 翻转后先等待姿态进入竖直包线（`postFlipShutdownMaxAngle=5°`）；
- `raptor1` / `raptor3` 根据相对首次竖直时刻的垂直速度下降量关闭；
- `raptor2` 留到 touchdown cutoff。

塔架模式当前只改变发动机分级关机；机械臂捕获/塔架定位不在 `landing.ks` 内。

## 安装

1. 安装 KSP、kOS、FAR、kOS-Ferram、Waypoint Manager。
2. 在目标天体上创建名为 `pad3` 的 waypoint。
3. 将本仓库复制到 `Kerbal Space Program/Ships/Script/`，保持 `0:/` 相对结构。
4. 按飞船修改 `boot/ltslanding.ks`：
   - 发动机 Name Tag；
   - 襟翼 A/B/C/D tag；
   - 落点 waypoint；
   - `recoveryMode` 与 `postFlipShutdownEnabled`。
5. 修改脚本后执行 `REBOOT.`。

## 运行

### 完整流程

```kos
RUNPATH("0:/tools/tests/rcp.ks").
```

`RCP_MODE` 默认为 `lowalt`：

- 当前 AGL>25 km：自动先跑 `entry → highalt`；
- 到 25 km 后进入 `lowalt`；
- lowalt 到 1.1 km 后自动运行 `boot/ltslanding.ks`；
- landing 到 0.9 km 点火并完成翻转/末段。

可用模式：

| `RCP_MODE` | 行为 |
|---|---|
| `hold` | 固定 AoA/bank，检查姿态收敛 |
| `flight` | 只跑 entry 闭环（到 600 m 释放） |
| `highalt` | 跑 entry→highalt |
| `lowalt` | 默认；按高度自动补齐前面阶段，并自动接 landing |

关闭自动 landing：

```text
RCP_PARAMS["autoLanding"] = FALSE
```

### 单独测试 landing

Boot File Name 填：

```text
/boot/ltslanding.ks
```

### 应急释放

中断 RCP 后：

```kos
RUNPATH("0:/tools/tests/rcp_release.ks").
```

它会释放 steering、回中并恢复襟翼。

## 目录结构

仓库根目录对应 kOS 的 `0:/`，即 `Kerbal Space Program/Ships/Script/`。

```text
Ships/Script/
├─ boot/            # CPU/任务入口，当前 ltslanding.ks
├─ guidance/        # reentry / highalt / lowalt / landing
├─ predict/         # ship_state、far_aero、integrator 等
├─ tools/           # 测试入口与分析工具
├─ docs/            # 控制、参数、预测、结构、飞行记录
├─ lib/             # 旧公共库，当前主流程不依赖
├─ data/            # 标定数据，例如 SEP 发动机模式
├─ archive/         # 历史归档
├─ logs/            # 运行时生成，不入库
└─ kOS编程要点.md   # kOS 1.5.1 通用速查
```

## 关键默认值

```text
entryStartAGL        100000 m
transitionStartAGL    55000 m   # RCP 的 entry→highalt 交接高度
lowAltStartAGL        25000 m
lowAltExitAGL          1100 m
ignitionAGL             900 m

preIgnitionAoA           90°
flipSlewTime             3.0 s
flipDoneAngle            30°

lowAltAoaMin             60°
lowAltAoaMax             88°
latAlphaBiasMin         -15°
latAlphaBiasMax         +20°
latRangeTarget         -150 m

landingRefDecel           6.2
landingRefHT             70 m
landingRefVT             21.2 m/s
touchdownSpeed            1.0 m/s

recoveryMode              pad
postFlipShutdownEnabled   FALSE
```

参数详细说明见 [docs/PARAMS.md](docs/PARAMS.md)。

## 日志

运行日志追加写入：

```text
logs/rcp.log
logs/ship_landing.log
```

主要行：`RNT`（entry）、`HAT`（highalt）、`LAT`（lowalt）、`FLIP`（翻转）、`HOLD`（末段）。

- `FLIP`：`angle`、`ref`、`rate`、`hvel`；
- `HOLD`：`H`、`miss`、`V/S`、`ref`、`tilt`；
- 两类共有：`cmd`、`thr`、`rawT`、`lit`。

其中 `rawT` 是 raw throttle，可能为 0，不等于实际油门；`thr` 才是实际推力。`H` 是相对目标高度的高度，`V/S` 是实际垂直接近速度。

`tools/analysis/rcp_aoa.py` 可分析 AoA 跟踪：

```text
python tools/analysis/rcp_aoa.py logs/rcp.log --last --mode flight
```

## FAR 数据保护

FAR 在高空或船体 voxel 重建失败时可能返回 NaN。v53 起 [predict/far_aero.ks](predict/far_aero.ks) 会临时关闭 kOS safe mode 读取 FAR、检查 NaN/Infinity 后恢复，并用 `reason="FAR returned NaN/Infinity"` 返回 invalid state，避免：

```text
Tried to push NaN into the stack
```

如果 FAR 持续返回 NaN，通常需要重新载入飞船或重启 KSP，并用 `tools/tests/far_probe.ks` 检查 `CL`。

## 已知限制

- `main/` 为空，没有完整发射/回收顶层状态机。
- boostback、entry burn、回收后任务调度未实现。
- 塔架模式只实现分级关机，机械臂捕获与塔架定位未实现。
- 当前默认 `recoveryMode="pad"`；塔架需要显式修改 boot。
- 只在 1x 物理下验证；时间加速会跳过 PartModule 更新。
- FAR voxel 几何异常仍可能使气动数据无效；脚本只能保护不崩溃，不能修复 FAR 内部错误。
- `tools/tests/` 保留部分历史探针，当前主入口为 `rcp.ks`。

## 文档

| 文档 | 内容 |
|---|---|
| [docs/CONTROL.md](docs/CONTROL.md) | 控制架构、各阶段控制律、交接、应急 |
| [docs/PARAMS.md](docs/PARAMS.md) | 参数表与归属 |
| [docs/PREDICTION.md](docs/PREDICTION.md) | 预测接口、积分器、速度基准误差 |
| [docs/STRUCTURE.md](docs/STRUCTURE.md) | 目录与加载规则 |
| [docs/FLIGHTLOG.md](docs/FLIGHTLOG.md) | 飞行记录与历史版本 |
| [kOS编程要点.md](kOS编程要点.md) | kOS 1.5.1 通用速查 |

当前为 **v58**。完整历史见 [docs/FLIGHTLOG.md](docs/FLIGHTLOG.md)。
