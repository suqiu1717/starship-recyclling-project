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
| 预测 | `predictPeriod`、`maxAge`、`aeroTable` | 预测周期/有效性/数据源 |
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

## 变更记录

| 日期 | 变更 | 原因 |
|---|---|---|
| 2026-11-25 | 初版：参数归 boot，data 只放测量值 | 目录分类规划 |
