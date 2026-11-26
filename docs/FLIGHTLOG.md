# 飞行/台架记录

每次台架或飞行测试追加一行；原始日志放 `0:/logs/`，这里只写结论。没有 git 时，
这份记录就是参数变化的可追溯历史。

## 记录表

| 日期 | 载具 / profile | 阶段 | 目标 | 结果 | 日志 | 备注 |
|---|---|---|---|---|---|---|
| 2026-11-25 | SEP Super Heavy / 待定 | 台架：SEP 模式探针 | 标定四模式 | 已测得模式顺序与推力 | `logs/sep_probe.log` | 初始 Outer Twenty；见 `data/engines/sep_modes.ks` |

## 必记数据

- 分离时：质量、高度、速度、剩余燃料、发动机模式。
- boostback：点火高度/速度、关机误差、预测落点误差、剩余燃料。
- entry：点火高度/速度、关机垂直速度、预测落点误差。
- aero descent：预测落点 vs 实际、倾角/AOA、最大动压。
- terminal：点火高度/速度、触地/捕获速度、横向误差、发动机模式。
- 每次改动：改了哪个参数/文件、为什么、结果是否改善。

## 日志命名

```text
logs/sep_probe.log            # 模式探针（追加）
logs/flight_<profile>_<yyyymmdd_hhmm>.log
logs/telemetry_<profile>_<yyyymmdd_hhmm>.csv
```

- 飞行日志开头写一行：profile、craft、KSP 版本、kOS 版本、日期。
- 日志只追加；需要清理时在 kOS 终端 `DELETE "logs/xxx.log" FROM 0.`。
- 长测尽量把遥测写成 CSV（列固定），宿主机分析放 `tools/analysis/`。
