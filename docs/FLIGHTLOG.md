# 飞行/台架记录

每次台架或飞行测试追加一行；原始日志放 `0:/logs/`，这里只写结论。没有 git 时，
这份记录就是参数变化的可追溯历史。

## 记录表

| 日期 | 载具 / profile | 阶段 | 目标 | 结果 | 日志 | 备注 |
|---|---|---|---|---|---|---|
| 2026-11-25 | SEP Super Heavy / 待定 | 台架：SEP 模式探针 | 标定四模式 | 已测得模式顺序与推力 | `logs/sep_probe.log` | 初始 Outer Twenty；见 `data/engines/sep_modes.ks` |
| 2026-11-29 | 地面活动飞船 | 台架：kOS-Ferram addon 注册 | 确认 `ADDONS:FAR` 可用 | `HASADDON(FAR)=True`、`AVAILABLE=True`；地面 CL/CD=0 属预期 | `logs/far_probe.log` | 外部 addon 注册成功；`AEROFORCEAT` 需速度三分量非零 |
| 2026-11-29 | starshipentrytest / RSS Earth | 再入 flight v20（135 km 起） | pad3 | 姿态翻滚：AoA 0→−82→+40，bank ±180；`control failed: no aoa data`；AGL 125.9 km 释放 | `logs/reentry_control_probe.log` | 135 km 空气极稀薄，襟翼无权限；轮子输出错乘 `pitchSign*wingPitchSign`、pitch Kd 用了加号、襟翼漏乘 `wingPitchSign`；v7 修复 |
| 2026-11-29 | starshipentrytest / RSS Earth | 再入 flight v21（138 km 起） | pad3 | AoA 成功抬到 78°，但过冲越过 90°（几何 102°），随后 heading 误差跳到 171°、yaw 满舵，AoA 掉到 −9°；AGL 122.9 km 释放 | `logs/reentry_control_probe.log` | FAR AOA 过 90° 折回是主因；pitch Kd 0.04、过 90° 用几何 AoA、>80° 关 heading 环；v8 修复 |
| 2026-11-29 | starshipentrytest / RSS Earth | 再入 flight v22（115 km 起） | pad3 | AoA 0→75°，随后 `aoaSigned` 在 90° 附近从 +116° 跳到 −116°（`aoaU` 尚未打印），控制误判继续抬头；同时 `bankLiftMin=0.01` 在 105 km 就触发，bank/滚转满舵，`wR` ±60°/s；AGL 101.3 km 释放 | `logs/reentry_control_probe.log` | 改用 0–180° 无符号 `aoaU` 过 90°；`bankLiftMin` 0.2；v9 修复 |
| 2026-11-29 | starshipentrytest / RSS Earth | 70–75 km 隔离 sign 测试（v23） | 定 pitch 执行器符号 | pitch 襟翼 +cmd→aoa 24.4/−cmd→35.9；pitch 轮子 +cmd→62.6/−cmd→96.4：两组正指令都让 AoA 减小；rate 口径 plantSign 均为 +1 | `logs/reentry_control_probe.log` | 闭环 p>0 时两组都应取负输入：`pitchSign=-1, wingPitchSign=-1`；pitch D 改 `+Kd*rateP`；v10 修复 |
| 2026-11-29 | starshipentrytest / RSS Earth | 控制架构切换（reentry build `2026-11-29-s`） | 废弃四翼混控，直接 SHIP:CONTROL + 三通道 PIDLOOP | 待飞 rcp/v26：先 sign 标定直接 plant 符号，再 hold 调 PID | `logs/rcp.log` | 原生襟翼自动 deploy/ignore 恢复（deploy 不可见时手动展开）；PIDLOOP Kp/Ki/Kd + 输出限幅/重建；旧 `wing*` 停用 |
| 2026-12-01 | starshipentrytest / RSS Earth | 控制架构切换（reentry build `2026-12-01-b`） | 废弃直接 SHIP:CONTROL + PID，改用 LOCK STEERING | 待飞 rcp/v50：先 hold A/B 验证 roll 锁 0 和 bank 方向，再 flight | `logs/rcp.log` | predictor targetAoA/bank → Euler pitch/roll/heading；AoA<80° roll/yaw 锁 0；`steerBankSign` 标定 bank 方向；PID 版归档 `archive/pid_control_2026-12-01/` |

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
logs/rcp.log                  # 再入控制探针（rcp.ks，追加）
logs/flight_<profile>_<yyyymmdd_hhmm>.log
logs/telemetry_<profile>_<yyyymmdd_hhmm>.csv
```

- 飞行日志开头写一行：profile、craft、KSP 版本、kOS 版本、日期。
- 日志只追加；需要清理时在 kOS 终端 `DELETE "logs/xxx.log" FROM 0.`。
- 长测尽量把遥测写成 CSV（列固定），宿主机分析放 `tools/analysis/`。
