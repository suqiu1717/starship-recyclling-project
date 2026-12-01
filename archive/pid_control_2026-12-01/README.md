# PID / 直接 SHIP:CONTROL 控制版本（暂缓开发）

归档日期：2026-12-01。当前主线改用 `LOCK STEERING`，本目录保留
`SHIP:CONTROL` + PIDLOOP 方案的最后一版，便于以后恢复。

- `reentry_pid.ks`：build `2026-11-30-e`（含 bodyBank 诊断、AoS yaw、roll 识别辅助）
- `rcp_pid.ks`：build `v43-2026-11-30`（bench/sign/roll/hold/flight 探针）
- `CONTROL_pid.md`、`PARAMS_pid.md`：对应文档

状态：pitch/yaw 基本可控；roll plant 符号随 bank 翻转，roll 级联未完成。

恢复方法：把 `reentry_pid.ks` 复制回 `guidance/reentry.ks`、`rcp_pid.ks` 复制回
`tools/tests/rcp.ks` 后再 REBOOT。不要直接运行本目录的探针——它们
`RUNONCEPATH` 的是 `0:/guidance/reentry.ks`（当前已是 LOCK STEERING 版）。
