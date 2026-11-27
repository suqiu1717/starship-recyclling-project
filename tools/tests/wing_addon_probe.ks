// 翼面控制探针：在发射台/跑道上停放的飞船上运行。
//
// 前置：GameData/SEPFlapControl 已安装（Plugins/SEPFlapControl.dll +
// SEPFlapControl.cfg），四个襟翼上都应出现 SEPFlapTarget 模块。
// 运行：RUNPATH("0:/tools/tests/wing_addon_probe.ks").
//
// 会实际驱动四个翼面（依次到 40/50/60 度），结束时恢复原状态。
// 日志追加到 0:/logs/wing_probe.log。
//
// 判定：init ok=True；每个目标角回读在 ±2 度内（作动速度 50 度/秒，
// WAIT 2 足够走完 30 度）。

RUNONCEPATH("0:/lib/ctl_wing.ks").

GLOBAL WING_PROBE_PATH IS "0:/logs/wing_probe.log".

FUNCTION wing_probe_log {
    PARAMETER text.

    LOG text TO WING_PROBE_PATH.
    PRINT text.
}

CLEARSCREEN.
wing_probe_log("=== wing probe ===").

LOCAL params IS ctl_wing_defaults().
LOCAL wing IS ctl_wing_init(params).
wing_probe_log("init ok=" + wing["ok"] + " reason=" + wing["reason"]).

IF wing["ok"] {
    LOCAL enableField IS params["wingEnableField"].
    LOCAL angleField IS params["wingAngleField"].
    LOCAL actualField IS params["wingActualField"].

    // 1) 逐面直接写目标角，检查回读。
    FOR entry IN wing["entries"] {
        LOCAL module IS entry["module"].
        module:SETFIELD(enableField, TRUE).

        FOR goalAngle IN LIST(40, 50, 60) {
            module:SETFIELD(angleField, goalAngle).
            WAIT 2.
            LOCAL actual IS module:GETFIELD(actualField).
            LOCAL pass IS ABS(actual - goalAngle) <= 2.
            wing_probe_log(
                "tag=" + entry["tag"]
                + " target=" + goalAngle
                + " actual=" + ROUND(actual, 1)
                + " => " + pass
            ).
        }
    }

    // 2) 走一次完整混控：纯俯仰 0.5，检查四路输出角。
    LOCAL cmd IS ctl_wing_command(params, wing, 0.5, 0, 0).
    wing_probe_log(
        "command pitch=0.5 ok=" + cmd["ok"]
        + " reason=" + cmd["reason"]
        + " angles=" + cmd["angles"]
    ).
    WAIT 2.
    wing_probe_log("readback=" + ctl_wing_readback(params, wing)).

    // 3) 释放，恢复原状态。
    LOCAL released IS ctl_wing_release(params, wing).
    wing_probe_log("released=" + released).
}

wing_probe_log("=== probe done ===").
