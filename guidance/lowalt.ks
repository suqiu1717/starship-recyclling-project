// 低空段制导（lowalt）。
//
// 定位：transition（35 km 退出）之后、landing（600 m 预点火）之前的独立阶段。
//   transition 35 km release → lowalt init → AGL<600 m release → 后续 landing
//
// 控制策略（2026-12-21 第一版）：
//   - 以 AoA=90°为基线；允许 85..90° 小范围俯仰/AoA 调节；
//   - 预测落点的 rangeErr 由 alphaBias 修正（俯仰/AoA 通道）；
//   - crossRange 由 roll/bank 修正（bank 通道）；
//   - 独立 rnt_control_init/release，不依赖 transition 的控制会话；
//   - 本版只测 35 km→600 m，不调用 landing。
//
// 名字前缀 lat_ / LAT_，避开 rnt_/lts_/gtr_。

GLOBAL LAT_BUILD IS "".
SET LAT_BUILD TO "v19".

FUNCTION lat_defaults {
    RETURN LEXICON(
        "latStartAGL", 25000,
        "latExitAGL", 600,
        "latGuidancePeriod", 3,
        // lowalt 入口 AoA 拉起/调节速率（度/秒）；v8 从5降到1。
        "lowAltAoaRate", 1,
        "latAoaBase", 90,
        "latAoaMin", 85,
        "latAoaMax", 90,
        "latBankMax", 20,
        "latCrossGain", -0.001,
        "latCrossDeadband", 1000,
        "latControlPeriod", 0.05
    ).
}

FUNCTION lat_param {
    PARAMETER params.
    PARAMETER defaults.
    PARAMETER key.

    IF params:HASKEY(key) { RETURN params[key]. }
    IF defaults:HASKEY(key) { RETURN defaults[key]. }
    RETURN 0.
}

FUNCTION lat_run {
    PARAMETER params.
    PARAMETER targetContext.

    WAIT UNTIL SHIP:UNPACKED.

    LOCAL defaults IS lat_defaults().
    LOCAL settings0 IS rnt_settings(params).
    LOCAL startAGL IS lat_param(params, defaults, "latStartAGL").
    LOCAL exitAGL IS lat_param(params, defaults, "latExitAGL").
    LOCAL guidancePeriod IS lat_param(params, defaults, "latGuidancePeriod").
    LOCAL aoaRate IS lat_param(params, defaults, "lowAltAoaRate").
    LOCAL aoaBase IS lat_param(params, defaults, "latAoaBase").
    LOCAL aoaMin IS lat_param(params, defaults, "latAoaMin").
    LOCAL aoaMax IS lat_param(params, defaults, "latAoaMax").
    LOCAL bankMax IS lat_param(params, defaults, "latBankMax").
    LOCAL crossGain IS lat_param(params, defaults, "latCrossGain").
    LOCAL crossDeadband IS lat_param(params, defaults, "latCrossDeadband").

    // 只在 35 km 以下启动；高于35 km只等待，不初始化控制。
    IF startAGL > 0 {
        LOCAL waitStart IS pr_ship_state(settings0).
        IF waitStart["agl"] > startAGL {
            rnt_log(
                params,
                "LAT waiting for AGL<=" + startAGL
                + " current=" + ROUND(waitStart["agl"], 1)
            ).
        }
        WAIT UNTIL pr_ship_state(settings0)["agl"] <= startAGL.
    }
    LOCAL startState IS pr_ship_state(settings0).
    IF startState["agl"] <= exitAGL {
        RETURN LEXICON(
            "ok", FALSE, "reason", "already below lowalt exit AGL",
            "AGL", startState["agl"]
        ).
    }

    // 独立控制会话：lowalt 自己 init，退出时 release。
    // 若 transition 保留了控制会话，lowalt 直接复用，避免
    // release→rnt_control_init 的控制空隙；否则才独立 init。
    rnt_reset().
    LOCAL settings IS rnt_settings(params).
    IF RNT_CTL_READY {
        rnt_log(params, "LAT reuse transition control; no init").
    } ELSE {
        LOCAL initResult IS rnt_control_init(params).
        IF NOT initResult["ok"] {
            RETURN LEXICON(
                "ok", FALSE, "reason", initResult["reason"],
                "AGL", startState["agl"]
            ).
        }
        SET settings TO initResult["settings"].
    }

    // 控制端使用低空段独立 AoA/ bank 包线；其余控制增益沿用 params。
    SET settings["aoaMin"] TO aoaMin.
    SET settings["aoaMax"] TO aoaMax.
    SET settings["bankMin"] TO 0.
    SET settings["bankMax"] TO bankMax.
    SET settings["cmdAoaRate"] TO aoaRate.
    SET settings["steerBankAoaMin"] TO MIN(80, aoaMin).

    LOCAL far0 IS pr_far_state().
    LOCAL startAglNow IS startState["agl"].
    LOCAL startAoa IS rnt_alpha_schedule(settings, far0["mach"]).
    LOCAL result IS LEXICON(
        "aoaCmd", aoaBase, "bankCmd", 0, "agl", startAglNow,
        "verticalSpeed", 0, "mach", far0["mach"], "aoa", -1,
        "bankActual", -1, "aoaBias", RNT_ALPHA_BIAS, "valid", FALSE,
        "reason", "no guidance yet", "predictSeconds", 0,
        "rangeError", 0, "crossRange", 0, "handoverMiss", -1
    ).
    LOCAL nextGuid IS TIME:SECONDS.
    LOCAL nextCtl IS TIME:SECONDS.
    LOCAL nextStateCheck IS TIME:SECONDS.
    LOCAL releaseReason IS "".
    LOCAL controlFails IS 0.
    LOCAL guidanceCount IS 0.

    // 预测器调用时覆盖的 params（调用后恢复）。
    LOCAL rntDefaults IS rnt_defaults().
    LOCAL hadAlphaMach IS params:HASKEY("alphaMach").
    LOCAL hadAlphaDeg IS params:HASKEY("alphaDeg").
    LOCAL hadAoaMin IS params:HASKEY("aoaMin").
    LOCAL hadAoaMax IS params:HASKEY("aoaMax").
    LOCAL hadLowMin IS params:HASKEY("lowMachAoaMin").
    LOCAL hadBankMin IS params:HASKEY("bankMin").
    LOCAL hadBankMax IS params:HASKEY("bankMax").
    LOCAL hadCrossGain IS params:HASKEY("crossBankGain").
    LOCAL hadVelFrame IS params:HASKEY("velocityErrorFrame").
    LOCAL oldAlphaMach IS rntDefaults["alphaMach"].
    LOCAL oldAlphaDeg IS rntDefaults["alphaDeg"].
    LOCAL oldAoaMin IS rntDefaults["aoaMin"].
    LOCAL oldAoaMax IS rntDefaults["aoaMax"].
    LOCAL oldLowMin IS rntDefaults["lowMachAoaMin"].
    LOCAL oldBankMin IS rntDefaults["bankMin"].
    LOCAL oldBankMax IS rntDefaults["bankMax"].
    LOCAL oldCrossGain IS rntDefaults["crossBankGain"].
    LOCAL oldVelFrame IS rntDefaults["velocityErrorFrame"].
    IF hadAlphaMach { SET oldAlphaMach TO params["alphaMach"]. }
    IF hadAlphaDeg { SET oldAlphaDeg TO params["alphaDeg"]. }
    IF hadAoaMin { SET oldAoaMin TO params["aoaMin"]. }
    IF hadAoaMax { SET oldAoaMax TO params["aoaMax"]. }
    IF hadLowMin { SET oldLowMin TO params["lowMachAoaMin"]. }
    IF hadBankMin { SET oldBankMin TO params["bankMin"]. }
    IF hadBankMax { SET oldBankMax TO params["bankMax"]. }
    IF hadCrossGain { SET oldCrossGain TO params["crossBankGain"]. }
    IF hadVelFrame { SET oldVelFrame TO params["velocityErrorFrame"]. }

    rnt_log(
        params,
        "LAT start build=" + LAT_BUILD
        + " agl=" + ROUND(startAglNow, 1)
        + " startAoa=" + ROUND(startAoa, 1)
        + " aoaBand=" + aoaMin + ".." + aoaMax
        + " aoaRate=" + aoaRate
        + " velFrame=1"
        + " bankMax=" + bankMax
        + " crossGain=" + crossGain
        + " exitAGL=" + exitAGL
        + " period=" + guidancePeriod
        + " armed=" + rnt_bool(RNT_CTL_READY)
    ).

    UNTIL FALSE {
        IF (SHIP:STATUS = "LANDED") OR (SHIP:STATUS = "SPLASHED") {
            SET releaseReason TO "landed".
            BREAK.
        }

        IF TIME:SECONDS >= nextStateCheck {
            LOCAL stateNow IS pr_ship_state(settings).
            IF stateNow["agl"] < exitAGL {
                SET result["agl"] TO stateNow["agl"].
                SET result["verticalSpeed"] TO stateNow["verticalSpeed"].
                SET releaseReason TO "lowalt-exit".
                BREAK.
            }
            SET nextStateCheck TO TIME:SECONDS + 0.5.
        }

        IF TIME:SECONDS >= nextGuid {
            // 预测/制导使用 AoA=90 基线 + 独立 85..90 包线；
            // 关闭 bank 射程控制（bankMax=0），bank 只留给本段的横向通道。
            SET params["alphaMach"] TO LIST(0, 90).
            SET params["alphaDeg"] TO LIST(aoaBase, aoaBase).
            SET params["aoaMin"] TO aoaMin.
            SET params["aoaMax"] TO aoaMax.
            SET params["lowMachAoaMin"] TO aoaMin.
            SET params["bankMin"] TO 0.
            SET params["bankMax"] TO 0.
            SET params["crossBankGain"] TO crossGain.
            SET params["velocityErrorFrame"] TO TRUE.
            SET result TO rnt_step(params, targetContext).
            IF hadAlphaMach {
                SET params["alphaMach"] TO oldAlphaMach.
            } ELSE {
                SET params["alphaMach"] TO rntDefaults["alphaMach"].
            }
            IF hadAlphaDeg {
                SET params["alphaDeg"] TO oldAlphaDeg.
            } ELSE {
                SET params["alphaDeg"] TO rntDefaults["alphaDeg"].
            }
            IF hadAoaMin {
                SET params["aoaMin"] TO oldAoaMin.
            } ELSE {
                SET params["aoaMin"] TO rntDefaults["aoaMin"].
            }
            IF hadAoaMax {
                SET params["aoaMax"] TO oldAoaMax.
            } ELSE {
                SET params["aoaMax"] TO rntDefaults["aoaMax"].
            }
            IF hadLowMin {
                SET params["lowMachAoaMin"] TO oldLowMin.
            } ELSE {
                SET params["lowMachAoaMin"] TO rntDefaults["lowMachAoaMin"].
            }
            IF hadBankMin {
                SET params["bankMin"] TO oldBankMin.
            } ELSE {
                SET params["bankMin"] TO rntDefaults["bankMin"].
            }
            IF hadBankMax {
                SET params["bankMax"] TO oldBankMax.
            } ELSE {
                SET params["bankMax"] TO rntDefaults["bankMax"].
            }
            IF hadCrossGain {
                SET params["crossBankGain"] TO oldCrossGain.
            } ELSE {
                SET params["crossBankGain"] TO rntDefaults["crossBankGain"].
            }
            IF hadVelFrame {
                SET params["velocityErrorFrame"] TO oldVelFrame.
            } ELSE {
                SET params["velocityErrorFrame"] TO rntDefaults["velocityErrorFrame"].
            }

            // 横向 roll：直接用 crossRange -> bank，避免继承 entry 的
            // lateralDeadband（5000 m）把低空段较窄死区吃掉。正横偏用负 bank，
            // 限制在 lowalt 独立 bank 包线内。
            LOCAL bankCmdNow IS 0.
            IF ABS(result["crossRange"]) > crossDeadband {
                SET bankCmdNow TO MAX(
                    0 - bankMax, MIN(bankMax, crossGain * result["crossRange"])
                ).
            }
            SET result["bankCmd"] TO bankCmdNow.
            SET result["targetBank"] TO bankCmdNow.
            SET RNT_LAST_BANK_CMD TO bankCmdNow.

            SET nextGuid TO TIME:SECONDS + guidancePeriod.
            SET nextCtl TO TIME:SECONDS.
            SET guidanceCount TO guidanceCount + 1.

            LOCAL hud IS "LAT t=" + ROUND(TIME:SECONDS, 1)
                + " AGL=" + ROUND(result["agl"], 1)
                + " M=" + ROUND(result["mach"], 2)
                + " cmd=" + ROUND(result["aoaCmd"], 1)
                + "/" + ROUND(result["bankCmd"], 1)
                + " aoaF=" + ROUND(result["aoa"], 1)
                + " bankF=" + ROUND(result["bankActual"], 1)
                + " bias=" + ROUND(result["aoaBias"], 1)
                + " rangeErr=" + ROUND(result["rangeError"], 0)
                + " cross=" + ROUND(result["crossRange"], 0)
                + " valid=" + rnt_bool(result["valid"])
                + " reason='" + result["reason"] + "'".
            PRINT hud.
            rnt_log(params, hud).
        }

        IF TIME:SECONDS >= nextCtl {
            LOCAL ctlResult IS rnt_control_step(settings, result).
            IF ctlResult["ok"] {
                SET controlFails TO 0.
            } ELSE {
                SET controlFails TO controlFails + 1.
                IF controlFails >= settings["maxControlFail"] {
                    SET releaseReason TO "control failed: "
                        + ctlResult["reason"].
                    BREAK.
                }
            }
            SET nextCtl TO TIME:SECONDS + settings["controlPeriod"].
        }
        WAIT 0.
    }

    LOCAL rel IS rnt_control_release().
    LOCAL summary IS LEXICON(
        "ok", rel["ok"],
        "reason", releaseReason,
        "AGL", result["agl"],
        "finalAoa", result["aoaCmd"],
        "finalBank", result["bankCmd"],
        "guidanceCount", guidanceCount,
        "release", rel
    ).
    LOCAL summaryLine IS "LAT done reason=" + releaseReason
        + " AGL=" + ROUND(result["agl"], 1)
        + " aoaCmd=" + ROUND(result["aoaCmd"], 1)
        + " bankCmd=" + ROUND(result["bankCmd"], 1)
        + " cross=" + ROUND(result["crossRange"], 0)
        + " released=" + rel["released"]
        + " stuck=" + rel["stuck"]
        + " mismatch=" + rel["mismatch"]
        + " guid=" + guidanceCount.
    PRINT summaryLine.
    rnt_log(params, summaryLine).
    RETURN summary.
}
