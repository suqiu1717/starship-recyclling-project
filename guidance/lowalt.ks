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
GLOBAL LAT_ALPHA_BIAS IS 0.
GLOBAL LAT_YAW_BIAS IS 0.
SET LAT_BUILD TO "v52".

FUNCTION lat_defaults {
    RETURN LEXICON(
        "latStartAGL", 25000,
        "latExitAGL", 1100,
        "latGuidancePeriod", 3,
        // lowalt 入口 AoA 拉起/调节速率（度/秒）；v8 从5降到1。
        "lowAltAoaRate", 1,
        "lowAltAoaBase", 70,
        "lowAltAoaMin", 60,
        // v48：让低空末段有足够的最大 AoA 权限，把交接误差压到 -150 m。
        // v49：AoA=90 在5–6 km 附近会导致 bank 翻转；上限收到88°。
        "lowAltAoaMax", 88,
        "latBankMax", 20,
        "latCrossGain", -0.001,
        "latCrossDeadband", 1000,
        // v31：独立低空制导，横向改 yaw；AoA 参考使用 Flight16 姿态研究的
        // 高 AoA 曲线，范围误差由独立 alphaBias 修正。
        "latAlphaBiasRate", 1,
        // v48：v47 在 bias=+10 处饱和仍到 +17 m，需要更多高 AoA/阻力权限。
        "latAlphaBiasMax", 20,
        // v46：lowalt 交接距离过大时，需要更多低 AoA 射程权限。
        "latAlphaBiasMin", -15,
        "latRangeTol", 500,
        // v48：交接 landing 前目标 rangeErr=-150 m，带 ±50 m。
        // 正值会导致翻转起始姿态异常，因此保持负值。
        "latRangeTarget", -150,
        "latRangeBand", 50,
        "latRangeTargetAGL", 10000,
        // v35：25–20 km 的 AoA 指令速率按纵向误差缩放；误差<=rangeTol
        // 时用 lowAltAoaRate，误差越大越慢，最低到 latAoaRateMin。
        "latAoaRateMin", 0.2,
        "latYawMax", 90,
        "latYawRate", 2,
        // v45：目标方位差大时不要直接打满90°偏航；限制在安全偏航包线内并限速。
        "latYawErrorMax", 35,
        "latYawSlewRate", 5,
        "latYawSign", -1,
        "latYawCrossTol", 500,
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

// Flight16 纵向 AoA 参考（来自姿态研究：10.5 km 约81°、17 km约74°、
// 点火前约71°；25 km 段从较低 AoA 过渡）。KSP 模型需按实际气动再标定。
FUNCTION lat_ref_aoa {
    PARAMETER agl.

    LOCAL alts IS LIST(1100, 5000, 10500, 17000, 20000, 25000).
    LOCAL aoa IS LIST(71, 78, 81, 74, 65, 55).
    IF agl <= alts[0] { RETURN aoa[0]. }
    IF agl >= alts[alts:LENGTH - 1] {
        RETURN aoa[aoa:LENGTH - 1].
    }
    LOCAL i IS 0.
    UNTIL (i >= alts:LENGTH - 1) OR (agl <= alts[i + 1]) {
        SET i TO i + 1.
    }
    LOCAL span IS MAX(1, alts[i + 1] - alts[i]).
    LOCAL t IS (agl - alts[i]) / span.
    RETURN aoa[i] + (aoa[i + 1] - aoa[i]) * t.
}

// lowalt 独立一步：直接调用 predictor，用独立 LAT_ALPHA_BIAS 和
// LAT_YAW_BIAS；不调用 entry 的 rnt_step。
FUNCTION lat_step {
    PARAMETER settings.
    PARAMETER targetContext.
    PARAMETER aoaCmd.
    PARAMETER yawCmd.

    LOCAL tStart IS TIME:SECONDS.
    LOCAL far IS pr_far_state().
    LOCAL shipState IS pr_ship_state(settings).
    LOCAL p0 IS pr_int_predict(settings, targetContext, aoaCmd, 0).

    LOCAL valid IS p0["ok"].
    LOCAL reason IS p0["reason"].
    LOCAL rangeErr IS 0.
    LOCAL crossRange IS p0["crossRange"].
    LOCAL attitudeOk IS (far["aoa"] >= -10) AND (far["aoa"] <= 100).
    IF NOT attitudeOk {
        SET valid TO FALSE.
        SET reason TO "attitude out of range".
    }
    IF p0["ok"] AND attitudeOk {
        LOCAL vErr IS rnt_velocity_error(p0, targetContext).
        SET rangeErr TO vErr["rangeErr"].
        SET crossRange TO vErr["crossErr"].
    }

    RETURN LEXICON(
        "ok", TRUE,
        "source", "lowalt",
        "valid", valid,
        "reason", reason,
        "aoaCmd", aoaCmd,
        "bankCmd", 0,
        "targetBank", 0,
        "yawCmd", yawCmd,
        "aoaBias", LAT_ALPHA_BIAS,
        "agl", shipState["agl"],
        "verticalSpeed", shipState["verticalSpeed"],
        "mach", far["mach"],
        "aoa", far["aoa"],
        "bankActual", far["bank"],
        "rangeError", rangeErr,
        "crossRange", crossRange,
        "handoverMiss", p0["handoverMiss"],
        "predictSeconds", TIME:SECONDS - tStart,
        "predictions", 1
    ).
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
    LOCAL aoaBase IS lat_param(params, defaults, "lowAltAoaBase").
    LOCAL aoaMin IS lat_param(params, defaults, "lowAltAoaMin").
    LOCAL aoaMax IS lat_param(params, defaults, "lowAltAoaMax").
    LOCAL bankMax IS lat_param(params, defaults, "latBankMax").
    LOCAL crossGain IS lat_param(params, defaults, "latCrossGain").
    LOCAL crossDeadband IS lat_param(params, defaults, "latCrossDeadband").
    LOCAL alphaBiasRate IS lat_param(params, defaults, "latAlphaBiasRate").
    LOCAL alphaBiasMax IS lat_param(params, defaults, "latAlphaBiasMax").
    LOCAL alphaBiasMin IS lat_param(params, defaults, "latAlphaBiasMin").
    LOCAL rangeTol IS lat_param(params, defaults, "latRangeTol").
    LOCAL rangeTarget IS lat_param(params, defaults, "latRangeTarget").
    LOCAL rangeBand IS lat_param(params, defaults, "latRangeBand").
    LOCAL rangeTargetAGL IS lat_param(params, defaults, "latRangeTargetAGL").
    LOCAL aoaRateMin IS lat_param(params, defaults, "latAoaRateMin").
    LOCAL yawMax IS lat_param(params, defaults, "latYawMax").
    LOCAL yawRate IS lat_param(params, defaults, "latYawRate").
    LOCAL yawErrorMax IS lat_param(params, defaults, "latYawErrorMax").
    LOCAL yawSlewRate IS lat_param(params, defaults, "latYawSlewRate").
    LOCAL yawSign IS lat_param(params, defaults, "latYawSign").
    LOCAL yawCrossTol IS lat_param(params, defaults, "latYawCrossTol").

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
    SET LAT_ALPHA_BIAS TO 0.
    SET LAT_YAW_BIAS TO 0.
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
    LOCAL startAoa IS lat_ref_aoa(startAglNow).
    LOCAL result IS LEXICON(
        "aoaCmd", aoaBase, "bankCmd", 0, "yawCmd", 0,
        "agl", startAglNow,
        "verticalSpeed", 0, "mach", far0["mach"], "aoa", -1,
        "bankActual", -1, "aoaBias", LAT_ALPHA_BIAS, "valid", FALSE,
        "reason", "no guidance yet", "predictSeconds", 0,
        "rangeError", 0, "crossRange", 0, "handoverMiss", -1
    ).
    LOCAL nextGuid IS TIME:SECONDS.
    LOCAL lastYawTime IS TIME:SECONDS.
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
        + " yawMax=" + yawMax
        + " yawRate=" + yawRate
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
            LOCAL stateG IS pr_ship_state(settings).
            LOCAL aoaRefNow IS lat_ref_aoa(stateG["agl"]).
            LOCAL aoaCmdNow IS MAX(
                aoaMin, MIN(aoaMax, aoaRefNow + LAT_ALPHA_BIAS)
            ).
            SET result TO lat_step(
                settings, targetContext, aoaCmdNow, LAT_YAW_BIAS
            ).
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
            IF result["valid"] {
                LOCAL rangeTargetNow IS 0.
                IF result["agl"] <= rangeTargetAGL {
                    SET rangeTargetNow TO rangeTarget.
                }
                LOCAL rangeShifted IS result["rangeError"]
                    - rangeTargetNow.
                IF rangeShifted > rangeBand {
                    SET LAT_ALPHA_BIAS TO MIN(
                        alphaBiasMax, LAT_ALPHA_BIAS + alphaBiasRate
                    ).
                } ELSE IF rangeShifted < 0 - rangeBand {
                    SET LAT_ALPHA_BIAS TO MAX(
                        alphaBiasMin, LAT_ALPHA_BIAS - alphaBiasRate
                    ).
                }
            }
            // v33：低空段航向直接朝目标点；不再用 crossRange 增量 yaw。
            LOCAL curGeoNow IS SHIP:GEOPOSITION.
            LOCAL targetGeoNow IS targetContext["geo"].
            LOCAL headingNow IS rnt_heading_of(SHIP:VELOCITY:SURFACE).
            LOCAL targetBearingNow IS pr_int_bearing(
                curGeoNow:LAT, curGeoNow:LNG,
                targetGeoNow:LAT, targetGeoNow:LNG
            ).
            LOCAL yawErrorNow IS rnt_wrap180(
                targetBearingNow - headingNow
            ).
            LOCAL yawTargetNow IS MAX(
                0 - yawErrorMax,
                MIN(yawErrorMax, yawErrorNow)
            ).
            SET yawTargetNow TO MAX(
                0 - yawMax, MIN(yawMax, yawTargetNow)
            ).
            LOCAL dtYaw IS MAX(0.5, TIME:SECONDS - lastYawTime).
            SET lastYawTime TO TIME:SECONDS.
            IF guidanceCount = 0 {
                // 首次接管直接用限幅后的目标方位，避免从0阶跃到highalt
                // 已经建立的偏航附近或反向。
                SET LAT_YAW_BIAS TO yawTargetNow.
            } ELSE {
                LOCAL yawMaxDelta IS yawSlewRate * dtYaw.
                LOCAL yawBiasDelta IS yawTargetNow - LAT_YAW_BIAS.
                SET yawBiasDelta TO MAX(
                    0 - yawMaxDelta, MIN(yawMaxDelta, yawBiasDelta)
                ).
                SET LAT_YAW_BIAS TO MAX(
                    0 - yawMax, MIN(yawMax, LAT_YAW_BIAS + yawBiasDelta)
                ).
            }
            // v35：25–20 km 按纵向误差动态降低 AoA 指令速率。
            LOCAL aoaRateUsed IS aoaRate.
            IF (result["agl"] >= 20000) AND (result["agl"] <= 25000) {
                LOCAL errAbs IS ABS(result["rangeError"]).
                IF errAbs > rangeTol {
                    SET aoaRateUsed TO MAX(
                        aoaRateMin, aoaRate * rangeTol / errAbs
                    ).
                }
            }
            SET settings["cmdAoaRate"] TO aoaRateUsed.
            SET result["bankCmd"] TO 0.
            SET result["targetBank"] TO 0.
            SET RNT_LAST_BANK_CMD TO 0.
            SET result["yawCmd"] TO LAT_YAW_BIAS.
            SET result["aoaCmd"] TO MAX(
                aoaMin, MIN(aoaMax, aoaRefNow + LAT_ALPHA_BIAS)
            ).
            SET result["aoaBias"] TO LAT_ALPHA_BIAS.

            SET nextGuid TO TIME:SECONDS + guidancePeriod.
            SET nextCtl TO TIME:SECONDS.
            SET guidanceCount TO guidanceCount + 1.

            LOCAL hud IS "LAT t=" + ROUND(TIME:SECONDS, 1)
                + " AGL=" + ROUND(result["agl"], 1)
                + " M=" + ROUND(result["mach"], 2)
                + " cmd=" + ROUND(result["aoaCmd"], 1)
                + "/" + ROUND(result["bankCmd"], 1)
                + " yaw=" + ROUND(result["yawCmd"], 1)
                + " hdg=" + ROUND(headingNow, 1)
                + " tgt=" + ROUND(targetBearingNow, 1)
                + " aoaF=" + ROUND(result["aoa"], 1)
                + " rate=" + ROUND(aoaRateUsed, 2)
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
        "finalYaw", result["yawCmd"],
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
