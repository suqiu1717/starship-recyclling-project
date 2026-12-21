// entry 后衔接段（transition）。
//
// 设计：本文件只负责衔接段本身，不把过渡逻辑放进 reentry.ks。
// 执行顺序由调用方（测试入口或后续 main）安排：
//   entry 在速度/高度门限处留下已锁定控制 → transition 接管 → AGL<35 km 退出。
//
// 制导仍调用 reentry.ks 的 rnt_step；v74 起取消“名义 AoA 斜坡到 90°”：
// transition 直接沿用 entry 的 alphaMach/alphaDeg 调度和 alphaBias，让
// 射程/落点预测优先决定 AoA，不再强制近似 90°。bank 仍在过渡段内混合到 0。
//
// 名字前缀 gtr_ / GTR_，日志行用 TRN，避开 reentry 的 rnt_ 和 landing 的 lts_。

GLOBAL GTR_BUILD IS "".
SET GTR_BUILD TO "2026-12-21-h".

FUNCTION gtr_defaults {
    RETURN LEXICON(
        "transitionStartSpeed", 3000,
        "transitionStartAGL", 20000,
        "transitionExitAGL", 35000,
        "transitionGuidancePeriod", 3,
        // 过渡段独立 AoA 包线；不受 entry 的 lowMachAoaMin=40 保护约束。
        "transitionAoaMin", 0,
        "transitionAoaMax", 90,
        "transitionBank", 0,
        "transitionControlPeriod", 0.05,
        "transitionMaxControlFail", 5
    ).
}

FUNCTION gtr_param {
    PARAMETER params.
    PARAMETER defaults.
    PARAMETER key.

    IF params:HASKEY(key) { RETURN params[key]. }
    IF defaults:HASKEY(key) { RETURN defaults[key]. }
    RETURN 0.
}

// 把 targetContext 沿“当前飞船 → 目标”的大圆初始方位向目标外延伸 offsetM，
// 用于给 entry 一个比 pad 更远的交接瞄准点；不会修改原 targetContext。
// 目标高度/地面高度沿用原目标。
FUNCTION gtr_offset_target {
    PARAMETER targetContext.
    PARAMETER offsetM.

    IF NOT targetContext:HASKEY("geo") { RETURN targetContext. }
    IF offsetM <= 0 { RETURN targetContext. }

    LOCAL tGeo IS targetContext["geo"].
    LOCAL sGeo IS SHIP:GEOPOSITION.
    LOCAL lat1 IS sGeo:LAT.
    LOCAL lng1 IS sGeo:LNG.
    LOCAL lat2 IS tGeo:LAT.
    LOCAL lng2 IS tGeo:LNG.
    LOCAL bearing IS pr_int_bearing(lat1, lng1, lat2, lng2).
    LOCAL distance IS pr_int_geo_distance(lat1, lng1, lat2, lng2)
        + offsetM.
    LOCAL angular IS distance / SHIP:BODY:RADIUS * 180 / CONSTANT:PI.
    LOCAL latArg IS MAX(-1, MIN(1,
        SIN(lat1) * COS(angular)
        + COS(lat1) * SIN(angular) * COS(bearing)
    )).
    LOCAL latNew IS ARCSIN(latArg).
    LOCAL lngNew IS lng1 + ARCTAN2(
        SIN(bearing) * SIN(angular) * COS(lat1),
        COS(angular) - SIN(lat1) * SIN(latNew)
    ).
    UNTIL (lngNew >= -180) AND (lngNew <= 180) {
        IF lngNew > 180 { SET lngNew TO lngNew - 360. }
        IF lngNew < -180 { SET lngNew TO lngNew + 360. }
    }

    RETURN LEXICON(
        "ok", TRUE,
        "reason", "",
        "name", targetContext["name"] + "+aim",
        "geo", LATLNG(latNew, lngNew),
        "altitude", targetContext["altitude"],
        "groundAltitude", targetContext["groundAltitude"]
    ).
}

FUNCTION gtr_run {
    PARAMETER params.
    PARAMETER targetContext.

    WAIT UNTIL SHIP:UNPACKED.

    LOCAL defaults IS gtr_defaults().
    LOCAL settings IS rnt_settings(params).
    LOCAL startSpeed IS gtr_param(
        params, defaults, "transitionStartSpeed"
    ).
    LOCAL startAGL IS gtr_param(
        params, defaults, "transitionStartAGL"
    ).
    LOCAL exitAGL IS gtr_param(
        params, defaults, "transitionExitAGL"
    ).
    LOCAL guidancePeriod IS gtr_param(
        params, defaults, "transitionGuidancePeriod"
    ).
    LOCAL aoaMin IS gtr_param(params, defaults, "transitionAoaMin").
    LOCAL aoaMax IS gtr_param(params, defaults, "transitionAoaMax").
    LOCAL targetBank IS gtr_param(params, defaults, "transitionBank").

    LOCAL startState IS pr_ship_state(settings).
    LOCAL speedNow IS SHIP:VELOCITY:SURFACE:MAG.
    // 过渡必须先从 exitAGL 以上开始，否则退出条件已经在脚下，不是有效过渡。
    IF (speedNow >= startSpeed) OR (startState["agl"] <= startAGL)
        OR (startState["agl"] <= exitAGL) {
        rnt_log(
            params,
            "TRN refused: outside start gate AGL="
            + ROUND(startState["agl"], 1)
            + " speed=" + ROUND(speedNow, 1)
            + " exitAGL=" + exitAGL
        ).
        IF RNT_CTL_READY {
            LOCAL rel0 IS rnt_control_release().
        }
        RETURN LEXICON(
            "ok", FALSE,
            "reason", "outside transition start gate",
            "AGL", startState["agl"]
        ).
    }

    // entry 可以带着已锁定控制交接（handoverKeepControl），此时不重置
    // 控制/襟翼；只有独立启动时才自己 init。
    IF NOT RNT_CTL_READY {
        rnt_reset().
        LOCAL initResult IS rnt_control_init(params).
        IF NOT initResult["ok"] {
            RETURN LEXICON(
                "ok", FALSE, "reason", initResult["reason"], "AGL", 0
            ).
        }
        SET settings TO initResult["settings"].
    }

    // 控制环使用过渡段独立 AoA 包线；预测器调用时也临时覆盖 params。
    SET settings["aoaMin"] TO aoaMin.
    SET settings["aoaMax"] TO aoaMax.

    LOCAL far0 IS pr_far_state().
    LOCAL startAglNow IS startState["agl"].
    LOCAL startAoa IS rnt_alpha_schedule(settings, far0["mach"]).
    LOCAL result IS LEXICON(
        "aoaCmd", startAoa, "bankCmd", 0, "agl", startAglNow,
        "verticalSpeed", 0, "mach", far0["mach"], "aoa", -1,
        "bankActual", -1, "aoaBias", RNT_ALPHA_BIAS, "valid", FALSE,
        "reason", "no guidance yet", "predictSeconds", 0,
        "rangeError", 0, "handoverMiss", -1
    ).
    LOCAL nextGuid IS TIME:SECONDS.
    LOCAL nextCtl IS TIME:SECONDS.
    LOCAL nextStateCheck IS TIME:SECONDS.
    LOCAL releaseReason IS "".
    LOCAL controlFails IS 0.
    LOCAL guidanceCount IS 0.
    LOCAL progress IS 0.
    LOCAL rntDefaults IS rnt_defaults().
    LOCAL hadAoaMin IS params:HASKEY("aoaMin").
    LOCAL hadAoaMax IS params:HASKEY("aoaMax").
    LOCAL hadLowMin IS params:HASKEY("lowMachAoaMin").
    LOCAL hadVelFrame IS params:HASKEY("velocityErrorFrame").
    LOCAL oldAoaMin IS rntDefaults["aoaMin"].
    LOCAL oldAoaMax IS rntDefaults["aoaMax"].
    LOCAL oldLowMin IS rntDefaults["lowMachAoaMin"].
    LOCAL oldVelFrame IS rntDefaults["velocityErrorFrame"].
    IF hadAoaMin { SET oldAoaMin TO params["aoaMin"]. }
    IF hadAoaMax { SET oldAoaMax TO params["aoaMax"]. }
    IF hadLowMin { SET oldLowMin TO params["lowMachAoaMin"]. }
    IF hadVelFrame { SET oldVelFrame TO params["velocityErrorFrame"]. }

    rnt_log(
        params,
        "TRN start build=" + GTR_BUILD
        + " agl=" + ROUND(startAglNow, 1)
        + " speed=" + ROUND(speedNow, 1)
        + " startAoa=" + ROUND(startAoa, 1)
        + " aoaLim=" + aoaMin + ".." + aoaMax
        + " velFrame=1"
        + " bias=" + ROUND(RNT_ALPHA_BIAS, 1)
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
                SET releaseReason TO "transition-exit".
                BREAK.
            }
            SET nextStateCheck TO TIME:SECONDS + 0.5.
        }

        IF TIME:SECONDS >= nextGuid {
            LOCAL stateG IS pr_ship_state(settings).
            LOCAL span IS MAX(1, startAglNow - exitAGL).
            SET progress TO MAX(
                0, MIN(1, (startAglNow - stateG["agl"]) / span)
            ).
            SET progress TO progress * progress * (3 - 2 * progress).

            // 不再改写 alphaMach/alphaDeg，也不再把未来 ramp 塞进 p0：
            // 直接沿用 entry 的 Mach 调度 + alphaBias，让落点预测优先。
            // 但 AoA 包线/低 Mach 下限用过渡段独立的 0..90，不继承 entry 的
            // lowMachAoaMin=40；调用前后恢复调用方的参数。
            SET params["aoaMin"] TO aoaMin.
            SET params["aoaMax"] TO aoaMax.
            SET params["lowMachAoaMin"] TO aoaMin.
            SET params["velocityErrorFrame"] TO TRUE.
            SET result TO rnt_step(params, targetContext).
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
            IF hadVelFrame {
                SET params["velocityErrorFrame"] TO oldVelFrame.
            } ELSE {
                SET params["velocityErrorFrame"] TO rntDefaults["velocityErrorFrame"].
            }

            // bank 仍在过渡段内混合到 targetBank；当前 flight bank 关闭。
            LOCAL bankGuidance IS result["bankCmd"].
            SET result["bankCmd"] TO (1 - progress) * bankGuidance
                + progress * targetBank.
            SET result["targetBank"] TO result["bankCmd"].
            SET RNT_LAST_BANK_CMD TO result["bankCmd"].

            SET nextGuid TO TIME:SECONDS + guidancePeriod.
            SET nextCtl TO TIME:SECONDS.
            SET guidanceCount TO guidanceCount + 1.

            LOCAL hud IS "TRN t=" + ROUND(TIME:SECONDS, 1)
                + " AGL=" + ROUND(result["agl"], 1)
                + " M=" + ROUND(result["mach"], 2)
                + " p=" + ROUND(progress, 3)
                + " cmd=" + ROUND(result["aoaCmd"], 1)
                + "/" + ROUND(result["bankCmd"], 1)
                + " aoaF=" + ROUND(result["aoa"], 1)
                + " bankF=" + ROUND(result["bankActual"], 1)
                + " bias=" + ROUND(result["aoaBias"], 1)
                + " rangeErr=" + ROUND(result["rangeError"], 0)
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
        "progress", progress,
        "guidanceCount", guidanceCount,
        "release", rel
    ).
    LOCAL summaryLine IS "TRN done reason=" + releaseReason
        + " AGL=" + ROUND(result["agl"], 1)
        + " progress=" + ROUND(progress, 3)
        + " aoaCmd=" + ROUND(result["aoaCmd"], 1)
        + " bankCmd=" + ROUND(result["bankCmd"], 1)
        + " released=" + rel["released"]
        + " stuck=" + rel["stuck"]
        + " mismatch=" + rel["mismatch"]
        + " guid=" + guidanceCount.
    PRINT summaryLine.
    rnt_log(params, summaryLine).
    RETURN summary.
}
