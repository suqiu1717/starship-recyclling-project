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
SET GTR_BUILD TO "v10".

FUNCTION gtr_defaults {
    RETURN LEXICON(
        "transitionStartSpeed", 3700,
        "transitionStartAGL", 20000,
        "transitionExitAGL", 35000,
        "transitionGuidancePeriod", 3,
        // 过渡段独立 AoA 包线；不受 entry 的 lowMachAoaMin=40 保护约束。
        "transitionAoaMin", 0,
        "transitionAoaMax", 90,
        // 过渡段独立纵向修正（alphaBias）：进入时从 initial 重新起算，
        // 由 velocity 基准 rangeError 驱动，不再继承 entry 的饱和 bias。
        "transitionRangeSign", -1,
        "transitionRangeRate", 2,
        "transitionRangeMax", 19,
        "transitionRangeMin", -10,
        "transitionRangeInitial", 0,
        // 偏航横向修正：用侧滑/偏航修正 crossRange。
        // yawSign=-1 表示 crossRange>0（落点在速度右侧）时向左偏航。
        // transition 禁用 roll/bank 输出，横向只由 yaw 负责。
        "transitionYawMax", 35,
        "transitionYawRate", 4,
        "transitionYawSign", -1,
        "transitionYawInitial", 0,
        "transitionYawCrossTol", 500,
        // A/B：重新启用 roll，并用 FAR bankF 闭环产生 rollTrim 尝试把实际 bank 拉回0。
        "transitionDisableRoll", FALSE,
        "transitionRollGain", 0.5,
        "transitionRollMax", 20,
        "transitionRollSign", -1,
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
    LOCAL rangeSign IS gtr_param(params, defaults, "transitionRangeSign").
    LOCAL rangeRate IS gtr_param(params, defaults, "transitionRangeRate").
    LOCAL rangeMax IS gtr_param(params, defaults, "transitionRangeMax").
    LOCAL rangeMin IS gtr_param(params, defaults, "transitionRangeMin").
    LOCAL rangeInitial IS gtr_param(
        params, defaults, "transitionRangeInitial"
    ).
    LOCAL yawMax IS gtr_param(params, defaults, "transitionYawMax").
    LOCAL yawRate IS gtr_param(params, defaults, "transitionYawRate").
    LOCAL yawSign IS gtr_param(params, defaults, "transitionYawSign").
    LOCAL yawInitial IS gtr_param(params, defaults, "transitionYawInitial").
    LOCAL yawCrossTol IS gtr_param(
        params, defaults, "transitionYawCrossTol"
    ).
    LOCAL disableRoll IS gtr_param(
        params, defaults, "transitionDisableRoll"
    ).
    LOCAL rollGain IS gtr_param(params, defaults, "transitionRollGain").
    LOCAL rollMax IS gtr_param(params, defaults, "transitionRollMax").
    LOCAL rollSign IS gtr_param(params, defaults, "transitionRollSign").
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
    LOCAL yawBias IS MAX(0 - yawMax, MIN(yawMax, yawInitial)).
    LOCAL rntDefaults IS rnt_defaults().
    LOCAL hadAoaMin IS params:HASKEY("aoaMin").
    LOCAL hadAoaMax IS params:HASKEY("aoaMax").
    LOCAL hadLowMin IS params:HASKEY("lowMachAoaMin").
    LOCAL hadVelFrame IS params:HASKEY("velocityErrorFrame").
    LOCAL hadBiasSign IS params:HASKEY("alphaBiasSign").
    LOCAL hadBiasRate IS params:HASKEY("alphaBiasRate").
    LOCAL hadBiasMax IS params:HASKEY("alphaBiasMax").
    LOCAL hadBiasMin IS params:HASKEY("alphaBiasMin").
    LOCAL hadBankMin IS params:HASKEY("bankMin").
    LOCAL hadBankMax IS params:HASKEY("bankMax").
    LOCAL hadBankInit IS params:HASKEY("bankInitial").
    LOCAL oldAoaMin IS rntDefaults["aoaMin"].
    LOCAL oldAoaMax IS rntDefaults["aoaMax"].
    LOCAL oldLowMin IS rntDefaults["lowMachAoaMin"].
    LOCAL oldVelFrame IS rntDefaults["velocityErrorFrame"].
    LOCAL oldBiasSign IS rntDefaults["alphaBiasSign"].
    LOCAL oldBiasRate IS rntDefaults["alphaBiasRate"].
    LOCAL oldBiasMax IS rntDefaults["alphaBiasMax"].
    LOCAL oldBiasMin IS rntDefaults["alphaBiasMin"].
    LOCAL oldBankMin IS rntDefaults["bankMin"].
    LOCAL oldBankMax IS rntDefaults["bankMax"].
    LOCAL oldBankInit IS rntDefaults["bankInitial"].
    IF hadAoaMin { SET oldAoaMin TO params["aoaMin"]. }
    IF hadAoaMax { SET oldAoaMax TO params["aoaMax"]. }
    IF hadLowMin { SET oldLowMin TO params["lowMachAoaMin"]. }
    IF hadVelFrame { SET oldVelFrame TO params["velocityErrorFrame"]. }
    IF hadBiasSign { SET oldBiasSign TO params["alphaBiasSign"]. }
    IF hadBiasRate { SET oldBiasRate TO params["alphaBiasRate"]. }
    IF hadBiasMax { SET oldBiasMax TO params["alphaBiasMax"]. }
    IF hadBiasMin { SET oldBiasMin TO params["alphaBiasMin"]. }
    IF hadBankMin { SET oldBankMin TO params["bankMin"]. }
    IF hadBankMax { SET oldBankMax TO params["bankMax"]. }
    IF hadBankInit { SET oldBankInit TO params["bankInitial"]. }

    // 过渡段自己的纵向修正从独立初值起算，不继承 entry 的饱和 bias。
    SET RNT_ALPHA_BIAS TO MAX(rangeMin, MIN(rangeMax, rangeInitial)).

    rnt_log(
        params,
        "TRN start build=" + GTR_BUILD
        + " agl=" + ROUND(startAglNow, 1)
        + " speed=" + ROUND(speedNow, 1)
        + " vs=" + ROUND(startState["verticalSpeed"], 1)
        + " startAoa=" + ROUND(startAoa, 1)
        + " aoaLim=" + aoaMin + ".." + aoaMax
        + " velFrame=1"
        + " rangeSign=" + rangeSign
        + " rangeRate=" + rangeRate
        + " rangeLim=" + rangeMin + ".." + rangeMax
        + " rangeInit=" + rangeInitial
        + " bias=" + ROUND(RNT_ALPHA_BIAS, 1)
        + " yawMax=" + yawMax
        + " yawRate=" + yawRate
        + " yawSign=" + yawSign
        + " yawInit=" + yawInitial
        + " yawCrossTol=" + yawCrossTol
        + " roll=" + rnt_bool(NOT disableRoll)
        + " rollGain=" + rollGain
        + " rollMax=" + rollMax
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
            SET params["alphaBiasSign"] TO rangeSign.
            SET params["alphaBiasRate"] TO rangeRate.
            SET params["alphaBiasMax"] TO rangeMax.
            SET params["alphaBiasMin"] TO rangeMin.
            SET params["bankMin"] TO 0.
            SET params["bankMax"] TO 0.
            SET params["bankInitial"] TO 0.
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
            IF hadBiasSign {
                SET params["alphaBiasSign"] TO oldBiasSign.
            } ELSE {
                SET params["alphaBiasSign"] TO rntDefaults["alphaBiasSign"].
            }
            IF hadBiasRate {
                SET params["alphaBiasRate"] TO oldBiasRate.
            } ELSE {
                SET params["alphaBiasRate"] TO rntDefaults["alphaBiasRate"].
            }
            IF hadBiasMax {
                SET params["alphaBiasMax"] TO oldBiasMax.
            } ELSE {
                SET params["alphaBiasMax"] TO rntDefaults["alphaBiasMax"].
            }
            IF hadBiasMin {
                SET params["alphaBiasMin"] TO oldBiasMin.
            } ELSE {
                SET params["alphaBiasMin"] TO rntDefaults["alphaBiasMin"].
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
            IF hadBankInit {
                SET params["bankInitial"] TO oldBankInit.
            } ELSE {
                SET params["bankInitial"] TO rntDefaults["bankInitial"].
            }

            // bank 仍在过渡段内混合到 targetBank；当前 flight bank 关闭。
            LOCAL bankGuidance IS result["bankCmd"].
            SET result["bankCmd"] TO (1 - progress) * bankGuidance
                + progress * targetBank.
            SET result["targetBank"] TO result["bankCmd"].
            SET RNT_LAST_BANK_CMD TO result["bankCmd"].

            // 偏航横向修正：crossRange>0（预测落点在速度右侧）时向左偏航，
            // crossRange<0 时向右偏航；yawSign=-1 是这一映射的默认符号，
            // 若实际侧滑/横向响应方向相反，翻 transitionYawSign 做 A/B。
            // 偏航目标通过 yawCmd 交给 rnt_control_step 加到速度航向上。
            IF result["valid"] {
                IF result["crossRange"] > yawCrossTol {
                    SET yawBias TO MAX(
                        0 - yawMax, yawBias + yawSign * yawRate
                    ).
                } ELSE IF result["crossRange"] < 0 - yawCrossTol {
                    SET yawBias TO MIN(
                        yawMax, yawBias - yawSign * yawRate
                    ).
                }
            }
            LOCAL yawCmdNow IS yawBias.
            SET result["yawCmd"] TO yawCmdNow.
            SET result["disableRoll"] TO disableRoll.
            // 用当前 FAR bankF 做小闭环：bankF>0 时给负 rollTrim，反之给正；
            // 目标是把实际 bankF 拉回0。rollSign=-1 为默认方向映射。
            LOCAL rollTrimNow IS MAX(
                0 - rollMax,
                MIN(rollMax, rollSign * rollGain * result["bankActual"])
            ).
            SET result["rollTrim"] TO rollTrimNow.
            SET result["targetHeading"] TO rnt_wrap180(
                result["targetHeading"] + yawCmdNow
            ).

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
                + " yaw=" + ROUND(yawCmdNow, 1)
                + " aos=" + ROUND(result["sideslip"], 1)
                + " rtrim=" + ROUND(rollTrimNow, 1)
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
