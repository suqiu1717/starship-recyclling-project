// 再入段制导：FAR + 3DOF 数值预测的 AoA/bank 预测-校正 + 闭环姿态控制。
//
// 无加载副作用；不锁油门。预测-only 探针只调用 rnt_step；
// 控制探针调用 rnt_control_init / rnt_control_step / rnt_control_release，
// 或直接用 rnt_run 跑完整闭环。
//
// 控制执行：直接写 SHIP:CONTROL，由 KSP 原生 pitch/yaw/roll 混控驱动
// 自动展开的 SEP 舵面 + 反作用轮；不再使用 lib/ctl_wing.ks 四翼混控。
// p/y/r 三通道用 kOS PIDLOOP；误差仍是 AoA/bank/heading。
// 符号（pitchSign/yawSign/rollSign）是直接 SHIP:CONTROL 的 plant 符号，
// 必须先用探针标定，rnt_run 在 signCalibrated=FALSE 时拒绝接管。
//
// 名字前缀 rnt_ / RNT_，避开 landing 的 lts_/LTS_ 和 predict 的 pr_/PR_。

GLOBAL RNT_READY IS FALSE.
GLOBAL RNT_BANK_MAG IS 60.
GLOBAL RNT_BANK_SIGN IS 1.
GLOBAL RNT_ALPHA_BIAS IS 0.
GLOBAL RNT_PREV_BANK IS 0.
GLOBAL RNT_PREV_RANGE_ERR IS 0.
GLOBAL RNT_HAS_PREV IS FALSE.
GLOBAL RNT_CYCLE IS 0.

// 原生襟翼接管时捕获的原始状态：LIST of LEXICON(module/deploy/ignore*).
GLOBAL RNT_NATIVE_FLAPS IS LIST().
GLOBAL RNT_NATIVE_FLAPS_OK IS FALSE.
GLOBAL RNT_CTL_READY IS FALSE.
GLOBAL RNT_CMD_INIT IS FALSE.
GLOBAL RNT_APPLIED_AOA IS 0.
GLOBAL RNT_APPLIED_BANK IS 0.
GLOBAL RNT_BANK_WAS_VALID IS FALSE.
GLOBAL RNT_LAST_CTL_TIME IS 0.
GLOBAL RNT_LAST_CONTROL IS LEXICON().
// 三通道 PIDLOOP；rnt_control_init / 重置时重建。
GLOBAL RNT_PID_P IS 0.
GLOBAL RNT_PID_Y IS 0.
GLOBAL RNT_PID_R IS 0.
GLOBAL RNT_PID_VALID IS FALSE.
GLOBAL RNT_AOA_SLEW_DONE IS FALSE.
GLOBAL RNT_BANK_SLEW_DONE IS FALSE.
GLOBAL RNT_AOA_OVER90 IS FALSE.
GLOBAL RNT_INVALID_PREV IS FALSE.
GLOBAL RNT_YAW_GATED_PREV IS FALSE.

// 构建标记：用来确认运行时加载的是当前文件（RUNONCEPATH 可能缓存旧版）。
GLOBAL RNT_BUILD IS "".
GLOBAL RNT_EAST IS V(0, 0, 0).
GLOBAL RNT_EAST_TIME IS -100.
GLOBAL RNT_LAST_BANK_CMD IS 60.
SET RNT_BUILD TO "2026-11-30-e".

FUNCTION rnt_defaults {
    RETURN LEXICON(
        "guidancePeriod", 2,
        "guidanceDuty", 2.0,
        "predictBudget", 0.85,
        "refLookahead", 2,
        "predictGround", TRUE,
        "handoverAGL", 600,
        "handoverMissMax", 200,
        "bankMin", 0,
        "bankMax", 85,
        "bankInitial", 60,
        "bankRate", 5,
        "rangeGain", 0.00002,
        "rangeTol", 2000,
        "lateralDeadband", 5000,
        "crossBankGain", -0.00005,
        "footprintEvery", 10,
        "alphaMach", LIST(0, 1, 5, 10, 20, 40),
        "alphaDeg", LIST(20, 30, 45, 60, 70, 70),
        "alphaBiasMax", 8,
        "alphaBiasRate", 1,
        "pitchKp", 0.03,
        "pitchKi", 0.005,
        "pitchKd", 0.15,
        "yawKp", 0.03,
        "yawKi", 0.001,
        "yawKd", 0.02,
        // 机头接近垂直时 fore 的水平投影会翻转；超过这个 AoA 先关掉航向环。
        "yawAoaMax", 180,
        "aosErrMax", 30,
        "rollKp", 0.02,
        "rollKi", 0.005,
        "rollKd", 0.01,
        "controlPeriod", 0.05,
        "armDelay", 2,
        "armAGLMin", 700,
        "aoaMin", 0,
        "aoaMax", 80,
        // bank 控制：误差限幅 + 误差符号（FAR bank 与指令相反时设 -1）
        "bankErrMax", 45,
        // FAR bank 由升力方向定义：正机体滚转会让 bank 减小，故 -1。
        "rollErrSign", 1,
        // bank 有效判据：AoA 太小或升力太小时 bank 无意义，不要用。
        "bankAoaMin", 30,
        // 0.01 在 105 km 就触发，bank 方向仍是噪声；0.2 约等到 85–90 km。
        "bankLiftMin", 1.0,
        // 直接 SHIP:CONTROL 的 plant 符号（正 PID 输出经它送到控制）。
        // 初值沿用旧值，必须用 v11 探针在展开襟翼后重新标定。
        "pitchSign", 1,
        "yawSign", -1,
        "rollSign", 1,
        // 以下混控密钥已停用，仅为兼容旧探针保留。
        "wingPitchSign", -1,
        "wingYawSign", 1,
        "wingRollSign", 1,
        "useReactionWheels", TRUE,
        "cmdAoaRate", 5,
        "cmdBankRate", 15,
        "ctlSlewDtMax", 0.2,
        "pitchMin", -0.5,
        "pitchMax", 0.5,
        "yawMin", -0.5,
        "yawMax", 0.5,
        "rollMin", -0.5,
        "rollMax", 0.5,
        "maxControlFail", 20,
        "signCalibrated", FALSE,
        "boundsUpdatePeriod", 0.2,
        "wingParams", LEXICON()
    ).
}

FUNCTION rnt_param {
    PARAMETER params.
    PARAMETER defaults.
    PARAMETER key.

    IF params:HASKEY(key) { RETURN params[key]. }
    RETURN defaults[key].
}

FUNCTION rnt_settings {
    PARAMETER params.
    LOCAL defaults IS rnt_defaults().

    RETURN LEXICON(
        "guidancePeriod", rnt_param(params, defaults, "guidancePeriod"),
        "guidanceDuty", rnt_param(params, defaults, "guidanceDuty"),
        "predictBudget", rnt_param(params, defaults, "predictBudget"),
        "refLookahead", rnt_param(params, defaults, "refLookahead"),
        "predictGround", rnt_param(params, defaults, "predictGround"),
        "handoverAGL", rnt_param(params, defaults, "handoverAGL"),
        "handoverMissMax", rnt_param(params, defaults, "handoverMissMax"),
        "bankMin", rnt_param(params, defaults, "bankMin"),
        "bankMax", rnt_param(params, defaults, "bankMax"),
        "bankInitial", rnt_param(params, defaults, "bankInitial"),
        "bankRate", rnt_param(params, defaults, "bankRate"),
        "rangeGain", rnt_param(params, defaults, "rangeGain"),
        "rangeTol", rnt_param(params, defaults, "rangeTol"),
        "lateralDeadband", rnt_param(params, defaults, "lateralDeadband"),
        "crossBankGain", rnt_param(params, defaults, "crossBankGain"),
        "footprintEvery", MAX(1, rnt_param(params, defaults, "footprintEvery")),
        "alphaMach", rnt_param(params, defaults, "alphaMach"),
        "alphaDeg", rnt_param(params, defaults, "alphaDeg"),
        "alphaBiasMax", rnt_param(params, defaults, "alphaBiasMax"),
        "alphaBiasRate", rnt_param(params, defaults, "alphaBiasRate"),
        "pitchKp", rnt_param(params, defaults, "pitchKp"),
        "pitchKi", rnt_param(params, defaults, "pitchKi"),
        "pitchKd", rnt_param(params, defaults, "pitchKd"),
        "yawKp", rnt_param(params, defaults, "yawKp"),
        "yawKi", rnt_param(params, defaults, "yawKi"),
        "yawKd", rnt_param(params, defaults, "yawKd"),
        "yawAoaMax", rnt_param(params, defaults, "yawAoaMax"),
        "aosErrMax", rnt_param(params, defaults, "aosErrMax"),
        "rollKp", rnt_param(params, defaults, "rollKp"),
        "rollKi", rnt_param(params, defaults, "rollKi"),
        "rollKd", rnt_param(params, defaults, "rollKd"),
        "controlPeriod", rnt_param(params, defaults, "controlPeriod"),
        "armDelay", rnt_param(params, defaults, "armDelay"),
        "armAGLMin", rnt_param(params, defaults, "armAGLMin"),
        "aoaMin", rnt_param(params, defaults, "aoaMin"),
        "aoaMax", rnt_param(params, defaults, "aoaMax"),
        "bankErrMax", rnt_param(params, defaults, "bankErrMax"),
        "rollErrSign", rnt_param(params, defaults, "rollErrSign"),
        "bankAoaMin", rnt_param(params, defaults, "bankAoaMin"),
        "bankLiftMin", rnt_param(params, defaults, "bankLiftMin"),
        "pitchSign", rnt_param(params, defaults, "pitchSign"),
        "yawSign", rnt_param(params, defaults, "yawSign"),
        "rollSign", rnt_param(params, defaults, "rollSign"),
        "wingPitchSign", rnt_param(params, defaults, "wingPitchSign"),
        "wingYawSign", rnt_param(params, defaults, "wingYawSign"),
        "wingRollSign", rnt_param(params, defaults, "wingRollSign"),
        "useReactionWheels", rnt_param(params, defaults, "useReactionWheels"),
        "cmdAoaRate", rnt_param(params, defaults, "cmdAoaRate"),
        "cmdBankRate", rnt_param(params, defaults, "cmdBankRate"),
        "ctlSlewDtMax", rnt_param(params, defaults, "ctlSlewDtMax"),
        "pitchMin", rnt_param(params, defaults, "pitchMin"),
        "pitchMax", rnt_param(params, defaults, "pitchMax"),
        "yawMin", rnt_param(params, defaults, "yawMin"),
        "yawMax", rnt_param(params, defaults, "yawMax"),
        "rollMin", rnt_param(params, defaults, "rollMin"),
        "rollMax", rnt_param(params, defaults, "rollMax"),
        "maxControlFail", rnt_param(params, defaults, "maxControlFail"),
        "signCalibrated", rnt_param(params, defaults, "signCalibrated"),
        "boundsUpdatePeriod", rnt_param(params, defaults, "boundsUpdatePeriod"),
        "wingParams", rnt_param(params, defaults, "wingParams")
    ).
}

FUNCTION rnt_reset {
    SET RNT_READY TO FALSE.
    SET RNT_EAST_TIME TO -100.
    SET RNT_LAST_BANK_CMD TO 60.
    SET RNT_BANK_MAG TO 60.
    SET RNT_BANK_SIGN TO 1.
    SET RNT_ALPHA_BIAS TO 0.
    SET RNT_PREV_BANK TO 0.
    SET RNT_PREV_RANGE_ERR TO 0.
    SET RNT_HAS_PREV TO FALSE.
    SET RNT_CYCLE TO 0.
}

FUNCTION rnt_control_reset {
    SET RNT_CTL_READY TO FALSE.
    SET RNT_CMD_INIT TO FALSE.
    SET RNT_APPLIED_AOA TO 0.
    SET RNT_APPLIED_BANK TO 0.
    SET RNT_BANK_WAS_VALID TO FALSE.
    SET RNT_LAST_CTL_TIME TO 0.
    SET RNT_LAST_CONTROL TO LEXICON().
    SET RNT_PID_P TO 0.
    SET RNT_PID_Y TO 0.
    SET RNT_PID_R TO 0.
    SET RNT_PID_VALID TO FALSE.
    SET RNT_AOA_SLEW_DONE TO FALSE.
    SET RNT_BANK_SLEW_DONE TO FALSE.
    SET RNT_AOA_OVER90 TO FALSE.
    SET RNT_INVALID_PREV TO FALSE.
    SET RNT_YAW_GATED_PREV TO FALSE.
}

// Mach -> 名义 AoA（deg）。线性插值；两端取端点。
FUNCTION rnt_alpha_schedule {
    PARAMETER settings.
    PARAMETER machNow.

    LOCAL machList IS settings["alphaMach"].
    LOCAL alphaList IS settings["alphaDeg"].
    IF machList:LENGTH < 1 { RETURN 60. }
    IF machNow <= machList[0] { RETURN alphaList[0]. }

    FROM { LOCAL i IS 1. } UNTIL i >= machList:LENGTH
        STEP { SET i TO i + 1. } DO {
        IF machNow <= machList[i] {
            LOCAL span IS machList[i] - machList[i - 1].
            IF span <= 0.000001 { RETURN alphaList[i]. }
            LOCAL f IS (machNow - machList[i - 1]) / span.
            RETURN alphaList[i - 1]
                + (alphaList[i] - alphaList[i - 1]) * f.
        }
    }
    RETURN alphaList[machList:LENGTH - 1].
}

// 预测结果的沿航迹误差（m，超过目标为正，不足为负）。
FUNCTION rnt_range_error {
    PARAMETER result.
    PARAMETER curLat.
    PARAMETER curLng.
    PARAMETER targetLat.
    PARAMETER targetLng.

    RETURN pr_int_along_track(
        curLat, curLng, targetLat, targetLng,
        result["endLat"], result["endLng"]
    ) - result["rangeToGo"].
}

FUNCTION rnt_bool {
    PARAMETER flag.

    IF flag { RETURN "1". }
    RETURN "0".
}

// 预测-校正一步（2 s 周期；不锁控制）。
FUNCTION rnt_step {
    PARAMETER params.
    PARAMETER targetContext.

    LOCAL tStart IS TIME:SECONDS.
    LOCAL settings IS rnt_settings(params).
    LOCAL shipState IS pr_ship_state(settings).
    LOCAL far IS pr_far_state().
    LOCAL targetGeo IS SHIP:GEOPOSITION.
    IF targetContext:HASKEY("geo") { SET targetGeo TO targetContext["geo"]. }
    LOCAL targetLat IS targetGeo:LAT.
    LOCAL targetLng IS targetGeo:LNG.
    LOCAL predictions IS 0.
    SET RNT_CYCLE TO RNT_CYCLE + 1.

    LOCAL alphaBase IS rnt_alpha_schedule(settings, far["mach"]).
    LOCAL alphaCmd IS alphaBase + RNT_ALPHA_BIAS.

    IF NOT RNT_READY {
        SET RNT_BANK_MAG TO settings["bankInitial"].
        SET RNT_BANK_SIGN TO 1.
        SET RNT_LAST_BANK_CMD TO settings["bankInitial"].
        SET RNT_READY TO TRUE.
    }

    LOCAL p0 IS pr_int_predict(
        settings, targetContext, alphaCmd,
        RNT_LAST_BANK_CMD
    ).
    SET predictions TO 1.
    LOCAL p0Seconds IS TIME:SECONDS - tStart.

    // 目标航向 = 当前空气相对速度的水平方向；yaw 只保持这个水平航向。
    LOCAL targetHeadingVec IS VXCL(UP:FOREVECTOR, SHIP:VELOCITY:SURFACE).
    IF targetHeadingVec:MAG > 0.000001 {
        SET targetHeadingVec TO targetHeadingVec:NORMALIZED.
    }
    LOCAL targetHeading IS rnt_heading_of(SHIP:VELOCITY:SURFACE).

    LOCAL curGeo IS SHIP:GEOPOSITION.
    LOCAL curLat IS curGeo:LAT.
    LOCAL curLng IS curGeo:LNG.
    LOCAL rangeErr IS 0.
    LOCAL valid IS p0["ok"].
    LOCAL reason IS p0["reason"].
    // 姿态已经翻出正常范围时，预测的 bank/AoA 响应不可信：
    // 只置 invalid，bank/AoA 保持上一周期的值。
    LOCAL attitudeOk IS (far["aoa"] >= -10) AND (far["aoa"] <= 100).
    IF NOT attitudeOk {
        SET valid TO FALSE.
        SET reason TO "attitude out of range".
    }
    IF (p0["ok"]) AND attitudeOk {
        SET rangeErr TO rnt_range_error(
            p0, curLat, curLng, targetLat, targetLng
        ).
    }

    // ---- Range: bank 幅度 ----
    IF (p0["ok"]) AND attitudeOk {
        LOCAL oldBank IS RNT_BANK_MAG.
        LOCAL newMag IS RNT_BANK_MAG.
        IF RNT_HAS_PREV {
            LOCAL dBank IS RNT_BANK_MAG - RNT_PREV_BANK.
            LOCAL dErr IS rangeErr - RNT_PREV_RANGE_ERR.
            IF ABS(dBank) > 0.5 {
                LOCAL slope IS dErr / dBank.
                IF ABS(slope) > 0.000000001 {
                    SET newMag TO RNT_BANK_MAG - rangeErr / slope.
                }
            }
        } ELSE {
            SET newMag TO RNT_BANK_MAG + rangeErr * settings["rangeGain"].
        }
        SET newMag TO MAX(
            settings["bankMin"], MIN(settings["bankMax"], newMag)
        ).
        SET newMag TO MAX(
            RNT_BANK_MAG - settings["bankRate"],
            MIN(RNT_BANK_MAG + settings["bankRate"], newMag)
        ).
        SET RNT_BANK_MAG TO newMag.
        SET RNT_PREV_BANK TO oldBank.
        SET RNT_PREV_RANGE_ERR TO rangeErr.
        SET RNT_HAS_PREV TO TRUE.
    }

    // ---- Lateral: crossRange 连续映射到 bank 指令 ----
    LOCAL budgetSkip IS FALSE.
    LOCAL crossNow IS p0["crossRange"].
    LOCAL crossTerm IS 0.
    IF (p0["ok"]) AND attitudeOk
        AND (ABS(crossNow) > settings["lateralDeadband"]) {
        SET crossTerm TO settings["crossBankGain"] * crossNow.
    }

    // ---- AoA bias: bank 饱和时慢调 ----
    IF attitudeOk AND (RNT_BANK_MAG >= settings["bankMax"] - 0.1)
        AND (rangeErr > settings["rangeTol"]) {
        SET RNT_ALPHA_BIAS TO MIN(
            settings["alphaBiasMax"],
            RNT_ALPHA_BIAS + settings["alphaBiasRate"]
        ).
    } ELSE IF attitudeOk AND (RNT_BANK_MAG <= settings["bankMin"] + 0.1)
        AND (rangeErr < 0 - settings["rangeTol"]) {
        SET RNT_ALPHA_BIAS TO MAX(
            0 - settings["alphaBiasMax"],
            RNT_ALPHA_BIAS - settings["alphaBiasRate"]
        ).
    }

    // ---- Footprint（每 N 周期；预算不够就跳过） ----
    LOCAL outOfFootprint IS FALSE.
    LOCAL rMin IS -1.
    LOCAL rMax IS -1.
    IF (p0["ok"]) AND attitudeOk AND ((MOD(RNT_CYCLE, settings["footprintEvery"])) = 0) {
        IF (TIME:SECONDS - tStart) <= settings["predictBudget"] {
            LOCAL pMin IS pr_int_predict(
                settings, targetContext, alphaCmd,
                settings["bankMin"] * RNT_BANK_SIGN
            ).
            LOCAL pMax IS pr_int_predict(
                settings, targetContext, alphaCmd,
                settings["bankMax"] * RNT_BANK_SIGN
            ).
            SET predictions TO predictions + 2.
            IF pMin["ok"] AND pMax["ok"] {
                LOCAL a0 IS pr_int_along_track(
                    curLat, curLng, targetLat, targetLng,
                    p0["endLat"], p0["endLng"]
                ).
                LOCAL aMin IS pr_int_along_track(
                    curLat, curLng, targetLat, targetLng,
                    pMin["endLat"], pMin["endLng"]
                ).
                LOCAL aMax IS pr_int_along_track(
                    curLat, curLng, targetLat, targetLng,
                    pMax["endLat"], pMax["endLng"]
                ).
                SET rMin TO MIN(aMin, aMax).
                SET rMax TO MAX(aMin, aMax).
                IF (a0 < rMin - settings["rangeTol"])
                    OR (a0 > rMax + settings["rangeTol"]) {
                    SET outOfFootprint TO TRUE.
                    SET valid TO FALSE.
                    SET reason TO "outside footprint".
                }
            }
        } ELSE {
            SET budgetSkip TO TRUE.
        }
    }

    // ---- Handover gate ----
    LOCAL handoverReady IS FALSE.
    IF (p0["ok"]) AND attitudeOk {
        SET handoverReady TO (shipState["agl"] <= settings["handoverAGL"])
            AND (p0["handoverMiss"] <= settings["handoverMissMax"])
            AND (SHIP:VERTICALSPEED < 0).
    }

    LOCAL bankBase IS RNT_BANK_MAG * RNT_BANK_SIGN.
    LOCAL bankCmd IS MAX(
        0 - settings["bankMax"],
        MIN(settings["bankMax"], bankBase + crossTerm)
    ).
    SET RNT_LAST_BANK_CMD TO bankCmd.
    LOCAL result IS LEXICON(
        "ok", TRUE,
        "source", "reentry",
        "valid", valid,
        "reason", reason,
        "sampleTime", TIME:SECONDS,
        "age", 0,
        "aoaBase", alphaBase,
        "aoaBias", RNT_ALPHA_BIAS,
        "aoaCmd", alphaCmd,
        "bankMag", RNT_BANK_MAG,
        "bankSign", RNT_BANK_SIGN,
        "bankCmd", bankCmd,
        "bankActual", far["bank"],
        "rangeToGo", p0["rangeToGo"],
        "rangeError", rangeErr,
        "handoverMiss", p0["handoverMiss"],
        "crossRange", p0["crossRange"],
        "handoverReady", handoverReady,
        "outsideFootprint", outOfFootprint,
        "attitudeOk", attitudeOk,
        "bankCross", crossTerm,
        "rangeMin", rMin,
        "rangeMax", rMax,
        "terminalV", p0["terminalV"],
        "terminalH", p0["terminalH"],
        "agl", shipState["agl"],
        "verticalSpeed", shipState["verticalSpeed"],
        "horizontalSpeed", shipState["horizontalSpeed"],
        "aoa", far["aoa"],
        "targetAoA", alphaCmd,
        "targetBank", bankCmd,
        "targetHeading", targetHeading,
        "targetHeadingVec", targetHeadingVec,
        "refTime", p0["refTime"],
        "refR", p0["refR"],
        "refV", p0["refV"],
        "aoaGeom", shipState["aoaSigned"],
        "aoaAbs", shipState["aoa"],
        "mach", far["mach"],
        "geoShipRaw", p0["geoShipRaw"],
        "spinSign", p0["spinSign"],
        "vRotEast", p0["vRotEast"],
        "predictions", predictions,
        "p0Seconds", p0Seconds,
        "budgetSkip", budgetSkip,
        "predictSeconds", TIME:SECONDS - tStart
    ).
    RETURN result.
}

// ---------------------------------------------------------------------------
// 闭环姿态控制
// ---------------------------------------------------------------------------

// 把角度折到 [-180, 180]。
FUNCTION rnt_wrap180 {
    PARAMETER angleIn.

    LOCAL wrapped IS angleIn.
    UNTIL (wrapped >= -180) AND (wrapped <= 180) {
        IF wrapped > 180 { SET wrapped TO wrapped - 360. }
        IF wrapped < -180 { SET wrapped TO wrapped + 360. }
    }
    RETURN wrapped.
}

// 把 inputValue 以 maxStep 为步长逼近 targetValue。
FUNCTION rnt_approach {
    PARAMETER inputValue.
    PARAMETER targetValue.
    PARAMETER maxStep.

    IF targetValue > inputValue + maxStep { RETURN inputValue + maxStep. }
    IF targetValue < inputValue - maxStep { RETURN inputValue - maxStep. }
    RETURN targetValue.
}

// 速度矢量的当地航向（deg，0=北，90=东）。kOS 1.5.1 没有 EAST，
// 用 LATLNG 经度切向量构造东向；东向缓存 1 s。
FUNCTION rnt_heading_of {
    PARAMETER velVec.

    IF (RNT_EAST:MAG < 0.5) OR (TIME:SECONDS - RNT_EAST_TIME > 1) {
        LOCAL geoNow IS SHIP:GEOPOSITION.
        LOCAL altGeoNow IS SHIP:ALTITUDE.
        LOCAL lngE IS geoNow:LNG + 0.01.
        IF lngE > 180 { SET lngE TO lngE - 360. }
        LOCAL lngW IS geoNow:LNG - 0.01.
        IF lngW < -180 { SET lngW TO lngW + 360. }
        SET RNT_EAST TO (
            LATLNG(geoNow:LAT, lngE):ALTITUDEPOSITION(altGeoNow)
            - LATLNG(geoNow:LAT, lngW):ALTITUDEPOSITION(altGeoNow)
        ):NORMALIZED.
        SET RNT_EAST_TIME TO TIME:SECONDS.
    }
    LOCAL eEast IS RNT_EAST.
    LOCAL hVec IS VXCL(UP:FOREVECTOR, velVec).
    IF hVec:MAG < 0.000001 { RETURN 0. }
    SET hVec TO hVec:NORMALIZED.
    RETURN ARCTAN2(VDOT(hVec, eEast), VDOT(hVec, NORTH:FOREVECTOR)).
}

// kOS 的 HASFIELD/GETFIELD/SETFIELD 用 PAW 的 guiName，不是 C# 字段名。
// SEP 的 deploy/ignore* guiName 是本地化字符串（简中：偏转/俯仰/偏航/滚转）；
// 按候选名逐个试，兼容中文/英文和不同版本。
FUNCTION rnt_field_name {
    PARAMETER partModule.
    PARAMETER candidates.

    FOR candidateName IN candidates {
        IF partModule:HASFIELD(candidateName) {
            RETURN candidateName.
        }
    }
    RETURN "".
}

// 展开 SEP 舵面并交回 KSP 原生混控；记录原 deploy/ignore*，释放时恢复。
// 不再使用 SEPFlapTarget 的混控接管。
FUNCTION rnt_native_flaps_init {
    SET RNT_NATIVE_FLAPS TO LIST().
    SET RNT_NATIVE_FLAPS_OK TO FALSE.

    // 手动/符号测试模式也必须先解除 SAS 和残留输入，否则小步指令会被 SAS 抵消。
    SAS OFF.
    SET SHIP:CONTROL:PITCHTRIM TO 0.
    SET SHIP:CONTROL:YAWTRIM TO 0.
    SET SHIP:CONTROL:ROLLTRIM TO 0.
    SET SHIP:CONTROL:PITCH TO 0.
    SET SHIP:CONTROL:YAW TO 0.
    SET SHIP:CONTROL:ROLL TO 0.
    WAIT 0.2.

    // 先关掉可能残留的 SEPFlapTarget 接管；它在 FixedUpdate 里恢复原状态。
    FOR targetModule IN SHIP:MODULESNAMED("SEPFlapTarget") {
        IF targetModule:HASFIELD("Control Enabled") {
            targetModule:SETFIELD("Control Enabled", FALSE).
        }
    }
    WAIT 0.15.

    LOCAL sepModules IS SHIP:MODULESNAMED("ModuleSEPControlSurface").
    LOCAL deployFields IS 0.
    FOR sepModule IN sepModules {
        LOCAL deployField IS rnt_field_name(
            sepModule, LIST("偏转", "#autoLOC_6001333", "deploy", "Deploy", "Deflection")
        ).
        LOCAL ignorePitchField IS rnt_field_name(
            sepModule, LIST("俯仰", "#autoLOC_6001330", "ignorePitch", "Ignore Pitch", "Pitch")
        ).
        LOCAL ignoreYawField IS rnt_field_name(
            sepModule, LIST("偏航", "#autoLOC_6001331", "ignoreYaw", "Ignore Yaw", "Yaw")
        ).
        LOCAL ignoreRollField IS rnt_field_name(
            sepModule, LIST("滚转", "#autoLOC_6001332", "ignoreRoll", "Ignore Roll", "Roll")
        ).
        LOCAL entry IS LEXICON("module", sepModule).

        IF deployField <> "" {
            SET deployFields TO deployFields + 1.
            SET entry["deployField"] TO deployField.
            SET entry["deploy"] TO sepModule:GETFIELD(deployField).
            sepModule:SETFIELD(deployField, TRUE).
        }
        IF ignorePitchField <> "" {
            SET entry["ignorePitchField"] TO ignorePitchField.
            SET entry["ignorePitch"] TO sepModule:GETFIELD(ignorePitchField).
            sepModule:SETFIELD(ignorePitchField, FALSE).
        }
        IF ignoreYawField <> "" {
            SET entry["ignoreYawField"] TO ignoreYawField.
            SET entry["ignoreYaw"] TO sepModule:GETFIELD(ignoreYawField).
            sepModule:SETFIELD(ignoreYawField, FALSE).
        }
        IF ignoreRollField <> "" {
            SET entry["ignoreRollField"] TO ignoreRollField.
            SET entry["ignoreRoll"] TO sepModule:GETFIELD(ignoreRollField).
            sepModule:SETFIELD(ignoreRollField, FALSE).
        }
        RNT_NATIVE_FLAPS:ADD(entry).
    }

    IF RNT_NATIVE_FLAPS:LENGTH = 0 {
        RETURN LEXICON(
            "ok", FALSE,
            "reason", "sepModules=" + sepModules:LENGTH,
            "count", 0
        ).
    }

    // 等舵面展开到基准角（部件 actuatorSpeed 约 50°/s，50° 约需 1 s）。
    WAIT 1.0.
    SET RNT_NATIVE_FLAPS_OK TO TRUE.
    // deployFields=0 时 kOS 看不到 deploy，需要手动展开襟翼。
    RETURN LEXICON(
        "ok", TRUE,
        "reason", "deployFields=" + deployFields,
        "count", RNT_NATIVE_FLAPS:LENGTH
    ).
}

FUNCTION rnt_native_flaps_release {
    LOCAL count IS 0.

    // 先确保 SEPFlapTarget 不再接管，再恢复舵面原状态。
    FOR targetModule IN SHIP:MODULESNAMED("SEPFlapTarget") {
        IF targetModule:HASFIELD("Control Enabled") {
            targetModule:SETFIELD("Control Enabled", FALSE).
        }
    }
    WAIT 0.1.

    FOR entry IN RNT_NATIVE_FLAPS {
        LOCAL sepModule IS entry["module"].
        IF entry:HASKEY("deployField") {
            IF sepModule:HASFIELD(entry["deployField"]) {
                sepModule:SETFIELD(entry["deployField"], entry["deploy"]).
            }
        }
        IF entry:HASKEY("ignorePitchField") {
            IF sepModule:HASFIELD(entry["ignorePitchField"]) {
                sepModule:SETFIELD(
                    entry["ignorePitchField"], entry["ignorePitch"]
                ).
            }
        }
        IF entry:HASKEY("ignoreYawField") {
            IF sepModule:HASFIELD(entry["ignoreYawField"]) {
                sepModule:SETFIELD(
                    entry["ignoreYawField"], entry["ignoreYaw"]
                ).
            }
        }
        IF entry:HASKEY("ignoreRollField") {
            IF sepModule:HASFIELD(entry["ignoreRollField"]) {
                sepModule:SETFIELD(
                    entry["ignoreRollField"], entry["ignoreRoll"]
                ).
            }
        }
        SET count TO count + 1.
    }

    SET RNT_NATIVE_FLAPS TO LIST().
    SET RNT_NATIVE_FLAPS_OK TO FALSE.
    RETURN count.
}

// 重建单个 PIDLOOP（不依赖 :RESET 的调用形式）。
FUNCTION rnt_pid_init_pitch {
    PARAMETER settings.

    SET RNT_PID_P TO PIDLOOP(
        settings["pitchKp"], settings["pitchKi"], 0
    ).
    SET RNT_PID_P:MAXOUTPUT TO settings["pitchMax"].
    SET RNT_PID_P:MINOUTPUT TO settings["pitchMin"].
    SET RNT_PID_P:SETPOINT TO 0.
    LOCAL seedP IS RNT_PID_P:UPDATE(TIME:SECONDS, 0).
}

FUNCTION rnt_pid_init_yaw {
    PARAMETER settings.

    SET RNT_PID_Y TO PIDLOOP(
        settings["yawKp"], settings["yawKi"], 0
    ).
    SET RNT_PID_Y:MAXOUTPUT TO settings["yawMax"].
    SET RNT_PID_Y:MINOUTPUT TO settings["yawMin"].
    SET RNT_PID_Y:SETPOINT TO 0.
    LOCAL seedY IS RNT_PID_Y:UPDATE(TIME:SECONDS, 0).
}

FUNCTION rnt_pid_init_roll {
    PARAMETER settings.

    SET RNT_PID_R TO PIDLOOP(
        settings["rollKp"], settings["rollKi"], 0
    ).
    SET RNT_PID_R:MAXOUTPUT TO settings["rollMax"].
    SET RNT_PID_R:MINOUTPUT TO settings["rollMin"].
    SET RNT_PID_R:SETPOINT TO 0.
    LOCAL seedR IS RNT_PID_R:UPDATE(TIME:SECONDS, 0).
}

FUNCTION rnt_pid_init {
    PARAMETER settings.

    rnt_pid_init_pitch(settings).
    rnt_pid_init_yaw(settings).
    rnt_pid_init_roll(settings).
    SET RNT_PID_VALID TO TRUE.
}

FUNCTION rnt_control_init {
    PARAMETER params.

    LOCAL settings IS rnt_settings(params).
    rnt_control_reset().

    // 先解除 SAS/残留输入，再展开原生襟翼，避免展开过程被旧控制指令带偏。
    SAS OFF.
    SET SHIP:CONTROL:PITCHTRIM TO 0.
    SET SHIP:CONTROL:YAWTRIM TO 0.
    SET SHIP:CONTROL:ROLLTRIM TO 0.
    SET SHIP:CONTROL:PITCH TO 0.
    SET SHIP:CONTROL:YAW TO 0.
    SET SHIP:CONTROL:ROLL TO 0.

    LOCAL flapResult IS rnt_native_flaps_init().
    IF NOT flapResult["ok"] {
        RETURN LEXICON(
            "ok", FALSE, "reason", flapResult["reason"], "settings", settings
        ).
    }

    rnt_pid_init(settings).
    SET RNT_CTL_READY TO TRUE.
    RETURN LEXICON(
        "ok", TRUE, "reason", "",
        "settings", settings,
        "flaps", flapResult["reason"]
    ).
}

// 由 AoA/bank/heading 误差 -> PIDLOOP -> 直接 SHIP:CONTROL。
// 输出经 pitchSign/yawSign/rollSign（直接原生 plant 符号）送进 KSP 原生混控。
FUNCTION rnt_control_step {
    PARAMETER settings.
    PARAMETER cmd.

    IF NOT RNT_CTL_READY { RETURN LEXICON("ok", FALSE, "reason", "not armed"). }
    IF NOT cmd:HASKEY("aoaCmd") {
        RETURN LEXICON("ok", FALSE, "reason", "no aoa cmd").
    }
    IF NOT cmd:HASKEY("bankCmd") {
        RETURN LEXICON("ok", FALSE, "reason", "no bank cmd").
    }
    LOCAL vRel IS SHIP:VELOCITY:SURFACE.
    IF vRel:MAG < 1 {
        RETURN LEXICON("ok", FALSE, "reason", "no airspeed").
    }

    LOCAL far IS pr_far_state().
    IF NOT far["ok"] {
        RETURN LEXICON("ok", FALSE, "reason", "far unavailable").
    }

    // FAR:AOA 过 90° 会折回（125° 可能报 55°）；几何 atan2 带符号角在 90°
    // 附近也会从 +116° 跳到 -116°。用 0–180° 的无符号几何角过 90°，它在整个
    // 0–180° 单调，plant 符号不变；正常段仍用 FAR，和预测器一致。
    // 直接由 vRel/机头算，避免每 0.05 s 调一次 pr_ship_state（底面高度等开销）。
    LOCAL foreNow IS SHIP:FACING:FOREVECTOR.
    LOCAL topNow IS SHIP:FACING:TOPVECTOR.
    LOCAL aoaUnsigned IS VANG(foreNow, vRel).
    LOCAL aoaGeomSigned IS ARCTAN2(
        0 - VDOT(vRel, topNow), VDOT(vRel, foreNow)
    ).
    LOCAL currentAoa IS far["aoa"].
    IF (currentAoa < 0) OR (aoaUnsigned > 90) {
        SET currentAoa TO aoaUnsigned.
    }
    IF currentAoa < -90 {
        RETURN LEXICON("ok", FALSE, "reason", "no aoa data").
    }

    LOCAL currentBank IS far["bank"].
    LOCAL bankValid IS FALSE.
    // bank 由升力矢量定义：AoA 太小时升力方向噪声大，低动压时也不要控 bank。
    IF (currentBank >= -180)
        AND (ABS(currentAoa) >= settings["bankAoaMin"])
        AND (far["liftAccel"] > settings["bankLiftMin"]) {
        SET bankValid TO TRUE.
    }
    LOCAL currentAos IS far["sideslip"].
    LOCAL aosValid IS FALSE.
    IF currentAos >= -90 { SET aosValid TO TRUE. }

    LOCAL currentHeading IS rnt_heading_of(foreNow).

    // 机体滚转角：机头 fore/top 在速度系 eUp/eSide 上的投影。
    // FAR bank 是升力矢量方向；bodyBank 才是机体实际 roll 姿态。
    LOCAL vRelUnit IS vRel:NORMALIZED.
    LOCAL rVecNow IS -SHIP:BODY:POSITION.
    LOCAL eHNow IS VCRS(rVecNow, vRel).
    IF eHNow:MAG < 0.000001 {
        SET eHNow TO VXCL(vRelUnit, UP:FOREVECTOR).
    }
    IF eHNow:MAG < 0.000001 {
        SET eHNow TO VXCL(vRelUnit, NORTH:FOREVECTOR).
    }
    SET eHNow TO eHNow:NORMALIZED.
    LOCAL eUpNow IS (VCRS(vRelUnit, eHNow)):NORMALIZED.
    LOCAL eSideNow IS (VCRS(vRelUnit, eUpNow)):NORMALIZED.
    LOCAL bodyBank IS ARCTAN2(
        VDOT(topNow, eSideNow), VDOT(topNow, eUpNow)
    ).

    LOCAL targetAoa IS cmd["aoaCmd"].
    IF cmd:HASKEY("targetAoA") { SET targetAoa TO cmd["targetAoA"]. }
    LOCAL targetBank IS cmd["bankCmd"].
    IF cmd:HASKEY("targetBank") { SET targetBank TO cmd["targetBank"]. }
    LOCAL targetHeading IS currentHeading.
    IF cmd:HASKEY("targetHeading") { SET targetHeading TO cmd["targetHeading"]. }

    LOCAL aoaTarget IS MAX(
        settings["aoaMin"], MIN(settings["aoaMax"], targetAoa)
    ).
    LOCAL bankTarget IS MAX(
        0 - settings["bankMax"], MIN(settings["bankMax"], targetBank)
    ).
    LOCAL bankValidPrev IS RNT_BANK_WAS_VALID.
    IF NOT RNT_CMD_INIT {
        SET RNT_APPLIED_AOA TO currentAoa.
        SET RNT_APPLIED_BANK TO rnt_wrap180(currentBank).
        SET RNT_BANK_WAS_VALID TO bankValid.
        SET RNT_LAST_CTL_TIME TO TIME:SECONDS.
        SET RNT_CMD_INIT TO TRUE.
    } ELSE {
        LOCAL dt IS MAX(0.001, TIME:SECONDS - RNT_LAST_CTL_TIME).
        SET dt TO MIN(settings["ctlSlewDtMax"], dt).
        SET RNT_APPLIED_AOA TO rnt_approach(
            RNT_APPLIED_AOA, aoaTarget, settings["cmdAoaRate"] * dt
        ).
        IF bankValid {
            // bank 刚恢复有效：从实测值重新起步，避免追 -1 哨兵/旧值。
            IF NOT RNT_BANK_WAS_VALID {
                SET RNT_APPLIED_BANK TO rnt_wrap180(currentBank).
            }
            // bank 是角度，必须走短路径；否则会绕 200°+ 的长路。
            LOCAL bankDelta IS rnt_wrap180(bankTarget - RNT_APPLIED_BANK).
            LOCAL bankStep IS settings["cmdBankRate"] * dt.
            SET bankDelta TO MAX(0 - bankStep, MIN(bankStep, bankDelta)).
            SET RNT_APPLIED_BANK TO rnt_wrap180(
                RNT_APPLIED_BANK + bankDelta
            ).
        }
        // bank 无效时冻结 appliedBank；恢复有效时上面会重置为实测值。
        SET RNT_BANK_WAS_VALID TO bankValid.
        SET RNT_LAST_CTL_TIME TO TIME:SECONDS.
    }

    // bank 有效性切换时重建 roll PID，避免无效段/旧积分残留。
    IF bankValid <> bankValidPrev {
        rnt_pid_init_roll(settings).
    }

    // applied 目标追上后清一次积分：爬升段的 I 累积会造成过冲/虚假的
    // 稳态误差；清掉后 I 只负责目标附近的配平。
    LOCAL aoaDone IS ABS(RNT_APPLIED_AOA - aoaTarget) < 0.01.
    IF aoaDone AND NOT RNT_AOA_SLEW_DONE {
        rnt_pid_init_pitch(settings).
    }
    SET RNT_AOA_SLEW_DONE TO aoaDone.
    LOCAL bankDone IS ABS(
        rnt_wrap180(bankTarget - RNT_APPLIED_BANK)
    ) < 0.01.
    IF bankDone AND NOT RNT_BANK_SLEW_DONE {
        rnt_pid_init_roll(settings).
    }
    SET RNT_BANK_SLEW_DONE TO bankDone.

    LOCAL aoaError IS RNT_APPLIED_AOA - currentAoa.
    LOCAL bankError IS 0.
    IF bankValid {
        SET bankError TO rnt_wrap180(RNT_APPLIED_BANK - currentBank).
        SET bankError TO MAX(
            0 - settings["bankErrMax"],
            MIN(settings["bankErrMax"], bankError)
        ).
        SET bankError TO settings["rollErrSign"] * bankError.
    }
    // yaw 的 P 用侧滑角 AoS，而不是 fore 的水平投影：AoA 接近 90° 时
    // fore 的水平投影会退化/翻转，AoS 在整个 0–180° 都是良定义的。
    // AoS=0 等价于“速度在机体 fore-top 平面内”，即机头水平投影沿速度方向。
    LOCAL aosError IS 0.
    IF aosValid {
        SET aosError TO 0 - currentAos.
        SET aosError TO MAX(
            0 - settings["aosErrMax"], MIN(settings["aosErrMax"], aosError)
        ).
    }
    SET RNT_YAW_GATED_PREV TO FALSE.

    LOCAL cF IS SHIP:FACING:FOREVECTOR.
    LOCAL cT IS SHIP:FACING:TOPVECTOR.
    LOCAL cS IS SHIP:FACING:STARVECTOR.
    LOCAL rateP IS VDOT(SHIP:ANGULARVEL, cS) * 180 / CONSTANT:PI.
    LOCAL rateY IS VDOT(SHIP:ANGULARVEL, cT) * 180 / CONSTANT:PI.
    LOCAL rateR IS VDOT(SHIP:ANGULARVEL, cF) * 180 / CONSTANT:PI.

    // 三通道 PIDLOOP。PID 内部误差 = SETPOINT - input；传 0-error 使内部
    // 误差等于原误差（与 landing.ks 的写法一致）。输出再乘直接 SHIP:CONTROL
    // 的 plant 符号（pitchSign/yawSign/rollSign），最后再限幅一次。
    LOCAL aoaOver90 IS (aoaUnsigned > 90).
    LOCAL invalidNow IS FALSE.
    IF cmd:HASKEY("valid") {
        IF NOT cmd["valid"] { SET invalidNow TO TRUE. }
    }
    IF (aoaOver90 AND NOT RNT_AOA_OVER90)
        OR ((NOT aoaOver90) AND RNT_AOA_OVER90)
        OR (invalidNow AND NOT RNT_INVALID_PREV)
        OR ((NOT invalidNow) AND RNT_INVALID_PREV) {
        rnt_pid_init(settings).
    }
    SET RNT_AOA_OVER90 TO aoaOver90.
    SET RNT_INVALID_PREV TO invalidNow.

    LOCAL pidP IS RNT_PID_P:UPDATE(TIME:SECONDS, 0 - aoaError).
    LOCAL pidY IS RNT_PID_Y:UPDATE(TIME:SECONDS, 0 - aosError).
    LOCAL pidR IS RNT_PID_R:UPDATE(TIME:SECONDS, 0 - bankError).
    // D 项放在测量角速度上，而不是误差导数：目标 AoA/bank 本身在按速率
    // 平滑，误差导数会把目标速率当成“需要额外输出”，造成过冲。
    SET pidP TO pidP + settings["pitchKd"] * rateP.
    SET pidY TO pidY - settings["yawKd"] * rateY.
    SET pidR TO pidR + settings["rollKd"] * rateR.
    IF NOT bankValid { SET pidR TO 0. }

    LOCAL pitchOut IS settings["pitchSign"] * pidP.
    LOCAL yawOut IS settings["yawSign"] * pidY.
    LOCAL rollOut IS settings["rollSign"] * pidR.
    SET pitchOut TO MAX(
        settings["pitchMin"], MIN(settings["pitchMax"], pitchOut)
    ).
    SET yawOut TO MAX(
        settings["yawMin"], MIN(settings["yawMax"], yawOut)
    ).
    SET rollOut TO MAX(
        settings["rollMin"], MIN(settings["rollMax"], rollOut)
    ).

    // 直接原生混控：pitch/yaw/roll 都写 SHIP:CONTROL。
    SET SHIP:CONTROL:PITCH TO pitchOut.
    SET SHIP:CONTROL:YAW TO yawOut.
    SET SHIP:CONTROL:ROLL TO rollOut.

    LOCAL attErr IS MAX(
        ABS(aoaError), MAX(ABS(bankError), ABS(aosError))
    ).

    LOCAL result IS LEXICON(
        "build", RNT_BUILD,
        "ok", TRUE,
        "reason", "",
        "pitch", pitchOut,
        "yaw", yawOut,
        "roll", rollOut,
        "pidP", pidP,
        "pidY", pidY,
        "pidR", pidR,
        "pMin", settings["pitchMin"],
        "pMax", settings["pitchMax"],
        "sgnP", settings["pitchSign"],
        "sgnY", settings["yawSign"],
        "sgnR", settings["rollSign"],
        // 旧探针 HUD 兼容键；四翼混控已停用，不再有意义。
        "sgnWP", settings["wingPitchSign"],
        "sgnWY", settings["wingYawSign"],
        "sgnWR", settings["wingRollSign"],
        "angles", LEXICON(),
        "mixScale", 1,
        "appliedAoa", RNT_APPLIED_AOA,
        "appliedBank", RNT_APPLIED_BANK,
        "errAoa", aoaError,
        "errBank", bankError,
        "errAos", 0 - currentAos,
        "errHeading", aosError,
        "yawGated", FALSE,
        "errP", aoaError,
        "errY", aosError,
        "errR", bankError,
        "farAoa", far["aoa"],
        "aoaGeomSigned", aoaGeomSigned,
        "aoaUnsigned", aoaUnsigned,
        "farBank", currentBank,
        "bodyBank", bodyBank,
        "farAos", currentAos,
        "bankValid", bankValid,
        "liftAccel", far["liftAccel"],
        "aosValid", aosValid,
        "attErr", attErr,
        "eUpDotUp", -2,
        "rateP", rateP,
        "rateY", rateY,
        "rateR", rateR,
        "targetAoA", targetAoa,
        "targetBank", targetBank,
        "targetHeading", targetHeading,
        "currentAoA", currentAoa,
        "currentBank", currentBank,
        "currentHeading", currentHeading
    ).
    SET RNT_LAST_CONTROL TO result.
    RETURN result.
}

// 释放：zero 三轴 + NEUTRALIZE，恢复原生襟翼原状态，回读校验。
FUNCTION rnt_control_release {
    SET SHIP:CONTROL:PITCH TO 0.
    SET SHIP:CONTROL:YAW TO 0.
    SET SHIP:CONTROL:ROLL TO 0.
    SET SHIP:CONTROL:NEUTRALIZE TO TRUE.

    // release 会清空全局列表，先留一份引用用于回读校验。
    LOCAL captured IS RNT_NATIVE_FLAPS.
    LOCAL released IS rnt_native_flaps_release().
    WAIT 0.2.

    LOCAL stuck IS 0.
    FOR targetModule IN SHIP:MODULESNAMED("SEPFlapTarget") {
        IF targetModule:HASFIELD("Control Enabled") {
            IF targetModule:GETFIELD("Control Enabled") {
                SET stuck TO stuck + 1.
            }
        }
    }

    LOCAL mismatch IS 0.
    FOR entry IN captured {
        LOCAL sepModule IS entry["module"].
        IF entry:HASKEY("deployField") {
            IF sepModule:HASFIELD(entry["deployField"]) {
                IF sepModule:GETFIELD(entry["deployField"])
                    <> entry["deploy"] {
                    SET mismatch TO mismatch + 1.
                }
            }
        }
        IF entry:HASKEY("ignorePitchField") {
            IF sepModule:HASFIELD(entry["ignorePitchField"]) {
                IF sepModule:GETFIELD(entry["ignorePitchField"])
                    <> entry["ignorePitch"] {
                    SET mismatch TO mismatch + 1.
                }
            }
        }
        IF entry:HASKEY("ignoreYawField") {
            IF sepModule:HASFIELD(entry["ignoreYawField"]) {
                IF sepModule:GETFIELD(entry["ignoreYawField"])
                    <> entry["ignoreYaw"] {
                    SET mismatch TO mismatch + 1.
                }
            }
        }
        IF entry:HASKEY("ignoreRollField") {
            IF sepModule:HASFIELD(entry["ignoreRollField"]) {
                IF sepModule:GETFIELD(entry["ignoreRollField"])
                    <> entry["ignoreRoll"] {
                    SET mismatch TO mismatch + 1.
                }
            }
        }
    }

    SET RNT_CTL_READY TO FALSE.
    rnt_control_reset().
    LOCAL okNow IS (stuck = 0) AND (mismatch = 0).
    RETURN LEXICON(
        "ok", okNow,
        "released", released,
        "stuck", stuck,
        "mismatch", mismatch
    ).
}

FUNCTION rnt_log {
    PARAMETER params.
    PARAMETER logText.

    IF params:HASKEY("logPath") {
        LOCAL logTarget IS params["logPath"].
        IF logTarget <> "" {
            LOG logText TO logTarget.
        }
    }
}

FUNCTION rnt_run_fail {
    PARAMETER failMessage.

    RETURN LEXICON(
        "ok", FALSE,
        "reason", failMessage,
        "handoverClean", FALSE,
        "handoverMiss", -1,
        "crossRange", -1,
        "agl", -1,
        "verticalSpeed", 0,
        "guidanceCount", 0,
        "controlCount", 0,
        "release", LEXICON("ok", FALSE, "released", 0, "stuck", -1),
        "last", LEXICON()
    ).
}

// 完整闭环：预测 + 控制 + 释放。探针调用这个；boot/main 后续也可用。
FUNCTION rnt_run {
    PARAMETER params.
    PARAMETER targetContext.

    rnt_reset().
    WAIT UNTIL SHIP:UNPACKED.

    IF (SHIP:STATUS = "LANDED") OR (SHIP:STATUS = "SPLASHED")
        OR (SHIP:STATUS = "PRELAUNCH") {
        RETURN rnt_run_fail("bad status: " + SHIP:STATUS).
    }

    LOCAL settings IS rnt_settings(params).
    IF NOT settings["signCalibrated"] {
        RETURN rnt_run_fail("sign calibration not confirmed").
    }
    IF NOT targetContext:HASKEY("ok") {
        RETURN rnt_run_fail("no target").
    }
    IF NOT targetContext["ok"] {
        RETURN rnt_run_fail(targetContext["reason"]).
    }
    LOCAL cap IS pr_far_capabilities().
    IF NOT cap["ok"] {
        RETURN rnt_run_fail(cap["reason"]).
    }

    LOCAL initResult IS rnt_control_init(params).
    IF NOT initResult["ok"] {
        RETURN rnt_run_fail(initResult["reason"]).
    }
    SET settings TO initResult["settings"].
    rnt_log(params, "control init flaps=" + initResult["flaps"]).

    LOCAL state0 IS pr_ship_state(settings).
    IF state0["agl"] <= settings["armAGLMin"] {
        rnt_control_release().
        RETURN rnt_run_fail("too low to arm").
    }

    LOCAL armTime IS TIME:SECONDS + settings["armDelay"].
    UNTIL TIME:SECONDS >= armTime { WAIT 0. }

    LOCAL result IS LEXICON(
        "aoaCmd", 60, "bankCmd", 0, "agl", state0["agl"],
        "verticalSpeed", 0, "predictSeconds", 0, "handoverMiss", -1,
        "crossRange", -1, "valid", FALSE, "reason", "no guidance yet",
        "bankActual", -1
    ).
    LOCAL nextGuid IS TIME:SECONDS.
    LOCAL nextCtl IS TIME:SECONDS.
    LOCAL nextAglCheck IS TIME:SECONDS.
    LOCAL releaseReason IS "".
    LOCAL handoverClean IS FALSE.
    LOCAL controlFails IS 0.
    LOCAL guidanceCount IS 0.
    LOCAL controlCount IS 0.

    UNTIL FALSE {
        IF (SHIP:STATUS = "LANDED") OR (SHIP:STATUS = "SPLASHED") {
            SET releaseReason TO "landed".
            BREAK.
        }
        // 两次预测之间也检查 600 m 门限，避免 release 被预测间隔拖晚。
        IF TIME:SECONDS >= nextAglCheck {
            LOCAL lowState IS pr_ship_state(settings).
            IF (lowState["agl"] <= settings["handoverAGL"])
                AND (lowState["verticalSpeed"] < 0) {
                SET result["agl"] TO lowState["agl"].
                SET result["verticalSpeed"] TO lowState["verticalSpeed"].
                SET handoverClean TO FALSE.
                SET releaseReason TO "handover-agl".
                BREAK.
            }
            SET nextAglCheck TO TIME:SECONDS + 0.5.
        }

        IF TIME:SECONDS >= nextGuid {
            SET result TO rnt_step(settings, targetContext).
            SET guidanceCount TO guidanceCount + 1.
            LOCAL waitGuid IS MAX(
                settings["guidancePeriod"],
                settings["guidanceDuty"] * result["predictSeconds"]
            ).
            SET nextGuid TO TIME:SECONDS + waitGuid.
            SET nextCtl TO TIME:SECONDS.

            LOCAL ctlNow IS RNT_LAST_CONTROL.
            LOCAL appliedAoa IS -1.
            LOCAL appliedBank IS -1.
            LOCAL attErr IS -1.
            LOCAL pidPNow IS 0.
            LOCAL pidYNow IS 0.
            LOCAL pidRNow IS 0.
            LOCAL pNow IS -9.
            LOCAL yNow IS -9.
            LOCAL rNow IS -9.
            LOCAL bankValidNow IS FALSE.
            LOCAL liftNow IS 0.
            LOCAL ratePNow IS 0.
            LOCAL rateRNow IS 0.
            LOCAL aoaUNow IS -1.
            IF ctlNow:HASKEY("appliedAoa") {
                SET appliedAoa TO ctlNow["appliedAoa"].
                SET appliedBank TO ctlNow["appliedBank"].
                SET attErr TO ctlNow["attErr"].
                SET pNow TO ctlNow["pitch"].
                SET yNow TO ctlNow["yaw"].
                SET rNow TO ctlNow["roll"].
                IF ctlNow:HASKEY("pidP") {
                    SET pidPNow TO ctlNow["pidP"].
                    SET pidYNow TO ctlNow["pidY"].
                    SET pidRNow TO ctlNow["pidR"].
                }
                IF ctlNow:HASKEY("bankValid") {
                    SET bankValidNow TO ctlNow["bankValid"].
                }
                IF ctlNow:HASKEY("liftAccel") {
                    SET liftNow TO ctlNow["liftAccel"].
                }
                IF ctlNow:HASKEY("rateP") {
                    SET ratePNow TO ctlNow["rateP"].
                }
                IF ctlNow:HASKEY("rateR") {
                    SET rateRNow TO ctlNow["rateR"].
                }
                IF ctlNow:HASKEY("aoaUnsigned") {
                    SET aoaUNow TO ctlNow["aoaUnsigned"].
                }
            }
            LOCAL hud IS "RNT t=" + ROUND(TIME:SECONDS, 1)
                + " AGL=" + ROUND(result["agl"], 1)
                + " VS=" + ROUND(result["verticalSpeed"], 1)
                + " M=" + ROUND(result["mach"], 2)
                + " aoaF=" + ROUND(result["aoa"], 1)
                + " aoaG=" + ROUND(result["aoaGeom"], 1)
                + " aoaU=" + ROUND(aoaUNow, 1)
                + " cmd=" + ROUND(result["aoaCmd"], 1)
                + "/" + ROUND(result["bankCmd"], 1)
                + " app=" + ROUND(appliedAoa, 1)
                + "/" + ROUND(appliedBank, 1)
                + " bank=" + ROUND(result["bankActual"], 1)
                + " err=" + ROUND(attErr, 1)
                + " bv=" + rnt_bool(bankValidNow)
                + " lift=" + ROUND(liftNow, 3)
                + " wP=" + ROUND(ratePNow, 1)
                + " wR=" + ROUND(rateRNow, 1)
                + " hdgT=" + ROUND(result["targetHeading"], 1)
                + " pid=" + ROUND(pidPNow, 2)
                + "/" + ROUND(pidYNow, 2)
                + "/" + ROUND(pidRNow, 2)
                + " p/y/r=" + ROUND(pNow, 2)
                + "/" + ROUND(yNow, 2)
                + "/" + ROUND(rNow, 2)
                + " rangeErr=" + ROUND(result["rangeError"], 0)
                + " rGo=" + ROUND(result["rangeToGo"], 0)
                + " bs=" + result["bankSign"]
                + " bCross=" + ROUND(result["bankCross"], 2)
                + " pred=" + ROUND(result["predictSeconds"], 2)
                + " n=" + result["predictions"]
                + " skip=" + rnt_bool(result["budgetSkip"])
                + " valid=" + rnt_bool(result["valid"])
                + " miss=" + ROUND(result["handoverMiss"], 0)
                + " cross=" + ROUND(result["crossRange"], 0)
                + " reason='" + result["reason"] + "'".
            PRINT hud.
            rnt_log(params, hud).

            IF result["handoverReady"] {
                SET handoverClean TO TRUE.
                SET releaseReason TO "handover".
                BREAK.
            }
            IF (result["agl"] <= settings["handoverAGL"])
                AND (result["verticalSpeed"] < 0) {
                SET handoverClean TO FALSE.
                SET releaseReason TO "handover-agl".
                BREAK.
            }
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
            SET controlCount TO controlCount + 1.
        }
        WAIT 0.
    }

    LOCAL rel IS rnt_control_release().
    LOCAL summary IS LEXICON(
        "ok", rel["ok"],
        "reason", releaseReason,
        "handoverClean", handoverClean,
        "handoverMiss", result["handoverMiss"],
        "crossRange", result["crossRange"],
        "agl", result["agl"],
        "verticalSpeed", result["verticalSpeed"],
        "guidanceCount", guidanceCount,
        "controlCount", controlCount,
        "release", rel,
        "last", result
    ).
    LOCAL summaryLine IS "RNT done reason=" + releaseReason
        + " clean=" + rnt_bool(handoverClean)
        + " miss=" + ROUND(result["handoverMiss"], 0)
        + " AGL=" + ROUND(result["agl"], 1)
        + " released=" + rel["released"]
        + " stuck=" + rel["stuck"]
        + " mismatch=" + rel["mismatch"]
        + " guid=" + guidanceCount
        + " ctl=" + controlCount.
    PRINT summaryLine.
    rnt_log(params, summaryLine).
    RETURN summary.
}
