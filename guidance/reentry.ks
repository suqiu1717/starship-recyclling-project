// 再入段制导：FAR + 3DOF 数值预测的 AoA/bank 预测-校正 + 闭环姿态控制。
//
// 无加载副作用；不锁油门。预测-only 探针只调用 rnt_step；
// 控制探针调用 rnt_control_init / rnt_control_step / rnt_control_release，
// 或直接用 rnt_run 跑完整闭环。
//
// 控制执行：预测器给出 targetAoA/targetBank，换算成 Euler pitch/roll/heading，
// 组目标姿态后 LOCK STEERING，由 kOS steering manager 驱动原生舵面 +
// 反作用轮（不再直接写 SHIP:CONTROL，也不再使用 lib/ctl_wing.ks 四翼混控）。
// 当前 AoA < steerBankAoaMin(80°) 时 targetRoll=0；>=80° 才允许 bank。
// 旧的直接 PID 版本已归档到 archive/pid_control_2026-12-01/。
//
// 名字前缀 rnt_ / RNT_，避开 landing 的 lts_/LTS_ 和 predict 的 pr_/PR_。

GLOBAL RNT_READY IS FALSE.
GLOBAL RNT_BANK_MAG IS 60.
GLOBAL RNT_BANK_SIGN IS 1.
GLOBAL RNT_ALPHA_BIAS IS 0.
GLOBAL RNT_PREV_BANK IS 0.
GLOBAL RNT_PREV_RANGE_ERR IS 0.
GLOBAL RNT_HAS_PREV IS FALSE.
GLOBAL RNT_JUMP_HOLD_COUNT IS 0.
GLOBAL RNT_CYCLE IS 0.

// 原生襟翼接管时捕获的原始状态：LIST of LEXICON(module/deploy/ignore*).
GLOBAL RNT_NATIVE_FLAPS IS LIST().
GLOBAL RNT_NATIVE_FLAPS_OK IS FALSE.
GLOBAL RNT_CTL_READY IS FALSE.
GLOBAL RNT_CMD_INIT IS FALSE.
GLOBAL RNT_APPLIED_AOA IS 0.
GLOBAL RNT_APPLIED_BANK IS 0.
GLOBAL RNT_LAST_CTL_TIME IS 0.
GLOBAL RNT_LAST_CONTROL IS LEXICON().
GLOBAL RNT_STEER_TARGET IS V(0, 0, 0).
GLOBAL RNT_STEER_LOCKED IS FALSE.
GLOBAL RNT_PREENTRY_LOCKED IS FALSE.
GLOBAL RNT_PREENTRY_VECTOR IS 0.

// 构建标记：用来确认运行时加载的是当前文件（RUNONCEPATH 可能缓存旧版）。
GLOBAL RNT_BUILD IS "".
GLOBAL RNT_EAST IS V(0, 0, 0).
GLOBAL RNT_EAST_TIME IS -100.
GLOBAL RNT_LAST_BANK_CMD IS 60.
SET RNT_BUILD TO "v60".

FUNCTION rnt_defaults {
    RETURN LEXICON(
        "guidancePeriod", 2,
        "guidanceDuty", 2.0,
        "predictBudget", 0.85,
        "refLookahead", 2,
        "predictGround", TRUE,
        // 高空段可选：跨音速区细步长 + 预测跳变保持。entry/lowalt 默认关闭。
        "fineTransonicStep", FALSE,
        "fineStepAGLMin", 20000,
        "fineStepAGLMax", 40000,
        "fineStep", 1.0,
        "predictionJumpLimit", 0,
        "predictionJumpHoldMax", 1,
        "predictionJumpAGLMin", 0,
        "predictionJumpAGLMax", 999999,
        "handoverAGL", 600,
        "handoverMissMax", 200,
        "bankMin", 0,
        "bankMax", 85,
        "bankInitial", 60,
        "bankRate", 5,
        "rangeGain", 0.00002,
        "rangeTol", 2000,
        // TRUE 时 rangeError/crossRange 用预测落点相对目标、按当前速度方向投影
        // 的速度基准；FALSE 保持旧版“当前→目标”大圆基准。
        "velocityErrorFrame", FALSE,
        "lateralDeadband", 5000,
        "crossBankGain", -0.00005,
        "footprintEvery", 10,
        "alphaMach", LIST(0, 1, 5, 10, 20, 40),
        "alphaDeg", LIST(20, 30, 45, 60, 70, 70),
        "alphaBiasMax", 8,
        // 负向 bias 限幅（负值）；v65 之后用于只提高高 Mach 正 AoA 上限，
        // 不把中低 Mach 的负向权限一起放大。
        "alphaBiasMin", -8,
        "alphaBiasRate", 1,
        // +1：过冲降 AoA（当前 modelAoA 局部 test 的符号）；
        // -1：过冲抬 AoA（旧符号，2026-12-20 v63 后做 A/B 用）。
        "alphaBiasSign", 1,
        // 低 Mach 保护：Mach < lowMachAoaMach 时 AoA 指令不低于
        // lowMachAoaMin。v64 旧符号在 M≈1.7 把指令压到 ~20° 后姿态失稳；
        // 先取 Mach<2.5、下限 40°，避免指令低于可实现 AoA。
        "lowMachAoaMach", 2.5,
        "lowMachAoaMin", 40,
        // entry 全段小幅横向控制：只用小偏航，不动 bank 射程/alphaBias。
        "lowMachLateralGain", -0.00015,
        "lowMachLateralYawMax", 4,
        "lowMachLateralDeadband", 1000,
        // 通用阶段交接门限：handoverSpeed=0 关闭；非零时在速度低于该值、
        // AGL 高于 handoverAGLMin 时结束 entry（v9 起速度交接不再要求下沉）。
        // 具体阶段交接由调用方决定；handoverKeepControl=TRUE 时交接时不释放控制。
        "handoverSpeed", 0,
        "handoverAGLMin", 0,
        "handoverKeepControl", FALSE,
        // 预测器按 AoA 命令改气动；FALSE 回到旧版（aoaCmd 不进气动）。
        "modelAoA", TRUE,
        // SEP 舵面未进入 FAR AEROFORCE 的附加阻力系数（2026-12-20 v62 标定≈1.31）。
        "sepDragFactor", 1.30,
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
        // entry 从该 AGL 以下才开始响应；高于它时只等待，不初始化控制。
        "entryStartAGL", 100000,
        // 150 km 到 entryStartAGL 之间先以速度正向姿态滑行；不启用 entry 预测。
        "preEntryAlignAGL", 150000,
        "aoaMin", 0,
        "aoaMax", 80,
        // 以下为旧直接 PID 版的控制键，已停用；仅为旧探针兼容保留。
        "bankErrMax", 45,
        "rollErrSign", 1,
        "bankAoaMin", 30,
        "bankLiftMin", 1.0,
        // LOCK STEERING：当前 AoA 低于此值时目标 roll/yaw 锁 0。
        "steerBankAoaMin", 80,
        // Euler roll -> FAR bank 方向；hold 测试发现 bank 反向时改成 -1。
        "steerBankSign", 1,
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
        // 已停用：LOCK STEERING 不需要直接 plant 符号标定；键保留兼容旧探针。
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
        "fineTransonicStep", rnt_param(params, defaults, "fineTransonicStep"),
        "fineStepAGLMin", rnt_param(params, defaults, "fineStepAGLMin"),
        "fineStepAGLMax", rnt_param(params, defaults, "fineStepAGLMax"),
        "fineStep", rnt_param(params, defaults, "fineStep"),
        "predictionJumpLimit", rnt_param(params, defaults, "predictionJumpLimit"),
        "predictionJumpHoldMax", rnt_param(params, defaults, "predictionJumpHoldMax"),
        "predictionJumpAGLMin", rnt_param(
            params, defaults, "predictionJumpAGLMin"
        ),
        "predictionJumpAGLMax", rnt_param(
            params, defaults, "predictionJumpAGLMax"
        ),
        "handoverAGL", rnt_param(params, defaults, "handoverAGL"),
        "handoverMissMax", rnt_param(params, defaults, "handoverMissMax"),
        "bankMin", rnt_param(params, defaults, "bankMin"),
        "bankMax", rnt_param(params, defaults, "bankMax"),
        "bankInitial", rnt_param(params, defaults, "bankInitial"),
        "bankRate", rnt_param(params, defaults, "bankRate"),
        "rangeGain", rnt_param(params, defaults, "rangeGain"),
        "rangeTol", rnt_param(params, defaults, "rangeTol"),
        "velocityErrorFrame", rnt_param(params, defaults, "velocityErrorFrame"),
        "lateralDeadband", rnt_param(params, defaults, "lateralDeadband"),
        "crossBankGain", rnt_param(params, defaults, "crossBankGain"),
        "footprintEvery", MAX(1, rnt_param(params, defaults, "footprintEvery")),
        "alphaMach", rnt_param(params, defaults, "alphaMach"),
        "alphaDeg", rnt_param(params, defaults, "alphaDeg"),
        "alphaBiasMax", rnt_param(params, defaults, "alphaBiasMax"),
        "alphaBiasMin", rnt_param(params, defaults, "alphaBiasMin"),
        "alphaBiasRate", rnt_param(params, defaults, "alphaBiasRate"),
        "alphaBiasSign", rnt_param(params, defaults, "alphaBiasSign"),
        "lowMachAoaMach", rnt_param(params, defaults, "lowMachAoaMach"),
        "lowMachAoaMin", rnt_param(params, defaults, "lowMachAoaMin"),
        "lowMachLateralGain", rnt_param(
            params, defaults, "lowMachLateralGain"
        ),
        "lowMachLateralYawMax", rnt_param(
            params, defaults, "lowMachLateralYawMax"
        ),
        "lowMachLateralDeadband", rnt_param(
            params, defaults, "lowMachLateralDeadband"
        ),
        "handoverSpeed", rnt_param(params, defaults, "handoverSpeed"),
        "handoverAGLMin", rnt_param(params, defaults, "handoverAGLMin"),
        "handoverKeepControl", rnt_param(params, defaults, "handoverKeepControl"),
        "modelAoA", rnt_param(params, defaults, "modelAoA"),
        "sepDragFactor", rnt_param(params, defaults, "sepDragFactor"),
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
        "entryStartAGL", rnt_param(params, defaults, "entryStartAGL"),
        "preEntryAlignAGL", rnt_param(params, defaults, "preEntryAlignAGL"),
        "aoaMin", rnt_param(params, defaults, "aoaMin"),
        "aoaMax", rnt_param(params, defaults, "aoaMax"),
        "bankErrMax", rnt_param(params, defaults, "bankErrMax"),
        "rollErrSign", rnt_param(params, defaults, "rollErrSign"),
        "bankAoaMin", rnt_param(params, defaults, "bankAoaMin"),
        "steerBankAoaMin", rnt_param(params, defaults, "steerBankAoaMin"),
        "steerBankSign", rnt_param(params, defaults, "steerBankSign"),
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
    SET RNT_JUMP_HOLD_COUNT TO 0.
    SET RNT_CYCLE TO 0.
}

FUNCTION rnt_control_reset {
    SET RNT_CTL_READY TO FALSE.
    SET RNT_CMD_INIT TO FALSE.
    SET RNT_APPLIED_AOA TO 0.
    SET RNT_APPLIED_BANK TO 0.
    SET RNT_LAST_CTL_TIME TO 0.
    SET RNT_LAST_CONTROL TO LEXICON().
    SET RNT_STEER_TARGET TO V(0, 0, 0).
    SET RNT_STEER_LOCKED TO FALSE.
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

// 速度基准的预测落点误差：预测落点相对目标点的 miss 向量，
// 沿当前空气相对水平速度方向分解。rangeErr 正=越过目标方向，
// crossErr 正=速度方向右侧。
FUNCTION rnt_velocity_error {
    PARAMETER p0.
    PARAMETER targetContext.

    LOCAL tGeo IS targetContext["geo"].
    LOCAL tLat IS tGeo:LAT.
    LOCAL tLng IS tGeo:LNG.
    LOCAL iLat IS p0["endLat"].
    LOCAL iLng IS p0["endLng"].
    LOCAL bodyR IS SHIP:BODY:RADIUS.

    LOCAL dN IS (iLat - tLat) * bodyR * CONSTANT:PI / 180.
    LOCAL dLng IS iLng - tLng.
    UNTIL (dLng >= -180) AND (dLng <= 180) {
        IF dLng > 180 { SET dLng TO dLng - 360. }
        IF dLng < -180 { SET dLng TO dLng + 360. }
    }
    LOCAL dE IS dLng * COS(tLat) * bodyR * CONSTANT:PI / 180.

    LOCAL hVec IS VXCL(UP:FOREVECTOR, SHIP:VELOCITY:SURFACE).
    LOCAL hdg IS 0.
    IF hVec:MAG > 1 {
        SET hdg TO rnt_heading_of(SHIP:VELOCITY:SURFACE).
    } ELSE {
        LOCAL curGeo IS SHIP:GEOPOSITION.
        SET hdg TO pr_int_bearing(
            curGeo:LAT, curGeo:LNG, tLat, tLng
        ).
    }
    LOCAL vN IS COS(hdg).
    LOCAL vE IS SIN(hdg).

    RETURN LEXICON(
        "rangeErr", dN * vN + dE * vE,
        "crossErr", 0 - dN * vE + dE * vN,
        "heading", hdg,
        "miss", SQRT(dN * dN + dE * dE)
    ).
}

// 预测-校正一步（2 s 周期；不锁控制）。
FUNCTION rnt_step {
    PARAMETER params.
    PARAMETER targetContext.

    LOCAL tStart IS TIME:SECONDS.
    LOCAL settings IS rnt_settings(params).
    LOCAL shipState IS pr_ship_state(settings).
    LOCAL far IS pr_far_state().
    LOCAL farOk IS far["ok"].
    LOCAL targetGeo IS SHIP:GEOPOSITION.
    IF targetContext:HASKEY("geo") { SET targetGeo TO targetContext["geo"]. }
    LOCAL targetLat IS targetGeo:LAT.
    LOCAL targetLng IS targetGeo:LNG.
    LOCAL predictions IS 0.
    SET RNT_CYCLE TO RNT_CYCLE + 1.

    LOCAL alphaBase IS rnt_alpha_schedule(settings, far["mach"]).
    LOCAL alphaLow IS settings["aoaMin"].
    IF far["mach"] < settings["lowMachAoaMach"] {
        SET alphaLow TO MIN(
            settings["aoaMax"],
            MAX(alphaLow, settings["lowMachAoaMin"])
        ).
    }
    LOCAL alphaCmd IS MAX(
        alphaLow,
        MIN(settings["aoaMax"], alphaBase + RNT_ALPHA_BIAS)
    ).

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
    LOCAL rangeErrOld IS 0.
    LOCAL crossOld IS p0["crossRange"].
    LOCAL crossControl IS p0["crossRange"].
    LOCAL velocityFrame IS settings["velocityErrorFrame"].
    LOCAL valid IS p0["ok"].
    LOCAL reason IS p0["reason"].
    IF NOT farOk {
        SET valid TO FALSE.
        SET reason TO "FAR data invalid".
    }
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
        SET rangeErrOld TO rangeErr.
        IF velocityFrame {
            LOCAL vErr IS rnt_velocity_error(p0, targetContext).
            SET rangeErr TO vErr["rangeErr"].
            SET crossControl TO vErr["crossErr"].
        }
    }

    // 高空段可选：预测 range 跳变时只冻结 bank/alphaBias 的 range 通道，
    // 不冻结 yaw；valid 仍为 true，让横向修正继续工作。
    LOCAL jumpHold IS FALSE.
    IF (settings["predictionJumpLimit"] > 0) AND RNT_HAS_PREV
        AND p0["ok"] AND attitudeOk
        AND (shipState["agl"] >= settings["predictionJumpAGLMin"])
        AND (shipState["agl"] <= settings["predictionJumpAGLMax"])
        AND (ABS(rangeErr - RNT_PREV_RANGE_ERR)
            > settings["predictionJumpLimit"])
        AND (RNT_JUMP_HOLD_COUNT < settings["predictionJumpHoldMax"]) {
        SET reason TO "prediction range hold".
        SET RNT_JUMP_HOLD_COUNT TO RNT_JUMP_HOLD_COUNT + 1.
        SET jumpHold TO TRUE.
    } ELSE IF settings["predictionJumpLimit"] > 0 {
        SET RNT_JUMP_HOLD_COUNT TO 0.
    }

    // ---- Range: bank 幅度 ----
    IF (p0["ok"]) AND attitudeOk AND valid AND (NOT jumpHold) {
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
    LOCAL crossNow IS crossControl.
    LOCAL crossTerm IS 0.
    IF (p0["ok"]) AND attitudeOk
        AND (ABS(crossNow) > settings["lateralDeadband"]) {
        SET crossTerm TO settings["crossBankGain"] * crossNow.
    }

    // ---- AoA bias ----
    // bank 正常时只在 bank 饱和后慢调；bankMin=bankMax=0 时两个饱和
    // 分支恒成立，alpha bias 就是射程主控制。
    // alphaBiasSign=+1：过冲降 AoA（amp 局部测试的符号，受控高 Mach 测得
    // AoA↑→预测射程↑）；alphaBiasSign=-1：过冲抬 AoA（旧符号）。
    // v63 整段飞行中 +1 没有带来收敛，因此保留开关做同高度 A/B。
    IF settings["alphaBiasSign"] >= 0 {
        IF valid AND attitudeOk AND (NOT jumpHold) AND (RNT_BANK_MAG >= settings["bankMax"] - 0.1)
            AND (rangeErr > settings["rangeTol"]) {
            SET RNT_ALPHA_BIAS TO MAX(
                settings["alphaBiasMin"],
                RNT_ALPHA_BIAS - settings["alphaBiasRate"]
            ).
        } ELSE IF valid AND attitudeOk AND (NOT jumpHold)
            AND (RNT_BANK_MAG <= settings["bankMin"] + 0.1)
            AND (rangeErr < 0 - settings["rangeTol"]) {
            SET RNT_ALPHA_BIAS TO MIN(
                settings["alphaBiasMax"],
                RNT_ALPHA_BIAS + settings["alphaBiasRate"]
            ).
        }
    } ELSE {
        IF valid AND attitudeOk AND (NOT jumpHold) AND (RNT_BANK_MAG >= settings["bankMax"] - 0.1)
            AND (rangeErr > settings["rangeTol"]) {
            SET RNT_ALPHA_BIAS TO MIN(
                settings["alphaBiasMax"],
                RNT_ALPHA_BIAS + settings["alphaBiasRate"]
            ).
        } ELSE IF valid AND attitudeOk AND (NOT jumpHold)
            AND (RNT_BANK_MAG <= settings["bankMin"] + 0.1)
            AND (rangeErr < 0 - settings["rangeTol"]) {
            SET RNT_ALPHA_BIAS TO MAX(
                settings["alphaBiasMin"],
                RNT_ALPHA_BIAS - settings["alphaBiasRate"]
            ).
        }
    }
    // bias 刚更新；本周期就把新 AoA 命令交给控制环，不等下一轮预测。
    SET alphaCmd TO MAX(
        alphaLow,
        MIN(settings["aoaMax"], alphaBase + RNT_ALPHA_BIAS)
    ).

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
        "sideslip", far["sideslip"],
        "rangeToGo", p0["rangeToGo"],
        "rangeError", rangeErr,
        "rangeErrorOld", rangeErrOld,
        "handoverMiss", p0["handoverMiss"],
        "crossRange", crossControl,
        "crossRangeOld", crossOld,
        "velocityErrorFrame", velocityFrame,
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

    // 先解除 SAS 和可能残留的 raw 控制；不要写三轴输入，交给 steering lock。
    SAS OFF.
    SET SHIP:CONTROL:NEUTRALIZE TO TRUE.
    SET SHIP:CONTROL:PITCHTRIM TO 0.
    SET SHIP:CONTROL:YAWTRIM TO 0.
    SET SHIP:CONTROL:ROLLTRIM TO 0.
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

// ---------------------------------------------------------------------------
// LOCK STEERING 控制（2026-12-01 起）
// predictor -> targetAoA/targetBank -> Euler pitch/roll/heading -> LOCK STEERING
// 当前 AoA < steerBankAoaMin(80°) 时 targetRoll=0、yaw 不偏转；>=80° 才控 bank。
// ---------------------------------------------------------------------------

// v60：150 km 到 entryStartAGL 之间，机头指向速度正向（地面相对速度）。
// 该阶段不做 FAR entry 预测，也不初始化 entry 舵面控制。
FUNCTION rnt_preentry_target {
    LOCAL vSurface IS SHIP:VELOCITY:SURFACE.
    IF vSurface:MAG < 1 { RETURN SHIP:FACING. }
    LOCAL vDir IS vSurface:NORMALIZED.
    LOCAL topRef IS VXCL(vDir, UP:FOREVECTOR).
    IF topRef:MAG < 0.000001 {
        SET topRef TO VXCL(vDir, NORTH:FOREVECTOR).
    }
    IF topRef:MAG < 0.000001 {
        SET topRef TO VXCL(vDir, SHIP:FACING:TOPVECTOR).
    }
    RETURN LOOKDIRUP(vDir, topRef:NORMALIZED).
}

FUNCTION rnt_preentry_start {
    SAS OFF.
    RCS ON.
    SET RNT_PREENTRY_VECTOR TO rnt_preentry_target().
    LOCK STEERING TO RNT_PREENTRY_VECTOR.
    SET RNT_PREENTRY_LOCKED TO TRUE.
}

FUNCTION rnt_preentry_update {
    IF RNT_PREENTRY_LOCKED {
        SET RNT_PREENTRY_VECTOR TO rnt_preentry_target().
    }
}

FUNCTION rnt_preentry_stop {
    IF RNT_PREENTRY_LOCKED {
        UNLOCK STEERING.
        SET RNT_PREENTRY_LOCKED TO FALSE.
    }
}

FUNCTION rnt_control_init {
    PARAMETER params.

    LOCAL settings IS rnt_settings(params).
    // 重入 init 时先解除 preentry 和旧 steering lock。
    rnt_preentry_stop().
    // 重入 init 时先解除旧 lock，再清内部状态。
    IF RNT_STEER_LOCKED {
        UNLOCK STEERING.
    }
    rnt_control_reset().

    SAS OFF.
    SET SHIP:CONTROL:NEUTRALIZE TO TRUE.
    SET SHIP:CONTROL:PITCHTRIM TO 0.
    SET SHIP:CONTROL:YAWTRIM TO 0.
    SET SHIP:CONTROL:ROLLTRIM TO 0.

    LOCAL flapResult IS rnt_native_flaps_init().
    IF NOT flapResult["ok"] {
        RETURN LEXICON(
            "ok", FALSE, "reason", flapResult["reason"], "settings", settings
        ).
    }

    // 先锁定当前朝向，控制环每 tick 更新 RNT_STEER_TARGET。
    SET RNT_STEER_TARGET TO SHIP:FACING.
    LOCK STEERING TO RNT_STEER_TARGET.
    SET RNT_STEER_LOCKED TO TRUE.
    SET RNT_CTL_READY TO TRUE.
    RETURN LEXICON(
        "ok", TRUE, "reason", "",
        "settings", settings,
        "flaps", flapResult["reason"]
    ).
}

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

    LOCAL foreNow IS SHIP:FACING:FOREVECTOR.
    LOCAL aoaUnsigned IS VANG(foreNow, vRel).
    LOCAL currentHeading IS rnt_heading_of(foreNow).

    LOCAL far IS pr_far_state().
    LOCAL currentBank IS 0.
    LOCAL farAos IS 0.
    LOCAL liftNow IS 0.
    IF far["ok"] {
        SET currentBank TO far["bank"].
        SET farAos TO far["sideslip"].
        SET liftNow TO far["liftAccel"].
    }

    LOCAL targetAoa IS cmd["aoaCmd"].
    IF cmd:HASKEY("targetAoA") { SET targetAoa TO cmd["targetAoA"]. }
    LOCAL targetBank IS cmd["bankCmd"].
    IF cmd:HASKEY("targetBank") { SET targetBank TO cmd["targetBank"]. }

    LOCAL aoaTarget IS MAX(
        settings["aoaMin"], MIN(settings["aoaMax"], targetAoa)
    ).
    LOCAL bankTarget IS MAX(
        0 - settings["bankMax"], MIN(settings["bankMax"], targetBank)
    ).

    IF NOT RNT_CMD_INIT {
        SET RNT_APPLIED_AOA TO aoaUnsigned.
        SET RNT_APPLIED_BANK TO bankTarget.
        SET RNT_LAST_CTL_TIME TO TIME:SECONDS.
        SET RNT_CMD_INIT TO TRUE.
    } ELSE {
        LOCAL dt IS MAX(0.001, TIME:SECONDS - RNT_LAST_CTL_TIME).
        SET dt TO MIN(settings["ctlSlewDtMax"], dt).
        SET RNT_APPLIED_AOA TO rnt_approach(
            RNT_APPLIED_AOA, aoaTarget, settings["cmdAoaRate"] * dt
        ).
        LOCAL bankDelta IS rnt_wrap180(bankTarget - RNT_APPLIED_BANK).
        LOCAL bankStep IS settings["cmdBankRate"] * dt.
        SET bankDelta TO MAX(0 - bankStep, MIN(bankStep, bankDelta)).
        SET RNT_APPLIED_BANK TO rnt_wrap180(
            RNT_APPLIED_BANK + bankDelta
        ).
        SET RNT_LAST_CTL_TIME TO TIME:SECONDS.
    }

    // Euler 目标：pitch = 速度倾角 + AoA，roll = bank（AoA<80 时锁 0），
    // heading = 速度水平方向。yaw 不做额外偏移。
    LOCAL sinGamma IS VDOT(vRel, UP:FOREVECTOR) / vRel:MAG.
    SET sinGamma TO MAX(-1, MIN(1, sinGamma)).
    LOCAL gamma IS ARCSIN(sinGamma).
    // 初始 appliedAoA 可能来自已翻滚的实测 AoA（>90°）；把目标俯仰限在
    // ±89°，避免 HEADING 越过天顶后姿态目标翻到反方向。
    LOCAL targetPitch IS MAX(
        -89, MIN(89, gamma + RNT_APPLIED_AOA)
    ).
    LOCAL targetRoll IS 0.
    IF aoaUnsigned >= settings["steerBankAoaMin"] {
        SET targetRoll TO settings["steerBankSign"] * RNT_APPLIED_BANK.
    }
    IF cmd:HASKEY("rollTrim") {
        SET targetRoll TO targetRoll + cmd["rollTrim"].
    }
    IF cmd:HASKEY("disableRoll") {
        IF cmd["disableRoll"] { SET targetRoll TO 0. }
    }
    LOCAL yawOffset IS 0.
    IF cmd:HASKEY("yawCmd") { SET yawOffset TO cmd["yawCmd"]. }
    LOCAL targetHeading IS rnt_wrap180(
        rnt_heading_of(vRel) + yawOffset
    ).

    // kOS 的 HEADING 参数顺序是 HEADING(compass, pitch)，不是 (pitch, compass)。
    LOCAL foreDir IS HEADING(targetHeading, targetPitch).
    LOCAL foreCmd IS foreDir:VECTOR.
    LOCAL rollAxis IS foreCmd.
    LOCAL upRef IS VXCL(foreCmd, UP:FOREVECTOR).
    // rollVelocityRef=TRUE 时，roll=0 的参考改为速度坐标：以速度方向为滚转轴，
    // 顶部参考取“UP 中垂直于速度的分量”，使 roll0 始终对齐速度正向。
    IF cmd:HASKEY("rollVelocityRef") {
        IF cmd["rollVelocityRef"] {
            LOCAL vDir IS vRel:NORMALIZED.
            SET rollAxis TO vDir.
            SET upRef TO VXCL(vDir, UP:FOREVECTOR).
        }
    }
    IF upRef:MAG < 0.000001 {
        SET upRef TO VXCL(foreCmd, NORTH:FOREVECTOR).
    }
    IF upRef:MAG < 0.000001 {
        SET upRef TO VXCL(foreCmd, SHIP:FACING:TOPVECTOR).
    }
    SET upRef TO upRef:NORMALIZED.
    LOCAL topCmd IS (
        ANGLEAXIS(targetRoll, rollAxis) * upRef
    ):NORMALIZED.
    SET RNT_STEER_TARGET TO LOOKDIRUP(foreCmd, topCmd).

    LOCAL attErr IS VANG(foreNow, foreCmd).
    LOCAL result IS LEXICON(
        "build", RNT_BUILD,
        "ok", TRUE,
        "reason", "",
        "steer", RNT_STEER_LOCKED,
        // 兼容旧 HUD 的键；LOCK STEERING 没有直接 p/y/r 输出。
        "pitch", 0, "yaw", 0, "roll", 0,
        "pidP", 0, "pidY", 0, "pidR", 0,
        "angles", LEXICON(), "mixScale", 1,
        "appliedAoa", RNT_APPLIED_AOA,
        "appliedBank", RNT_APPLIED_BANK,
        "errAoa", RNT_APPLIED_AOA - aoaUnsigned,
        "errBank", 0,
        "errHeading", 0,
        "errP", RNT_APPLIED_AOA - aoaUnsigned,
        "errY", 0,
        "errR", 0,
        "targetAoA", RNT_APPLIED_AOA,
        "targetBank", RNT_APPLIED_BANK,
        "targetPitch", targetPitch,
        "targetRoll", targetRoll,
        "targetHeading", targetHeading,
        "yawCmd", yawOffset,
        "currentAoA", aoaUnsigned,
        "currentBank", currentBank,
        "currentHeading", currentHeading,
        "attErr", attErr,
        "bankValid", aoaUnsigned >= settings["steerBankAoaMin"],
        "farBank", currentBank,
        "farAos", farAos,
        "liftAccel", liftNow,
        "rateP", 0, "rateY", 0, "rateR", 0,
        "eUpDotUp", -2,
        "yawGated", FALSE,
        "sgnP", 0, "sgnY", 0, "sgnR", 0
    ).
    SET RNT_LAST_CONTROL TO result.
    RETURN result.
}

FUNCTION rnt_control_release {
    // 先解除 steering lock，再回中并 NEUTRALIZE。
    IF RNT_STEER_LOCKED {
        UNLOCK STEERING.
        SET RNT_STEER_LOCKED TO FALSE.
    }
    SET SHIP:CONTROL:PITCH TO 0.
    SET SHIP:CONTROL:YAW TO 0.
    SET SHIP:CONTROL:ROLL TO 0.
    SET SHIP:CONTROL:NEUTRALIZE TO TRUE.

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

    SET RNT_CTL_READY TO FALSE.
    rnt_control_reset().
    LOCAL releaseOk IS (stuck = 0).
    RETURN LEXICON(
        "ok", releaseOk,
        "released", released,
        "stuck", stuck,
        "mismatch", 0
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

    // v60：150 km 到 entryStartAGL 之间，先以速度正向姿态滑行。
    // entry 本体仍按 entryStartAGL（默认100 km）才开始预测和控制。
    IF settings["entryStartAGL"] > 0 {
        LOCAL preState IS pr_ship_state(settings).
        LOCAL preAlignAgl IS settings["preEntryAlignAGL"].
        IF preAlignAgl > settings["entryStartAGL"] {
            IF preState["agl"] > preAlignAgl {
                rnt_log(
                    params,
                    "entry waiting for pre-align AGL<" + preAlignAgl
                    + " current=" + ROUND(preState["agl"], 1)
                ).
                WAIT UNTIL pr_ship_state(settings)["agl"] <= preAlignAgl.
            }
            IF pr_ship_state(settings)["agl"] >= settings["entryStartAGL"] {
                rnt_preentry_start().
                rnt_log(
                    params,
                    "entry pre-align prograde start AGL="
                    + ROUND(pr_ship_state(settings)["agl"], 1)
                ).
                UNTIL pr_ship_state(settings)["agl"]
                    < settings["entryStartAGL"] {
                    rnt_preentry_update().
                    WAIT 0.5.
                }
                rnt_preentry_stop().
                rnt_log(
                    params,
                    "entry pre-align prograde done AGL="
                    + ROUND(pr_ship_state(settings)["agl"], 1)
                ).
            }
        }
        LOCAL waitState IS pr_ship_state(settings).
        IF waitState["agl"] >= settings["entryStartAGL"] {
            rnt_log(
                params,
                "entry waiting for AGL<" + settings["entryStartAGL"]
                + " current=" + ROUND(waitState["agl"], 1)
            ).
        }
        WAIT UNTIL pr_ship_state(settings)["agl"] < settings["entryStartAGL"].
        LOCAL startedState IS pr_ship_state(settings).
        rnt_log(
            params,
            "entry start AGL=" + ROUND(startedState["agl"], 1)
        ).
    }

    LOCAL initResult IS rnt_control_init(params).
    IF NOT initResult["ok"] {
        RETURN rnt_run_fail(initResult["reason"]).
    }
    SET settings TO initResult["settings"].
    rnt_log(
        params,
        "control init flaps=" + initResult["flaps"]
        + " steerAoaMin=" + settings["steerBankAoaMin"]
        + " steerSign=" + settings["steerBankSign"]
        + " build=" + RNT_BUILD
    ).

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
            IF (settings["handoverSpeed"] > 0)
                AND (SHIP:VELOCITY:SURFACE:MAG < settings["handoverSpeed"])
                AND (lowState["agl"] > settings["handoverAGLMin"]) {
                SET result["agl"] TO lowState["agl"].
                SET result["verticalSpeed"] TO lowState["verticalSpeed"].
                SET releaseReason TO "handover-speed".
                BREAK.
            }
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
            // v27：entry 全段使用小偏航做横向修正，幅度受限；不改变
            // bank/alphaBias 的纵向控制逻辑。
            LOCAL lowMachYawCmd IS 0.
            IF result["valid"]
                AND (ABS(result["crossRange"])
                    > settings["lowMachLateralDeadband"]) {
                SET lowMachYawCmd TO MAX(
                    0 - settings["lowMachLateralYawMax"],
                    MIN(
                        settings["lowMachLateralYawMax"],
                        settings["lowMachLateralGain"] * result["crossRange"]
                    )
                ).
            }
            SET result["yawCmd"] TO lowMachYawCmd.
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
            LOCAL targetPitchNow IS 0.
            LOCAL targetRollNow IS 0.
            LOCAL bankValidNow IS FALSE.
            LOCAL liftNow IS 0.
            LOCAL aoaUNow IS -1.
            LOCAL steerNow IS FALSE.
            IF ctlNow:HASKEY("appliedAoa") {
                SET appliedAoa TO ctlNow["appliedAoa"].
                SET appliedBank TO ctlNow["appliedBank"].
                SET attErr TO ctlNow["attErr"].
                IF ctlNow:HASKEY("targetPitch") {
                    SET targetPitchNow TO ctlNow["targetPitch"].
                }
                IF ctlNow:HASKEY("targetRoll") {
                    SET targetRollNow TO ctlNow["targetRoll"].
                }
                IF ctlNow:HASKEY("bankValid") {
                    SET bankValidNow TO ctlNow["bankValid"].
                }
                IF ctlNow:HASKEY("liftAccel") {
                    SET liftNow TO ctlNow["liftAccel"].
                }
                IF ctlNow:HASKEY("currentAoA") {
                    SET aoaUNow TO ctlNow["currentAoA"].
                }
                IF ctlNow:HASKEY("steer") {
                    SET steerNow TO ctlNow["steer"].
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
                + " bias=" + ROUND(result["aoaBias"], 1)
                + " app=" + ROUND(appliedAoa, 1)
                + "/" + ROUND(appliedBank, 1)
                + " bank=" + ROUND(result["bankActual"], 1)
                + " err=" + ROUND(attErr, 1)
                + " bv=" + rnt_bool(bankValidNow)
                + " lift=" + ROUND(liftNow, 3)
                + " tp=" + ROUND(targetPitchNow, 1)
                + " tr=" + ROUND(targetRollNow, 1)
                + " hdgT=" + ROUND(result["targetHeading"], 1)
                + " steer=" + rnt_bool(steerNow)
                + " rangeErr=" + ROUND(result["rangeError"], 0)
                + " rGo=" + ROUND(result["rangeToGo"], 0)
                + " bs=" + result["bankSign"]
                + " bCross=" + ROUND(result["bankCross"], 2)
                + " lowYaw=" + ROUND(result["yawCmd"], 1)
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

    LOCAL keepControl IS settings["handoverKeepControl"]
        AND ((releaseReason = "handover-speed")
            OR (releaseReason = "handover-agl")).
    LOCAL rel IS LEXICON(
        "ok", TRUE, "released", 0, "stuck", 0, "mismatch", 0,
        "reason", "control kept for next phase"
    ).
    IF NOT keepControl {
        SET rel TO rnt_control_release().
    }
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
