// 再入 LOCK STEERING 探针。
//
// reentry.ks 把预测器的 targetAoA/targetBank 换算成 Euler pitch/roll/heading，
// 组 Direction 后 LOCK STEERING；本探针用来验证姿态收敛和 roll 方向。
//
// 模式：
//   hold   — 有空气：锁定 holdAoa/holdBank（或当前姿态），检查 tp/tr/th、
//            AoA/bank 收敛和释放。
//   flight — 再入段：解析 pad3，调用 rnt_run 跑完整闭环。
//   highalt — entry 在 AGL<55km 交接，再由 guidance/highalt.ks 跑高空段。
//
// hold 测 bank 时，默认 AoA<steerBankAoaMin(80) 会把 targetRoll 锁 0；
// 要测 bank 跟踪，把 RCP_PARAMS["steerBankAoaMin"] 改成 0。
//
// 用法：在活动飞船 kOS 终端（1x 物理、飞船 unpacked）
//   RUNPATH("0:/tools/tests/rcp.ks").
// Ctrl+C 不会自动释放！中断后立刻运行
//   RUNPATH("0:/tools/tests/rcp_release.ks").
//
// 日志：0:/logs/rcp.log

RUNONCEPATH("0:/predict/ship_state.ks").
RUNONCEPATH("0:/predict/far_aero.ks").
RUNONCEPATH("0:/predict/integrator.ks").
RUNONCEPATH("0:/guidance/reentry.ks").
RUNONCEPATH("0:/guidance/highalt.ks").
RUNONCEPATH("0:/guidance/lowalt.ks").
RUNONCEPATH("0:/guidance/landing.ks").
RUNONCEPATH("0:/predict/orbit.ks").

// 构建标记：确认运行时加载的是当前文件。
GLOBAL RCP_BUILD IS "".
SET RCP_BUILD TO "v60".
GLOBAL RCP_CORRIDOR_STEER IS 0.

// hold / flight / highalt / lowalt / corridor
GLOBAL RCP_MODE IS "".
SET RCP_MODE TO "corridor".

GLOBAL RCP_PARAMS IS LEXICON().
SET RCP_PARAMS TO LEXICON(
    "logPath", "0:/logs/rcp.log",
    "paramMark", "v60-preentry-prograde",

    // v59：M1.5 入口走廊测试；只在 corridor 模式使用。
    "deorbitTestDv", 60,
    "deorbitTestPerigee", 89000,
    "deorbitTestEngineTag", "raptor1",
    "deorbitTestTimeout", 300,
    "deorbitTestAlignTimeout", 180,
    "deorbitTestAlignDeg", 2.0,

    // 姿态保持
    "holdMinAGL", 50000,
    "holdMinAirspeed", 1500,
    "holdMinQ", 0.00005,
    // 高高度 bank 权限测试：90 km 起，holdAoa=70、holdBank=20、q 门限下调；
    // steerBankAoaMin=0 让 roll 目标生效；若 FAR bank 方向相反，把
    // steerBankSign 改成 -1 重测。
    "holdAoa", 70,
    "holdUseCurrent", FALSE,
    "holdBank", 20,
    "holdTime", 50,

    // LOCK STEERING：roll 门限；本轮 flight 关闭 bank，保持 roll 锁 0。
    "steerBankAoaMin", 80,
    "steerBankSign", 1,

    // 射程控制试验：bank 全关，让 alpha bias 成为主射程控制。
    // bankMin=bankMax 使现有 alpha bias 饱和分支恒成立；p0/footprint 按 bank=0 预测。
    "bankMin", 0,
    "bankMax", 0,
    "bankInitial", 0,
    "velocityErrorFrame", TRUE,
    "alphaBiasMax", 19,
    "alphaBiasMin", -10,
    "alphaBiasRate", 2,
    // 提高高 Mach AoA 上限到模型/目标俯仰上限：名义 70° + 正 bias 19 → 89°；
    // 负向仍限 -10，保持 v65 的中低 Mach 行为。
    "aoaMax", 90,
    // 旧符号 A/B：+1 为过冲降 AoA；-1 为过冲抬 AoA（旧版）。
    "alphaBiasSign", -1,
    // 低 Mach AoA 下限：避免旧符号欠射时把指令压到 ~20° 导致姿态失稳。
    "lowMachAoaMach", 2.5,
    "lowMachAoaMin", 40,
    "lowMachLateralGain", -0.00015,
    "lowMachLateralYawMax", 4,
    "lowMachLateralDeadband", 1000,
    // entry→transition：速度<3000 且 AGL>20km 交接，AGL<30km 退出；
    // v74 起衔接段沿用 entry 的 Mach 调度 + alpha bias，优先落点预测，不再强制 AoA≈90°。
    "transitionHandoverError", 1000,
    "transitionHandoverMinAGL", 25000,
    "transitionStartAGL", 55000,
    "transitionExitAGL", 35000,
    "transitionGuidancePeriod", 1.5,
    "transitionAoaMin", 0,
    "transitionAoaMax", 90,
    "transitionRangeSign", -1,
    "transitionRangeRate", 1,
    "transitionRangeMax", 19,
    "transitionRangeMin", -10,
    "transitionRangeInitial", 0,
    "transitionYawMax", 35,
    "transitionYawRate", 4,
    "transitionYawGain", 0.006,
    "transitionYawDamp", 0.01,
    "transitionYawSign", -1,
    "transitionYawInitial", 0,
    "transitionYawCrossTol", 500,
    "transitionDisableRoll", FALSE,
    "transitionRollVelocityRef", TRUE,
    "transitionRollGain", 0.5,
    "transitionRollMax", 20,
    "transitionRollSign", 1,
    "transitionKeepControl", FALSE,
    "transitionFineStep", 1.0,
    "transitionFineAGLMin", 20000,
    "transitionFineAGLMax", 40000,
    "transitionPredictionJumpLimit", 12000,
    "transitionPredictionJumpHoldMax", 2,
    "transitionPredictionJumpAGLMin", 25000,
    "transitionPredictionJumpAGLMax", 35000,
    "transitionBank", 0,
    // 低空段：独立控制，35km→600m，AoA≈90基线，roll修横向。
    "lowAltStartAGL", 25000,
    "lowAltExitAGL", 1100,
    "autoLanding", TRUE,
    "lowAltGuidancePeriod", 3,
    "lowAltAoaRate", 1,
    "lowAltAoaBase", 70,
    "lowAltAoaMin", 60,
    "lowAltAoaMax", 88,
    "latAlphaBiasRate", 1,
    "latAlphaBiasMax", 20,
    "latAlphaBiasMin", -15,
    "latRangeTol", 500,
    "latRangeTarget", -150,
    "latRangeBand", 50,
    "latRangeTargetAGL", 10000,
    "latAoaRateMin", 0.2,
    "latYawMax", 90,
    "latYawRate", 2,
    "latYawErrorMax", 35,
    "latYawSlewRate", 5,
    "latYawSign", -1,
    "latYawCrossTol", 500,
    "lowAltBankMax", 20,
    "lowAltCrossGain", -0.001,
    "lowAltCrossDeadband", 1000,
    // v74 取消 AoA≈90 的过渡目标后，不再用虚拟前移瞄准点补偿强制 ramp；
    // entry 与 transition 都直接瞄准真实 pad。需要时再单独调该偏移。
    "entryAimOffset", 0,
    "rangeTol", 2000,
    // 预测器按 AoA 命令改气动（见 predict/integrator.ks modelAoA）。
    "modelAoA", TRUE,
    // SEP 舵面附加阻力（v62 诊断标定）；1.0 可关闭。
    "sepDragFactor", 1.30,

    // 控制/制导
    "guidancePeriod", 2,
    "guidanceDuty", 2.0,
    "predictBudget", 0.85,
    "predictGround", TRUE,
    "crossBankGain", -0.00005,
    "footprintEvery", 30,
    "controlPeriod", 0.05,
    "armDelay", 2,
    "armAGLMin", 800,
    // entry 高于该 AGL 只等待、不初始化控制；低于它才开始。
    "entryStartAGL", 100000,
    "preEntryAlignAGL", 150000,
    "cmdBankRate", 15,
    "cmdAoaRate", 5,
    "ctlSlewDtMax", 0.2,
    "maxControlFail", 20,

    // 目标（与 landing 相同）
    "landingSiteWaypoint", "pad3",
    "altitudeOffset", 0,
    "maxTargetAboveTerrain", 50
).

FUNCTION rcp_bool {
    PARAMETER flag.

    IF flag { RETURN "1". }
    RETURN "0".
}

FUNCTION rcp_log {
    PARAMETER logText.

    IF RCP_PARAMS:HASKEY("logPath") {
        LOCAL logTarget IS RCP_PARAMS["logPath"].
        IF logTarget <> "" {
            LOG logText TO logTarget.
        }
    }
}

FUNCTION rcp_deployed_count {
    LOCAL count IS 0.
    FOR sepModule IN SHIP:MODULESNAMED("ModuleSEPControlSurface") {
        LOCAL deployField IS "".
        IF sepModule:HASFIELD("偏转") {
            SET deployField TO "偏转".
        } ELSE IF sepModule:HASFIELD("#autoLOC_6001333") {
            SET deployField TO "#autoLOC_6001333".
        } ELSE IF sepModule:HASFIELD("deploy") {
            SET deployField TO "deploy".
        } ELSE IF sepModule:HASFIELD("Deploy") {
            SET deployField TO "Deploy".
        } ELSE IF sepModule:HASFIELD("Deflection") {
            SET deployField TO "Deflection".
        }
        IF deployField <> "" {
            IF sepModule:GETFIELD(deployField) {
                SET count TO count + 1.
            }
        }
    }
    RETURN count.
}

// 诊断：四片 SEP 控制面的实际偏角（SEPFlapTarget 的 Actual Angle）。
FUNCTION rcp_flap_angles {
    LOCAL out IS "".
    FOR targetModule IN SHIP:MODULESNAMED("SEPFlapTarget") {
        LOCAL angleNow IS -999.
        IF targetModule:HASFIELD("Actual Angle") {
            SET angleNow TO targetModule:GETFIELD("Actual Angle").
        }
        IF out = "" {
            SET out TO "" + ROUND(angleNow, 1).
        } ELSE {
            SET out TO out + "/" + ROUND(angleNow, 1).
        }
    }
    RETURN out.
}

FUNCTION rcp_flap_names {
    LOCAL out IS "".
    FOR targetModule IN SHIP:MODULESNAMED("SEPFlapTarget") {
        IF out = "" {
            SET out TO targetModule:PART:NAME.
        } ELSE {
            SET out TO out + "," + targetModule:PART:NAME.
        }
    }
    RETURN out.
}

// 诊断：SEP 控制面的 ignoreRoll 字段是否可见、是否仍为 TRUE。
FUNCTION rcp_ignore_roll_state {
    LOCAL found IS 0.
    LOCAL active IS 0.
    FOR sepModule IN SHIP:MODULESNAMED("ModuleSEPControlSurface") {
        LOCAL rollField IS rnt_field_name(
            sepModule, LIST("滚转", "#autoLOC_6001332", "ignoreRoll", "Ignore Roll", "Roll")
        ).
        IF rollField <> "" {
            SET found TO found + 1.
            IF sepModule:GETFIELD(rollField) {
                SET active TO active + 1.
            }
        }
    }
    RETURN LEXICON("found", found, "active", active).
}

FUNCTION rcp_hold {
    LOCAL initResult IS rnt_control_init(RCP_PARAMS).
    IF NOT initResult["ok"] {
        rcp_log("hold init failed: " + initResult["reason"]).
        RETURN.
    }
    LOCAL settings IS initResult["settings"].
    LOCAL st0 IS pr_ship_state(settings).
    LOCAL far0 IS pr_far_state().
    IF st0["agl"] < RCP_PARAMS["holdMinAGL"] {
        rcp_log("hold refused: regime too low (AGL="
            + ROUND(st0["agl"], 0) + " < "
            + RCP_PARAMS["holdMinAGL"] + ")").
        rnt_control_release().
        RETURN.
    }
    IF st0["airSpeed"] < RCP_PARAMS["holdMinAirspeed"] {
        rcp_log("hold refused: airspeed too low ("
            + ROUND(st0["airSpeed"], 0) + ")").
        rnt_control_release().
        RETURN.
    }
    IF SHIP:DYNAMICPRESSURE < RCP_PARAMS["holdMinQ"] {
        rcp_log("hold refused: q too low ("
            + ROUND(SHIP:DYNAMICPRESSURE, 4)
            + " atm); descend to ~65–70 km").
        rnt_control_release().
        RETURN.
    }

    LOCAL cmdAoa IS RCP_PARAMS["holdAoa"].
    LOCAL cmdBank IS RCP_PARAMS["holdBank"].
    IF RCP_PARAMS["holdUseCurrent"] {
        SET cmdAoa TO far0["aoa"].
        SET cmdBank TO far0["bank"].
    }
    IF cmdAoa < 0 { SET cmdAoa TO st0["aoa"]. }
    IF cmdBank < -180 { SET cmdBank TO 0. }

    LOCAL cmd IS LEXICON(
        "aoaCmd", cmdAoa,
        "bankCmd", cmdBank
    ).
    rcp_log("hold start cmd=" + ROUND(cmdAoa, 1)
        + "/" + ROUND(cmdBank, 1)
        + " now=" + ROUND(far0["aoa"], 1)
        + "/" + ROUND(far0["bank"], 1)
        + " aoaU=" + ROUND(st0["aoa"], 1)
        + " deployed=" + rcp_deployed_count()
        + " q=" + ROUND(SHIP:DYNAMICPRESSURE, 4)
        + " steerAoaMin=" + RCP_PARAMS["steerBankAoaMin"]
        + " steerSign=" + RCP_PARAMS["steerBankSign"]
        + " flaps='" + initResult["flaps"] + "'"
        + " time=" + RCP_PARAMS["holdTime"]).
    LOCAL rollState IS rcp_ignore_roll_state().
    rcp_log("hold fields ignoreRollFound=" + rollState["found"]
        + " ignoreRollTrue=" + rollState["active"]).
    rcp_log("hold flaps order=" + rcp_flap_names()).
    rcp_log("hold flaps actual=" + rcp_flap_angles()).

    LOCAL endTime IS TIME:SECONDS + RCP_PARAMS["holdTime"].
    LOCAL nextLog IS TIME:SECONDS.
    LOCAL lastVel IS SHIP:VELOCITY:ORBIT.
    LOCAL lastAccTime IS TIME:SECONDS.
    UNTIL TIME:SECONDS >= endTime {
        LOCAL ctlResult IS rnt_control_step(settings, cmd).
        IF ctlResult["ok"] {
            IF TIME:SECONDS >= nextLog {
                LOCAL stNow IS pr_ship_state(settings).
                LOCAL farNow IS pr_far_state().
                LOCAL topNow IS SHIP:FACING:TOPVECTOR.
                LOCAL refTop IS VXCL(SHIP:FACING:FOREVECTOR, UP:FOREVECTOR).
                LOCAL geoRoll IS 0.
                IF refTop:MAG > 0.000001 {
                    SET refTop TO refTop:NORMALIZED.
                    SET geoRoll TO VANG(topNow, refTop).
                }
                // 机体 top 投影到垂直速度平面的方向（若升力跟随机体法向，
                // 高 AoA 下这应给出比几何滚转更大的有效 bank）。
                LOCAL topBank IS -1.
                IF farNow["ok"] AND (farNow["upDir"]:MAG > 0.5) {
                    LOCAL vHatNow IS farNow["velocity"]:NORMALIZED.
                    LOCAL topPerpNow IS VXCL(vHatNow, topNow).
                    IF topPerpNow:MAG > 0.000001 {
                        SET topPerpNow TO topPerpNow:NORMALIZED.
                        SET topBank TO VANG(topPerpNow, farNow["upDir"]).
                        IF VDOT(topPerpNow, farNow["sideDir"]) < 0 {
                            SET topBank TO 0 - topBank.
                        }
                    }
                }
                // 用轨道速度差分减中心重力，估计总非引力加速度；与 FAR
                // AEROFORCE/mass 对比，可判断 SEP 舵面力是否漏在 FAR 之外。
                LOCAL aTot IS 0.
                LOCAL aFar IS 0.
                LOCAL aAng IS -1.
                LOCAL aLat IS 0.
                LOCAL nowVel IS SHIP:VELOCITY:ORBIT.
                LOCAL dtAcc IS TIME:SECONDS - lastAccTime.
                IF dtAcc > 0.2 {
                    LOCAL aRaw IS (nowVel - lastVel) / dtAcc.
                    LOCAL rNow IS -SHIP:BODY:POSITION.
                    LOCAL gNow IS -1 * SHIP:BODY:MU * rNow / (MAX(1, rNow:MAG) ^ 3).
                    LOCAL aAeroVec IS aRaw - gNow.
                    SET aTot TO aAeroVec:MAG.
                    IF farNow["ok"] {
                        SET aFar TO farNow["aeroAccel"]:MAG.
                        IF (aTot > 0.000001) AND (aFar > 0.000001) {
                            SET aAng TO VANG(aAeroVec, farNow["aeroAccel"]).
                        }
                        IF farNow["sideDir"]:MAG > 0.5 {
                            SET aLat TO VDOT(aAeroVec, farNow["sideDir"]).
                        }
                    }
                    SET lastVel TO nowVel.
                    SET lastAccTime TO TIME:SECONDS.
                }
                rcp_log("hold t=" + ROUND(TIME:SECONDS, 1)
                    + " AGL=" + ROUND(stNow["agl"], 0)
                    + " aoaF=" + ROUND(farNow["aoa"], 1)
                    + " aoaU=" + ROUND(ctlResult["currentAoA"], 1)
                    + " bank=" + ROUND(farNow["bank"], 1)
                    + " topB=" + ROUND(topBank, 1)
                    + " aTot=" + ROUND(aTot, 2)
                    + " aFar=" + ROUND(aFar, 2)
                    + " aAng=" + ROUND(aAng, 1)
                    + " aLat=" + ROUND(aLat, 2)
                    + " hdg=" + ROUND(ctlResult["currentHeading"], 1)
                    + " tp=" + ROUND(ctlResult["targetPitch"], 1)
                    + " tr=" + ROUND(ctlResult["targetRoll"], 1)
                    + " th=" + ROUND(ctlResult["targetHeading"], 1)
                    + " app=" + ROUND(ctlResult["appliedAoa"], 1)
                    + "/" + ROUND(ctlResult["appliedBank"], 1)
                    + " attErr=" + ROUND(ctlResult["attErr"], 1)
                    + " bv=" + rcp_bool(ctlResult["bankValid"])
                    + " q=" + ROUND(SHIP:DYNAMICPRESSURE, 4)
                    + " lift=" + ROUND(ctlResult["liftAccel"], 3)
                    + " steer=" + rcp_bool(ctlResult["steer"])
                    + " deployed=" + rcp_deployed_count()
                    + " gRoll=" + ROUND(geoRoll, 1)
                    + " gStar=" + ROUND(VDOT(topNow, SHIP:FACING:STARVECTOR), 3)
                    + " smAe=" + ROUND(STEERINGMANAGER:ANGLEERROR, 1)
                    + " smRe=" + ROUND(STEERINGMANAGER:ROLLERROR, 1)
                    + " smRo=" + ROUND(STEERINGMANAGER:ROLLPID:OUTPUT * 57.2958, 2)
                    + " smPo=" + ROUND(STEERINGMANAGER:PITCHPID:OUTPUT * 57.2958, 2)
                    + " smRx=" + ROUND(STEERINGMANAGER:ROLLPID:MAXOUTPUT * 57.2958, 2)
                    + " smPx=" + ROUND(STEERINGMANAGER:PITCHPID:MAXOUTPUT * 57.2958, 2)
                    + " ctlR=" + ROUND(SHIP:CONTROL:ROLL, 3)
                    + " flaps=" + rcp_flap_angles()).
                SET nextLog TO TIME:SECONDS + 0.5.
            }
        } ELSE {
            rcp_log("hold ctl failed: " + ctlResult["reason"]).
            SET endTime TO TIME:SECONDS.
        }
        WAIT 0.05.
    }

    LOCAL rel IS rnt_control_release().
    rcp_log("hold release ok=" + rcp_bool(rel["ok"])
        + " released=" + rel["released"]
        + " stuck=" + rel["stuck"]
        + " mismatch=" + rel["mismatch"]).
}

FUNCTION rcp_resolve_target {
    PARAMETER params.

    LOCAL targetName IS params["landingSiteWaypoint"].
    LOCAL found IS 0.
    FOR wp IN ALLWAYPOINTS() {
        IF wp:GEOPOSITION:BODY:NAME = SHIP:BODY:NAME {
            IF wp:NAME = targetName { SET found TO wp. }
        }
    }
    IF found = 0 {
        rcp_log("target waypoint not found: " + targetName).
        RETURN LEXICON("ok", FALSE, "reason", "waypoint not found").
    }

    LOCAL targetGeo IS found:GEOPOSITION.
    LOCAL groundAlt IS targetGeo:TERRAINHEIGHT.
    IF SHIP:BODY:HASOCEAN AND groundAlt < 0 { SET groundAlt TO 0. }
    LOCAL targetAltitude IS MAX(found:ALTITUDE, groundAlt)
        + params["altitudeOffset"].
    IF targetAltitude < groundAlt { SET targetAltitude TO groundAlt. }
    IF (targetAltitude - groundAlt) > params["maxTargetAboveTerrain"] {
        SET targetAltitude TO groundAlt + params["maxTargetAboveTerrain"].
    }

    RETURN LEXICON(
        "ok", TRUE,
        "reason", "",
        "name", found:NAME,
        "geo", targetGeo,
        "altitude", targetAltitude,
        "groundAltitude", groundAlt
    ).
}

FUNCTION rcp_flight {
    IF (SHIP:STATUS = "LANDED") OR (SHIP:STATUS = "SPLASHED")
        OR (SHIP:STATUS = "PRELAUNCH") {
        rcp_log("flight refused: status " + SHIP:STATUS).
        RETURN.
    }
    // 纯 entry 飞行不启用手动 speed/AGL 交接，避免沿用上一次 transition
    // 运行留在 RCP_PARAMS 里的门限。
    SET RCP_PARAMS["handoverSpeed"] TO 0.
    SET RCP_PARAMS["handoverAGLMin"] TO 0.
    SET RCP_PARAMS["handoverKeepControl"] TO FALSE.
    SET RCP_PARAMS["handoverAGL"] TO 600.

    LOCAL targetContext IS rcp_resolve_target(RCP_PARAMS).
    IF NOT targetContext["ok"] {
        rcp_log("flight refused: " + targetContext["reason"]).
        RETURN.
    }

    rcp_log("flight start target=" + targetContext["name"]
        + " steerAoaMin=" + RCP_PARAMS["steerBankAoaMin"]
        + " steerSign=" + RCP_PARAMS["steerBankSign"]
        + " ctlBuild=" + RNT_BUILD).
    LOCAL summary IS rnt_run(RCP_PARAMS, targetContext).
    rcp_log("flight result ok=" + rcp_bool(summary["ok"])
        + " reason='" + summary["reason"] + "'"
        + " clean=" + rcp_bool(summary["handoverClean"])
        + " miss=" + ROUND(summary["handoverMiss"], 0)
        + " AGL=" + ROUND(summary["agl"], 1)).
}

FUNCTION rcp_highalt {
    IF (SHIP:STATUS = "LANDED") OR (SHIP:STATUS = "SPLASHED")
        OR (SHIP:STATUS = "PRELAUNCH") {
        rcp_log("highalt refused: status " + SHIP:STATUS).
        RETURN.
    }

    LOCAL targetContext IS rcp_resolve_target(RCP_PARAMS).
    IF NOT targetContext["ok"] {
        rcp_log("highalt refused: " + targetContext["reason"]).
        RETURN.
    }

    // entry 在过渡门限处留下已锁定控制，不再释放；transition 接管。
    // 若 speed 门限在 35 km 前没有出现，entry 在 35 km 处作为兜底交接，
    // RCP 会因 reason!=handover-speed 中止 transition，避免继续飞过终止高度。
    SET RCP_PARAMS["handoverSpeed"] TO 0.
    SET RCP_PARAMS["handoverAGLMin"] TO 0.
    SET RCP_PARAMS["handoverKeepControl"] TO TRUE.
    SET RCP_PARAMS["handoverAGL"] TO RCP_PARAMS["transitionStartAGL"].

    // entry 的瞄准点沿当前→pad 方向向 pad 外延伸；transition 仍瞄真实 pad。
    LOCAL entryTarget IS targetContext.
    IF RCP_PARAMS["entryAimOffset"] > 0 {
        SET entryTarget TO hat_offset_target(
            targetContext, RCP_PARAMS["entryAimOffset"]
        ).
    }
    rcp_log("highalt entry aim target=" + entryTarget["name"]
        + " lat=" + ROUND(entryTarget["geo"]:LAT, 5)
        + " lng=" + ROUND(entryTarget["geo"]:LNG, 5)
        + " offset=" + RCP_PARAMS["entryAimOffset"]
        + " transitionTarget=" + targetContext["name"]).

    rcp_log("highalt entry start target=" + entryTarget["name"]
        + " ctlBuild=" + RNT_BUILD).
    LOCAL entrySummary IS rnt_run(RCP_PARAMS, entryTarget).
    rcp_log("highalt entry result ok=" + rcp_bool(entrySummary["ok"])
        + " reason='" + entrySummary["reason"] + "'"
        + " AGL=" + ROUND(entrySummary["agl"], 1)
        + " released=" + entrySummary["release"]["released"]).
    IF (entrySummary["reason"] <> "handover-speed")
        AND (entrySummary["reason"] <> "handover-agl") {
        rcp_log("highalt aborted: entry did not reach altitude gate.").
        RETURN.
    }
    IF NOT RNT_CTL_READY {
        rcp_log("highalt aborted: entry control not armed.").
        RETURN.
    }

    LOCAL hatSummary IS hat_run(RCP_PARAMS, targetContext).
    rcp_log("highalt result ok=" + rcp_bool(hatSummary["ok"])
        + " reason='" + hatSummary["reason"] + "'"
        + " AGL=" + ROUND(hatSummary["AGL"], 1)
        + " progress=" + ROUND(hatSummary["progress"], 3)
        + " aoaCmd=" + ROUND(hatSummary["finalAoa"], 1)
        + " bankCmd=" + ROUND(hatSummary["finalBank"], 1)).
}

// v59 M1.5：只做一次固定 Δv 的 raptor1 retrograde 点火，然后以 150 km
// 作为 entryStartAGL 接入 reentry/highalt。用于验证浅 FPA 入口走廊；
// 不进行目标 pass 搜索，也不自动接 lowalt/landing。
FUNCTION rcp_corridor {
    IF (SHIP:STATUS = "LANDED") OR (SHIP:STATUS = "SPLASHED")
        OR (SHIP:STATUS = "PRELAUNCH") {
        rcp_log("corridor refused: status " + SHIP:STATUS).
        RETURN.
    }

    LOCAL leoState IS pr_orb_state().
    IF NOT leoState["ok"] {
        rcp_log("corridor refused: " + leoState["reason"]).
        RETURN.
    }
    IF (leoState["pe"] <= 150000) OR (leoState["ecc"] > 0.05) {
        rcp_log("corridor refused: non-LEO pe="
            + ROUND(leoState["pe"], 1)
            + " ecc=" + ROUND(leoState["ecc"], 5)).
        RETURN.
    }

    LOCAL targetContext IS rcp_resolve_target(RCP_PARAMS).
    IF NOT targetContext["ok"] {
        rcp_log("corridor refused: " + targetContext["reason"]).
        RETURN.
    }
    LOCAL targetLat IS targetContext["geo"]:LAT.
    LOCAL maxLat IS MIN(leoState["inc"], 180 - leoState["inc"]).
    IF ABS(targetLat) > maxLat + 0.5 {
        rcp_log("corridor refused: target latitude unreachable").
        RETURN.
    }

    LOCAL allEngines IS LIST().
    LIST ENGINES IN allEngines.
    LOCAL burnFound IS FALSE.
    LOCAL burnEngine IS 0.
    FOR eng IN allEngines {
        IF (eng:TAG = RCP_PARAMS["deorbitTestEngineTag"])
            AND (NOT eng:THROTTLELOCK) {
            IF NOT burnFound {
                SET burnEngine TO eng.
                SET burnFound TO TRUE.
            }
        }
    }
    IF NOT burnFound {
        rcp_log("corridor refused: engine tag not found: "
            + RCP_PARAMS["deorbitTestEngineTag"]).
        RETURN.
    }

    LOCAL targetDv IS RCP_PARAMS["deorbitTestDv"].
    LOCAL targetPerigeeAlt IS RCP_PARAMS["deorbitTestPerigee"].
    LOCAL usePerigeeClosedLoop IS targetPerigeeAlt > 0.
    rcp_log("corridor start targetDv=" + targetDv
        + " targetPerigee=" + RCP_PARAMS["deorbitTestPerigee"]
        + " engine=" + RCP_PARAMS["deorbitTestEngineTag"]
        + " inc=" + ROUND(leoState["inc"], 3)
        + " pe=" + ROUND(leoState["pe"], 1)).

    UNLOCK THROTTLE.
    UNLOCK STEERING.
    SAS OFF.
    RCS ON.

    // 关闭除选定 raptor1 外的所有引擎；点火前只允许一台。
    FOR eng IN allEngines {
        IF (eng:UID <> burnEngine:UID) AND eng:IGNITION {
            eng:SHUTDOWN().
        }
    }
    WAIT 0.2.

    LOCAL burnEngines IS LIST().
    burnEngines:ADD(burnEngine).
    LOCAL burnInfo IS lts_engine_info(burnEngines).
    IF NOT burnInfo["ok"] {
        rcp_log("corridor abort: engine info failed: "
            + burnInfo["reason"]).
        RETURN.
    }
    LOCAL refFacing IS lts_thrust_axis(burnEngines):NORMALIZED.
    LOCAL refTop IS VXCL(refFacing, SHIP:FACING:TOPVECTOR).
    IF refTop:MAG < 0.000001 {
        SET refTop TO VXCL(refFacing, SHIP:FACING:STARVECTOR).
    }
    IF refTop:MAG < 0.000001 {
        SET refTop TO VXCL(refFacing, NORTH:FOREVECTOR).
    }
    SET refTop TO refTop:NORMALIZED.

    LOCAL retroVector IS -SHIP:VELOCITY:ORBIT:NORMALIZED.
    SET RCP_CORRIDOR_STEER TO lts_target_steering(
        retroVector, burnInfo["TiS"], 0, refFacing, refTop
    ).
    LOCK STEERING TO RCP_CORRIDOR_STEER.
    LOCAL alignStartTime IS TIME:SECONDS.
    LOCAL alignedNow IS FALSE.
    LOCAL alignAngleNow IS VANG(
        burnEngine:FACING:VECTOR, retroVector
    ).
    UNTIL alignedNow
        OR TIME:SECONDS >= alignStartTime
            + RCP_PARAMS["deorbitTestAlignTimeout"] {
        SET alignAngleNow TO VANG(
            burnEngine:FACING:VECTOR, retroVector
        ).
        IF alignAngleNow <= RCP_PARAMS["deorbitTestAlignDeg"] {
            SET alignedNow TO TRUE.
        } ELSE {
            WAIT 0.05.
        }
    }
    rcp_log("corridor align angle=" + ROUND(alignAngleNow, 2)
        + " elapsed=" + ROUND(TIME:SECONDS - alignStartTime, 1)).
    IF NOT alignedNow {
        UNLOCK STEERING.
        rcp_log("corridor abort: retrograde attitude not aligned").
        RETURN.
    }

    // M1.5b：以目标近地点反算 retrograde Δv；不再固定为60 m/s。
    // 89 km 对应 Flight16 的近地点半径6460 km（KSP Earth 半径约6371 km）。
    IF usePerigeeClosedLoop {
        LOCAL aimState IS pr_orb_state().
        IF NOT aimState["ok"] {
            UNLOCK STEERING.
            rcp_log("corridor abort: aim state " + aimState["reason"]).
            RETURN.
        }
        LOCAL lowDv IS 0.
        LOCAL highDv IS 1000.
        LOCAL solverIndex IS 0.
        UNTIL solverIndex >= 24 {
            LOCAL midDv IS (lowDv + highDv) / 2.
            LOCAL testV IS aimState["v"]
                - aimState["v"]:NORMALIZED * midDv.
            LOCAL peNow IS pr_orb_perigee_alt(
                aimState["r"], testV, aimState["mu"], aimState["radius"]
            ).
            IF peNow > targetPerigeeAlt {
                SET lowDv TO midDv.
            } ELSE {
                SET highDv TO midDv.
            }
            SET solverIndex TO solverIndex + 1.
        }
        SET targetDv TO (lowDv + highDv) / 2.
        rcp_log("corridor perigee target="
            + ROUND(targetPerigeeAlt, 1)
            + " closedLoop=1 solvedDv=" + ROUND(targetDv, 2)).
    }

    IF NOT burnEngine:IGNITION { burnEngine:ACTIVATE(). }
    WAIT 0.5.
    LOCK THROTTLE TO 1.0.
    WAIT 0.2.

    LOCAL startTime IS TIME:SECONDS.
    LOCAL previousTime IS startTime.
    LOCAL accumulatedDv IS 0.
    LOCAL burnTimeout IS RCP_PARAMS["deorbitTestTimeout"].
    LOCAL burnAbort IS FALSE.
    UNTIL (usePerigeeClosedLoop
            AND (SHIP:ORBIT:PERIAPSIS <= targetPerigeeAlt))
        OR ((NOT usePerigeeClosedLoop)
            AND (accumulatedDv >= targetDv))
        OR (TIME:SECONDS >= startTime + burnTimeout)
        OR burnAbort {
        WAIT 0.05.
        SET RCP_CORRIDOR_STEER TO lts_target_steering(
            -SHIP:VELOCITY:ORBIT:NORMALIZED,
            burnInfo["TiS"], 0, refFacing, refTop
        ).
        LOCAL nowTime IS TIME:SECONDS.
        LOCAL burnDt IS MAX(0.001, nowTime - previousTime).
        SET previousTime TO nowTime.
        LOCAL thrustNow IS burnEngine:THRUST.
        IF thrustNow > 1 {
            SET accumulatedDv TO accumulatedDv
                + thrustNow / MAX(0.001, SHIP:MASS) * burnDt.
        }
        FOR eng IN allEngines {
            IF (eng:UID <> burnEngine:UID) AND eng:IGNITION {
                SET burnAbort TO TRUE.
            }
        }
    }

    UNLOCK THROTTLE.
    WAIT 0.
    IF burnEngine:IGNITION { burnEngine:SHUTDOWN(). }
    UNLOCK STEERING.
    WAIT 1.
    IF burnAbort {
        FOR eng IN allEngines {
            IF eng:IGNITION { eng:SHUTDOWN(). }
        }
        rcp_log("corridor abort: another engine was lit during burn").
        RETURN.
    }

    LOCAL afterState IS pr_orb_state().
    IF NOT afterState["ok"] {
        rcp_log("corridor abort: post-burn state " + afterState["reason"]).
        RETURN.
    }
    LOCAL entryCheck IS pr_orb_to_interface(
        afterState["r"], afterState["v"], afterState["mu"],
        afterState["radius"], 150000, 10, 6 * 3600
    ).
    IF NOT entryCheck["ok"] {
        rcp_log("corridor abort: no predicted entry: "
            + entryCheck["reason"] + " actualDv="
            + ROUND(accumulatedDv, 2)).
        RETURN.
    }

    rcp_log("corridor burn done actualDv=" + ROUND(accumulatedDv, 2)
        + " pe=" + ROUND(afterState["pe"], 1)
        + " entryFPA=" + ROUND(entryCheck["fpa"], 3)
        + " entrySpeed=" + ROUND(entryCheck["speed"], 1)
        + " handoffAGL=150000").

    // 只跑 entry→highalt；不接 lowalt/landing。
    rcp_highalt().
    rcp_log("corridor sequence returned").
}

FUNCTION rcp_lowalt {
    IF (SHIP:STATUS = "LANDED") OR (SHIP:STATUS = "SPLASHED")
        OR (SHIP:STATUS = "PRELAUNCH") {
        rcp_log("lowalt refused: status " + SHIP:STATUS).
        RETURN.
    }

    LOCAL targetContext IS rcp_resolve_target(RCP_PARAMS).
    IF NOT targetContext["ok"] {
        rcp_log("lowalt refused: " + targetContext["reason"]).
        RETURN.
    }

    // 若当前还在35km以上，先用 transition 模式把飞行器带到35km；
    // 否则直接从此状态开始低空段。lowalt 自己仍是独立控制。
    LOCAL stageState IS pr_ship_state(RCP_PARAMS).
    IF stageState["agl"] > RCP_PARAMS["lowAltStartAGL"] {
        SET RCP_PARAMS["transitionKeepControl"] TO TRUE.
        rcp_log("lowalt staging: running entry→transition to AGL<"
            + RCP_PARAMS["lowAltStartAGL"]).
        rcp_highalt().
        LOCAL afterState IS pr_ship_state(RCP_PARAMS).
        IF afterState["agl"] > RCP_PARAMS["lowAltStartAGL"] {
            rcp_log("lowalt aborted: transition did not reach lowalt start.").
            RETURN.
        }
    }

    // lowalt 独立控制；它自己等待 AGL<=35km、init、到600m release。
    rcp_log("lowalt start target=" + targetContext["name"]
        + " startAGL=" + RCP_PARAMS["lowAltStartAGL"]
        + " exitAGL=" + RCP_PARAMS["lowAltExitAGL"]
        + " latBuild=" + LAT_BUILD).
    LOCAL summary IS lat_run(RCP_PARAMS, targetContext).
    rcp_log("lowalt result ok=" + rcp_bool(summary["ok"])
        + " reason='" + summary["reason"] + "'"
        + " AGL=" + ROUND(summary["AGL"], 1)
        + " aoaCmd=" + ROUND(summary["finalAoa"], 1)
        + " bankCmd=" + ROUND(summary["finalBank"], 1)).

    // 完整流程：lowalt 在 1.1 km release 后，接着启动 landing boot；
    // landing 自己等待 ignitionAGL(900 m)，再点火/翻转/末段。
    IF RCP_PARAMS["autoLanding"] {
        rcp_log("landing handoff at AGL=" + ROUND(summary["AGL"], 1)
            + " -> boot/ltslanding.ks ignitionAGL="
            + ROUND(900, 0)).
        RUNPATH("0:/boot/ltslanding.ks").
        rcp_log("landing sequence returned").
    }
}

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------

WAIT UNTIL SHIP:UNPACKED.
CLEARSCREEN.
rcp_log("=== reentry lock-steering probe build=" + RCP_BUILD
    + " mode=" + RCP_MODE + " ===").
rcp_log("params mark=" + RCP_PARAMS["paramMark"]
    + " steerBankAoaMin=" + RCP_PARAMS["steerBankAoaMin"]
    + " steerBankSign=" + RCP_PARAMS["steerBankSign"]
    + " cmdAoaRate=" + RCP_PARAMS["cmdAoaRate"]
    + " cmdBankRate=" + RCP_PARAMS["cmdBankRate"]
    + " controlPeriod=" + RCP_PARAMS["controlPeriod"]
    + " armDelay=" + RCP_PARAMS["armDelay"]
    + " entryStartAGL=" + RCP_PARAMS["entryStartAGL"]
    + " sepDrag=" + RCP_PARAMS["sepDragFactor"]
    + " aoaSign=" + RCP_PARAMS["alphaBiasSign"]
    + " aoaMax=" + RCP_PARAMS["aoaMax"]
    + " bankMax=" + RCP_PARAMS["bankMax"]
    + " velFrame=" + rcp_bool(RCP_PARAMS["velocityErrorFrame"])
    + " biasMax=" + RCP_PARAMS["alphaBiasMax"]
    + " biasMin=" + RCP_PARAMS["alphaBiasMin"]
    + " lowAoaMach=" + RCP_PARAMS["lowMachAoaMach"]
    + " lowAoaMin=" + RCP_PARAMS["lowMachAoaMin"]
    + " lowLatYaw=" + RCP_PARAMS["lowMachLateralYawMax"]
    + " lowLatGain=" + RCP_PARAMS["lowMachLateralGain"]
    + " hatHandErr=" + RCP_PARAMS["transitionHandoverError"]
    + " hatMinHandAGL=" + RCP_PARAMS["transitionHandoverMinAGL"]
    + " hatStartAGL=" + RCP_PARAMS["transitionStartAGL"]
    + " hatExitAGL=" + RCP_PARAMS["transitionExitAGL"]
    + " hatPeriod=" + RCP_PARAMS["transitionGuidancePeriod"]
    + " hatAoaMin=" + RCP_PARAMS["transitionAoaMin"]
    + " hatAoaMax=" + RCP_PARAMS["transitionAoaMax"]
    + " hatRangeSign=" + RCP_PARAMS["transitionRangeSign"]
    + " hatRangeRate=" + RCP_PARAMS["transitionRangeRate"]
    + " hatRangeMax=" + RCP_PARAMS["transitionRangeMax"]
    + " hatRangeMin=" + RCP_PARAMS["transitionRangeMin"]
    + " hatRangeInit=" + RCP_PARAMS["transitionRangeInitial"]
    + " hatYawMax=" + RCP_PARAMS["transitionYawMax"]
    + " hatYawRate=" + RCP_PARAMS["transitionYawRate"]
    + " hatYawGain=" + RCP_PARAMS["transitionYawGain"]
    + " hatYawDamp=" + RCP_PARAMS["transitionYawDamp"]
    + " hatYawSign=" + RCP_PARAMS["transitionYawSign"]
    + " hatYawInit=" + RCP_PARAMS["transitionYawInitial"]
    + " hatYawCrossTol=" + RCP_PARAMS["transitionYawCrossTol"]
    + " hatNoRoll=" + rcp_bool(RCP_PARAMS["transitionDisableRoll"])
    + " hatRollVelRef=" + rcp_bool(RCP_PARAMS["transitionRollVelocityRef"])
    + " hatRollGain=" + RCP_PARAMS["transitionRollGain"]
    + " hatRollMax=" + RCP_PARAMS["transitionRollMax"]
    + " hatRollSign=" + RCP_PARAMS["transitionRollSign"]
    + " hatKeepCtl=" + rcp_bool(RCP_PARAMS["transitionKeepControl"])
    + " hatBank=" + RCP_PARAMS["transitionBank"]
    + " hatFineStep=" + RCP_PARAMS["transitionFineStep"]
    + " hatFineAGL=" + RCP_PARAMS["transitionFineAGLMin"]
    + ".." + RCP_PARAMS["transitionFineAGLMax"]
    + " hatJumpLim=" + RCP_PARAMS["transitionPredictionJumpLimit"]
    + " hatJumpAGL=" + RCP_PARAMS["transitionPredictionJumpAGLMin"]
    + ".." + RCP_PARAMS["transitionPredictionJumpAGLMax"]
    + " aimOffset=" + RCP_PARAMS["entryAimOffset"]
    + " lowAlt=" + RCP_PARAMS["lowAltStartAGL"] + "->" + RCP_PARAMS["lowAltExitAGL"]
    + " autoLanding=" + rcp_bool(RCP_PARAMS["autoLanding"])
    + " lowAoa=" + RCP_PARAMS["lowAltAoaBase"] + "[" + RCP_PARAMS["lowAltAoaMin"] + ".." + RCP_PARAMS["lowAltAoaMax"] + "]"
    + " lowYaw=" + RCP_PARAMS["latYawMax"] + "/" + RCP_PARAMS["latYawRate"]
    + " lowAoaRate=" + RCP_PARAMS["lowAltAoaRate"]
    + " predictGround=" + rcp_bool(RCP_PARAMS["predictGround"])
    + " ctlBuild=" + RNT_BUILD
    + " hatBuild=" + HAT_BUILD
    + " latBuild=" + LAT_BUILD
    + " deployed=" + rcp_deployed_count()).

IF RCP_MODE = "hold" {
    rcp_hold().
} ELSE IF RCP_MODE = "flight" {
    rcp_flight().
} ELSE IF RCP_MODE = "highalt" {
    rcp_highalt().
} ELSE IF RCP_MODE = "lowalt" {
    rcp_lowalt().
} ELSE IF RCP_MODE = "corridor" {
    rcp_corridor().
} ELSE {
    rcp_log("unknown mode: " + RCP_MODE).
}

rcp_log("=== probe done ===").
