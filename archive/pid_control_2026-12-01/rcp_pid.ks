// 再入直接原生控制探针（四翼混控已废弃）。
//
// 控制输出只写 SHIP:CONTROL：KSP 原生 pitch/yaw/roll 混控驱动自动展开的
// SEP 舵面 + 反作用轮；三通道用 reentry.ks 里的 PIDLOOP。
//
// 模式：
//   bench — 发射台/跑道：展开襟翼，直接给 ±pitch/±roll/±yaw，测机体角速度 /
//           AoA / heading 的响应。
//   sign  — 70–75 km 飞行：展开襟翼，做同样的 ± 小步，输出直接 plant 符号。
//   hold  — 有空气：用新 PID 控制固定当前 (或 holdAoa/holdBank) 姿态。
//   flight— 再入段：解析 pad3，调用 rnt_run 跑完整闭环。
//   roll  — roll 识别：pitch/yaw 闭环，roll 手动 ±0.2 小步。
//
// 用法：在活动飞船 kOS 终端
//   RUNPATH("0:/tools/tests/rcp.ks").
// Ctrl+C 不会自动释放！中断后立刻运行
//   RUNPATH("0:/tools/tests/rcp_release.ks").
//
// 日志：0:/logs/rcp.log

RUNONCEPATH("0:/predict/ship_state.ks").
RUNONCEPATH("0:/predict/far_aero.ks").
RUNONCEPATH("0:/predict/integrator.ks").
RUNONCEPATH("0:/guidance/reentry.ks").

// 构建标记：确认运行时加载的是当前文件。
GLOBAL RCP_BUILD IS "".
SET RCP_BUILD TO "v43-2026-11-30".

// bench / sign / hold / flight
GLOBAL RCP_MODE IS "".
SET RCP_MODE TO "roll".

GLOBAL RCP_PARAMS IS LEXICON().
SET RCP_PARAMS TO LEXICON(
    "logPath", "0:/logs/rcp.log",
    "paramMark", "v43-rollid2",

    // 直接 SHIP:CONTROL 符号测试
    "signStep", 0.2,
    "signTime", 1.0,
    "signMinAGL", 50000,
    "signMinAirspeed", 1500,
    "signMaxQ", 0.1,               // SHIP:DYNAMICPRESSURE，单位 atm
    "signMinQ", 0.005,             // 太低时气动舵面没有权限

    // 姿态保持
    "holdMinAGL", 50000,
    "holdMinAirspeed", 1500,
    "holdMinQ", 0.005,
    "holdAoa", 40,
    "holdUseCurrent", FALSE,
    "holdBank", 10,
    "holdTime", 40,
    "rollSettleTime", 10,
    "rollTestStep", 0.2,
    "rollTestBank", 60,

    // 控制/制导
    "guidancePeriod", 2,
    "guidanceDuty", 2.0,
    "predictBudget", 0.85,
    "predictGround", TRUE,
    "flightMaxAGL", 160000,
    "crossBankGain", -0.00005,
    "bankAoaMin", 30,
    "bankLiftMin", 1.0,
    "footprintEvery", 30,
    "controlPeriod", 0.05,
    "armDelay", 2,
    "armAGLMin", 800,
    "cmdBankRate", 15,
    "cmdAoaRate", 5,
    "ctlSlewDtMax", 0.2,
    "maxControlFail", 20,
    "pitchKp", 0.03,
    "pitchKi", 0.005,
    "pitchKd", 0.15,
    "yawKp", 0.03,
    "yawKi", 0.001,
    "yawKd", 0.02,
    "rollKp", 0.02,
    "rollKi", 0.005,
    "rollKd", 0.01,
    "yawAoaMax", 180,
    "aosErrMax", 30,
    "bankErrMax", 45,
    "rollErrSign", 1,
    // 测试阶段给满舵权限；稳定后再收
    "pitchMin", -1,
    "pitchMax", 1,
    "yawMin", -1,
    "yawMax", 1,
    "rollMin", -1,
    "rollMax", 1,
    "signCalibrated", TRUE,

    // 目标（与 landing 相同）
    "landingSiteWaypoint", "pad3",
    "altitudeOffset", 0,
    "maxTargetAboveTerrain", 50
).

// 直接 SHIP:CONTROL 的 plant 符号：先用 sign 模式标定，再改这里。
SET RCP_PARAMS["signMinQ"] TO 0.005.
SET RCP_PARAMS["pitchSign"] TO 1.
SET RCP_PARAMS["yawSign"] TO -1.
SET RCP_PARAMS["rollSign"] TO 1.
SET RCP_PARAMS["rollErrSign"] TO 1.
SET RCP_PARAMS["pitchKp"] TO 0.03.
SET RCP_PARAMS["pitchKi"] TO 0.005.
SET RCP_PARAMS["pitchKd"] TO 0.15.
SET RCP_PARAMS["yawKp"] TO 0.03.
SET RCP_PARAMS["yawKi"] TO 0.001.
SET RCP_PARAMS["yawKd"] TO 0.02.
SET RCP_PARAMS["rollKp"] TO 0.02.
SET RCP_PARAMS["rollKi"] TO 0.005.
SET RCP_PARAMS["rollKd"] TO 0.01.
SET RCP_PARAMS["cmdAoaRate"] TO 5.
SET RCP_PARAMS["yawAoaMax"] TO 180.
SET RCP_PARAMS["aosErrMax"] TO 30.
SET RCP_PARAMS["bankAoaMin"] TO 30.
SET RCP_PARAMS["bankLiftMin"] TO 1.0.
SET RCP_PARAMS["flightMaxAGL"] TO 160000.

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

FUNCTION rcp_snapshot {
    LOCAL cF IS SHIP:FACING:FOREVECTOR.
    LOCAL cT IS SHIP:FACING:TOPVECTOR.
    LOCAL cS IS SHIP:FACING:STARVECTOR.
    LOCAL rateScale IS 180 / CONSTANT:PI.
    LOCAL far IS pr_far_state().
    LOCAL st IS pr_ship_state(RCP_PARAMS).

    RETURN LEXICON(
        "pitch", VDOT(SHIP:ANGULARVEL, cS) * rateScale,
        "yaw", VDOT(SHIP:ANGULARVEL, cT) * rateScale,
        "roll", VDOT(SHIP:ANGULARVEL, cF) * rateScale,
        "aoa", st["aoa"],
        "aoaSigned", st["aoaSigned"],
        "bank", far["bank"],
        "lift", far["liftAccel"],
        "heading", rnt_heading_of(SHIP:FACING:FOREVECTOR)
    ).
}

// 直接写 SHIP:CONTROL，不再经过 lib/ctl_wing.ks。
FUNCTION rcp_command {
    PARAMETER pCmd.
    PARAMETER yCmd.
    PARAMETER rCmd.

    SET SHIP:CONTROL:PITCH TO pCmd.
    SET SHIP:CONTROL:YAW TO yCmd.
    SET SHIP:CONTROL:ROLL TO rCmd.
}

FUNCTION rcp_axis_step {
    PARAMETER axisName.
    PARAMETER stepValue.

    LOCAL pCmd IS 0.
    LOCAL yCmd IS 0.
    LOCAL rCmd IS 0.
    IF axisName = "pitch" { SET pCmd TO stepValue. }
    ELSE IF axisName = "yaw" { SET yCmd TO stepValue. }
    ELSE IF axisName = "roll" { SET rCmd TO stepValue. }

    rcp_command(pCmd, yCmd, rCmd).
    WAIT 0.6.
    RETURN rcp_snapshot().
}

// ± 阶跃；同时记录机体角速度、几何 AoA、heading 的变化。
FUNCTION rcp_axis_test {
    PARAMETER axisName.

    LOCAL stepMag IS RCP_PARAMS["signStep"].
    LOCAL plusSnap IS rcp_axis_step(axisName, stepMag).
    WAIT RCP_PARAMS["signTime"].
    LOCAL minusSnap IS rcp_axis_step(axisName, 0 - stepMag).
    WAIT RCP_PARAMS["signTime"].
    rcp_command(0, 0, 0).
    WAIT 0.3.

    LOCAL plantSign IS 1.
    IF (plusSnap[axisName] - minusSnap[axisName]) < 0 {
        SET plantSign TO -1.
    }
    LOCAL aoaSign IS 1.
    IF (plusSnap["aoa"] - minusSnap["aoa"]) < 0 {
        SET aoaSign TO -1.
    }
    LOCAL headingDelta IS plusSnap["heading"] - minusSnap["heading"].
    IF headingDelta > 180 { SET headingDelta TO headingDelta - 360. }
    IF headingDelta < -180 { SET headingDelta TO headingDelta + 360. }
    LOCAL headingSign IS 1.
    IF headingDelta < 0 { SET headingSign TO -1. }

    rcp_log(
        "direct axis=" + axisName
        + " rate+=" + ROUND(plusSnap[axisName], 2)
        + " rate-=" + ROUND(minusSnap[axisName], 2)
        + " plantSign=" + plantSign
        + " aoa+=" + ROUND(plusSnap["aoa"], 1)
        + " aoa-=" + ROUND(minusSnap["aoa"], 1)
        + " aoaSign=" + aoaSign
        + " hdgDelta=" + ROUND(headingDelta, 2)
        + " hdgSign=" + headingSign
    ).
    // 闭环 P 环需要的符号：pitch 看 AoA 口径，yaw 看 heading 口径。
    RETURN LEXICON(
        "plant", plantSign,
        "aoa", aoaSign,
        "heading", headingSign,
        "headingDelta", headingDelta
    ).
}

FUNCTION rcp_zero_and_release {
    rcp_command(0, 0, 0).
    SET SHIP:CONTROL:NEUTRALIZE TO TRUE.
    LOCAL released IS rnt_native_flaps_release().
    WAIT 0.4.
    rcp_log("released native flaps=" + released
        + " deployed=" + rcp_deployed_count()).
}

FUNCTION rcp_bench {
    LOCAL flapResult IS rnt_native_flaps_init().
    rcp_log("bench flaps ok=" + rcp_bool(flapResult["ok"])
        + " count=" + flapResult["count"]
        + " deployed=" + rcp_deployed_count()
        + " reason='" + flapResult["reason"] + "'").
    IF NOT flapResult["ok"] {
        rcp_log("bench continuing without native flaps (wheels only).").
    }

    WAIT 0.5.
    LOCAL testP IS rcp_axis_test("pitch").
    LOCAL testY IS rcp_axis_test("yaw").
    LOCAL testR IS rcp_axis_test("roll").
    rcp_log("bench suggested direct pitchSign=" + testP["aoa"]
        + " yawSign=" + testY["heading"]
        + " roll rate plant=" + testR["plant"]
        + " (roll bank direction use hold; 台上被夹持/不转时不可用)").

    rcp_zero_and_release().
}

FUNCTION rcp_sign {
    LOCAL stNow IS pr_ship_state(RCP_PARAMS).
    IF stNow["agl"] < RCP_PARAMS["signMinAGL"] {
        rcp_log("sign aborted: AGL too low (" + ROUND(stNow["agl"], 0) + ")").
        RETURN.
    }
    IF stNow["airSpeed"] < RCP_PARAMS["signMinAirspeed"] {
        rcp_log("sign aborted: airspeed too low ("
            + ROUND(stNow["airSpeed"], 0) + ")").
        RETURN.
    }
    IF SHIP:DYNAMICPRESSURE > RCP_PARAMS["signMaxQ"] {
        rcp_log("sign aborted: dynamic pressure too high ("
            + ROUND(SHIP:DYNAMICPRESSURE, 4) + " atm)").
        RETURN.
    }
    IF SHIP:DYNAMICPRESSURE < RCP_PARAMS["signMinQ"] {
        rcp_log("sign aborted: dynamic pressure too low ("
            + ROUND(SHIP:DYNAMICPRESSURE, 4) + " atm); "
            + "descend to ~60–70 km where flaps have authority").
        RETURN.
    }

    LOCAL flapResult IS rnt_native_flaps_init().
    rcp_log("sign flaps ok=" + rcp_bool(flapResult["ok"])
        + " count=" + flapResult["count"]
        + " deployed=" + rcp_deployed_count()
        + " q=" + ROUND(SHIP:DYNAMICPRESSURE, 4)
        + " sas=" + rcp_bool(SAS)
        + " reason='" + flapResult["reason"] + "'").
    IF NOT flapResult["ok"] {
        rcp_log("sign continuing without native flaps (wheels only).").
    }

    WAIT 0.5.
    LOCAL testP IS rcp_axis_test("pitch").
    LOCAL testY IS rcp_axis_test("yaw").
    LOCAL testR IS rcp_axis_test("roll").
    rcp_log("sign suggested direct pitchSign=" + testP["aoa"]
        + " yawSign=" + testY["heading"]
        + " roll rate plant=" + testR["plant"]
        + " (roll bank direction use hold)").

    rcp_zero_and_release().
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

    // 与 flight 一致：目标航向取当前空气相对速度的水平方向，
    // 这样 hold 也能测试 heading/yaw 通道。
    LOCAL cmdHeading IS rnt_heading_of(SHIP:VELOCITY:SURFACE).
    LOCAL cmd IS LEXICON(
        "aoaCmd", cmdAoa,
        "bankCmd", cmdBank,
        "targetHeading", cmdHeading
    ).
    rcp_log("hold start cmd=" + ROUND(cmdAoa, 1)
        + "/" + ROUND(cmdBank, 1)
        + " now=" + ROUND(far0["aoa"], 1)
        + "/" + ROUND(far0["bank"], 1)
        + " aoaU=" + ROUND(st0["aoa"], 1)
        + " deployed=" + rcp_deployed_count()
        + " q=" + ROUND(SHIP:DYNAMICPRESSURE, 4)
        + " flaps='" + initResult["flaps"] + "'"
        + " time=" + RCP_PARAMS["holdTime"]).

    LOCAL endTime IS TIME:SECONDS + RCP_PARAMS["holdTime"].
    LOCAL nextLog IS TIME:SECONDS.
    UNTIL TIME:SECONDS >= endTime {
        LOCAL ctlResult IS rnt_control_step(settings, cmd).
        IF TIME:SECONDS >= nextLog {
            IF ctlResult:HASKEY("pidP") {
                LOCAL stNow IS pr_ship_state(settings).
                LOCAL farNow IS pr_far_state().
                rcp_log("hold t=" + ROUND(TIME:SECONDS, 1)
                    + " AGL=" + ROUND(stNow["agl"], 0)
                    + " aoaF=" + ROUND(farNow["aoa"], 1)
                    + " aoaU=" + ROUND(stNow["aoa"], 1)
                    + " bank=" + ROUND(farNow["bank"], 1)
                    + " bv=" + rcp_bool(ctlResult["bankValid"])
                    + " q=" + ROUND(SHIP:DYNAMICPRESSURE, 4)
                    + " lift=" + ROUND(ctlResult["liftAccel"], 3)
                    + " app=" + ROUND(ctlResult["appliedAoa"], 1)
                    + "/" + ROUND(ctlResult["appliedBank"], 1)
                    + " pid=" + ROUND(ctlResult["pidP"], 2)
                    + "/" + ROUND(ctlResult["pidY"], 2)
                    + "/" + ROUND(ctlResult["pidR"], 2)
                    + " out=" + ROUND(ctlResult["pitch"], 2)
                    + "/" + ROUND(ctlResult["yaw"], 2)
                    + "/" + ROUND(ctlResult["roll"], 2)
                    + " err=" + ROUND(ctlResult["errAoa"], 1)
                    + "/" + ROUND(ctlResult["errBank"], 1)
                    + "/" + ROUND(ctlResult["errHeading"], 1)
                    + " hdgT=" + ROUND(ctlResult["targetHeading"], 1)
                    + " hdg=" + ROUND(ctlResult["currentHeading"], 1)
                    + " aos=" + ROUND(ctlResult["farAos"], 1)
                    + " rate=" + ROUND(ctlResult["rateP"], 1)
                    + "/" + ROUND(ctlResult["rateY"], 1)
                    + "/" + ROUND(ctlResult["rateR"], 1)
                    + " deployed=" + rcp_deployed_count()).
            }
            SET nextLog TO TIME:SECONDS + 0.5.
        }
        WAIT 0.05.
    }

    LOCAL rel IS rnt_control_release().
    rcp_log("hold release ok=" + rcp_bool(rel["ok"])
        + " released=" + rel["released"]
        + " stuck=" + rel["stuck"]
        + " mismatch=" + rel["mismatch"]).
}

// roll 识别：pitch/yaw 正常闭环，roll 通道手动给 ±step 小步，
// 记录 bodyBank / FAR bank / rateR，确定 roll 输出对机体滚转的符号。
FUNCTION rcp_rolltest {
    LOCAL initResult IS rnt_control_init(RCP_PARAMS).
    IF NOT initResult["ok"] {
        rcp_log("rolltest init failed: " + initResult["reason"]).
        RETURN.
    }
    LOCAL settings IS initResult["settings"].
    LOCAL st0 IS pr_ship_state(settings).
    IF st0["agl"] < RCP_PARAMS["holdMinAGL"] {
        rcp_log("rolltest refused: AGL too low").
        rnt_control_release().
        RETURN.
    }
    IF st0["airSpeed"] < RCP_PARAMS["holdMinAirspeed"] {
        rcp_log("rolltest refused: airspeed too low").
        rnt_control_release().
        RETURN.
    }
    IF SHIP:DYNAMICPRESSURE < RCP_PARAMS["holdMinQ"] {
        rcp_log("rolltest refused: q too low ("
            + ROUND(SHIP:DYNAMICPRESSURE, 4) + ")").
        rnt_control_release().
        RETURN.
    }

    LOCAL cmdHeading IS rnt_heading_of(SHIP:VELOCITY:SURFACE).
    LOCAL cmd IS LEXICON(
        "aoaCmd", 40,
        "bankCmd", RCP_PARAMS["rollTestBank"],
        "targetHeading", cmdHeading
    ).
    LOCAL stepMag IS RCP_PARAMS["rollTestStep"].
    LOCAL settleTime IS TIME:SECONDS + RCP_PARAMS["rollSettleTime"].
    LOCAL endTime IS settleTime + 12.
    LOCAL nextLog IS TIME:SECONDS.
    rcp_log("rolltest start aoa=40 bank=" + RCP_PARAMS["rollTestBank"] + " step=" + stepMag
        + " settle=" + RCP_PARAMS["rollSettleTime"]
        + " q=" + ROUND(SHIP:DYNAMICPRESSURE, 4)).

    UNTIL TIME:SECONDS >= endTime {
        LOCAL ctlResult IS rnt_control_step(settings, cmd).
        LOCAL rollCmd IS 0.
        IF TIME:SECONDS >= settleTime {
            LOCAL elapsed IS TIME:SECONDS - settleTime.
            IF (elapsed >= 2) AND (elapsed < 4) {
                SET rollCmd TO stepMag.
            } ELSE IF (elapsed >= 4) AND (elapsed < 6) {
                SET rollCmd TO 0 - stepMag.
            } ELSE IF (elapsed >= 6) AND (elapsed < 8) {
                SET rollCmd TO stepMag.
            } ELSE IF (elapsed >= 8) AND (elapsed < 10) {
                SET rollCmd TO 0 - stepMag.
            }
        }
        // 覆盖控制环的 roll 输出；pitch/yaw 仍由 rnt_control_step 控制。
        SET SHIP:CONTROL:ROLL TO rollCmd.

        IF TIME:SECONDS >= nextLog {
            IF ctlResult:HASKEY("pidP") {
                rcp_log("rollt t=" + ROUND(TIME:SECONDS, 1)
                    + " AGL=" + ROUND(st0["agl"], 0)
                    + " aoaU=" + ROUND(ctlResult["aoaUnsigned"], 1)
                    + " bank=" + ROUND(ctlResult["farBank"], 1)
                    + " bb=" + ROUND(ctlResult["bodyBank"], 1)
                    + " rateR=" + ROUND(ctlResult["rateR"], 1)
                    + " outR=" + ROUND(rollCmd, 2)
                    + " aos=" + ROUND(ctlResult["farAos"], 1)
                    + " q=" + ROUND(SHIP:DYNAMICPRESSURE, 4)
                    + " deployed=" + rcp_deployed_count()).
            }
            SET nextLog TO TIME:SECONDS + 0.25.
        }
        WAIT 0.05.
    }

    LOCAL rel IS rnt_control_release().
    rcp_log("rolltest release ok=" + rcp_bool(rel["ok"])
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
    IF SHIP:ALTITUDE > RCP_PARAMS["flightMaxAGL"] {
        rcp_log("flight refused: too high/vacuum (ALT="
            + ROUND(SHIP:ALTITUDE, 0) + " > "
            + RCP_PARAMS["flightMaxAGL"] + ")").
        RETURN.
    }

    LOCAL targetContext IS rcp_resolve_target(RCP_PARAMS).
    IF NOT targetContext["ok"] {
        rcp_log("flight refused: " + targetContext["reason"]).
        RETURN.
    }

    rcp_log("flight start target=" + targetContext["name"]
        + " signCalibrated=" + rcp_bool(RCP_PARAMS["signCalibrated"])
        + " ctlBuild=" + RNT_BUILD).
    LOCAL summary IS rnt_run(RCP_PARAMS, targetContext).
    rcp_log("flight result ok=" + rcp_bool(summary["ok"])
        + " reason='" + summary["reason"] + "'"
        + " clean=" + rcp_bool(summary["handoverClean"])
        + " miss=" + ROUND(summary["handoverMiss"], 0)
        + " AGL=" + ROUND(summary["agl"], 1)).
}

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------

WAIT UNTIL SHIP:UNPACKED.
CLEARSCREEN.
rcp_log("=== reentry control probe build=" + RCP_BUILD
    + " mode=" + RCP_MODE + " ===").

LOCAL effSettings IS rnt_settings(RCP_PARAMS).
rcp_log("params mark=" + RCP_PARAMS["paramMark"]
    + " eff pitchSign=" + effSettings["pitchSign"]
    + " yawSign=" + effSettings["yawSign"]
    + " rollSign=" + effSettings["rollSign"]
    + " rollErrSign=" + effSettings["rollErrSign"]
    + " pitchKp/Ki/Kd=" + RCP_PARAMS["pitchKp"]
    + "/" + RCP_PARAMS["pitchKi"]
    + "/" + RCP_PARAMS["pitchKd"]
    + " yawKp/Ki/Kd=" + RCP_PARAMS["yawKp"]
    + "/" + RCP_PARAMS["yawKi"]
    + "/" + RCP_PARAMS["yawKd"]
    + " rollKp/Ki/Kd=" + RCP_PARAMS["rollKp"]
    + "/" + RCP_PARAMS["rollKi"]
    + "/" + RCP_PARAMS["rollKd"]
    + " pitchMin/Max=" + RCP_PARAMS["pitchMin"]
    + "/" + RCP_PARAMS["pitchMax"]
    + " cmdAoaRate=" + RCP_PARAMS["cmdAoaRate"]
    + " yawAoaMax=" + RCP_PARAMS["yawAoaMax"]
    + " aosErrMax=" + RCP_PARAMS["aosErrMax"]
    + " bankAoaMin=" + RCP_PARAMS["bankAoaMin"]
    + " bankLiftMin=" + RCP_PARAMS["bankLiftMin"]
    + " signMinQ=" + RCP_PARAMS["signMinQ"]
    + " flightMaxAGL=" + RCP_PARAMS["flightMaxAGL"]
    + " predictGround=" + rcp_bool(effSettings["predictGround"])
    + " signCalibrated=" + rcp_bool(RCP_PARAMS["signCalibrated"])
    + " ctlBuild=" + RNT_BUILD
    + " deployed=" + rcp_deployed_count()).

IF RCP_MODE = "bench" {
    rcp_bench().
} ELSE IF RCP_MODE = "sign" {
    rcp_sign().
} ELSE IF RCP_MODE = "roll" {
    rcp_rolltest().
} ELSE IF RCP_MODE = "hold" {
    rcp_hold().
} ELSE IF RCP_MODE = "flight" {
    rcp_flight().
} ELSE {
    rcp_log("unknown mode: " + RCP_MODE).
}

rcp_log("=== probe done ===").
