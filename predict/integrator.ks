// 3DOF 点质量再入预测器（惯性 raw 轴）。
//
// 无飞控、无加载副作用。依赖 predict/far_aero.ks + FAR addon。
//
// 模型：中心重力 + FAR 气动力。modelAoA=TRUE 时用当前机体轴把相对气流
// 改到命令 AoA 后再调 AEROFORCEAT，取该 AoA 下的阻力/升力；bank 命令通过
// 绕空气相对速度旋转升力向量实现。modelAoA=FALSE 时退回旧版（当前姿态的
// Cl/Cd，aoaCmd 只记录）。
// sepDragFactor：把 FAR 阻力乘一个系数，补上 SEP 舵面未进入 FAR AEROFORCE
// 的附加阻力。2026-12-20 v62 诊断在 AoA70/q≈0.037 下测得 FAR 阻力约需
// ×1.31；默认先取 1.30，可通过 params["sepDragFactor"] 调整。
//
// 输出沿用统一 lexicon，并附加 rangeToGo/crossRange/handoverMiss/
// terminalV/terminalH/predictSeconds/steps/endLat/endLng。

// GEOPOSITIONOF 坐标系判别结果；失败 lexicon 也回传最近一次判别的值，
// 避免把“预测失败”误读成“坐标系是 body-centered”。
GLOBAL PR_INT_GEO_SHIP_RAW IS FALSE.

FUNCTION pr_int_fail {
    PARAMETER failMessage.

    RETURN LEXICON(
        "ok", FALSE,
        "source", "integrator",
        "valid", FALSE,
        "reason", failMessage,
        "sampleTime", TIME:SECONDS,
        "age", 0,
        "impactGeo", "",
        "impactPos", V(0, 0, 0),
        "impactTime", -1,
        "miss", -1,
        "rangeToGo", -1,
        "crossRange", -1,
        "handoverMiss", -1,
        "terminalV", 0,
        "terminalH", 0,
        "predictSeconds", 0,
        "steps", 0,
        "endLat", 0,
        "endLng", 0,
        "geoShipRaw", PR_INT_GEO_SHIP_RAW,
        "refR", V(0, 0, 0),
        "refV", V(0, 0, 0),
        "refTime", 0,
        "spinSign", 1,
        "vRotEast", 0
    ).
}

// 球面大圆距离（m）。
FUNCTION pr_int_geo_distance {
    PARAMETER lat1.
    PARAMETER lng1.
    PARAMETER lat2.
    PARAMETER lng2.

    LOCAL dLat IS lat2 - lat1.
    LOCAL dLng IS lng2 - lng1.
    LOCAL sinLat IS SIN(dLat / 2).
    LOCAL sinLng IS SIN(dLng / 2).
    LOCAL a IS sinLat * sinLat
        + COS(lat1) * COS(lat2) * sinLng * sinLng.
    SET a TO MAX(0, MIN(1, a)).
    RETURN 2 * SHIP:BODY:RADIUS * ARCSIN(SQRT(a))
        * CONSTANT:PI / 180.
}

// 初始方位角（deg，北=0，东=90）。
FUNCTION pr_int_bearing {
    PARAMETER lat1.
    PARAMETER lng1.
    PARAMETER lat2.
    PARAMETER lng2.

    LOCAL dLng IS lng2 - lng1.
    LOCAL y IS SIN(dLng) * COS(lat2).
    LOCAL x IS COS(lat1) * SIN(lat2)
        - SIN(lat1) * COS(lat2) * COS(dLng).
    RETURN ARCTAN2(y, x).
}

// 点 P 相对 A->B 大圆路径的带符号偏航距离（m）；右正。
FUNCTION pr_int_cross_track {
    PARAMETER latA.
    PARAMETER lngA.
    PARAMETER latB.
    PARAMETER lngB.
    PARAMETER latP.
    PARAMETER lngP.

    LOCAL dAP IS pr_int_geo_distance(latA, lngA, latP, lngP)
        / SHIP:BODY:RADIUS * 180 / CONSTANT:PI.
    LOCAL brgAP IS pr_int_bearing(latA, lngA, latP, lngP).
    LOCAL brgAB IS pr_int_bearing(latA, lngA, latB, lngB).
    LOCAL x IS SIN(dAP) * SIN(brgAP - brgAB).
    SET x TO MAX(-1, MIN(1, x)).
    RETURN ARCSIN(x) * SHIP:BODY:RADIUS * CONSTANT:PI / 180.
}

// 带符号沿航迹距离（m）：正=越过 B 方向，负=未及。
FUNCTION pr_int_along_track {
    PARAMETER latA.
    PARAMETER lngA.
    PARAMETER latB.
    PARAMETER lngB.
    PARAMETER latP.
    PARAMETER lngP.

    LOCAL d IS pr_int_geo_distance(latA, lngA, latP, lngP).
    LOCAL x IS pr_int_cross_track(latA, lngA, latB, lngB, latP, lngP).
    LOCAL along IS SQRT(MAX(0, d * d - x * x)).
    LOCAL dB IS pr_int_bearing(latA, lngA, latP, lngP)
        - pr_int_bearing(latA, lngA, latB, lngB).
    IF COS(dB) < 0 { RETURN 0 - along. }
    RETURN along.
}

// 一步加速度：中心重力 + FAR 气动。
// modelAoA=TRUE 时按命令 AoA 构造相对气流向量查询 FAR（含 AoA 对阻力/升力
// 的影响），再用 bankCmd 旋转升力；FALSE 时保留旧版“当前姿态气动力 + 几何
// 旋转升力”模型（aoaCmd 只记录，不改变气动）。
FUNCTION pr_int_accel {
    PARAMETER rVec.
    PARAMETER vVec.
    PARAMETER massNow.
    PARAMETER Rbody.
    PARAMETER muBody.
    PARAMETER omega.
    PARAMETER aoaCmd.
    PARAMETER bankCmd.
    PARAMETER modelAoA.
    PARAMETER sepDragFactor.
    PARAMETER alphaProfile.

    LOCAL altNow IS rVec:MAG - Rbody.
    LOCAL vRel IS vVec - VCRS(omega, rVec).
    LOCAL rMag IS MAX(1, rVec:MAG).
    LOCAL gVec IS -muBody * rVec / (rMag ^ 3).
    LOCAL aeroAccel IS V(0, 0, 0).

    IF (altNow > 0) AND (vRel:MAG > 1) {
        LOCAL forceResult IS LEXICON(
            "ok", FALSE, "reason", "", "force", V(0, 0, 0)
        ).

        IF modelAoA {
            // 用当前机体轴构造“命令 AoA”的相对气流：保持 F/T 平面速度与
            // 侧滑分量，只改 F/T 分量（正 AoA = 气流从腹部来，vT<0）。
            LOCAL foreNow IS SHIP:FACING:FOREVECTOR.
            LOCAL topNow IS SHIP:FACING:TOPVECTOR.
            LOCAL starNow IS SHIP:FACING:STARVECTOR.
            LOCAL vF IS VDOT(vRel, foreNow).
            LOCAL vT IS VDOT(vRel, topNow).
            LOCAL vS IS VDOT(vRel, starNow).
            LOCAL planarMag IS SQRT(vF * vF + vT * vT).
            LOCAL aoaUse IS MAX(0, MIN(90, aoaCmd)).
            // 可选的预测用 AoA 高度剖面（transition）：把未来 nominal ramp
            // 计入 p0，而不是把当前目标当成全程常数。控制目标本身不变。
            IF alphaProfile:HASKEY("startAgl") {
                LOCAL pStartAgl IS alphaProfile["startAgl"].
                LOCAL pExitAgl IS alphaProfile["exitAgl"].
                LOCAL pSpan IS MAX(1, pStartAgl - pExitAgl).
                LOCAL pNow IS MAX(
                    0, MIN(1, (pStartAgl - altNow) / pSpan)
                ).
                SET pNow TO pNow * pNow * (3 - 2 * pNow).
                SET aoaUse TO (1 - pNow) * alphaProfile["startAoa"]
                    + pNow * alphaProfile["targetAoa"].
                SET aoaUse TO MAX(0, MIN(90, aoaUse)).
            }
            LOCAL aoaRad IS aoaUse * CONSTANT:PI / 180.
            LOCAL vSim IS (planarMag * COS(aoaRad)) * foreNow
                + (0 - planarMag * SIN(aoaRad)) * topNow
                + vS * starNow.
            SET forceResult TO pr_far_force_at(altNow, vSim).
            IF forceResult["ok"] {
                LOCAL forceAA IS forceResult["force"].
                LOCAL vSimHat IS vSim:NORMALIZED.
                LOCAL dragAA IS VDOT(forceAA, vSimHat).
                LOCAL liftVecAA IS forceAA - dragAA * vSimHat.
                LOCAL liftMagAA IS liftVecAA:MAG.
                LOCAL eV IS vRel:NORMALIZED.
                LOCAL eH IS VCRS(rVec, vRel).
                IF eH:MAG > 0.000001 {
                    SET eH TO eH:NORMALIZED.
                    LOCAL eUp IS (VCRS(eV, eH)):NORMALIZED.
                    LOCAL liftDirCmd IS (
                        ANGLEAXIS(bankCmd, eV) * eUp
                    ):NORMALIZED.
                    SET aeroAccel TO (
                        dragAA * sepDragFactor * eV + liftMagAA * liftDirCmd
                    ) / massNow.
                } ELSE {
                    SET aeroAccel TO forceAA / massNow.
                }
            }
        } ELSE {
            SET forceResult TO pr_far_force_at(altNow, vRel).
            IF forceResult["ok"] {
                LOCAL force IS forceResult["force"].
                LOCAL eV IS vRel:NORMALIZED.
                LOCAL eH IS VCRS(rVec, vRel).
                IF eH:MAG > 0.000001 {
                    SET eH TO eH:NORMALIZED.
                    LOCAL eUp IS (VCRS(eV, eH)):NORMALIZED.
                    LOCAL eSide IS (VCRS(eV, eUp)):NORMALIZED.
                    LOCAL dragComp IS VDOT(force, eV).
                    LOCAL liftVec IS force - dragComp * eV.
                    IF liftVec:MAG > 0.000001 {
                        LOCAL liftDirNow IS liftVec:NORMALIZED.
                        LOCAL bankNow IS VANG(liftDirNow, eUp).
                        IF VDOT(liftDirNow, eSide) < 0 {
                            SET bankNow TO 0 - bankNow.
                        }
                        LOCAL bankDelta IS bankCmd - bankNow.
                        LOCAL liftCmd IS ANGLEAXIS(bankDelta, eV) * liftVec.
                        SET aeroAccel TO (
                            dragComp * sepDragFactor * eV + liftCmd
                        ) / massNow.
                    } ELSE {
                        SET aeroAccel TO force / massNow.
                    }
                } ELSE {
                    SET aeroAccel TO force / massNow.
                }
            }
        }

        IF NOT forceResult["ok"] {
            RETURN LEXICON(
                "ok", FALSE,
                "reason", forceResult["reason"],
                "accel", V(0, 0, 0)
            ).
        }
    }

    RETURN LEXICON(
        "ok", TRUE,
        "reason", "",
        "accel", gVec + aeroAccel
    ).
}

// 主预测：从当前状态积分到 handoverAGL（目标地面 + handoverAGL）。
// aoaCmd 在 modelAoA=TRUE 时决定气动，FALSE 时只记录；bankCmd 是带符号倾侧角。
FUNCTION pr_int_predict {
    PARAMETER params.
    PARAMETER targetContext.
    PARAMETER aoaCmd.
    PARAMETER bankCmd.

    LOCAL tStart IS TIME:SECONDS.
    SET PR_INT_GEO_SHIP_RAW TO FALSE.
    LOCAL cap IS pr_far_capabilities().
    IF NOT cap["ok"] { RETURN pr_int_fail(cap["reason"]). }
    IF NOT targetContext:HASKEY("geo") {
        RETURN pr_int_fail("no target geo").
    }

    LOCAL targetGeo IS targetContext["geo"].
    LOCAL targetLat IS targetGeo:LAT.
    LOCAL targetLng IS targetGeo:LNG.

    LOCAL modelAoA IS TRUE.
    IF params:HASKEY("modelAoA") {
        SET modelAoA TO params["modelAoA"].
    }
    LOCAL sepDragFactor IS 1.30.
    IF params:HASKEY("sepDragFactor") {
        SET sepDragFactor TO params["sepDragFactor"].
    }
    SET sepDragFactor TO MAX(0, sepDragFactor).
    LOCAL alphaProfile IS LEXICON().
    IF params:HASKEY("alphaProfile") {
        SET alphaProfile TO params["alphaProfile"].
    }

    LOCAL handoverAGL IS 600.
    IF params:HASKEY("handoverAGL") {
        SET handoverAGL TO params["handoverAGL"].
    }
    LOCAL groundAlt IS 0.
    IF targetContext:HASKEY("groundAltitude") {
        SET groundAlt TO targetContext["groundAltitude"].
    }
    LOCAL handoverAlt IS groundAlt + handoverAGL.
    LOCAL predictGround IS TRUE.
    IF params:HASKEY("predictGround") {
        SET predictGround TO params["predictGround"].
    }
    LOCAL terminationAlt IS handoverAlt.
    IF predictGround { SET terminationAlt TO groundAlt. }

    // 可选：高空段专用跨音速细步长。entry/lowalt 不设置该键时保持原步长。
    LOCAL fineTransonic IS FALSE.
    IF params:HASKEY("fineTransonicStep") {
        SET fineTransonic TO params["fineTransonicStep"].
    }
    LOCAL fineStepAGLMin IS 20000.
    IF params:HASKEY("fineStepAGLMin") {
        SET fineStepAGLMin TO params["fineStepAGLMin"].
    }
    LOCAL fineStepAGLMax IS 40000.
    IF params:HASKEY("fineStepAGLMax") {
        SET fineStepAGLMax TO params["fineStepAGLMax"].
    }
    LOCAL fineStep IS 1.
    IF params:HASKEY("fineStep") {
        SET fineStep TO params["fineStep"].
    }

    // BODY:GEOPOSITIONOF 的输入坐标系用目标点做经纬度回环校准
    // （kOS 1.5.1 的 GeoCoordinates 没有 ALTITUDE 后缀）：
    // 传目标的 ship-raw 位置，若返回目标经纬度则它接受 ship-raw；
    // 否则按 body-centered 直接传 lastR。放在积分前，预测失败也能看到判别值。
    LOCAL refPos IS targetGeo:ALTITUDEPOSITION(handoverAlt).
    LOCAL refGeo IS SHIP:BODY:GEOPOSITIONOF(refPos).
    LOCAL refLatErr IS ABS(refGeo:LAT - targetLat).
    LOCAL refLngErr IS ABS(refGeo:LNG - targetLng).
    SET refLngErr TO MIN(refLngErr, 360 - refLngErr).
    LOCAL geoShipRaw IS (refLatErr < 0.01) AND (refLngErr < 0.01).
    SET PR_INT_GEO_SHIP_RAW TO geoShipRaw.

    LOCAL rVec IS -SHIP:BODY:POSITION.
    LOCAL vVec IS SHIP:VELOCITY:ORBIT.
    LOCAL shipMass IS MAX(0.001, SHIP:MASS).
    LOCAL Rbody IS SHIP:BODY:RADIUS.
    LOCAL muBody IS SHIP:BODY:MU.
    LOCAL rotPeriod IS MAX(1, ABS(SHIP:BODY:ROTATIONPERIOD)).
    LOCAL omega IS SHIP:BODY:ANGULARVEL.
    LOCAL vRot IS vVec - SHIP:VELOCITY:SURFACE.
    IF (omega:MAG > 0.000000001) AND (vRot:MAG > 1) {
        IF VDOT(VCRS(omega, rVec), vRot) < 0 {
            SET omega TO 0 - omega.
        }
    }

    LOCAL curGeo IS SHIP:GEOPOSITION.
    LOCAL curLat IS curGeo:LAT.
    LOCAL curLng IS curGeo:LNG.

    // 当地东向（kOS 1.5.1 没有 EAST）：LATLNG 经度切向量。
    LOCAL altGeoNow IS SHIP:ALTITUDE.
    LOCAL lngE IS curLng + 0.01.
    IF lngE > 180 { SET lngE TO lngE - 360. }
    LOCAL lngW IS curLng - 0.01.
    IF lngW < -180 { SET lngW TO lngW + 360. }
    LOCAL eEast IS (
        LATLNG(curLat, lngE):ALTITUDEPOSITION(altGeoNow)
        - LATLNG(curLat, lngW):ALTITUDEPOSITION(altGeoNow)
    ):NORMALIZED.
    LOCAL vRotEast IS 0.
    IF vRot:MAG > 1 { SET vRotEast TO VDOT(vRot, eEast). }
    LOCAL spinSign IS 1.
    IF vRotEast < 0 { SET spinSign TO -1. }

    LOCAL rangeToGo IS pr_int_geo_distance(
        curLat, curLng, targetLat, targetLng
    ).

    LOCAL refLookahead IS 2.
    IF params:HASKEY("refLookahead") {
        SET refLookahead TO params["refLookahead"].
    }
    LOCAL refR IS rVec.
    LOCAL refV IS vVec.
    LOCAL refTime IS 0.
    LOCAL refDone IS FALSE.

    LOCAL maxSteps IS 400.
    IF fineTransonic { SET maxSteps TO 600. }
    LOCAL stepCount IS 0.
    LOCAL tPred IS 0.
    LOCAL ended IS FALSE.
    LOCAL lastR IS rVec.
    LOCAL lastV IS vVec.

    UNTIL ended OR (stepCount >= maxSteps) {
        LOCAL altNow IS rVec:MAG - Rbody.
        LOCAL dt IS 1.
        IF fineTransonic AND (altNow >= fineStepAGLMin)
                AND (altNow <= fineStepAGLMax) {
            SET dt TO fineStep.
        } ELSE IF altNow > 40000 {
            SET dt TO 10.
        } ELSE IF altNow > 20000 {
            SET dt TO 4.
        } ELSE IF altNow > 5000 {
            SET dt TO 2.
        }

        // v21：已回退 v19 的固定步长 Euler；RK4 留待验证。
        LOCAL accelResult IS pr_int_accel(
            rVec, vVec, shipMass, Rbody, muBody, omega,
            aoaCmd, bankCmd, modelAoA, sepDragFactor, alphaProfile
        ).
        IF NOT accelResult["ok"] {
            RETURN pr_int_fail(accelResult["reason"]).
        }
        LOCAL a IS accelResult["accel"].
        LOCAL rNext IS rVec + vVec * dt.
        LOCAL vNext IS vVec + a * dt.
        LOCAL altNext IS rNext:MAG - Rbody.

        IF altNext <= terminationAlt {
            LOCAL frac IS 0.
            IF (altNow - altNext) > 0.000001 {
                SET frac TO (altNow - terminationAlt)
                    / (altNow - altNext).
            }
            SET frac TO MAX(0, MIN(1, frac)).
            SET lastR TO rVec + (rNext - rVec) * frac.
            SET lastV TO vVec + (vNext - vVec) * frac.
            SET tPred TO tPred + dt * frac.
            SET ended TO TRUE.
        } ELSE {
            SET lastR TO rNext.
            SET lastV TO vNext.
            SET tPred TO tPred + dt.
            SET rVec TO rNext.
            SET vVec TO vNext.
        }
        IF (NOT refDone) AND (tPred >= refLookahead) {
            SET refR TO lastR.
            SET refV TO lastV.
            SET refTime TO tPred.
            SET refDone TO TRUE.
        }
        SET stepCount TO stepCount + 1.
    }

    IF NOT ended {
        RETURN pr_int_fail("predictor max steps").
    }
    IF NOT refDone {
        SET refR TO lastR.
        SET refV TO lastV.
        SET refTime TO tPred.
    }

    LOCAL endAlt IS lastR:MAG - Rbody.
    LOCAL pShip IS lastR.
    IF geoShipRaw { SET pShip TO lastR + SHIP:BODY:POSITION. }
    LOCAL endGeo IS SHIP:BODY:GEOPOSITIONOF(pShip).
    LOCAL endLat IS endGeo:LAT.
    // 目标体固连：未来时刻的经度按自转周期回退（顺行减、逆行加）
    LOCAL endLng IS endGeo:LNG
        - spinSign * 360 * tPred / rotPeriod.
    IF endLng > 180 { SET endLng TO endLng - 360. }
    IF endLng < -180 { SET endLng TO endLng + 360. }

    LOCAL handoverMiss IS pr_int_geo_distance(
        endLat, endLng, targetLat, targetLng
    ).
    LOCAL crossRange IS pr_int_cross_track(
        curLat, curLng, targetLat, targetLng, endLat, endLng
    ).
    LOCAL impactGeo IS LATLNG(endLat, endLng).
    LOCAL impactPos IS impactGeo:ALTITUDEPOSITION(
        MAX(0, terminationAlt)
    ).
    LOCAL elapsed IS TIME:SECONDS - tStart.

    RETURN LEXICON(
        "ok", TRUE,
        "source", "integrator",
        "valid", TRUE,
        "reason", "",
        "sampleTime", TIME:SECONDS,
        "age", 0,
        "impactGeo", impactGeo,
        "impactPos", impactPos,
        "impactTime", TIME:SECONDS + tPred,
        "miss", handoverMiss,
        "rangeToGo", rangeToGo,
        "crossRange", crossRange,
        "handoverMiss", handoverMiss,
        "terminalV", lastV:MAG,
        "terminalH", MAX(0, endAlt - groundAlt),
        "predictSeconds", elapsed,
        "steps", stepCount,
        "modelAoA", modelAoA,
        "sepDragFactor", sepDragFactor,
        "endLat", endLat,
        "endLng", endLng,
        "geoShipRaw", geoShipRaw,
        "refR", refR,
        "refV", refV,
        "refTime", refTime,
        "spinSign", spinSign,
        "vRotEast", vRotEast
    ).
}
