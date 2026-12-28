// 离轨段二体轨道工具（不依赖 FAR）。
// M1：读取当前 LEO 状态，传播到 entry interface，输出 FPA/速度。
// 该文件只做无动力传播；不在飞行段执行 LOCK 控制或写油门。

GLOBAL PR_ORB_BUILD IS "v1".

FUNCTION pr_orb_fail {
    PARAMETER failMessage.

    RETURN LEXICON(
        "ok", FALSE,
        "reason", failMessage,
        "r", V(0, 0, 0),
        "v", V(0, 0, 0),
        "time", 0,
        "fpa", 0,
        "speed", 0
    ).
}

// 当前活动飞船的轨道状态。r 是 body-centered 位置；v 是轨道惯性速度。
FUNCTION pr_orb_state {
    LOCAL shipBody IS SHIP:BODY.
    LOCAL currentOrbit IS SHIP:ORBIT.
    LOCAL bodyRadius IS shipBody:RADIUS.
    LOCAL rVec IS -shipBody:POSITION.

    RETURN LEXICON(
        "ok", TRUE,
        "reason", "",
        "r", rVec,
        "v", SHIP:VELOCITY:ORBIT,
        "mu", shipBody:MU,
        "radius", bodyRadius,
        "alt", rVec:MAG - bodyRadius,
        "ap", currentOrbit:APOAPSIS,
        "pe", currentOrbit:PERIAPSIS,
        "period", currentOrbit:PERIOD,
        "inc", currentOrbit:INCLINATION,
        "ecc", currentOrbit:ECCENTRICITY,
        "sma", currentOrbit:SEMIMAJORAXIS,
        "lan", currentOrbit:LAN,
        "argPe", currentOrbit:ARGUMENTOFPERIAPSIS,
        "trueAnomaly", currentOrbit:TRUEANOMALY,
        "body", shipBody:NAME
    ).
}

FUNCTION pr_orb_accel {
    PARAMETER rVec.
    PARAMETER gravMu.

    LOCAL rMag IS rVec:MAG.
    IF rMag < 0.001 { RETURN V(0, 0, 0). }
    RETURN -gravMu * rVec / (rMag * rMag * rMag).
}

// 二体 RK4 单步。dt 单位秒。
FUNCTION pr_orb_rk4 {
    PARAMETER rVec.
    PARAMETER vVec.
    PARAMETER gravMu.
    PARAMETER dt.

    LOCAL a1 IS pr_orb_accel(rVec, gravMu).
    LOCAL r2 IS rVec + vVec * (dt / 2).
    LOCAL v2 IS vVec + a1 * (dt / 2).
    LOCAL a2 IS pr_orb_accel(r2, gravMu).
    LOCAL r3 IS rVec + v2 * (dt / 2).
    LOCAL v3 IS vVec + a2 * (dt / 2).
    LOCAL a3 IS pr_orb_accel(r3, gravMu).
    LOCAL r4 IS rVec + v3 * dt.
    LOCAL v4 IS vVec + a3 * dt.
    LOCAL a4 IS pr_orb_accel(r4, gravMu).

    LOCAL rNext IS rVec + (vVec + 2 * v2 + 2 * v3 + v4) * (dt / 6).
    LOCAL vNext IS vVec + (a1 + 2 * a2 + 2 * a3 + a4) * (dt / 6).

    RETURN LEXICON("r", rNext, "v", vNext).
}

// 二体滑行，不检测 entry interface。
FUNCTION pr_orb_coast {
    PARAMETER rVec.
    PARAMETER vVec.
    PARAMETER gravMu.
    PARAMETER dt.
    PARAMETER maxTime.

    LOCAL tNow IS 0.
    LOCAL rNow IS rVec.
    LOCAL vNow IS vVec.
    LOCAL steps IS 0.

    UNTIL tNow >= maxTime {
        LOCAL stepDt IS MIN(dt, maxTime - tNow).
        LOCAL nextState IS pr_orb_rk4(rNow, vNow, gravMu, stepDt).
        SET rNow TO nextState["r"].
        SET vNow TO nextState["v"].
        SET tNow TO tNow + stepDt.
        SET steps TO steps + 1.
    }

    RETURN LEXICON(
        "ok", TRUE,
        "reason", "",
        "r", rNow,
        "v", vNow,
        "time", tNow,
        "steps", steps
    ).
}

// 二体轨道当前近拱点高度（m，相对 body 半径）。
FUNCTION pr_orb_perigee_alt {
    PARAMETER rVec.
    PARAMETER vVec.
    PARAMETER gravMu.
    PARAMETER bodyRadius.

    LOCAL hVec IS VCRS(rVec, vVec).
    LOCAL hMag IS hVec:MAG.
    LOCAL eVec IS VCRS(vVec, hVec) / gravMu - rVec / rVec:MAG.
    LOCAL eccNow IS eVec:MAG.
    LOCAL denom IS 1 + eccNow.
    IF denom < 0.000001 { RETURN -1.0e20. }

    RETURN hMag * hMag / (gravMu * denom) - bodyRadius.
}

FUNCTION pr_orb_fpa {
    PARAMETER rVec.
    PARAMETER vVec.

    LOCAL rMag IS rVec:MAG.
    LOCAL vMag IS vVec:MAG.
    IF (rMag < 0.001) OR (vMag < 0.001) { RETURN 0. }
    LOCAL sinGamma IS VDOT(vVec, rVec / rMag) / vMag.
    SET sinGamma TO MAX(-1, MIN(1, sinGamma)).
    RETURN ARCSIN(sinGamma).
}

// 传播到指定 AGL 的 entry interface。
// 只在下降穿越时返回；若近拱点仍高于 interface，则不做长时间盲扫。
// 目标点/未来时刻的地面坐标上下文。预测轨道仍用惯性状态，目标经纬度
// 固定在天体固连系；未来经度按 Earth 自转回退，避免把当前 pad3 当成
// entry 时刻的目标。
FUNCTION pr_orb_geo_context {
    PARAMETER targetGeo.
    PARAMETER testAlt.

    LOCAL shipBody IS SHIP:BODY.
    LOCAL targetLat IS targetGeo:LAT.
    LOCAL targetLng IS targetGeo:LNG.
    LOCAL refPos IS targetGeo:ALTITUDEPOSITION(testAlt).
    LOCAL refGeo IS shipBody:GEOPOSITIONOF(refPos).
    LOCAL refLatErr IS ABS(refGeo:LAT - targetLat).
    LOCAL refLngErr IS ABS(refGeo:LNG - targetLng).
    SET refLngErr TO MIN(refLngErr, 360 - refLngErr).
    LOCAL geoShipRaw IS (refLatErr < 0.01) AND (refLngErr < 0.01).

    LOCAL rGeoVec IS -shipBody:POSITION.
    LOCAL vGeoVec IS SHIP:VELOCITY:ORBIT.
    LOCAL rotPeriod IS MAX(1, ABS(shipBody:ROTATIONPERIOD)).
    LOCAL omegaVec IS shipBody:ANGULARVEL.
    LOCAL vRotVec IS vGeoVec - SHIP:VELOCITY:SURFACE.
    LOCAL spinSign IS 1.
    IF (omegaVec:MAG > 0.000000001) AND (vRotVec:MAG > 1) {
        IF VDOT(VCRS(omegaVec, rGeoVec), vRotVec) < 0 {
            SET spinSign TO -1.
        }
    }

    RETURN LEXICON(
        "ok", TRUE,
        "reason", "",
        "geoShipRaw", geoShipRaw,
        "spinSign", spinSign,
        "rotPeriod", rotPeriod,
        "targetLat", targetLat,
        "targetLng", targetLng
    ).
}

FUNCTION pr_orb_geo_at {
    PARAMETER rVec.
    PARAMETER elapsed.
    PARAMETER geoCtx.

    LOCAL pRaw IS rVec.
    IF geoCtx["geoShipRaw"] {
        SET pRaw TO rVec + SHIP:BODY:POSITION.
    }
    LOCAL geoNow IS SHIP:BODY:GEOPOSITIONOF(pRaw).
    LOCAL lngNow IS geoNow:LNG
        - geoCtx["spinSign"] * 360 * elapsed / geoCtx["rotPeriod"].
    IF lngNow > 180 { SET lngNow TO lngNow - 360. }
    IF lngNow < -180 { SET lngNow TO lngNow + 360. }

    RETURN LEXICON("lat", geoNow:LAT, "lng", lngNow).
}

FUNCTION pr_orb_geo_distance {
    PARAMETER lat1.
    PARAMETER lng1.
    PARAMETER lat2.
    PARAMETER lng2.
    PARAMETER bodyRadius.

    LOCAL dLat IS lat2 - lat1.
    LOCAL dLng IS lng2 - lng1.
    LOCAL sinLat IS SIN(dLat / 2).
    LOCAL sinLng IS SIN(dLng / 2).
    LOCAL havA IS sinLat * sinLat
        + COS(lat1) * COS(lat2) * sinLng * sinLng.
    SET havA TO MAX(0, MIN(1, havA)).
    RETURN 2 * bodyRadius * ARCSIN(SQRT(havA))
        * CONSTANT:PI / 180.
}

FUNCTION pr_orb_to_interface {
    PARAMETER rVec.
    PARAMETER vVec.
    PARAMETER gravMu.
    PARAMETER bodyRadius.
    PARAMETER interfaceAlt.
    PARAMETER dt.
    PARAMETER maxTime.

    IF pr_orb_perigee_alt(rVec, vVec, gravMu, bodyRadius) > interfaceAlt {
        RETURN pr_orb_fail("orbital perigee above entry interface").
    }

    LOCAL rNow IS rVec.
    LOCAL vNow IS vVec.
    LOCAL tNow IS 0.
    LOCAL steps IS 0.
    LOCAL altNow IS rNow:MAG - bodyRadius.

    IF altNow <= interfaceAlt {
        RETURN LEXICON(
            "ok", FALSE,
            "reason", "already at or below entry interface",
            "r", rNow, "v", vNow, "time", 0,
            "fpa", pr_orb_fpa(rNow, vNow),
            "speed", vNow:MAG,
            "steps", 0
        ).
    }

    UNTIL tNow >= maxTime {
        LOCAL stepDt IS MIN(dt, maxTime - tNow).
        LOCAL nextState IS pr_orb_rk4(rNow, vNow, gravMu, stepDt).
        LOCAL rNext IS nextState["r"].
        LOCAL vNext IS nextState["v"].
        LOCAL altNext IS rNext:MAG - bodyRadius.

        IF (altNext <= interfaceAlt) AND (altNow > interfaceAlt) {
            LOCAL frac IS 0.
            IF (altNow - altNext) > 0.000001 {
                SET frac TO (altNow - interfaceAlt)
                    / (altNow - altNext).
            }
            SET frac TO MAX(0, MIN(1, frac)).
            LOCAL rEntry IS rNow + (rNext - rNow) * frac.
            LOCAL vEntry IS vNow + (vNext - vNow) * frac.
            RETURN LEXICON(
                "ok", TRUE,
                "reason", "",
                "r", rEntry,
                "v", vEntry,
                "time", tNow + stepDt * frac,
                "fpa", pr_orb_fpa(rEntry, vEntry),
                "speed", vEntry:MAG,
                "steps", steps + 1
            ).
        }

        SET rNow TO rNext.
        SET vNow TO vNext.
        SET tNow TO tNow + stepDt.
        SET altNow TO altNext.
        SET steps TO steps + 1.
    }

    RETURN pr_orb_fail("entry interface not reached within maxTime").
}
