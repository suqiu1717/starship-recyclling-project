// 离轨规划（M2a）：在固定目标近地点下扫描未来点火时刻，寻找最接近
// pad3 entry point 的回收 pass。
//
// 目标经纬度是 body-fixed；轨道传播在惯性状态上完成，entry 经度按地球
// 自转回退到 entry 时刻。当前只扫描“当前 LEO 轨道的未来轨道”，不执行
// 点火，也不考虑 entry uprange 偏移/法向修正。

GLOBAL PR_DEO_BUILD IS "v2".

// 从 pad3 沿目标轨道的 incoming ground-track 反方向移动 entryUprange，
// 作为 entry interface 目标点。选择不会超出轨道倾角可达范围的分支。
FUNCTION pr_deo_entry_target {
    PARAMETER targetGeo.
    PARAMETER inclination.
    PARAMETER entryUprange.
    PARAMETER bodyRadius.

    LOCAL targetLat IS targetGeo:LAT.
    LOCAL targetLng IS targetGeo:LNG.
    LOCAL incNow IS inclination.
    IF incNow > 90 { SET incNow TO 180 - incNow. }
    IF ABS(targetLat) > incNow + 0.5 {
        RETURN LEXICON("ok", FALSE, "reason", "target latitude not reachable").
    }
    LOCAL sinAz IS COS(incNow) / COS(targetLat).
    IF ABS(sinAz) > 1 {
        RETURN LEXICON("ok", FALSE, "reason", "no ground-track azimuth").
    }
    LOCAL azAsc IS ARCSIN(sinAz).
    LOCAL bearingAsc IS azAsc + 180.
    LOCAL bearingDesc IS 360 - azAsc.
    LOCAL angDeg IS entryUprange / bodyRadius * 180 / CONSTANT:PI.

    LOCAL geoAsc IS pr_deo_gc_dest(
        targetLat, targetLng, bearingAsc, angDeg
    ).
    LOCAL geoDesc IS pr_deo_gc_dest(
        targetLat, targetLng, bearingDesc, angDeg
    ).

    IF ABS(geoAsc["lat"]) <= incNow + 0.5 {
        RETURN LEXICON(
            "ok", TRUE, "reason", "",
            "branch", "ascending",
            "bearing", bearingAsc,
            "lat", geoAsc["lat"],
            "lng", geoAsc["lng"],
            "geo", LATLNG(geoAsc["lat"], geoAsc["lng"])
        ).
    }
    IF ABS(geoDesc["lat"]) <= incNow + 0.5 {
        RETURN LEXICON(
            "ok", TRUE, "reason", "",
            "branch", "descending",
            "bearing", bearingDesc,
            "lat", geoDesc["lat"],
            "lng", geoDesc["lng"],
            "geo", LATLNG(geoDesc["lat"], geoDesc["lng"])
        ).
    }
    RETURN LEXICON("ok", FALSE, "reason", "no uprange entry target").
}

// Great-circle destination（bearing 从北顺时针，distance 用角度表示）。
FUNCTION pr_deo_gc_dest {
    PARAMETER lat1.
    PARAMETER lng1.
    PARAMETER bearing.
    PARAMETER angDeg.

    LOCAL sinLat1 IS SIN(lat1).
    LOCAL cosLat1 IS COS(lat1).
    LOCAL sinAng IS SIN(angDeg).
    LOCAL cosAng IS COS(angDeg).
    LOCAL sinLat2 IS sinLat1 * cosAng
        + cosLat1 * sinAng * COS(bearing).
    SET sinLat2 TO MAX(-1, MIN(1, sinLat2)).
    LOCAL lat2 IS ARCSIN(sinLat2).
    LOCAL yTerm IS SIN(bearing) * sinAng * cosLat1.
    LOCAL xTerm IS cosAng - sinLat1 * SIN(lat2).
    LOCAL lng2 IS lng1 + ARCTAN2(yTerm, xTerm).
    IF lng2 > 180 { SET lng2 TO lng2 - 360. }
    IF lng2 < -180 { SET lng2 TO lng2 + 360. }
    RETURN LEXICON("lat", lat2, "lng", lng2).
}

FUNCTION pr_deo_dv_for_perigee {
    PARAMETER rVec.
    PARAMETER vVec.
    PARAMETER gravMu.
    PARAMETER bodyRadius.
    PARAMETER targetPerigeeAlt.

    LOCAL lowDv IS 0.
    LOCAL highDv IS 2000.
    LOCAL iter IS 0.
    UNTIL iter >= 24 {
        LOCAL midDv IS (lowDv + highDv) / 2.
        LOCAL testV IS vVec - vVec:NORMALIZED * midDv.
        LOCAL peNow IS pr_orb_perigee_alt(
            rVec, testV, gravMu, bodyRadius
        ).
        IF peNow > targetPerigeeAlt {
            SET lowDv TO midDv.
        } ELSE {
            SET highDv TO midDv.
        }
        SET iter TO iter + 1.
    }
    RETURN (lowDv + highDv) / 2.
}

// 2D 扫描：外层 TIG，内层目标近地点。用于寻找更接近 entry target 的
// TIG + target-perigee 组合；目标是 future entry interface，而不是 pad 本身。
FUNCTION pr_deo_scan_2d {
    PARAMETER targetGeo.
    PARAMETER targetPerigeeList.
    PARAMETER interfaceAlt.
    PARAMETER scanDuration.
    PARAMETER scanStep.
    PARAMETER maxEntryTime.

    LOCAL stateNow IS pr_orb_state().
    IF NOT stateNow["ok"] {
        RETURN LEXICON(
            "ok", FALSE, "reason", stateNow["reason"],
            "bestWait", -1, "bestDistance", -1
        ).
    }
    LOCAL geoCtx IS pr_orb_geo_context(targetGeo, interfaceAlt).
    LOCAL rNow IS stateNow["r"].
    LOCAL vNow IS stateNow["v"].
    LOCAL waitNow IS 0.
    LOCAL bestFound IS FALSE.
    LOCAL bestDistance IS 1.0e20.
    LOCAL bestWait IS -1.
    LOCAL bestPerigee IS 0.
    LOCAL bestDv IS 0.
    LOCAL bestEntryLat IS 0.
    LOCAL bestEntryLng IS 0.
    LOCAL bestEntryFpa IS 0.
    LOCAL bestEntrySpeed IS 0.
    LOCAL bestEntryTime IS -1.

    UNTIL waitNow >= scanDuration {
        FOR targetPe IN targetPerigeeList {
            LOCAL targetDv IS pr_deo_dv_for_perigee(
                rNow, vNow, stateNow["mu"], stateNow["radius"],
                targetPe
            ).
            LOCAL vBurn IS vNow - vNow:NORMALIZED * targetDv.
            LOCAL entryTest IS pr_orb_to_interface(
                rNow, vBurn, stateNow["mu"], stateNow["radius"],
                interfaceAlt, 10, maxEntryTime
            ).
            IF entryTest["ok"] {
                LOCAL entryGeo IS pr_orb_geo_at(
                    entryTest["r"],
                    waitNow + entryTest["time"],
                    geoCtx
                ).
                LOCAL dNow IS pr_orb_geo_distance(
                    entryGeo["lat"], entryGeo["lng"],
                    geoCtx["targetLat"], geoCtx["targetLng"],
                    stateNow["radius"]
                ).
                IF (NOT bestFound) OR (dNow < bestDistance) {
                    SET bestFound TO TRUE.
                    SET bestDistance TO dNow.
                    SET bestWait TO waitNow.
                    SET bestPerigee TO targetPe.
                    SET bestDv TO targetDv.
                    SET bestEntryLat TO entryGeo["lat"].
                    SET bestEntryLng TO entryGeo["lng"].
                    SET bestEntryFpa TO entryTest["fpa"].
                    SET bestEntrySpeed TO entryTest["speed"].
                    SET bestEntryTime TO waitNow + entryTest["time"].
                }
            }
        }

        LOCAL nextCoast IS pr_orb_coast(
            rNow, vNow, stateNow["mu"], 10, scanStep
        ).
        IF NOT nextCoast["ok"] {
            RETURN LEXICON(
                "ok", FALSE,
                "reason", "scan coast failed: " + nextCoast["reason"],
                "bestWait", -1, "bestDistance", -1
            ).
        }
        SET rNow TO nextCoast["r"].
        SET vNow TO nextCoast["v"].
        SET waitNow TO waitNow + scanStep.
    }

    IF NOT bestFound {
        RETURN LEXICON(
            "ok", FALSE, "reason", "no entry candidate",
            "bestWait", -1, "bestDistance", -1
        ).
    }
    RETURN LEXICON(
        "ok", TRUE,
        "reason", "",
        "bestWait", bestWait,
        "bestPerigee", bestPerigee,
        "bestDv", bestDv,
        "bestDistance", bestDistance,
        "bestEntryLat", bestEntryLat,
        "bestEntryLng", bestEntryLng,
        "bestEntryFpa", bestEntryFpa,
        "bestEntrySpeed", bestEntrySpeed,
        "bestEntryTime", bestEntryTime
    ).
}

FUNCTION pr_deo_scan_entry {
    PARAMETER targetGeo.
    PARAMETER targetPerigeeAlt.
    PARAMETER interfaceAlt.
    PARAMETER scanDuration.
    PARAMETER scanStep.
    PARAMETER maxEntryTime.

    LOCAL stateNow IS pr_orb_state().
    IF NOT stateNow["ok"] {
        RETURN LEXICON(
            "ok", FALSE, "reason", stateNow["reason"],
            "bestWait", -1, "bestDistance", -1
        ).
    }
    LOCAL geoCtx IS pr_orb_geo_context(targetGeo, interfaceAlt).
    LOCAL rNow IS stateNow["r"].
    LOCAL vNow IS stateNow["v"].
    LOCAL waitNow IS 0.
    LOCAL bestFound IS FALSE.
    LOCAL bestDistance IS 1.0e20.
    LOCAL bestWait IS -1.
    LOCAL bestEntryLat IS 0.
    LOCAL bestEntryLng IS 0.
    LOCAL bestEntryFpa IS 0.
    LOCAL bestEntrySpeed IS 0.
    LOCAL bestEntryTime IS -1.
    LOCAL bestDv IS 0.

    UNTIL waitNow >= scanDuration {
        LOCAL targetDv IS pr_deo_dv_for_perigee(
            rNow, vNow, stateNow["mu"], stateNow["radius"],
            targetPerigeeAlt
        ).
        LOCAL vBurn IS vNow - vNow:NORMALIZED * targetDv.
        LOCAL entryTest IS pr_orb_to_interface(
            rNow, vBurn, stateNow["mu"], stateNow["radius"],
            interfaceAlt, 10, maxEntryTime
        ).
        IF entryTest["ok"] {
            LOCAL entryGeo IS pr_orb_geo_at(
                entryTest["r"],
                waitNow + entryTest["time"],
                geoCtx
            ).
            LOCAL dNow IS pr_orb_geo_distance(
                entryGeo["lat"], entryGeo["lng"],
                geoCtx["targetLat"], geoCtx["targetLng"],
                stateNow["radius"]
            ).
            IF (NOT bestFound) OR (dNow < bestDistance) {
                SET bestFound TO TRUE.
                SET bestDistance TO dNow.
                SET bestWait TO waitNow.
                SET bestEntryLat TO entryGeo["lat"].
                SET bestEntryLng TO entryGeo["lng"].
                SET bestEntryFpa TO entryTest["fpa"].
                SET bestEntrySpeed TO entryTest["speed"].
                SET bestEntryTime TO waitNow + entryTest["time"].
                SET bestDv TO targetDv.
            }
        }

        LOCAL nextCoast IS pr_orb_coast(
            rNow, vNow, stateNow["mu"], 10, scanStep
        ).
        IF NOT nextCoast["ok"] {
            RETURN LEXICON(
                "ok", FALSE,
                "reason", "scan coast failed: " + nextCoast["reason"],
                "bestWait", -1, "bestDistance", -1
            ).
        }
        SET rNow TO nextCoast["r"].
        SET vNow TO nextCoast["v"].
        SET waitNow TO waitNow + scanStep.
    }

    IF NOT bestFound {
        RETURN LEXICON(
            "ok", FALSE, "reason", "no entry candidate",
            "bestWait", -1, "bestDistance", -1
        ).
    }
    RETURN LEXICON(
        "ok", TRUE,
        "reason", "",
        "bestWait", bestWait,
        "bestDistance", bestDistance,
        "bestEntryLat", bestEntryLat,
        "bestEntryLng", bestEntryLng,
        "bestEntryFpa", bestEntryFpa,
        "bestEntrySpeed", bestEntrySpeed,
        "bestEntryTime", bestEntryTime,
        "bestDv", bestDv
    ).
}
