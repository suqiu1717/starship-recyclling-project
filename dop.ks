// M1 离轨探针：
// 读取当前 LEO 轨道，验证二体传播到 150 km entry interface 的 FPA/速度；
// 只打印结果，不进行点火、不锁定 steering、不改变油门。

RUNONCEPATH("0:/predict/orbit.ks").
RUNONCEPATH("0:/predict/deorbit.ks").

FUNCTION dop_log {
    PARAMETER logText.

    PRINT logText.
    LOG logText TO "0:/logs/deorbit.log".
}

FUNCTION dop_bool {
    PARAMETER flagValue.

    IF flagValue { RETURN "1". }
    RETURN "0".
}

FUNCTION dop_run {
LOCAL stateResult IS pr_orb_state().
IF NOT stateResult["ok"] {
    dop_log("DOP probe failed: " + stateResult["reason"]).
    RETURN.
}

LOCAL bodyName IS stateResult["body"].
LOCAL inclination IS stateResult["inc"].
LOCAL bodyRadius IS stateResult["radius"].
LOCAL gravMu IS stateResult["mu"].
LOCAL entryAlt IS 150000.
LOCAL isLeo IS TRUE.
IF (stateResult["pe"] <= entryAlt) OR (stateResult["ecc"] > 0.05) {
    SET isLeo TO FALSE.
}

dop_log("DOP probe build=" + PR_ORB_BUILD
    + " body=" + bodyName
    + " alt=" + ROUND(stateResult["alt"], 1)
    + " ap=" + ROUND(stateResult["ap"], 1)
    + " pe=" + ROUND(stateResult["pe"], 1)
    + " period=" + ROUND(stateResult["period"], 1)
    + " inc=" + ROUND(inclination, 3)
    + " ecc=" + ROUND(stateResult["ecc"], 6)
    + " orbitClass=" + (CHOOSE "LEO" IF isLeo ELSE "non-LEO")).

// pad3 只用于 M1 的目标可读性和倾角可达性检查；不参与本探针的 FPA 扫描。
LOCAL targetName IS "pad3".
LOCAL targetFound IS FALSE.
LOCAL targetGeo IS "".
FOR wp IN ALLWAYPOINTS() {
    IF (wp:NAME = targetName)
        AND (wp:GEOPOSITION:BODY:NAME = bodyName) {
        SET targetGeo TO wp:GEOPOSITION.
        SET targetFound TO TRUE.
    }
}
IF targetFound {
    LOCAL maxLat IS MIN(inclination, 180 - inclination).
    LOCAL reachable IS ABS(targetGeo:LAT) <= maxLat + 0.5.
    dop_log("DOP target name=" + targetName
        + " lat=" + ROUND(targetGeo:LAT, 4)
        + " lng=" + ROUND(targetGeo:LNG, 4)
        + " reachableByInclination=" + dop_bool(reachable)).
} ELSE {
    dop_log("DOP target not found: " + targetName).
}

IF NOT isLeo {
    dop_log("DOP orbit is non-LEO (pe<=entryAlt or ecc>0.05); FPA scan skipped").
    RETURN.
}

// 只做纯 retrograde 脉冲；这是 M1 入口 FPA 扫描，不是最终求解器。
// wait=0 表示当前时刻立即点火；其余为沿当前轨道先滑行。
LOCAL burnDvList IS LIST(20, 40, 60, 80, 120, 160, 200, 250).
LOCAL waitList IS LIST(0, 600, 1200).
LOCAL dt IS 10.
LOCAL maxTime IS 6 * 3600.

FOR waitSeconds IN waitList {
    LOCAL coastResult IS pr_orb_coast(
        stateResult["r"], stateResult["v"], gravMu, dt, waitSeconds
    ).
    IF NOT coastResult["ok"] {
        dop_log("DOP wait=" + waitSeconds
            + " coast failed: " + coastResult["reason"]).
    } ELSE {
        FOR burnDv IN burnDvList {
            LOCAL vBurn IS coastResult["v"]
                - coastResult["v"]:NORMALIZED * burnDv.
            LOCAL entryResult IS pr_orb_to_interface(
                coastResult["r"], vBurn, gravMu, bodyRadius,
                entryAlt, dt, maxTime
            ).
            IF entryResult["ok"] {
                dop_log("DOP wait=" + waitSeconds
                    + " dv=" + burnDv
                    + " entryFPA=" + ROUND(entryResult["fpa"], 3)
                    + " speed=" + ROUND(entryResult["speed"], 1)
                    + " t=" + ROUND(entryResult["time"], 1)).
            } ELSE {
                dop_log("DOP wait=" + waitSeconds
                    + " dv=" + burnDv
                    + " no-entry: " + entryResult["reason"]).
            }
        }
    }
}

IF isLeo AND targetFound {
    LOCAL entryUprangeM IS 5000000.
    LOCAL entryTarget IS pr_deo_entry_target(
        targetGeo, stateResult["inc"], entryUprangeM,
        stateResult["radius"]
    ).
    IF entryTarget["ok"] {
        dop_log("DOP entry target branch=" + entryTarget["branch"]
            + " lat=" + ROUND(entryTarget["lat"], 4)
            + " lng=" + ROUND(entryTarget["lng"], 4)
            + " uprange=" + entryUprangeM
            + " bearing=" + ROUND(entryTarget["bearing"], 2)).
        LOCAL perigeeList IS LIST(
            80000, 85000, 89000, 95000, 100000,
            110000, 120000, 130000
        ).
        dop_log("DOP 2d scan start interface=150000"
            + " duration=86400 step=600 build=" + PR_DEO_BUILD).
        LOCAL passResult IS pr_deo_scan_2d(
            entryTarget["geo"], perigeeList,
            150000, 86400, 600, 6 * 3600
        ).
        IF passResult["ok"] {
            dop_log("DOP 2d best wait="
                + ROUND(passResult["bestWait"], 1)
                + " perigee=" + ROUND(passResult["bestPerigee"], 0)
                + " dv=" + ROUND(passResult["bestDv"], 2)
                + " dist=" + ROUND(passResult["bestDistance"], 0)
                + " targetLat=" + ROUND(entryTarget["lat"], 4)
                + " targetLng=" + ROUND(entryTarget["lng"], 4)
                + " entryLat=" + ROUND(passResult["bestEntryLat"], 4)
                + " entryLng=" + ROUND(passResult["bestEntryLng"], 4)
                + " entryFPA=" + ROUND(passResult["bestEntryFpa"], 3)
                + " entryTime=" + ROUND(passResult["bestEntryTime"], 1)).
        } ELSE {
            dop_log("DOP 2d scan failed: " + passResult["reason"]).
        }
    } ELSE {
        dop_log("DOP entry target failed: " + entryTarget["reason"]).
    }
} ELSE {
    dop_log("DOP entry-pass scan skipped: not LEO or target missing").
}

dop_log("DOP probe done").
}

dop_run().
