// Trajectories 落点数据源（无缓存、无飞控、无加载副作用）。
//
// 只做三件事：能力探测、取一帧 IMPACTPOS/TIMETILLIMPACT、读下降剖面。
// 所有 ADDONS:TR 可选 suffix 逐层 gating：kOS 1.5.1 没有 TRY/CATCH，
// 直接调用不可用 suffix 会抛 KOSException 并中止整个程序。
//
// 约定：单位 m、s、deg；impactGeo 是 body-fixed GeoCoordinates。
// 不在 Trajectories 里 SETTARGET/CLEARTARGET（有副作用），也不用
// PLANNEDVEC/CORRECTEDVEC（需要 TR target，且是 body-centered 向量）。

// ---------------------------------------------------------------------------
// 失败结果
// ---------------------------------------------------------------------------

FUNCTION pr_tr_fail {
    PARAMETER failMessage.

    RETURN LEXICON(
        "ok", FALSE,
        "reason", failMessage,
        "sampleTime", TIME:SECONDS,
        "impactGeo", "",
        "timeTillImpact", -1,
        "impactTime", -1
    ).
}

// ---------------------------------------------------------------------------
// 能力探测
// ---------------------------------------------------------------------------

// 返回 addon/available/version/activeVessel/hasImpact/profileAvailable。
// 注意：读 AVAILABLE 会让 kOS 的 TRWrapper.Init() 把 Trajectories API 的
// AlwaysUpdate 设为 true（每帧重算预测）；这是本模块需要的。
FUNCTION pr_tr_capabilities {
    LOCAL result IS LEXICON(
        "ok", FALSE,
        "addon", "TR",
        "available", FALSE,
        "version", "",
        "isVerTwoTwo", FALSE,
        "isVerTwoFour", FALSE,
        "activeVessel", FALSE,
        "hasImpact", FALSE,
        "profileAvailable", FALSE,
        "reason", ""
    ).

    IF NOT (ADDONS:HASADDON("TR")) {
        SET result["reason"] TO "TR addon class not registered".
        RETURN result.
    }
    IF NOT (ADDONS:TR:AVAILABLE) {
        SET result["reason"] TO "TR API unavailable".
        RETURN result.
    }

    SET result["available"] TO TRUE.
    SET result["version"] TO ADDONS:TR:GETVERSION.
    SET result["isVerTwoTwo"] TO ADDONS:TR:ISVERTWOTWO.
    SET result["isVerTwoFour"] TO ADDONS:TR:ISVERTWOFOUR.

    // DESCENT* getter 要求活动飞船；HASIMPACT 在非活动飞船上返回 false。
    IF SHIP = ACTIVESHIP {
        SET result["activeVessel"] TO TRUE.
        IF result["isVerTwoFour"] {
            SET result["profileAvailable"] TO TRUE.
        }
    }

    SET result["hasImpact"] TO ADDONS:TR:HASIMPACT.
    SET result["ok"] TO TRUE.
    RETURN result.
}

// ---------------------------------------------------------------------------
// 单帧原始采样
// ---------------------------------------------------------------------------

// 返回 ok/reason/sampleTime/impactGeo/timeTillImpact/impactTime。
// 只在 HASIMPACT 为真后调用 IMPACTPOS/TIMETILLIMPACT。
FUNCTION pr_tr_sample {
    PARAMETER params.

    LOCAL horizon IS 3600.
    IF params:HASKEY("predictHorizon") {
        SET horizon TO params["predictHorizon"].
    }

    IF NOT (ADDONS:HASADDON("TR")) {
        RETURN pr_tr_fail("TR addon class not registered").
    }
    IF NOT (ADDONS:TR:AVAILABLE) {
        RETURN pr_tr_fail("TR API unavailable").
    }
    IF NOT (ADDONS:TR:HASIMPACT) {
        RETURN pr_tr_fail("TR has no impact").
    }

    // HASIMPACT 为真已保证活动飞船 + 有落点。
    LOCAL impactGeo IS ADDONS:TR:IMPACTPOS.
    IF NOT (impactGeo:BODY:NAME = SHIP:BODY:NAME) {
        RETURN pr_tr_fail("impact body mismatch").
    }

    LOCAL impactLat IS impactGeo:LAT.
    LOCAL impactLng IS impactGeo:LNG.
    // 范围检查同时排除 NaN（NaN 的所有比较都为 false）。
    IF NOT ((impactLat >= -90) AND (impactLat <= 90)) {
        RETURN pr_tr_fail("impact latitude invalid").
    }
    IF NOT ((impactLng >= -180) AND (impactLng <= 180)) {
        RETURN pr_tr_fail("impact longitude invalid").
    }

    LOCAL terrainHeight IS impactGeo:TERRAINHEIGHT.
    IF NOT (ABS(terrainHeight) < 1000000) {
        RETURN pr_tr_fail("impact terrain height invalid").
    }

    // TIMETILLIMPACT 是 KSP UT 秒，可能因双缓冲落后一次完整计算或为负。
    LOCAL tti IS -1.
    IF ADDONS:TR:ISVERTWOTWO {
        SET tti TO ADDONS:TR:TIMETILLIMPACT.
        IF NOT ((tti > 0) AND (tti <= horizon)) {
            SET tti TO -1.
        }
    }

    LOCAL now IS TIME:SECONDS.
    LOCAL impactTime IS -1.
    IF tti > 0 {
        SET impactTime TO now + tti.
    }

    RETURN LEXICON(
        "ok", TRUE,
        "reason", "",
        "sampleTime", now,
        "impactGeo", impactGeo,
        "timeTillImpact", tti,
        "impactTime", impactTime
    ).
}

// ---------------------------------------------------------------------------
// 下降剖面（v2.4+）
// ---------------------------------------------------------------------------

// 返回 ok/reason/angles/modes/grades。
// angles 顺序：entry / high / low / final（度）。
// modes true=AoA、false=Horizon；grades true=Retrograde、false=Prograde。
// 这些 getter 也要求活动飞船，非活动时直接抛异常，所以先比 SHIP = ACTIVESHIP。
FUNCTION pr_tr_profile {
    LOCAL result IS LEXICON(
        "ok", FALSE,
        "reason", "",
        "angles", LIST(),
        "modes", LIST(),
        "grades", LIST()
    ).

    IF NOT (ADDONS:HASADDON("TR")) {
        SET result["reason"] TO "TR addon class not registered".
        RETURN result.
    }
    IF NOT (ADDONS:TR:AVAILABLE) {
        SET result["reason"] TO "TR API unavailable".
        RETURN result.
    }
    IF NOT (ADDONS:TR:ISVERTWOFOUR) {
        SET result["reason"] TO "TR < 2.4 has no descent profile".
        RETURN result.
    }
    IF NOT (SHIP = ACTIVESHIP) {
        SET result["reason"] TO "not active vessel".
        RETURN result.
    }

    SET result["angles"] TO ADDONS:TR:DESCENTANGLES.
    SET result["modes"] TO ADDONS:TR:DESCENTMODES.
    SET result["grades"] TO ADDONS:TR:DESCENTGRADES.
    SET result["ok"] TO TRUE.
    RETURN result.
}

// ---------------------------------------------------------------------------
// 写下降剖面（v2.4+）
// ---------------------------------------------------------------------------

FUNCTION pr_tr_profile_fail {
    PARAMETER failMessage.

    RETURN LEXICON(
        "ok", FALSE,
        "reason", failMessage,
        "angles", LIST(),
        "modes", LIST(),
        "grades", LIST()
    ).
}

// 把四节点剖面写进 Trajectories，并读回校验。
// anglesDeg: LIST(4) 度；modes: LIST(4) TRUE=AoA；grades: LIST(4) TRUE=Retro。
// 写入顺序必须 modes -> grades -> angles：set_Retrograde 会翻转旧角度，
// 最后写 angles 才能得到目标绝对角。读回角度容差 1 度。
FUNCTION pr_tr_profile_apply {
    PARAMETER anglesDeg.
    PARAMETER modes.
    PARAMETER grades.

    IF NOT (ADDONS:HASADDON("TR")) {
        RETURN pr_tr_profile_fail("TR addon class not registered").
    }
    IF NOT (ADDONS:TR:AVAILABLE) {
        RETURN pr_tr_profile_fail("TR API unavailable").
    }
    IF NOT (ADDONS:TR:ISVERTWOFOUR) {
        RETURN pr_tr_profile_fail("TR < 2.4 has no descent profile").
    }
    IF NOT (SHIP = ACTIVESHIP) {
        RETURN pr_tr_profile_fail("not active vessel").
    }
    IF (anglesDeg:LENGTH < 4) OR (modes:LENGTH < 4)
        OR (grades:LENGTH < 4) {
        RETURN pr_tr_profile_fail("profile needs 4 nodes").
    }

    SET ADDONS:TR:DESCENTMODES TO modes.
    SET ADDONS:TR:DESCENTGRADES TO grades.
    SET ADDONS:TR:DESCENTANGLES TO anglesDeg.

    LOCAL readback IS pr_tr_profile().
    IF NOT (readback["ok"]) {
        RETURN pr_tr_profile_fail(
            "profile readback failed: " + readback["reason"]
        ).
    }

    LOCAL readAngles IS readback["angles"].
    LOCAL readModes IS readback["modes"].
    LOCAL readGrades IS readback["grades"].
    IF (readAngles:LENGTH < 4) OR (readModes:LENGTH < 4)
        OR (readGrades:LENGTH < 4) {
        RETURN pr_tr_profile_fail("profile readback short").
    }

    FOR i IN LIST(0, 1, 2, 3) {
        IF ABS(readAngles[i] - anglesDeg[i]) > 1.0 {
            RETURN pr_tr_profile_fail("profile angle mismatch").
        }
        IF NOT (readModes[i] = modes[i]) {
            RETURN pr_tr_profile_fail("profile mode mismatch").
        }
        IF NOT (readGrades[i] = grades[i]) {
            RETURN pr_tr_profile_fail("profile grade mismatch").
        }
    }

    RETURN LEXICON(
        "ok", TRUE,
        "reason", "",
        "angles", readAngles,
        "modes", readModes,
        "grades", readGrades
    ).
}
