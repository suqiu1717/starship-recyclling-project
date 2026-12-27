// FAR 气动数据源（无飞控、无加载副作用）。
//
// 依赖 GameData/kOS-Addons/Ferram/kOS-AddOns-Ferram.dll（kOS-Ferram 重编译版）。
// 所有 ADDONS:FAR suffix 逐层 gating；kOS 1.5.1 没有 TRY/CATCH。
//
// 单位：力 kN、质量 t（kN/t = m/s²）、角度 deg、高度 m。
// AEROFORCE/AEROFORCEAT 返回 SHIP:RAW 向量；kOS-Ferram 对任何零分量
// 的速度向量直接返回 0，所以 AEROFORCEAT 必须传三分量都非零的速度。

FUNCTION pr_far_capabilities {
    LOCAL result IS LEXICON(
        "ok", FALSE,
        "available", FALSE,
        "source", "none",
        "reason", ""
    ).

    IF NOT (ADDONS:HASADDON("FAR")) {
        SET result["reason"] TO "FAR addon not registered".
        RETURN result.
    }
    IF NOT (ADDONS:FAR:AVAILABLE) {
        SET result["reason"] TO "FAR API unavailable".
        RETURN result.
    }

    SET result["ok"] TO TRUE.
    SET result["available"] TO TRUE.
    SET result["source"] TO "far".
    RETURN result.
}

FUNCTION pr_far_fail {
    PARAMETER failMessage.

    RETURN LEXICON(
        "ok", FALSE,
        "source", "none",
        "reason", failMessage
    ).
}

// v53：FAR 在船体 voxel 重建失败/真空边缘可能返回 NaN 或 Infinity。
// kOS 安全模式会在 NaN 出栈时直接终止脚本，所以临时关闭安全模式读取，
// 立即做有限性检查并恢复；任何坏值都返回明确的 invalid state。
FUNCTION pr_far_finite {
    PARAMETER value.

    IF value <> value { RETURN FALSE. }
    IF ABS(value) > 1.0e20 { RETURN FALSE. }
    RETURN TRUE.
}

// 当前 FAR 状态：Cl/Cd/S/q/Mach/AoA/AoS/气动力/当前 bank。
FUNCTION pr_far_state {
    LOCAL cap IS pr_far_capabilities().
    IF NOT cap["ok"] {
        RETURN LEXICON(
            "ok", FALSE, "source", "none", "reason", cap["reason"],
            "cl", 0, "cd", 0, "refArea", 0, "dynPres", 0,
            "mach", 0, "aoa", -1, "sideslip", -1,
            "aeroForce", V(0, 0, 0), "mass", SHIP:MASS,
            "aeroAccel", V(0, 0, 0), "dragAccel", 0,
            "liftAccel", 0, "liftDir", V(0, 0, 0),
            "bank", -1, "upDir", V(0, 0, 0),
            "sideDir", V(0, 0, 0), "velocity", V(0, 0, 0)
        ).
    }

    LOCAL safeWas IS CONFIG:SAFE.
    SET CONFIG:SAFE TO FALSE.
    LOCAL cl IS ADDONS:FAR:CL.
    LOCAL cdNow IS ADDONS:FAR:CD.
    LOCAL refArea IS ADDONS:FAR:REFAREA.
    LOCAL dynPres IS ADDONS:FAR:DYNPRES.
    LOCAL machNow IS ADDONS:FAR:MACH.
    LOCAL aoaNow IS ADDONS:FAR:AOA.
    LOCAL aosNow IS ADDONS:FAR:AOS.
    LOCAL aeroForce IS ADDONS:FAR:AEROFORCE.
    LOCAL farFinite IS pr_far_finite(cl)
        AND pr_far_finite(cdNow)
        AND pr_far_finite(refArea)
        AND pr_far_finite(dynPres)
        AND pr_far_finite(machNow)
        AND pr_far_finite(aoaNow)
        AND pr_far_finite(aosNow)
        AND pr_far_finite(aeroForce:MAG).
    SET CONFIG:SAFE TO safeWas.
    IF NOT farFinite {
        RETURN LEXICON(
            "ok", FALSE, "source", "far",
            "reason", "FAR returned NaN/Infinity",
            "cl", 0, "cd", 0, "refArea", 0, "dynPres", 0,
            "mach", 0, "aoa", -1, "sideslip", -1,
            "aeroForce", V(0, 0, 0), "mass", SHIP:MASS,
            "aeroAccel", V(0, 0, 0), "dragAccel", 0,
            "liftAccel", 0, "liftDir", V(0, 0, 0),
            "bank", -1, "upDir", V(0, 0, 0),
            "sideDir", V(0, 0, 0), "velocity", V(0, 0, 0)
        ).
    }
    LOCAL massNow IS MAX(0.001, SHIP:MASS).
    LOCAL vRel IS SHIP:VELOCITY:SURFACE.
    LOCAL speedNow IS vRel:MAG.
    LOCAL rVec IS -SHIP:BODY:POSITION.

    LOCAL eV IS V(0, 0, 0).
    LOCAL eUp IS V(0, 0, 0).
    LOCAL eSide IS V(0, 0, 0).
    LOCAL liftVec IS V(0, 0, 0).
    LOCAL liftDir IS V(0, 0, 0).
    LOCAL bankNow IS -1.

    IF (speedNow > 1) AND (aeroForce:MAG > 0.0001) {
        SET eV TO vRel:NORMALIZED.
        LOCAL eH IS VCRS(rVec, vRel).
        IF eH:MAG > 0.000001 {
            SET eH TO eH:NORMALIZED.
            SET eUp TO (VCRS(eV, eH)):NORMALIZED.
            SET eSide TO (VCRS(eV, eUp)):NORMALIZED.
            SET liftVec TO aeroForce - VDOT(aeroForce, eV) * eV.
            IF liftVec:MAG > 0.000001 {
                SET liftDir TO liftVec:NORMALIZED.
                SET bankNow TO VANG(liftDir, eUp).
                IF VDOT(liftDir, eSide) < 0 {
                    SET bankNow TO 0 - bankNow.
                }
            }
        }
    }

    LOCAL dragAccel IS 0.
    LOCAL liftAccel IS 0.
    IF (aeroForce:MAG > 0.0001) AND (eV:MAG > 0.5) {
        SET dragAccel TO (0 - VDOT(aeroForce, eV)) / massNow.
        SET liftAccel TO liftVec:MAG / massNow.
    }

    RETURN LEXICON(
        "ok", TRUE,
        "source", "far",
        "reason", "",
        "cl", cl,
        "cd", cdNow,
        "refArea", refArea,
        "dynPres", dynPres,
        "mach", machNow,
        "aoa", aoaNow,
        "sideslip", aosNow,
        "aeroForce", aeroForce,
        "mass", massNow,
        "aeroAccel", aeroForce / massNow,
        "dragAccel", dragAccel,
        "liftAccel", liftAccel,
        "liftDir", liftDir,
        "bank", bankNow,
        "upDir", eUp,
        "sideDir", eSide,
        "velocity", vRel
    ).
}

// 在给定高度/空气相对速度（SHIP:RAW）上求 FAR 气动力（kN）。
// 用当前飞船姿态；bank 的旋转由调用方完成。
FUNCTION pr_far_force_at {
    PARAMETER altitudeNow.
    PARAMETER airVelocity.

    LOCAL cap IS pr_far_capabilities().
    IF NOT cap["ok"] {
        RETURN LEXICON(
            "ok", FALSE, "source", "none",
            "reason", cap["reason"], "force", V(0, 0, 0)
        ).
    }
    IF airVelocity:MAG < 1 {
        RETURN LEXICON(
            "ok", FALSE, "source", "far",
            "reason", "zero air velocity", "force", V(0, 0, 0)
        ).
    }

    LOCAL force IS ADDONS:FAR:AEROFORCEAT(altitudeNow, airVelocity).
    IF NOT (force:MAG >= 0) {
        RETURN LEXICON(
            "ok", FALSE, "source", "far",
            "reason", "invalid FAR force", "force", V(0, 0, 0)
        ).
    }

    RETURN LEXICON(
        "ok", TRUE,
        "source", "far",
        "reason", "",
        "force", force
    ).
}
