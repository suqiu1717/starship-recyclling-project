// 当前飞船参数快照（无缓存、无飞控、无加载副作用）。
//
// 只读 SHIP 的飞行/气动状态，供 predict/interface.ks 的预测结果和
// 有效性门控使用。底部 AGL 的算法与 guidance/landing.ks:108-136 相同，
// 但这里独立实现，避免 predict 反向依赖 guidance。
//
// 单位：m、s、m/s、t、deg；动压按 kOS 1.5.1 的约定是 atm。
// kOS 1.5.1 没有大气密度 suffix，密度由 Q 和空速推算。

// ---------------------------------------------------------------------------
// 几何 / 高度
// ---------------------------------------------------------------------------

// 船底高度缓存：BOUNDS 查询较重，按 boundsUpdatePeriod 降频（与 landing.ks 相同）。
GLOBAL PR_BOTTOM_CACHE_HEIGHT IS 0.
GLOBAL PR_BOTTOM_CACHE_TIME IS -1.

FUNCTION pr_ship_state_reset {
    SET PR_BOTTOM_CACHE_HEIGHT TO 0.
    SET PR_BOTTOM_CACHE_TIME TO -1.
}

// 沿 projectionDirection 的船体最远点投影（m）。船底 AGL 用 -UP 方向。
FUNCTION pr_bottom_height {
    PARAMETER projectionDirection.

    RETURN VDOT(
        SHIP:BOUNDS:FURTHESTCORNER(projectionDirection),
        projectionDirection
    ).
}

// 船下地形高度（m ASL）；海天体把负值钳到 0（海平面）。
FUNCTION pr_ground_altitude {
    LOCAL groundAltitude IS SHIP:GEOPOSITION:TERRAINHEIGHT.
    IF SHIP:BODY:HASOCEAN AND groundAltitude < 0 {
        SET groundAltitude TO 0.
    }
    RETURN groundAltitude.
}

// 船底相对脚下地形的 AGL（m）。
FUNCTION pr_bottom_agl {
    PARAMETER bottomHeight.

    LOCAL groundAltitude IS pr_ground_altitude().
    LOCAL groundPosition IS SHIP:GEOPOSITION:ALTITUDEPOSITION(
        groundAltitude
    ).
    LOCAL bottomPosition IS (
        SHIP:POSITION - bottomHeight * UP:FOREVECTOR
    ).
    RETURN VDOT(bottomPosition - groundPosition, UP:FOREVECTOR).
}

// ---------------------------------------------------------------------------
// 状态快照
// ---------------------------------------------------------------------------

// 返回 ok/reason + 飞行状态 + 气动/姿态字段。
// 假设飞船已 unpacked；调用方（探针/guidance）负责等待 SHIP:UNPACKED。
FUNCTION pr_ship_state {
    PARAMETER params.

    LOCAL upAxis IS UP:FOREVECTOR.
    LOCAL surfaceVel IS SHIP:VELOCITY:SURFACE.
    LOCAL speedNow IS surfaceVel:MAG.
    LOCAL horizontalSpeed IS VXCL(upAxis, surfaceVel):MAG.
    LOCAL terrainAltitude IS pr_ground_altitude().

    LOCAL boundsPeriod IS 0.2.
    IF params:HASKEY("boundsUpdatePeriod") {
        SET boundsPeriod TO params["boundsUpdatePeriod"].
    }
    LOCAL nowTime IS TIME:SECONDS.
    IF (PR_BOTTOM_CACHE_TIME < 0) OR (nowTime - PR_BOTTOM_CACHE_TIME >= boundsPeriod) {
        SET PR_BOTTOM_CACHE_HEIGHT TO pr_bottom_height(-upAxis).
        SET PR_BOTTOM_CACHE_TIME TO nowTime.
    }
    LOCAL bottomHeight IS PR_BOTTOM_CACHE_HEIGHT.
    LOCAL aglNow IS pr_bottom_agl(bottomHeight).

    // 攻角：机头 fore 与表面速度的夹角；速度太小时无意义。
    // aoa 是无符号 0–180°，给 TR 剖面用；aoaSigned 是机体 fore/top 平面内
    // 的带符号角（抬头为正），用于和 FAR GUI / ADDONS:FAR:AOA 对照。
    LOCAL aoaNow IS -1.
    LOCAL aoaSigned IS -1.
    IF speedNow > 1 {
        LOCAL foreNow IS SHIP:FACING:FOREVECTOR.
        LOCAL topNow IS SHIP:FACING:TOPVECTOR.
        LOCAL vF IS VDOT(surfaceVel, foreNow).
        LOCAL vT IS VDOT(surfaceVel, topNow).
        SET aoaNow TO VANG(foreNow, surfaceVel).
        SET aoaSigned TO ARCTAN2(0 - vT, vF).
    }

    // 俯仰：机头相对地平线的仰角，向上为正（deg）。
    LOCAL pitchNow IS 90 - VANG(SHIP:FACING:FOREVECTOR, upAxis).

    // 动压：kOS 1.5.1 的 DYNAMICPRESSURE 单位是 atm。
    // 密度 = 2q / v^2，q 换成 Pa（1 atm = 101325 Pa）。
    LOCAL dynQAtm IS SHIP:DYNAMICPRESSURE.
    LOCAL airSpeedNow IS SHIP:AIRSPEED.
    LOCAL densityNow IS 0.
    IF airSpeedNow > 1 {
        SET densityNow TO (
            2 * dynQAtm * 101325 / (airSpeedNow ^ 2)
        ).
    }

    RETURN LEXICON(
        "ok", TRUE,
        "reason", "",
        "bodyName", SHIP:BODY:NAME,
        "geo", SHIP:GEOPOSITION,
        "altitude", SHIP:ALTITUDE,
        "terrainHeight", terrainAltitude,
        "bottomHeight", bottomHeight,
        "agl", aglNow,
        "verticalSpeed", SHIP:VERTICALSPEED,
        "horizontalSpeed", horizontalSpeed,
        "speed", speedNow,
        "mass", SHIP:MASS,
        "aoa", aoaNow,
        "aoaSigned", aoaSigned,
        "pitch", pitchNow,
        "dynQAtm", dynQAtm,
        "airSpeed", airSpeedNow,
        "density", densityNow,
        "up", upAxis,
        "velocity", surfaceVel
    ).
}
