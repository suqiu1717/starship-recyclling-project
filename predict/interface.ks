// 统一预测接口（无飞控、无加载副作用）。
//
// 消费方只认 ok AND valid：ok 表示结果里有可读的 impact 数据（新样本或
// 最后有效缓存），valid 表示这份数据此刻可信。sampleTime 对应 impact
// 数据的采样时刻；age = TIME:SECONDS - sampleTime。
//
// 结果 lexicon（固定键）：
//   ok, source, sampleTime, age, valid,
//   impactGeo, impactPos, impactTime, miss, reason
// 附加飞船状态键：
//   shipAGL, shipVSpeed, shipHSpeed, shipSpeed, shipMass,
//   shipAoA, shipPitch, shipAirSpeed, shipQ, shipDensity,
//   profileDelta, profileOk
//
// 本期只有 source="trajectories"；TR 不可用/无落点时 source="none"。
// impactPos 是采样时刻、以飞船中心为原点的向量；消费方不得跨时刻混用。
// 本文件不 LOCK、不 WAIT、不写文件。

// ---------------------------------------------------------------------------
// 缓存 / 上一帧状态
// ---------------------------------------------------------------------------

GLOBAL PR_LAST_VALID_RESULT IS LEXICON("ok", FALSE).
GLOBAL PR_HAS_LAST_VALID IS FALSE.
GLOBAL PR_PREV_GEO IS "".
GLOBAL PR_HAS_PREV IS FALSE.
GLOBAL PR_PREV_TIME IS -1.
GLOBAL PR_PREV_TTI IS -1.
GLOBAL PR_HAS_CONFIG IS FALSE.
GLOBAL PR_CONFIG_STAGE IS -1.
GLOBAL PR_CONFIG_LIT IS -1.
GLOBAL PR_CONFIG_THROTTLE IS -1.
GLOBAL PR_CONFIG_TOKEN IS "".
GLOBAL PR_PROFILE_LAST_AOA IS -1.
GLOBAL PR_PROFILE_LAST_CHANGE_TIME IS -1.

// ---------------------------------------------------------------------------
// 参数默认值
// ---------------------------------------------------------------------------

FUNCTION pr_defaults {
    RETURN LEXICON(
        "predictPeriod", 0.5,
        "predictMaxAge", 1.0,
        "predictDriftLimit", 100,
        "predictHorizon", 3600,
        "predictRequireProfile", FALSE,
        "predictProfileTolerance", 15,
        "predictAutoProfile", TRUE,
        "predictProfileChangeTolerance", 2,
        "predictProfileSettle", 1.0,
        "boundsUpdatePeriod", 0.2
    ).
}

FUNCTION pr_param {
    PARAMETER params.
    PARAMETER defaults.
    PARAMETER key.

    IF params:HASKEY(key) { RETURN params[key]. }
    RETURN defaults[key].
}

// 合并默认值，给 source 模块一个键齐全的 settings lexicon。
FUNCTION pr_settings {
    PARAMETER params.
    LOCAL defaults IS pr_defaults().

    RETURN LEXICON(
        "predictPeriod", pr_param(
            params, defaults, "predictPeriod"
        ),
        "predictMaxAge", pr_param(
            params, defaults, "predictMaxAge"
        ),
        "predictDriftLimit", pr_param(
            params, defaults, "predictDriftLimit"
        ),
        "predictHorizon", pr_param(
            params, defaults, "predictHorizon"
        ),
        "predictRequireProfile", pr_param(
            params, defaults, "predictRequireProfile"
        ),
        "predictProfileTolerance", pr_param(
            params, defaults, "predictProfileTolerance"
        ),
        "predictAutoProfile", pr_param(
            params, defaults, "predictAutoProfile"
        ),
        "predictProfileChangeTolerance", pr_param(
            params, defaults, "predictProfileChangeTolerance"
        ),
        "predictProfileSettle", pr_param(
            params, defaults, "predictProfileSettle"
        ),
        "boundsUpdatePeriod", pr_param(
            params, defaults, "boundsUpdatePeriod"
        )
    ).
}

FUNCTION pr_reset {
    pr_ship_state_reset().
    SET PR_LAST_VALID_RESULT TO LEXICON("ok", FALSE).
    SET PR_HAS_LAST_VALID TO FALSE.
    SET PR_PREV_GEO TO "".
    SET PR_HAS_PREV TO FALSE.
    SET PR_PREV_TIME TO -1.
    SET PR_PREV_TTI TO -1.
    SET PR_HAS_CONFIG TO FALSE.
    SET PR_CONFIG_STAGE TO -1.
    SET PR_CONFIG_LIT TO -1.
    SET PR_CONFIG_THROTTLE TO -1.
    SET PR_CONFIG_TOKEN TO "".
    SET PR_PROFILE_LAST_AOA TO -1.
    SET PR_PROFILE_LAST_CHANGE_TIME TO -1.
}

// ---------------------------------------------------------------------------
// 能力 / 发动机 / 构型
// ---------------------------------------------------------------------------

FUNCTION pr_capabilities {
    RETURN pr_tr_capabilities().
}

// 点火台数 + 是否全部关闭。THROTTLELOCK 的发动机只要 IGNITION 为真也算。
FUNCTION pr_engine_status {
    LOCAL engines IS LIST().
    LIST ENGINES IN engines.

    LOCAL lit IS 0.
    FOR e IN engines {
        IF e:IGNITION { SET lit TO lit + 1. }
    }
    RETURN LEXICON("lit", lit, "idle", lit = 0).
}

// 构型指纹：级数、点火台数、油门档位、可选的调用方 token。
FUNCTION pr_config_now {
    PARAMETER engineStatus.
    PARAMETER targetContext.

    LOCAL tokenNow IS "".
    IF targetContext:HASKEY("configToken") {
        SET tokenNow TO targetContext["configToken"] + "".
    }

    RETURN LEXICON(
        "stage", SHIP:STAGENUM,
        "lit", engineStatus["lit"],
        "throttle", ROUND(SHIP:CONTROL:MAINTHROTTLE * 100, 0),
        "token", tokenNow
    ).
}

// ---------------------------------------------------------------------------
// 下降剖面诊断
// ---------------------------------------------------------------------------

// 把节点角换算成“期望的机头-速度夹角”（度）。
// AoA 模式直接用节点角；Horizon 模式按 Trajectories 的
// Acos(dot(position, velocity)/(|pos||vel|)) - 90 + angle 换算，
// 即 VANG(UP, velocity) - 90 + angle。
FUNCTION pr_profile_node_aoa {
    PARAMETER angleDeg.
    PARAMETER isAoaMode.
    PARAMETER zenithDeg.

    IF isAoaMode { RETURN angleDeg. }
    RETURN zenithDeg - 90 + angleDeg.
}

// Trajectories 的精确插值（ratio = ALTITUDE / ATM:HEIGHT）：
//   ratio > 0.5:         Lerp(High, Entry, min((ratio-0.5)*2, 1))
//   0.25 < ratio <= 0.5: Lerp(Low, High, ratio*4 - 1)
//   0.05 < ratio <= 0.25: Lerp(Final, Low, 1.25 - 5*ratio)
//   ratio <= 0.05:       Final
// 注意 0.05..0.25 段是 Final→Low（Final 在 0.25、Low 在 0.05），
// 这是 Trajectories 2.4.5 的实际行为。自动写入四节点同值时带间插值
// 不影响结果；手动剖面时诊断要按这个公式。
FUNCTION pr_profile_expected_aoa {
    PARAMETER profile.
    PARAMETER state.

    IF NOT (profile["ok"]) { RETURN -1. }
    IF state["speed"] < 1 { RETURN -1. }

    LOCAL angles IS profile["angles"].
    LOCAL modes IS profile["modes"].
    IF angles:LENGTH < 4 { RETURN -1. }
    IF modes:LENGTH < 4 { RETURN -1. }

    // 与 mod 一致：无大气时 ratio=0（走 Final）；ratio>1 时第一段 t
    // 会被 min 钳到 1（走 Entry）。
    LOCAL ratio IS 0.
    IF SHIP:BODY:ATM:EXISTS {
        LOCAL atmHeight IS SHIP:BODY:ATM:HEIGHT.
        IF atmHeight > 0 {
            SET ratio TO state["altitude"] / atmHeight.
        }
    }

    LOCAL zenithDeg IS VANG(state["up"], state["velocity"]).
    LOCAL entryA IS pr_profile_node_aoa(
        angles[0], modes[0], zenithDeg
    ).
    LOCAL highA IS pr_profile_node_aoa(
        angles[1], modes[1], zenithDeg
    ).
    LOCAL lowA IS pr_profile_node_aoa(
        angles[2], modes[2], zenithDeg
    ).
    LOCAL finalA IS pr_profile_node_aoa(
        angles[3], modes[3], zenithDeg
    ).

    IF ratio > 0.5 {
        LOCAL tHigh IS MIN((ratio - 0.5) * 2, 1).
        RETURN highA * (1 - tHigh) + entryA * tHigh.
    }
    IF ratio > 0.25 {
        LOCAL tMid IS ratio * 4 - 1.
        RETURN lowA * (1 - tMid) + highA * tMid.
    }
    IF ratio > 0.05 {
        LOCAL tLow IS 1.25 - 5 * ratio.
        RETURN finalA * (1 - tLow) + lowA * tLow.
    }
    RETURN finalA.
}

FUNCTION pr_profile_diagnostic {
    PARAMETER settings.
    PARAMETER state.

    LOCAL profile IS pr_tr_profile().
    LOCAL expectedAoA IS pr_profile_expected_aoa(profile, state).

    LOCAL delta IS -1.
    LOCAL okNow IS FALSE.
    IF (expectedAoA >= 0) AND (state["aoa"] >= 0) {
        SET delta TO ABS(ABS(expectedAoA) - state["aoa"]).
        SET okNow TO delta <= settings["predictProfileTolerance"].
    }

    RETURN LEXICON(
        "delta", delta,
        "ok", okNow,
        "expected", expectedAoA,
        "profile", profile
    ).
}

// ---------------------------------------------------------------------------
// 落点几何
// ---------------------------------------------------------------------------

// 落点海平面位置上的 terrain 高度（海天体钳到 0）。
FUNCTION pr_impact_altitude {
    PARAMETER impactGeo.

    LOCAL impactAlt IS impactGeo:TERRAINHEIGHT.
    IF SHIP:BODY:HASOCEAN AND impactAlt < 0 {
        SET impactAlt TO 0.
    }
    RETURN impactAlt.
}

// impactPos：采样时刻、以飞船中心为原点的落点表面向量。
FUNCTION pr_impact_pos {
    PARAMETER impactGeo.

    RETURN impactGeo:ALTITUDEPOSITION(
        pr_impact_altitude(impactGeo)
    ).
}

// 到目标的水平 miss（m）；没有目标时 -1。
// 两端都用海平面点，避免地形高度差和 body-fixed 旋转的影响。
FUNCTION pr_miss {
    PARAMETER impactGeo.
    PARAMETER targetContext.

    IF NOT (targetContext:HASKEY("geo")) { RETURN -1. }

    LOCAL targetGeo IS targetContext["geo"].
    LOCAL targetPos IS targetGeo:ALTITUDEPOSITION(0).
    LOCAL impactPos IS impactGeo:ALTITUDEPOSITION(0).
    RETURN VXCL(UP:FOREVECTOR, targetPos - impactPos):MAG.
}

// ---------------------------------------------------------------------------
// 结果复制
// ---------------------------------------------------------------------------

FUNCTION pr_empty_result {
    PARAMETER state.

    RETURN LEXICON(
        "ok", FALSE,
        "source", "none",
        "sampleTime", TIME:SECONDS,
        "age", 0,
        "valid", FALSE,
        "impactGeo", "",
        "impactPos", V(0, 0, 0),
        "impactTime", -1,
        "miss", -1,
        "reason", "",
        "shipAGL", state["agl"],
        "shipVSpeed", state["verticalSpeed"],
        "shipHSpeed", state["horizontalSpeed"],
        "shipSpeed", state["speed"],
        "shipMass", state["mass"],
        "shipAoA", state["aoa"],
        "shipPitch", state["pitch"],
        "shipAirSpeed", state["airSpeed"],
        "shipQ", state["dynQAtm"],
        "shipDensity", state["density"],
        "profileDelta", -1,
        "profileExpected", -1,
        "profileOk", FALSE,
        "profileWriteOk", TRUE
    ).
}

FUNCTION pr_copy_result {
    PARAMETER original.

    RETURN LEXICON(
        "ok", original["ok"],
        "source", original["source"],
        "sampleTime", original["sampleTime"],
        "age", original["age"],
        "valid", original["valid"],
        "impactGeo", original["impactGeo"],
        "impactPos", original["impactPos"],
        "impactTime", original["impactTime"],
        "miss", original["miss"],
        "reason", original["reason"],
        "shipAGL", original["shipAGL"],
        "shipVSpeed", original["shipVSpeed"],
        "shipHSpeed", original["shipHSpeed"],
        "shipSpeed", original["shipSpeed"],
        "shipMass", original["shipMass"],
        "shipAoA", original["shipAoA"],
        "shipPitch", original["shipPitch"],
        "shipAirSpeed", original["shipAirSpeed"],
        "shipQ", original["shipQ"],
        "shipDensity", original["shipDensity"],
        "profileDelta", original["profileDelta"],
        "profileExpected", original["profileExpected"],
        "profileOk", original["profileOk"],
        "profileWriteOk", original["profileWriteOk"]
    ).
}

// 最后有效样本的副本（age 按当前时间重算）。它用于 HUD/日志参考，
// 不是“现在仍有效”的承诺；消费方看 age。
FUNCTION pr_last_valid {
    IF NOT PR_HAS_LAST_VALID {
        RETURN LEXICON(
            "ok", FALSE,
            "valid", FALSE,
            "reason", "no valid sample"
        ).
    }

    LOCAL lastResult IS pr_copy_result(PR_LAST_VALID_RESULT).
    SET lastResult["age"] TO TIME:SECONDS - lastResult["sampleTime"].
    RETURN lastResult.
}

// ---------------------------------------------------------------------------
// 主接口
// ---------------------------------------------------------------------------

FUNCTION pr_sample {
    PARAMETER params.
    PARAMETER targetContext.

    LOCAL settings IS pr_settings(params).
    LOCAL state IS pr_ship_state(settings).
    LOCAL result IS pr_empty_result(state).

    // 推力/构型门控（先于自动写剖面）。
    LOCAL engineStatus IS pr_engine_status().
    LOCAL throttleNow IS SHIP:CONTROL:MAINTHROTTLE.
    LOCAL configNow IS pr_config_now(engineStatus, targetContext).

    LOCAL engineReason IS "".
    IF NOT (engineStatus["idle"]) {
        SET engineReason TO "engine ignited".
    } ELSE IF throttleNow >= 0.01 {
        SET engineReason TO "throttle nonzero".
    }

    LOCAL configReason IS "".
    LOCAL configChanged IS FALSE.
    IF PR_HAS_CONFIG {
        IF NOT (configNow["stage"] = PR_CONFIG_STAGE) {
            SET configChanged TO TRUE.
            SET configReason TO "stage changed".
        } ELSE IF NOT (configNow["lit"] = PR_CONFIG_LIT) {
            SET configChanged TO TRUE.
            SET configReason TO "engine count changed".
        } ELSE IF NOT (configNow["throttle"] = PR_CONFIG_THROTTLE) {
            SET configChanged TO TRUE.
            SET configReason TO "throttle bucket changed".
        } ELSE IF NOT (configNow["token"] = PR_CONFIG_TOKEN) {
            SET configChanged TO TRUE.
            SET configReason TO "config token changed".
        }
    }

    // 推力或构型事件：立即作废，并要求之后重新等两个样本。
    LOCAL holdBaseline IS FALSE.
    IF (engineReason <> "") OR configChanged {
        SET holdBaseline TO TRUE.
    }
    IF holdBaseline {
        SET PR_HAS_PREV TO FALSE.
        SET PR_HAS_CONFIG TO FALSE.
    } ELSE IF NOT PR_HAS_CONFIG {
        SET PR_HAS_CONFIG TO TRUE.
        SET PR_CONFIG_STAGE TO configNow["stage"].
        SET PR_CONFIG_LIT TO configNow["lit"].
        SET PR_CONFIG_THROTTLE TO configNow["throttle"].
        SET PR_CONFIG_TOKEN TO configNow["token"].
    }

    // 自动写 TR 的四个下降节点（每周期写）：
    //   entry/high = 当前实测 AoA；low/final = 固定 90° AoA。
    LOCAL profileWriteOk IS TRUE.
    LOCAL profileWriteReason IS "".
    LOCAL profileSettling IS FALSE.
    IF settings["predictAutoProfile"] {
        IF holdBaseline {
            SET profileWriteOk TO FALSE.
        } ELSE IF state["aoa"] < 0 {
            SET profileWriteOk TO FALSE.
            SET profileWriteReason TO "no current attitude".
        } ELSE {
            LOCAL aoaDeg IS state["aoa"].
            LOCAL lockedAoa IS 90.
            LOCAL retro IS aoaDeg > 90.
            LOCAL applyResult IS pr_tr_profile_apply(
                LIST(aoaDeg, aoaDeg, lockedAoa, lockedAoa),
                LIST(TRUE, TRUE, TRUE, TRUE),
                LIST(retro, retro, retro, retro)
            ).
            IF NOT (applyResult["ok"]) {
                SET profileWriteOk TO FALSE.
                SET profileWriteReason TO (
                    "profile write failed: " + applyResult["reason"]
                ).
            } ELSE {
                LOCAL nowWrite IS TIME:SECONDS.
                LOCAL aoaChanged IS FALSE.
                IF PR_PROFILE_LAST_AOA < 0 {
                    SET aoaChanged TO TRUE.
                } ELSE IF ABS(aoaDeg - PR_PROFILE_LAST_AOA) > settings["predictProfileChangeTolerance"] {
                    SET aoaChanged TO TRUE.
                }
                IF aoaChanged {
                    SET PR_PROFILE_LAST_CHANGE_TIME TO nowWrite.
                    SET PR_HAS_PREV TO FALSE.
                }
                SET PR_PROFILE_LAST_AOA TO aoaDeg.
                IF PR_PROFILE_LAST_CHANGE_TIME >= 0 {
                    LOCAL settleElapsed IS (
                        nowWrite - PR_PROFILE_LAST_CHANGE_TIME
                    ).
                    IF settleElapsed < settings["predictProfileSettle"] {
                        SET profileSettling TO TRUE.
                    }
                }
            }
        }
    }
    SET result["profileWriteOk"] TO profileWriteOk.

    // 剖面诊断在写入之后读取当前剖面。
    LOCAL profileDiag IS pr_profile_diagnostic(settings, state).
    SET result["profileDelta"] TO profileDiag["delta"].
    SET result["profileExpected"] TO profileDiag["expected"].
    SET result["profileOk"] TO profileDiag["ok"].

    // 自动写入失败/跳过时，不用这帧的（旧剖面）预测建立漂移基线。
    LOCAL profileBaselineOk IS TRUE.
    IF settings["predictAutoProfile"] AND (NOT profileWriteOk) {
        SET profileBaselineOk TO FALSE.
    }

    LOCAL raw IS pr_tr_sample(settings).

    // 没有新鲜落点：用最后有效样本回填，并清空漂移/构型基线。
    IF NOT (raw["ok"]) {
        SET PR_HAS_PREV TO FALSE.
        SET PR_HAS_CONFIG TO FALSE.

        LOCAL rawReason IS raw["reason"].
        IF engineReason <> "" {
            SET rawReason TO rawReason + "; " + engineReason.
        }
        IF configReason <> "" {
            SET rawReason TO rawReason + "; " + configReason.
        }
        IF profileWriteReason <> "" {
            SET rawReason TO rawReason + "; " + profileWriteReason.
        }
        SET result["reason"] TO rawReason.

        IF PR_HAS_LAST_VALID {
            SET result["ok"] TO TRUE.
            SET result["source"] TO "trajectories".
            SET result["impactGeo"] TO PR_LAST_VALID_RESULT["impactGeo"].
            SET result["impactPos"] TO pr_impact_pos(
                PR_LAST_VALID_RESULT["impactGeo"]
            ).
            SET result["impactTime"] TO PR_LAST_VALID_RESULT["impactTime"].
            SET result["sampleTime"] TO PR_LAST_VALID_RESULT["sampleTime"].
            SET result["age"] TO (
                TIME:SECONDS
                - PR_LAST_VALID_RESULT["sampleTime"]
            ).
            SET result["miss"] TO pr_miss(
                PR_LAST_VALID_RESULT["impactGeo"], targetContext
            ).
        }
        RETURN result.
    }

    // 新鲜样本：先填 impact 字段。
    LOCAL impactGeo IS raw["impactGeo"].
    SET result["ok"] TO TRUE.
    SET result["source"] TO "trajectories".
    SET result["impactGeo"] TO impactGeo.
    SET result["impactPos"] TO pr_impact_pos(impactGeo).
    SET result["impactTime"] TO raw["impactTime"].
    SET result["sampleTime"] TO raw["sampleTime"].
    SET result["age"] TO TIME:SECONDS - raw["sampleTime"].
    SET result["miss"] TO pr_miss(impactGeo, targetContext).

    // 漂移 / TTI 一致性。第一个样本只建立基线，不判有效。
    LOCAL driftReason IS "".
    IF NOT PR_HAS_PREV {
        SET driftReason TO "awaiting confirmation sample".
    } ELSE {
        LOCAL prevPos IS PR_PREV_GEO:ALTITUDEPOSITION(0).
        LOCAL curPos IS impactGeo:ALTITUDEPOSITION(0).
        LOCAL drift IS (curPos - prevPos):MAG.
        IF drift > settings["predictDriftLimit"] {
            SET driftReason TO "impact jump".
        }
        IF (PR_PREV_TTI > 0) AND (raw["timeTillImpact"] > 0) {
            LOCAL dt IS raw["sampleTime"] - PR_PREV_TIME.
            LOCAL ttiDelta IS (
                PR_PREV_TTI - raw["timeTillImpact"]
            ).
            // 容差必须小于 dt，否则“TTI 完全不动”的失效样本也能通过：
            // 宽容差用 max(0.05, 0.5*dt)。
            LOCAL ttiTol IS MAX(0.05, 0.5 * ABS(dt)).
            IF ABS(ttiDelta - dt) > ttiTol {
                SET driftReason TO "tti inconsistent".
            }
        }
    }

    // 新鲜 impact 成为下一帧基线（推力/构型事件或剖面 settling/写失败时
    // 保持清空：这帧的预测可能来自旧/混合剖面）。
    IF (NOT holdBaseline) AND (NOT profileSettling) AND profileBaselineOk {
        SET PR_PREV_GEO TO impactGeo.
        SET PR_PREV_TIME TO raw["sampleTime"].
        SET PR_PREV_TTI TO raw["timeTillImpact"].
        SET PR_HAS_PREV TO TRUE.
    }

    // 汇总失效原因：推力 > 构型 > 剖面写失败/无姿态 > 剖面 settle
    // > 剖面不匹配 > TTI > 漂移 > 年龄。
    LOCAL reason IS "".
    IF engineReason <> "" {
        SET reason TO engineReason.
    } ELSE IF configReason <> "" {
        SET reason TO configReason.
    } ELSE IF profileWriteReason <> "" {
        SET reason TO profileWriteReason.
    } ELSE IF profileSettling {
        SET reason TO "profile settling".
    } ELSE IF (settings["predictRequireProfile"]) AND (NOT (profileDiag["ok"])) {
        SET reason TO "profile mismatch or unavailable".
    } ELSE IF raw["timeTillImpact"] <= 0 {
        SET reason TO "tti unavailable or out of horizon".
    } ELSE IF driftReason <> "" {
        SET reason TO driftReason.
    } ELSE IF result["age"] > settings["predictMaxAge"] {
        SET reason TO "sample stale".
    }

    SET result["reason"] TO reason.
    LOCAL isValid IS FALSE.
    IF reason = "" { SET isValid TO TRUE. }
    SET result["valid"] TO isValid.

    IF result["valid"] {
        SET PR_LAST_VALID_RESULT TO pr_copy_result(result).
        SET PR_HAS_LAST_VALID TO TRUE.
        RETURN result.
    }

    // 失效：有最后有效样本就用它的 impact 字段；否则保留本帧新鲜候选。
    IF PR_HAS_LAST_VALID {
        SET result["impactGeo"] TO PR_LAST_VALID_RESULT["impactGeo"].
        SET result["impactPos"] TO pr_impact_pos(
            PR_LAST_VALID_RESULT["impactGeo"]
        ).
        SET result["impactTime"] TO PR_LAST_VALID_RESULT["impactTime"].
        SET result["sampleTime"] TO PR_LAST_VALID_RESULT["sampleTime"].
        SET result["age"] TO (
            TIME:SECONDS
            - PR_LAST_VALID_RESULT["sampleTime"]
        ).
        SET result["miss"] TO pr_miss(
            PR_LAST_VALID_RESULT["impactGeo"], targetContext
        ).
    }
    RETURN result.
}
