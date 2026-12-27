// Starship terminal landing segment.
//
// Load with RUNONCEPATH from boot/ltslanding.ks. Self-contained: it does not
// depend on Falcon9_lib, engine_utility.ks, or orbit.ks.
//
// Behaviour:
//   - Wait (no locks) until the hull bottom is <= ignitionAGL above the
//     ground and the vessel is descending. There is deliberately no
//     pre-ignition prediction hook in this version.
//   - At the trigger, hold the belly-flop attitude, light the three tagged
//     sea-level Raptors, then command UP directly and let the steering
//     manager flip as fast as flipMaxStoppingTime allows (no time schedule).
//     The flip ends at flipDoneAngle from vertical; HOLD restores the
//     conservative maxStoppingTime.
//   - After ignition set C/D to 78 deg. When the flip hands over to HOLD
//     (angle <= flipDoneAngle, default 15 deg from vertical), set A/B to
//     78 deg and latch.
//   - After the flip, a vertical-speed hold (constant-deceleration
//     feed-forward + PD) plus a horizontal position PD flies to cutoff.
//
// Units: metres, seconds, m/s, tonnes, degrees.

GLOBAL LTS_STEER_TARGET IS 0.
GLOBAL LTS_THROTTLE_TARGET IS 0.
GLOBAL LTS_THROTTLE_UPDATE_TIME IS 0.
GLOBAL LTS_THROTTLE_LOCKED IS FALSE.
GLOBAL LTS_STEER_LOCKED IS FALSE.
GLOBAL LTS_AB_SET IS FALSE.
GLOBAL LTS_CD_SET IS FALSE.
GLOBAL LTS_FLAP_ENTRIES IS LIST().

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------

FUNCTION lts_clamp {
    PARAMETER inputValue.
    PARAMETER lowLimit.
    PARAMETER highLimit.

    IF inputValue < lowLimit { RETURN lowLimit. }
    IF inputValue > highLimit { RETURN highLimit. }
    RETURN inputValue.
}

FUNCTION lts_approach {
    PARAMETER current.
    PARAMETER desiredValue.
    PARAMETER maxDelta.

    IF maxDelta <= 0 { RETURN current. }
    LOCAL delta IS desiredValue - current.
    IF ABS(delta) <= maxDelta { RETURN desiredValue. }
    RETURN current + maxDelta * (delta / ABS(delta)).
}

// 柔性油门：只在控制循环里推进目标；阻塞等待后 dt 被钳到 0.1，避免一次大跳。
FUNCTION lts_set_throttle {
    PARAMETER params.
    PARAMETER desired.
    PARAMETER lowLimit.
    PARAMETER highLimit.

    LOCAL targetValue IS lts_clamp(desired, lowLimit, highLimit).
    LOCAL now IS TIME:SECONDS.
    LOCAL dt IS now - LTS_THROTTLE_UPDATE_TIME.
    IF dt < 0.0 { SET dt TO 0.0. }
    IF dt > 0.1 { SET dt TO 0.1. }
    SET LTS_THROTTLE_UPDATE_TIME TO now.
    LOCAL maxDelta IS params["throttleSlewRate"] * dt.
    SET LTS_THROTTLE_TARGET TO lts_clamp(
        lts_approach(LTS_THROTTLE_TARGET, targetValue, maxDelta),
        lowLimit,
        highLimit
    ).
}

// 直接设置并更新时间戳：点火和单台切换时使用，避免 slew 把实际推力拖垮。
FUNCTION lts_set_throttle_now {
    PARAMETER newThrottle.

    SET LTS_THROTTLE_TARGET TO newThrottle.
    SET LTS_THROTTLE_UPDATE_TIME TO TIME:SECONDS.
}

FUNCTION lts_configure_steering {
    PARAMETER params.

    // 内环时间常数保持默认量级（约 2 s）。MaxStoppingTime 是外圈目标角速度
    // 限制；加大可让舰体在 600 m 触发时转得更快，但过大可能过冲。
    SET STEERINGMANAGER:PITCHTS TO params["steeringTs"].
    SET STEERINGMANAGER:YAWTS TO params["steeringTs"].
    SET STEERINGMANAGER:ROLLTS TO params["steeringTs"].
    SET STEERINGMANAGER:MAXSTOPPINGTIME TO params["maxStoppingTime"].
    SET STEERINGMANAGER:TORQUEEPSILONMAX TO 0.005.
    SET STEERINGMANAGER:PITCHPID:KD TO 0.4.
    SET STEERINGMANAGER:YAWPID:KD TO 0.4.
    SET STEERINGMANAGER:ROLLPID:KD TO 0.4.
}

FUNCTION lts_log {
    PARAMETER params.
    PARAMETER message.

    LOG message TO params["logPath"].
}

// ---------------------------------------------------------------------------
// Geometry / body helpers
// ---------------------------------------------------------------------------

FUNCTION lts_bottom_height {
    PARAMETER projectionDirection.

    RETURN VDOT(
        SHIP:BOUNDS:FURTHESTCORNER(projectionDirection),
        projectionDirection
    ).
}

FUNCTION lts_bottom_agl {
    PARAMETER bottomHeight.

    LOCAL groundAltitude IS SHIP:GEOPOSITION:TERRAINHEIGHT.
    IF SHIP:BODY:HASOCEAN AND groundAltitude < 0 {
        SET groundAltitude TO 0.
    }
    LOCAL groundPosition IS SHIP:GEOPOSITION:ALTITUDEPOSITION(
        groundAltitude
    ).
    LOCAL bottomPosition IS SHIP:POSITION
        - bottomHeight * UP:FOREVECTOR.
    RETURN VDOT(bottomPosition - groundPosition, UP:FOREVECTOR).
}

FUNCTION lts_surface_gravity {
    LOCAL bodyRadius IS (-SHIP:BODY:POSITION):MAG.
    IF bodyRadius <= 0 { RETURN 0. }
    RETURN SHIP:BODY:MU / bodyRadius^2.
}

// ---------------------------------------------------------------------------
// Engine helpers
// ---------------------------------------------------------------------------

FUNCTION lts_thrust_axis {
    PARAMETER engines.

    LOCAL thrustSum IS V(0, 0, 0).
    FOR e IN engines {
        SET thrustSum TO thrustSum
            + e:possiblethrust * e:FACING:VECTOR.
    }
    IF thrustSum:MAG < 0.000001 { RETURN V(0, 0, 0). }
    RETURN thrustSum:NORMALIZED.
}

FUNCTION lts_group_thrust {
    PARAMETER engines.

    LOCAL thrustTotal IS 0.
    FOR e IN engines {
        SET thrustTotal TO thrustTotal + e:possiblethrust.
    }
    RETURN thrustTotal.
}

FUNCTION lts_actual_thrust {
    PARAMETER engines.

    LOCAL actualTotal IS 0.
    FOR e IN engines {
        SET actualTotal TO actualTotal + e:THRUST.
    }
    RETURN actualTotal.
}

FUNCTION lts_all_ignited {
    PARAMETER engines.

    FOR e IN engines {
        IF NOT e:IGNITION { RETURN FALSE. }
        IF e:FLAMEOUT { RETURN FALSE. }
    }
    RETURN TRUE.
}

FUNCTION lts_any_ignited {
    PARAMETER engines.

    FOR e IN engines {
        IF e:IGNITION AND NOT e:FLAMEOUT { RETURN TRUE. }
    }
    RETURN FALSE.
}

FUNCTION lts_lit_count {
    PARAMETER engines.

    LOCAL lit IS 0.
    FOR e IN engines {
        IF e:IGNITION AND NOT e:FLAMEOUT { SET lit TO lit + 1. }
    }
    RETURN lit.
}

FUNCTION lts_engine_info {
    PARAMETER engines.

    LOCAL engineThrust IS lts_group_thrust(engines).
    LOCAL thrustVector IS lts_thrust_axis(engines).
    IF engineThrust < 1 {
        RETURN LEXICON("ok", FALSE, "reason", "zero possible thrust").
    }
    IF thrustVector:MAG < 0.000001 {
        RETURN LEXICON("ok", FALSE, "reason", "zero thrust vector").
    }

    LOCAL topVector IS VCRS(thrustVector, SHIP:FACING:STARVECTOR).
    IF topVector:MAG < 0.000001 {
        SET topVector TO NORTH:FOREVECTOR.
    }
    SET topVector TO topVector:NORMALIZED.
    LOCAL rotT IS LOOKDIRUP(thrustVector, topVector).
    LOCAL TiS IS rotT:INVERSE * SHIP:FACING.

    RETURN LEXICON(
        "ok", TRUE,
        "thrust", engineThrust,
        "thrustVector", thrustVector,
        "TiS", TiS
    ).
}

FUNCTION lts_find_engines {
    PARAMETER params.

    LOCAL allEngines IS LIST().
    LIST ENGINES IN allEngines.
    LOCAL selected IS LIST().
    LOCAL ok IS TRUE.

    FOR tag IN params["engineTags"] {
        LOCAL found IS FALSE.
        FOR e IN allEngines {
            IF NOT e:THROTTLELOCK {
                LOCAL excluded IS FALSE.
                FOR sub IN params["excludeEngineSubstrings"] {
                    // EngineValue has no PART suffix; match the tag only.
                    // The VAC engines have empty tags, so the exact tag
                    // match below already excludes them.
                    IF e:TAG:CONTAINS(sub) {
                        SET excluded TO TRUE.
                    }
                }
                IF (NOT excluded) AND (e:TAG = tag) {
                    SET found TO TRUE.
                    selected:ADD(e).
                }
            }
        }
        IF NOT found {
            PRINT "Landing: missing engine tag '" + tag + "'.".
            SET ok TO FALSE.
        }
    }

    IF NOT ok {
        PRINT "Visible engines:".
        FOR e IN allEngines {
            PRINT "  tag='" + e:TAG + "' locked=" + e:THROTTLELOCK
                + " uid=" + e:UID.
        }
    }
    RETURN LEXICON("ok", ok, "engines", selected).
}

FUNCTION lts_shutdown_others {
    PARAMETER selectedEngines.

    LOCAL allEngines IS LIST().
    LIST ENGINES IN allEngines.
    FOR e IN allEngines {
        IF NOT e:THROTTLELOCK {
            LOCAL isSelected IS FALSE.
            FOR s IN selectedEngines {
                IF e:UID = s:UID { SET isSelected TO TRUE. }
            }
            IF (NOT isSelected) AND e:IGNITION { e:SHUTDOWN(). }
        }
    }
    WAIT 0.
}

// ---------------------------------------------------------------------------
// Steering / throttle helpers
// ---------------------------------------------------------------------------

// 滚转锁定：把参考姿态（refFacing/refTop）按最小旋转（swing）转到
// burnVector。整个控制段共用同一个参考姿态，不额外绕纵轴滚转。
FUNCTION lts_target_steering {
    PARAMETER burnVector.
    PARAMETER TiS.
    PARAMETER targetRoll.
    PARAMETER refFacing.
    PARAMETER refTop.

    IF burnVector:MAG < 0.000001 { RETURN SHIP:FACING. }
    LOCAL topVector IS refTop.
    LOCAL swingAxis IS VCRS(refFacing, burnVector).
    IF swingAxis:MAG > 0.000001 {
        LOCAL swingAngle IS VANG(refFacing, burnVector).
        SET topVector TO ANGLEAXIS(swingAngle, swingAxis:NORMALIZED)
            * refTop.
    }
    // 数值上再投影一次，确保 TOP 与指令方向垂直。
    SET topVector TO VXCL(burnVector, topVector).
    IF topVector:MAG < 0.000001 {
        SET topVector TO VXCL(burnVector, NORTH:FOREVECTOR).
    }
    IF topVector:MAG < 0.000001 {
        SET topVector TO VXCL(burnVector, UP:FOREVECTOR).
    }
    IF topVector:MAG < 0.000001 {
        RETURN SHIP:FACING.
    }
    RETURN LOOKDIRUP(burnVector, topVector:NORMALIZED)
        * R(0, 0, targetRoll) * TiS.
}

// ---------------------------------------------------------------------------
// Flap helpers
// ---------------------------------------------------------------------------

FUNCTION lts_flap_field_lists {
    RETURN LEXICON(
        "angle", LIST(
            "偏转角度", "Deploy Angle", "Deflection Angle", "deployAngle"
        ),
        "authority", LIST(
            "偏转程度限制", "Authority Limiter", "controlAuthority"
        ),
        "deploy", LIST("偏转", "Deploy"),
        "pitch", LIST("俯仰", "Pitch"),
        "yaw", LIST("偏航", "Yaw"),
        "roll", LIST("滚转", "Roll")
    ).
}

FUNCTION lts_pick_field {
    PARAMETER flapModule.
    PARAMETER candidates.

    FOR candidate IN candidates {
        IF flapModule:HASFIELD(candidate) { RETURN candidate. }
    }
    RETURN "".
}

// Resolve the four flap modules, their localized field names, and the values
// to restore after landing. Also checks the action/deploy path.
FUNCTION lts_flap_prepare {
    PARAMETER params.

    LOCAL names IS lts_flap_field_lists().
    LOCAL modules IS SHIP:MODULESNAMED("ModuleSEPControlSurface").
    LOCAL tags IS LIST().
    FOR tag IN params["flapTagsFirst"] { tags:ADD(tag). }
    FOR tag IN params["flapTagsSecond"] { tags:ADD(tag). }

    SET LTS_FLAP_ENTRIES TO LIST().
    LOCAL ok IS TRUE.

    FOR tag IN tags {
        LOCAL found IS 0.
        LOCAL count IS 0.
        FOR m IN modules {
            IF m:PART:TAG = tag {
                SET found TO m.
                SET count TO count + 1.
            }
        }

        IF count = 0 {
            PRINT "Landing: missing flap tag '" + tag + "'.".
            SET ok TO FALSE.
        } ELSE IF count > 1 {
            PRINT "Landing: flap tag '" + tag + "' is on "
                + count + " flaps.".
            SET ok TO FALSE.
        } ELSE {
            LOCAL angleField IS lts_pick_field(found, names["angle"]).
            LOCAL authorityField IS lts_pick_field(
                found, names["authority"]
            ).
            LOCAL deployField IS lts_pick_field(found, names["deploy"]).
            LOCAL pitchField IS lts_pick_field(found, names["pitch"]).
            LOCAL yawField IS lts_pick_field(found, names["yaw"]).
            LOCAL rollField IS lts_pick_field(found, names["roll"]).
            LOCAL hasAction IS found:HASACTION(params["flapAction"]).
            LOCAL hasExtend IS found:HASACTION("Extend Flaps").

            IF (NOT hasAction) AND (angleField = "") {
                PRINT "Landing: flap '" + tag
                    + "' has no landing action or angle field.".
                SET ok TO FALSE.
            } ELSE IF (deployField = "") AND (NOT hasExtend) {
                PRINT "Landing: flap '" + tag
                    + "' has no deploy field or Extend Flaps action.".
                SET ok TO FALSE.
            } ELSE {
                LOCAL entry IS LEXICON(
                    "tag", tag,
                    "module", found,
                    "angleField", angleField,
                    "authorityField", authorityField,
                    "deployField", deployField,
                    "pitchField", pitchField,
                    "yawField", yawField,
                    "rollField", rollField,
                    "hasAction", hasAction,
                    "hasExtend", hasExtend,
                    "origAngle", 0,
                    "origAuthority", 0,
                    "origDeploy", FALSE,
                    "origPitch", FALSE,
                    "origYaw", FALSE,
                    "origRoll", FALSE
                ).
                IF angleField <> "" {
                    SET entry["origAngle"] TO found:GETFIELD(angleField).
                }
                IF authorityField <> "" {
                    SET entry["origAuthority"] TO found:GETFIELD(
                        authorityField
                    ).
                }
                IF deployField <> "" {
                    SET entry["origDeploy"] TO found:GETFIELD(deployField).
                }
                IF pitchField <> "" {
                    SET entry["origPitch"] TO found:GETFIELD(pitchField).
                }
                IF yawField <> "" {
                    SET entry["origYaw"] TO found:GETFIELD(yawField).
                }
                IF rollField <> "" {
                    SET entry["origRoll"] TO found:GETFIELD(rollField).
                }
                LTS_FLAP_ENTRIES:ADD(entry).
            }
        }
    }

    IF NOT ok {
        PRINT "Visible flaps:".
        FOR m IN modules {
            PRINT "  tag='" + m:PART:TAG + "' part=" + m:PART:NAME.
            PRINT "  actions:".
            FOR actionName IN m:ALLACTIONNAMES {
                PRINT "    " + actionName.
            }
            PRINT "  fields:".
            FOR fieldName IN m:ALLFIELDNAMES {
                PRINT "    " + fieldName.
            }
        }
    }
    RETURN LEXICON("ok", ok, "entries", LTS_FLAP_ENTRIES).
}

FUNCTION lts_flap_set_one {
    PARAMETER params.
    PARAMETER entry.

    LOCAL m IS entry["module"].
    IF entry["hasAction"] {
        m:DOACTION(params["flapAction"], TRUE).
    } ELSE {
        IF entry["angleField"] = "" { RETURN FALSE. }
        m:SETFIELD(entry["angleField"], params["flapAngle"]).
        IF entry["authorityField"] <> "" {
            m:SETFIELD(entry["authorityField"], 0).
            IF ABS(m:GETFIELD(entry["authorityField"])) > 0.5 {
                PRINT "Landing: flap '" + entry["tag"]
                    + "' authority readback nonzero.".
                RETURN FALSE.
            }
        }
        IF entry["pitchField"] <> "" {
            m:SETFIELD(entry["pitchField"], TRUE).
        }
        IF entry["yawField"] <> "" {
            m:SETFIELD(entry["yawField"], TRUE).
        }
        IF entry["rollField"] <> "" {
            m:SETFIELD(entry["rollField"], TRUE).
        }
    }

    // "Set to Landing angles" sets the angle and the ignore-axis flags but
    // does not set Deploy, so the surface can stay stowed without this.
    IF entry["deployField"] <> "" {
        m:SETFIELD(entry["deployField"], TRUE).
        IF NOT m:GETFIELD(entry["deployField"]) {
            PRINT "Landing: flap '" + entry["tag"]
                + "' deploy readback false.".
            RETURN FALSE.
        }
    } ELSE IF entry["hasExtend"] {
        m:DOACTION("Extend Flaps", TRUE).
    }

    IF entry["angleField"] <> "" {
        LOCAL angleNow IS m:GETFIELD(entry["angleField"]).
        IF ABS(angleNow - params["flapAngle"]) > 1.0 {
            PRINT "Landing: flap '" + entry["tag"]
                + "' angle readback " + ROUND(angleNow, 1) + " deg.".
            RETURN FALSE.
        }
    }
    RETURN TRUE.
}

FUNCTION lts_flap_set_pair {
    PARAMETER params.
    PARAMETER tags.

    LOCAL ok IS TRUE.
    FOR tag IN tags {
        LOCAL found IS FALSE.
        FOR entry IN LTS_FLAP_ENTRIES {
            IF entry["tag"] = tag {
                SET found TO TRUE.
                IF NOT lts_flap_set_one(params, entry) {
                    SET ok TO FALSE.
                }
            }
        }
        IF NOT found {
            PRINT "Landing: no prepared flap entry for '" + tag + "'.".
            SET ok TO FALSE.
        }
    }
    RETURN ok.
}

FUNCTION lts_flap_restore {
    FOR entry IN LTS_FLAP_ENTRIES {
        LOCAL m IS entry["module"].
        IF entry["angleField"] <> "" {
            m:SETFIELD(entry["angleField"], entry["origAngle"]).
        }
        IF entry["authorityField"] <> "" {
            m:SETFIELD(entry["authorityField"], entry["origAuthority"]).
        }
        IF entry["deployField"] <> "" {
            m:SETFIELD(entry["deployField"], entry["origDeploy"]).
        }
        IF entry["pitchField"] <> "" {
            m:SETFIELD(entry["pitchField"], entry["origPitch"]).
        }
        IF entry["yawField"] <> "" {
            m:SETFIELD(entry["yawField"], entry["origYaw"]).
        }
        IF entry["rollField"] <> "" {
            m:SETFIELD(entry["rollField"], entry["origRoll"]).
        }
    }
}

// ---------------------------------------------------------------------------
// Control locks
// ---------------------------------------------------------------------------

FUNCTION lts_lock_controls {
    LOCK THROTTLE TO LTS_THROTTLE_TARGET.
    LOCK STEERING TO LTS_STEER_TARGET.
    SET LTS_THROTTLE_LOCKED TO TRUE.
    SET LTS_STEER_LOCKED TO TRUE.
}

FUNCTION lts_unlock_controls {
    IF LTS_THROTTLE_LOCKED {
        UNLOCK THROTTLE.
        SET LTS_THROTTLE_LOCKED TO FALSE.
    }
    IF LTS_STEER_LOCKED {
        UNLOCK STEERING.
        SET LTS_STEER_LOCKED TO FALSE.
    }
}

FUNCTION lts_safe_shutdown {
    PARAMETER engines.

    SET LTS_THROTTLE_TARGET TO 0.
    WAIT 0.
    FOR e IN engines {
        IF e:IGNITION { e:SHUTDOWN(). }
    }
    WAIT 0.
}

FUNCTION lts_abort {
    PARAMETER params.
    PARAMETER engines.
    PARAMETER reason.

    PRINT "LANDING ABORT: " + reason.
    lts_log(params, "ABORT: " + reason).
    lts_safe_shutdown(engines).
    lts_unlock_controls().
    SET STEERINGMANAGER:MAXSTOPPINGTIME TO params["maxStoppingTime"].
    IF params["flapRestoreOnExit"] {
        lts_flap_restore().
    }
    RETURN FALSE.
}

// ---------------------------------------------------------------------------
// Ignition and flip
// ---------------------------------------------------------------------------

FUNCTION lts_ignite {
    PARAMETER params.
    PARAMETER engines.

    lts_set_throttle_now(
        MAX(params["minThrottleCommand"], params["flipThrottleStart"])
    ).
    WAIT 0.
    FOR e IN engines {
        IF NOT e:IGNITION { e:ACTIVATE(). }
    }
    LOCAL startTime IS TIME:SECONDS.
    UNTIL lts_any_ignited(engines)
        OR TIME:SECONDS >= startTime + params["ignitionTimeout"] {
        WAIT 0.2.
    }
    RETURN lts_any_ignited(engines).
}

// v41：预保持只 ACTIVE 引擎，不改油门目标、不锁油门。
FUNCTION lts_ignite_only {
    PARAMETER params.
    PARAMETER engines.

    FOR e IN engines {
        IF NOT e:IGNITION { e:ACTIVATE(). }
    }
    LOCAL startTime IS TIME:SECONDS.
    UNTIL lts_any_ignited(engines)
        OR TIME:SECONDS >= startTime + params["ignitionTimeout"] {
        WAIT 0.2.
    }
    RETURN lts_any_ignited(engines).
}

FUNCTION lts_flip {
    PARAMETER params.
    PARAMETER engines.
    PARAMETER info.

    LOCAL upAxis IS UP:FOREVECTOR.
    LOCAL thrustAxis IS lts_thrust_axis(engines).
    IF thrustAxis:MAG < 0.000001 { RETURN FALSE. }
    IF lts_group_thrust(engines) < 1 { RETURN FALSE. }

    // 整个控制段共用的滚转基准：翻转起点姿态。flip/HOLD/cutoff 都只做
    // 从 refFacing 到指令方向的最小旋转，不额外绕纵轴滚转。
    LOCAL refFacing IS thrustAxis:NORMALIZED.
    LOCAL refTop IS VXCL(refFacing, SHIP:FACING:TOPVECTOR).
    IF refTop:MAG < 0.000001 {
        SET refTop TO VXCL(refFacing, SHIP:FACING:STARVECTOR).
    }
    IF refTop:MAG < 0.000001 {
        SET refTop TO VXCL(refFacing, NORTH:FOREVECTOR).
    }
    SET refTop TO refTop:NORMALIZED.
    SET info["refFacing"] TO refFacing.
    SET info["refTop"] TO refTop.

    LOCAL initialAngle IS VANG(thrustAxis, upAxis).
    IF initialAngle < 1 { RETURN TRUE. }
    IF initialAngle > 170 {
        PRINT "Landing: vessel is inverted; no safe flip axis.".
        RETURN FALSE.
    }

    // v42：翻转改为平滑参考轨迹，避免直接命令竖直造成来回过冲/振荡。
    // 参考角从 0 平滑走到 initialAngle，再保持竖直；轴仍固定为纯俯仰最短旋转轴。
    SET STEERINGMANAGER:MAXSTOPPINGTIME TO params["flipMaxStoppingTime"].

    LOCAL startTime IS TIME:SECONDS.
    LOCAL flipDone IS FALSE.
    LOCAL nextDisplay IS TIME:SECONDS.
    LOCAL bottomHeight IS lts_bottom_height(-upAxis).
    LOCAL nextBounds IS TIME:SECONDS.
    LOCAL flipSlew IS MAX(0.5, params["flipSlewTime"]).

    UNTIL flipDone {
        IF NOT lts_any_ignited(engines) {
            PRINT "Landing: no engine ignited during flip.".
            RETURN FALSE.
        }
        IF TIME:SECONDS >= nextBounds {
            SET bottomHeight TO lts_bottom_height(-upAxis).
            SET nextBounds TO TIME:SECONDS
                + params["boundsUpdatePeriod"].
        }
        LOCAL elapsed IS TIME:SECONDS - startTime.

        LOCAL upNow IS UP:FOREVECTOR.
        LOCAL thrustNow IS lts_thrust_axis(engines).
        LOCAL angleNow IS 180.
        IF thrustNow:MAG > 0.000001 {
            SET angleNow TO VANG(thrustNow, upNow).
        }

        // 平滑翻转参考：0→1 的 smoothstep，目标角沿最短俯仰轴推进。
        LOCAL slewFrac IS lts_clamp(elapsed / flipSlew, 0, 1).
        LOCAL slewEased IS slewFrac * slewFrac * (3 - 2 * slewFrac).
        LOCAL targetBurn IS upNow.
        LOCAL flipAxisNow IS VCRS(refFacing, upNow).
        IF (slewEased < 0.999) AND (flipAxisNow:MAG > 0.000001) {
            SET targetBurn TO ANGLEAXIS(
                initialAngle * slewEased,
                flipAxisNow:NORMALIZED
            ) * refFacing.
        }
        SET LTS_STEER_TARGET TO lts_target_steering(
            targetBurn, info["TiS"], params["targetRoll"],
            info["refFacing"], info["refTop"]
        ).

        LOCAL heightNow IS lts_bottom_agl(bottomHeight).

        // 油门只按实测角度进度推进；没有时间表。
        LOCAL angleProgress IS lts_clamp(
            1 - angleNow / MAX(1, initialAngle), 0, 1
        ).
        LOCAL angleEased IS angleProgress * angleProgress
            * (3 - 2 * angleProgress).
        LOCAL desiredThrottle IS params["flipThrottleStart"]
            + (params["flipThrottleEnd"] - params["flipThrottleStart"])
                * angleEased.
        lts_set_throttle(
            params,
            desiredThrottle,
            params["minThrottleCommand"],
            1
        ).

        // 正常完成：推力轴与竖直夹角小于 flipDoneAngle。
        IF angleNow <= params["flipDoneAngle"] {
            SET flipDone TO TRUE.
        }
        IF elapsed >= params["flipTimeout"] { SET flipDone TO TRUE. }
        IF heightNow <= params["flipDoneMinHeight"] {
            SET flipDone TO TRUE.
        }
        IF SHIP:STATUS = "LANDED" OR SHIP:STATUS = "SPLASHED" {
            SET flipDone TO TRUE.
        }

        IF TIME:SECONDS >= nextDisplay {
            LOCAL vHoriz IS VXCL(upNow, SHIP:VELOCITY:SURFACE).
            LOCAL rateDeg IS SHIP:ANGULARVEL:MAG * 180 / CONSTANT:PI.
            LOCAL flipLine IS "FLIP AGL=" + ROUND(heightNow, 1)
                + " angle=" + ROUND(angleNow, 1)
                + " ref=" + ROUND(initialAngle * (1 - slewEased), 1)
                + " rate=" + ROUND(rateDeg, 1)
                + " hvel=" + ROUND(vHoriz:MAG, 1)
                + " cmd=" + ROUND(LTS_THROTTLE_TARGET, 2)
                + " rawT=" + ROUND(SHIP:CONTROL:MAINTHROTTLE, 2)
                + " thr=" + ROUND(lts_actual_thrust(engines), 0)
                + " lit=" + ROUND(lts_lit_count(engines), 0).
            PRINT flipLine.
            lts_log(params, flipLine).
            SET nextDisplay TO TIME:SECONDS + 0.5.
        }
        WAIT 0.
    }
    RETURN TRUE.
}

// ---------------------------------------------------------------------------
// Simple vertical hold
// ---------------------------------------------------------------------------

// v39：预点火目标姿态。将机头从速度方向朝上旋转指定 AoA：
// AoA=90 时目标机头位于速度法向的“上”方向；航向保持在速度航向。
FUNCTION lts_preignition_target {
    PARAMETER aoADeg.

    LOCAL vNow IS SHIP:VELOCITY:SURFACE.
    IF vNow:MAG < 1 { RETURN SHIP:FACING. }
    LOCAL vHat IS vNow:NORMALIZED.
    LOCAL upAxis IS UP:FOREVECTOR.
    LOCAL upPerp IS upAxis - vHat * VDOT(upAxis, vHat).
    IF upPerp:MAG < 0.000001 { RETURN SHIP:FACING. }
    SET upPerp TO upPerp:NORMALIZED.

    LOCAL aoaRad IS aoADeg * CONSTANT:PI / 180.
    LOCAL targetFore IS vHat * COS(aoaRad) + upPerp * SIN(aoaRad).
    IF targetFore:MAG < 0.000001 { RETURN SHIP:FACING. }
    SET targetFore TO targetFore:NORMALIZED.

    LOCAL topRef IS upAxis.
    IF VANG(targetFore, topRef) < 5 {
        SET topRef TO vHat.
    }
    RETURN LOOKDIRUP(targetFore, topRef).
}

FUNCTION lts_vertical_hold {
    PARAMETER params.
    PARAMETER engines.
    PARAMETER info.
    PARAMETER targetContext.

    LOCAL upAxis IS UP:FOREVECTOR.
    LOCAL abortReason IS "".
    LOCAL bottomHeight IS lts_bottom_height(-upAxis).
    LOCAL nextBounds IS TIME:SECONDS.
    // v54：staged engine shutdown after flip.
    LOCAL activeEngines IS LIST().
    FOR e IN engines { activeEngines:ADD(e). }
    LOCAL activeInfo IS info.
    LOCAL shutdownEnabled IS FALSE.
    LOCAL recoveryMode IS "pad".
    IF params:HASKEY("recoveryMode") {
        SET recoveryMode TO params["recoveryMode"].
    }
    IF (recoveryMode = "tower")
        AND params:HASKEY("postFlipShutdownEnabled")
        AND params["postFlipShutdownEnabled"] {
        SET shutdownEnabled TO TRUE.
    }
    LOCAL shutdownOrder IS LIST().
    IF params:HASKEY("postFlipShutdownOrder") {
        SET shutdownOrder TO params["postFlipShutdownOrder"].
    }
    LOCAL shutdownDv IS LIST().
    IF params:HASKEY("postFlipShutdownDv") {
        SET shutdownDv TO params["postFlipShutdownDv"].
    }
    LOCAL shutdownMaxAngle IS 5.
    IF params:HASKEY("postFlipShutdownMaxAngle") {
        SET shutdownMaxAngle TO params["postFlipShutdownMaxAngle"].
    }
    LOCAL shutdownIndex IS 0.
    LOCAL shutdownBaseSpeed IS -1.

    // 翻转阶段用较快的 flipMaxStoppingTime；HOLD 用回保守值。
    SET STEERINGMANAGER:MAXSTOPPINGTIME TO params["maxStoppingTime"].

    // 目标位置每拍都要按当前天体旋转重新算；这里只取入口高度。
    LOCAL targetPosition IS targetContext["geo"]:ALTITUDEPOSITION(
        targetContext["altitude"]
    ).
    LOCAL entryHeight IS VDOT(
        SHIP:POSITION - bottomHeight * upAxis - targetPosition,
        upAxis
    ).
    LOCAL entrySpeed IS MAX(0, -SHIP:VERTICALSPEED).
    LOCAL entryGravity IS lts_surface_gravity().
    LOCAL entryMass IS MAX(0.001, SHIP:MASS).
    LOCAL entryThrust IS lts_group_thrust(engines).
    LOCAL entryMaxDecel IS MAX(
        0, entryThrust / entryMass - entryGravity
    ).
    // 减速剖面：vRef = sqrt(vtd^2 + 2*decelRef*h)。
    // 只用“刚好够用”的减速度会让下降过慢：HOLD 入口速度低、高度大时
    // decelRef 很小，vRef 从一开就贴着 touchdownSpeed，后半段磨很久。
    // 加一个下限，让速度保持到更接近地面再收敛。
    // v38：Flight16 landing burn 垂直参考：
    //   h > HT: vRef = sqrt(VT^2 + 2*aRef*(h-HT))
    //   h <= HT: 从 VT 线性收到 touchdownSpeed
    // 同时用对应减速前馈，避免旧固定减速度剖面低空变慢。
    LOCAL profileDecel IS params["landingRefDecel"].
    IF profileDecel > 0.9 * entryMaxDecel {
        SET profileDecel TO 0.9 * entryMaxDecel.
    }
    LOCAL profileHT IS MAX(1, params["landingRefHT"]).
    LOCAL profileVT IS MAX(0, params["landingRefVT"]).
    LOCAL profileVTouch IS MAX(0, params["touchdownSpeed"]).
    // v50：Flight16 固定 aRef 剖面假设 HOLD 入口仍有约85 m/s；
    // 本机翻转结束时可能只有约42 m/s。若仍用固定 aRef，HOLD 会把
    // 油门压到最小值并向下降头追参考速度。这里按 HOLD 入口速度
    // 自适应降低 aRef/profileVT，保证参考速度不从入口突然上跳。
    IF entryHeight > profileHT {
        IF entrySpeed < profileVT {
            SET profileVT TO entrySpeed.
            SET profileDecel TO 0.
        } ELSE {
            LOCAL anchorDecel IS MAX(0,
                (entrySpeed^2 - profileVT^2)
                    / (2 * (entryHeight - profileHT))
            ).
            IF anchorDecel < profileDecel {
                SET profileDecel TO anchorDecel.
            }
        }
    }

    // 姿态从 HOLD 入口平滑到加速度指令。
    LOCAL holdStartVector IS lts_thrust_axis(engines).
    IF holdStartVector:MAG < 0.000001 {
        SET holdStartVector TO upAxis.
    }
    LOCAL holdStartTime IS TIME:SECONDS.
    LOCAL nextDisplay IS TIME:SECONDS.

    // 垂直速度 PD：setpoint = -vRef，input = VERTICALSPEED。
    // 积分项按 0 传入，直接用 PD。
    LOCAL verticalPid IS PIDLOOP(
        params["verticalKp"],
        0,
        params["verticalKd"]
    ).
    SET verticalPid:MAXOUTPUT TO 1.
    SET verticalPid:MINOUTPUT TO -1.

    // 水平位置 PD：setpoint = 0；input 用 -posError，输出才朝目标。
    LOCAL pidNorth IS PIDLOOP(
        params["horizKp"], 0, params["horizKd"]
    ).
    LOCAL pidEast IS PIDLOOP(
        params["horizKp"], 0, params["horizKd"]
    ).
    SET pidNorth:SETPOINT TO 0.
    SET pidEast:SETPOINT TO 0.
    SET pidNorth:MAXOUTPUT TO params["horizMaxAccel"].
    SET pidNorth:MINOUTPUT TO -params["horizMaxAccel"].
    SET pidEast:MAXOUTPUT TO params["horizMaxAccel"].
    SET pidEast:MINOUTPUT TO -params["horizMaxAccel"].

    UNTIL FALSE {
        IF TIME:SECONDS >= nextBounds {
            SET bottomHeight TO lts_bottom_height(-upAxis).
            SET nextBounds TO TIME:SECONDS
                + params["boundsUpdatePeriod"].
        }
        SET targetPosition TO targetContext["geo"]:ALTITUDEPOSITION(
            targetContext["altitude"]
        ).
        LOCAL heightNow IS VDOT(
            SHIP:POSITION - bottomHeight * upAxis - targetPosition,
            upAxis
        ).
        LOCAL vDown IS MAX(0, -SHIP:VERTICALSPEED).

        // cutoff：默认等真正触地后再断油（发动机保持工作到接地）。
        IF SHIP:STATUS = "LANDED" OR SHIP:STATUS = "SPLASHED" {
            BREAK.
        }
        IF params["cutoffAfterTouchdown"] {
            // STATUS 更新可能慢一拍：高度贴零且基本不再下沉也算触地。
            IF (heightNow <= 0.05) AND (SHIP:VERTICALSPEED >= -0.05) {
                BREAK.
            }
        } ELSE {
            // 旧行为：按高度或剩余落地时间提前断油。
            IF (heightNow <= params["cutoffAGL"])
                AND (vDown <= params["cutoffMaxSink"]) {
                BREAK.
            }
            IF (vDown > 0.01)
                AND ((heightNow / vDown) <= params["cutoffLeadTime"]) {
                BREAK.
            }
            // 弹起/离地兜底：几乎贴地且不再下沉。
            IF (heightNow <= MAX(params["cutoffAGL"], 1))
                AND (SHIP:VERTICALSPEED >= 0) {
                BREAK.
            }
        }
        IF NOT lts_all_ignited(activeEngines) {
            SET abortReason TO "engine flameout in hold".
            BREAK.
        }

        LOCAL thrustNow IS lts_group_thrust(activeEngines).
        IF thrustNow < 1 {
            SET abortReason TO "no thrust in hold".
            BREAK.
        }
        LOCAL thrustAxis IS lts_thrust_axis(activeEngines).

        // v54：翻转完成并进入竖直姿态后，按 1-3-2 顺序关掉前两台。
        // 条件是垂直速度相对“首次竖直”时刻的下降量达到阈值；
        // 最后一台 raptor2 留到 touchdown cutoff。
        LOCAL verticalNow IS FALSE.
        IF thrustAxis:MAG > 0.000001 {
            SET verticalNow TO (VANG(thrustAxis, upAxis)
                <= shutdownMaxAngle).
        }
        IF shutdownEnabled AND verticalNow {
            IF shutdownBaseSpeed < 0 {
                SET shutdownBaseSpeed TO vDown.
            }
            IF (shutdownIndex < shutdownOrder:LENGTH - 1)
                AND (shutdownIndex < shutdownDv:LENGTH)
                AND (activeEngines:LENGTH > 1) {
                LOCAL dvSinceVertical IS shutdownBaseSpeed - vDown.
                IF dvSinceVertical >= shutdownDv[shutdownIndex] {
                    LOCAL shutTag IS shutdownOrder[shutdownIndex].
                    LOCAL shutDone IS FALSE.
                    FOR e IN activeEngines {
                        IF e:TAG = shutTag {
                            IF e:IGNITION { e:SHUTDOWN(). }
                            SET shutDone TO TRUE.
                        }
                    }
                    IF shutDone {
                        LOCAL nextEngines IS LIST().
                        FOR e IN activeEngines {
                            IF e:TAG <> shutTag { nextEngines:ADD(e). }
                        }
                        SET activeEngines TO nextEngines.
                        IF activeEngines:LENGTH > 0 {
                            // lts_engine_info 只返回 TiS/thrustVector，target steering
                            // 还需要 refFacing/refTop；这里用新推力轴重新建立滚转基准。
                            LOCAL newInfo IS lts_engine_info(activeEngines).
                            LOCAL topNew IS VXCL(
                                newInfo["thrustVector"],
                                activeInfo["refTop"]
                            ).
                            IF topNew:MAG < 0.000001 {
                                SET topNew TO VXCL(
                                    newInfo["thrustVector"], upAxis
                                ).
                            }
                            IF topNew:MAG < 0.000001 {
                                SET topNew TO VXCL(
                                    newInfo["thrustVector"],
                                    NORTH:FOREVECTOR
                                ).
                            }
                            SET newInfo["refFacing"] TO newInfo["thrustVector"].
                            SET newInfo["refTop"] TO topNew:NORMALIZED.
                            SET activeInfo TO newInfo.
                        }
                        lts_log(params, "post-flip shutdown " + shutTag
                            + " dv=" + ROUND(dvSinceVertical, 1)).
                        SET thrustNow TO lts_group_thrust(activeEngines).
                        SET thrustAxis TO lts_thrust_axis(activeEngines).
                    }
                    SET shutdownIndex TO shutdownIndex + 1.
                }
            }
        }

        LOCAL localGravity IS lts_surface_gravity().
        LOCAL shipMass IS MAX(0.001, SHIP:MASS).

        LOCAL vRef IS 0.
        IF heightNow > profileHT {
            SET vRef TO SQRT(MAX(0,
                profileVT^2
                    + 2 * profileDecel * (heightNow - profileHT)
            )).
        } ELSE {
            // v58：H<0 时参考速度不能继续低于 touchdownSpeed。
            // 之前 heightNow 为负会把 vRef 从1 m/s 一路拖到0.1 m/s，
            // 造成 target 下方长时间低速悬停。
            SET vRef TO profileVTouch
                + (profileVT - profileVTouch)
                    * MAX(0, heightNow) / profileHT.
        }

        // 水平位置误差（目标在旋转天体上，每拍刷新）。
        LOCAL posError IS VXCL(
            upAxis, targetPosition - SHIP:POSITION
        ).
        LOCAL miss IS posError:MAG.

        LOCAL northAxis IS VXCL(upAxis, NORTH:FOREVECTOR).
        IF northAxis:MAG < 0.000001 {
            SET northAxis TO VXCL(upAxis, EAST:FOREVECTOR).
        }
        IF northAxis:MAG < 0.000001 {
            SET northAxis TO VXCL(upAxis, SHIP:FACING:STARVECTOR).
        }
        SET northAxis TO northAxis:NORMALIZED.
        LOCAL eastAxis IS VCRS(upAxis, northAxis).
        IF eastAxis:MAG < 0.000001 {
            SET eastAxis TO VXCL(upAxis, EAST:FOREVECTOR).
        }
        SET eastAxis TO eastAxis:NORMALIZED.

        // PID 的 ERROR = setpoint - input；input 用 -posError，输出才朝目标。
        LOCAL errorNorth IS VDOT(posError, northAxis).
        LOCAL errorEast IS VDOT(posError, eastAxis).
        LOCAL aNorth IS pidNorth:UPDATE(TIME:SECONDS, -errorNorth).
        LOCAL aEast IS pidEast:UPDATE(TIME:SECONDS, -errorEast).
        LOCAL aHoriz IS aNorth * northAxis + aEast * eastAxis.

        // 近地淡出减速前馈。vRef 剖面在地面附近已经收敛到 touchdownSpeed，
        // 此时正确的前馈是悬停推力（g），不是 decelRef+g。否则前馈多给的推力
        // 会把下降速度压到 0，表现为贴地悬停、然后被 cutoff 判成触地。
        LOCAL decelFF IS profileDecel.
        IF heightNow <= profileHT {
            SET decelFF TO MAX(0,
                (profileVT - profileVTouch) / profileHT * vDown
            ).
        }
        LOCAL verticalAccel IS decelFF + localGravity.
        LOCAL maxAccelAvail IS thrustNow / shipMass.
        LOCAL lateralCap IS 0.
        IF maxAccelAvail > verticalAccel {
            SET lateralCap TO params["lateralFraction"] * SQRT(
                MAX(0, maxAccelAvail^2 - verticalAccel^2)
            ).
        }
        LOCAL tiltCapAccel IS verticalAccel * TAN(params["maxTilt"]).
        LOCAL horizCap IS MIN(
            params["horizMaxAccel"], MIN(lateralCap, tiltCapAccel)
        ).
        IF aHoriz:MAG > horizCap {
            IF horizCap > 0.0001 {
                SET aHoriz TO aHoriz:NORMALIZED * horizCap.
            } ELSE {
                SET aHoriz TO V(0, 0, 0).
            }
        }
        LOCAL accelCmd IS verticalAccel * upAxis + aHoriz.
        LOCAL cmdVector IS accelCmd:NORMALIZED.
        LOCAL tiltToCmd IS 90.
        IF thrustAxis:MAG > 0.000001 {
            SET tiltToCmd TO VANG(thrustAxis, accelCmd).
        }
        LOCAL throttleFF IS accelCmd:MAG * shipMass / MAX(
            1, thrustNow * MAX(0.2, COS(tiltToCmd))
        ).
        SET verticalPid:SETPOINT TO -vRef.
        LOCAL verticalPidOut IS verticalPid:UPDATE(
            TIME:SECONDS, SHIP:VERTICALSPEED
        ).
        LOCAL throttleCmd IS throttleFF + verticalPidOut.
        lts_set_throttle(
            params, throttleCmd, params["minThrottleCommand"], 1
        ).

        // 姿态目标从 HOLD 入口平滑到 accelCmd，之后保持 accelCmd。
        LOCAL holdFrac IS MIN(
            1,
            (TIME:SECONDS - holdStartTime)
                / MAX(0.1, params["holdRampTime"])
        ).
        LOCAL holdEased IS holdFrac * holdFrac * (3 - 2 * holdFrac).
        LOCAL blendVector IS holdStartVector * (1 - holdEased)
            + cmdVector * holdEased.
        IF blendVector:MAG < 0.000001 {
            SET blendVector TO cmdVector.
        }
        SET LTS_STEER_TARGET TO lts_target_steering(
            blendVector:NORMALIZED, activeInfo["TiS"],
            params["targetRoll"], activeInfo["refFacing"], activeInfo["refTop"]
        ).

        IF TIME:SECONDS >= nextDisplay {
            PRINT "TARGET " + targetContext["name"]
                + " lat=" + ROUND(targetContext["geo"]:LAT, 5)
                + " lng=" + ROUND(targetContext["geo"]:LNG, 5)
                + " alt=" + ROUND(targetContext["altitude"], 1).
            LOCAL holdLine IS "HOLD H=" + ROUND(heightNow, 1)
                + " miss=" + ROUND(miss, 1)
                + " V/S=" + ROUND(SHIP:VERTICALSPEED, 1)
                + " ref=" + ROUND(vRef, 1)
                + " hvel=" + ROUND(
                    VXCL(upAxis, SHIP:VELOCITY:SURFACE):MAG, 1
                )
                + " tilt=" + ROUND(tiltToCmd, 1)
                + " cmd=" + ROUND(LTS_THROTTLE_TARGET, 1)
                + " rawT=" + ROUND(SHIP:CONTROL:MAINTHROTTLE, 2)
                + " thr=" + ROUND(lts_actual_thrust(activeEngines), 0)
                + " lit=" + ROUND(lts_lit_count(activeEngines), 0).
            PRINT holdLine.
            lts_log(params, holdLine).
            SET nextDisplay TO TIME:SECONDS + 0.5.
        }
        WAIT 0.
    }

    RETURN LEXICON(
        "ok", abortReason = "",
        "reason", abortReason
    ).
}

// ---------------------------------------------------------------------------
// Cutoff
// ---------------------------------------------------------------------------

FUNCTION lts_cutoff {
    PARAMETER params.
    PARAMETER engines.
    PARAMETER info.

    PRINT "Landing: cutoff.".
    lts_log(params, "cutoff").

    // 柔和 cutoff：在控制循环里把目标降到 0，再关机；不能只调用一次
    // lts_set_throttle 后阻塞等待，否则目标会停在半路。
    LOCAL cutoffStart IS TIME:SECONDS.
    LOCAL cutoffDone IS FALSE.
    UNTIL cutoffDone {
        lts_set_throttle(params, 0, 0, 1).
        IF (LTS_THROTTLE_TARGET <= 0.02)
            OR (TIME:SECONDS >= cutoffStart
                + params["cutoffThrottleTime"]) {
            SET cutoffDone TO TRUE.
        } ELSE {
            WAIT 0.
        }
    }
    WAIT 0.
    FOR e IN engines {
        IF e:IGNITION { e:SHUTDOWN(). }
    }
    WAIT 0.

    SET LTS_STEER_TARGET TO lts_target_steering(
        UP:FOREVECTOR, info["TiS"], params["targetRoll"],
        info["refFacing"], info["refTop"]
    ).
    WAIT params["settleTime"].
    lts_unlock_controls().

    // 默认不恢复翼面：程序结束后保持 78°。A/B 在翻转完成时已锁 78°，
    // 这里再补一次两对翼面兜底。
    IF params["flapRestoreOnExit"] {
        lts_flap_restore().
    } ELSE {
        lts_flap_set_pair(params, params["flapTagsFirst"]).
        lts_flap_set_pair(params, params["flapTagsSecond"]).
    }

    lts_log(params, "landing complete").
    RETURN TRUE.
}

// ---------------------------------------------------------------------------
// Budget / validation
// ---------------------------------------------------------------------------

FUNCTION lts_print_budget {
    PARAMETER params.
    PARAMETER info.

    LOCAL localGravity IS lts_surface_gravity().
    LOCAL shipMass IS MAX(0.001, SHIP:MASS).
    LOCAL maxAccel IS info["thrust"] / shipMass.
    LOCAL netAccel IS maxAccel - localGravity.
    LOCAL vDown IS MAX(0, -SHIP:VERTICALSPEED).
    LOCAL ignitionLag IS params["ignitionTimeout"].
    LOCAL dropIgnition IS vDown * ignitionLag
        + 0.5 * localGravity * ignitionLag^2.
    LOCAL vAfterIgnition IS vDown + localGravity * ignitionLag.
    LOCAL dropFlip IS vAfterIgnition * params["flipBudgetTime"]
        + 0.5 * localGravity * params["flipBudgetTime"]^2.
    LOCAL vAtVertical IS vAfterIgnition
        + localGravity * params["flipBudgetTime"].
    LOCAL stopDist IS 0.
    IF netAccel > 0.1 {
        SET stopDist TO vAtVertical^2 / (2 * netAccel).
    }
    LOCAL budgetTotal IS dropIgnition + dropFlip + stopDist
        + params["flipReserve"].

    PRINT "Landing budget: thrust=" + ROUND(info["thrust"], 1)
        + " kN  mass=" + ROUND(shipMass, 1) + " t".
    PRINT "  TWR=" + ROUND(maxAccel / MAX(0.01, localGravity), 2)
        + "  net=" + ROUND(netAccel, 2) + " m/s2"
        + "  maxMass=" + ROUND(
            info["thrust"] / MAX(
                0.01, localGravity + params["minNetDecel"]
            ),
            1
        ) + " t".
    PRINT "  vDown=" + ROUND(vDown, 1)
        + "  dropIgn=" + ROUND(dropIgnition, 0)
        + "  dropFlip=" + ROUND(dropFlip, 0)
        + "  stopDist=" + ROUND(stopDist, 0)
        + "  total=" + ROUND(budgetTotal, 0)
        + " / " + ROUND(params["ignitionAGL"], 0) + " m".
    IF budgetTotal > params["ignitionAGL"] {
        PRINT "WARNING: the "
            + ROUND(params["ignitionAGL"], 0)
            + " m budget may be insufficient.".
    }
    IF (params["requireFeasible"])
        AND (budgetTotal > params["ignitionAGL"]) {
        RETURN FALSE.
    }
    RETURN TRUE.
}

// ---------------------------------------------------------------------------
// Entry point
// ---------------------------------------------------------------------------

FUNCTION lts_list_waypoints {
    PRINT "Landing: waypoints on " + SHIP:BODY:NAME + ":".
    FOR wp IN ALLWAYPOINTS() {
        IF wp:GEOPOSITION:BODY:NAME = SHIP:BODY:NAME {
            PRINT "  " + wp:NAME + "  alt=" + ROUND(wp:ALTITUDE, 1).
        }
    }
}

FUNCTION lts_resolve_target {
    PARAMETER params.

    LOCAL found IS 0.
    FOR wp IN ALLWAYPOINTS() {
        IF wp:GEOPOSITION:BODY:NAME = SHIP:BODY:NAME {
            IF wp:NAME = params["landingSiteWaypoint"] {
                SET found TO wp.
            }
        }
    }
    IF found = 0 {
        PRINT "Landing: waypoint '" + params["landingSiteWaypoint"]
            + "' not found.".
        lts_list_waypoints().
        RETURN LEXICON("ok", FALSE).
    }

    LOCAL targetGeo IS found:GEOPOSITION.
    LOCAL groundAltitude IS targetGeo:TERRAINHEIGHT.
    IF SHIP:BODY:HASOCEAN AND groundAltitude < 0 {
        SET groundAltitude TO 0.
    }
    LOCAL targetAltitude IS MAX(found:ALTITUDE, groundAltitude)
        + params["altitudeOffset"].
    IF targetAltitude < groundAltitude {
        SET targetAltitude TO groundAltitude.
    }
    LOCAL aboveGround IS targetAltitude - groundAltitude.
    IF aboveGround > params["maxTargetAboveTerrain"] {
        SET targetAltitude TO groundAltitude
            + params["maxTargetAboveTerrain"].
    }

    RETURN LEXICON(
        "ok", TRUE,
        "name", found:NAME,
        "geo", targetGeo,
        "altitude", targetAltitude,
        "groundAltitude", groundAltitude
    ).
}

FUNCTION lts_landing {
    PARAMETER params.

    SET CONFIG:IPU TO params["kOSIPU"].
    SET LTS_AB_SET TO FALSE.
    SET LTS_CD_SET TO FALSE.
    SET LTS_FLAP_ENTRIES TO LIST().
    // v44：先清掉上一次运行可能遗留的 throttle/steering lock，
    // 否则新的 LOCK THROTTLE 可能无法生效。
    IF LTS_THROTTLE_LOCKED { UNLOCK THROTTLE. }
    IF LTS_STEER_LOCKED { UNLOCK STEERING. }
    SET LTS_THROTTLE_TARGET TO 0.
    SET LTS_THROTTLE_UPDATE_TIME TO TIME:SECONDS.
    SET LTS_STEER_TARGET TO 0.
    SET LTS_THROTTLE_LOCKED TO FALSE.
    SET LTS_STEER_LOCKED TO FALSE.
    CLEARSCREEN.
    PRINT "Starship landing segment: armed, ignition at "
        + ROUND(params["ignitionAGL"], 0) + " m AGL.".
    lts_log(params, "armed; ignitionAGL=" + params["ignitionAGL"]).

    WAIT UNTIL SHIP:UNPACKED.

    // 在等待前校验：打印可见的 tag/action/field，并在地面就停止，
    // 避免到 600 m 触发时才发现问题。
    LOCAL engineResult IS lts_find_engines(params).
    IF NOT engineResult["ok"] {
        PRINT "Landing: engine validation failed; not igniting.".
        RETURN FALSE.
    }
    LOCAL flapResult IS lts_flap_prepare(params).
    IF NOT flapResult["ok"] {
        PRINT "Landing: flap validation failed; not igniting.".
        RETURN FALSE.
    }
    LOCAL targetResult IS lts_resolve_target(params).
    IF NOT targetResult["ok"] {
        PRINT "Landing: target validation failed; not igniting.".
        RETURN FALSE.
    }
    PRINT "Landing target: " + targetResult["name"]
        + " lat=" + ROUND(targetResult["geo"]:LAT, 5)
        + " lng=" + ROUND(targetResult["geo"]:LNG, 5)
        + " alt=" + ROUND(targetResult["altitude"], 1) + " m".
    lts_log(params, "target: " + targetResult["name"]
        + " lat=" + targetResult["geo"]:LAT
        + " lng=" + targetResult["geo"]:LNG).

    // v37：lowalt 在1.1 km释放后、landing在900 m点火前，预点火姿态保持。
    // 仍不点火、不锁油门；只把当前姿态锁住，避免中间200 m无控制。
    LOCAL bottomHeight IS lts_bottom_height(-UP:FOREVECTOR).
    LOCAL preHoldActive IS FALSE.
    LOCAL preIgnited IS FALSE.
    LOCAL preHoldEnabled IS TRUE.
    IF params:HASKEY("preIgnitionHold") {
        SET preHoldEnabled TO params["preIgnitionHold"].
    }
    IF preHoldEnabled AND (lts_bottom_agl(bottomHeight) > params["ignitionAGL"]) {
        SAS OFF.
        RCS ON.
        lts_configure_steering(params).
        SET LTS_STEER_TARGET TO lts_preignition_target(
            params["preIgnitionAoA"]
        ).
        LOCK STEERING TO LTS_STEER_TARGET.
        SET LTS_STEER_LOCKED TO TRUE.
        SET preHoldActive TO TRUE.
        // v41：预点火只激活引擎，不控油门、不锁油门。
        IF params["preIgnitionStartEngine"] {
            lts_shutdown_others(engineResult["engines"]).
            IF lts_ignite_only(params, engineResult["engines"]) {
                SET preIgnited TO TRUE.
                PRINT "Landing: pre-ignition engine ignition confirmed (throttle untouched).".
                lts_log(params, "pre-ignition engine ignition confirmed; throttle untouched").
            } ELSE {
                PRINT "Landing: pre-ignition engine start failed; will retry at trigger.".
            }
        }
        PRINT "Landing: pre-ignition attitude hold active at AGL="
            + ROUND(lts_bottom_agl(bottomHeight), 1).
        lts_log(params, "pre-ignition attitude hold active; AGL="
            + ROUND(lts_bottom_agl(bottomHeight), 1)).
    }
    LOCAL nextBounds IS TIME:SECONDS.
    LOCAL nextDisplay IS TIME:SECONDS.
    UNTIL (lts_bottom_agl(bottomHeight) <= params["ignitionAGL"])
        AND (SHIP:VERTICALSPEED < 0)
        AND ((SHIP:STATUS = "FLYING")
            OR (SHIP:STATUS = "SUB_ORBITAL")) {
        IF TIME:SECONDS >= nextBounds {
            SET bottomHeight TO lts_bottom_height(-UP:FOREVECTOR).
            // v51：预点火只锁定接管瞬间的 AoA90 目标，不再每个周期
            // 跟随 FPA 重算；否则无推力时 FPA 变陡会让机头持续下压。
            SET nextBounds TO TIME:SECONDS
                + params["boundsUpdatePeriod"].
        }
        IF TIME:SECONDS >= nextDisplay {
            LOCAL aoaNow IS 0.
            IF SHIP:VELOCITY:SURFACE:MAG > 1 {
                SET aoaNow TO VANG(
                    SHIP:FACING:FOREVECTOR, SHIP:VELOCITY:SURFACE
                ).
            }
            PRINT "Armed: AGL=" + ROUND(lts_bottom_agl(bottomHeight), 1)
                + "  V/S=" + ROUND(SHIP:VERTICALSPEED, 1)
                + "  AoA=" + ROUND(aoaNow, 1).
            SET nextDisplay TO TIME:SECONDS + 1.
        }
        WAIT 0.
    }

    LOCAL engines IS engineResult["engines"].
    LOCAL info IS lts_engine_info(engines).
    IF NOT info["ok"] {
        IF preHoldActive AND LTS_STEER_LOCKED {
            UNLOCK STEERING.
            SET LTS_STEER_LOCKED TO FALSE.
        }
        PRINT "Landing: engine info failed: " + info["reason"].
        RETURN FALSE.
    }
    IF NOT lts_print_budget(params, info) {
        IF preHoldActive AND LTS_STEER_LOCKED {
            UNLOCK STEERING.
            SET LTS_STEER_LOCKED TO FALSE.
        }
        PRINT "Landing: feasibility gate refused ignition.".
        RETURN FALSE.
    }

    IF preHoldActive AND LTS_STEER_LOCKED {
        UNLOCK STEERING.
        SET LTS_STEER_LOCKED TO FALSE.
    }

    PRINT "Landing: trigger at "
        + ROUND(lts_bottom_agl(bottomHeight), 1) + " m AGL.".
    lts_log(params, "trigger; AGL="
        + ROUND(lts_bottom_agl(bottomHeight), 1)).

    // 接管：点火时先保持腹部姿态；第一台点亮后立即开始翻转。
    IF LTS_THROTTLE_LOCKED {
        UNLOCK THROTTLE.
        SET LTS_THROTTLE_LOCKED TO FALSE.
    }
    SAS OFF.
    RCS ON.
    lts_configure_steering(params).
    SET LTS_STEER_TARGET TO SHIP:FACING.
    lts_set_throttle_now(params["flipThrottleStart"]).
    lts_lock_controls().
    IF preIgnited {
        // v44：预点火是在0油门下只点火；进入翻转后确认是否真的产生推力。
        // 某些引擎在0油门点火后不会响应后续 throttle，必要时在此按当前
        // throttle 重新点火，保证翻转期间油门非零。
        WAIT 0.3.
        IF lts_actual_thrust(engines) < 1 {
            PRINT "Landing: pre-ignition engines produced no thrust; re-igniting with throttle.".
            lts_log(params, "pre-ignition engines no thrust; re-ignite with throttle").
            FOR e IN engines {
                IF e:IGNITION { e:SHUTDOWN(). }
            }
            WAIT 0.2.
            IF NOT lts_ignite(params, engines) {
                RETURN lts_abort(params, engines, "re-ignition failed").
            }
            lts_log(params, "pre-ignition engines re-ignited with throttle").
        } ELSE {
            PRINT "Landing: pre-ignition engine already lit; starting powered flip.".
            lts_log(params, "pre-ignition engine already lit").
        }
    } ELSE {
        lts_shutdown_others(engines).
        IF NOT lts_ignite(params, engines) {
            RETURN lts_abort(params, engines, "engine ignition failed").
        }
        lts_log(params, "first engine ignition confirmed").
        PRINT "Landing: first engine lit; starting powered flip.".
    }

    // Ignition is confirmed: C/D to 78 deg. A/B are locked at 78 deg when
    // the flip hands over to HOLD (angle <= flipDoneAngle).
    IF lts_flap_set_pair(params, params["flapTagsFirst"]) {
        SET LTS_CD_SET TO TRUE.
        PRINT "Landing: C/D flaps set to 78 deg.".
        lts_log(params, "C/D flaps set to 78 deg").
    } ELSE {
        PRINT "Landing: C/D flap set failed; continuing.".
    }

    IF NOT lts_flip(params, engines, info) {
        RETURN lts_abort(params, engines, "flip failed").
    }

    // 翻转完成/切 HOLD：A/B 直接锁 78°（不再等 20°）。
    IF NOT LTS_AB_SET {
        IF lts_flap_set_pair(params, params["flapTagsSecond"]) {
            SET LTS_AB_SET TO TRUE.
            PRINT "Landing: A/B flaps locked at 78 deg at flip done.".
            lts_log(params, "A/B flaps locked at flip done").
        } ELSE {
            PRINT "Landing: A/B flap set failed; continuing.".
        }
    }

    LOCAL holdResult IS lts_vertical_hold(
        params, engines, info, targetResult
    ).
    IF NOT holdResult["ok"] {
        RETURN lts_abort(params, engines, holdResult["reason"]).
    }
    lts_cutoff(params, engines, info).
    RETURN TRUE.
}
