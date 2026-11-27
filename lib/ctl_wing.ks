// 翼面三通道混控库（无状态，只有函数定义，加载时无副作用）。
//
// 角色定义（与 starship.craft 的 tag 一致）：
//   A = 左前翼，B = 右前翼，C = 左后翼，D = 右后翼
//
// 通道关系：
//   俯仰：A、B 同向，C、D 反向
//   偏航：A、D 同向，B、C 反向
//   滚转：A、C 同向，B、D 反向
//
// 折算成每面的舵偏量（三通道按此表相加）：
//   A = +pitch +yaw +roll
//   B = +pitch -yaw -roll
//   C = -pitch -yaw +roll
//   D = -pitch +yaw -roll
//
// 三路之和的峰值超过 1 时四路同除峰值（等比缩放），避免饱和时比例失真。
// 输出角 = clamp(base + sign * delta * maxDelta, min, max)。
//
// 角度写入依赖 GameData/SEPFlapControl 提供的 PartModule SEPFlapTarget
// （由 SEPFlapControl.cfg 挂到每个带 ModuleSEPControlSurface 的部件上）。
// 它把 Target Angle / Control Enabled / Actual Angle 暴露成 guiActive=true
// 的字段，kOS 直接 SETFIELD/GETFIELD；模块内部用反射写 SEP 的 deployAngle。
//
// 为什么不用 kOS addon：KSP 1.12 只把 Mod DLL 加载进 AssemblyLoader 的
// ProxyDomain 做扫描，主 AppDomain 惰性加载；kOS 1.5.1 的 AssemblyWalk 扫不到
// 外部程序集（实测计数恒为内置的 117/4）。PartModule 由 KSP 部件系统实例化，
// 不受影响。
//
// 典型用法：
//   LOCAL wing IS ctl_wing_init(params).
//   IF wing["ok"] {
//       ctl_wing_command(params, wing, pitchCmd, yawCmd, rollCmd).
//   }
//   ...
//   ctl_wing_release(params, wing).
//
// 单位：角度为度，三通道输入归一化到 [-1, 1]。

// ---------------------------------------------------------------------------
// 参数与角色
// ---------------------------------------------------------------------------

FUNCTION ctl_wing_roles {
    RETURN LIST("A", "B", "C", "D").
}

// 默认参数。boot 可以覆盖任意键；ctl_wing_init 只对缺失键补默认值。
FUNCTION ctl_wing_defaults {
    RETURN LEXICON(
        "wingModuleName", "SEPFlapTarget",
        "wingAngleField", "Target Angle",
        "wingEnableField", "Control Enabled",
        "wingActualField", "Actual Angle",
        "wingTags", LEXICON(
            "A", "A",
            "B", "B",
            "C", "C",
            "D", "D"
        ),
        "wingSigns", LEXICON(
            "A", 1,
            "B", 1,
            "C", 1,
            "D", 1
        ),
        "wingBaseAngle", 50,
        "wingMaxDelta", 24,
        "wingMinAngle", 0,
        "wingMaxAngle", 78
    ).
}

// 取参数：params 里有就用 params 的，否则用默认值。
FUNCTION ctl_wing_param {
    PARAMETER params.
    PARAMETER defaults.
    PARAMETER key.

    IF params:HASKEY(key) { RETURN params[key]. }
    RETURN defaults[key].
}

FUNCTION ctl_wing_fail {
    PARAMETER reason.

    RETURN LEXICON(
        "ok", FALSE,
        "reason", reason,
        "entries", LIST()
    ).
}

// ---------------------------------------------------------------------------
// 初始化
// ---------------------------------------------------------------------------

// 解析 A/B/C/D 四个翼面。每个 tag 必须恰好命中一个 SEPFlapTarget，
// 且该模块必须带有所需的字段。
// 返回的 entries 供 ctl_wing_apply / ctl_wing_readback / ctl_wing_release 使用。
FUNCTION ctl_wing_init {
    PARAMETER params.

    LOCAL defaults IS ctl_wing_defaults().
    LOCAL moduleName IS ctl_wing_param(params, defaults, "wingModuleName").
    LOCAL angleField IS ctl_wing_param(params, defaults, "wingAngleField").
    LOCAL enableField IS ctl_wing_param(params, defaults, "wingEnableField").
    LOCAL actualField IS ctl_wing_param(params, defaults, "wingActualField").

    LOCAL modules IS SHIP:MODULESNAMED(moduleName).
    IF modules:LENGTH = 0 {
        RETURN ctl_wing_fail(
            "no '" + moduleName + "' modules; "
            + "is GameData/SEPFlapControl installed?"
        ).
    }

    LOCAL tags IS ctl_wing_param(params, defaults, "wingTags").
    LOCAL entries IS LIST().

    FOR role IN ctl_wing_roles() {
        LOCAL tag IS tags[role].
        LOCAL found IS 0.
        LOCAL count IS 0.

        FOR m IN modules {
            IF m:PART:TAG = tag {
                SET found TO m.
                SET count TO count + 1.
            }
        }

        IF count = 0 {
            RETURN ctl_wing_fail("missing flap tag '" + tag + "'.").
        }
        IF count > 1 {
            RETURN ctl_wing_fail(
                "flap tag '" + tag + "' is on " + count + " parts."
            ).
        }
        IF NOT found:HASFIELD(angleField) {
            RETURN ctl_wing_fail(
                "flap '" + tag + "' has no field '" + angleField + "'."
            ).
        }
        IF NOT found:HASFIELD(enableField) {
            RETURN ctl_wing_fail(
                "flap '" + tag + "' has no field '" + enableField + "'."
            ).
        }
        IF NOT found:HASFIELD(actualField) {
            RETURN ctl_wing_fail(
                "flap '" + tag + "' has no field '" + actualField + "'."
            ).
        }

        entries:ADD(LEXICON(
            "role", role,
            "tag", tag,
            "module", found
        )).
    }

    RETURN LEXICON("ok", TRUE, "reason", "", "entries", entries).
}

// ---------------------------------------------------------------------------
// 混控
// ---------------------------------------------------------------------------

// 三通道 -> 四面舵偏量（归一化）。饱和时按峰值等比缩放。
FUNCTION ctl_wing_mix {
    PARAMETER pitch.
    PARAMETER yaw.
    PARAMETER roll.

    LOCAL deltaA IS pitch + yaw + roll.
    LOCAL deltaB IS pitch - yaw - roll.
    LOCAL deltaC IS 0 - pitch - yaw + roll.
    LOCAL deltaD IS 0 - pitch + yaw - roll.

    LOCAL peak IS MAX(
        MAX(ABS(deltaA), ABS(deltaB)),
        MAX(ABS(deltaC), ABS(deltaD))
    ).
    LOCAL scale IS 1.
    IF peak > 1 { SET scale TO 1 / peak. }

    RETURN LEXICON(
        "A", deltaA * scale,
        "B", deltaB * scale,
        "C", deltaC * scale,
        "D", deltaD * scale,
        "peak", peak,
        "scale", scale
    ).
}

// 把混控结果写成四个翼面的目标角。
FUNCTION ctl_wing_apply {
    PARAMETER params.
    PARAMETER wing.
    PARAMETER mix.

    IF NOT wing["ok"] {
        RETURN LEXICON(
            "ok", FALSE,
            "reason", wing["reason"],
            "angles", LEXICON()
        ).
    }

    LOCAL defaults IS ctl_wing_defaults().
    LOCAL signs IS ctl_wing_param(params, defaults, "wingSigns").
    LOCAL base IS ctl_wing_param(params, defaults, "wingBaseAngle").
    LOCAL maxDelta IS ctl_wing_param(params, defaults, "wingMaxDelta").
    LOCAL lowLimit IS ctl_wing_param(params, defaults, "wingMinAngle").
    LOCAL highLimit IS ctl_wing_param(params, defaults, "wingMaxAngle").
    LOCAL angleField IS ctl_wing_param(params, defaults, "wingAngleField").
    LOCAL enableField IS ctl_wing_param(params, defaults, "wingEnableField").

    LOCAL angles IS LEXICON().

    FOR entry IN wing["entries"] {
        LOCAL role IS entry["role"].
        LOCAL module IS entry["module"].
        LOCAL angle IS base + signs[role] * mix[role] * maxDelta.
        SET angle TO MAX(lowLimit, MIN(highLimit, angle)).
        SET angles[role] TO angle.

        // 首次输出时接管该翼面；模块会把 deploy 置真、三轴 ignore 置真。
        module:SETFIELD(enableField, TRUE).
        module:SETFIELD(angleField, angle).
    }

    RETURN LEXICON("ok", TRUE, "reason", "", "angles", angles).
}

// 混控 + 输出，一次完成。
FUNCTION ctl_wing_command {
    PARAMETER params.
    PARAMETER wing.
    PARAMETER pitch.
    PARAMETER yaw.
    PARAMETER roll.

    LOCAL mix IS ctl_wing_mix(pitch, yaw, roll).
    LOCAL applied IS ctl_wing_apply(params, wing, mix).

    RETURN LEXICON(
        "ok", applied["ok"],
        "reason", applied["reason"],
        "mix", mix,
        "angles", applied["angles"]
    ).
}

// ---------------------------------------------------------------------------
// 回读与释放
// ---------------------------------------------------------------------------

// 读回四个翼面的实际角（度）。
FUNCTION ctl_wing_readback {
    PARAMETER params.
    PARAMETER wing.

    LOCAL out IS LEXICON().
    IF NOT wing["ok"] { RETURN out. }

    LOCAL actualField IS ctl_wing_param(
        params, ctl_wing_defaults(), "wingActualField"
    ).

    FOR entry IN wing["entries"] {
        SET out[entry["role"]] TO entry["module"]:GETFIELD(actualField).
    }
    RETURN out.
}

// 释放翼面：模块会恢复接管前的原始状态。返回释放的面数。
FUNCTION ctl_wing_release {
    PARAMETER params.
    PARAMETER wing.

    LOCAL count IS 0.
    IF NOT wing["ok"] { RETURN count. }

    LOCAL enableField IS ctl_wing_param(
        params, ctl_wing_defaults(), "wingEnableField"
    ).

    FOR entry IN wing["entries"] {
        entry["module"]:SETFIELD(enableField, FALSE).
        SET count TO count + 1.
    }
    RETURN count.
}
