// SEP Super Heavy booster engine-mode calibration data.
//
// Source: tools/calibration/sepmodeprobe.ks run on the pad; raw log is
// 0:/logs/sep_probe.log. The probe cycled Next x6 and Previous x6 and returned
// to the starting mode, so the order below is verified for this SEP build.
//
// 游戏内推力现在由 GameData/SEP_25pct_thrust.cfg 强制为这组 25% 值，
// 覆盖 RSS&Stock 的 Real 推力补丁；删除该 patch 后 Real 存档会变回 4 倍。
//
// maxThrust is SHIP:MAXTHRUST at throttle 1 with that mode selected, in kN
// (the probe's engine snapshot shows thrust=0 because the engines are off at
// the snapshot instant; maxthrust is the useful number).
//
// TODO: minThrottle and spool-up time are not measured yet. The probe reports
// minthrottle=0 for every engine entry; treat it as 0 until a powered
// calibration says otherwise. `selectedIndex` is not exposed by this SEP
// build (HASFIELD('selectedIndex') = FALSE); use GETFIELD("Mode") for display.
//
// If SEP changes the mode names/actions, re-run the probe and update this file;
// do not guess localized action names.

GLOBAL SEP_MODE_DATA IS LEXICON(
    // Mode order as displayed after each "Next Engine Mode" action:
    //   0 Outer Twenty -> 1 Middle Eight -> 2 Middle Two -> 3 Center Three
    "engineModeCount", 4,

    // Probe header mapping (verify against the recovery profile before flight).
    "engineModeInitial", 0,          // Outer Twenty: liftoff / recovery start
    "engineModePreSeparation", 2,    // Middle Two
    "engineModePostSeparation", 1,   // Middle Eight
    "engineModeTerminal", 3,         // Center Three

    // Action names that HASACTION/DOACTION accepted on this install.
    "engineModeNextAction", "Next Engine Mode",
    "engineModePreviousAction", "Previous Engine Mode",

    // Measured SHIP:MAXTHRUST per mode, kN.
    "engineModeNames", LIST(
        "Outer Twenty", "Middle Eight", "Middle Two", "Center Three"
    ),
    "engineModeThrust", LIST(20229, 7969, 3065, 1839),

    // Named data blocks used by the recovery lexicon/probe header.
    "engineModeDataPostSeparation", LEXICON(
        "thrust", 7969,
        "minthrottle", 0,      // TODO: measure
        "spooluptime", 0       // TODO: measure
    ),
    "engineModeDataTerminal", LEXICON(
        "thrust", 1839,
        "minthrottle", 0,      // TODO: measure
        "spooluptime", 0       // TODO: measure
    ),

    // Full per-mode table for engine_mode.ks; indexes match engineModeNames.
    "engineModeData", LIST(
        LEXICON("name", "Outer Twenty", "thrust", 20229, "minthrottle", 0, "spooluptime", 0),
        LEXICON("name", "Middle Eight", "thrust", 7969, "minthrottle", 0, "spooluptime", 0),
        LEXICON("name", "Middle Two", "thrust", 3065, "minthrottle", 0, "spooluptime", 0),
        LEXICON("name", "Center Three", "thrust", 1839, "minthrottle", 0, "spooluptime", 0)
    )
).
