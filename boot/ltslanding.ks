// Starship 着陆 profile。薄 boot：参数在这里，着陆逻辑在 guidance/landing.ks。
//
// CPU 的 Boot File Name 应为 /boot/ltslanding.ks，匹配
// saves/7544/Ships/VAB/starship.craft。
//
// 单位：m、s、m/s、t、deg。

GLOBAL SHIP_LANDING_PARAMS IS LEXICON(
    // 运行
    "kOSIPU", 2000,
    "boundsUpdatePeriod", 0.2,
    "logPath", "0:/logs/ship_landing.log",

    // 点火触发高度（船底 AGL）
    "ignitionAGL", 600,

    // 发动机：三台带万向节的海平面 Raptor，全程用到 cutoff
    "engineTags", LIST("raptor1", "raptor2", "raptor3"),
    "excludeEngineSubstrings", LIST("VAC", "BOOSTER"),
    "ignitionTimeout", 2,
    "minThrottleCommand", 0.1,

    // 落点：Waypoint Manager 里的路径点名称（必须在该天体上）
    "landingSiteWaypoint", "pad3",
    "altitudeOffset", 0,
    "maxTargetAboveTerrain", 50,

    // 翼面：A/B 前翼，C/D 后翼。点火后后翼到 78°；前翼在夹角 <20° 后到 78°。
    // SEP 动作设角度和 ignore 轴，但不会设 deploy；脚本另外补 Deploy。
    "flapTagsFirst", LIST("C", "D"),
    "flapTagsSecond", LIST("A", "B"),
    "flapAction", "Set to Landing angles",
    "flapAngle", 78,
    "flapABAngle", 20,
    // FALSE：程序结束后保持 78°，不恢复原始状态
    "flapRestoreOnExit", FALSE,

    // 动力翻转：第一台点亮即开始；油门 0.3 -> 0.6
    "flipDuration", 4,
    "flipTimeout", 8,
    "flipDoneMinHeight", 200,
    "flipDoneAngle", 15,
    "flipThrottleStart", 0.3,
    "flipThrottleEnd", 0.6,
    "throttleSlewRate", 2.0,
    "steeringTs", 2,
    "maxStoppingTime", 15,
    "targetRoll", 0,

    // 翻转末端过冲：时间表走完后按水平速度自适应倾斜，消水平速度
    "overshootEnableSpeed", 0.3,
    "overshootGain", 0.35,
    "overshootMaxAngle", 25,
    "overshootRampTime", 1.0,

    // 垂直速度 PD + 水平位置 PD
    "touchdownSpeed", 1.5,
    "verticalKp", 0.05,
    "verticalKd", 0,
    "holdDecelMin", 3.0,
    "flareHeight", 5.0,
    "holdRampTime", 1.5,
    "horizKp", 0.05,
    "horizKd", 0.35,
    "horizMaxAccel", 8.0,
    "lateralFraction", 0.75,
    "maxTilt", 30,
    "cutoffAGL", 0.5,
    "cutoffAfterTouchdown", TRUE,
    "cutoffThrottleTime", 0.3,
    "cutoffLeadTime", 0.5,
    "cutoffMaxSink", 3.0,
    "settleTime", 5,

    // 预算 / 可选门限
    "minNetDecel", 1.5,
    "flipReserve", 100,
    "requireFeasible", FALSE
).

WAIT UNTIL SHIP:UNPACKED.
RUNONCEPATH("0:/guidance/landing.ks").
lts_landing(SHIP_LANDING_PARAMS).
