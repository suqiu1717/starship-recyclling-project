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
    "ignitionAGL", 900,
    "preIgnitionHold", TRUE,
    "preIgnitionAoA", 90,
    "preIgnitionStartEngine", TRUE,

    // 发动机：三台带万向节的海平面 Raptor，全程用到 cutoff
    "engineTags", LIST("raptor1", "raptor2", "raptor3"),
    "excludeEngineSubstrings", LIST("VAC", "BOOSTER"),
    // v57：分级关引擎只用于塔架回收；pad 回收保持原来的
    // “三台一起工作到 touchdown cutoff”行为。
    // 塔架模式改 recoveryMode="tower" 并把 postFlipShutdownEnabled 设为 TRUE。
    "recoveryMode", "pad",
    "postFlipShutdownEnabled", FALSE,
    "postFlipShutdownOrder", LIST("raptor1", "raptor3", "raptor2"),
    "postFlipShutdownDv", LIST(33, 36),
    "postFlipShutdownMaxAngle", 5,
    "ignitionTimeout", 2,
    "minThrottleCommand", 0.1,

    // 落点：Waypoint Manager 里的路径点名称（必须在该天体上）
    "landingSiteWaypoint", "pad3",
    "altitudeOffset", 0,
    "maxTargetAboveTerrain", 50,

    // 翼面：A/B 前翼，C/D 后翼。点火后 C/D 到 78°；A/B 在翻转完成、
    // 切 HOLD 时直接锁 78°（不再有 20° 门槛）。
    // SEP 动作设角度和 ignore 轴，但不会设 deploy；脚本另外补 Deploy。
    "flapTagsFirst", LIST("C", "D"),
    "flapTagsSecond", LIST("A", "B"),
    "flapAction", "Set to Landing angles",
    "flapAngle", 78,
    // FALSE：程序结束后保持 78°，不恢复原始状态
    "flapRestoreOnExit", FALSE,

    // 最快翻转：直接命令竖直目标，翻转阶段用 flipMaxStoppingTime；
    // 油门按实测角度进度 0.3 -> 0.6。HOLD 用 maxStoppingTime。
    "flipTimeout", 6,
    // v52：尽快翻转。仍用平滑参考，但缩短参考时间并允许更快的
    // steering 角速度，避免直接命令竖直造成来回振荡。
    "flipSlewTime", 3.0,
    "flipDoneMinHeight", 200,
    // 离竖直 15° 切 HOLD/PD；同一点锁 A/B 到 78°。
    "flipDoneAngle", 30,
    // 仅用于点火前高度预算的翻转耗时估计（秒）；实际翻转由转向速率决定。
    "flipBudgetTime", 2.0,
    "flipThrottleStart", 0.3,
    "flipThrottleEnd", 0.6,
    "throttleSlewRate", 2.0,
    "steeringTs", 2,
    "flipMaxStoppingTime", 3,
    "maxStoppingTime", 15,
    "targetRoll", 0,

    // 垂直速度 PD + 水平位置 PD
    "touchdownSpeed", 1.0,
    "verticalKp", 0.05,
    "verticalKd", 0,
    // v38：Flight16 landing-burn 垂直参考（hT=70 m、vT=21.2 m/s、aRef=6.2）
    "landingRefDecel", 6.2,
    "landingRefHT", 70,
    "landingRefVT", 21.2,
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
