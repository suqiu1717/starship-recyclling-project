// 翼面混控纯数学自检：不查 SHIP、不动机件，任何 CPU 上都能跑。
//
// 运行：RUNPATH("0:/tools/tests/wing_mix_test.ks").
//
// 校验内容：
//   - 纯俯仰：A=B、C=D、A=-C
//   - 纯偏航：A=D、B=C、A=-B
//   - 纯滚转：A=C、B=D、A=-B
//   - 三通道全满：峰值缩放、比例保持
//   - 零输入：四路全 0
//
// 注意：kOS 的 r / v / target 等是内置名，脚本里不能用作变量名。

RUNONCEPATH("0:/lib/ctl_wing.ks").

GLOBAL WING_TEST_CHECKS IS 0.
GLOBAL WING_TEST_FAILS IS 0.

FUNCTION wing_test_check {
    PARAMETER label.
    PARAMETER actual.
    PARAMETER expected.

    SET WING_TEST_CHECKS TO WING_TEST_CHECKS + 1.
    IF ABS(actual - expected) <= 0.000001 {
        PRINT "PASS  " + label + " = " + ROUND(actual, 4).
        RETURN TRUE.
    }
    SET WING_TEST_FAILS TO WING_TEST_FAILS + 1.
    PRINT "FAIL  " + label + " = " + ROUND(actual, 4)
        + "  want " + ROUND(expected, 4).
    RETURN FALSE.
}

CLEARSCREEN.
PRINT "=== wing mix test ===".

// --- 纯俯仰：AB 同向、CD 反向 ---
LOCAL mixP IS ctl_wing_mix(1, 0, 0).
wing_test_check("pitch A", mixP["A"], 1).
wing_test_check("pitch B", mixP["B"], 1).
wing_test_check("pitch C", mixP["C"], -1).
wing_test_check("pitch D", mixP["D"], -1).
wing_test_check("pitch A=B", mixP["A"], mixP["B"]).
wing_test_check("pitch C=D", mixP["C"], mixP["D"]).
wing_test_check("pitch A=-C", mixP["A"], 0 - mixP["C"]).

// --- 纯偏航：AD 同向、BC 反向 ---
LOCAL mixY IS ctl_wing_mix(0, 1, 0).
wing_test_check("yaw A", mixY["A"], 1).
wing_test_check("yaw B", mixY["B"], -1).
wing_test_check("yaw C", mixY["C"], -1).
wing_test_check("yaw D", mixY["D"], 1).
wing_test_check("yaw A=D", mixY["A"], mixY["D"]).
wing_test_check("yaw B=C", mixY["B"], mixY["C"]).
wing_test_check("yaw A=-B", mixY["A"], 0 - mixY["B"]).

// --- 纯滚转：AC 同向、BD 反向 ---
LOCAL mixR IS ctl_wing_mix(0, 0, 1).
wing_test_check("roll A", mixR["A"], 1).
wing_test_check("roll B", mixR["B"], -1).
wing_test_check("roll C", mixR["C"], 1).
wing_test_check("roll D", mixR["D"], -1).
wing_test_check("roll A=C", mixR["A"], mixR["C"]).
wing_test_check("roll B=D", mixR["B"], mixR["D"]).
wing_test_check("roll A=-B", mixR["A"], 0 - mixR["B"]).

// --- 三通道全满：A 的原始需求是 3，峰值 3，缩放 1/3 ---
LOCAL mixSat IS ctl_wing_mix(1, 1, 1).
wing_test_check("sat peak", mixSat["peak"], 3).
wing_test_check("sat scale", mixSat["scale"], 1 / 3).
wing_test_check("sat A", mixSat["A"], 1).
wing_test_check("sat B", mixSat["B"], -1 / 3).
wing_test_check("sat C", mixSat["C"], -1 / 3).
wing_test_check("sat D", mixSat["D"], -1 / 3).

// --- 峰值不超过 1 时不缩放 ---
LOCAL mixNoSat IS ctl_wing_mix(0.5, 0.5, 0).
wing_test_check("no-sat scale", mixNoSat["scale"], 1).
wing_test_check("no-sat A", mixNoSat["A"], 1).
wing_test_check("no-sat B", mixNoSat["B"], 0).

// --- 零输入 ---
LOCAL mixZero IS ctl_wing_mix(0, 0, 0).
wing_test_check("zero A", mixZero["A"], 0).
wing_test_check("zero B", mixZero["B"], 0).
wing_test_check("zero C", mixZero["C"], 0).
wing_test_check("zero D", mixZero["D"], 0).

PRINT "checks=" + WING_TEST_CHECKS + "  fails=" + WING_TEST_FAILS.
IF WING_TEST_FAILS = 0 {
    PRINT "RESULT: ALL PASS".
} ELSE {
    PRINT "RESULT: FAIL".
}.
