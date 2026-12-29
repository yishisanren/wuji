// Real WujiDeep.cpp compiled as its own translation unit for the joint WujiSleep + WujiDeep test.
#include "WujiDeep.cpp"

extern "C" const uint64_t wuji_deep_tag = 0x1234567812345678ull;

extern "C" void joint_deep_allow_all(void) {
    D.passed.timer = 0x1fu;
    D.passed.alarm = 0x1eu;
}
