// 工程根目录，使用主机编译器，测试参数不用于实车。
// g++ -std=c++17 -Wall -Wextra -Werror -ICore/Inc Core/Src/chassis_mix.cpp tests/test_chassis_mix.cpp -o build/test_chassis_mix.exe
// ./build/test_chassis_mix.exe
#include "chassis_mix.hpp"
#include <cmath>
#include <cstdio>
#include <limits>

namespace
{
using chassis::MecanumConfig;
using chassis::MecanumMixer;
using chassis::MotorTargets;

constexpr MecanumConfig kTestConfig{0.05f, 0.12f, 0.18f, 10.0f, 8000.0f};
constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kHuge = std::numeric_limits<float>::max();
int total = 0;
int failures = 0;

void check(const char* name, const MotorTargets& actual, const MotorTargets& expected)
{
    ++total;
    bool ok = actual.enabled == expected.enabled;
    for (std::size_t i = 0; i < actual.rpm.size(); ++i)
    {
        const float rpm = actual.rpm[i];
        const float tolerance = expected.rpm[i] == 0.0f ? 0.0f : 0.02f;
        ok = ok && std::isfinite(rpm) && std::fabs(rpm) <= kTestConfig.max_motor_rpm &&
             std::fabs(rpm - expected.rpm[i]) <= tolerance;
    }
    if (!ok)
    {
        ++failures;
        std::printf("FAIL %s: enabled=%d rpm=[%g, %g, %g, %g]\n", name, actual.enabled,
                    actual.rpm[0], actual.rpm[1], actual.rpm[2], actual.rpm[3]);
    }
}
} // namespace

int main()
{
    const MecanumMixer mixer{kTestConfig};
    const chassis_command_t forward{1, 0, 0, CHASSIS_NO_GIMBAL};
    // r=5 cm，减速比 10，1 m/s 对应 6000/π 转子 rpm。
    constexpr float k = 1909.8593f;
    check("forward", mixer.mix(forward), {{k, -k, -k, k}, true});
    check("left", mixer.mix({0, 1, 0, CHASSIS_FOLLOW_GIMBAL}), {{-k, -k, k, k}, true});
    check("diagonal", mixer.mix({1, 1, 0, CHASSIS_NO_GIMBAL}), {{0, -2*k, 0, 2*k}, true});
    constexpr float turn = 572.9578f; // 力臂 0.30 m，角速度 1 rad/s。
    check("ccw", mixer.mix({0, 0, 1, CHASSIS_SPIN}), {{-turn, -turn, -turn, -turn}, true});
    check("cw", mixer.mix({0, 0, -1, CHASSIS_SPIN}), {{turn, turn, turn, turn}, true});

    // 复用旧 C 工程的混合向量 (8000, 8000, 3000) rpm，换算成 m/s、rad/s 输入。
    constexpr float scale = 8000.0f / 19000.0f;
    check("uniform scaling", mixer.mix({4.1887902f, 4.1887902f, 5.2359878f, CHASSIS_SPIN}),
          {{-3000*scale, -8000, -3000*scale, 13000*scale}, true});
    check("enabled stop", mixer.mix({0, 0, 0, CHASSIS_NO_GIMBAL}), {{}, true});
    check("disabled", mixer.mix({1, 2, 3, CHASSIS_NULL}), {});
    check("invalid vx", mixer.mix({kNaN, 0, 0, CHASSIS_NO_GIMBAL}), {});
    check("invalid vy", mixer.mix({0, kInf, 0, CHASSIS_NO_GIMBAL}), {});
    check("invalid wz", mixer.mix({0, 0, -kInf, CHASSIS_SPIN}), {});
    check("rpm overflow", mixer.mix({kHuge, 0, 0, CHASSIS_NO_GIMBAL}), {});

    auto invalid = [&](const char* name, const MecanumConfig& config) {
        check(name, MecanumMixer{config}.mix(forward), {});
    };
    invalid("unconfigured", {});
    invalid("zero radius", {0, 0.12f, 0.18f, 10, 8000});
    invalid("negative wheelbase", {0.05f, -0.12f, 0.18f, 10, 8000});
    invalid("invalid track", {0.05f, 0.12f, kNaN, 10, 8000});
    invalid("negative ratio", {0.05f, 0.12f, 0.18f, -10, 8000});
    invalid("zero limit", {0.05f, 0.12f, 0.18f, 10, 0});
    invalid("infinite limit", {0.05f, 0.12f, 0.18f, 10, kInf});
    invalid("arm overflow", {0.05f, kHuge, kHuge, 10, 8000});
    invalid("factor overflow", {0.05f, 0.12f, 0.18f, kHuge, 8000});

    std::printf("Mecanum mixer: %d passed, %d failed\n", total - failures, failures);
    return failures == 0 ? 0 : 1;
}
