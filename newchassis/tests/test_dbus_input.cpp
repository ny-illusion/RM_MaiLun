/*
 * test_dbus_input.cpp — DBUS 解包 + 遥控输入链 PC 主机自检
 *
 * 被测模块（只读，不修改任何工程文件）：
 *   Core/Src/dbus_unpack.cpp    7 字节帧 → 55 位位流解包 + data[7] 标志反向映射
 *   Core/Src/dbus_provider.cpp  dbus_snapshot_t → robot_input_t 映射
 *
 * 环境约束：-DDBUS_UNPACK_HOST_TEST 隔离 HAL_GetTick 与临界区，
 *           HAL_GetTick 由本文件假时钟桩提供（PC 侧无中断）。
 *
 * 在工程根目录编译运行（需已有 build 目录）：
 *   g++ -std=c++17 -Wall -Wextra -Werror -pedantic -DDBUS_UNPACK_HOST_TEST -ICore/Inc Core/Src/dbus_unpack.cpp Core/Src/dbus_provider.cpp tests/test_dbus_input.cpp -o build/test_dbus_input.exe
 *   ./build/test_dbus_input.exe
 */

#include <cstdint>
#include <cstdio>
#include "dbus_unpack.hpp"
#include "dbus_provider.hpp"

/* ================= 假时钟桩 ================= */
static std::uint32_t s_fake_ms = 1000U;

std::uint32_t HAL_GetTick(void)
{
    return s_fake_ms;
}

/* ================= 断言设施 ================= */
static int s_check_total = 0;
static int s_check_failed = 0;

#define ASSERT_INT(actual, expected, label)                                         \
    do                                                                              \
    {                                                                               \
        long long a_ = static_cast<long long>(actual);                              \
        long long e_ = static_cast<long long>(expected);                            \
        s_check_total++;                                                            \
        if (a_ != e_)                                                               \
        {                                                                           \
            s_check_failed++;                                                       \
            std::printf("  FAIL %-16s line %d: expected %lld, got %lld\n",          \
                        (label), __LINE__, e_, a_);                                 \
        }                                                                           \
        else                                                                        \
        {                                                                           \
            std::printf("  ok   %-16s = %lld\n", (label), e_);                      \
        }                                                                           \
    } while (0)

#define ASSERT_FLOAT(actual, expected, label)                                       \
    do                                                                              \
    {                                                                               \
        float a_ = static_cast<float>(actual);                                      \
        float e_ = static_cast<float>(expected);                                    \
        s_check_total++;                                                            \
        if ((a_ > e_ + 0.001f) || (a_ < e_ - 0.001f))                               \
        {                                                                           \
            s_check_failed++;                                                       \
            std::printf("  FAIL %-16s line %d: expected %.4f, got %.4f\n",          \
                        (label), __LINE__, e_, a_);                                 \
        }                                                                           \
        else                                                                        \
        {                                                                           \
            std::printf("  ok   %-16s ~= %.4f\n", (label), e_);                     \
        }                                                                           \
    } while (0)

/* ================= pack_frame：解包逆操作 =================
 * 5 路通道按 11 位打包为 55 位小端位流（低字节在前），
 * 通道写入槽位与被测模块一致：[0],[2],[3],[4],[5]；data[7] 为标志位。
 * 标志约定（与被测实现一致）：bit0==1 → 不失控（sbus_lost=0），
 * bit1==0 → yaw 可用（yaw_ready=1），均为反向映射。
 */
static void pack_frame(std::uint8_t out[8],
                       std::uint16_t ch0, std::uint16_t ch2, std::uint16_t ch3,
                       std::uint16_t ch4, std::uint16_t ch5, std::uint8_t flags)
{
    std::uint64_t packed = 0U;
    unsigned i;

    packed |= static_cast<std::uint64_t>(ch0 & 0x7FFU);
    packed |= static_cast<std::uint64_t>(ch2 & 0x7FFU) << 11U;
    packed |= static_cast<std::uint64_t>(ch3 & 0x7FFU) << 22U;
    packed |= static_cast<std::uint64_t>(ch4 & 0x7FFU) << 33U;
    packed |= static_cast<std::uint64_t>(ch5 & 0x7FFU) << 44U;

    for (i = 0U; i < 7U; i++)
    {
        out[i] = static_cast<std::uint8_t>((packed >> (8U * i)) & 0xFFU);
    }
    out[7] = flags;
}

/* ================= V 组：位流解包向量 ================= */
static void run_vectors(void)
{
    dbus_snapshot_t snap;

    static const std::uint8_t v1[8] = {0x00U, 0x04U, 0x20U, 0x00U, 0x01U, 0x08U, 0x40U, 0x01U};
    static const std::uint8_t v2[8] = {0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x01U};
    static const std::uint8_t v3[8] = {0x01U, 0x10U, 0xC0U, 0x00U, 0x08U, 0x50U, 0x00U, 0x01U};
    static const std::uint8_t v4[8] = {0x00U, 0x04U, 0x20U, 0x00U, 0x01U, 0x08U, 0x40U, 0x00U};
    static const std::uint8_t v5[8] = {0x00U, 0x04U, 0x20U, 0x00U, 0x01U, 0x08U, 0x40U, 0x03U};
    static const std::uint8_t v6[8] = {0x00U, 0x04U, 0x20U, 0x00U, 0x01U, 0x08U, 0x40U, 0x02U};

    std::printf("[V1] nominal frame: 5ch = 1024, flags = 0x01\n");
    dbus_unpack_rx(v1);
    dbus_unpack_copy(&snap);
    ASSERT_INT(snap.ch_sbus[0], 1024, "V1 ch[0]");
    ASSERT_INT(snap.ch_sbus[2], 1024, "V1 ch[2]");
    ASSERT_INT(snap.ch_sbus[3], 1024, "V1 ch[3]");
    ASSERT_INT(snap.ch_sbus[4], 1024, "V1 ch[4]");
    ASSERT_INT(snap.ch_sbus[5], 1024, "V1 ch[5]");
    ASSERT_INT(snap.valid, 1, "V1 valid");
    ASSERT_INT(snap.sbus_lost, 0, "V1 sbus_lost");
    ASSERT_INT(snap.yaw_ready, 1, "V1 yaw_ready");
    ASSERT_INT(snap.last_ms, 1000, "V1 last_ms");
    ASSERT_INT(snap.frame_count, 1, "V1 frame_count");

    std::printf("[V2] all-zero bitstream, flags = 0x01\n");
    dbus_unpack_rx(v2);
    dbus_unpack_copy(&snap);
    ASSERT_INT(snap.ch_sbus[0], 0, "V2 ch[0]");
    ASSERT_INT(snap.ch_sbus[2], 0, "V2 ch[2]");
    ASSERT_INT(snap.ch_sbus[3], 0, "V2 ch[3]");
    ASSERT_INT(snap.ch_sbus[4], 0, "V2 ch[4]");
    ASSERT_INT(snap.ch_sbus[5], 0, "V2 ch[5]");

    std::printf("[V3] channel values 1..5 into slots 0,2,3,4,5\n");
    dbus_unpack_rx(v3);
    dbus_unpack_copy(&snap);
    ASSERT_INT(snap.ch_sbus[0], 1, "V3 ch[0]");
    ASSERT_INT(snap.ch_sbus[2], 2, "V3 ch[2]");
    ASSERT_INT(snap.ch_sbus[3], 3, "V3 ch[3]");
    ASSERT_INT(snap.ch_sbus[4], 4, "V3 ch[4]");
    ASSERT_INT(snap.ch_sbus[5], 5, "V3 ch[5]");

    std::printf("[V4] flags = 0x00 -> sbus_lost = 1, yaw_ready = 1\n");
    dbus_unpack_rx(v4);
    dbus_unpack_copy(&snap);
    ASSERT_INT(snap.sbus_lost, 1, "V4 sbus_lost");
    ASSERT_INT(snap.yaw_ready, 1, "V4 yaw_ready");

    std::printf("[V5] flags = 0x03 -> sbus_lost = 0, yaw_ready = 0\n");
    dbus_unpack_rx(v5);
    dbus_unpack_copy(&snap);
    ASSERT_INT(snap.sbus_lost, 0, "V5 sbus_lost");
    ASSERT_INT(snap.yaw_ready, 0, "V5 yaw_ready");

    std::printf("[V6] flags = 0x02 -> sbus_lost = 1, yaw_ready = 0 (both flags)\n");
    dbus_unpack_rx(v6);
    dbus_unpack_copy(&snap);
    ASSERT_INT(snap.sbus_lost, 1, "V6 sbus_lost");
    ASSERT_INT(snap.yaw_ready, 0, "V6 yaw_ready");
}

/* ================= P 组：provider 映射 ================= */
static void run_provider(void)
{
    robot_input_t in;
    dbus_snapshot_t snap;
    std::uint8_t frame[8];
    std::uint8_t ret;

    std::printf("[P1] fwd full + SC up (SPIN_ON) + SD on\n");
    pack_frame(frame, 1024U, 1695U, 1024U, 1600U, 1695U, 0x01U);
    dbus_unpack_rx(frame);
    dbus_unpack_copy(&snap);
    ret = dbus_provider_read(&in, snap, s_fake_ms);
    ASSERT_INT(ret, 1, "P1 ret");
    ASSERT_FLOAT(in.move_x, 1.0f, "P1 move_x");
    ASSERT_FLOAT(in.move_y, 0.0f, "P1 move_y");
    ASSERT_FLOAT(in.move_z, 0.0f, "P1 move_z");
    ASSERT_INT(in.spin_mode, SPIN_ON, "P1 spin_mode");
    ASSERT_INT(in.enable, 1, "P1 enable");
    ASSERT_INT(in.use_gimbal, 1, "P1 use_gimbal");
    ASSERT_INT(in.mode, INPUT_DBUS, "P1 mode");
    ASSERT_INT(in.mode_valid, 1, "P1 mode_valid");

    std::printf("[P2] fwd inside deadband (+0.039)\n");
    pack_frame(frame, 1024U, 1050U, 1024U, 1024U, 1024U, 0x01U);
    dbus_unpack_rx(frame);
    dbus_unpack_copy(&snap);
    ret = dbus_provider_read(&in, snap, s_fake_ms);
    ASSERT_INT(ret, 1, "P2 ret");
    ASSERT_FLOAT(in.move_x, 0.0f, "P2 move_x");

    std::printf("[P3] SC down (SPIN_OFF), gimbal kept\n");
    pack_frame(frame, 1024U, 1024U, 1024U, 1000U, 1024U, 0x01U);
    dbus_unpack_rx(frame);
    dbus_unpack_copy(&snap);
    ret = dbus_provider_read(&in, snap, s_fake_ms);
    ASSERT_INT(ret, 1, "P3 ret");
    ASSERT_INT(in.spin_mode, SPIN_OFF, "P3 spin_mode");
    ASSERT_INT(in.use_gimbal, 1, "P3 use_gimbal");

    std::printf("[P4] SC out of range (200) -> gimbal disabled\n");
    pack_frame(frame, 1024U, 1024U, 1024U, 200U, 1024U, 0x01U);
    dbus_unpack_rx(frame);
    dbus_unpack_copy(&snap);
    ret = dbus_provider_read(&in, snap, s_fake_ms);
    ASSERT_INT(ret, 1, "P4 ret");
    ASSERT_INT(in.spin_mode, SPIN_OFF, "P4 spin_mode");
    ASSERT_INT(in.use_gimbal, 0, "P4 use_gimbal");

    std::printf("[P5] link lost (+101ms > 100ms) -> zero output\n");
    pack_frame(frame, 1024U, 1024U, 1024U, 1024U, 1695U, 0x01U);
    dbus_unpack_rx(frame);    /* 收帧时 s_fake_ms == 1000 -> last_ms = 1000 */
    s_fake_ms = 1000U + 101U; /* 快进 101ms，超过 100ms 失联阈值 */
    dbus_unpack_copy(&snap);
    ret = dbus_provider_read(&in, snap, s_fake_ms);
    ASSERT_INT(ret, 0, "P5 ret");
    ASSERT_INT(in.enable, 0, "P5 enable");
    ASSERT_INT(in.mode_valid, 0, "P5 mode_valid");
    ASSERT_FLOAT(in.move_x, 0.0f, "P5 move_x");

    s_fake_ms = 1000U; /* 恢复假时钟 */
}

int main(void)
{
    std::printf("=== dbus unpack bit-packing + provider mapping ===\n");

    run_vectors();
    run_provider();

    std::printf("\nchecks: %d total, %d failed\n", s_check_total, s_check_failed);

    if (s_check_failed == 0)
    {
        std::printf("PASS: dbus unpack bit-packing + provider mapping\n");
        return 0;
    }

    std::printf("FAIL: dbus unpack bit-packing + provider mapping\n");
    return 1;
}
