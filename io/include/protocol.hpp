#pragma once
#include <cstdint>

#pragma pack(push, 1)

// 下行：视觉 -> 主控（24 字节）
struct VisionToGimbalPacket {
    uint8_t  sof = 0xA5;
    uint16_t data_length = 17;
    uint8_t  seq = 0;
    uint8_t  crc8 = 0;

    uint8_t  mode = 0;
    uint8_t  target_valid = 0;
    uint8_t  armor_number = 255;
    uint8_t  armor_size = 0;
    float    target_yaw = 0.f;
    float    target_pitch = 0.f;
    float    target_distance = 0.f;
    uint8_t  fire_advice = 0;

    uint16_t crc16 = 0;
};

// 上行：主控 -> 视觉（32 字节）
struct GimbalToVisionPacket {
    uint8_t  sof = 0xA5;
    uint16_t data_length = 25;
    uint8_t  seq = 0;
    uint8_t  crc8 = 0;

    float    q_w = 1.f, q_x = 0.f, q_y = 0.f, q_z = 0.f;
    float    bullet_speed = 0.f;
    uint8_t  gimbal_mode = 0;
    uint32_t mcu_timestamp_ms = 0;

    uint16_t crc16 = 0;
};

#pragma pack(pop)

static_assert(sizeof(VisionToGimbalPacket) == 24, "downlink must be 24 bytes");
static_assert(sizeof(GimbalToVisionPacket) == 32, "uplink must be 32 bytes");