#pragma once
#include <Arduino.h>

/**
 * UltrasonicSensor — HC-SR04 단일 채널.
 *
 * measureCm():
 *   반환값 > 0   : 거리(cm)
 *   반환값 == -1 : 범위 초과 또는 측정 실패
 *
 * 측정 원리:
 *   10 μs TRIG 펄스 → ECHO 상승 대기 → pulseIn() → 거리 = 시간 / 58
 */
class UltrasonicSensor
{
public:
    static constexpr float OUT_OF_RANGE = -1.0f;

    UltrasonicSensor(uint8_t trig_pin, uint8_t echo_pin);

    void  begin();
    float measureCm(uint32_t timeout_us) const;

private:
    const uint8_t trig_pin_;
    const uint8_t echo_pin_;
};
