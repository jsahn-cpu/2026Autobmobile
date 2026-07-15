#pragma once
#include <Arduino.h>

/**
 * Motor — DRI0042 H-브릿지 단일 채널 드라이버.
 *
 * drive(pwm):
 *   pwm > 0  → 정방향
 *   pwm < 0  → 역방향
 *   pwm = 0  → 제동(both LOW)
 */
class Motor
{
public:
    Motor(uint8_t pwm_pin, uint8_t in1_pin, uint8_t in2_pin, int max_pwm);

    void begin();
    void drive(int pwm);
    void stop();

private:
    const uint8_t pwm_pin_;
    const uint8_t in1_pin_;
    const uint8_t in2_pin_;
    const int     max_pwm_;
};
