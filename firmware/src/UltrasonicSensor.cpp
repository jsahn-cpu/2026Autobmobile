#include "UltrasonicSensor.h"

UltrasonicSensor::UltrasonicSensor(uint8_t trig_pin, uint8_t echo_pin)
    : trig_pin_(trig_pin), echo_pin_(echo_pin)
{}

void UltrasonicSensor::begin()
{
    pinMode(trig_pin_, OUTPUT);
    pinMode(echo_pin_, INPUT);
    digitalWrite(trig_pin_, LOW);
}

float UltrasonicSensor::measureCm(uint32_t timeout_us) const
{
    // TRIG 10 μs 펄스
    digitalWrite(trig_pin_, LOW);
    delayMicroseconds(2);
    digitalWrite(trig_pin_, HIGH);
    delayMicroseconds(10);
    digitalWrite(trig_pin_, LOW);

    // ECHO 펄스 폭 측정
    const unsigned long duration = pulseIn(echo_pin_, HIGH, timeout_us);

    if (duration == 0) return OUT_OF_RANGE;

    // cm = 시간(μs) / 58  (왕복 음속 환산)
    return static_cast<float>(duration) / 58.0f;
}
