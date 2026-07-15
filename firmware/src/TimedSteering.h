#pragma once
#include <Arduino.h>
#include "Motor.h"

/**
 * TimedSteering — 소프트웨어 조향 각도 추정기 포함 타이머 조향 제어.
 *
 * start(pwm, duration_ms):
 *   소프트웨어 추정값(estimate_)을 증분해 한계 도달 시 거부.
 *   duration_ms 후 자동으로 모터 정지.
 *
 * update():
 *   FreeRTOS steeringTask 에서 주기적으로 호출.
 *   타이머 만료 시 모터 정지 + Serial 통보.
 *
 * resetEstimate():
 *   SC 명령 처리.
 */
class TimedSteering
{
public:
    explicit TimedSteering(Motor & motor);

    // 반환 false = 한계 초과로 거부됨
    bool start(int pwm, int duration_ms);

    void stop();
    void update();
    void resetEstimate();

    bool active()   const { return active_; }
    int  estimate() const { return estimate_; }

private:
    Motor &       motor_;
    bool          active_       = false;
    unsigned long stop_time_ms_ = 0;
    int           estimate_     = 0;
};
