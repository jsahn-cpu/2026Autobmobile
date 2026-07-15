#pragma once
#include <Arduino.h>
#include "Motor.h"

/** 가변저항 피드백 기반 조향 위치 제어기. 각도 단위는 milliradian. */
class SteeringController
{
public:
    explicit SteeringController(Motor & motor);

    void begin();
    bool setTargetMrad(int target_mrad);
    void update();
    void stop();

    int targetMrad() const { return target_mrad_; }
    int measuredMrad() const { return measured_mrad_; }
    int rawAdc() const { return filtered_adc_; }
    bool faulted() const { return faulted_; }
    bool active() const { return active_; }

private:
    Motor & motor_;
    int target_mrad_ = 0;
    int measured_mrad_ = 0;
    int filtered_adc_ = 0;
    int stall_reference_adc_ = 0;
    unsigned long last_command_ms_ = 0;
    unsigned long stall_reference_ms_ = 0;
    bool active_ = false;
    bool faulted_ = false;

    int adcToMrad(int adc) const;
    bool adcValid(int adc) const;
};
