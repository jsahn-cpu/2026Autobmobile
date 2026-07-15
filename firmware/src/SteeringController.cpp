#include "SteeringController.h"
#include "../include/config.h"
#include <stdlib.h>

SteeringController::SteeringController(Motor & motor) : motor_(motor) {}

void SteeringController::begin()
{
    pinMode(STEER_POT_PIN, INPUT);
    filtered_adc_ = analogRead(STEER_POT_PIN);
    measured_mrad_ = adcToMrad(filtered_adc_);
    target_mrad_ = measured_mrad_;  // 부팅 때 갑자기 중앙으로 움직이지 않는다.
    stall_reference_adc_ = filtered_adc_;
    last_command_ms_ = millis();
    stall_reference_ms_ = millis();
    faulted_ = !adcValid(filtered_adc_);
    motor_.stop();
}

bool SteeringController::setTargetMrad(int target_mrad)
{
    if (faulted_) return false;
    target_mrad_ = constrain(target_mrad, STEER_LEFT_MRAD, STEER_RIGHT_MRAD);
    last_command_ms_ = millis();
    stall_reference_ms_ = millis();
    stall_reference_adc_ = filtered_adc_;
    active_ = true;
    return true;
}

void SteeringController::update()
{
    const int raw = analogRead(STEER_POT_PIN);
    filtered_adc_ = (filtered_adc_ * 7 + raw) / 8;

    if (!adcValid(raw) || !adcValid(filtered_adc_)) {
        faulted_ = true;
        stop();
        return;
    }

    measured_mrad_ = adcToMrad(filtered_adc_);
    if (!active_) return;

    const unsigned long now = millis();
    if (now - last_command_ms_ > STEER_CMD_TIMEOUT_MS) {
        stop();
        return;
    }

    const int error = target_mrad_ - measured_mrad_;
    if (abs(error) <= STEER_DEADBAND_MRAD) {
        stop();
        return;
    }

    if (abs(filtered_adc_ - stall_reference_adc_) >= STEER_STALL_ADC_DELTA) {
        stall_reference_adc_ = filtered_adc_;
        stall_reference_ms_ = now;
    } else if (now - stall_reference_ms_ > STEER_STALL_MS) {
        faulted_ = true;
        stop();
        return;
    }

    int pwm = error * STEER_KP_NUM / STEER_KP_DEN;
    pwm = constrain(pwm, -MAX_STEER_PWM, MAX_STEER_PWM);
    if (pwm > 0 && pwm < STEER_MIN_PWM) pwm = STEER_MIN_PWM;
    if (pwm < 0 && pwm > -STEER_MIN_PWM) pwm = -STEER_MIN_PWM;
    motor_.drive(pwm * STEER_MOTOR_DIRECTION);
}

void SteeringController::stop()
{
    motor_.stop();
    active_ = false;
}

int SteeringController::adcToMrad(int adc) const
{
    if (adc <= STEER_ADC_CENTER) {
        const long numerator = static_cast<long>(STEER_ADC_CENTER - adc) * -STEER_LEFT_MRAD;
        return -static_cast<int>(numerator / (STEER_ADC_CENTER - STEER_ADC_LEFT));
    }
    const long numerator = static_cast<long>(adc - STEER_ADC_CENTER) * STEER_RIGHT_MRAD;
    return static_cast<int>(numerator / (STEER_ADC_RIGHT - STEER_ADC_CENTER));
}

bool SteeringController::adcValid(int adc) const
{
    return adc >= STEER_ADC_LEFT - STEER_ADC_MARGIN &&
           adc <= STEER_ADC_RIGHT + STEER_ADC_MARGIN;
}
