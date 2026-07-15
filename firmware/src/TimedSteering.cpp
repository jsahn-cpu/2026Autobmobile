#include "TimedSteering.h"
#include "../include/config.h"

TimedSteering::TimedSteering(Motor & motor) : motor_(motor) {}

bool TimedSteering::start(int pwm, int duration_ms)
{
    pwm         = constrain(pwm,         -MAX_STEER_PWM,    MAX_STEER_PWM);
    duration_ms = constrain(duration_ms, 0,                 MAX_STEER_DUR_MS);

    if (pwm == 0 || duration_ms == 0) {
        stop();
        Serial.println(F("OK ST 0 0"));
        return true;
    }

    const int direction     = (pwm > 0) ? 1 : -1;
    const int estimate_next = estimate_ + direction * duration_ms;

    if (estimate_next > STEER_EST_MAX) {
        Serial.println(F("ERR STEER RIGHT LIMIT"));
        stop();
        return false;
    }
    if (estimate_next < STEER_EST_MIN) {
        Serial.println(F("ERR STEER LEFT LIMIT"));
        stop();
        return false;
    }

    estimate_     = estimate_next;
    stop_time_ms_ = millis() + static_cast<unsigned long>(duration_ms);
    active_       = true;

    motor_.drive(pwm);

    Serial.print(F("OK ST "));
    Serial.print(pwm);
    Serial.print(F(" "));
    Serial.print(duration_ms);
    Serial.print(F(" EST "));
    Serial.println(estimate_);
    return true;
}

void TimedSteering::stop()
{
    motor_.stop();
    active_ = false;
}

void TimedSteering::update()
{
    if (!active_) return;

    // millis() 오버플로 대응: (long) 캐스팅 후 비교
    if (static_cast<long>(millis() - stop_time_ms_) >= 0L) {
        stop();
        Serial.print(F("OK STEER DONE EST "));
        Serial.println(estimate_);
    }
}

void TimedSteering::resetEstimate()
{
    estimate_ = 0;
    stop();
    Serial.println(F("OK SC 0"));
}
