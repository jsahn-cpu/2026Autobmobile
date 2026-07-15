#include "Motor.h"
#include <stdlib.h>   // abs()

Motor::Motor(uint8_t pwm_pin, uint8_t in1_pin, uint8_t in2_pin, int max_pwm)
    : pwm_pin_(pwm_pin), in1_pin_(in1_pin), in2_pin_(in2_pin), max_pwm_(max_pwm)
{}

void Motor::begin()
{
    pinMode(pwm_pin_, OUTPUT);
    pinMode(in1_pin_, OUTPUT);
    pinMode(in2_pin_, OUTPUT);
    stop();
}

void Motor::drive(int pwm)
{
    pwm = constrain(pwm, -max_pwm_, max_pwm_);

    if (pwm > 0) {
        digitalWrite(in1_pin_, HIGH);
        digitalWrite(in2_pin_, LOW);
        analogWrite(pwm_pin_, pwm);
    } else if (pwm < 0) {
        digitalWrite(in1_pin_, LOW);
        digitalWrite(in2_pin_, HIGH);
        analogWrite(pwm_pin_, -pwm);
    } else {
        stop();
    }
}

void Motor::stop()
{
    digitalWrite(in1_pin_, LOW);
    digitalWrite(in2_pin_, LOW);
    analogWrite(pwm_pin_, 0);
}
