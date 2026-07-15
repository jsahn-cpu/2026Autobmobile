#pragma once
#include <Arduino.h>
#include "../include/config.h"

/**
 * SerialComm — 시리얼 명령 파서 (heap-safe, String 클래스 미사용).
 *
 * 수신 명령:
 *   M  <left_pwm> <right_pwm>
 *   STEER <target_mrad>
 *   STOP
 *
 * 콜백은 핸들러 구조체로 주입.
 */
struct SerialHandlers
{
    void (*on_drive)(int left_pwm, int right_pwm);
    void (*on_steer)(int target_mrad);
    void (*on_stop)();
};

class SerialComm
{
public:
    SerialComm(HardwareSerial & serial, const SerialHandlers & handlers);

    void begin();

    // 수신 데이터 처리. 데이터가 있었으면 true 반환.
    bool poll();

private:
    HardwareSerial &  serial_;
    SerialHandlers    h_;
    char              buf_[SERIAL_BUFSIZE];
    uint8_t           buf_len_;

    void parseLine();
};
