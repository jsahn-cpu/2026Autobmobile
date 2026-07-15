#include "SerialComm.h"
#include <string.h>
#include <stdlib.h>

SerialComm::SerialComm(HardwareSerial & serial, const SerialHandlers & handlers)
    : serial_(serial), h_(handlers), buf_len_(0)
{
    buf_[0] = '\0';
}

void SerialComm::begin()
{
    serial_.begin(SERIAL_BAUD);
}

bool SerialComm::poll()
{
    if (!serial_.available()) return false;

    while (serial_.available()) {
        const char c = static_cast<char>(serial_.read());

        if (c == '\n' || c == '\r') {
            if (buf_len_ > 0) {
                buf_[buf_len_] = '\0';
                parseLine();
                buf_len_ = 0;
            }
        } else {
            if (buf_len_ < SERIAL_BUFSIZE - 1) {
                buf_[buf_len_++] = c;
            }
            // 오버플로 시 버퍼 리셋
            else {
                buf_len_ = 0;
                serial_.println(F("ERR BUF OVERFLOW"));
            }
        }
    }
    return true;
}

void SerialComm::parseLine()
{
    // 앞뒤 공백 무시 (buf_ 는 null-terminated)
    char * line = buf_;
    while (*line == ' ') ++line;

    // STOP
    if (strcmp(line, "STOP") == 0) {
        if (h_.on_stop) h_.on_stop();
        return;
    }

    // SC
    if (strcmp(line, "SC") == 0) {
        if (h_.on_steer_center) h_.on_steer_center();
        return;
    }

    // M <left> <right>
    if (line[0] == 'M' && line[1] == ' ') {
        int left = 0, right = 0;
        if (sscanf(line + 2, "%d %d", &left, &right) == 2) {
            if (h_.on_drive) h_.on_drive(left, right);
        } else {
            serial_.println(F("ERR M FORMAT"));
        }
        return;
    }

    // ST <pwm> <duration_ms>
    if (line[0] == 'S' && line[1] == 'T' && line[2] == ' ') {
        int pwm = 0, dur = 0;
        if (sscanf(line + 3, "%d %d", &pwm, &dur) == 2) {
            if (h_.on_steer) h_.on_steer(pwm, dur);
        } else {
            serial_.println(F("ERR ST FORMAT"));
        }
        return;
    }

    serial_.print(F("ERR UNKNOWN "));
    serial_.println(line);
}
