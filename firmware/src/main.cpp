/**
 * main.cpp  —  Arduino Mega 2560 펌웨어
 *
 * FreeRTOS 멀티태스크 스케줄링:
 *
 *   vSerialTask   (PRIO 3, 선점형 최고우선순위)
 *     - 시리얼 폴링 + 명령 파싱
 *     - 모터/조향 명령 → 뮤텍스 보호 후 즉시 실행
 *
 *   vSteeringTask (PRIO 2, 10 ms 주기)
 *     - SteeringController::update() — 가변저항 폐루프 위치 제어
 *
 *   vSensorTask   (PRIO 1, US_REPORT_MS 주기)
 *     - 초음파 6채널 순차 측정
 *     - "US d0 d1 d2 d3 d4 d5\n" 시리얼 송신
 *
 * 공유 자원 보호:
 *   g_motor_mutex  : 모터·조향 객체 접근 (serialTask ↔ steeringTask)
 *   g_serial_mutex : Serial 출력 (steeringTask ↔ sensorTask)
 */

#include <Arduino.h>
#include <Arduino_FreeRTOS.h>
#include <semphr.h>

#include "../include/config.h"
#include "Motor.h"
#include "UltrasonicSensor.h"
#include "SteeringController.h"
#include "SerialComm.h"

// ── 전역 객체 ────────────────────────────────────────────────────
static Motor motor_left  (L_PWM_PIN, L_IN1_PIN, L_IN2_PIN, MAX_DRIVE_PWM);
static Motor motor_right (R_PWM_PIN, R_IN1_PIN, R_IN2_PIN, MAX_DRIVE_PWM);
static Motor motor_steer (S_PWM_PIN, S_IN1_PIN, S_IN2_PIN, MAX_STEER_PWM);

static SteeringController steering(motor_steer);

static UltrasonicSensor us_sensors[NUM_US] = {
    { US_TRIG[0], US_ECHO[0] },   // front_left
    { US_TRIG[1], US_ECHO[1] },   // front_center
    { US_TRIG[2], US_ECHO[2] },   // front_right
    { US_TRIG[3], US_ECHO[3] },   // rear_left
    { US_TRIG[4], US_ECHO[4] },   // rear_center
    { US_TRIG[5], US_ECHO[5] },   // rear_right
};

// ── 뮤텍스 ───────────────────────────────────────────────────────
static SemaphoreHandle_t g_motor_mutex;
static SemaphoreHandle_t g_serial_mutex;

// ── 시리얼 명령 콜백 ─────────────────────────────────────────────
static void onDrive(int left_pwm, int right_pwm)
{
    if (xSemaphoreTake(g_motor_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        motor_left.drive(left_pwm);
        motor_right.drive(right_pwm);
        xSemaphoreGive(g_motor_mutex);

        if (xSemaphoreTake(g_serial_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            Serial.print(F("OK M "));
            Serial.print(left_pwm);
            Serial.print(F(" "));
            Serial.println(right_pwm);
            xSemaphoreGive(g_serial_mutex);
        }
    }
}

static void onSteer(int target_mrad)
{
    if (xSemaphoreTake(g_motor_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        const bool accepted = steering.setTargetMrad(target_mrad);
        xSemaphoreGive(g_motor_mutex);

        if (xSemaphoreTake(g_serial_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            if (accepted) {
                Serial.print(F("OK STEER "));
                Serial.println(target_mrad);
            } else {
                Serial.println(F("ERR STEER SENSOR"));
            }
            xSemaphoreGive(g_serial_mutex);
        }
    }
}

static void onStop()
{
    if (xSemaphoreTake(g_motor_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        motor_left.stop();
        motor_right.stop();
        steering.stop();
        xSemaphoreGive(g_motor_mutex);

        if (xSemaphoreTake(g_serial_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            Serial.println(F("OK STOP"));
            xSemaphoreGive(g_serial_mutex);
        }
    }
}

static SerialComm serial_comm(Serial, { onDrive, onSteer, onStop });

// ── FreeRTOS 태스크 ───────────────────────────────────────────────

/**
 * vSerialTask — 시리얼 명령 수신 태스크
 *
 * 데이터가 없을 때는 taskYIELD() 로 CPU 를 양보해 다른 태스크 실행.
 * 데이터가 있을 때는 즉시 처리 (최고 우선순위로 선점).
 */
static void vSerialTask(void * /*params*/)
{
    for (;;) {
        if (!serial_comm.poll()) {
            taskYIELD();   // 수신 없으면 CPU 양보
        }
    }
}

/**
 * vSteeringTask — 타이머 조향 감시 태스크 (10 ms 주기)
 *
 * 가변저항 위치를 읽어 목표 조향각으로 폐루프 제어한다.
 */
static void vSteeringTask(void * /*params*/)
{
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));

        if (xSemaphoreTake(g_motor_mutex, pdMS_TO_TICKS(3)) == pdTRUE) {
            steering.update();
            xSemaphoreGive(g_motor_mutex);
        }
    }
}

/**
 * vSensorTask — 초음파 6채널 측정 + ROS2 송신 태스크 (US_REPORT_MS 주기)
 *
 * 센서를 순차 측정 후 "US d0 d1 d2 d3 d4 d5\n" 를 한 번에 송신.
 * pulseIn() 블로킹 중에도 FreeRTOS 선점이 가능하므로
 * 시리얼 태스크가 즉각 응답 가능하다.
 */
static void vSensorTask(void * /*params*/)
{
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(US_REPORT_MS));

        float dist[NUM_US];
        for (uint8_t i = 0; i < NUM_US; ++i) {
            dist[i] = us_sensors[i].measureCm(US_TIMEOUT_US);
            // 센서 간 간섭 방지 최소 대기
            if (i < NUM_US - 1) delayMicroseconds(2000);
        }

        int steer_mrad = 0;
        int steer_adc = 0;
        bool steer_fault = false;
        if (xSemaphoreTake(g_motor_mutex, pdMS_TO_TICKS(3)) == pdTRUE) {
            steer_mrad = steering.measuredMrad();
            steer_adc = steering.rawAdc();
            steer_fault = steering.faulted();
            xSemaphoreGive(g_motor_mutex);
        }

        if (xSemaphoreTake(g_serial_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            Serial.print(F("US"));
            for (uint8_t i = 0; i < NUM_US; ++i) {
                Serial.print(F(" "));
                if (dist[i] < 0.0f) {
                    Serial.print(F("-1"));
                } else {
                    Serial.print(dist[i], 1);   // 소수점 1자리
                }
            }
            Serial.println();
            Serial.print(F("STEER_STATE "));
            Serial.print(steer_mrad);
            Serial.print(F(" "));
            Serial.print(steer_adc);
            Serial.print(F(" "));
            Serial.println(steer_fault ? 1 : 0);
            xSemaphoreGive(g_serial_mutex);
        }
    }
}

// ── setup / loop ─────────────────────────────────────────────────
void setup()
{
    serial_comm.begin();

    motor_left.begin();
    motor_right.begin();
    motor_steer.begin();
    steering.begin();

    for (uint8_t i = 0; i < NUM_US; ++i) {
        us_sensors[i].begin();
    }

    g_motor_mutex  = xSemaphoreCreateMutex();
    g_serial_mutex = xSemaphoreCreateMutex();

    xTaskCreate(vSerialTask,   "Serial",   STACK_SERIAL,   nullptr, PRIO_SERIAL,   nullptr);
    xTaskCreate(vSteeringTask, "Steering", STACK_STEERING, nullptr, PRIO_STEERING, nullptr);
    xTaskCreate(vSensorTask,   "Sensor",   STACK_SENSOR,   nullptr, PRIO_SENSOR,   nullptr);

    Serial.println(F("READY"));

    vTaskStartScheduler();   // 이 라인 이후 loop() 는 실행되지 않음
}

void loop()
{
    // FreeRTOS 스케줄러가 실행 중이므로 도달하지 않음
}
