#pragma once
#include <stdint.h>

// ── 모터 핀 (DRI0042 × 3) ────────────────────────────────────────
//  autovehi 기존 배선 유지
constexpr uint8_t L_PWM_PIN = 4;
constexpr uint8_t L_IN1_PIN = 27;
constexpr uint8_t L_IN2_PIN = 26;

constexpr uint8_t R_PWM_PIN = 3;
constexpr uint8_t R_IN1_PIN = 24;
constexpr uint8_t R_IN2_PIN = 25;

constexpr uint8_t S_PWM_PIN = 2;
constexpr uint8_t S_IN1_PIN = 22;
constexpr uint8_t S_IN2_PIN = 23;

// ── 초음파 핀 (HC-SR04 × 6) ─────────────────────────────────────
//  index: 0=FL  1=FC  2=FR  3=RL  4=RC  5=RR
constexpr uint8_t US_TRIG[6] = { 30, 32, 34, 36, 38, 40 };
constexpr uint8_t US_ECHO[6] = { 31, 33, 35, 37, 39, 41 };

// ── 안전 한계 ────────────────────────────────────────────────────
constexpr int MAX_DRIVE_PWM      = 180;
constexpr int MAX_STEER_PWM      = 140;
constexpr int MAX_STEER_DUR_MS   = 250;
constexpr int STEER_EST_MIN      = -700;   // 소프트웨어 조향 추정 하한
constexpr int STEER_EST_MAX      =  700;   // 소프트웨어 조향 추정 상한

// ── 초음파 ───────────────────────────────────────────────────────
constexpr uint8_t  NUM_US           = 6;
constexpr uint32_t US_TIMEOUT_US    = 10000UL;  // 10 ms ≈ 1.7 m 최대 범위
constexpr uint32_t US_REPORT_MS     = 100UL;    // 10 Hz 주기 송신

// ── 시리얼 ───────────────────────────────────────────────────────
constexpr uint32_t SERIAL_BAUD    = 115200UL;
constexpr uint8_t  SERIAL_BUFSIZE = 80;

// ── FreeRTOS 태스크 설정 ─────────────────────────────────────────
constexpr uint16_t STACK_SERIAL   = 256;   // bytes (AVR)
constexpr uint16_t STACK_STEERING = 192;
constexpr uint16_t STACK_SENSOR   = 320;
constexpr uint8_t  PRIO_SERIAL    = 3;
constexpr uint8_t  PRIO_STEERING  = 2;
constexpr uint8_t  PRIO_SENSOR    = 1;
