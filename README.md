# 2026 Automobile — ROS2 센서 패키지

Arduino Mega 2560 + RPLiDAR A1 + USB 카메라 2대 기반 자율주행 로봇의  
ROS2 (Humble / Iron) C++ 센서 노드 패키지 및 Arduino FreeRTOS 펌웨어.

---

## 목차

1. [하드웨어 구성](#1-하드웨어-구성)
2. [소프트웨어 아키텍처](#2-소프트웨어-아키텍처)
3. [토픽 전체 목록](#3-토픽-전체-목록)
4. [빌드](#4-빌드)
5. [펌웨어 플래시](#5-펌웨어-플래시)
6. [노드 단독 실행 및 테스트](#6-노드-단독-실행-및-테스트)
7. [전체 실행](#7-전체-실행)
8. [토픽 테스트 명령 모음](#8-토픽-테스트-명령-모음)

---

## 1. 하드웨어 구성

### 1-1. 센서

| 장치 | 수량 | 연결 | 위치 |
|---|---|---|---|
| USB 카메라 | 2 | USB (V4L2) | 전방 / 후방 |
| RPLiDAR A1 | 1 | UART `/dev/ttyUSB0` | 상단 중앙 |
| HC-SR04 초음파 | 6 | Arduino Mega 디지털 핀 | 전방 3 / 후방 3 |

### 1-2. 액추에이터

| 장치 | 드라이버 | Arduino PWM 핀 | 방향 핀 |
|---|---|---|---|
| 좌측 구동 모터 | DRI0042 | `4` | IN1=`27` IN2=`26` |
| 우측 구동 모터 | DRI0042 | `3` | IN1=`24` IN2=`25` |
| 조향 모터 | DRI0042 | `2` | IN1=`22` IN2=`23` |

### 1-3. 초음파 핀 배치 (Arduino Mega)

| 인덱스 | 위치 | TRIG | ECHO |
|---|---|---|---|
| 0 | 전방 좌 (FL) | `30` | `31` |
| 1 | 전방 중 (FC) | `32` | `33` |
| 2 | 전방 우 (FR) | `34` | `35` |
| 3 | 후방 좌 (RL) | `36` | `37` |
| 4 | 후방 중 (RC) | `38` | `39` |
| 5 | 후방 우 (RR) | `40` | `41` |

### 1-4. 포트 기본값

```
RPLiDAR  : /dev/ttyUSB0   115200 baud
Arduino  : /dev/ttyACM0   115200 baud
카메라 전방: index 0
카메라 후방: index 1
```

---

## 2. 소프트웨어 아키텍처

### 2-1. 디렉토리 구조

```
2026Automobile/
├── firmware/                    # Arduino 펌웨어 (PlatformIO)
│   ├── platformio.ini
│   ├── include/config.h         # 핀·상수 정의
│   └── src/
│       ├── main.cpp             # FreeRTOS 태스크 3개
│       ├── Motor.h / .cpp       # DRI0042 드라이버
│       ├── UltrasonicSensor.h/.cpp
│       ├── SteeringController.h/.cpp # 가변저항 폐루프 조향
│       └── SerialComm.h / .cpp  # 명령 파서
│
└── src/automobile_sensors/      # ROS2 C++ 패키지
    ├── CMakeLists.txt
    ├── package.xml
    ├── include/automobile_sensors/
    │   ├── ultrasonic_node_base.hpp
    │   └── motor_node_base.hpp
    ├── launch/sensors.launch.py
    └── src/
        ├── camera_front_node.cpp
        ├── camera_rear_node.cpp
        ├── lidar_node.cpp
        ├── arduino_bridge_node.cpp
        ├── ultrasonic_front_left_node.cpp
        ├── ultrasonic_front_center_node.cpp
        ├── ultrasonic_front_right_node.cpp
        ├── ultrasonic_rear_left_node.cpp
        ├── ultrasonic_rear_center_node.cpp
        ├── ultrasonic_rear_right_node.cpp
        ├── motor_left_node.cpp
        ├── motor_right_node.cpp
        └── motor_steering_node.cpp
```

### 2-2. 데이터 흐름 다이어그램

```
┌─────────────────────────────────────────────────────────────────┐
│  하드웨어                                                         │
│                                                                   │
│  Camera(0) ──USB──▶ camera_front_node ──▶ /camera/front/image_raw│
│  Camera(1) ──USB──▶ camera_rear_node  ──▶ /camera/rear/image_raw │
│                                                                   │
│  RPLiDAR   ──USB──▶ lidar_node        ──▶ /scan                  │
│                                                                   │
│  Arduino ◀──UART──▶ arduino_bridge_node                          │
│    ↑ 초음파 6채널         │                                        │
│    ↓ 모터 3채널           ▼                                        │
│                     /arduino/us_raw (Float32MultiArray)           │
│                          │                                        │
│              ┌───────────┼───────────────┐                        │
│              ▼           ▼               ▼  (6개 초음파 노드)      │
│         us_fl_node  us_fc_node  ...  us_rr_node                  │
│              │           │               │                        │
│              ▼           ▼               ▼                        │
│  /ultrasonic/front_left  /front_center  /rear_right  (Range)     │
│                                                                   │
│  상위제어기                                                         │
│    ▼ /motor/left/target                                           │
│  motor_left_node  ──▶ /motor/left/cmd  ──▶ arduino_bridge        │
│  motor_right_node ──▶ /motor/right/cmd ──▶       │               │
│  motor_steer_node ──▶ /motor/steer/cmd ──▶       │               │
│                                            "M L R\n" → Arduino   │
└─────────────────────────────────────────────────────────────────┘
```

### 2-3. FreeRTOS 태스크 (Arduino 펌웨어)

| 태스크 | 우선순위 | 주기 | 역할 |
|---|---|---|---|
| `vSerialTask` | 3 (최고) | 이벤트구동 | 시리얼 명령 수신·파싱 |
| `vSteeringTask` | 2 | 10 ms | 조향 타이머 만료 감시 |
| `vSensorTask` | 1 | 100 ms | 초음파 측정 + US 라인 송신 |

---

## 3. 토픽 전체 목록

### 3-1. 퍼블리셔 (Publisher)

| 노드 | 토픽 | 메시지 타입 | 주기 | 설명 |
|---|---|---|---|---|
| `camera_front_node` | `/camera/front/image_raw` | `sensor_msgs/Image` | 30 Hz | 전방 카메라 BGR8 |
| `camera_rear_node` | `/camera/rear/image_raw` | `sensor_msgs/Image` | 30 Hz | 후방 카메라 BGR8 |
| `lidar_node` | `/scan` | `sensor_msgs/LaserScan` | 20 Hz | 360° 스캔, 범위 0.08–4.0 m |
| `arduino_bridge_node` | `/arduino/us_raw` | `std_msgs/Float32MultiArray` | 10 Hz | 6원소 cm 배열, 실패 시 -1 |
| `ultrasonic_front_left_node` | `/ultrasonic/front_left` | `sensor_msgs/Range` | 10 Hz | 전방 좌 (index 0) |
| `ultrasonic_front_center_node` | `/ultrasonic/front_center` | `sensor_msgs/Range` | 10 Hz | 전방 중 (index 1) |
| `ultrasonic_front_right_node` | `/ultrasonic/front_right` | `sensor_msgs/Range` | 10 Hz | 전방 우 (index 2) |
| `ultrasonic_rear_left_node` | `/ultrasonic/rear_left` | `sensor_msgs/Range` | 10 Hz | 후방 좌 (index 3) |
| `ultrasonic_rear_center_node` | `/ultrasonic/rear_center` | `sensor_msgs/Range` | 10 Hz | 후방 중 (index 4) |
| `ultrasonic_rear_right_node` | `/ultrasonic/rear_right` | `sensor_msgs/Range` | 10 Hz | 후방 우 (index 5) |
| `motor_left_node` | `/motor/left/cmd` | `std_msgs/Int32` | 이벤트 | 클램핑 후 좌모터 PWM |
| `motor_right_node` | `/motor/right/cmd` | `std_msgs/Int32` | 이벤트 | 클램핑 후 우모터 PWM |
| `motor_steering_node` | `/motor/steer/cmd` | `std_msgs/Int32` | 이벤트 | 클램핑 후 조향 PWM |

### 3-2. 섭스크라이버 (Subscriber)

| 노드 | 구독 토픽 | 메시지 타입 | 설명 |
|---|---|---|---|
| `arduino_bridge_node` | `/motor/left/cmd` | `std_msgs/Int32` | Arduino에 `M L R\n` 전송 |
| `arduino_bridge_node` | `/motor/right/cmd` | `std_msgs/Int32` | Arduino에 `M L R\n` 전송 |
| `arduino_bridge_node` | `/motor/steer/cmd` | `std_msgs/Int32` | Arduino에 목표각(mrad) 전송 |
| `arduino_bridge_node` | `/motor/steer/position_mrad` | `std_msgs/Int32` | 가변저항 기반 실제 조향각 |
| `arduino_bridge_node` | `/motor/steer/raw_adc` | `std_msgs/Int32` | 조향 가변저항 원시 ADC |
| `arduino_bridge_node` | `/motor/steer/fault` | `std_msgs/Bool` | 조향 센서/고착 오류 |
| `arduino_bridge_node` | `/motor/stop` | `std_msgs/Bool` | true → Arduino에 `STOP\n` |
| `ultrasonic_*_node` (×6) | `/arduino/us_raw` | `std_msgs/Float32MultiArray` | 자신의 인덱스 값 추출 |
| `motor_left_node` | `/motor/left/target` | `std_msgs/Int32` | 데드존·클램핑 처리 후 cmd 퍼블리시 |
| `motor_right_node` | `/motor/right/target` | `std_msgs/Int32` | 데드존·클램핑 처리 후 cmd 퍼블리시 |
| `motor_steering_node` | `/motor/steer/target` | `std_msgs/Int32` | 목표각(mrad) 제한 후 cmd 퍼블리시 |

### 3-3. sensor_msgs/Range 필드 정의

```
header.frame_id  : ultrasonic_fl / ultrasonic_fc / ... / ultrasonic_rr
radiation_type   : ULTRASOUND (0)
field_of_view    : 0.2618 rad (≈ 15°)
min_range        : 0.02 m (2 cm)
max_range        : 4.00 m
range            : 측정값 m, 실패 시 +inf
```

### 3-4. sensor_msgs/LaserScan 필드 정의

```
header.frame_id  : laser
angle_min        : -π rad
angle_max        :  π rad
angle_increment  : 2π / 360 rad (1°)
range_min        : 0.08 m
range_max        : 4.00 m
ranges[360]      : 측정값 m, 미측정 시 +inf
```

---

## 4. 빌드

### 4-1. 사전 준비

```bash
# ROS2 Humble 기준
sudo apt install -y \
    ros-humble-cv-bridge \
    ros-humble-sensor-msgs \
    libopencv-dev

# RPLiDAR SDK 빌드
git clone https://github.com/Slamtec/rplidar_sdk ~/rplidar_sdk
cd ~/rplidar_sdk && make
```

### 4-2. ROS2 패키지 빌드

```bash
cd ~/PycharmProjects/2026Automobile

# RPLiDAR SDK 경로 지정 (기본: ~/rplidar_sdk)
colcon build --cmake-args -DRPLIDAR_SDK_PATH=$HOME/rplidar_sdk

source install/setup.bash
```

### 4-3. 빌드 확인

```bash
# 생성된 실행파일 확인
ls install/automobile_sensors/lib/automobile_sensors/

# 예상 출력:
# arduino_bridge_node  camera_front_node   camera_rear_node
# lidar_node           motor_left_node     motor_right_node
# motor_steering_node  ultrasonic_front_left_node  ...
```

---

## 5. 펌웨어 플래시

### 조향 가변저항 캘리브레이션

가변저항 양 끝은 Arduino `5V`와 `GND`, 가운데 단자(wiper)는 기본적으로
`A0`에 연결한다. Arduino와 모터 드라이버는 반드시 GND를 공유해야 한다.

차량을 띄우고 모터 전원을 끈 상태에서 왼쪽 끝·중앙·오른쪽 끝의 ADC 값을
측정한 뒤 `firmware/include/config.h`의 다음 값을 실제 차량에 맞게 수정한다.

```cpp
STEER_ADC_LEFT
STEER_ADC_CENTER
STEER_ADC_RIGHT
STEER_LEFT_MRAD
STEER_RIGHT_MRAD
```

낮은 PWM로 시험했을 때 목표각 오차가 줄지 않고 커지면
`STEER_MOTOR_DIRECTION`을 `1`에서 `-1`로 변경한다. 기본 ADC 값은 예시값이므로
캘리브레이션 전에는 조향을 구동하지 않는다.

```bash
cd ~/PycharmProjects/2026Automobile/firmware

# 의존성 설치 + 컴파일
pio run

# Arduino Mega 업로드
pio run -t upload --upload-port /dev/ttyACM0

# 시리얼 모니터 (펌웨어 동작 확인)
pio device monitor --port /dev/ttyACM0 --baud 115200
```

### 5-1. 펌웨어 정상 동작 확인

업로드 후 시리얼 모니터에서 아래 출력이 나와야 함:

```
READY
US 23.5 18.2 31.0 -1 45.6 28.3
US 23.4 18.1 31.1 -1 45.7 28.2
...
```

명령 직접 테스트:

```
M 100 100       → OK M 100 100     (전진)
M -100 -100     → OK M -100 -100   (후진)
ST 120 150      → OK ST 120 150 EST 120
STOP            → OK STOP
SC              → OK SC 0
```

---

## 6. 노드 단독 실행 및 테스트

각 노드를 개별 실행해 해당 토픽만 검증.

### 6-1. camera_front_node

```bash
# 실행
ros2 run automobile_sensors camera_front_node \
    --ros-args -p camera_index:=0 -p width:=1280 -p height:=720 -p fps:=30

# 토픽 확인
ros2 topic echo /camera/front/image_raw --no-arr     # 헤더만 확인
ros2 topic hz   /camera/front/image_raw              # 주기 확인 (목표 30 Hz)
ros2 topic info /camera/front/image_raw              # 타입 확인

# 이미지 시각화 (rqt 필요)
ros2 run rqt_image_view rqt_image_view /camera/front/image_raw
```

### 6-2. camera_rear_node

```bash
ros2 run automobile_sensors camera_rear_node \
    --ros-args -p camera_index:=1

ros2 topic echo /camera/rear/image_raw --no-arr
ros2 topic hz   /camera/rear/image_raw
```

### 6-3. lidar_node

```bash
ros2 run automobile_sensors lidar_node \
    --ros-args -p port:=/dev/ttyUSB0 -p baudrate:=115200

# 스캔 데이터 확인
ros2 topic echo /scan
ros2 topic hz   /scan                   # 목표 ~10 Hz

# ranges 첫 10개만
ros2 topic echo /scan | grep -A1 ranges | head -20

# RViz 시각화
rviz2 &
# → Add → LaserScan → Topic: /scan, Fixed Frame: laser
```

### 6-4. arduino_bridge_node

```bash
# 실행
ros2 run automobile_sensors arduino_bridge_node \
    --ros-args -p port:=/dev/ttyACM0 -p baudrate:=115200

# us_raw 수신 확인
ros2 topic echo /arduino/us_raw
# 예상 출력:
# data: [23.5, 18.2, 31.0, -1.0, 45.6, 28.3]

ros2 topic hz /arduino/us_raw           # 목표 10 Hz

# 모터 명령 직접 퍼블리시 테스트
ros2 topic pub --once /motor/left/cmd  std_msgs/msg/Int32 '{data: 120}'
ros2 topic pub --once /motor/right/cmd std_msgs/msg/Int32 '{data: 120}'
# → Arduino 에 "M 120 120" 전송됨 (시리얼 모니터 확인)

ros2 topic pub --once /motor/steer/cmd std_msgs/msg/Int32 '{data: 100}'
# → Arduino 에 "ST 100 100" 전송됨

ros2 topic pub --once /motor/stop std_msgs/msg/Bool '{data: true}'
# → Arduino 에 "STOP" 전송됨
```

### 6-5. 초음파 노드 6개

```bash
# arduino_bridge_node 가 먼저 실행되어 있어야 함

ros2 run automobile_sensors ultrasonic_front_left_node &
ros2 run automobile_sensors ultrasonic_front_center_node &
ros2 run automobile_sensors ultrasonic_front_right_node &
ros2 run automobile_sensors ultrasonic_rear_left_node &
ros2 run automobile_sensors ultrasonic_rear_center_node &
ros2 run automobile_sensors ultrasonic_rear_right_node &

# 개별 토픽 확인
ros2 topic echo /ultrasonic/front_left
# 예상 출력:
# header:
#   frame_id: ultrasonic_fl
# radiation_type: 0
# field_of_view: 0.2618
# min_range: 0.02
# max_range: 4.0
# range: 0.235    ← 23.5 cm → 0.235 m

ros2 topic echo /ultrasonic/front_center
ros2 topic echo /ultrasonic/rear_right

# 모든 초음파 주기 확인
ros2 topic hz /ultrasonic/front_left    # 목표 10 Hz

# 브릿지 없이 테스트 (더미 데이터 수동 퍼블리시)
ros2 topic pub --rate 10 /arduino/us_raw \
    std_msgs/msg/Float32MultiArray \
    '{data: [25.0, 30.0, 20.0, 50.0, 45.0, 35.0]}'

# → 각 초음파 노드가 즉시 Range 메시지 발행하는지 확인
ros2 topic echo /ultrasonic/front_left
```

### 6-6. 모터 노드 3개

```bash
ros2 run automobile_sensors motor_left_node &
ros2 run automobile_sensors motor_right_node &
ros2 run automobile_sensors motor_steering_node \
    --ros-args -p max_angle_mrad:=450 &

# ── 좌측 모터 테스트 ──────────────────────────────────────────
# target → (클램핑·데드존) → cmd → arduino_bridge

# 정방향 120 PWM
ros2 topic pub --once /motor/left/target std_msgs/msg/Int32 '{data: 120}'
# /motor/left/cmd 에 120 퍼블리시되는지 확인
ros2 topic echo /motor/left/cmd --once

# 데드존 테스트 (|pwm| < 15 → 0 출력)
ros2 topic pub --once /motor/left/target std_msgs/msg/Int32 '{data: 10}'
ros2 topic echo /motor/left/cmd --once   # 0 이어야 함

# 클램핑 테스트 (255 초과 → 255)
ros2 topic pub --once /motor/left/target std_msgs/msg/Int32 '{data: 300}'
ros2 topic echo /motor/left/cmd --once   # 255 이어야 함

# ── 우측 모터 테스트 ──────────────────────────────────────────
ros2 topic pub --once /motor/right/target std_msgs/msg/Int32 '{data: -120}'
ros2 topic echo /motor/right/cmd --once

# ── 조향 모터 테스트 ──────────────────────────────────────────
# 오른쪽 0.2 rad 목표
ros2 topic pub --once /motor/steer/target std_msgs/msg/Int32 '{data: 200}'
ros2 topic echo /motor/steer/cmd --once  # 180 이어야 함

ros2 topic pub --once /motor/steer/target std_msgs/msg/Int32 '{data: -90}'
ros2 topic echo /motor/steer/cmd --once  # -90
```

---

## 7. 전체 실행

```bash
source ~/PycharmProjects/2026Automobile/install/setup.bash

# 기본 설정으로 전체 실행
ros2 launch automobile_sensors sensors.launch.py

# 포트·인덱스 변경 시
ros2 launch automobile_sensors sensors.launch.py \
    front_cam:=0 \
    rear_cam:=2 \
    lidar_port:=/dev/ttyUSB1 \
    arduino_port:=/dev/ttyACM1
```

### 7-1. 실행 중 노드 확인

```bash
ros2 node list
# 예상 출력:
# /arduino_bridge_node
# /camera_front_node
# /camera_rear_node
# /lidar_node
# /motor_left_node
# /motor_right_node
# /motor_steering_node
# /ultrasonic_front_center_node
# /ultrasonic_front_left_node
# /ultrasonic_front_right_node
# /ultrasonic_rear_center_node
# /ultrasonic_rear_left_node
# /ultrasonic_rear_right_node
```

---

## 8. 토픽 테스트 명령 모음

### 8-1. 전체 토픽 목록 확인

```bash
ros2 topic list
```

예상 출력:

```
/arduino/us_raw
/camera/front/image_raw
/camera/rear/image_raw
/motor/left/cmd
/motor/left/target
/motor/right/cmd
/motor/right/target
/motor/steer/cmd
/motor/steer/target
/motor/stop
/scan
/ultrasonic/front_center
/ultrasonic/front_left
/ultrasonic/front_right
/ultrasonic/rear_center
/ultrasonic/rear_left
/ultrasonic/rear_right
```

### 8-2. 전체 주기(Hz) 한번에 확인

```bash
# 터미널 여러 개 또는 &로 백그라운드 실행
for topic in \
    /camera/front/image_raw \
    /camera/rear/image_raw \
    /scan \
    /arduino/us_raw \
    /ultrasonic/front_left \
    /ultrasonic/front_center \
    /ultrasonic/front_right \
    /ultrasonic/rear_left \
    /ultrasonic/rear_center \
    /ultrasonic/rear_right
do
    echo "=== $topic ===" && ros2 topic hz $topic --window 5 &
done
wait
```

### 8-3. 카메라 테스트

```bash
# 해상도·인코딩 확인
ros2 topic echo /camera/front/image_raw --field header
ros2 topic echo /camera/front/image_raw --field encoding

# 프레임 수 집계 (5초)
ros2 topic hz /camera/front/image_raw --window 150

# 두 카메라 동시 주기 비교
ros2 topic hz /camera/front/image_raw &
ros2 topic hz /camera/rear/image_raw &
```

### 8-4. LiDAR 테스트

```bash
# 전방 ±25° 범위 최솟값 확인 (jq 필요)
ros2 topic echo /scan --once | python3 -c "
import sys, json, math
data = sys.stdin.read()
# ranges[155..205] = -25°~+25° (index = (angle + pi) / (2pi/360))
"

# 거리 데이터 범위 통계
ros2 topic echo /scan --once --field ranges | head -5
```

### 8-5. 초음파 통합 테스트 (브릿지 없이)

```bash
# 더미 브릿지: 임의 거리를 10 Hz 로 퍼블리시
ros2 topic pub --rate 10 /arduino/us_raw \
    std_msgs/msg/Float32MultiArray \
    '{layout: {dim: [], data_offset: 0}, data: [15.0, 22.0, 18.5, 60.0, 55.0, -1.0]}'

# 다른 터미널에서 각 초음파 확인
ros2 topic echo /ultrasonic/front_left   --field range   # → 0.150 m
ros2 topic echo /ultrasonic/front_center --field range   # → 0.220 m
ros2 topic echo /ultrasonic/front_right  --field range   # → 0.185 m
ros2 topic echo /ultrasonic/rear_left    --field range   # → 0.600 m
ros2 topic echo /ultrasonic/rear_center  --field range   # → 0.550 m
ros2 topic echo /ultrasonic/rear_right   --field range   # → inf  (실패값 -1 → +inf)
```

### 8-6. 모터 통합 테스트 (Arduino 연결 상태)

```bash
# arduino_bridge_node + motor_*_node 모두 실행 상태에서

# 전진 (좌우 동일 PWM)
ros2 topic pub --once /motor/left/target  std_msgs/msg/Int32 '{data: 130}'
ros2 topic pub --once /motor/right/target std_msgs/msg/Int32 '{data: 130}'

# 후진
ros2 topic pub --once /motor/left/target  std_msgs/msg/Int32 '{data: -130}'
ros2 topic pub --once /motor/right/target std_msgs/msg/Int32 '{data: -130}'

# 좌회전 (좌 느리게)
ros2 topic pub --once /motor/left/target  std_msgs/msg/Int32 '{data: 60}'
ros2 topic pub --once /motor/right/target std_msgs/msg/Int32 '{data: 130}'

# 조향 우측
ros2 topic pub --once /motor/steer/target std_msgs/msg/Int32 '{data: 120}'

# 조향 좌측
ros2 topic pub --once /motor/steer/target std_msgs/msg/Int32 '{data: -120}'

# 긴급 정지 (bridge 직접)
ros2 topic pub --once /motor/stop std_msgs/msg/Bool '{data: true}'
```

### 8-7. 토픽 그래프 시각화

```bash
# rqt_graph 로 퍼블리셔/섭스크라이버 연결 확인
ros2 run rqt_graph rqt_graph
```

### 8-8. 노드 정보 상세 확인

```bash
# 특정 노드의 퍼블리셔·섭스크라이버 전체 출력
ros2 node info /arduino_bridge_node
ros2 node info /ultrasonic_front_left_node
ros2 node info /motor_left_node
```

### 8-9. 파라미터 확인·변경 (실행 중)

```bash
# 파라미터 목록
ros2 param list /camera_front_node
ros2 param list /motor_steering_node

# 파라미터 값 확인
ros2 param get /camera_front_node fps
ros2 param get /motor_steering_node dead_zone

# 실행 중 파라미터 변경 (일부 노드만 지원)
ros2 param set /motor_steering_node dead_zone 20
```

---

## Arduino ↔ ROS2 시리얼 프로토콜

### Arduino 수신 (ROS2 → Arduino)

| 명령 | 형식 | 설명 |
|---|---|---|
| 구동 | `M <left_pwm> <right_pwm>\n` | PWM -180 ~ 180 |
| 조향 | `STEER <target_mrad>\n` | 가변저항 폐루프 목표각, -450~450 mrad |
| 정지 | `STOP\n` | 전체 모터 정지 |

### Arduino 송신 (Arduino → ROS2)

| 형식 | 설명 |
|---|---|
| `READY\n` | 부팅 완료 |
| `US d0 d1 d2 d3 d4 d5\n` | 초음파 6채널 (cm, 실패 시 -1) |
| `OK M <l> <r>\n` | 구동 명령 확인 |
| `OK STEER <target_mrad>\n` | 조향 목표각 명령 확인 |
| `STEER_STATE <mrad> <adc> <fault>\n` | 실제 조향각·ADC·오류 상태 |
| `OK STOP\n` | 정지 확인 |
| `OK SC 0\n` | 조향 리셋 확인 |
| `ERR ...\n` | 오류 메시지 |
