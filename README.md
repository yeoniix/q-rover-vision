<div align="center">

# 🚙 Q-ROVER Vision

### 비전 인식 기반 다중 MCU 협력 차량 안전 제어 시스템

YOLOX로 사람(인형)을 인식하고 ToF로 거리를 재서, 스스로 **감속하고 정지하는** 4-보드 비상정지 로버

![Arduino UNO Q](https://img.shields.io/badge/Arduino-UNO%20Q%20%2B%20Uno%20%C3%973-00878F?logo=arduino&logoColor=white)
![C++](https://img.shields.io/badge/C%2B%2B-Register%20Level-00599C?logo=cplusplus&logoColor=white)
![Python](https://img.shields.io/badge/Python-On--device%20AI-3776AB?logo=python&logoColor=white)
![YOLOX](https://img.shields.io/badge/YOLOX--Nano-ONNX-FF6F00)
![Protocols](https://img.shields.io/badge/UART%20%C2%B7%20I2C%20%C2%B7%20SPI-4%20boards-6A5ACD)

<img src="docs/images/demo.gif" height="380" alt="GO 버튼을 누르면 출발해 인형 앞에서 스스로 멈추는 로버">
<img src="docs/images/rover-top.jpg" height="380" alt="로버 전체 모습">

<sub>GO 버튼 출발 → 인형 인식 → 200 mm 감속 → 100 mm 정지 → 계기판에 <code>PERSON! STOP</code></sub>

</div>

## 프로젝트 소개

자동차의 **자동 긴급 제동(AEB)** 과 전기차의 **배터리 관리 시스템(BMS)** 원리를 소형 로버로 구현한 임베디드 팀 프로젝트입니다.

카메라는 물체가 *무엇인지* 알지만 *얼마나 먼지* 정확히 모르고, 거리 센서는 그 반대입니다. 그래서 두 정보를 합쳐 **"인형이 보이고 + 가까운"** 경우에만 비상으로 판단합니다.

> 안전을 위해 사람 대신 인형을 사용했고, 전류와 배터리 잔량은 가변저항으로 모사했습니다.

### 주요 기능

| | 기능 | 동작 |
|:-:|---|---|
| 👁️ | **사람 인식·경고** | 인형을 인식하고 거리가 200 mm 이하이면 비상(`P1`)을 MASTER에 보고 |
| 🐢 | **근접 감속** | 물체가 200 mm 이내이거나 과전류이면 속도를 PWM 60 → 35로 제한 |
| 🛑 | **비상 정지** | 비상 상태에서 100 mm 이하가 되면 MASTER를 기다리지 않고 UNO Q가 즉시 정지 |
| 🟢 | **안전한 재출발** | 위험이 사라진 뒤 GO 버튼을 눌러야만 다시 주행 |
| 🔋 | **상태 표시** | 주행 상태, 거리, 잔량, 충전 여부를 LCD와 LED로 표시 |

## 시스템 구조

```mermaid
flowchart LR
    CAM["USB 웹캠"] --> S1
    TOF["VL53L0X ToF"] -->|I2C| S1
    subgraph S1["SLAVE1 · Arduino UNO Q — 눈과 다리"]
        MPU["Linux MPU<br/>YOLOX-Nano · Python"] <-->|Bridge| MCU["STM32U585 MCU<br/>거리·정지·모터"]
    end
    S1 --> MOTOR["DRV8833<br/>TT 모터 ×2"]
    S1 <-->|"UART 57600 bps"| M["MASTER · Uno<br/>두뇌"]
    S2["SLAVE2 · Uno<br/>배터리 센서"] <-->|"I2C 100 kHz"| M
    M -->|"SPI 500 kHz"| S3["SLAVE3 · Uno<br/>계기판"]
    GO(["GO 버튼 · INT1"]) --> M
    S3 --> OUT["LCD 16×2<br/>경고 LED · RGB LED"]
```

| 보드 | 역할 | 통신 | 이 통신을 고른 이유 |
|---|---|:-:|---|
| **MASTER** (Uno) | 상태 종합, 주행 허락(`G`)·감속(`L`) 명령, 잔량 계산 | 전부 | 한 보드가 세 통신을 동시에 관리 |
| **SLAVE1** (UNO Q) | 인형 인식, 거리 측정, 모터 구동, 자체 정지 | UART | 슬레이브가 먼저 보고해야 해서 양방향 비동기 |
| **SLAVE2** (Uno) | 전류·잔량 모사, 충전 버튼 입력 | I2C | 필요할 때 읽으면 되는 요청-응답 구조 |
| **SLAVE3** (Uno) | LCD·LED 계기판 | SPI | 표시 정보를 일방적으로 자주 전송 |

## 비상 정지 로직

```mermaid
stateDiagram-v2
    direction LR
    [*] --> 대기
    대기 --> 정상주행: GO 버튼 (G)
    정상주행 --> 감속: 물체 ≤ 200 mm 또는 과전류 (L)
    감속 --> 정상주행: 물체 > 250 mm, 과전류 해제 (G)
    정상주행 --> 비상접근: 인형 인식 + ≤ 200 mm (P1)
    감속 --> 비상접근: 인형 인식 + ≤ 200 mm (P1)
    비상접근 --> 정지: ≤ 100 mm
    정지 --> 정상주행: > 250 mm (P0) 후 GO 버튼
```

- **정지는 가장 가까운 곳에서:** 센서와 모터를 직접 가진 SLAVE1이 판단하므로 통신이 늦거나 끊겨도 정지가 늦어지지 않습니다.
- **히스테리시스:** 거리는 200 mm에서 진입해 250 mm에서 해제하고, 과전류는 200에서 진입해 188 미만에서 해제합니다. 경계값 근처에서 상태가 흔들리지 않습니다.
- **안전 장치:** 카메라 프로그램의 신호가 1초 넘게 끊기면 정지합니다. ToF 오류는 가까운 물체로 간주합니다.

## 레지스터 수준 구현

Arduino 라이브러리가 대신 해주던 일을 데이터시트를 보고 직접 구현했습니다.

| 보드 | 기능 | 라이브러리 대신 사용한 레지스터 |
|---|---|---|
| MASTER | GPIO | `DDRx` `PORTx` `PINx` |
| | GO 버튼 외부 인터럽트 | `EICRA` `EIMSK` `EIFR` + `ISR(INT1_vect)` |
| | SPI 마스터 | `SPCR` `SPSR` `SPDR` |
| | I2C 마스터 (단계별 3 ms 타임아웃) | `TWBR` `TWSR` `TWCR` `TWDR` |
| SLAVE1 | USART1 송수신 (STM32U585) | `RCC_*` `GPIOB_*` `USART1_*` |
| SLAVE2 | ADC 8회 평균, 버튼 입력 | `ADMUX` `ADCSRA` `DIDR0` `PIND` |
| SLAVE3 | SPI 수신 인터럽트, LCD 제어 | `SPCR` `SPDR` + `ISR(SPI_STC_vect)` |

라이브러리로 만든 이전 버전은 [`legacy/arduino_library`](legacy/arduino_library)에 남겨 두어 비교할 수 있습니다.

## 객체 인식 모델

COCO로 사전 학습된 **YOLOX-Nano**를 직접 촬영한 인형 사진 100장(세션 2개)으로 미세조정했습니다.

`촬영` → `makesense.ai 라벨링` → `Colab 학습` → `ONNX 변환` → `Edge Impulse` → `UNO Q 배포`

| 2000 mm (범위 밖) | 157 mm | 96 mm |
|:-:|:-:|:-:|
| <img src="docs/images/detect-far.jpg" width="260" alt="멀리 있는 인형 인식"> | <img src="docs/images/detect-157mm.jpg" width="260" alt="157 mm 거리의 인형 인식"> | <img src="docs/images/detect-96mm.jpg" width="260" alt="96 mm 거리의 인형 인식"> |
| confidence 0.90 | confidence 0.90 | confidence 0.88 |

같은 장면이 학습과 검증에 섞이지 않도록 **세션 단위로 약 80:20** 분할했습니다. 학습 과정과 지표는 [비전 모델 문서](docs/vision.md)에 있습니다.

## 시연 영상

| 영상 | 확인할 수 있는 동작 |
|---|---|
| [▶ 근접 경고와 자동 정지](https://drive.google.com/file/d/1XgRRIWQsEkijVQkDU_ddb2P3V-GbIWQu/view) | 인형 접근에 따른 경고 → 감속 → 정지 |
| [▶ 과전류 가속 제한](https://drive.google.com/file/d/18OdHVapcN55qnSIz9-x--T9mZNv6v4B0/view) | 과전류 모의 입력, `WARN:OVERCURRENT`와 LED 점멸 |
| [▶ 배터리 잔량과 충전](https://drive.google.com/file/d/16LYwOml_eHr1EYqzv26BLznrr2mkFzSD/view) | 잔량에 따른 LED 색 변화, 충전 동작 |

<div align="center">
<img src="docs/images/lcd-person-stop.jpg" height="230" alt="LCD에 BAT 100% 10cm, PERSON! STOP 표시">
<img src="docs/images/lcd-overcurrent.jpg" height="230" alt="LCD에 BAT 77% FAR, WARN:OVERCURRENT 표시">
</div>

## 폴더 구조

```text
q-rover-vision/
├── firmware/                  # 최종 코드 (레지스터 버전)
│   ├── master/                # MASTER   · Uno
│   ├── slave1_uno_q/          # SLAVE1   · UNO Q (Arduino App Lab 앱)
│   │   ├── python/main.py     #   Linux: 객체 인식, 웹 대시보드
│   │   ├── sketch/sketch.ino  #   MCU: 거리, 정지, 모터, UART
│   │   └── assets/            #   대시보드 화면
│   ├── slave2_battery/        # SLAVE2   · Uno
│   └── slave3_dashboard/      # SLAVE3   · Uno
├── legacy/arduino_library/    # 이전 코드 (라이브러리 버전)
└── docs/
    ├── hardware.md            # 부품, 핀 연결, 회로도
    ├── protocol.md            # UART · I2C · SPI 메시지 규격
    └── vision.md              # 데이터, 학습, 배포
```

## 실행 방법

1. [하드웨어 문서](docs/hardware.md)를 보고 배선합니다. **네 보드의 GND는 반드시 공통으로 연결합니다.**
2. Arduino IDE에서 `master`, `slave2_battery`, `slave3_dashboard`를 각각의 Uno에 업로드합니다.
3. Arduino App Lab에서 `slave1_uno_q`를 UNO Q에 올립니다. `app.yaml`의 모델 ID(`ei-model-...`)는 본인의 Edge Impulse 모델로 바꿔야 합니다.
4. LCD에 `READY: PRESS GO`가 나오면 GO 버튼을 눌러 출발합니다.

UNO Q 없이 나머지 세 보드만 확인하려면 `master.ino`의 `USE_Q`를 `false`로 바꿉니다.

## 한계와 개선 방향

| 한계 | 개선 방향 |
|---|---|
| 인형 한 종류, 100장으로 학습해 새로운 환경에서 성능이 떨어질 수 있음 | 환경과 데이터를 늘리고 사람을 포함한 여러 클래스로 학습 |
| ToF가 인형이 아닌 다른 물체의 거리를 잴 수 있음 | 바운딩 박스의 위치·크기를 거리와 함께 사용 |
| 전류와 잔량이 모의 입력 | INA219 등으로 실제 전류와 전압 측정 |
| MASTER가 주행 중 UART 단절을 감지하지 못함 | 100 ms 주기 보고가 끊기면 단절로 판단해 표시 |
| 속도가 정상·감속·정지 3단계 | 거리와 접근 속도에 비례한 연속 감속 |

---

<div align="center">
<sub>경희대학교 임베디드 프로젝트 1 · 10조 (4인 팀) · 2026</sub>
</div>
