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

## 목차

1. [프로젝트 소개](#프로젝트-소개)
2. [시스템 구조](#시스템-구조)
3. [부품과 로버 구성](#부품과-로버-구성)
4. [비상 정지 로직](#비상-정지-로직)
5. [동작 흐름](#동작-흐름)
6. [보드 간 통신](#보드-간-통신)
7. [보드별 구현](#보드별-구현)
8. [레지스터 수준 구현](#레지스터-수준-구현)
9. [객체 인식 모델](#객체-인식-모델)
10. [시연 영상](#시연-영상)
11. [폴더 구조](#폴더-구조)
12. [실행 방법](#실행-방법)
13. [한계와 개선 방향](#한계와-개선-방향)

## 프로젝트 소개

자동차의 **자동 긴급 제동(AEB)** 과 전기차의 **배터리 관리 시스템(BMS)** 원리를 소형 로버로 구현한 임베디드 팀 프로젝트입니다.

카메라는 물체가 *무엇인지* 알지만 *얼마나 먼지* 정확히 모르고, 거리 센서는 그 반대입니다. 그래서 두 정보를 합쳐 **"인형이 보이고 + 가까운"** 경우에만 비상으로 판단합니다.

로버는 실제 차량의 AEB처럼 위험 정도에 따라 단계적으로 반응합니다.

| 단계 | 조건 | 반응 |
|:-:|---|---|
| 주행 | 가까운 물체 없음 | 정상 속도 |
| 감속 | 물체 200 mm 이내 | 속도를 줄여 접근 |
| 정지 | 인형 인식 상태에서 100 mm 이내 | 즉시 정지 |
| 재출발 | 250 mm 밖으로 멀어진 뒤 GO 버튼 | 정상 속도 |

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

## 부품과 로버 구성

| 구분 | 부품 |
|---|---|
| 보드 | Arduino UNO Q ×1, Arduino Uno ×3 |
| 센서 | USB 웹캠(Logitech C270), VL53L0X ToF 거리 센서, 가변저항 ×2 |
| 구동 | TT 모터 ×2, DRV8833 모터 드라이버, AA 건전지 4개(모터 전용 6 V) |
| 표시 | 16×2 I2C LCD, 빨간색 경고 LED, RGB LED |
| 입력 | GO 버튼, 충전 버튼 |
| 소프트웨어 | Arduino App Lab, Edge Impulse, Google Colab, Python, Arduino C++ |

로버는 역할에 따라 3층으로 나눠 만들었습니다.

| 층 | 배치한 부품 | 역할 |
|---|---|---|
| 3층 | MASTER, SLAVE2, SLAVE3, LCD, LED, 배터리 | 판단과 상태 표시 |
| 2층 | UNO Q, 웹캠, ToF 센서, USB 허브, 보조배터리, 모터용 건전지 | 인식과 전원 공급 |
| 1층 | TT 모터, 모터 드라이버, 바퀴 | 구동 |

<img src="docs/images/circuit-full.png" width="720" alt="전체 회로도">

I2C 버스는 세 개로 분리했습니다. MASTER–SLAVE2, SLAVE1–ToF 센서, SLAVE3–LCD가 각각 다른 버스를 쓰므로 서로 간섭하지 않습니다. 핀 번호와 보드별 회로도는 [하드웨어 문서](docs/hardware.md)에 있습니다.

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

## 동작 흐름

GO 버튼을 누른 뒤 인형 앞에서 멈추고 다시 출발하기까지의 과정입니다.

```mermaid
sequenceDiagram
    actor U as 사용자
    participant S1 as SLAVE1 (UNO Q)
    participant M as MASTER
    participant S3 as SLAVE3 (계기판)
    S1->>M: READY (부팅 완료)
    M->>S3: READY: PRESS GO
    U->>M: GO 버튼
    M->>S1: G (주행 허락)
    Note over S1: PWM 60으로 주행
    S1->>M: P1, D185 (인형 200 mm 이내)
    M->>S1: L (감속)
    M->>S3: PERSON! STOP, 경고 LED 켜짐
    Note over S1: PWM 35로 접근
    Note over S1: 100 mm 이하: 스스로 즉시 정지
    S1->>M: P0 (250 mm 밖으로 멀어짐)
    M->>S3: CLEAR: PRESS GO
    U->>M: GO 버튼
    M->>S1: G (재출발)
```

감속 조건을 비상 조건보다 먼저 확인하므로, 200~100 mm 구간에서는 멈추지 않고 천천히 다가갑니다. 이 구간에서도 계기판에는 `PERSON! STOP`이 표시됩니다. 실제 정지 신호가 아니라 비상 상태를 알리는 문구입니다.

## 보드 간 통신

| 구간 | 형식 | 내용 | 주기 |
|---|---|---|---|
| SLAVE1 → MASTER | 텍스트 한 줄 | `READY`, `P1`/`P0` 비상 여부, `D<mm>` 거리 | 100 ms (`READY`는 1초) |
| MASTER → SLAVE1 | 텍스트 한 줄 | `G` 주행 허락, `L` 감속 | 바뀌면 즉시, 이후 500 ms |
| SLAVE2 → MASTER | 3바이트 | 전류, 가변저항 위치, 버튼 누적 횟수 | 100 ms |
| MASTER → SLAVE3 | 5바이트 | `0xAA`, 상태, 잔량, 충전 여부, 거리(cm) | 100 ms |

**통신 오류에 대비한 처리**

- **명령 반복:** 같은 명령도 500 ms마다 다시 보내므로, SLAVE1이 한 번 놓쳐도 다음 전송에서 복구됩니다.
- **모르는 메시지 무시:** UNO Q가 부팅할 때 내보내는 메시지나 잡음은 판단에 쓰지 않습니다.
- **I2C 타임아웃:** 단계마다 3 ms 안에 응답이 없으면 포기합니다. SLAVE2가 꺼져도 MASTER는 멈추지 않습니다.
- **SPI 동기:** 데이터 값이 `0xAA`가 되지 않도록 범위를 정해, 중간부터 받아도 다음 시작 바이트에서 다시 맞춥니다.
- **수신 끊김 표시:** SLAVE3는 1초 넘게 패킷이 없으면 `CHECK SPI WIRE`를 표시합니다.

상태 코드와 LCD 문구 전체는 [통신 규격 문서](docs/protocol.md)에 있습니다.

## 보드별 구현

### MASTER — 상황을 모아 판단

하나의 `loop()`에서 세 보드와의 통신과 버튼을 모두 처리합니다. 한 작업이 다른 작업을 막지 않도록 `delay()` 대신 `millis()`로 주기를 관리합니다.

SLAVE1에 보낼 명령은 아래 순서로 정합니다.

```cpp
char decideCmd() {
  if (!qReady)  return 0;                       // SLAVE1 준비 전
  if (!started) return 0;                       // GO 버튼을 누르기 전
  if (overCurrent || nearObj) return 'L';       // 과전류 또는 물체 200 mm 이내
  if (emergency) return 0;                      // 비상: GO 버튼을 누를 때까지 보내지 않음
  return 'G';
}
```

별도의 정지 명령은 없습니다. SLAVE1은 `G`를 받아야만 출발하므로 **보내지 않는 것 자체가 출발 금지**입니다.

**GO 버튼**은 외부 인터럽트 INT1로 받습니다. ISR은 시각만 기록하고 끝내며, 200 ms 안의 반복 입력은 무시합니다. 20 ms 뒤에도 눌려 있을 때만 인정해 접점 떨림을 거릅니다.

**배터리 잔량**도 MASTER가 계산합니다.

- 충전 버튼을 누르면 0.3초마다 1 %씩 늘고, 다시 누르거나 100 %가 되면 멈춥니다.
- 충전 후 가변저항 값을 바로 적용하면 70 %까지 충전한 잔량이 갑자기 20 %로 떨어질 수 있습니다. 그래서 가변저항이 표시 잔량의 ±3 %p 안으로 들어올 때까지 충전된 값을 유지합니다.

### SLAVE1 — 인식과 주행

UNO Q는 한 보드에 프로세서가 두 개 있습니다. 무거운 영상 처리와 제때 반응해야 하는 제어를 나눠 맡겼습니다.

| 프로세서 | 담당 | 코드 |
|---|---|---|
| Qualcomm MPU (Linux) | 웹캠 영상 처리, YOLOX 추론, 웹 대시보드 | `python/main.py` |
| STM32U585 MCU | ToF 측정, 비상 판단, 모터 구동, UART | `sketch/sketch.ino` |

Python은 인식 결과가 바뀌면 바로, 같으면 0.3초마다 MCU에 보냅니다. MCU는 이 호출을 **카메라가 살아 있다는 신호**로도 사용해, 1초 넘게 끊기면 정지합니다.

MCU는 약 20 ms 간격으로 다음을 반복합니다.

1. MASTER 명령 수신
2. ToF 거리 측정
3. 비상·정지·재출발 판단
4. 모터 구동, 100 ms마다 상태 보고

| 상태 | 조건 | 모터 |
|---|---|:-:|
| `NO_APP` | 카메라 신호 없음 | 정지 |
| `WAIT_G` / `STOP` | 주행 허락 없음 / 비상 정지 | 정지 |
| `ALERT` | 비상 상태로 접근 중 | `L`이면 35, 아니면 60 |
| `LIMIT` | `L` 수신 | 35 |
| `RUN` | 그 외 | 60 |

낮은 PWM으로는 멈춰 있던 모터가 잘 돌지 않을 수 있어, 출발할 때 120 ms 동안 최대 출력을 줍니다. 단, 비상 상태에서는 갑자기 튀어 나가지 않도록 생략합니다. 정지할 때는 드라이버 입력을 모두 HIGH로 두어 전기적으로 제동합니다.

UART 수신은 인터럽트 없이 폴링합니다. 8바이트 수신 FIFO가 넘치지 않도록, `delay()` 대신 기다리는 동안에도 계속 읽는 `waitMs()`를 만들어 썼습니다.

### SLAVE2 — 배터리 상태 입력

가변저항 두 개로 전류와 잔량을, 버튼으로 충전 요청을 만듭니다.

- **잡음 줄이기:** 채널을 바꾼 직후의 첫 값은 버리고 8번 읽어 평균을 냅니다.
- **값 섞임 방지:** 두 값을 저장하는 도중에 I2C 요청이 들어오지 않도록 `ATOMIC_BLOCK`으로 보호합니다.
- **버튼은 횟수로 전달:** 눌린 상태가 아니라 누적 횟수를 보내므로, 요청 사이에 짧게 눌러도 놓치지 않습니다.

### SLAVE3 — 계기판

SPI 수신 인터럽트는 값을 저장만 하고, 시간이 오래 걸리는 LCD 출력은 메인 루프가 맡습니다. 인터럽트 안에서 LCD를 쓰면 뒤이어 오는 바이트를 놓칠 수 있기 때문입니다.

- LCD는 라이브러리 없이 PCF8574를 통해 4비트 모드로 직접 제어하며, 주소도 자동으로 찾습니다.
- 표시할 내용이 바뀔 때만 다시 써서 깜빡임을 줄였습니다.

| 표시 | 의미 |
|---|---|
| LCD 1행 | 잔량, 거리, 충전 여부. 예: `BAT 85% 25cm CHG` |
| LCD 2행 | 현재 상태. 예: `OBJECT NEAR:SLOW` |
| 빨간색 LED | 켜짐 = 비상, 점멸 = 과전류 또는 물체 근접 |
| RGB LED | 60 % 초과 초록, 30~60 % 주황, 30 % 미만 빨강 |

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
Embedded_proj1_q-rover-vision/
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
