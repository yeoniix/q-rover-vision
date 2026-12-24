# 하드웨어

[← README](../README.md)

<img src="images/circuit-full.png" alt="전체 회로도">

## 구조

| 층 | 부품 | 역할 |
|---|---|---|
| 3층 | MASTER, SLAVE2, SLAVE3, LCD, 상태 LED, 배터리 | 판단과 상태 표시 |
| 2층 | UNO Q, 웹캠, ToF 센서, USB 허브, 보조배터리, 모터용 AA 배터리 | 인식과 전원 공급 |
| 1층 | TT 모터 ×2, 모터 드라이버, 바퀴 | 구동 |

<img src="images/rover-side.jpg" width="480" alt="로버 측면">

## 부품

- **보드:** Arduino UNO Q ×1, Arduino Uno ×3
- **센서:** USB 웹캠(Logitech C270), VL53L0X ToF, 가변저항 ×2
- **구동:** TT 모터 ×2, DRV8833, AA 건전지 4개(6 V, 모터 전용)
- **표시:** 16×2 I2C LCD(PCF8574), 빨간색 LED, RGB LED(공통 애노드)

## 전원

- UNO Q: 보조배터리 → USB-C 허브(PD) → UNO Q (5 V / 3 A)
- MASTER, SLAVE2, SLAVE3: 건전지 → 각 보드의 VIN·GND
- **모든 보드와 모터 드라이버의 GND를 공통으로 연결하고, 서로 다른 전원의 양극끼리는 연결하지 않습니다.**

## 핀 연결

### MASTER

| 대상 | 핀 | 비고 |
|---|---|---|
| SLAVE1 (UART) | D4 RX, D5 TX | SoftwareSerial. D0·D1은 USB 업로드용으로 비워 둠 |
| SLAVE2 (I2C) | A4 SDA, A5 SCL | 4.7 kΩ 풀업 |
| SLAVE3 (SPI) | D10 SS, D11 MOSI, D12 MISO, D13 SCK | |
| GO 버튼 | D3 (INT1) | 내부 풀업, 반대쪽 GND |

### SLAVE1 (UNO Q)

| 대상 | 핀 | 비고 |
|---|---|---|
| MASTER (UART) | D1 TX → MASTER D4, D0 RX ← MASTER D5 | 57600 bps |
| VL53L0X | SDA / SCL, 3.3 V | 롱레인지 모드 |
| DRV8833 | D5·D3 (왼쪽), D6·D9 (오른쪽) | PWM |
| 웹캠 | USB-C 허브 | 640×480 |

<img src="images/circuit-slave1.png" width="460" alt="SLAVE1 회로도">

### SLAVE2

| 대상 | 핀 | 비고 |
|---|---|---|
| 가변저항 1 | A0 | 전류 모사 |
| 가변저항 2 | A1 | 배터리 잔량 모사 |
| 충전 버튼 | D2 | 내부 풀업, 반대쪽 GND |
| MASTER (I2C) | A4 SDA, A5 SCL | 주소 `0x08` |

<img src="images/circuit-slave2.png" width="560" alt="SLAVE2 회로도">

### SLAVE3

| 대상 | 핀 | 비고 |
|---|---|---|
| MASTER (SPI) | D10 SS, D11 MOSI, D12 MISO, D13 SCK | |
| 빨간색 경고 LED | D3 | HIGH에서 켜짐, 330 Ω |
| RGB LED R / G | D5 / D6 | 공통 애노드라 LOW에서 켜짐, 330 Ω |
| LCD | A4 SDA, A5 SCL, 5 V | MASTER–SLAVE2 버스와 분리된 전용 버스 |

<img src="images/circuit-slave3.png" width="560" alt="SLAVE3 회로도">
