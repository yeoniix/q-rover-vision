#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <Arduino_RouterBridge.h>

// ===== SLAVE1 (UNO Q) : 눈과 다리 · 회로 V5 =====
// UART (D0 RX / D1 TX, 57600bps) <-> MASTER  : USART1 레지스터 직접 제어 (Serial1 미사용)
//   Q -> MASTER : "READY"  부팅 완료 (첫 명령을 받을 때까지 1초마다)
//                 "P1"/"P0" 비상(인형 200mm 이내) / 정상   (100ms마다)
//                 "D<mm>"   현재 거리 (예: D185, D2000=멂, D-1=오류) (100ms마다)
//   MASTER -> Q : "G" 정상 주행 허락 / "L" 감속 (과전류 또는 물체 200mm 이내)
//
// 동작
//   - 인형이 보이고 거리 200mm 이하 -> 비상 상태, P1 전송 (주행은 계속)
//   - 비상 상태에서 거리 100mm 이하 -> 즉시 정지
//   - 비상 상태는 거리가 250mm보다 멀어지면 해제 (가까이서 카메라가 놓쳐도 유지)
//   - 정지 후: 비상이 해제되고 MASTER의 "G"를 받아야 재출발
//   - "L" 받으면 LIMIT_PWM으로 감속, "G" 받으면 정상 속도
//   - 부팅 직후에는 "G"를 받을 때까지 대기

// ---------- DRV8833 (수업 배선) ----------
const int AIN1 = 5;   // 왼쪽 모터
const int AIN2 = 3;
const int BIN1 = 6;   // 오른쪽 모터
const int BIN2 = 9;

// ---------- 주행 설정 ----------
const int NORMAL_PWM = 60;           // 정상 속도 (0~255)
const int LIMIT_PWM = 35;            // 감속(L) 시 속도 (정상의 약 절반)
const int ALERT_MM = 200;            // 인형이 이 거리 이하면 비상(P1)
const int STOP_MM = 100;             // 비상 상태에서 이 거리 이하면 정지
const int ALERT_CLEAR_MM = 250;      // 이 거리보다 멀어지면 비상 해제
const unsigned long KICK_MS = 120;   // 출발할 때만 잠깐 최대 출력 (수업 startDrive)

const int FAR_MM = 2000;
const unsigned long REPORT_MS = 100;
const unsigned long READY_MS = 1000;
const unsigned long PY_WATCHDOG_MS = 1000;

// 상태 코드 (로그 확인용)
const int ST_RUN = 0;       // 정상 주행
const int ST_LIMIT = 1;     // 감속 주행
const int ST_STOP = 2;      // 인형 100mm 이내 -> 정지
const int ST_WAIT_GO = 3;   // G 대기
const int ST_NO_APP = 4;    // 카메라(Python) 꺼짐
const int ST_ALERT = 5;     // 비상(P1) 상태로 주행 중

Adafruit_VL53L0X tof;

// 카메라(Python)
int cmdSeen = 0;
unsigned long lastPyMs = 0;
bool hasPy = false;

// 마스터
bool driveAllowed = false;   // G를 받아야 true, 정지 시 false
bool limitMode = false;      // L이면 true, G면 false
bool goRequested = false;
bool gotCommand = false;
char mbuf[16];
byte mlen = 0;

bool alert = false;          // 비상 상태 (P1)
int prevSpeed = 0;
unsigned long lastReportMs = 0;
unsigned long lastReadyMs = 0;

void readMaster();

// delay() 대신 사용: 기다리는 동안에도 UART 수신 FIFO(8바이트)를 계속 비워서
// 인터럽트 없이 폴링해도 마스터 명령을 놓치지 않게 한다.
void waitMs(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    readMaster();
  }
}

// ---------- 모터 (수업 코드) ----------
void wheel(int in1, int in2, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    analogWrite(in1, 255);
    analogWrite(in2, 255 - speed);
  } else if (speed < 0) {
    analogWrite(in2, 255);
    analogWrite(in1, 255 + speed);
  } else {
    analogWrite(in1, 0);
    analogWrite(in2, 0);
  }
}

void drive(int left, int right) {
  wheel(AIN1, AIN2, left);
  wheel(BIN1, BIN2, right);
}

// 네 입력 모두 HIGH = 전기적 제동 (정지 상태 유지)
void brake() {
  analogWrite(AIN1, 255);
  analogWrite(AIN2, 255);
  analogWrite(BIN1, 255);
  analogWrite(BIN2, 255);
}

void setSpeed(int speed) {
  if (speed == 0) {
    if (prevSpeed != 0) brake();       // 달리다 멈출 때 급정지
  } else if (prevSpeed == 0 && !alert) {
    drive(255, 255);                   // 출발할 때만 잠깐 강하게 (비상 중에는 생략)
    waitMs(KICK_MS);
    drive(speed, speed);
  } else if (prevSpeed == 0) {
    drive(speed, speed);               // 비상 중 출발은 kick 없이
  } else if (speed != prevSpeed) {
    drive(speed, speed);               // 속도만 변경 (G <-> L)
  }
  prevSpeed = speed;
}

// ---------- 카메라(Python) ----------
// main.py가 0.1~0.3초마다 호출: seen = 인형 인식 여부
void set_target(int seen, int err) {
  cmdSeen = seen != 0 ? 1 : 0;
  lastPyMs = millis();
  hasPy = true;
}

// ---------- 마스터 UART (레지스터 직접 제어) ----------
// UNO Q의 D0/D1 = STM32U585 USART1 (D0 = PB7 RX, D1 = PB6 TX, AF7)
// Serial1 라이브러리 대신 RCC / GPIOB / USART1 레지스터를 직접 설정한다.
// 클록은 HSI16(16MHz)을 써서 시스템 클록 설정과 상관없이 보레이트가 정확하게 나오게 한다.
// 참고: STM32U5 레퍼런스 매뉴얼 RM0456 (RCC, GPIO, USART 장)

#define REG32(addr) (*(volatile uint32_t*)(addr))

// RCC
const uint32_t RCC_BASE_ADDR = 0x46020C00;
#define RCC_CR       REG32(RCC_BASE_ADDR + 0x000)
#define RCC_AHB2ENR1 REG32(RCC_BASE_ADDR + 0x08C)
#define RCC_APB2ENR  REG32(RCC_BASE_ADDR + 0x0A4)
#define RCC_CCIPR1   REG32(RCC_BASE_ADDR + 0x0E0)
const uint32_t RCC_CR_HSION      = 1UL << 8;
const uint32_t RCC_CR_HSIRDY     = 1UL << 10;
const uint32_t RCC_GPIOBEN       = 1UL << 1;
const uint32_t RCC_USART1EN      = 1UL << 14;
const uint32_t RCC_USART1SEL_MSK = 3UL << 0;
const uint32_t RCC_USART1SEL_HSI = 2UL << 0;    // 10 = HSI16

// GPIOB
const uint32_t GPIOB_BASE_ADDR = 0x42020400;
#define GPIOB_MODER   REG32(GPIOB_BASE_ADDR + 0x00)
#define GPIOB_OSPEEDR REG32(GPIOB_BASE_ADDR + 0x08)
#define GPIOB_PUPDR   REG32(GPIOB_BASE_ADDR + 0x0C)
#define GPIOB_AFRL    REG32(GPIOB_BASE_ADDR + 0x20)
const int TX_PIN = 6;    // PB6 = D1
const int RX_PIN = 7;    // PB7 = D0
const uint32_t AF7_USART1 = 7;

// USART1
const uint32_t USART1_BASE_ADDR = 0x40013800;
#define USART1_CR1 REG32(USART1_BASE_ADDR + 0x00)
#define USART1_CR2 REG32(USART1_BASE_ADDR + 0x04)
#define USART1_CR3 REG32(USART1_BASE_ADDR + 0x08)
#define USART1_BRR REG32(USART1_BASE_ADDR + 0x0C)
#define USART1_ISR REG32(USART1_BASE_ADDR + 0x1C)
#define USART1_ICR REG32(USART1_BASE_ADDR + 0x20)
#define USART1_RDR REG32(USART1_BASE_ADDR + 0x24)
#define USART1_TDR REG32(USART1_BASE_ADDR + 0x28)
#define USART1_PRESC REG32(USART1_BASE_ADDR + 0x2C)
const uint32_t CR1_UE     = 1UL << 0;    // USART 켜기
const uint32_t CR1_RE     = 1UL << 2;    // 수신 켜기
const uint32_t CR1_TE     = 1UL << 3;    // 송신 켜기
const uint32_t CR1_FIFOEN = 1UL << 29;   // 8바이트 송/수신 FIFO
const uint32_t ISR_FE     = 1UL << 1;    // 프레이밍 오류
const uint32_t ISR_NE     = 1UL << 2;    // 노이즈 오류
const uint32_t ISR_ORE    = 1UL << 3;    // 오버런 (FIFO가 꽉 참)
const uint32_t ISR_RXFNE  = 1UL << 5;    // 수신 데이터 있음
const uint32_t ISR_TXFNF  = 1UL << 7;    // 송신 FIFO에 자리 있음

const uint32_t UART_CLK_HZ = 16000000UL;   // HSI16
const uint32_t UART_BAUD = 57600;

void uartInit() {
  // 1) HSI16 켜기 (USART1 클록 소스로 사용)
  RCC_CR |= RCC_CR_HSION;
  while (!(RCC_CR & RCC_CR_HSIRDY)) {}

  // 2) GPIOB, USART1 클록 공급 + USART1 클록 소스 = HSI16
  RCC_AHB2ENR1 |= RCC_GPIOBEN;
  RCC_APB2ENR |= RCC_USART1EN;
  (void)RCC_APB2ENR;                         // 클록 켜진 뒤 한 번 읽어서 대기
  RCC_CCIPR1 = (RCC_CCIPR1 & ~RCC_USART1SEL_MSK) | RCC_USART1SEL_HSI;

  // 3) PB6, PB7 -> 대체 기능(AF7 = USART1)
  GPIOB_MODER &= ~((3UL << (TX_PIN * 2)) | (3UL << (RX_PIN * 2)));
  GPIOB_MODER |=  ((2UL << (TX_PIN * 2)) | (2UL << (RX_PIN * 2)));   // 10 = AF
  GPIOB_OSPEEDR |= (2UL << (TX_PIN * 2));                           // TX 고속
  GPIOB_PUPDR &= ~(3UL << (RX_PIN * 2));
  GPIOB_PUPDR |=  (1UL << (RX_PIN * 2));                            // RX 풀업 (선 빠져도 노이즈 방지)
  GPIOB_AFRL &= ~((0xFUL << (TX_PIN * 4)) | (0xFUL << (RX_PIN * 4)));
  GPIOB_AFRL |=  ((AF7_USART1 << (TX_PIN * 4)) | (AF7_USART1 << (RX_PIN * 4)));

  // 4) USART1 설정: 8N1, 57600bps, FIFO 사용, 인터럽트 없이 폴링
  USART1_CR1 &= ~CR1_UE;                     // 설정 바꾸기 전에 반드시 끔
  USART1_CR1 = 0;                            // 8비트, 패리티 없음, 오버샘플링 16
  USART1_CR2 = 0;                            // 정지 비트 1
  USART1_CR3 = 0;                            // 흐름 제어 없음, 인터럽트 없음
  USART1_PRESC = 0;                          // 분주 없음
  USART1_BRR = (UART_CLK_HZ + UART_BAUD / 2) / UART_BAUD;   // 16MHz / 57600 = 278
  USART1_ICR = ISR_ORE | ISR_NE | ISR_FE;    // 남아있던 오류 플래그 지우기
  USART1_CR1 = CR1_FIFOEN | CR1_TE | CR1_RE | CR1_UE;
}

void uartWriteByte(char c) {
  while (!(USART1_ISR & ISR_TXFNF)) {}       // 송신 FIFO에 자리가 날 때까지
  USART1_TDR = (uint8_t)c;
}

void uartPrint(const char* s) {
  while (*s) uartWriteByte(*s++);
}

void uartPrintln(const char* s) {
  uartPrint(s);
  uartWriteByte('\r');
  uartWriteByte('\n');
}

void uartPrintlnInt(int value) {
  char buf[12];
  int i = 0;
  unsigned int v;

  if (value < 0) {
    uartWriteByte('-');
    v = (unsigned int)(-(long)value);
  } else {
    v = (unsigned int)value;
  }
  do {
    buf[i++] = '0' + (v % 10);
    v /= 10;
  } while (v > 0);
  while (i > 0) uartWriteByte(buf[--i]);     // 거꾸로 쌓았으니 뒤에서부터 출력

  uartWriteByte('\r');
  uartWriteByte('\n');
}

// 받은 바이트가 있으면 true, 없으면 false
bool uartReadByte(char* c) {
  uint32_t isr = USART1_ISR;
  if (isr & (ISR_ORE | ISR_NE | ISR_FE)) {
    USART1_ICR = ISR_ORE | ISR_NE | ISR_FE;  // 오류 플래그를 안 지우면 수신이 막힘
  }
  if (!(isr & ISR_RXFNE)) return false;
  *c = (char)(USART1_RDR & 0xFF);
  return true;
}

void handleCommand(char* s) {
  while (*s == ' ') s++;

  if (s[0] == 'G') {
    limitMode = false;
    goRequested = true;
    gotCommand = true;
  } else if (s[0] == 'L') {
    limitMode = true;
    gotCommand = true;
  }
}

void readMaster() {
  char c;
  while (uartReadByte(&c)) {
    if (c == '\n') {
      mbuf[mlen] = '\0';
      handleCommand(mbuf);
      mlen = 0;
    } else if (c != '\r') {
      if (mlen < sizeof(mbuf) - 1) mbuf[mlen++] = c;
      else mlen = 0;
    }
  }
}

void setup() {
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  drive(0, 0);

  // D0/D1 = USART1 (레지스터 직접 설정, Serial1.begin()은 부르지 않음)
  // Bridge/Monitor는 내부 LPUART1을 쓰므로 서로 겹치지 않음
  uartInit();

  Bridge.begin();
  Monitor.begin(115200);
  Bridge.provide_safe("set_target", set_target);

  Wire.begin();
  Wire.setClock(100000);
  delay(200);

  while (!tof.begin(0x29, false, &Wire)) {
    drive(0, 0);
    Monitor.println("VL53L0X not found - check wiring");
    delay(1000);
  }
  tof.configSensor(Adafruit_VL53L0X::VL53L0X_SENSE_LONG_RANGE);

  uartPrintln("READY");
  lastReadyMs = millis();
  Monitor.println("SLAVE1 ready");
}

void loop() {
  readMaster();

  // 1) 거리 측정
  VL53L0X_RangingMeasurementData_t m = {};
  tof.rangingTest(&m, false);

  int distance_mm;
  if (m.RangeStatus == 0) {
    distance_mm = (int)m.RangeMilliMeter;
  } else if (m.RangeStatus == 2 || m.RangeStatus == 4) {
    distance_mm = FAR_MM;                // 범위 밖 = 멀리 있음
  } else {
    distance_mm = -1;                    // 센서 오류
  }

  readMaster();

  // 2) 상황 판단
  unsigned long now = millis();
  bool pythonAlive = hasPy && (now - lastPyMs < PY_WATCHDOG_MS);
  int seen = pythonAlive ? cmdSeen : 0;

  // 비상 시작: 인형이 보이고 200mm 이하 (센서 오류도 가까운 것으로 간주)
  if (seen && (distance_mm < 0 || distance_mm <= ALERT_MM)) {
    alert = true;
  }
  // 비상 해제: 250mm보다 멀어짐
  else if (distance_mm > ALERT_CLEAR_MM) {
    alert = false;
  }

  // 정지: 비상 상태에서 100mm 이하
  if (alert && (distance_mm < 0 || distance_mm <= STOP_MM)) {
    driveAllowed = false;                // G 받기 전까지 정지 유지
  }

  // 재출발: 비상이 풀린 상태에서 G를 받았을 때만
  if (goRequested) {
    goRequested = false;
    if (!alert) {
      driveAllowed = true;
    }
  }

  int state;
  if (!pythonAlive)        state = ST_NO_APP;
  else if (!driveAllowed)  state = alert ? ST_STOP : ST_WAIT_GO;
  else if (alert)          state = ST_ALERT;
  else if (limitMode)      state = ST_LIMIT;
  else                     state = ST_RUN;

  // 3) 구동
  int speed = 0;
  if (state == ST_RUN || state == ST_LIMIT || state == ST_ALERT) {
    speed = limitMode ? LIMIT_PWM : NORMAL_PWM;
  }
  setSpeed(speed);

  // 4) 마스터로 보고
  now = millis();

  if (!gotCommand && now - lastReadyMs >= READY_MS) {
    uartPrintln("READY");                 // 마스터가 늦게 켜져도 받을 수 있게
    lastReadyMs = now;
  }

  if (now - lastReportMs >= REPORT_MS) {
    lastReportMs = now;

    uartPrintln(alert ? "P1" : "P0");      // 비상 여부
    uartWriteByte('D');                    // 현재 거리 -> 마스터가 근접 판단
    uartPrintlnInt(distance_mm);

    // Python 로그용
    Bridge.notify("telemetry", distance_mm, seen, state, speed, limitMode ? 1 : 0);
  }

  waitMs(20);
}