// ============================================================
//  MASTER (Uno) : 판단 담당  ─  레지스터 직접 제어
//
//  [UART] UNO Q ↔ MASTER (SoftwareSerial D4/D5, 57600bps, 줄 끝 '\n')
//     Q → MASTER : "READY" / "P1" 비상 / "P0" 해제 / "D<mm>" 거리
//     MASTER → Q : 'G' 정상 주행 / 'L' 감속 / (안 보냄 = Q 대기)
//  [I2C]  SLAVE2 → MASTER : [전류 0~255, 손잡이 0~100, 버튼 횟수]   ← TWI 레지스터
//  [SPI]  MASTER → SLAVE3 : [0xAA, 상태, 잔량, 충전중, 거리cm]       ← SPI 레지스터
//  [버튼] D3 GO 버튼 : 외부 인터럽트 INT1                            ← EICRA, EIMSK
//
//  레지스터로 바꾼 부분
//    - GPIO  : pinMode / digitalRead / digitalWrite → DDRx, PORTx, PINx
//    - 버튼  : 폴링 → 외부 인터럽트 INT1 (EICRA, EIMSK, ISR)
//    - SPI   : SPI 라이브러리 → SPCR, SPSR, SPDR
//    - I2C   : Wire 라이브러리 → TWBR, TWSR, TWCR, TWDR
//  그대로 둔 부분
//    - UNO Q UART : D4/D5에는 하드웨어 UART가 없어 SoftwareSerial 사용
//    - millis(), micros() : Arduino 코어가 Timer0으로 이미 동작시키는 시간 함수
//    - Serial : 디버그 출력용 (USB 시리얼 모니터)
// ============================================================
#include <SoftwareSerial.h>
#include <util/delay.h>

// UNO Q를 연결하지 않고 테스트할 때는 false
const bool USE_Q = true;

SoftwareSerial qLink(4, 5);           // RX=D4 (Q TX), TX=D5 (Q RX)

// ----- 설정값 -----
const uint8_t SLAVE2_ADDR   = 0x08;
const uint8_t OC_ON         = 200;    // 과전류 시작: 가변저항 1 약 78%
const uint8_t OC_OFF        = 188;    // 과전류 해제: 약 73% 아래
const int     CATCH         = 3;      // 잔량 따라잡기 범위 ±3%
const unsigned long CHARGE_STEP = 300;   // 충전: 0.3초마다 +1%
const int     NEAR_MM       = 200;    // 이 거리 이하면 감속
const int     NEAR_CLEAR_MM = 250;    // 이 거리보다 멀어지면 감속 해제
const unsigned long TWI_TIMEOUT_US = 3000;  // I2C 응답 제한 시간 3ms

const uint8_t ST_NORMAL = 0, ST_OVERCUR = 1, ST_PERSON = 2, ST_QWAIT = 3,
              ST_WAITGO = 4, ST_NEAR = 5, ST_CLEAR = 6;

// TWI 상태 코드 (ATmega328P 데이터시트, TWSR 상위 5비트)
const uint8_t TW_START        = 0x08;   // START 전송 완료
const uint8_t TW_REP_START    = 0x10;   // 반복 START 전송 완료
const uint8_t TW_MR_SLA_ACK   = 0x40;   // 주소+읽기 전송, ACK 받음
const uint8_t TW_MR_DATA_ACK  = 0x50;   // 데이터 받음, ACK 보냄
const uint8_t TW_MR_DATA_NACK = 0x58;   // 데이터 받음, NACK 보냄 (마지막 바이트)

// ----- UNO Q 상태 -----
bool qReady    = false;
bool emergency = false;
bool lastP0    = false;
bool nearObj   = false;
int  distMm    = -2;                  // -2 = 아직 못 받음, -1 = 센서 오류
char qbuf[16];
uint8_t qlen = 0;
char lastCmd = 0;
unsigned long lastSendMs = 0;

// ----- SLAVE2 / 배터리 -----
uint8_t current  = 0;
uint8_t potLevel = 0;
uint8_t lastCnt  = 0;
bool s2ok     = false;
bool s2synced = false;
uint8_t level   = 100;
bool charging   = false;
bool knobLinked = true;
unsigned long lastChargeTime = 0;

// ----- 그 외 -----
bool overCurrent = false;
bool started     = false;

// ----- GO 버튼 인터럽트 -----
volatile bool goEvent = false;          // ISR이 세우는 표시
volatile unsigned long goEventTime = 0;

// 함수 미리 선언
void gpioInit();
void spiInit();
uint8_t spiTransfer(uint8_t b);
void twiInit();
bool twiRead(uint8_t addr, uint8_t *buf, uint8_t n);
void handleQ(char *s);
void readQ();
char decideCmd();
void checkGoButton(unsigned long now);
void readSlave2();
void updateBattery(unsigned long now);
uint8_t decideState();
uint8_t distToCm();
void sendSlave3(uint8_t state);
void printDebug(uint8_t state);

// ============================================================
//  1. GPIO + 외부 인터럽트 (GO 버튼 D3 = PD3 = INT1)
// ============================================================
void gpioInit() {
  DDRD  &= ~(1 << PD3);                 // D3 입력
  PORTD |=  (1 << PD3);                 // D3 내부 풀업 켜기 (안 누르면 HIGH)

  EICRA = (EICRA & ~((1 << ISC11) | (1 << ISC10))) | (1 << ISC11);  // INT1: 하강 에지(HIGH→LOW)
  EIFR  = (1 << INTF1);                 // 이전에 쌓인 인터럽트 표시 지우기
  EIMSK |= (1 << INT1);                 // INT1 인터럽트 허용
}

// 버튼이 눌리는 순간(하강 에지) 자동 실행
ISR(INT1_vect) {
  unsigned long now = millis();
  if (now - goEventTime > 200) {        // 200ms 안의 떨림은 무시
    goEventTime = now;
    goEvent = true;
  }
}

// ============================================================
//  2. SPI 마스터 (D10 SS=PB2, D11 MOSI=PB3, D12 MISO=PB4, D13 SCK=PB5)
// ============================================================
void spiInit() {
  DDRB  |=  (1 << PB2) | (1 << PB3) | (1 << PB5);   // SS, MOSI, SCK 출력
  DDRB  &= ~(1 << PB4);                             // MISO 입력
  PORTB |=  (1 << PB2);                             // SS = HIGH (SLAVE3 선택 안 함)

  // SPE  = SPI 켜기, MSTR = 마스터 모드
  // CPOL = 0, CPHA = 0 → 모드 0 / DORD = 0 → MSB 먼저
  // SPR1 = 1, SPR0 = 0 + SPI2X = 1 → 16MHz / 32 = 500kHz
  SPCR = (1 << SPE) | (1 << MSTR) | (1 << SPR1);
  SPSR |= (1 << SPI2X);
}

uint8_t spiTransfer(uint8_t b) {
  SPDR = b;                             // 데이터 레지스터에 쓰면 전송 시작
  while (!(SPSR & (1 << SPIF))) { }     // 전송 완료 표시(SPIF) 기다리기
  return SPDR;                          // 읽으면 SPIF가 지워짐
}

// ============================================================
//  3. I2C (TWI) 마스터 (A4 SDA=PC4, A5 SCL=PC5)
// ============================================================
void twiInit() {
  DDRC  &= ~((1 << PC4) | (1 << PC5));
  PORTC |=  (1 << PC4) | (1 << PC5);    // 내부 풀업 (외부 4.7kΩ와 함께 사용)

  TWSR &= ~((1 << TWPS1) | (1 << TWPS0));   // 분주비 1
  TWBR  = 72;                           // SCL = 16MHz / (16 + 2×72×1) = 100kHz
  TWCR  = (1 << TWEN);                  // TWI 켜기
}

static uint8_t twiStatus() { return TWSR & 0xF8; }   // 하위 3비트(분주비) 제외

static void twiReset() {                // 버스가 멈췄을 때 TWI를 껐다 켜기
  TWCR = 0;
  TWCR = (1 << TWEN);
}

static bool twiWait() {                 // TWINT(한 단계 끝) 기다리기, 시간 초과 시 false
  unsigned long t0 = micros();
  while (!(TWCR & (1 << TWINT))) {
    if (micros() - t0 > TWI_TIMEOUT_US) return false;
  }
  return true;
}

static void twiStop() {
  TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWSTO);
  unsigned long t0 = micros();
  while (TWCR & (1 << TWSTO)) {         // STOP 전송이 끝나면 TWSTO가 자동으로 0
    if (micros() - t0 > TWI_TIMEOUT_US) { twiReset(); return; }
  }
}

// addr 슬레이브에서 n바이트 읽기. 성공하면 true
bool twiRead(uint8_t addr, uint8_t *buf, uint8_t n) {
  // ① START
  TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
  if (!twiWait()) { twiReset(); return false; }
  uint8_t st = twiStatus();
  if (st != TW_START && st != TW_REP_START) { twiReset(); return false; }

  // ② 주소 + 읽기 비트(1)
  TWDR = (addr << 1) | 1;
  TWCR = (1 << TWINT) | (1 << TWEN);
  if (!twiWait()) { twiReset(); return false; }
  if (twiStatus() != TW_MR_SLA_ACK) { twiStop(); return false; }   // 응답 없음

  // ③ 데이터 받기: 마지막 바이트만 NACK, 나머지는 ACK
  for (uint8_t i = 0; i < n; i++) {
    bool last = (i == n - 1);
    TWCR = last ? ((1 << TWINT) | (1 << TWEN))
                : ((1 << TWINT) | (1 << TWEN) | (1 << TWEA));
    if (!twiWait()) { twiReset(); return false; }
    if (twiStatus() != (last ? TW_MR_DATA_NACK : TW_MR_DATA_ACK)) { twiStop(); return false; }
    buf[i] = TWDR;
  }

  // ④ STOP
  twiStop();
  return true;
}

// ============================================================
void setup() {
  Serial.begin(9600);                   // 디버그 (시리얼 모니터 9600)
  if (USE_Q) qLink.begin(57600);

  gpioInit();
  spiInit();
  twiInit();
  sei();                                // 전체 인터럽트 허용 (코어에서 이미 켜져 있지만 명시)

  Serial.println("MASTER(레지스터 버전) 시작 - GO 버튼을 누르면 출발");
}

// ============================================================
void loop() {
  unsigned long now = millis();

  // 1) UNO Q 메시지 읽기
  if (USE_Q) readQ();

  // 2) SLAVE2 읽기 + 잔량 계산 (0.1초마다)
  static unsigned long tS2 = 0;
  if (now - tS2 >= 100) {
    tS2 = now;
    readSlave2();
    updateBattery(now);
  }

  // 3) 과전류 판단 (히스테리시스)
  if (!overCurrent && current >= OC_ON)  overCurrent = true;
  if ( overCurrent && current <  OC_OFF) overCurrent = false;

  // 4) GO 버튼 (인터럽트로 받은 입력 처리)
  checkGoButton(now);

  // 5) UNO Q에 명령 (바뀌면 바로, 같으면 0.5초마다 다시)
  if (USE_Q) {
    char cmd = decideCmd();
    if (cmd != 0 && (cmd != lastCmd || now - lastSendMs >= 500)) {
      qLink.write(cmd);
      qLink.write('\n');
      lastCmd = cmd;
      lastSendMs = now;
    }
    if (cmd == 0) lastCmd = 0;
  }

  // 6) SLAVE3에 표시 정보 (0.1초마다)
  uint8_t state = decideState();
  static unsigned long tS3 = 0;
  if (now - tS3 >= 100) {
    tS3 = now;
    sendSlave3(state);
  }

  // 7) 디버그 출력 (0.5초마다)
  static unsigned long tDbg = 0;
  if (now - tDbg >= 500) {
    tDbg = now;
    printDebug(state);
  }
}

// ============================================================
//  UART: UNO Q 메시지 처리
void handleQ(char *s) {
  if (strcmp(s, "READY") == 0) {
    qReady = true;
  } else if (strcmp(s, "P1") == 0) {
    qReady = true;
    emergency = true;
    lastP0 = false;
  } else if (strcmp(s, "P0") == 0) {
    qReady = true;
    lastP0 = true;
  } else if (s[0] == 'D') {
    int d = atoi(s + 1);
    distMm = d;
    if (d < 0 || d <= NEAR_MM)  nearObj = true;
    else if (d > NEAR_CLEAR_MM) nearObj = false;
  }
}

void readQ() {
  while (qLink.available()) {
    char c = qLink.read();
    if (c == '\n') {
      qbuf[qlen] = '\0';
      handleQ(qbuf);
      qlen = 0;
    } else if (c != '\r') {
      if (qlen < sizeof(qbuf) - 1) qbuf[qlen++] = c;
      else qlen = 0;
    }
  }
}

char decideCmd() {
  if (!qReady)  return 0;
  if (!started) return 0;
  if (overCurrent || nearObj) return 'L';
  if (emergency) return 0;
  return 'G';
}

// ============================================================
//  GO 버튼: 인터럽트가 세운 표시를 20ms 뒤에 확인
//  (그때도 PD3가 LOW여야 진짜 누름 → 손을 뗄 때 생기는 떨림 제거)
void checkGoButton(unsigned long now) {
  bool ev;
  unsigned long t;
  cli();                                // ISR과 공유하는 변수를 안전하게 읽기
  ev = goEvent;
  t  = goEventTime;
  sei();
  if (!ev || now - t < 20) return;

  cli(); goEvent = false; sei();
  if (PIND & (1 << PD3)) return;        // 이미 HIGH면 떨림으로 보고 무시

  if (!started) {
    started = true;
    Serial.println(">> GO: 출발");
  } else if (emergency && lastP0) {
    emergency = false;
    Serial.println(">> GO: 재출발");
  }
}

// ============================================================
//  I2C: SLAVE2에서 3바이트 읽기
void readSlave2() {
  uint8_t buf[3];
  if (!twiRead(SLAVE2_ADDR, buf, 3)) {
    s2ok = false;
    return;
  }
  s2ok = true;
  current  = buf[0];
  potLevel = (buf[1] > 100) ? 100 : buf[1];
  uint8_t cnt = buf[2];

  if (!s2synced) {
    s2synced   = true;
    lastCnt    = cnt;
    level      = potLevel;
    knobLinked = true;
    return;
  }

  uint8_t presses = (uint8_t)(cnt - lastCnt);
  lastCnt = cnt;
  if (presses > 10) return;
  if (presses % 2 == 1) {
    charging = !charging;
    if (charging) {
      knobLinked     = false;
      lastChargeTime = millis();
    }
  }
}

void updateBattery(unsigned long now) {
  if (!s2synced) return;
  if (charging) {
    while (now - lastChargeTime >= CHARGE_STEP) {
      lastChargeTime += CHARGE_STEP;
      if (level < 100) level++;
    }
    if (level >= 100) {
      level = 100;
      charging = false;
    }
  } else {
    int diff = (int)potLevel - (int)level;
    if (diff < 0) diff = -diff;
    if (!knobLinked && diff <= CATCH) knobLinked = true;
    if (knobLinked) level = potLevel;
  }
}

// ============================================================
uint8_t decideState() {
  if (USE_Q && emergency) return lastP0 ? ST_CLEAR : ST_PERSON;
  if (overCurrent)              return ST_OVERCUR;
  if (USE_Q && nearObj)         return ST_NEAR;
  if (USE_Q && !qReady)         return ST_QWAIT;
  if (!started)                 return ST_WAITGO;
  return ST_NORMAL;
}

uint8_t distToCm() {
  if (!USE_Q || distMm < 0) return 255;
  if (distMm >= 1500) return 254;
  return (uint8_t)(distMm / 10);
}

//  SPI: SLAVE3에 5바이트 [0xAA, 상태, 잔량, 충전중, 거리cm]
void sendSlave3(uint8_t state) {
  uint8_t pkt[5] = { 0xAA, state, level, (uint8_t)(charging ? 1 : 0), distToCm() };
  PORTB &= ~(1 << PB2);                 // SS = LOW → SLAVE3 선택
  for (uint8_t i = 0; i < 5; i++) {
    spiTransfer(pkt[i]);
    _delay_us(40);                      // SLAVE3가 1바이트 처리할 시간
  }
  PORTB |= (1 << PB2);                  // SS = HIGH → 선택 해제
}

// ============================================================
void printDebug(uint8_t state) {
  const char *names[] = { "정상", "과전류 감속", "사람 감지 정지", "Q 준비 안 됨",
                          "출발 대기(GO)", "물체 가까움 감속", "사람 사라짐(GO로 재출발)" };
  Serial.print("[");        Serial.print(names[state]); Serial.print("]");
  Serial.print("  전류: "); Serial.print(current);
  Serial.print("  손잡이: "); Serial.print(potLevel); Serial.print("%");
  Serial.print("  잔량: "); Serial.print(level);    Serial.print("%");
  if (charging)         Serial.print(" [충전 중]");
  else if (!knobLinked) Serial.print(" [따라잡는 중]");
  if (USE_Q) {
    Serial.print("  거리: ");
    if (distMm < 0) Serial.print("--");
    else { Serial.print(distMm); Serial.print("mm"); }
    Serial.print("  Q명령: ");
    Serial.print(lastCmd ? lastCmd : '-');
  }
  if (!s2ok) Serial.print("  (SLAVE2 응답 없음)");
  Serial.println();
}
