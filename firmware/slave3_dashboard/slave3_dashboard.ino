/*
 * Slave3 계기판 / Arduino Uno ATmega328P 16 MHz
 *
 * GPIO와 통신 주변장치는 레지스터로 직접 제어한다.
 * Wire, Serial, digitalWrite, millis는 사용하지 않는다.
 *
 * 초기 실행과 main 함수는 Arduino core에서 제공한다.
 * ISR, 원자적 처리, 지연 함수, snprintf는 avr-libc를 사용한다.
 *
 * SPI 설정: Mode 0, MSB 우선
 * MASTER 설정: 500 kHz, 바이트 사이 간격 40 us, 전송 주기 100 ms
 * 패킷 구성: [0xAA, 상태, 잔량, 충전 여부, 거리]
 *
 * LCD 백팩 핀 구성
 * P0: RS / P1: RW / P2: EN / P3: 백라이트 / P4~P7: 데이터
 *
 * 실제 보드에서의 동작은 아직 검증하지 않았다.
 * 사용 전 Slave3_README.txt를 확인한다.
 */

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#if F_CPU != 16000000UL
#error "16 MHz Arduino Uno 보드에서 사용하는 코드입니다."
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/atomic.h>
#include <util/delay.h>
#include <stdint.h>
#include <stdio.h>

// 인터럽트와 메인 루프에서 함께 사용하는 변수
volatile uint32_t tickMs = 0, receivedAt = 0;
volatile uint8_t rxIndex = 0, rxData[4];
volatile uint8_t packet[4] = {0, 0, 0, 255};
volatile bool packetReady = false;

uint8_t lcdAddr = 0;
bool lcdOk = false;

// ============================================================
// Timer1 비교 일치 인터럽트
// 1 ms마다 누적 시간을 증가시킨다.
// ============================================================
ISR(TIMER1_COMPA_vect) {
  ++tickMs;
}
// ============================================================
// SPI 수신 인터럽트
// 시작 바이트 0xAA 이후의 데이터 4바이트를 저장한다.
// ============================================================
ISR(SPI_STC_vect) {
  uint8_t c = SPDR;

  if (c == 0xAA) {
    rxIndex = 1;
    return;
  }

  if (!rxIndex) return;

  rxData[rxIndex - 1] = c;

  if (++rxIndex == 5) {
    for (uint8_t i = 0; i < 4; ++i) {
      packet[i] = rxData[i];
    }

    receivedAt = tickMs;

    // 이전 패킷을 아직 처리하지 않았더라도 최신 패킷으로 갱신한다.
    packetReady = true;
    rxIndex = 0;
  }
}

// 누적 시간을 읽는 도중 인터럽트가 값을 바꾸지 않도록 보호한다.
uint32_t clockMs() {
  uint32_t t;

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    t = tickMs;
  }

  return t;
}

// ============================================================
// 시간 기준 설정
// Timer1을 사용하여 1 ms마다 인터럽트를 발생시킨다.
// ============================================================
void clockInit() {
  // Arduino의 Timer0 시간 기능을 비활성화한다.
  // 이후 delay()와 millis()를 사용하면 안 된다.
  TIMSK0 = 0;
  TCCR0A = 0;
  TCCR0B = 0;

  TCCR2A = 0;
  TCCR2B = 0;
  TIMSK2 = 0;

  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;

  // 16 MHz / 64 / (249 + 1) = 1000 Hz → 1 ms 주기
  OCR1A = 249;

  TIFR1 = _BV(OCF1A);
  TIMSK1 = _BV(OCIE1A);
  TCCR1B = _BV(WGM12) | _BV(CS11) | _BV(CS10);
}

// ============================================================
// LED 출력 핀 설정
// D3: 빨간색 경고 LED / D5: RGB의 R / D6: RGB의 G
// ============================================================
void gpioInit() {
  // 시작할 때 LED가 순간적으로 켜지지 않도록
  // 출력값을 먼저 설정한 뒤 핀을 출력으로 전환한다.
  PORTD = (PORTD | _BV(PD5) | _BV(PD6)) & ~_BV(PD3);
  DDRD |= _BV(DDD3) | _BV(DDD5) | _BV(DDD6);
}

// 공통 애노드형 RGB LED 제어
// r과 g가 true이면 해당 채널을 켠다.
void rgbSet(bool r, bool g) {
  uint8_t p = PORTD | _BV(PD5) | _BV(PD6);

  if (r) p &= ~_BV(PD5);
  if (g) p &= ~_BV(PD6);

  // 공통 애노드 방식이므로 LOW일 때 켜진다.
  PORTD = p;
}

// 빨간색 경고 LED 제어
// 경고 LED는 HIGH일 때 켜진다.
void redSet(bool on) {
  if (on) PORTD |= _BV(PD3);
  else PORTD &= ~_BV(PD3);
}

// ============================================================
// SPI 슬레이브 설정
// D10: SS / D11: MOSI / D12: MISO / D13: SCK
// ============================================================
void spiInit() {
  DDRB &= ~(_BV(DDB2) | _BV(DDB3) | _BV(DDB5));

  // D12(MISO)를 출력으로 설정한다.
  DDRB |= _BV(DDB4);

  // SS에 내부 풀업을 설정한다.
  // MASTER는 전송할 때 SS를 LOW로 내려야 한다.
  PORTB |= _BV(PB2);
  PORTB &= ~(_BV(PB3) | _BV(PB4) | _BV(PB5));

  SPCR = 0;
  (void)SPSR;
  (void)SPDR;
  SPDR = 0;

  // SPI 및 전송 완료 인터럽트 활성화
  // MSTR=0: 슬레이브 / CPOL=0, CPHA=0: Mode 0
  // DORD=0: MSB 우선
  SPCR = _BV(SPE) | _BV(SPIE);
}

// ============================================================
// LCD용 TWI(I2C) 마스터 설정
// 통신 속도: 100 kHz
// SDA와 SCL에는 외부 또는 LCD 백팩의 풀업 저항이 필요하다.
// ============================================================
void twiInit() {
  DDRC &= ~(_BV(DDC4) | _BV(DDC5));
  PORTC |= _BV(PC4) | _BV(PC5);

  TWSR = 0;

  // 16 MHz / (16 + 2 × 72) = 100 kHz
  TWBR = 72;
  TWCR = _BV(TWEN);
}

// TWI 처리가 완료될 때까지 기다린다.
// 5 ms가 지나도 완료되지 않으면 실패로 처리한다.
bool twiWait() {
  uint32_t start = clockMs();

  while (!(TWCR & _BV(TWINT))) {
    if ((uint32_t)(clockMs() - start) >= 5) return false;
  }

  return true;
}

// STOP 조건을 발생시켜 TWI 전송을 종료한다.
bool twiStop() {
  TWCR = _BV(TWINT) | _BV(TWEN) | _BV(TWSTO);

  uint32_t start = clockMs();

  while (TWCR & _BV(TWSTO)) {
    if ((uint32_t)(clockMs() - start) >= 5) {
      TWCR = 0;
      TWCR = _BV(TWEN);
      return false;
    }
  }

  return true;
}

// START 조건을 발생시킨 뒤 슬레이브 주소를 전송한다.
bool twiStart(uint8_t address) {
  TWCR = _BV(TWINT) | _BV(TWSTA) | _BV(TWEN);

  if (!twiWait()) return false;

  uint8_t status = TWSR & 0xF8;
  if (status != 0x08 && status != 0x10) return false;

  // 7비트 주소 뒤에 쓰기 비트 0을 붙인다. (SLA+W)
  TWDR = address << 1;
  TWCR = _BV(TWINT) | _BV(TWEN);

  return twiWait() && ((TWSR & 0xF8) == 0x18);
}

// 데이터 1바이트를 전송하고 ACK 수신 여부를 확인한다.
bool twiByte(uint8_t data) {
  TWDR = data;
  TWCR = _BV(TWINT) | _BV(TWEN);

  return twiWait() && ((TWSR & 0xF8) == 0x28);
}

// 지정한 I2C 주소에서 응답이 오는지 확인한다.
bool probe(uint8_t address) {
  bool ok = twiStart(address);
  bool stopped = twiStop();

  return ok && stopped;
}

// ============================================================
// PCF8574를 통한 LCD 제어
// ============================================================
void pcfWrite(uint8_t data) {
  if (!lcdOk) return;

  bool ok = twiStart(lcdAddr);

  // 백라이트 비트(P3)를 켠 상태로 전송한다.
  if (ok) ok = twiByte(data | 0x08);

  bool stopped = twiStop();

  // 전송에 실패하면 이후 LCD 쓰기를 중단한다.
  if (!ok || !stopped) lcdOk = false;
}

// LCD에 4비트 데이터를 전달하고 EN 펄스를 발생시킨다.
void lcdWrite4(uint8_t nibble, uint8_t mode) {
  uint8_t d = (nibble & 0xF0) | mode;

  pcfWrite(d);
  pcfWrite(d | 0x04);
  _delay_us(1);

  pcfWrite(d & ~0x04);
  _delay_us(50);
}

// 1바이트를 상위 4비트와 하위 4비트로 나누어 전송한다.
void lcdSend(uint8_t v, uint8_t mode) {
  lcdWrite4(v & 0xF0, mode);
  lcdWrite4((uint8_t)(v << 4), mode);
}

// LCD 명령을 전송한다.
void lcdCmd(uint8_t c) {
  lcdSend(c, 0);

  // 화면 지우기와 커서 원위치 명령에는 추가 지연을 둔다.
  if (c == 1 || c == 2) _delay_ms(2);
}

// LCD 한 줄을 출력한다.
// 문자열 뒤의 남은 칸은 공백으로 채워 이전 글자를 지운다.
void lcdLine(uint8_t row, const char *s) {
  if (!lcdOk) return;

  lcdCmd(0x80 | (row ? 0x40 : 0));

  bool ended = false;

  for (uint8_t i = 0; i < 16; ++i) {
    if (!ended && s[i] == '\0') ended = true;
    lcdSend(ended ? ' ' : s[i], 0x01);
  }
}

// LCD 주소를 찾고 4비트 모드로 초기화한다.
void lcdInit() {
  // 자주 사용하는 주소부터 확인한다.
  if (probe(0x27)) lcdAddr = 0x27;
  else if (probe(0x3F)) lcdAddr = 0x3F;

  // 응답이 없으면 PCF8574 계열 주소 범위를 탐색한다.
  for (uint8_t a = 0x20; a <= 0x27 && !lcdAddr; ++a) {
    if (probe(a)) lcdAddr = a;
  }

  for (uint8_t a = 0x38; a <= 0x3F && !lcdAddr; ++a) {
    if (probe(a)) lcdAddr = a;
  }

  if (!lcdAddr) return;

  lcdOk = true;
  _delay_ms(50);

  pcfWrite(0);
  _delay_ms(5);

  lcdWrite4(0x30, 0);
  _delay_ms(5);

  lcdWrite4(0x30, 0);
  _delay_us(150);

  lcdWrite4(0x30, 0);
  _delay_us(150);

  lcdWrite4(0x20, 0);  // 4비트 모드로 전환

  lcdCmd(0x28);       // 4비트 전송, 2줄 표시, 5×8 글꼴
  lcdCmd(0x0C);       // 화면 켜기, 커서 숨기기
  lcdCmd(0x06);       // 문자 출력 후 커서 오른쪽 이동
  lcdCmd(0x01);       // 화면 지우기
}

// ============================================================
// 초기 설정
// ============================================================
void setup() {
  cli();

  gpioInit();
  clockInit();
  twiInit();
  spiInit();

  // 시간 제한 처리에 필요한 타이머 인터럽트를 활성화한다.
  // LCD 초기화 중에도 SPI 데이터를 수신할 수 있다.
  sei();

  lcdInit();
  lcdLine(0, "SLAVE3 READY");
  lcdLine(1, "WAITING MASTER");
}

// ============================================================
// 메인 루프
// 패킷 확인 → LED 제어 → LCD 갱신
// ============================================================
void loop() {
  static uint8_t state = 0, level = 0, charging = 0, dist = 255;
  static uint32_t lastRx = 0, lastKey = 0;
  static bool ever = false, shown = false, lastNoSignal = true;

  // 1) 완성된 패킷을 가져온다.
  // 복사 중 인터럽트가 데이터를 바꾸지 않도록 보호한다.
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    if (packetReady) {
      state = packet[0];
      level = packet[1];
      charging = packet[2];
      dist = packet[3];

      lastRx = receivedAt;
      packetReady = false;
      ever = true;
    }
  }

  if (level > 100) level = 100;

  uint32_t now = clockMs();

  // 수신 전이거나 마지막 수신 후 1초를 초과하면 신호 없음으로 처리한다.
  bool noSignal = !ever || (uint32_t)(now - lastRx) > 1000;

  // 250 ms마다 점등 상태를 바꾼다. 전체 점멸 주기는 500 ms이다.
  bool blink = ((now / 250) & 1) != 0;

  // 2) 빨간색 경고 LED
  // 상태 2·6: 계속 켜짐 / 상태 1·5: 점멸 / 나머지: 꺼짐
  redSet(!noSignal && (state == 2 || state == 6 ||
         ((state == 1 || state == 5) && blink)));

  // 3) RGB LED로 배터리 잔량을 표시한다.
  if (noSignal) rgbSet(false, false);
  else if (level > 60) rgbSet(false, true);
  else if (level >= 30) rgbSet(true, true);
  else rgbSet(true, false);

  // 4) 각 데이터를 서로 다른 8비트 영역에 넣어 변경 여부를 비교한다.
  // 기존의 십진 가중치 방식에서 발생할 수 있는 값 충돌을 방지한다.
  uint32_t key = ((uint32_t)state << 24) | ((uint32_t)level << 16) |
                 ((uint32_t)dist << 8) | charging;

  if (!shown || key != lastKey || noSignal != lastNoSignal) {
    shown = true;
    lastKey = key;
    lastNoSignal = noSignal;

    char l1[17], l2[17], d[6];

    if (noSignal) {
      // 최초 수신 대기와 수신 중단을 구분하여 표시한다.
      snprintf(l1, sizeof(l1), "%s",
               ever ? "SIGNAL LOST" : "WAITING MASTER");
      snprintf(l2, sizeof(l2), "%s", "CHECK SPI WIRE");
    } else {
      // 첫 번째 줄: 배터리 잔량, 거리, 충전 여부
      if (dist == 254) snprintf(d, sizeof(d), "FAR");
      else if (dist == 255) snprintf(d, sizeof(d), "--");
      else snprintf(d, sizeof(d), "%ucm", (unsigned)dist);

      snprintf(l1, sizeof(l1), "BAT%3u%% %-5s%s",
               (unsigned)level, d, charging ? "CHG" : "");

      // 두 번째 줄: MASTER가 전달한 상태
      const char *msg;

      switch (state) {
        case 0:
          msg = "NORMAL";            // 정상
          break;

        case 1:
          msg = "WARN:OVERCURRENT";  // 과전류 경고
          break;

        case 2:
          msg = "PERSON! STOP";     // 사람 감지에 따른 비상 상태
          break;

        case 3:
          msg = "WAITING UNO Q";    // UNO Q 준비 대기
          break;

        case 4:
          msg = "READY: PRESS GO";  // GO 버튼을 누르면 출발
          break;

        case 5:
          msg = "OBJECT NEAR:SLOW"; // 물체 근접에 따른 감속
          break;

        case 6:
          msg = "CLEAR: PRESS GO";  // 비상 해제 후 재출발 대기
          break;

        default:
          msg = "UNKNOWN";          // 정의되지 않은 상태
          break;
      }

      snprintf(l2, sizeof(l2), "%s", msg);
    }

    lcdLine(0, l1);
    lcdLine(1, l2);
  }
}