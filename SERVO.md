# SG90 서보모터 제어

초음파 센서를 장착한 SG90은 **90° → 0° → 90° → 180° → 90°** 순서로 움직인다. 각 구간의 목표 이동 시간은 1초이며 전체 동작은 4초마다 반복된다. Arduino Uno의 D11에서 20ms 주기(50Hz)의 펄스를 출력한다. 서보는 각 주기에서 신호가 `HIGH`인 시간으로 목표 위치를 받는다. [서보 구현](src/servo_sweep.cpp) · [SG90 데이터시트](https://www.electronique-mixte.fr/wp-content/uploads/2019/07/TowerPro-SG90-Datasheet.pdf)

## 1. PWM 초기 설정

D11은 ATmega328P의 `PB3/OC2A` 핀이다. `setup()`은 잔향 LED를 먼저 초기화한 뒤 `setup_servo_sweep()`을 호출한다. 서보는 Timer2의 비교 A를 사용하고, 잔향 LED는 같은 카운터의 오버플로와 비교 B를 사용해 D10을 제어한다. [초기화 순서](src/main.cpp#L10-L17) · [LED PWM](LED_RESONANCE.md#4-타이머와-pwm-설정)

| 설정 | 동작 |
| --- | --- |
| `WGM22:0 = 000` | Timer2를 Normal 모드로 설정한다. 8비트 카운터 `TCNT2`는 0부터 255까지 센 뒤 0으로 돌아간다. |
| `CS22:0 = 110` | 16MHz 클록을 256분주한다. 한 틱은 16µs, 카운터가 한 바퀴 도는 시간은 4.096ms다. |
| `COM2A1:0 = 10` | 비교 A가 일치하면 하드웨어가 D11을 `LOW`로 내린다. |
| `COM2A1:0 = 11` | 비교 A가 일치하면 하드웨어가 D11을 `HIGH`로 올린다. |
| `TIMSK2`의 `OCIE2A` | 비교 일치 후 `TIMER2_COMPA_vect`를 실행해 다음 비교를 예약한다. |

```cpp
static const uint8_t COMPARE_CLEAR = _BV(COM2A1);
static const uint8_t COMPARE_SET = _BV(COM2A1) | _BV(COM2A0);
```

초기화는 인터럽트를 잠시 막은 상태에서 진행한다. D11을 출력으로 설정하고 Timer2를 정지한 뒤, `FOC2A`로 비교 출력을 강제해 `OC2A`를 `LOW`로 초기화한다. `TCNT2 = 0`, `OCR2A = 16`, `frame_index = 0`으로 설정하고 이전 비교 플래그 `OCF2A`를 지운다. 비교 A 출력을 `HIGH`로 설정하는 모드와 비교 A 인터럽트를 활성화한 뒤 타이머를 시작한다. 첫 비교는 시작 후 약 256µs에 발생하며, 이때 90° 펄스가 시작된다. 이후 출력은 Timer2가 진행하므로 서보용 `delay()`나 `loop()`에서의 갱신 호출이 필요 없다. [초기화 코드](src/servo_sweep.cpp#L66-L85) · [ATmega328P 데이터시트 §17](https://docs.arduino.cc/resources/datasheets/ATmega328P-datasheet.pdf#page=114)

```cpp
void setup_servo_sweep(void) {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    PORTB &= (uint8_t)~_BV(PORTB3);
    pinMode(SERVO_PIN, OUTPUT);
    // Timer2 is shared with the resonance LED, which uses overflow and compare B.
    TCCR2B = 0;
    TCCR2A = COMPARE_CLEAR;
    TCCR2B = _BV(FOC2A);  // Initialize the OC2A output latch to LOW.
    TCNT2 = 0;
    OCR2A = 16;          // First center pulse starts after 256 us.
    frame_index = 0;
    pulse_high = false;
    low_cycle_ready = false;
    matches_remaining = 1;
    TIFR2 = _BV(OCF2A);
    TCCR2A = COMPARE_SET;
    TIMSK2 |= _BV(OCIE2A);
    TCCR2B = _BV(CS22) | _BV(CS21);  // Normal mode, prescaler 256.
  }
}
```

## 2. 각도에 따른 펄스 폭 갱신

### 목표 위치 갱신 주기

`FRAME_TICKS`가 펄스 시작 간격을 20ms로 정하고, `FRAMES_PER_SEGMENT`가 90° 구간 하나의 길이를 50프레임(1초)으로 정한다. 네 구간을 합친 `FRAMES_PER_SWEEP`는 200프레임(4초)이다. [서보 상수](src/servo_sweep.cpp#L8-L14)

```cpp
static const uint16_t TICK_US = 16;   // 16 MHz / 256
static const uint16_t FRAME_TICKS = 20000 / TICK_US;
static const uint16_t MIN_PULSE_US = 1000;
static const uint16_t CENTER_PULSE_US = 1500;
static const uint16_t MAX_PULSE_US = 2000;
static const uint8_t FRAMES_PER_SEGMENT = 50;
static const uint8_t FRAMES_PER_SWEEP = 4 * FRAMES_PER_SEGMENT;
```

`pulse_for_frame()`은 현재 프레임을 50으로 나눈 몫으로 구간을 고르고, 나머지로 구간 안에서 얼마나 진행했는지 계산한다. 구간의 시작과 끝 펄스 폭을 선형 보간한 뒤 가장 가까운 16µs 틱으로 반올림한다. 목표 폭은 20ms마다 계산하며, 반올림하면 연속된 프레임에 같은 틱 값이 나올 수 있다. [펄스 폭 계산](src/servo_sweep.cpp#L25-L33)

```cpp
static uint8_t pulse_for_frame(uint8_t frame) {
  const uint16_t endpoints[] = {
      CENTER_PULSE_US, MIN_PULSE_US, CENTER_PULSE_US, MAX_PULSE_US, CENTER_PULSE_US};
  const uint8_t segment = frame / FRAMES_PER_SEGMENT;
  const uint8_t progress = frame % FRAMES_PER_SEGMENT;
  const int16_t change = (int16_t)endpoints[segment + 1] - endpoints[segment];
  const uint16_t pulse_us = endpoints[segment] + change * progress / FRAMES_PER_SEGMENT;
  return (pulse_us + TICK_US / 2) / TICK_US;
}
```

| 첫 펄스 기준 시각 | 목표 위치 | 기준 HIGH 폭 | Timer2 틱 | 계산된 HIGH 폭 |
| ---: | ---: | ---: | ---: | ---: |
| 0초, 2초, 4초 | 90° | 1.500ms | 94 | 1.504ms |
| 1초 | 0° | 1.000ms | 63 | 1.008ms |
| 3초 | 180° | 2.000ms | 125 | 2.000ms |

### 비교 A 인터럽트와 다음 전환 예약

`TCNT2`와 `OCR2A`가 일치할 때마다 비교 A 이벤트가 발생한다. 하드웨어가 현재 `COM2A1:0` 설정에 따라 D11에 HIGH 또는 LOW를 적용하고, 인터럽트가 활성화되어 있으면 `TIMER2_COMPA_vect`가 실행된다. 중간 LOW 비교에서도 ISR이 실행된다. [비교 A 인터럽트](src/servo_sweep.cpp#L44-L64)

```cpp
ISR(TIMER2_COMPA_vect) {
  last_compare_tick = OCR2A;
  if (--matches_remaining != 0) {
    low_cycle_ready = true;
    if (matches_remaining == 1) {
      TCCR2A = COMPARE_SET;
    }
    return;
  }

  // The OC2A hardware has already changed D11 at the compare match.
  pulse_high = !pulse_high;
  low_cycle_ready = false;
  if (pulse_high) {
    pulse_ticks = pulse_for_frame(frame_index);
    frame_index = (frame_index + 1) % FRAMES_PER_SWEEP;
    schedule_edge(pulse_ticks, COMPARE_CLEAR);
  } else {
    schedule_edge(FRAME_TICKS - pulse_ticks, COMPARE_SET);
  }
}
```

- **상승 직후** `pulse_for_frame(frame_index)`로 현재 목표 위치에 해당하는 HIGH 폭을 정하고, `frame_index`를 다음 프레임으로 넘긴다. `schedule_edge(pulse_ticks, COMPARE_CLEAR)`가 펄스의 하강 시점을 예약한다.
- **하강 직후** `FRAME_TICKS - pulse_ticks`만큼 LOW를 예약한다. HIGH가 길어진 만큼 LOW가 짧아져 두 구간의 합은 1,250틱(20ms)이다.
- **LOW 중간 비교**에서는 `matches_remaining`을 줄이고 `low_cycle_ready`를 설정한다. 한 번만 남으면 `TCCR2A`를 `COMPARE_SET`으로 바꿔 다음 비교에서 D11이 올라가도록 한다. `last_compare_tick`에 저장한 비교값은 DHT22가 중간 비교 직후에 시작할 수 있는지 확인할 때 사용한다.

`schedule_edge()`는 필요한 틱을 256으로 나눈 나머지를 직전 비교값 `OCR2A`에 더한다. `matches_remaining`은 새 비교값에 몇 번 도달해야 전환할지를 정한다. 타이머가 여러 바퀴 돌아야 하는 구간은 `COMPARE_CLEAR`로 시작해 중간 비교에서 LOW를 유지한다. [비교 예약](src/servo_sweep.cpp#L35-L42)

```cpp
static void schedule_edge(uint16_t ticks, uint8_t output_mode) {
  // In Normal mode the 8-bit counter wraps every 4.096 ms. Intermediate
  // matches keep OC2A LOW until the final match of a long LOW interval.
  const uint8_t remainder = ticks % 256;
  OCR2A += remainder;
  matches_remaining = ticks / 256 + (remainder != 0);
  TCCR2A = matches_remaining == 1 ? output_mode : COMPARE_CLEAR;
}
```

예를 들어 90°에서는 HIGH가 94틱, LOW가 1,156틱이다. LOW가 시작된 뒤 첫 중간 비교는 132틱 후에 오고, 거기에서 카운터가 네 바퀴 더 돌아 `132 + 4 × 256 = 1156`틱이 되면 D11이 다시 올라간다. 비교값을 직전 비교 시점 기준으로 계산하므로, 인터럽트가 다음 비교를 제때 준비하는 동안에는 처리 지연이 프레임마다 누적되지 않는다. [비교 예약과 인터럽트](src/servo_sweep.cpp#L35-L64)

## 3. DHT22 읽기와 NeoPixel 전송 시점

Adafruit DHT 라이브러리는 센서 응답의 펄스 폭을 읽는 동안, NeoPixel 라이브러리는 LED 데이터를 전송하는 동안 인터럽트를 일시적으로 끈다. 이때도 Timer2는 계속 세고 이미 설정된 D11 전환을 수행한다. 다만 비교 A 인터럽트가 너무 늦게 실행되면 다음 전환을 제때 예약하지 못할 수 있다. 같은 비교가 여러 번 발생해도 `OCF2A`에는 대기 여부 한 비트만 남으므로, 인터럽트 처리가 여러 비교에 걸쳐 막히면 프레임이 길어질 수 있다. [DHT 라이브러리](https://github.com/adafruit/DHT-sensor-library/blob/1.4.6/DHT.cpp#L246-L307) · [NeoPixel 라이브러리](https://github.com/adafruit/Adafruit_NeoPixel/blob/1.15.5/Adafruit_NeoPixel.cpp#L448-L459) · [ATmega328P 데이터시트 §17.11](https://docs.arduino.cc/resources/datasheets/ATmega328P-datasheet.pdf#page=128)

`servo_has_time()`은 `TCNT2`, `OCR2A`, 남은 비교 횟수로 다음 상승까지의 시간을 계산한다. 서보가 LOW 상태이고 처리 대기 중인 비교가 없으며, 다음 상승까지 호출에 필요한 시간과 200µs의 여유가 있을 때 아래 조건을 추가로 확인한다. 조건이 맞지 않으면 호출부가 이번 루프에서 라이브러리 호출을 미룬다. [시간 여유 판정](src/servo_sweep.cpp#L87-L108)

```cpp
bool servo_has_time(uint16_t duration_us) {
  bool available = false;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    const uint8_t now = TCNT2;
    const uint16_t next_match_ticks = (uint8_t)(OCR2A - now);
    const uint16_t next_edge_ticks = next_match_ticks + (matches_remaining - 1U) * 256U;
    const bool compare_pending = (TIFR2 & _BV(OCF2A)) != 0;
    if (!pulse_high && !compare_pending && next_match_ticks != 0 &&
        (uint32_t)next_edge_ticks * TICK_US > (uint32_t)duration_us + 200) {
      if (duration_us < 4096) {
        available = next_match_ticks * TICK_US > duration_us + 200U;
      } else {
        available = low_cycle_ready && (uint8_t)(now - last_compare_tick) < 16;
      }
    }
  }
  return available;
}
```

| 호출 | 시작 조건 | 미룰 때의 동작 |
| --- | --- | --- |
| DHT22 `readHumidity()` | 직전 읽기 시도에서 2.2초 이상 지났고 `servo_has_time(10000)`이 참이어야 한다. 다음 상승까지 10.2ms를 초과해 남아 있으며, LOW 구간의 중간 비교 직후 16틱 미만(256µs 미만)에만 시작한다. | 이전 습도 차이 `delta_pp`를 반환한다. 읽기 시각을 갱신하지 않아 다음 루프에서 다시 확인한다. |
| NeoPixel `ring.show()` | 보낼 픽셀 변경이 있고 `servo_has_time(1000)`이 참이어야 한다. 다음 **비교 일치**까지 1.2ms를 초과해 남았을 때 전송한다. | `output_pending`에 전송할 변경을 기억한다. 이후 루프에서 새 변경이 없어도 여유가 생기면 버퍼를 전송하고 플래그를 지운다. |

### DHT22 호출부

DHT22의 정상 읽기는 약 7ms 걸린다. 앞부분 약 2.1ms 동안 시작 신호를 보내고, 이후 응답을 읽는 구간에서 인터럽트를 차단한다. 중간 비교 직후 읽기를 시작하면 정상 응답을 읽는 동안 대기하는 비교는 최대 한 번이다. 비정상 응답으로 인터럽트 차단이 길어지면 비교를 놓쳐 서보 주기가 밀릴 수 있다. [습도 읽기 호출부](src/instrument.cpp#L155-L167)

```cpp
const unsigned long now = millis();
// A normal DHT22 transaction takes about 7 ms including its start signal.
if (now - last_humidity_sample_ms < HUMIDITY_SAMPLE_INTERVAL_MS || !servo_has_time(10000)) {
  return delta_pp;
}
last_humidity_sample_ms = now;

const float humidity = humidity_sensor.readHumidity();
```

### NeoPixel 호출부

`output_pending |= changed`는 `changed`가 이번 루프에서 다시 `false`여도 앞서 미룬 전송을 기억한다. `ring.show()`가 끝나면 플래그를 지운다. [NeoPixel 전송 호출부](src/note_ring.cpp#L77-L81)

```cpp
output_pending |= changed;
if (output_pending && servo_has_time(1000)) {
  ring.show();
  output_pending = false;
}
```
