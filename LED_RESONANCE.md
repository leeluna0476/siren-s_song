# LED 잔향 로직

`ILL`에 연결한 CdS 조도센서(A2)를 손가락으로 가리면 페달을 밟은 상태로 판정한다. 페달은 D9 부저의 음에 영향을 주지 않으며, D10 LED가 밝기로 음의 잔향을 표현한다. D10은 **active-low**이므로 핀이 `LOW`일 때 LED가 켜진다. [핀 배치](PINOUT.md)

## 1. 메인 루프에서 전달하는 값

메인 루프는 최종 출력 주파수를 부저에 전달한 뒤, 그 주파수가 0이 아닌지와 A2의 ADC 값을 LED 로직에 전달한다. 주파수가 0이면 무음, 그 외에는 연주 중으로 판정한다. [메인 루프](src/main.cpp)

```cpp
play_buzzer(output_frequency_hz);
update_resonance_led(output_frequency_hz != 0, instrument.pedal_raw);
```

## 2. 페달 상태 판정과 가림 시간

CdS 센서를 가리면 ADC 값이 낮아지는 배선을 기준으로 한다. 가림과 해제에 다른 임계값을 사용해 경계 부근에서 값이 조금 흔들려도 상태를 유지한다.

| A2 ADC 값 | 페달 상태 |
| --- | --- |
| 0~450 | 가림 |
| 451~499 | 직전 상태 유지 |
| 500~1023 | 해제 |

두 번의 연속된 갱신에서 모두 가림으로 판정되면 `millis()`로 잰 경과 시간을 더한다. 처음 가린 순간과 손을 뗀 순간에는 누적값이 0이 된다. 가림 시간은 부저와 별도로 추적하므로 음이 끝난 뒤에도 손을 계속 대고 있으면 최대 1,600ms까지 늘어난다. [페달 상태 판정 코드](src/resonance_led.cpp)

```cpp
const bool pedal_was_covered = pedal_covered;
pedal_covered = pedal_raw <= PEDAL_DARK_THRESHOLD ||
                (pedal_was_covered && pedal_raw < PEDAL_LIGHT_THRESHOLD);
if (pedal_covered && pedal_was_covered) {
  pedal_hold_ms += min(elapsed_ms, (unsigned long)(MAX_PEDAL_HOLD_MS - pedal_hold_ms));
} else {
  pedal_hold_ms = 0;
}
```

## 3. 잔향 시작과 감쇠 속도

| 상황 | 밝기 상태 | D10 출력 |
| --- | --- | --- |
| 부저가 울림 | 최대 밝기. 연주 중 손을 떼거나 음이 바뀌어도 유지한다. | 연속 `LOW` |
| 부저가 멈춘 순간에 센서가 드러나 있음 | 즉시 0 | 연속 `HIGH` |
| 부저가 멈춘 순간에 센서가 가려져 있음 | 그 갱신에서는 최대 밝기를 유지하고, 이후 밝기를 줄인다. | 중간 밝기가 되면 PWM을 시작한다. |
| 잔향이 줄어드는 중에 손을 계속 댐 | 가림 시간이 늘어날수록 감소량이 작아진다. | PWM 한 주기에서 `LOW` 구간이 천천히 짧아진다. |
| 잔향이 줄어드는 중에 손을 뗌 | 현재 밝기에서 빠른 감쇠로 전환한다. 다시 가려도 현재 음의 잔향에는 빠른 감쇠를 적용한다. | PWM 한 주기에서 `LOW` 구간이 빠르게 짧아지고, 결국 연속 `HIGH`가 된다. |
| 잔향 중에 새 음이 시작됨 | 즉시 최대 밝기로 돌아가고 빠른 감쇠 상태를 초기화한다. | 연속 `LOW` |
| 부저가 멈춰 있고 LED가 꺼져 있음 | 센서를 가려도 밝기는 0이다. | 연속 `HIGH` |

`buzzer_was_playing`과 현재 `buzzer_playing`을 비교해 부저가 멈춘 첫 갱신을 구분한다. 이때 센서가 드러나 있으면 밝기를 0으로 설정한다. 센서가 가려져 있으면 이전 최대 밝기를 유지해 다음 갱신부터 감쇠를 계산한다. [밝기 상태 전이 코드](src/resonance_led.cpp)

```cpp
if (buzzer_playing) {
  brightness = FULL_BRIGHTNESS;
  pedal_released_during_fade = false;
} else if (buzzer_was_playing) {
  if (!pedal_covered) {
    brightness = 0;
  }
} else if (brightness != 0) {
  pedal_released_during_fade |= !pedal_covered;
  if (elapsed_ms != 0) {
    const uint16_t fade_ms = pedal_released_during_fade ? RELEASE_FADE_MS
                                                      : MIN_PEDAL_FADE_MS + pedal_hold_ms;
    const uint16_t drop = min(elapsed_ms, (unsigned long)fade_ms) * FULL_BRIGHTNESS / fade_ms;
    brightness -= min(brightness, drop);
  }
}

buzzer_was_playing = buzzer_playing;
write_led_brightness(brightness / 256U);
```

내부 밝기 `brightness`는 0~65,280 범위다. 실제 PWM에 넘길 때 256으로 나누어 0~255로 변환한다. 내부 밝기를 더 세밀하게 유지하므로 한 번의 갱신에서 PWM 값이 그대로여도 감소량이 다음 갱신에 누적된다.

`fade_ms`는 현재 감쇠 속도를 최대 밝기에서부터 적용했을 때의 기준 시간이다. 코드는 경과 시간에 비례해 계산한 감소량을 현재 밝기에서 뺀다. 손을 뗀 시점에 밝기가 절반이면 약 90ms에 걸쳐 남은 밝기가 줄어든다. 실제 소등 시점에는 정수 연산과 PWM 양자화의 영향이 있다. [감쇠 계산 코드](src/resonance_led.cpp)

| 페달 상태 | 감쇠 기준 시간 `fade_ms` | 경과 시간이 1ms일 때 내부 밝기 감소량 |
| --- | ---: | ---: |
| 가림 시간 200ms | 800 + 200 = 1,000ms | 65 |
| 가림 시간 800ms | 800 + 800 = 1,600ms | 40 |
| 가림 시간 1,600ms 이상 | 800 + 1,600 = 2,400ms | 27 |
| 잔향 중 손을 뗌 | 180ms | 362 |

센서를 계속 가리고 있는 동안에는 `fade_ms`를 갱신할 때마다 다시 계산한다. 표의 값은 각 시점의 감쇠 속도를 나타낸다.

## 4. 타이머와 PWM 설정

D9는 Timer1의 `OC1A`, D10은 Timer1의 `OC1B` 핀이다. 현재 펌웨어에서 Timer1은 부저 음정을 생성한다. LED는 Timer2의 인터럽트에서 D10의 `PORTB2` 비트를 직접 바꾸어 소프트웨어 PWM을 생성한다. [부저 설정](src/buzz.cpp) · [LED 설정](src/resonance_led.cpp) · [ATmega328P 데이터시트, Timer1 CTC와 Timer2 Normal 모드](https://docs.arduino.cc/resources/datasheets/ATmega328P-datasheet.pdf)

| 항목 | D9 부저 | D10 LED |
| --- | --- | --- |
| 사용 타이머 | 16비트 Timer1 | 8비트 Timer2 |
| 파형 생성 모드 | **CTC, 모드 4**. `WGM13:0 = 0100` | **Normal, 모드 0**. `WGM22:0 = 000` |
| 제어 레지스터 | `TCCR1A = _BV(COM1A0)`, `TCCR1B = _BV(WGM12) \| clock_select` | `TCCR2A = 0`, `TCCR2B = _BV(CS22) \| _BV(CS21)` |
| 분주 | 음정의 비교값이 16비트에 들어가는 첫 분주값 선택 | `CS22:0 = 110`, 256분주 |
| 카운터 상한 `TOP` | `OCR1A`. 음정에 따라 변경한다. | `0xFF`(255). `TCNT2`가 0부터 255까지 센 뒤 0으로 돌아간다. |
| 비교 일치의 역할 | `TCNT1 == OCR1A`에서 D9를 하드웨어로 토글하고 카운트를 다시 시작한다. | `TCNT2 == OCR2A`에서 비교 A 인터럽트가 D10을 `HIGH`로 전환한다. 카운터는 계속 증가한다. |
| 출력 주파수 | `16 MHz / (2 × 분주값 × (OCR1A + 1))` | PWM이 동작할 때 `16 MHz / (256 × 256)`, 약 **244.14Hz** |
| 출력 제어 | `COM1A1:0 = 01`로 `OC1A`를 비교 일치마다 토글한다. | Timer2의 하드웨어 비교 출력은 분리한 상태다. 인터럽트에서 D10 GPIO를 직접 제어한다. |

### Timer2 초기화와 인터럽트

초기화에서는 D10의 출력 래치를 먼저 `HIGH`로 설정하고 출력 모드로 전환한다. Timer2는 Normal 모드로 시작하며, PWM이 필요한 중간 밝기에 들어갈 때 인터럽트를 켠다. [Timer2 초기화 코드](src/resonance_led.cpp)

```cpp
PORTB |= _BV(PORTB2);
pinMode(LED_PIN, OUTPUT);

TCCR2B = 0;
TCCR2A = 0;  // Normal mode, with hardware PWM outputs disconnected.
TIMSK2 = 0;
TCNT2 = 0;
TCCR2B = _BV(CS22) | _BV(CS21);  // Prescaler 256, about 244 Hz per PWM cycle.
```

| 레지스터 또는 이벤트 | 코드에서 하는 일 |
| --- | --- |
| `TIMSK2 / TOIE2` | 중간 밝기에서 오버플로 인터럽트를 활성화한다. 이전 오버플로 플래그 `TOV2`는 먼저 지운다. |
| `TIMER2_OVF_vect` | 새 주기에 사용할 밝기값을 `OCR2A`에 복사한다. `TCNT2`가 아직 비교값에 도달하지 않았으면 D10을 `LOW`로 내려 LED를 켠다. |
| `TIFR2 / OCF2A` | 오버플로 ISR에서 이전 비교 일치 플래그를 지운다. |
| `TIMSK2 / OCIE2A` | 비교 A 인터럽트를 활성화한다. |
| `TIMER2_COMPA_vect` | 비교 일치 시 D10을 `HIGH`로 올려 해당 주기의 LED 점등을 끝낸다. |
| `TIMSK2 = 0` | 밝기가 0 또는 255일 때 두 인터럽트를 끄고 D10을 즉시 고정 레벨로 설정한다. Timer2 카운터는 계속 동작한다. |

오버플로 ISR이 늦게 실행돼 이미 비교값에 도달했다면 해당 주기에는 D10을 `HIGH`로 유지한다. 소프트웨어 PWM의 에지 시점에는 인터럽트 처리 지연이 반영된다. [PWM 인터럽트 코드](src/resonance_led.cpp)

```cpp
ISR(TIMER2_OVF_vect) {
  const uint8_t duty = pwm_brightness;
  OCR2A = duty;
  TIFR2 = _BV(OCF2A);
  if (TCNT2 < duty) {
    PORTB &= (uint8_t)~_BV(PORTB2);
  } else {
    PORTB |= _BV(PORTB2);
  }
  TIMSK2 |= _BV(OCIE2A);
}

ISR(TIMER2_COMPA_vect) {
  PORTB |= _BV(PORTB2);
}
```

## 5. 밝기 변화가 PWM에 반영되는 예

Timer2 한 틱은 16µs이고 한 주기는 4.096ms다. 밝기값 1~254에서는 `OCR2A`가 점등 구간의 끝을 정한다. 인터럽트 지연을 제외하면 `LOW` 시간은 대략 `duty × 16µs`이고, LED 점등 비율은 `duty / 256`이다. 값이 줄어들면 비교 일치가 한 주기 안에서 더 일찍 발생해 `LOW` 구간이 짧아진다. 주기의 길이는 계속 4.096ms다.

| 논리 밝기 `duty` | D10의 `LOW` 구간 | LED 점등 비율 |
| ---: | --- | ---: |
| 255 | 연속 `LOW` | 100% |
| 192 | 약 3.072ms / 4.096ms | 75% |
| 128 | 약 2.048ms / 4.096ms | 50% |
| 64 | 약 1.024ms / 4.096ms | 25% |
| 0 | 연속 `HIGH` | 0% |

예를 들어 감쇠 중 내부 밝기가 32,768이면 `duty`는 128이다. 그 시점부터 1ms씩 20회 갱신한다고 가정하면 센서를 계속 가렸을 때와 손을 뗐을 때 같았던 초기 밝기가 다음처럼 달라진다.

| 20ms 동안의 페달 상태 | 내부 밝기 계산 | 변환된 `duty` | LED 점등 비율 |
| --- | ---: | ---: | ---: |
| 이미 1,600ms 이상 가린 채 계속 유지 | 32,768 − 20 × 27 = 32,228 | 125 | 약 48.8% |
| 손을 뗌 | 32,768 − 20 × 362 = 25,528 | 99 | 약 38.7% |

중간 밝기에서는 메인 루프가 갱신한 값을 오버플로 ISR이 다음 주기에 반영한다. 밝기가 0이나 255에 도달하면 메인 루프에서 바로 연속 `HIGH`나 연속 `LOW`로 전환한다. [출력 전환 코드](src/resonance_led.cpp)

```cpp
ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
  pwm_brightness = duty;
  if (duty == 0 || duty == UINT8_MAX) {
    TIMSK2 = 0;
    if (duty == 0) {
      PORTB |= _BV(PORTB2);
    } else {
      PORTB &= (uint8_t)~_BV(PORTB2);
    }
  } else if (!(TIMSK2 & _BV(TOIE2))) {
    TIFR2 = _BV(TOV2);
    TIMSK2 = _BV(TOIE2);
  }
}
```
