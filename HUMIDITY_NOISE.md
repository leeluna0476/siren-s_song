# 습도에 따른 음높이 변동

Arduino Uno의 A3에서 DHT22의 상대습도를 읽는다. 입김으로 습도가 올라가면 D9 부저가 내는 음의 주파수를 원래 음높이 주변에서 무작위로 바꾼다. **습도 상승량이 흔들림의 최대 폭을 정하고, 난수가 이번에 움직일 방향과 크기를 정한다.** [핀 배치](PINOUT.md)

## 1. 메인 루프에서 전달하는 값

`read_instrument()`는 눌린 건반의 주파수 `frequency_hz`와 기준 대비 습도 변화량 `humidity_delta_pp`를 반환한다. `apply_humidity_noise()`가 두 값을 받아 최종 주파수를 계산하고, `play_buzzer()`가 그 주파수를 출력한다. 주파수 `0`은 무음이다. 잔향 LED에는 부저가 울리는지와 페달의 ADC 값이 전달된다. [메인 루프](src/main.c) · [LED 잔향 로직](LED_RESONANCE.md)

```c
const instrument_state_t instrument = read_instrument();
const uint16_t output_frequency_hz =
    apply_humidity_noise(instrument.frequency_hz, instrument.humidity_delta_pp);
play_buzzer(output_frequency_hz);
update_resonance_led(output_frequency_hz != 0, instrument.pedal_raw);
```

## 2. 센서와 노이즈 설정값

| 설정 | 값 | 역할 |
| --- | ---: | --- |
| `HUMIDITY_PIN` / 센서 모델 | `A3` / `DHT22` | A3를 통해 디지털로 상대습도를 읽는다. |
| `HUMIDITY_SAMPLE_INTERVAL_MS` | 2,200 ms | DHT22 읽기 사이의 간격이다. 그 사이에는 마지막 습도 변화량을 사용한다. |
| `HUMIDITY_BASELINE_SAMPLES` | 5회 | 부팅 후 처음 얻은 유효 측정값 5개의 평균을 기준 습도로 사용한다. |
| `HUMIDITY_NOISE_START_PP` | +2%p | 기준보다 이 값만큼 더 습해질 때까지 원래 음높이를 유지한다. |
| `HUMIDITY_NOISE_MAX_PP` | +8%p | 이 값부터 최대 흔들림 폭을 적용한다. |
| `HUMIDITY_NOISE_MAX_CENTS` | 40센트 | 원래 음높이에서 위아래로 벗어날 수 있는 최대 폭이다. |
| `HUMIDITY_NOISE_UPDATE_MS` | 40 ms | 같은 음을 누르고 있을 때 새 난수를 뽑는 간격이다. |

설정값과 DHT22 초기화는 [악기 입력 코드](src/instrument.c)에 있다.

`dht22_read_humidity()`는 A3의 데이터선을 통해 DHT22에 측정을 요청하고, 응답 펄스에서 5바이트를 읽는다. 마지막 바이트의 체크섬을 확인한 뒤 처음 두 바이트를 합쳐 상대습도 `%RH`로 변환한다. 응답이 끊기거나 체크섬이 어긋나면 `NaN`을 반환한다. [DHT22 읽기 코드](src/dht22.c)

## 3. 기준 습도와 변화량

초기화 후 약 2.2초가 지나면 첫 측정값을 읽는다. 매번 유효한 값이 들어오면 약 11초에 기준 습도가 정해지고, 그다음 측정인 약 13.2초부터 새 측정값을 기준과 비교한다. 기준을 모으는 동안에는 원래 음높이로 연주할 수 있다. 이때 센서 주변에 입김을 불지 않으면 실내 습도가 기준에 반영된다.

`humidity_delta_pp`는 **현재 상대습도에서 기준 상대습도를 뺀 값**이다. `%RH`는 각 상대습도 측정값의 단위이고, `%p`는 두 값의 차이인 퍼센트포인트다. 기준 습도는 전원이 켜진 동안 고정된다. 읽기에 실패해 `NaN`이 반환되거나 값이 0~100% RH 범위를 벗어나면 해당 측정의 습도 변화량을 `0.0f`로 처리한다. 기준 수집 중이라면 다음 유효 측정값을 기다린다. [습도 측정 코드](src/instrument.c)

```c
const float humidity = dht22_read_humidity(HUMIDITY_PIN);
if (!(humidity >= 0.0f && humidity <= 100.0f)) {
  delta_pp = 0.0f;
} else if (baseline_samples < HUMIDITY_BASELINE_SAMPLES) {
  baseline_sum += humidity;
  ++baseline_samples;
} else {
  delta_pp = humidity - baseline_sum / HUMIDITY_BASELINE_SAMPLES;
}
```

실내 테스트에서 입김을 불기 전 습도는 30.4~30.5% RH였고, 기준 평균은 30.44% RH였다. 입김을 분 뒤 최고값은 39.0% RH로, 기준보다 **+8.56%p** 높았다. 평소 변동 폭과 입김을 불었을 때의 최고값을 바탕으로 시작점을 +2%p, 상한을 +8%p로 정했다. 이 측정에서는 최고점 약 37초 뒤에도 +2.4%p가 남았다. 현재 효과는 측정값을 따라가므로 이처럼 습도가 천천히 내려오면 약한 흔들림이 이어질 수 있다.

## 4. 습도 상승량에서 부저 주파수까지

1. **상승량을 제한한다.** `humidity_delta_pp`가 +2%p 이하이면 원래 주파수를 반환한다. 변조 구간에 들어오면 +8%p를 상한으로 잡아 `limited_delta_pp`를 만든다.
2. **최대 흔들림 폭을 구한다.** +2~8%p 구간을 `strength`의 0~1 범위에 선형으로 대응시킨다. `40 × strength`가 이번 습도에서 허용되는 최대 편차다.
3. **이번 편차를 고른다.** `random() % 2001L - 1000L`은 난수를 -1000부터 +1000까지의 정수로 바꾼다. `1000.0f`로 나눈 -1~+1 사이의 값을 최대 편차에 곱한다. 양수면 원래 음보다 올라가고, 음수면 내려간다.
4. **센트를 Hz로 바꾼다.** 반음은 100센트, 한 옥타브는 1,200센트다. 한 옥타브 올라가면 주파수가 2배가 되므로 `2^(offset_cents / 1200)`을 원래 주파수에 곱한다. 결과는 정수 Hz로 반올림한다.

계산은 [음높이 변조 코드](src/instrument.c)의 `apply_humidity_noise()`에서 한다.

```c
const float limited_delta_pp = min(humidity_delta_pp, HUMIDITY_NOISE_MAX_PP);
const float strength = (limited_delta_pp - HUMIDITY_NOISE_START_PP) /
                       (HUMIDITY_NOISE_MAX_PP - HUMIDITY_NOISE_START_PP);
const long noise_sample = random() % 2001L - 1000L;
const float offset_cents = HUMIDITY_NOISE_MAX_CENTS * strength * (noise_sample / 1000.0f);
const float shifted_hz = frequency_hz * powf(2.0f, offset_cents / 1200.0f);
modulated_hz = (uint16_t)min(shifted_hz + 0.5f, (float)UINT16_MAX);
```

| 기준 대비 습도 상승량 | 효과 세기 `strength` | 최대 음높이 편차 | A4의 출력 범위, 정수 Hz |
| ---: | ---: | ---: | ---: |
| +2%p 이하 | 0에 해당 | 0센트 | 440 Hz |
| +4%p | 약 0.33 | ±13.33센트 | 437~443 Hz |
| +5%p | 0.50 | ±20센트 | 435~445 Hz |
| +6%p | 약 0.67 | ±26.67센트 | 433~447 Hz |
| +8%p 이상 | 1.00 | ±40센트 | 430~450 Hz |

예를 들어 A4(440 Hz)를 누른 상태에서 습도가 +5%p 올랐다면 `strength = (5 − 2) / (8 − 2) = 0.5`이고 최대 편차는 ±20센트다. 난수로 `500`이 나오면 `20 × 0.5 = +10센트`가 되어 약 442.55 Hz, 반올림하면 **443 Hz**가 된다. 다음 갱신에서 `-500`이 나오면 원래 440 Hz에 -10센트를 적용하여 **437 Hz**가 된다. 매번 원래 건반 주파수를 기준으로 계산하므로 편차는 누적되지 않는다.

같은 ±40센트라도 A5(880 Hz)의 범위는 860~901 Hz다. 센트는 주파수의 비율로 계산하므로 한 옥타브 위에서는 Hz로 본 흔들림 폭도 대략 두 배가 된다.

## 5. 갱신 시점과 타이머 출력

센서 측정과 음높이 갱신은 `millis()`로 별도 관리한다. 습도 변화량은 약 2.2초 간격으로 바뀌고, 연주 중 효과가 활성화되면 같은 습도값으로도 약 40ms마다 다른 편차를 고른다. 그 사이에는 직전에 계산한 `modulated_hz`를 사용한다. [갱신 코드](src/instrument.c)

| 연주 중 상황 | 부저에 전달되는 주파수 |
| --- | --- |
| 건반을 누르지 않음 | `0`을 반환해 무음을 유지한다. |
| 습도 상승량이 +2%p 이하 | 건반의 원래 주파수를 바로 반환한다. |
| 효과가 시작되거나 활성 상태에서 음이 바뀜 | 그 루프에서 새 편차를 바로 계산한다. |
| 효과가 활성 상태이고 같은 음을 누르고 있음 | 40ms가 지나면 새 편차를 뽑고, 그 전까지 직전 주파수를 유지한다. |
| 읽기 실패가 발생함 | 그 측정부터 원래 주파수로 돌아가고, 유효한 다음 측정값으로 효과를 다시 평가한다. |

부저는 Timer1의 CTC 모드에서 비교가 일치할 때마다 D9(`OC1A`)를 토글한다. 두 번 토글하면 파형 한 주기다. `play_buzzer()`에 들어온 정수 Hz가 바뀌면 `OCR1A`를 다시 설정하고 카운터를 0부터 시작한다. Uno의 16 MHz 클록과 분주값 1에서, A4의 목표가 440 Hz일 때 `OCR1A`는 18,181이고 목표가 443 Hz로 올라가면 18,058이 된다. 비교 간격이 짧아지면서 부저 음도 높아진다. [부저 타이머 코드](src/buzz.c)
