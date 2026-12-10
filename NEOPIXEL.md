# 네오픽셀 음 시각화

Arduino Uno의 D12로 16픽셀 GRBW 링을 제어한다. 부저가 출력하는 음을 표시하며, C4와 C5처럼 이름이 같은 음은 옥타브에 관계없이 같은 픽셀을 사용한다. [핀 배치](PINOUT.md) · [구현 코드](src/note_ring.cpp)

## 1. 연결과 설정

| 항목 | 설정값 |
| --- | --- |
| 링의 `DIN` | Arduino Uno `D12` |
| 전원 | 링의 `5V`에 5 V 공급, 링과 Arduino의 `GND` 공통 연결 |
| 물리 픽셀 수 | `16` |
| 데이터 형식 | `NEO_GRBW + NEO_KHZ800` |
| 라이브러리 | `adafruit/Adafruit NeoPixel@1.15.5` |

라이브러리 버전은 [PlatformIO 설정](platformio.ini)에 고정되어 있다.

`main.cpp`의 `setup()`에서 `setup_note_ring()`을 한 번 호출한다. `begin()`으로 데이터 핀을 초기화하고, `clear()`로 전송 버퍼의 16개 픽셀을 모두 0으로 채운다. `show()`가 그 값을 링으로 전송하면 모든 픽셀이 꺼진 상태에서 시작한다. [초기화 코드](src/note_ring.cpp)

```cpp
void setup_note_ring(void) {
  ring.begin();
  ring.clear();
  ring.show();
}
```

## 2. 메인 루프에서 음을 전달하는 방식

메인 루프는 네오픽셀에 **`instrument.pitch_class`**를 전달한다. 이 값은 현재 눌린 건반 중 가장 높은 음의 이름(C~B)을 나타낸다. F♯4와 F♯5는 모두 `PITCH_F_SHARP`이고, 눌린 건반이 없으면 `NO_PITCH`다. [메인 루프](src/main.cpp) · [음 이름 정의](src/instrument.hpp)

```cpp
update_note_ring(instrument.pitch_class);
```

`update_note_ring()`은 전달받은 음의 픽셀을 켠다. 입력이 다른 음이나 `NO_PITCH`로 바뀌면 직전 음의 픽셀은 500 ms 동안 더 켜져 있다. [픽셀 갱신 코드](src/note_ring.cpp)

## 3. 음별 픽셀 번호와 색상

`pitch_index`는 C부터 B까지 순서대로 0~11이다. `note_pixel_index()`는 `pitch_index / 3`의 정수 몫을 더해 음 세 개마다 한 칸을 건너뛴다. 예를 들어 F♯의 음 인덱스는 6이므로 `6 + 6 / 3 = 8`번 픽셀에 표시된다. **3·7·11·15번**은 초기화 때 꺼진 상태로 유지된다. [픽셀 매핑 코드](src/note_ring.cpp)

```cpp
static uint8_t note_pixel_index(uint8_t pitch_index) {
  // Skip one physical pixel after each group of three notes.
  return pitch_index + pitch_index / NOTES_PER_GROUP;
}
```

`NOTE_COLORS`는 음 인덱스 순서대로 색상 12개를 담은 `const uint32_t` 배열이다. 새 픽셀을 켤 때 `NOTE_COLORS[pitch_class]`로 색상을 읽고, `note_pixel_index(pitch_class)`가 반환한 물리 픽셀의 버퍼에 쓴다. 색상값의 바이트 순서는 `0xWWRRGGBB`다. 예를 들어 F♯의 `0x006A050C`는 W가 0이고 RGB가 각각 106, 5, 12다. RGB 채널 값은 각각 최대 **127**이고, 흰색 채널 W는 모두 **0**이다. C~F는 빨강 계열이며, F♯부터 B까지 분홍빛을 점차 더한다. [색상 배열과 점등 코드](src/note_ring.cpp)

| 음 | 픽셀 번호 | RGB 색상 코드 | R | G | B |
| --- | ---: | --- | ---: | ---: | ---: |
| C | 0 | `#500000` | 80 | 0 | 0 |
| C♯ | 1 | `#540000` | 84 | 0 | 0 |
| D | 2 | `#590000` | 89 | 0 | 0 |
| D♯ | 4 | `#5D0001` | 93 | 0 | 1 |
| E | 5 | `#620102` | 98 | 1 | 2 |
| F | 6 | `#660204` | 102 | 2 | 4 |
| F♯ | 8 | `#6A050C` | 106 | 5 | 12 |
| G | 9 | `#6E0A17` | 110 | 10 | 23 |
| G♯ | 10 | `#721024` | 114 | 16 | 36 |
| A | 12 | `#771632` | 119 | 22 | 50 |
| A♯ | 13 | `#7B1C42` | 123 | 28 | 66 |
| B | 14 | `#7F2454` | 127 | 36 | 84 |

## 4. 점등과 500 ms 유지 로직

### 음 출력이 바뀔 때

`last_pitch_class`에는 직전 루프에서 출력한 음이 들어 있고, `pixels`는 음마다 점등 여부(`active`)와 마지막으로 음이 끝난 시각(`note_ended_at_ms`)을 보관한다. 다른 음으로 바뀌거나 `NO_PITCH`가 들어오면, 방금 끝난 음의 `note_ended_at_ms`에 현재 `millis()` 값을 기록한다. `PITCH_CLASS_COUNT`와 비교해 `NO_PITCH`를 배열 인덱스로 쓰지 않도록 한다. [음 전환 코드](src/note_ring.cpp)

```cpp
const unsigned long now = millis();
bool changed = false;

if (pitch_class != last_pitch_class) {
  if (last_pitch_class < PITCH_CLASS_COUNT) {
    pixels[last_pitch_class].note_ended_at_ms = now;
  }
  if (pitch_class < PITCH_CLASS_COUNT && !pixels[pitch_class].active) {
    pixels[pitch_class].active = true;
    ring.setPixelColor(note_pixel_index(pitch_class), NOTE_COLORS[pitch_class]);
    changed = true;
  }
  last_pitch_class = pitch_class;
}
```

새 음의 픽셀이 꺼져 있으면 색상을 써서 켠다. 유지 시간 안에 같은 음을 다시 연주하면 `active`가 이미 참이므로 켜진 상태를 그대로 사용한다. 그 음이 다시 끝나면 종료 시각을 새로 기록한다.

### 픽셀별 소등과 전송

매 루프에서 음 12개의 상태를 확인한다. 현재 출력 중인 음은 소등 검사에서 제외하므로 500 ms를 넘겨 연주해도 계속 켜져 있다. 출력이 끝난 음은 `now - pixel.note_ended_at_ms`가 `HOLD_MS`(500 ms) 이상이 되는 첫 갱신에서 꺼진다. 새 음이 켜져도 앞선 음은 자기 종료 시각을 기준으로 시간을 센다. [소등 코드](src/note_ring.cpp)

```cpp
for (uint8_t pitch_index = 0; pitch_index < PITCH_CLASS_COUNT; ++pitch_index) {
  struct pixel_state& pixel = pixels[pitch_index];
  // The currently playing note stays lit until its own hold window begins.
  if (pixel.active && pitch_index != pitch_class && now - pixel.note_ended_at_ms >= HOLD_MS) {
    pixel.active = false;
    ring.setPixelColor(note_pixel_index(pitch_index), 0);
    changed = true;
  }
}

if (changed) {
  ring.show();
}
```

`setPixelColor()`는 픽셀 버퍼를 수정한다. 한 루프에서 여러 픽셀이 바뀌어도 마지막에 `ring.show()`를 한 번 호출해 결과를 전송한다. 대기 시간은 `millis()`로 계산하므로 500 ms 동안 입력이나 부저 갱신을 멈출 필요가 없다.

## 5. 음을 바꾸고 다시 연주할 때

| 시각 | 부저 출력 변화 | 켜진 픽셀 | 타이머 동작 |
| ---: | --- | --- | --- |
| 0 ms | C 시작 | C | C를 출력하는 동안 계속 켠다. |
| 1,200 ms | C → D | C, D | C의 종료 시각을 기록한다. |
| 1,400 ms | D → 무음 | C, D | D의 종료 시각을 기록한다. |
| 1,500 ms | C 재연주 | C, D | C는 출력 중이므로 앞선 종료 시각의 소등 검사에서 제외된다. |
| 1,900 ms | C 계속 출력 | C | D가 끝난 지 500 ms가 되어 D만 꺼진다. |
| 2,000 ms | C → 무음 | C | C의 종료 시각을 2,000 ms로 갱신한다. |
| 2,500 ms | 무음 | 없음 | C가 다시 끝난 지 500 ms가 되어 C가 꺼진다. |
