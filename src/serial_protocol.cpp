#include "serial_protocol.hpp"

#include <Arduino.h>
#include <avr/pgmspace.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <util/crc16.h>

#include "proximity_led.hpp"

static const uint8_t MAX_FRAME_BYTES = 64;
static const uint8_t CRC_SUFFIX_BYTES = 5;  // Asterisk and four hex digits.
static const uint8_t RX_BYTES_PER_UPDATE = 16;
static const uint8_t CONTROL_CAPACITY = 8;
static const uint32_t APPROVAL_MS = 5000;
static const uint32_t LOG_INTERVAL_MS = 100;
static const uint32_t DETECTION_INTERVAL_MS = 65;
static const uint16_t ECHO_US_PER_CM = 58;
static const uint16_t DETECTION_ECHO_US = 50 * ECHO_US_PER_CM;
static const uint16_t MAX_DISTANCE_ECHO_US = 400 * ECHO_US_PER_CM;

enum control_kind_t : uint8_t { ACK_HELLO, ACK_LOG, ACK_DECISION, PROX_REQUEST, PROX_EXPIRED };

struct control_frame_t {
  control_kind_t kind;
  uint32_t id;
  uint16_t value;
};

static control_frame_t control_queue[CONTROL_CAPACITY];
static uint8_t control_head;
static uint8_t control_count;

static uint32_t session_id;
static uint32_t last_log_id;
static bool logging;
static bool data_pending;
static proximity_sample_t latest_sample;

static uint32_t last_proximity_id;
static uint32_t pending_approval_id;
static uint32_t approval_started_ms;
static bool approval_sent;
static uint32_t last_decision_id;
static char last_decision;
static bool target_in_range;

static bool measuring;
static uint32_t last_measurement_ms;
static uint32_t measurement_session;
static uint32_t measurement_stream;

static char rx_line[MAX_FRAME_BYTES + 2];  // Includes space for an optional CR and a NUL.
static uint8_t rx_length;
static bool discard_rx_line;

static uint16_t frame_crc(const char* bytes, uint8_t length) {
  uint16_t crc = 0xFFFF;
  for (uint8_t i = 0; i < length; ++i) {
    crc = _crc_xmodem_update(crc, bytes[i]);
  }
  return crc;
}

static bool parse_hex(const char* field, uint8_t digits, uint32_t& value) {
  value = 0;
  while (digits-- != 0) {
    const char digit = *field++;
    if (digit >= '0' && digit <= '9') {
      value = (value << 4) | (digit - '0');
    } else if (digit >= 'A' && digit <= 'F') {
      value = (value << 4) | (digit - 'A' + 10);
    } else {
      return false;
    }
  }
  return *field == '\0';
}

static bool parse_id(const char* field, uint32_t& value) {
  if (*field == '\0' || (*field == '0' && field[1] != '\0')) {
    return false;
  }
  value = 0;
  while (*field != '\0') {
    const char digit = *field++;
    if (digit < '0' || digit > '9' || value > UINT32_MAX / 10 ||
        (value == UINT32_MAX / 10 && digit > '5')) {
      return false;
    }
    value = value * 10 + (digit - '0');
  }
  return true;
}

static bool queue_control(control_kind_t kind, uint32_t id, uint16_t value = 0) {
  if (control_count == CONTROL_CAPACITY) {
    return false;
  }
  const uint8_t tail = (control_head + control_count) % CONTROL_CAPACITY;
  control_queue[tail] = {kind, id, value};
  ++control_count;
  return true;
}

static void handle_hello(uint32_t new_session) {
  if (new_session != session_id) {
    session_id = new_session;
    control_head = 0;
    control_count = 0;
    logging = false;
    last_log_id = 0;
    data_pending = false;
    last_proximity_id = 0;
    pending_approval_id = 0;
    approval_sent = false;
    last_decision_id = 0;
    target_in_range = false;
    measurement_session = 0;
  }
  if (control_count < CONTROL_CAPACITY - 1) {
    queue_control(ACK_HELLO, 0);
  }
}

static void handle_log_set(uint32_t id, bool enable) {
  if (id < last_log_id || (id == last_log_id && enable != logging)) {
    return;
  }
  if (queue_control(ACK_LOG, id, enable) && id != last_log_id) {
    last_log_id = id;
    logging = enable;
    data_pending = false;
  }
}

static bool approval_expired(uint32_t now) {
  return approval_sent && now - approval_started_ms >= APPROVAL_MS;
}

static void handle_decision(uint32_t id, char decision) {
  if (id == last_decision_id) {
    if (decision == last_decision) {
      queue_control(ACK_DECISION, id, decision);
    }
    return;
  }
  if (id != pending_approval_id || !approval_sent || approval_expired(millis()) ||
      !queue_control(ACK_DECISION, id, decision)) {
    return;
  }
  pending_approval_id = 0;
  approval_sent = false;
  last_decision_id = id;
  last_decision = decision;
  if (decision == 'O') {
    activate_proximity_led();
  }
}

static void handle_frame(uint8_t length) {
  if (length > 0 && rx_line[length - 1] == '\r') {
    --length;
  }
  if (length < CRC_SUFFIX_BYTES || length > MAX_FRAME_BYTES) {
    return;
  }
  for (uint8_t i = 0; i < length; ++i) {
    if (rx_line[i] < '!' || rx_line[i] > '~') {
      return;
    }
  }
  rx_line[length] = '\0';
  char* crc_separator = strchr(rx_line, '*');
  uint32_t received_crc;
  if (crc_separator == nullptr || !parse_hex(crc_separator + 1, 4, received_crc) ||
      frame_crc(rx_line, crc_separator - rx_line) != received_crc) {
    return;
  }
  *crc_separator = '\0';

  char* fields[5] = {rx_line};
  uint8_t count = 1;
  while (char* comma = strchr(fields[count - 1], ',')) {
    if (count == sizeof(fields) / sizeof(fields[0])) {
      return;
    }
    *comma = '\0';
    fields[count++] = comma + 1;
  }
  uint32_t frame_session;
  uint32_t id;
  if (count < 4 || strcmp_P(fields[0], PSTR("V1")) != 0 ||
      !parse_hex(fields[1], 8, frame_session) || frame_session == 0 || !parse_id(fields[3], id)) {
    return;
  }
  if (count == 4 && id == 0 && strcmp_P(fields[2], PSTR("HELLO")) == 0) {
    handle_hello(frame_session);
    return;
  }
  // Reserve space to report a proximity request or expiration even under heavy input.
  if (frame_session != session_id || id == 0 || count != 5 ||
      control_count >= CONTROL_CAPACITY - 1) {
    return;
  }
  const char* value = fields[4];
  if (strcmp_P(fields[2], PSTR("LOG_SET")) == 0) {
    if (strcmp_P(value, PSTR("ON")) == 0) {
      handle_log_set(id, true);
    } else if (strcmp_P(value, PSTR("OFF")) == 0) {
      handle_log_set(id, false);
    }
  } else if (strcmp_P(fields[2], PSTR("PROX_DEC")) == 0 &&
             (*value == 'O' || *value == 'X') && value[1] == '\0') {
    handle_decision(id, *value);
  }
}

static void read_serial_input(void) {
  for (uint8_t i = 0; i < RX_BYTES_PER_UPDATE && Serial.available() > 0; ++i) {
    const char byte = Serial.read();
    if (byte == '\n') {
      if (!discard_rx_line) {
        handle_frame(rx_length);
      }
      rx_length = 0;
      discard_rx_line = false;
    } else if (!discard_rx_line) {
      if (rx_length == MAX_FRAME_BYTES + 1) {
        discard_rx_line = true;
      } else {
        rx_line[rx_length++] = byte;
      }
    }
  }
}

static uint16_t distance_tenths(uint16_t echo_us) {
  return ((uint32_t)echo_us * 10 + ECHO_US_PER_CM / 2) / ECHO_US_PER_CM;
}

static void handle_sample(const proximity_sample_t& sample) {
  if (measurement_session != session_id) {
    return;
  }
  const bool in_range = sample.echo_us > 0 && sample.echo_us <= DETECTION_ECHO_US;
  if (session_id != 0 && in_range && !target_in_range && pending_approval_id == 0 &&
      last_proximity_id < UINT32_MAX) {
    const uint32_t id = last_proximity_id + 1;
    if (queue_control(PROX_REQUEST, id, distance_tenths(sample.echo_us))) {
      pending_approval_id = id;
      last_proximity_id = id;
    }
  }
  target_in_range = in_range;

  if (logging && measurement_stream == last_log_id) {
    latest_sample = sample;
    data_pending = true;
  }
}

static void update_measurement(uint32_t now) {
  if (measuring) {
    proximity_sample_t sample;
    if (!read_proximity_measurement(sample)) {
      return;
    }
    measuring = false;
    handle_sample(sample);
  }
  const uint32_t interval = logging ? LOG_INTERVAL_MS : DETECTION_INTERVAL_MS;
  if (now - last_measurement_ms >= interval) {
    measuring = true;
    last_measurement_ms = now;
    measurement_session = session_id;
    measurement_stream = logging ? last_log_id : 0;
    start_proximity_measurement();
  }
}

static void write_frame(PGM_P format, ...) {
  // The longest outbound frame (DATA with full-width integers) is 56 bytes with LF.
  static_assert(SERIAL_TX_BUFFER_SIZE > 56, "UART TX buffer must hold a full protocol frame");
  char frame[MAX_FRAME_BYTES + 2];
  const int prefix_bytes = snprintf_P(frame, sizeof(frame), PSTR("V1,%08lX,"),
                                      (unsigned long)session_id);
  va_list args;
  va_start(args, format);
  const int body_bytes =
      vsnprintf_P(frame + prefix_bytes, sizeof(frame) - prefix_bytes, format, args);
  va_end(args);
  const int length = prefix_bytes + body_bytes;
  if (body_bytes < 0 || length > MAX_FRAME_BYTES - CRC_SUFFIX_BYTES) {
    return;
  }
  snprintf_P(frame + length, sizeof(frame) - length, PSTR("*%04X\n"),
             (unsigned int)frame_crc(frame, length));
  Serial.write((const uint8_t*)frame, length + CRC_SUFFIX_BYTES + 1);
}

static void write_control(const control_frame_t& control) {
  const unsigned long id = control.id;
  switch (control.kind) {
    case ACK_HELLO:
      write_frame(PSTR("ACK,0,HELLO"));
      break;
    case ACK_LOG:
      write_frame(control.value ? PSTR("ACK,%lu,LOG_SET,ON") : PSTR("ACK,%lu,LOG_SET,OFF"), id);
      break;
    case ACK_DECISION:
      write_frame(PSTR("ACK,%lu,PROX_DEC,%c"), id, (int)control.value);
      break;
    case PROX_REQUEST:
      write_frame(PSTR("PROX_REQ,%lu,%u.%u"), id, (unsigned int)(control.value / 10),
                  (unsigned int)(control.value % 10));
      approval_started_ms = millis();
      approval_sent = true;
      break;
    case PROX_EXPIRED:
      write_frame(PSTR("PROX_CLOSE,%lu,EXPIRED"), id);
      break;
  }
}

static void write_sample(const proximity_sample_t& sample) {
  const unsigned long stream = last_log_id;
  const unsigned long stamp = sample.sample_ms;
  const unsigned int degrees = sample.angle_tenths / 10;
  const unsigned int tenth = sample.angle_tenths % 10;
  if (sample.echo_us == 0 || sample.echo_us > MAX_DISTANCE_ECHO_US) {
    write_frame(PSTR("DATA,%lu,%lu,%u.%u,NA"), stream, stamp, degrees, tenth);
    return;
  }
  const uint16_t distance = distance_tenths(sample.echo_us);
  write_frame(PSTR("DATA,%lu,%lu,%u.%u,%u.%u"), stream, stamp, degrees, tenth,
              (unsigned int)(distance / 10), (unsigned int)(distance % 10));
}

static void write_serial_output(void) {
  // A full frame fits without blocking. Keep at most one frame in the UART buffer
  // so a queued control packet can follow the current frame before another sample.
  if (Serial.availableForWrite() != SERIAL_TX_BUFFER_SIZE - 1) {
    return;
  }
  if (control_count > 0) {
    write_control(control_queue[control_head]);
    control_head = (control_head + 1) % CONTROL_CAPACITY;
    --control_count;
  } else if (data_pending) {
    write_sample(latest_sample);
    data_pending = false;
  }
}

void setup_serial_protocol(void) {
  Serial.begin(9600);
  last_measurement_ms = millis() - DETECTION_INTERVAL_MS;
}

void update_serial_protocol(void) {
  const uint32_t now = millis();
  if (approval_expired(now) && queue_control(PROX_EXPIRED, pending_approval_id)) {
    pending_approval_id = 0;
    approval_sent = false;
  }
  read_serial_input();
  update_measurement(millis());
  write_serial_output();
}
