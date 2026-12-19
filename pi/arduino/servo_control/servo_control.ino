#include <Servo.h>

const uint8_t FirstPin = 22;
const uint8_t ChannelCount = 6;
const uint16_t MinPulse = 1000;
const uint16_t MaxPulse = 2000;
const unsigned long Baud = 115200;

Servo servos[ChannelCount];
bool connected = false;
char line[128];
size_t used = 0;
bool overflow = false;

// Split at one comma, keeping empty fields so we can reject them.
bool readNumber(char *&field, long &number) {
  if (!field || *field < '0' || *field > '9') {
    return false;
  }
  char *end;
  number = strtol(field, &end, 10);
  if (*end == '\0') {
    field = nullptr;
    return true;
  }
  if (*end != ',') {
    return false;
  }
  field = end + 1;
  return true;
}

bool applyFrame(char *body) {
  long sequence;
  if (!connected || !readNumber(body, sequence) || sequence > 65535L || !body) {
    return false;
  }

  uint16_t pulses[ChannelCount] = {};
  while (body) {
    long pin, pulse;
    if (!readNumber(body, pin) || !readNumber(body, pulse) ||
        pin < FirstPin || pin >= FirstPin + ChannelCount ||
        pulse < MinPulse || pulse > MaxPulse || pulses[pin - FirstPin] != 0) {
      return false;
    }
    pulses[pin - FirstPin] = pulse;
  }

  // Apply the whole frame after validation. An attached servo keeps its last pulse.
  noInterrupts();
  for (uint8_t channel = 0; channel < ChannelCount; channel++) {
    if (!pulses[channel]) {
      continue;
    }
    if (!servos[channel].attached()) {
      servos[channel].attach(FirstPin + channel);
    }
    servos[channel].writeMicroseconds(pulses[channel]);
  }
  interrupts();
  Serial.print(F("OK,"));
  Serial.println(sequence);
  return true;
}

void setup() {
  Serial.begin(Baud);
  // No servo outputs get enabled until a complete pulse command arrives.
}

void loop() {
  while (Serial.available()) {
    const char next = Serial.read();
    if (next == '\n') {
      if (used && line[used - 1] == '\r') {
        used--;
      }
      line[used] = '\0';
      if (!overflow && strcmp(line, "HELLO") == 0) {
        connected = true;
        Serial.println(F("READY,1"));
      } else if (overflow || strncmp(line, "P,", 2) != 0 || !applyFrame(line + 2)) {
        Serial.println(F("ERR,FRAME"));
      }
      used = 0;
      overflow = false;
    } else if (used < sizeof(line) - 1 && next != '\0') {
      line[used++] = next;
    } else {
      overflow = true;
    }
  }
}
