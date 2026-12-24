const uint8_t SENSOR_START = 10;
const uint8_t SENSOR_STOP  = 9;
const unsigned long DEBOUNCE_MS = 30;

int lastStartState = HIGH;
int lastStopState  = HIGH;

bool timing = false;
unsigned long t_start = 0;
unsigned long lastChangeStart = 0;
unsigned long lastChangeStop  = 0;

void setup() {
  pinMode(SENSOR_START, INPUT_PULLUP);
  pinMode(SENSOR_STOP, INPUT_PULLUP);
  Serial.begin(115200);
  Serial.println("READY");
}

void loop() {
  unsigned long now = millis();
  int sStart = digitalRead(SENSOR_START);
  int sStop  = digitalRead(SENSOR_STOP);

  if (sStart != lastStartState) {
    if (now - lastChangeStart > DEBOUNCE_MS) {
      lastChangeStart = now;
      lastStartState = sStart;
      if (sStart == LOW) {
        if (!timing) {
          timing = true;
          t_start = millis();
          Serial.println("START");
        }
      }
    }
  }

  if (sStop != lastStopState) {
    if (now - lastChangeStop > DEBOUNCE_MS) {
      lastChangeStop = now;
      lastStopState = sStop;
      if (sStop == LOW) {
        if (timing) {
          timing = false;
          unsigned long t_end = millis();
          unsigned long elapsed = t_end - t_start;
          Serial.print("TIME=");
          Serial.print(elapsed);
          Serial.println(" ms");
          Serial.println("TRIG");
        }
      }
    }
  }
}
