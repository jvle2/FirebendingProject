const int SOUND_PIN = A0;

const int TRIGGER_DELTA = 30;  // Minimum jump above quiet room noise to start measuring
const int SILENCE_DELTA = 12;  // Level below which the sound is considered finished

float baseline = 512.0;
float envelope = 0.0;
float peakMagnitude = 0.0;

bool isMeasuring = false;
unsigned long pulseStartTime = 0;
unsigned long lastPulseEndTime = 0;

void setup() {
  Serial.begin(9600);
  
  long sum = 0;
  for (int i = 0; i < 100; i++) {
    sum += analogRead(SOUND_PIN);
    delay(2);
  }
  baseline = sum / 100.0;

  // Header line recognized by MATLAB
  Serial.println("START_CSV");
}

void loop() {
  unsigned long now = millis();
  int raw = analogRead(SOUND_PIN);

  if (!isMeasuring) {
    baseline = (0.995 * baseline) + (0.005 * raw);
  }

  float magnitude = abs(raw - baseline);

  if (magnitude > envelope) {
    envelope = magnitude;
  } else {
    envelope *= 0.85;
  }

  if (!isMeasuring && envelope > TRIGGER_DELTA) {
    isMeasuring = true;
    pulseStartTime = now;
    peakMagnitude = envelope;
  }

  if (isMeasuring) {
    if (envelope > peakMagnitude) {
      peakMagnitude = envelope;
    }

    if (envelope < SILENCE_DELTA) {
      isMeasuring = false;
      unsigned long pulseLength = now - pulseStartTime;
      unsigned long gapSinceLast = (lastPulseEndTime == 0) ? 0 : (pulseStartTime - lastPulseEndTime);
      lastPulseEndTime = now;

      if (pulseLength >= 1) {
        // Pure CSV format: Gap,Peak,Length
        Serial.print(gapSinceLast);
        Serial.print(",");
        Serial.print((int)peakMagnitude);
        Serial.print(",");
        Serial.println(pulseLength);
      }
    }
  }
}
