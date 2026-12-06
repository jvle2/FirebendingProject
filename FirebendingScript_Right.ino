#include <DFRobot_LIS2DH12.h>

DFRobot_LIS2DH12 acce(&Wire, 0x18);

// --- PIN DEFINITIONS ---
const int BUTTON_PIN = 2;             // Push button between Pin 2 and GND
const int RED_LED_PIN = 4;            // Red LED = Mode 0 (SAFE / OFF)
const int BLUE_LED_PIN = 6;           // Blue LED = Mode 1 (SEMI-ARMED)
const int GREEN_LED_PIN = 5;          // Green LED = Mode 2 (ARMED / ON)
const int OUTPUT_PIN = 13;            // Buzzer / Punch output trigger pin
const int SOUND_PIN = A0;             // DFR0034 Analog Sound Sensor pin

// --- PUNCH & BUZZER TUNING ---
const float REST_GRAVITY = 960.0;     // Sensor resting gravity reading in mg
const float PUNCH_THRESHOLD = 2500.0; // Force above resting gravity needed to trigger
const unsigned long PULSE_TIME = 50;  // Output pulse duration in ms

const unsigned long BEEP_INTERVAL = 5000; // Beep every 5 seconds in Mode 1
const unsigned long BEEP_DURATION = 100;  // Buzzer chirp length (100ms)

// --- SNAP DSP TUNING (DFR0034) ---
const int SNAP_HIGH_THRESH = 160;          // Amplitude above baseline to START a sound event
const int SNAP_LOW_THRESH = 45;            // Amplitude below which sound is considered "silent" again
const unsigned long MAX_SNAP_WIDTH = 45;   // Max duration (ms) of a snap. Screams/voices exceed this!
const unsigned long MIN_SNAP_WIDTH = 2;    // Min duration (ms) to filter out electrical glitches
const unsigned long SNAP_MIN_GAP = 150;    // Min silence between Snap 1 and Snap 2 (ms)
const unsigned long SNAP_MAX_GAP = 750;    // Max silence between Snap 1 and Snap 2 (ms)

// --- SYSTEM STATES ---
int systemMode = 0;                   // 0 = OFF, 1 = SEMI-ARMED, 2 = ARMED
int lastButtonState = HIGH;
unsigned long lastDebounceTime = 0;
const unsigned long DEBOUNCE_DELAY = 50;

// Output & Buzzer Timers
unsigned long pulseStartTime = 0;
bool isFiring = false;
unsigned long lastBeepTime = 0;
bool isBeeping = false;

// --- DSP ENVELOPE & STATE VARIABLES ---
float dcBaseline = 512.0;             // Resting DC offset of DFR0034 (~2.5V = ~512)
float envelope = 0.0;                 // Smoothed peak amplitude
bool inSoundEvent = false;            // True while a sound is actively happening
bool eventDisqualified = false;       // True if current sound lasted too long (scream/clap/voice)
unsigned long eventStartTime = 0;

int validSnapCount = 0;
unsigned long lastValidSnapEnd = 0;

void updateStatusLEDs() {
  digitalWrite(RED_LED_PIN,   systemMode == 0 ? HIGH : LOW);
  digitalWrite(BLUE_LED_PIN,  systemMode == 1 ? HIGH : LOW);
  digitalWrite(GREEN_LED_PIN, systemMode == 2 ? HIGH : LOW);
}

void resetSnapDetector() {
  inSoundEvent = false;
  eventDisqualified = false;
  validSnapCount = 0;
  envelope = 0.0;
}

void resetOutputsAndTimers() {
  digitalWrite(OUTPUT_PIN, LOW);
  isFiring = false;
  isBeeping = false;
  resetSnapDetector();
}

void calibrateBaseline() {
  long sum = 0;
  for (int i = 0; i < 100; i++) {
    sum += analogRead(SOUND_PIN);
    delay(1);
  }
  dcBaseline = sum / 100.0;
}

void setup(void) {
  Serial.begin(9600); // Faster baud rate so Serial prints don't slow down audio sampling
  
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(RED_LED_PIN, OUTPUT);
  pinMode(BLUE_LED_PIN, OUTPUT);
  pinMode(GREEN_LED_PIN, OUTPUT);
  pinMode(OUTPUT_PIN, OUTPUT);

  resetOutputsAndTimers();
  updateStatusLEDs();

  calibrateBaseline();

  while (!acce.begin()) {
    Serial.println("Initialization failed, check wiring/I2C address");
    delay(1000);
  }

  acce.setRange(DFRobot_LIS2DH12::eLIS2DH12_16g);
  acce.setAcquireRate(DFRobot_LIS2DH12::eLowPower_400Hz);
  
  Serial.println("MODE 0: SAFE (Red LED ON). Press button for Semi-Armed.");
}

void loop(void) {
  unsigned long currentMillis = millis();

  // ==========================================
  // 1. CHECK BUTTON TOGGLE (0 -> 1, 1 -> 0, 2 -> 0)
  // ==========================================
  int reading = digitalRead(BUTTON_PIN);

  if (reading != lastButtonState) {
    lastDebounceTime = currentMillis;
  }

  if ((currentMillis - lastDebounceTime) > DEBOUNCE_DELAY) {
    static int stableButtonState = HIGH;
    if (reading != stableButtonState) {
      stableButtonState = reading;

      if (stableButtonState == LOW) {
        resetOutputsAndTimers();

        if (systemMode == 0) {
          calibrateBaseline(); // Re-center audio baseline upon arming
          systemMode = 1;
          lastBeepTime = currentMillis;
          Serial.println("MODE 1: SEMI-ARMED (Blue LED ON) - Snap twice to ARM.");
        } else {
          systemMode = 0;
          Serial.println("MODE 0: SAFE (Red LED ON).");
        }
        updateStatusLEDs();
      }
    }
  }
  lastButtonState = reading;

  // ==========================================
  // 2. MODE 0: SAFE STATE
  // ==========================================
  if (systemMode == 0) {
    return; 
  }

  // ==========================================
  // 3. MODE 1: SEMI-ARMED (Buzzer + Envelope DSP)
  // ==========================================
  if (systemMode == 1) {
    // A. Handle 5-second periodic beep on Pin 13
    if (!isBeeping && (currentMillis - lastBeepTime >= BEEP_INTERVAL)) {
      digitalWrite(OUTPUT_PIN, HIGH);
      isBeeping = true;
      lastBeepTime = currentMillis;
    }
    if (isBeeping && (currentMillis - lastBeepTime >= BEEP_DURATION)) {
      digitalWrite(OUTPUT_PIN, LOW);
      isBeeping = false;
    }

    // B. Self-Masking: Ignore audio while buzzer is firing + 80ms echo tail
    if (isBeeping || (currentMillis - lastBeepTime <= BEEP_DURATION + 80)) {
      resetSnapDetector();
      return;
    }

    // C. High-Speed Audio Envelope Processing
    int raw = analogRead(SOUND_PIN);

    // Slowly track DC bias only when room is quiet
    if (!inSoundEvent) {
      dcBaseline = (0.995 * dcBaseline) + (0.005 * raw);
    }

    // Rectify AC audio wave (measure magnitude away from DC center)
    float magnitude = abs(raw - dcBaseline);

    // Peak Envelope Follower: Instant attack, controlled decay (bridges AC zero-crossings)
    if (magnitude > envelope) {
      envelope = magnitude;
    } else {
      envelope *= 0.92; // Decays smoothly over ~5-10ms
    }

    // Expire first snap if user waited too long for second snap
    if (validSnapCount == 1 && !inSoundEvent && (currentMillis - lastValidSnapEnd > SNAP_MAX_GAP)) {
      validSnapCount = 0;
      Serial.println("Snap timeout - reset.");
    }

    // STATE 1: Sound rises above high threshold -> Start tracking event
    if (!inSoundEvent && envelope > SNAP_HIGH_THRESH) {
      inSoundEvent = true;
      eventDisqualified = false;
      eventStartTime = currentMillis;
    }

    // STATE 2: Sound is ongoing -> Check if it lasts too long (Scream/Voice rejection)
    if (inSoundEvent) {
      unsigned long duration = currentMillis - eventStartTime;

      if (duration > MAX_SNAP_WIDTH && !eventDisqualified) {
        eventDisqualified = true;
        validSnapCount = 0; // Wipe any previous snap; this is continuous noise
        Serial.print("Rejected sustained noise (duration ms): ");
        Serial.println(duration);
      }

      // STATE 3: Sound drops back below low threshold -> Evaluate event
      if (envelope < SNAP_LOW_THRESH) {
        inSoundEvent = false;

        if (!eventDisqualified && duration >= MIN_SNAP_WIDTH) {
          unsigned long silenceGap = currentMillis - lastValidSnapEnd;

          if (validSnapCount == 0) {
            validSnapCount = 1;
            lastValidSnapEnd = currentMillis;
            Serial.print("Valid Snap 1 (width ms): ");
            Serial.println(duration);
          } 
          else if (validSnapCount == 1) {
            if (silenceGap >= SNAP_MIN_GAP && silenceGap <= SNAP_MAX_GAP) {
              Serial.print("Valid Snap 2 (width ms): ");
              Serial.print(duration);
              Serial.println(" -> ARMED (Mode 2)!");
              
              systemMode = 2;
              resetOutputsAndTimers();
              updateStatusLEDs();
            } else {
              // Too fast (echo) or too slow -> treat this snap as the new Snap 1
              validSnapCount = 1;
              lastValidSnapEnd = currentMillis;
              Serial.println("Timing off, restarted as Snap 1.");
            }
          }
        }
      }
    }
    return;
  }

  // ==========================================
  // 4. MODE 2: ARMED STATE (400Hz Punch Detection)
  // ==========================================
  if (systemMode == 2) {
    float ax = acce.readAccX();
    float ay = acce.readAccY();
    float az = acce.readAccZ();

    float totalMag = sqrt((ax * ax) + (ay * ay) + (az * az));
    float netForce = abs(totalMag - REST_GRAVITY);

    if (netForce > PUNCH_THRESHOLD) {
      if (!isFiring) {
        Serial.print("PUNCH! mg: ");
        Serial.println(netForce);
      }
      
      digitalWrite(OUTPUT_PIN, HIGH);
      pulseStartTime = currentMillis;
      isFiring = true;
    }

    if (isFiring && (currentMillis - pulseStartTime >= PULSE_TIME)) {
      digitalWrite(OUTPUT_PIN, LOW);
      isFiring = false;
    }
  }
}
