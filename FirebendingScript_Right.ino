#include <Wire.h>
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
const float REST_GRAVITY = 1000.0;        // Standard 1g in mg (auto-calibrated at startup)
const float PUNCH_THRESHOLD = 8250.0;     // Force above resting gravity needed to trigger (mg)
const int REQUIRED_CONSECUTIVE_HITS = 2;  // Must exceed threshold for 2 consecutive reads (filters jitters)
const unsigned long PULSE_TIME = 50;      // Output pulse duration in ms
const unsigned long PUNCH_COOLDOWN = 150; // Lockout after pulse ends to prevent rebound double-triggers

const unsigned long BEEP_INTERVAL = 5000; // Beep every 5 seconds in Mode 1
const unsigned long BEEP_DURATION = 100;  // Buzzer chirp length (100ms)

// --- SNAP DSP TUNING (DFR0034) ---
const int SNAP_HIGH_THRESH = 160;          // Amplitude above baseline to START a sound event
const int SNAP_LOW_THRESH = 45;            // Amplitude below which sound is considered "silent" again
const unsigned long MAX_SNAP_WIDTH = 45;   // Max duration (ms) of a snap. Screams/voices exceed this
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
unsigned long lastPunchEndTime = 0;
bool isFiring = false;
unsigned long lastBeepTime = 0;
bool isBeeping = false;

// --- ACCELEROMETER STATE ---
float calibratedGravity = REST_GRAVITY;
int consecutiveHits = 0;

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
  consecutiveHits = 0;
  resetSnapDetector();
}

void calibrateSensors() {
  // 1. Calibrate Audio DC Baseline
  long soundSum = 0;
  for (int i = 0; i < 100; i++) {
    soundSum += analogRead(SOUND_PIN);
    delay(1);
  }
  dcBaseline = soundSum / 100.0;

  // 2. Calibrate Resting Gravity
  float gravSum = 0.0;
  for (int i = 0; i < 20; i++) {
    float ax = acce.readAccX();
    float ay = acce.readAccY();
    float az = acce.readAccZ();
    gravSum += sqrt((ax * ax) + (ay * ay) + (az * az));
    delay(2);
  }
  float measuredGrav = gravSum / 20.0;
  if (measuredGrav > 800.0 && measuredGrav < 1200.0) {
    calibratedGravity = measuredGrav;
  }
}

void setup(void) {
  Serial.begin(9600);
  
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(RED_LED_PIN, OUTPUT);
  pinMode(BLUE_LED_PIN, OUTPUT);
  pinMode(GREEN_LED_PIN, OUTPUT);
  pinMode(OUTPUT_PIN, OUTPUT);

  resetOutputsAndTimers();
  updateStatusLEDs();

  Wire.begin();
  Wire.setClock(400000);

  while (!acce.begin()) {
    Serial.println("Initialization failed, check wiring/I2C address");
    delay(1000);
  }

  acce.setRange(DFRobot_LIS2DH12::eLIS2DH12_8g);
  acce.setAcquireRate(DFRobot_LIS2DH12::eLowPower_400Hz);

  calibrateSensors();
  
  Serial.print("Calibrated Gravity (mg): ");
  Serial.println(calibratedGravity);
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
          calibrateSensors();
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
    if (!isBeeping && (currentMillis - lastBeepTime >= BEEP_INTERVAL)) {
      digitalWrite(OUTPUT_PIN, HIGH);
      isBeeping = true;
      lastBeepTime = currentMillis;
    }
    if (isBeeping && (currentMillis - lastBeepTime >= BEEP_DURATION)) {
      digitalWrite(OUTPUT_PIN, LOW);
      isBeeping = false;
    }

    if (isBeeping || (currentMillis - lastBeepTime <= BEEP_DURATION + 80)) {
      resetSnapDetector();
      return;
    }

    int raw = analogRead(SOUND_PIN);

    if (!inSoundEvent) {
      dcBaseline = (0.995 * dcBaseline) + (0.005 * raw);
    }

    float magnitude = abs(raw - dcBaseline);

    if (magnitude > envelope) {
      envelope = magnitude;
    } else {
      envelope *= 0.92;
    }

    if (validSnapCount == 1 && !inSoundEvent && (currentMillis - lastValidSnapEnd > SNAP_MAX_GAP)) {
      validSnapCount = 0;
      Serial.println("Snap timeout - reset.");
    }

    if (!inSoundEvent && envelope > SNAP_HIGH_THRESH) {
      inSoundEvent = true;
      eventDisqualified = false;
      eventStartTime = currentMillis;
    }

    if (inSoundEvent) {
      unsigned long duration = currentMillis - eventStartTime;

      if (duration > MAX_SNAP_WIDTH && !eventDisqualified) {
        eventDisqualified = true;
        validSnapCount = 0;
        Serial.print("Rejected sustained noise (duration ms): ");
        Serial.println(duration);
      }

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
  // 4. MODE 2: ARMED STATE (Sustained Impulse Punch Detection)
  // ==========================================
  if (systemMode == 2) {
    if (isFiring) {
      if (currentMillis - pulseStartTime >= PULSE_TIME) {
        digitalWrite(OUTPUT_PIN, LOW);
        isFiring = false;
        lastPunchEndTime = currentMillis;
      }
      return; 
    }

    if (currentMillis - lastPunchEndTime < PUNCH_COOLDOWN) {
      return;
    }

    float ax = acce.readAccX();
    float ay = acce.readAccY();
    float az = acce.readAccZ();

    // Ignore corrupted I2C spikes outside ±8.5g
    if (abs(ax) > 8500.0 || abs(ay) > 8500.0 || abs(az) > 8500.0) {
      return;
    }

    float totalMag = sqrt((ax * ax) + (ay * ay) + (az * az));
    float netForce = abs(totalMag - calibratedGravity);

    // Track how long acceleration stays above PUNCH_THRESHOLD
    static unsigned long punchStartTime = 0;
    static bool trackingPunch = false;
    static float peakPunchForce = 0.0;
    const unsigned long MIN_PUNCH_DURATION_MS = 25; // Jitters last <10ms; real punches last 25-60ms+

    if (netForce > PUNCH_THRESHOLD) {
      if (!trackingPunch) {
        trackingPunch = true;
        punchStartTime = currentMillis;
        peakPunchForce = netForce;
      } else if (netForce > peakPunchForce) {
        peakPunchForce = netForce;
      }

      // Trigger once sustained acceleration lasts at least 25ms
      if (currentMillis - punchStartTime >= MIN_PUNCH_DURATION_MS) {
        Serial.print("REAL PUNCH! Peak Net mg: ");
        Serial.print(peakPunchForce);
        Serial.print(" | Duration ms: ");
        Serial.println(currentMillis - punchStartTime);

        digitalWrite(OUTPUT_PIN, HIGH);
        pulseStartTime = currentMillis;
        isFiring = true;
        trackingPunch = false;
        peakPunchForce = 0.0;
      }
    } else {
      // Optional debug: Uncomment the lines below to see rejected jitters & their durations!
      /*
      if (trackingPunch && (currentMillis - punchStartTime >= 2)) {
        Serial.print("Rejected jitter -> Peak mg: ");
        Serial.print(peakPunchForce);
        Serial.print(" | Duration ms: ");
        Serial.println(currentMillis - punchStartTime);
      }
      */
      trackingPunch = false;
      peakPunchForce = 0.0;
    }
  }
}
