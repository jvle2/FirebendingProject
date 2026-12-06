#include <DFRobot_LIS2DH12.h>

DFRobot_LIS2DH12 acce(&Wire, 0x18);

// --- PIN & TUNING SETTINGS ---
const int BUTTON_PIN = 2;             // Push button between Pin 2 and GND
const int RED_LED_PIN = 4;            // Red LED = Mode 0 (SAFE / OFF)
const int GREEN_LED_PIN = 5;          // Green LED = Mode 1 (ARMED / ON)
const int OUTPUT_PIN = 13;            // Punch output trigger pin

const float REST_GRAVITY = 960.0;     // Sensor resting gravity reading in mg
const float PUNCH_THRESHOLD = 2500.0; // Force above resting gravity needed to trigger
const unsigned long PULSE_TIME = 50;  // Output pulse duration in ms

// --- SYSTEM STATES ---
int systemMode = 0;                   // 0 = OFF (Safe), 1 = ON (ARMED)
int lastButtonState = HIGH;
unsigned long lastDebounceTime = 0;
const unsigned long DEBOUNCE_DELAY = 50;

unsigned long pulseStartTime = 0;
bool isFiring = false;

void updateStatusLEDs() {
  if (systemMode == 1) {
    digitalWrite(GREEN_LED_PIN, HIGH);
    digitalWrite(RED_LED_PIN, LOW);
  } else {
    digitalWrite(RED_LED_PIN, HIGH);
    digitalWrite(GREEN_LED_PIN, LOW);
  }
}

void setup(void) {
  Serial.begin(9600);
  
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(RED_LED_PIN, OUTPUT);
  pinMode(GREEN_LED_PIN, OUTPUT);
  pinMode(OUTPUT_PIN, OUTPUT);

  digitalWrite(OUTPUT_PIN, LOW);
  updateStatusLEDs(); // Turns Red LED ON immediately at boot (Mode 0)

  while (!acce.begin()) {
    Serial.println("Initialization failed, check wiring/I2C address");
    delay(1000);
  }

  acce.setRange(DFRobot_LIS2DH12::eLIS2DH12_16g);
  acce.setAcquireRate(DFRobot_LIS2DH12::eLowPower_400Hz);
  
  Serial.println("Mode 0 (SAFE) - Red LED ON. Press button to ARM.");
}

void loop(void) {
  // 1. CHECK BUTTON TOGGLE
  int reading = digitalRead(BUTTON_PIN);

  if (reading != lastButtonState) {
    lastDebounceTime = millis();
  }

  if ((millis() - lastDebounceTime) > DEBOUNCE_DELAY) {
    static int stableButtonState = HIGH;
    if (reading != stableButtonState) {
      stableButtonState = reading;

      if (stableButtonState == LOW) {
        systemMode = !systemMode; // Flip 0 <-> 1
        updateStatusLEDs();       // Switch Red/Green LEDs immediately

        if (systemMode == 1) {
          Serial.println("MODE 1: ARMED (Green LED ON)");
        } else {
          Serial.println("MODE 0: SAFE (Red LED ON)");
          digitalWrite(OUTPUT_PIN, LOW);
          isFiring = false;
        }
      }
    }
  }
  lastButtonState = reading;

  // 2. MODE 0: SAFE STATE
  if (systemMode == 0) {
    return; 
  }

  // 3. MODE 1: ARMED STATE (400Hz Punch Detection)
  float ax = acce.readAccX();
  float ay = acce.readAccY();
  float az = acce.readAccZ();

  float totalMag = sqrt((ax * ax) + (ay * ay) + (az * az));
  float netForce = abs(totalMag - REST_GRAVITY);

  if (netForce > PUNCH_THRESHOLD) {
    // Only print once when the pulse starts so 9600 baud doesn't stall the loop
    if (!isFiring) {
      Serial.print("PUNCH! mg: ");
      Serial.println(netForce);
    }
    
    digitalWrite(OUTPUT_PIN, HIGH);
    pulseStartTime = millis();
    isFiring = true;
  }

  if (isFiring && (millis() - pulseStartTime >= PULSE_TIME)) {
    digitalWrite(OUTPUT_PIN, LOW);
    isFiring = false;
  }
}
