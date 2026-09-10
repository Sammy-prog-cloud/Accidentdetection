#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <SoftwareSerial.h>
#include <TinyGPS++.h>

// ================= EXACT PIN CONNECTIONS FROM IMAGE =================
#define GPS_RX_PIN      3   // Arduino D3 <- GPS TX
#define GPS_TX_PIN      4   // Arduino D4 <- GPS RX
#define GSM_RX_PIN      6   // Arduino D6 <- SIM800L TX
#define GSM_TX_PIN      5   // Arduino D5 <- SIM800L RX

#define BUTTON_PIN      10  // Arduino D10
#define BUZZER_PIN      11  // Arduino D11
#define GREEN_LED_PIN   7   // Arduino D7
#define RED_LED_PIN     9   // Arduino D9

// Emergency Contact Number
const char EMERGENCY_PHONE[] = "+2348038710609";

// Settings
const int COUNTDOWN_SECONDS = 10;
const float IMPACT_THRESHOLD_MODERATE = 2.5;
const float IMPACT_THRESHOLD_SEVERE   = 4.0;
const int TILT_THRESHOLD_ANGLE        = 45;
const int MPU_ADDR = 0x68;

// ================= OBJECTS & ENUMS =================
LiquidCrystal_I2C lcd(0x27, 16, 2);
SoftwareSerial gpsSerial(GPS_RX_PIN, GPS_TX_PIN);
SoftwareSerial gsmSerial(GSM_RX_PIN, GSM_TX_PIN);
TinyGPSPlus gps;

enum Orientation { ORIENT_NORMAL, ORIENT_TILTED, ORIENT_ROLLOVER };
enum ImpactLevel { IMPACT_LOW, IMPACT_MODERATE, IMPACT_SEVERE };

Orientation currentOrientation = ORIENT_NORMAL;
ImpactLevel currentImpact = IMPACT_LOW;

float ax, ay, az;
float totalG = 1.0;
double latitude = 0.0, longitude = 0.0;
unsigned long lastGpsFixTime = 0; // Tracks age of last valid GPS coordinates

// Flash Memory Text Helpers
const __FlashStringHelper* getOrientationText(Orientation o) {
  switch (o) {
    case ORIENT_TILTED:   return F("TILTED");
    case ORIENT_ROLLOVER: return F("ROLLOVER");
    default:              return F("NORMAL");
  }
}

const __FlashStringHelper* getImpactText(ImpactLevel i) {
  switch (i) {
    case IMPACT_MODERATE: return F("MODERATE");
    case IMPACT_SEVERE:   return F("SEVERE");
    default:              return F("LOW");
  }
}

// ================= BUZZER PATTERNS =================
void buzzOnce() {
  digitalWrite(BUZZER_PIN, HIGH);
  delay(200);
  digitalWrite(BUZZER_PIN, LOW);
}

void buzzTwice() {
  digitalWrite(BUZZER_PIN, HIGH);
  delay(150);
  digitalWrite(BUZZER_PIN, LOW);
  delay(150);
  digitalWrite(BUZZER_PIN, HIGH);
  delay(150);
  digitalWrite(BUZZER_PIN, LOW);
}

// ================= HELPER FUNCTIONS FOR NETWORK CHECKING =================
bool checkNetwork() {
  gsmSerial.listen();
  gsmSerial.println(F("AT+CREG?"));
  delay(300);
  String response = "";
  while (gsmSerial.available()) {
    response += (char)gsmSerial.read();
  }
  // Registered Home (+CREG: 0,1 / 1,1) or Registered Roaming (+CREG: 0,5 / 1,5)
  if (response.indexOf("+CREG: 0,1") != -1 || response.indexOf("+CREG: 1,1") != -1 ||
      response.indexOf("+CREG: 0,5") != -1 || response.indexOf("+CREG: 1,5") != -1) {
    return true;
  }
  return false;
}

bool waitForGSMResponse(const char* expected, unsigned long timeoutMs) {
  unsigned long start = millis();
  String response = "";
  while (millis() - start < timeoutMs) {
    while (gsmSerial.available()) {
      char c = gsmSerial.read();
      response += c;
      if (response.indexOf(expected) != -1) {
        return true;
      }
    }
  }
  return false;
}

// ================= SETUP =================
void setup() {
  Serial.begin(9600);
  gpsSerial.begin(9600);
  gsmSerial.begin(9600);

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(GREEN_LED_PIN, OUTPUT);
  pinMode(RED_LED_PIN, OUTPUT);

  // Status Indicators
  digitalWrite(GREEN_LED_PIN, HIGH);
  digitalWrite(RED_LED_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);

  // Initialize LCD
  lcd.init();
  lcd.backlight();
  lcd.print(F("ACCIDENT DETECT"));
  lcd.setCursor(0, 1);
  lcd.print(F("INITIALIZING..."));

  // Initialize MPU6050
  Wire.begin();
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);

  delay(1500);
  initGSM();

  lcd.clear();
  lcd.print(F("SYSTEM READY"));
  delay(1000);
  lcd.clear();
}

// ================= MAIN LOOP =================
void loop() {
  readGPS();
  readMPU6050();
  evaluateSensors();
  updateDisplay();

  // Accident Condition Triggered
  if (currentImpact != IMPACT_LOW || currentOrientation != ORIENT_NORMAL) {
    digitalWrite(GREEN_LED_PIN, LOW);
    digitalWrite(RED_LED_PIN, HIGH);

    bool cancelled = runCountdown();
    if (!cancelled) {
      sendEmergencySMS();
      makeEmergencyCall();
    }

    // Reset indicator states after sequence completes
    digitalWrite(GREEN_LED_PIN, HIGH);
    digitalWrite(RED_LED_PIN, LOW);
    delay(3000);
    lcd.clear();
  }

  delay(100);
}

// ================= SENSOR CALCULATIONS =================
void readMPU6050() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 6, true);

  int16_t rawX = Wire.read() << 8 | Wire.read();
  int16_t rawY = Wire.read() << 8 | Wire.read();
  int16_t rawZ = Wire.read() << 8 | Wire.read();

  ax = rawX / 16384.0;
  ay = rawY / 16384.0;
  az = rawZ / 16384.0;

  totalG = sqrt(ax * ax + ay * ay + az * az);
}

void evaluateSensors() {
  if (totalG >= IMPACT_THRESHOLD_SEVERE) {
    currentImpact = IMPACT_SEVERE;
  } else if (totalG >= IMPACT_THRESHOLD_MODERATE) {
    currentImpact = IMPACT_MODERATE;
  } else {
    currentImpact = IMPACT_LOW;
  }

  float pitch = atan2(ax, sqrt(ay * ay + az * az)) * 180.0 / M_PI;
  float roll  = atan2(ay, sqrt(ax * ax + az * az)) * 180.0 / M_PI;

  if (abs(pitch) > 60 || abs(roll) > 60) {
    currentOrientation = ORIENT_ROLLOVER;
  } else if (abs(pitch) > TILT_THRESHOLD_ANGLE || abs(roll) > TILT_THRESHOLD_ANGLE) {
    currentOrientation = ORIENT_TILTED;
  } else {
    currentOrientation = ORIENT_NORMAL;
  }
}

void readGPS() {
  gpsSerial.listen();
  unsigned long start = millis();
  while (millis() - start < 150) {
    while (gpsSerial.available() > 0) {
      gps.encode(gpsSerial.read());
    }
  }

  if (gps.location.isValid()) {
    latitude = gps.location.lat();
    longitude = gps.location.lng();
    lastGpsFixTime = millis(); // Store exact time of valid fix
  }
}

// ================= COUNTDOWN =================
bool runCountdown() {
  lcd.clear();
  for (int i = COUNTDOWN_SECONDS; i > 0; i--) {
    lcd.setCursor(0, 0);
    lcd.print(F("CRASH DETECTED!"));
    lcd.setCursor(0, 1);
    lcd.print(F("CANCEL? "));
    lcd.print(i);
    lcd.print(F("s  "));

    // Intermittent alarm sound during countdown
    digitalWrite(BUZZER_PIN, HIGH);
    delay(100);
    digitalWrite(BUZZER_PIN, LOW);

    for (int j = 0; j < 9; j++) {
      if (digitalRead(BUTTON_PIN) == LOW) {
        lcd.clear();
        lcd.print(F("ALERT CANCELLED"));
        delay(2000);
        return true;
      }
      delay(100);
    }
  }
  return false;
}

// ================= GSM ALERTS =================
void initGSM() {
  gsmSerial.listen();
  gsmSerial.println(F("AT"));
  delay(500);
  gsmSerial.println(F("AT+CMGF=1"));
  delay(500);
}

void sendEmergencySMS() {
  // PERSISTENT NETWORK SEARCH: Retries indefinitely until cellular connection is re-established
  while (!checkNetwork()) {
    lcd.clear();
    lcd.print(F("NO GSM SIGNAL!"));
    lcd.setCursor(0, 1);
    lcd.print(F("SEARCHING NET..."));
    
    // Continue background GPS updates while waiting for GSM connection
    readGPS();
    
    delay(2000);
  }

  buzzOnce(); // Buzz before starting SMS

  gsmSerial.listen();
  lcd.clear();
  lcd.print(F("SENDING SMS..."));

  gsmSerial.print(F("AT+CMGS=\""));
  gsmSerial.print(EMERGENCY_PHONE);
  gsmSerial.println(F("\""));
  delay(1000);

  gsmSerial.print(F("ACCIDENT ALERT!\nImpact: "));
  gsmSerial.println(getImpactText(currentImpact));
  gsmSerial.print(F("Status: "));
  gsmSerial.println(getOrientationText(currentOrientation));
  gsmSerial.print(F("G-Force: "));
  gsmSerial.print(totalG, 2);
  gsmSerial.println(F(" G"));

  if (latitude != 0.0 && longitude != 0.0) {
    gsmSerial.print(F("Location: https://maps.google.com/?q="));
    gsmSerial.print(latitude, 6);
    gsmSerial.print(F(","));
    gsmSerial.print(longitude, 6);

    // If live GPS signal is temporarily lost, append age of last valid fix
    if (!gps.location.isValid() && lastGpsFixTime > 0) {
      unsigned long ageSec = (millis() - lastGpsFixTime) / 1000;
      gsmSerial.print(F(" (Last fix: "));
      gsmSerial.print(ageSec);
      gsmSerial.print(F("s ago)"));
    }
    gsmSerial.println();
  } else {
    gsmSerial.println(F("Location: GPS searching..."));
  }

  gsmSerial.write(26); // ASCII Ctrl+Z

  // Wait up to 10s for SIM800L acknowledgment
  if (waitForGSMResponse("OK", 10000)) {
    lcd.clear();
    lcd.print(F("SMS SENT!"));
    buzzTwice(); // Buzz after successful transmit
  } else {
    lcd.clear();
    lcd.print(F("SMS FAILED!"));
  }
  delay(1000);
}

void makeEmergencyCall() {
  // Ensure network signal is still established prior to dialing
  while (!checkNetwork()) {
    lcd.clear();
    lcd.print(F("NO GSM SIGNAL!"));
    lcd.setCursor(0, 1);
    lcd.print(F("SEARCHING NET..."));
    delay(2000);
  }

  buzzOnce(); // Buzz before starting call

  gsmSerial.listen();
  lcd.clear();
  lcd.print(F("CALLING..."));

  gsmSerial.print(F("ATD"));
  gsmSerial.print(EMERGENCY_PHONE);
  gsmSerial.println(F(";"));
  
  delay(15000); // Ringing duration
  gsmSerial.println(F("ATH")); // Hang up
  
  lcd.clear();
  lcd.print(F("CALL ENDED"));

  buzzTwice(); // Buzz after call completes
  delay(1000);
}

// ================= LCD DISPLAY UPDATE =================
void updateDisplay() {
  lcd.setCursor(0, 0);
  lcd.print(F("G:"));
  lcd.print(totalG, 1);
  lcd.print(F(" "));
  lcd.print(getOrientationText(currentOrientation));
  lcd.print(F("    "));

  lcd.setCursor(0, 1);
  if (latitude != 0.0) {
    if (gps.location.isValid()) {
      lcd.print(F("GPS: LOCKED    "));
    } else {
      lcd.print(F("GPS: LAST KNOWN"));
    }
  } else {
    lcd.print(F("GPS: SEARCHING "));
  }
}