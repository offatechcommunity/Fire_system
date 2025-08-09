/*
 * Project 13: Fire Safety Monitor
 * Level: MEDIUM
 * 
 * Components: Flame sensor module, Temperature sensor, Active buzzer, RGB LED, 5V relay module
 * Skills: Safety systems, emergency protocols
 * 
 * Description: Detect fire conditions using flame and temperature sensors, trigger
 * alarms and safety shutoffs.
 * Learning Goals: Safety engineering, emergency response systems, relay control
 * 
 * Connections:
 * Flame Sensor Digital -> Pin 12
 * Flame Sensor Analog -> Pin A8
 * Temperature Sensor -> Pin A0
 * Active Buzzer -> Pin 9
 * RGB LED R -> Pin 3 (PWM)
 * RGB LED G -> Pin 5 (PWM)
 * RGB LED B -> Pin 6 (PWM)
 * 5V Relay -> Pin 8 (Emergency shutoff)
 * All VCC -> 5V, All GND -> GND
 */

// Pin definitions
#define FLAME_SENSOR_DIGITAL 12
#define FLAME_SENSOR_ANALOG A8
#define TEMP_SENSOR A0
#define ACTIVE_BUZZER 9
#define RGB_LED_R 3
#define RGB_LED_G 5
#define RGB_LED_B 6
#define EMERGENCY_RELAY 8

// Safety thresholds
#define TEMP_WARNING_THRESHOLD 35.0     // °C - Temperature warning
#define TEMP_DANGER_THRESHOLD 45.0      // °C - Temperature danger
#define TEMP_CRITICAL_THRESHOLD 60.0    // °C - Critical temperature
#define FLAME_ANALOG_THRESHOLD 400      // Analog flame detection threshold
#define TEMP_RISE_RATE_THRESHOLD 5.0    // °C/minute - Rapid temperature rise

// System states
enum FireSafetyState {
  NORMAL,
  WARNING,
  DANGER,
  CRITICAL,
  EMERGENCY_SHUTDOWN
};

FireSafetyState currentState = NORMAL;
String stateNames[] = {"NORMAL", "WARNING", "DANGER", "CRITICAL", "EMERGENCY"};

// Sensor readings
bool flameDetectedDigital = false;
int flameIntensityAnalog = 0;
float currentTemperature = 0.0;
float lastTemperature = 0.0;
float temperatureRiseRate = 0.0;

// Temperature history for trend analysis
float tempHistory[10];
int tempHistoryIndex = 0;
unsigned long lastTempReading = 0;

// Alert and safety systems
bool alarmActive = false;
bool emergencyShutoffActive = false;
unsigned long alarmStartTime = 0;
unsigned long lastAlertSound = 0;
unsigned long alertSoundInterval = 1000;

// Statistics and monitoring
int totalWarnings = 0;
int totalDangerAlerts = 0;
int totalCriticalAlerts = 0;
int totalEmergencyShutoffs = 0;
float maxTemperatureRecorded = 0.0;
int maxFlameIntensity = 0;
unsigned long totalAlarmTime = 0;
unsigned long systemStartTime = 0;

void setup() {
  Serial.begin(9600);
  Serial.println("=== Fire Safety Monitor System ===");
  
  // Initialize pins
  pinMode(FLAME_SENSOR_DIGITAL, INPUT);
  pinMode(ACTIVE_BUZZER, OUTPUT);
  pinMode(RGB_LED_R, OUTPUT);
  pinMode(RGB_LED_G, OUTPUT);
  pinMode(RGB_LED_B, OUTPUT);
  pinMode(EMERGENCY_RELAY, OUTPUT);
  
  // Initialize outputs (safety off)
  digitalWrite(ACTIVE_BUZZER, LOW);
  digitalWrite(EMERGENCY_RELAY, LOW);  // Relay normally closed for safety
  setStatusColor(0, 0, 0);
  
  // Initialize temperature history
  for(int i = 0; i < 10; i++) {
    tempHistory[i] = 20.0;  // Initialize to room temperature
  }
  
  systemStartTime = millis();
  
  Serial.println("Fire Safety Monitoring System Initializing...");
  Serial.println("SAFETY THRESHOLDS:");
  Serial.print("- Temperature Warning: ");
  Serial.print(TEMP_WARNING_THRESHOLD);
  Serial.println("°C");
  Serial.print("- Temperature Danger: ");
  Serial.print(TEMP_DANGER_THRESHOLD);
  Serial.println("°C");
  Serial.print("- Temperature Critical: ");
  Serial.print(TEMP_CRITICAL_THRESHOLD);
  Serial.println("°C");
  Serial.print("- Flame Detection Threshold: ");
  Serial.println(FLAME_ANALOG_THRESHOLD);
  Serial.print("- Temperature Rise Rate Alert: ");
  Serial.print(TEMP_RISE_RATE_THRESHOLD);
  Serial.println("°C/min");
  Serial.println();
  
  // System self-test
  performSystemSelfTest();
  
  Serial.println("=== FIRE SAFETY MONITORING ACTIVE ===");
  Serial.println("Temp | Flame | Rise Rate | State    | Relay | Warnings | Status");
  Serial.println("-----|-------|-----------|----------|-------|----------|--------");
}

void loop() {
  // Read all sensors
  readSensors();
  
  // Analyze fire conditions
  analyzeSafetyConditions();
  
  // Update safety state
  updateSafetyState();
  
  // Control safety systems
  controlSafetySystems();
  
  // Update visual indicators
  updateStatusDisplay();
  
  // Display monitoring data
  displayMonitoringData();
  
  // Log temperature history
  logTemperatureHistory();
  
  delay(1000);  // Update every second
}

// Function to perform system self-test
void performSystemSelfTest() {
  Serial.println("Performing system self-test...");
  
  // Test status LEDs
  Serial.println("Testing status indicators...");
  setStatusColor(255, 0, 0);    // Red
  delay(500);
  setStatusColor(255, 255, 0);  // Yellow
  delay(500);
  setStatusColor(0, 255, 0);    // Green
  delay(500);
  setStatusColor(0, 0, 0);      // Off
  
  // Test alarm
  Serial.println("Testing alarm system...");
  digitalWrite(ACTIVE_BUZZER, HIGH);
  delay(500);
  digitalWrite(ACTIVE_BUZZER, LOW);
  
  // Test emergency relay
  Serial.println("Testing emergency relay...");
  digitalWrite(EMERGENCY_RELAY, HIGH);
  delay(200);
  digitalWrite(EMERGENCY_RELAY, LOW);
  
  // Read initial sensor values
  Serial.println("Reading initial sensor values...");
  currentTemperature = readTemperature();
  flameIntensityAnalog = analogRead(FLAME_SENSOR_ANALOG);
  flameDetectedDigital = !digitalRead(FLAME_SENSOR_DIGITAL);
  
  Serial.print("Initial temperature: ");
  Serial.print(currentTemperature, 1);
  Serial.println("°C");
  Serial.print("Initial flame reading: ");
  Serial.println(flameIntensityAnalog);
  
  Serial.println("Self-test complete. System ready.");
  Serial.println();
}

// Function to read all sensors
void readSensors() {
  // Read temperature
  lastTemperature = currentTemperature;
  currentTemperature = readTemperature();
  
  // Read flame sensors
  flameDetectedDigital = !digitalRead(FLAME_SENSOR_DIGITAL);  // Inverted logic
  flameIntensityAnalog = analogRead(FLAME_SENSOR_ANALOG);
  
  // Update maximum readings
  if (currentTemperature > maxTemperatureRecorded) {
    maxTemperatureRecorded = currentTemperature;
  }
  if (flameIntensityAnalog > maxFlameIntensity) {
    maxFlameIntensity = flameIntensityAnalog;
  }
}

// Function to read temperature sensor
float readTemperature() {
  int analogReading = analogRead(TEMP_SENSOR);
  float voltage = analogReading * (5.0 / 1023.0);
  return voltage * 100.0;  // LM35 conversion: 10mV per °C
}

// Function to analyze safety conditions
void analyzeSafetyConditions() {
  // Calculate temperature rise rate
  static unsigned long lastRateCalculation = 0;
  if (millis() - lastRateCalculation >= 60000) {  // Calculate every minute
    if (lastRateCalculation > 0) {
      float timeDelta = (millis() - lastRateCalculation) / 60000.0;  // Minutes
      temperatureRiseRate = (currentTemperature - lastTemperature) / timeDelta;
    }
    lastRateCalculation = millis();
  }
  
  // Check for rapid temperature rise
  if (temperatureRiseRate > TEMP_RISE_RATE_THRESHOLD) {
    Serial.print("*** RAPID TEMPERATURE RISE: ");
    Serial.print(temperatureRiseRate, 1);
    Serial.println("°C/min ***");
  }
}

// Function to update safety state based on conditions
void updateSafetyState() {
  FireSafetyState newState = NORMAL;
  
  // Determine state based on conditions (most critical takes precedence)
  
  // Emergency conditions
  if (currentTemperature >= TEMP_CRITICAL_THRESHOLD || 
      (flameDetectedDigital && flameIntensityAnalog > 700) ||
      temperatureRiseRate > TEMP_RISE_RATE_THRESHOLD * 2) {
    newState = EMERGENCY_SHUTDOWN;
  }
  // Critical conditions
  else if (currentTemperature >= TEMP_DANGER_THRESHOLD || 
           (flameDetectedDigital && flameIntensityAnalog > 600)) {
    newState = CRITICAL;
  }
  // Danger conditions
  else if (currentTemperature >= TEMP_WARNING_THRESHOLD || 
           flameIntensityAnalog > FLAME_ANALOG_THRESHOLD ||
           temperatureRiseRate > TEMP_RISE_RATE_THRESHOLD) {
    newState = DANGER;
  }
  // Warning conditions
  else if (currentTemperature >= TEMP_WARNING_THRESHOLD - 5.0 || 
           flameIntensityAnalog > FLAME_ANALOG_THRESHOLD / 2) {
    newState = WARNING;
  }
  
  // State change handling
  if (newState != currentState) {
    FireSafetyState oldState = currentState;
    currentState = newState;
    
    Serial.print("*** SAFETY STATE CHANGE: ");
    Serial.print(stateNames[oldState]);
    Serial.print(" -> ");
    Serial.print(stateNames[newState]);
    Serial.println(" ***");
    
    // Update statistics
    switch(newState) {
      case WARNING:
        totalWarnings++;
        break;
      case DANGER:
        totalDangerAlerts++;
        break;
      case CRITICAL:
        totalCriticalAlerts++;
        break;
      case EMERGENCY_SHUTDOWN:
        totalEmergencyShutoffs++;
        Serial.println("!!! EMERGENCY SHUTDOWN ACTIVATED !!!");
        break;
    }
    
    // Handle alarm activation/deactivation
    if (newState >= DANGER && !alarmActive) {
      alarmActive = true;
      alarmStartTime = millis();
      Serial.println("*** FIRE ALARM ACTIVATED ***");
    } else if (newState < DANGER && alarmActive) {
      alarmActive = false;
      totalAlarmTime += (millis() - alarmStartTime);
      Serial.println("*** FIRE ALARM DEACTIVATED ***");
    }
  }
}

// Function to control safety systems
void controlSafetySystems() {
  // Emergency shutdown relay
  if (currentState == EMERGENCY_SHUTDOWN) {
    if (!emergencyShutoffActive) {
      digitalWrite(EMERGENCY_RELAY, HIGH);  // Activate emergency shutoff
      emergencyShutoffActive = true;
      Serial.println("!!! EMERGENCY SYSTEMS ACTIVATED !!!");
    }
  } else if (emergencyShutoffActive && currentState <= WARNING) {
    // Only deactivate if conditions have improved significantly
    digitalWrite(EMERGENCY_RELAY, LOW);
    emergencyShutoffActive = false;
    Serial.println("Emergency systems deactivated - conditions improved");
  }
  
  // Alarm sound control
  if (alarmActive && (millis() - lastAlertSound >= alertSoundInterval)) {
    triggerAlarm();
    lastAlertSound = millis();
    
    // Adjust alarm frequency based on severity
    switch(currentState) {
      case DANGER:
        alertSoundInterval = 2000;  // Every 2 seconds
        break;
      case CRITICAL:
        alertSoundInterval = 1000;  // Every second
        break;
      case EMERGENCY_SHUTDOWN:
        alertSoundInterval = 500;   // Every 0.5 seconds
        break;
    }
  }
}

// Function to trigger alarm based on current state
void triggerAlarm() {
  switch(currentState) {
    case DANGER:
      // Moderate alarm - 3 beeps
      for(int i = 0; i < 3; i++) {
        digitalWrite(ACTIVE_BUZZER, HIGH);
        delay(200);
        digitalWrite(ACTIVE_BUZZER, LOW);
        delay(100);
      }
      break;
      
    case CRITICAL:
      // Urgent alarm - continuous tone
      digitalWrite(ACTIVE_BUZZER, HIGH);
      delay(1000);
      digitalWrite(ACTIVE_BUZZER, LOW);
      break;
      
    case EMERGENCY_SHUTDOWN:
      // Emergency alarm - rapid pulses
      for(int i = 0; i < 5; i++) {
        digitalWrite(ACTIVE_BUZZER, HIGH);
        delay(100);
        digitalWrite(ACTIVE_BUZZER, LOW);
        delay(100);
      }
      break;
  }
}

// Function to update status display
void updateStatusDisplay() {
  switch(currentState) {
    case NORMAL:
      setStatusColor(0, 255, 0);    // Green - all clear
      break;
      
    case WARNING:
      // Slow blinking yellow
      static unsigned long lastWarningBlink = 0;
      if (millis() - lastWarningBlink > 1000) {
        static bool warningState = false;
        setStatusColor(warningState ? 255 : 0, warningState ? 255 : 0, 0);
        warningState = !warningState;
        lastWarningBlink = millis();
      }
      break;
      
    case DANGER:
      setStatusColor(255, 165, 0);  // Orange - danger
      break;
      
    case CRITICAL:
      // Blinking red
      static unsigned long lastCriticalBlink = 0;
      if (millis() - lastCriticalBlink > 500) {
        static bool criticalState = false;
        setStatusColor(criticalState ? 255 : 0, 0, 0);
        criticalState = !criticalState;
        lastCriticalBlink = millis();
      }
      break;
      
    case EMERGENCY_SHUTDOWN:
      // Fast blinking bright red
      static unsigned long lastEmergencyBlink = 0;
      if (millis() - lastEmergencyBlink > 200) {
        static bool emergencyState = false;
        setStatusColor(emergencyState ? 255 : 100, 0, 0);
        emergencyState = !emergencyState;
        lastEmergencyBlink = millis();
      }
      break;
  }
}

// Function to set status LED color
void setStatusColor(int red, int green, int blue) {
  analogWrite(RGB_LED_R, red);
  analogWrite(RGB_LED_G, green);
  analogWrite(RGB_LED_B, blue);
}

// Function to display monitoring data
void displayMonitoringData() {
  static unsigned long lastDisplay = 0;
  
  if (millis() - lastDisplay >= 3000) {  // Update every 3 seconds
    
    // Temperature
    Serial.print(currentTemperature, 1);
    if (currentTemperature < 10.0) Serial.print(" ");
    Serial.print(" | ");
    
    // Flame readings
    if (flameDetectedDigital) {
      Serial.print("  ON/");
    } else {
      Serial.print(" OFF/");
    }
    Serial.print(flameIntensityAnalog);
    if (flameIntensityAnalog < 100) Serial.print(" ");
    if (flameIntensityAnalog < 10) Serial.print(" ");
    Serial.print(" | ");
    
    // Temperature rise rate
    Serial.print("    ");
    if (temperatureRiseRate >= 0) Serial.print("+");
    Serial.print(temperatureRiseRate, 1);
    Serial.print("    | ");
    
    // Current state
    Serial.print(stateNames[currentState]);
    for(int i = stateNames[currentState].length(); i < 8; i++) {
      Serial.print(" ");
    }
    Serial.print(" | ");
    
    // Emergency relay status
    Serial.print(emergencyShutoffActive ? " ON  " : " OFF ");
    Serial.print(" | ");
    
    // Total warnings
    Serial.print("    ");
    if (totalWarnings < 10) Serial.print(" ");
    Serial.print(totalWarnings);
    Serial.print("   | ");
    
    // System status
    if (currentState == EMERGENCY_SHUTDOWN) {
      Serial.println("EMERGENCY!");
    } else if (currentState >= CRITICAL) {
      Serial.println("CRITICAL");
    } else if (currentState >= DANGER) {
      Serial.println("FIRE RISK");
    } else if (currentState >= WARNING) {
      Serial.println("CAUTION");
    } else {
      Serial.println("SAFE");
    }
    
    lastDisplay = millis();
  }
}

// Function to log temperature history
void logTemperatureHistory() {
  static unsigned long lastLog = 0;
  
  if (millis() - lastLog >= 60000) {  // Log every minute
    tempHistory[tempHistoryIndex] = currentTemperature;
    tempHistoryIndex = (tempHistoryIndex + 1) % 10;
    lastLog = millis();
  }
}