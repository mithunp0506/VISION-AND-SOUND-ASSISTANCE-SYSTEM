/*
  Obstacle and Sound Alert Aid - Advanced Version
  Board: Arduino Nano (ATmega328P)

  This is an extended version of main/main.ino. It uses the same hardware
  and the same pin connections, but adds:

    - Median filtering of ultrasonic readings (removes random spikes)
    - Three obstacle zones with different alert patterns
        FAR  zone -> slow beeps
        MID  zone -> fast beeps
        NEAR zone -> continuous alert
    - Zone hysteresis so the alert does not flicker at a boundary
    - Sound alert with a hold time and its own double-pulse pattern
    - Non-blocking timing with millis() (no delay() in the main loop)
    - Alert modes: BOTH, OBSTACLE only, SOUND only
    - Serial command interface (type "help" in the Serial Monitor)
    - Buzzer / motor mute options
    - Startup self-test of the buzzer and vibration motor
    - Possible-sensor-fault warning when no echo is received for a long time
    - Optional mode button on D7 (disabled by default)

  Connections (same as main.ino):
    HC-SR04 TRIG           -> D2
    HC-SR04 ECHO           -> D3
    Sound sensor DO        -> D4
    Active buzzer control  -> D5
    Vibration motor driver -> D6 (through a 1k resistor to the transistor base)
    Optional mode button   -> D7 and GND (set USE_MODE_BUTTON to 1)

  IMPORTANT:
  - Drive the vibration motor through a transistor/MOSFET with a flyback diode.
  - Never power a motor directly from an Arduino I/O pin.
  - Serial Monitor settings: 9600 baud, "Newline" line ending.
*/

#include <string.h>
#include <stdlib.h>

// ---------------------------------------------------------------------------
// Pin definitions
// ---------------------------------------------------------------------------
const byte TRIG_PIN         = 2;
const byte ECHO_PIN         = 3;
const byte SOUND_PIN        = 4;
const byte BUZZER_PIN       = 5;
const byte MOTOR_DRIVER_PIN = 6;
const byte MODE_BUTTON_PIN  = 7;

// Set to 1 if you add a push button between D7 and GND to change modes.
#define USE_MODE_BUTTON 0

// ---------------------------------------------------------------------------
// Settings you may want to change
// ---------------------------------------------------------------------------

// Many sound sensor modules pull DO LOW when sound crosses the threshold.
// Change LOW to HIGH if your module gives the opposite logic.
const byte SOUND_ACTIVE_STATE = LOW;

// Outer obstacle alert range in centimetres (can be changed at runtime).
const float DEFAULT_RANGE_CM = 50.0f;
const float MIN_RANGE_CM     = 10.0f;
const float MAX_RANGE_CM     = 300.0f;

// Zone limits as a fraction of the alert range.
// With the default 50 cm range: NEAR <= 20 cm, MID <= 35 cm, FAR <= 50 cm.
const float NEAR_FRACTION = 0.40f;
const float MID_FRACTION  = 0.70f;

// Extra distance needed to leave a zone (prevents flicker at boundaries).
const float ZONE_HYSTERESIS_CM = 3.0f;

// Ultrasonic timing.
const unsigned long ECHO_TIMEOUT_US     = 30000UL; // about 5 m
const unsigned long MEASURE_INTERVAL_MS = 60UL;    // gap between measurements

// Median filter.
const byte MEDIAN_WINDOW      = 5; // number of recent readings kept
const byte MIN_VALID_SAMPLES  = 2; // valid readings needed to trust the median

// Sound alert: how long the alert stays on after the last detected sound.
const unsigned long SOUND_HOLD_MS = 1200UL;

// Possible sensor fault: no echo at all for this long.
const unsigned long NO_ECHO_WARNING_MS = 15000UL;

// Alert pattern timing (milliseconds).
const unsigned int SLOW_PERIOD_MS   = 800;
const unsigned int SLOW_ON_MS       = 200;
const unsigned int FAST_PERIOD_MS   = 300;
const unsigned int FAST_ON_MS       = 150;
const unsigned int SOUND_PERIOD_MS  = 1000;
const unsigned int SOUND_PULSE1_END = 150;  // first pulse: 0 - 150 ms
const unsigned int SOUND_PULSE2_BEG = 300;  // second pulse: 300 - 450 ms
const unsigned int SOUND_PULSE2_END = 450;

// Serial output.
const unsigned long DEBUG_INTERVAL_MS = 250UL;
const byte COMMAND_BUFFER_SIZE = 32;

// Button debounce (only used when USE_MODE_BUTTON is 1).
const unsigned long BUTTON_DEBOUNCE_MS = 50UL;

// ---------------------------------------------------------------------------
// Types
// ---------------------------------------------------------------------------
enum AlertMode : byte {
  MODE_BOTH,
  MODE_OBSTACLE_ONLY,
  MODE_SOUND_ONLY
};

enum Zone : byte {
  ZONE_CLEAR,
  ZONE_FAR,
  ZONE_MID,
  ZONE_NEAR
};

enum Pattern : byte {
  PATTERN_OFF,
  PATTERN_SLOW,
  PATTERN_FAST,
  PATTERN_CONTINUOUS,
  PATTERN_SOUND
};

// ---------------------------------------------------------------------------
// Global state
// ---------------------------------------------------------------------------

// Configuration that can change while running.
AlertMode alertMode    = MODE_BOTH;
float alertRangeCm     = DEFAULT_RANGE_CM;
bool buzzerMuted       = false;
bool motorMuted        = false;
bool debugEnabled      = true;

// Distance measurement.
float samples[MEDIAN_WINDOW];
byte sampleIndex       = 0;
byte sampleCount       = 0;
float filteredDistance = -1.0f; // -1 means "no valid distance"
Zone currentZone       = ZONE_CLEAR;
unsigned long lastMeasureMs = 0;
unsigned long lastEchoMs    = 0;
bool noEchoWarned      = false;

// Sound detection.
bool soundRawPrev      = false;
bool soundActive       = false;
bool soundEverSeen     = false;
unsigned long soundLastSeenMs = 0;

// Alert output.
Pattern currentPattern = PATTERN_OFF;
unsigned long patternStartMs = 0;
bool outputsOn         = false;

// Statistics.
unsigned long soundEventCount    = 0;
unsigned long obstacleEventCount = 0;
unsigned long alertTotalMs       = 0;
unsigned long lastAlertTickMs    = 0;

// Serial command buffer.
char commandBuffer[COMMAND_BUFFER_SIZE];
byte commandLength = 0;

// Timing for debug output.
unsigned long lastDebugMs = 0;

// Button state.
bool buttonLastReading = HIGH;
bool buttonStable      = HIGH;
unsigned long buttonChangedMs = 0;

// ---------------------------------------------------------------------------
// Name helpers (for readable serial output)
// ---------------------------------------------------------------------------
const __FlashStringHelper* modeName(AlertMode m) {
  switch (m) {
    case MODE_BOTH:          return F("BOTH");
    case MODE_OBSTACLE_ONLY: return F("OBSTACLE ONLY");
    case MODE_SOUND_ONLY:    return F("SOUND ONLY");
  }
  return F("?");
}

const __FlashStringHelper* zoneName(Zone z) {
  switch (z) {
    case ZONE_CLEAR: return F("CLEAR");
    case ZONE_FAR:   return F("FAR");
    case ZONE_MID:   return F("MID");
    case ZONE_NEAR:  return F("NEAR");
  }
  return F("?");
}

const __FlashStringHelper* patternName(Pattern p) {
  switch (p) {
    case PATTERN_OFF:        return F("OFF");
    case PATTERN_SLOW:       return F("SLOW");
    case PATTERN_FAST:       return F("FAST");
    case PATTERN_CONTINUOUS: return F("CONTINUOUS");
    case PATTERN_SOUND:      return F("SOUND");
  }
  return F("?");
}

// ---------------------------------------------------------------------------
// Output control
// ---------------------------------------------------------------------------

// Turns the buzzer and motor on or off, respecting the mute settings.
void driveOutputs(bool on) {
  outputsOn = on;
  digitalWrite(BUZZER_PIN, (on && !buzzerMuted) ? HIGH : LOW);
  digitalWrite(MOTOR_DRIVER_PIN, (on && !motorMuted) ? HIGH : LOW);
}

// ---------------------------------------------------------------------------
// Ultrasonic distance measurement
// ---------------------------------------------------------------------------

// Takes one raw reading. Returns distance in cm, or -1 if no echo arrived.
float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);

  if (duration == 0) {
    return -1.0f; // no valid echo
  }

  // Speed of sound is about 0.0343 cm per microsecond; the pulse covers
  // the trip to the object and back, so divide by 2.
  return (duration * 0.0343f) / 2.0f;
}

// Stores a reading in the circular buffer.
void pushSample(float value) {
  samples[sampleIndex] = value;
  sampleIndex = (sampleIndex + 1) % MEDIAN_WINDOW;
  if (sampleCount < MEDIAN_WINDOW) {
    sampleCount++;
  }
}

// Returns the median of the valid readings, or -1 if there are too few.
float medianDistance() {
  float valid[MEDIAN_WINDOW];
  byte n = 0;

  for (byte i = 0; i < sampleCount; i++) {
    if (samples[i] >= 0.0f) {
      valid[n++] = samples[i];
    }
  }

  if (n < MIN_VALID_SAMPLES) {
    return -1.0f;
  }

  // Insertion sort (the array is tiny).
  for (byte i = 1; i < n; i++) {
    float key = valid[i];
    int8_t j = (int8_t)i - 1;
    while (j >= 0 && valid[j] > key) {
      valid[j + 1] = valid[j];
      j--;
    }
    valid[j + 1] = key;
  }

  return valid[n / 2];
}

// Works out the obstacle zone. If the object was already in a closer zone,
// it must move a little further away before the zone is considered left.
Zone computeZone(float distanceCm, Zone previous) {
  if (distanceCm < 0.0f) {
    return ZONE_CLEAR;
  }

  float nearLimit = alertRangeCm * NEAR_FRACTION;
  float midLimit  = alertRangeCm * MID_FRACTION;
  float farLimit  = alertRangeCm;

  if (previous == ZONE_NEAR) nearLimit += ZONE_HYSTERESIS_CM;
  if (previous >= ZONE_MID)  midLimit  += ZONE_HYSTERESIS_CM;
  if (previous >= ZONE_FAR)  farLimit  += ZONE_HYSTERESIS_CM;

  if (distanceCm <= nearLimit) return ZONE_NEAR;
  if (distanceCm <= midLimit)  return ZONE_MID;
  if (distanceCm <= farLimit)  return ZONE_FAR;
  return ZONE_CLEAR;
}

// Called every loop; measures only when the interval has passed.
void updateDistance(unsigned long now) {
  if (now - lastMeasureMs < MEASURE_INTERVAL_MS) {
    return;
  }
  lastMeasureMs = now;

  float reading = readDistanceCm();
  pushSample(reading);

  if (reading >= 0.0f) {
    lastEchoMs = now;
    noEchoWarned = false;
  } else if (!noEchoWarned && (now - lastEchoMs >= NO_ECHO_WARNING_MS)) {
    noEchoWarned = true;
    Serial.println(F("WARNING: no echo for a long time. Check the HC-SR04 wiring."));
  }

  filteredDistance = medianDistance();

  Zone newZone = computeZone(filteredDistance, currentZone);
  if (newZone != currentZone) {
    // Count one obstacle event each time an object enters the alert range.
    if (currentZone == ZONE_CLEAR && newZone != ZONE_CLEAR) {
      obstacleEventCount++;
    }
    currentZone = newZone;
  }
}

// ---------------------------------------------------------------------------
// Sound detection
// ---------------------------------------------------------------------------

void updateSound(unsigned long now) {
  bool raw = (digitalRead(SOUND_PIN) == SOUND_ACTIVE_STATE);

  if (raw) {
    if (!soundRawPrev) {
      soundEventCount++; // count each new sound (rising edge)
    }
    soundLastSeenMs = now;
    soundEverSeen = true;
  }
  soundRawPrev = raw;

  // Keep the sound alert active for a short time after the last sound.
  soundActive = soundEverSeen && (now - soundLastSeenMs <= SOUND_HOLD_MS);
}

// ---------------------------------------------------------------------------
// Alert pattern logic
// ---------------------------------------------------------------------------

// Decides which pattern should be playing right now.
// Priority: near/mid obstacle > sound > far obstacle.
Pattern choosePattern() {
  bool useObstacle = (alertMode != MODE_SOUND_ONLY);
  bool useSound    = (alertMode != MODE_OBSTACLE_ONLY);

  if (useObstacle) {
    if (currentZone == ZONE_NEAR) return PATTERN_CONTINUOUS;
    if (currentZone == ZONE_MID)  return PATTERN_FAST;
  }
  if (useSound && soundActive) {
    return PATTERN_SOUND;
  }
  if (useObstacle && currentZone == ZONE_FAR) {
    return PATTERN_SLOW;
  }
  return PATTERN_OFF;
}

// Tells whether the outputs should be ON at a given time inside a pattern.
// elapsedMs is the time since the pattern started.
bool patternIsOn(Pattern p, unsigned long elapsedMs) {
  switch (p) {
    case PATTERN_OFF:
      return false;

    case PATTERN_CONTINUOUS:
      return true;

    case PATTERN_SLOW:
      return (elapsedMs % SLOW_PERIOD_MS) < SLOW_ON_MS;

    case PATTERN_FAST:
      return (elapsedMs % FAST_PERIOD_MS) < FAST_ON_MS;

    case PATTERN_SOUND: {
      unsigned int phase = elapsedMs % SOUND_PERIOD_MS;
      return (phase < SOUND_PULSE1_END) ||
             (phase >= SOUND_PULSE2_BEG && phase < SOUND_PULSE2_END);
    }
  }
  return false;
}

// Called every loop to keep the buzzer and motor in step with the pattern.
void updateAlerts(unsigned long now) {
  Pattern wanted = choosePattern();

  if (wanted != currentPattern) {
    currentPattern = wanted;
    patternStartMs = now; // restart so every pattern begins with an ON period
  }

  driveOutputs(patternIsOn(currentPattern, now - patternStartMs));

  // Track how long an alert pattern has been active (for statistics).
  if (currentPattern != PATTERN_OFF) {
    alertTotalMs += now - lastAlertTickMs;
  }
  lastAlertTickMs = now;
}

// ---------------------------------------------------------------------------
// Optional mode button
// ---------------------------------------------------------------------------

void cycleMode() {
  if (alertMode == MODE_BOTH) {
    alertMode = MODE_OBSTACLE_ONLY;
  } else if (alertMode == MODE_OBSTACLE_ONLY) {
    alertMode = MODE_SOUND_ONLY;
  } else {
    alertMode = MODE_BOTH;
  }
  Serial.print(F("Mode: "));
  Serial.println(modeName(alertMode));
}

void updateButton(unsigned long now) {
#if USE_MODE_BUTTON
  bool reading = digitalRead(MODE_BUTTON_PIN);

  if (reading != buttonLastReading) {
    buttonChangedMs = now;
    buttonLastReading = reading;
  }

  if ((now - buttonChangedMs) >= BUTTON_DEBOUNCE_MS && reading != buttonStable) {
    buttonStable = reading;
    if (buttonStable == LOW) { // pressed (input uses the internal pull-up)
      cycleMode();
    }
  }
#else
  (void)now;
#endif
}

// ---------------------------------------------------------------------------
// Serial output
// ---------------------------------------------------------------------------

void printStatusLine() {
  Serial.print(F("Dist: "));
  if (filteredDistance < 0.0f) {
    Serial.print(F("none"));
  } else {
    Serial.print(filteredDistance, 1);
    Serial.print(F(" cm"));
  }
  Serial.print(F(" | Zone: "));
  Serial.print(zoneName(currentZone));
  Serial.print(F(" | Sound: "));
  Serial.print(soundActive ? F("YES") : F("NO"));
  Serial.print(F(" | Pattern: "));
  Serial.print(patternName(currentPattern));
  Serial.print(F(" | Outputs: "));
  Serial.println(outputsOn ? F("ON") : F("OFF"));
}

void printSettings() {
  Serial.println(F("---- Settings ----"));
  Serial.print(F("Mode:        "));
  Serial.println(modeName(alertMode));
  Serial.print(F("Range:       "));
  Serial.print(alertRangeCm, 0);
  Serial.println(F(" cm"));
  Serial.print(F("NEAR zone:   <= "));
  Serial.print(alertRangeCm * NEAR_FRACTION, 0);
  Serial.println(F(" cm"));
  Serial.print(F("MID zone:    <= "));
  Serial.print(alertRangeCm * MID_FRACTION, 0);
  Serial.println(F(" cm"));
  Serial.print(F("Buzzer:      "));
  Serial.println(buzzerMuted ? F("muted") : F("enabled"));
  Serial.print(F("Motor:       "));
  Serial.println(motorMuted ? F("muted") : F("enabled"));
  Serial.print(F("Debug print: "));
  Serial.println(debugEnabled ? F("on") : F("off"));
}

void printStatistics() {
  Serial.println(F("---- Statistics ----"));
  Serial.print(F("Obstacle events: "));
  Serial.println(obstacleEventCount);
  Serial.print(F("Sound events:    "));
  Serial.println(soundEventCount);
  Serial.print(F("Alert time:      "));
  Serial.print(alertTotalMs / 1000UL);
  Serial.println(F(" s"));
  Serial.print(F("Uptime:          "));
  Serial.print(millis() / 1000UL);
  Serial.println(F(" s"));
}

void printHelp() {
  Serial.println(F("---- Commands ----"));
  Serial.println(F("help              show this list"));
  Serial.println(F("status            show current settings"));
  Serial.println(F("stats             show event statistics"));
  Serial.println(F("mode both         obstacle and sound alerts"));
  Serial.println(F("mode obstacle     obstacle alerts only"));
  Serial.println(F("mode sound        sound alerts only"));
  Serial.println(F("range <cm>        set outer alert range (10-300)"));
  Serial.println(F("mute buzzer       silence the buzzer"));
  Serial.println(F("mute motor        switch off the vibration motor"));
  Serial.println(F("unmute            enable buzzer and motor again"));
  Serial.println(F("debug on|off      turn live readings on or off"));
  Serial.println(F("test              run the buzzer and motor test"));
  Serial.println(F("reset             reset statistics"));
}

// ---------------------------------------------------------------------------
// Self-test
// ---------------------------------------------------------------------------

// Briefly runs the buzzer and the motor. Blocking is fine here because it
// only runs at startup or when the "test" command is used.
void runSelfTest() {
  Serial.println(F("Self-test: buzzer"));
  digitalWrite(BUZZER_PIN, buzzerMuted ? LOW : HIGH);
  delay(250);
  digitalWrite(BUZZER_PIN, LOW);
  delay(150);

  Serial.println(F("Self-test: vibration motor"));
  digitalWrite(MOTOR_DRIVER_PIN, motorMuted ? LOW : HIGH);
  delay(250);
  digitalWrite(MOTOR_DRIVER_PIN, LOW);
  delay(150);

  Serial.println(F("Self-test done."));
}

// ---------------------------------------------------------------------------
// Serial command handling
// ---------------------------------------------------------------------------

void resetStatistics() {
  soundEventCount = 0;
  obstacleEventCount = 0;
  alertTotalMs = 0;
  Serial.println(F("Statistics reset."));
}

void handleModeCommand(const char* arg) {
  if (arg == NULL) {
    Serial.println(F("Usage: mode both|obstacle|sound"));
    return;
  }
  if (strcmp(arg, "both") == 0) {
    alertMode = MODE_BOTH;
  } else if (strcmp(arg, "obstacle") == 0) {
    alertMode = MODE_OBSTACLE_ONLY;
  } else if (strcmp(arg, "sound") == 0) {
    alertMode = MODE_SOUND_ONLY;
  } else {
    Serial.println(F("Unknown mode. Use: both, obstacle or sound."));
    return;
  }
  Serial.print(F("Mode: "));
  Serial.println(modeName(alertMode));
}

void handleRangeCommand(const char* arg) {
  if (arg == NULL) {
    Serial.println(F("Usage: range <cm>"));
    return;
  }
  float value = atof(arg);
  if (value < MIN_RANGE_CM || value > MAX_RANGE_CM) {
    Serial.println(F("Range must be between 10 and 300 cm."));
    return;
  }
  alertRangeCm = value;
  currentZone = ZONE_CLEAR; // recalculate zones from scratch
  Serial.print(F("Range set to "));
  Serial.print(alertRangeCm, 0);
  Serial.println(F(" cm"));
}

void handleMuteCommand(const char* arg) {
  if (arg == NULL) {
    Serial.println(F("Usage: mute buzzer|motor"));
    return;
  }
  if (strcmp(arg, "buzzer") == 0) {
    buzzerMuted = true;
    Serial.println(F("Buzzer muted."));
  } else if (strcmp(arg, "motor") == 0) {
    motorMuted = true;
    Serial.println(F("Motor muted."));
  } else {
    Serial.println(F("Usage: mute buzzer|motor"));
  }
}

void handleDebugCommand(const char* arg) {
  if (arg != NULL && strcmp(arg, "on") == 0) {
    debugEnabled = true;
    Serial.println(F("Debug output on."));
  } else if (arg != NULL && strcmp(arg, "off") == 0) {
    debugEnabled = false;
    Serial.println(F("Debug output off."));
  } else {
    Serial.println(F("Usage: debug on|off"));
  }
}

// Splits the line into a command and one argument, then runs it.
void processCommand(char* line) {
  // Make the line lower case so commands are not case sensitive.
  for (char* p = line; *p; p++) {
    if (*p >= 'A' && *p <= 'Z') {
      *p = *p - 'A' + 'a';
    }
  }

  char* command = strtok(line, " \t");
  char* argument = strtok(NULL, " \t");

  if (command == NULL) {
    return; // empty line
  }

  if (strcmp(command, "help") == 0) {
    printHelp();
  } else if (strcmp(command, "status") == 0) {
    printSettings();
    printStatusLine();
  } else if (strcmp(command, "stats") == 0) {
    printStatistics();
  } else if (strcmp(command, "mode") == 0) {
    handleModeCommand(argument);
  } else if (strcmp(command, "range") == 0) {
    handleRangeCommand(argument);
  } else if (strcmp(command, "mute") == 0) {
    handleMuteCommand(argument);
  } else if (strcmp(command, "unmute") == 0) {
    buzzerMuted = false;
    motorMuted = false;
    Serial.println(F("Buzzer and motor enabled."));
  } else if (strcmp(command, "debug") == 0) {
    handleDebugCommand(argument);
  } else if (strcmp(command, "test") == 0) {
    runSelfTest();
  } else if (strcmp(command, "reset") == 0) {
    resetStatistics();
  } else {
    Serial.print(F("Unknown command: "));
    Serial.println(command);
    Serial.println(F("Type 'help' for the list of commands."));
  }
}

// Reads characters from the Serial Monitor without blocking.
void readSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\r') {
      continue; // ignore carriage returns
    }

    if (c == '\n') {
      commandBuffer[commandLength] = '\0';
      processCommand(commandBuffer);
      commandLength = 0;
    } else if (commandLength < COMMAND_BUFFER_SIZE - 1) {
      commandBuffer[commandLength++] = c;
    } else {
      // Line too long: discard it and start again.
      commandLength = 0;
      Serial.println(F("Command too long."));
    }
  }
}

// ---------------------------------------------------------------------------
// setup() and loop()
// ---------------------------------------------------------------------------

void setup() {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(SOUND_PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(MOTOR_DRIVER_PIN, OUTPUT);
#if USE_MODE_BUTTON
  pinMode(MODE_BUTTON_PIN, INPUT_PULLUP);
#endif

  driveOutputs(false);
  Serial.begin(9600);

  for (byte i = 0; i < MEDIAN_WINDOW; i++) {
    samples[i] = -1.0f;
  }

  Serial.println(F("Obstacle and Sound Alert Aid - Advanced Version"));
  Serial.println(F("Type 'help' for the list of commands."));
  runSelfTest();

  unsigned long now = millis();
  lastEchoMs = now;
  lastAlertTickMs = now;
  lastDebugMs = now;
  lastMeasureMs = now;
}

void loop() {
  unsigned long now = millis();

  readSerialCommands();
  updateButton(now);
  updateDistance(now);
  updateSound(now);
  updateAlerts(now);

  if (debugEnabled && (now - lastDebugMs >= DEBUG_INTERVAL_MS)) {
    lastDebugMs = now;
    printStatusLine();
  }
}
