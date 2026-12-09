// ============================================================
//  Pill Dispenser v5.3 — Direct Drive Stepper, Max Torque
// ============================================================

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <RTClib.h>
#include <Adafruit_NeoPixel.h>
#include <Servo.h>
#include <AccelStepper.h>

// --- Pin Assignments ---
#define LED_PIN      10
#define LED_COUNT    24
#define JOY_Y        A2
#define JOY_X        A0
#define JOY_BTN      8
#define BUZZER_PIN   11
#define GATE_PIN     9
#define IR_PIN       2
#define RTC_INT_PIN  A3

// Stepper pins (ULN2003 IN1-IN4)
#define STEP_IN1     4
#define STEP_IN2     5
#define STEP_IN3     6
#define STEP_IN4     7

// --- Joystick / Timing ---
#define JOY_DOWN       700
#define JOY_UP         300
#define JOY_LEFT       300
#define DEBOUNCE       300

#define GATE_DOWN_TIME   1200
#define GATE_UP_TIME     1100
#define MISSED_DOSE_SEC  300UL
#define PREPOSITION_SECS 5UL

// --- Brightness ---
#define BRIGHTNESS_IDLE   20
#define BRIGHTNESS_ACTIVE 50

// --- Stepper Constants ---
// 28BYJ-48 direct drive: 2048 steps = full 360 degree revolution
// 6 compartments = 2048 / 6 = ~341 steps each
// Max torque: low speed, high current (enableOutputs always on during move)
#define STEPS_PER_REV        4096
#define STEPS_PER_SLOT       682
#define SWEEP_STEP_INC       14      // ~2.5 deg per nudge

// Lower speed = more torque on 28BYJ-48
// Do NOT go above 500 or motor loses torque and skips
#define STEPPER_MAX_SPEED    200.0   // steps/sec — slow deliberate spin
#define STEPPER_ACCEL        80.0    // gentle ramp to match slower speed
#define STEPPER_SWEEP_SPEED  120.0   // extra slow for precise nudges
#define STEPPER_SWEEP_ACCEL  60.0

// Hold coils energized this long after stopping (ms) for extra settle torque
#define STEPPER_HOLD_MS      800

// --- Melody Notes ---
#define NOTE_C4  262
#define NOTE_D4  294
#define NOTE_E4  330
#define NOTE_G4  392
#define NOTE_A4  440
#define NOTE_B4  494
#define NOTE_C5  523

// --- Objects ---
LiquidCrystal_I2C lcd(0x27, 16, 2);
RTC_DS3231 rtc;
Adafruit_NeoPixel ring(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);
Servo gateServo;

// HALF4WIRE = half stepping = max torque for 28BYJ-48
// Pin order IN1,IN3,IN2,IN4 is required for correct coil firing sequence
AccelStepper stepper(AccelStepper::HALF4WIRE, STEP_IN1, STEP_IN3, STEP_IN2, STEP_IN4);

// --- Melody ---
int melody[]  = { NOTE_C4, NOTE_D4, NOTE_E4, NOTE_G4, NOTE_A4, NOTE_B4, NOTE_C5,
                  NOTE_B4, NOTE_A4, NOTE_G4, NOTE_E4, NOTE_D4, NOTE_C4 };
int noteDur[] = { 200, 200, 200, 200, 200, 200, 300,
                  200, 200, 200, 200, 200, 300 };
int melodyLen = 13;

// --- State Machine ---
enum State {
  WAIT_FOR_SWIPE, PICK_COMPARTMENT, ENTER_QUANTITY, PICK_INTERVAL,
  PICK_SECONDS, PICK_MINUTES, PICK_HOURS, PICK_DAYS, PICK_WEEKS,
  ASK_NIGHT_HOURS, CONFIRM_DONE, ALARM_ACTIVE, REFILL_MENU
};

State currentState = WAIT_FOR_SWIPE;

// --- Global Variables ---
unsigned long lastJoyMove      = 0;
unsigned long lastClockUpdate  = 0;
unsigned long lastActivityTime = 0;
int           idleDisplaySlot  = 0;
int           selectedCompartment = 1;
int           activeAlarmSlot     = 0;
uint16_t      pixelHue            = 0;
long          currentStepPos      = 0;

// Direct drive: each slot is 341 steps wide
// Slot 1: 0-341, Slot 2: 341-682, Slot 3: 682-1023
// Slot 4: 1023-1364, Slot 5: 1364-1705, Slot 6: 1705-2046
long compStepStart[7] = { 0,    0,  682, 1364, 2046, 2728, 3410 };
long compStepEnd[7]   = { 0,  682, 1364, 2046, 2728, 3410, 4092 };

int  totalPills[7]           = {0};
int  selectedIntervalType[7] = {0};
int  selectedSeconds[7]      = {0, 5, 5, 5, 5, 5, 5};
int  selectedMinutes[7]      = {0, 1, 1, 1, 1, 1, 1};
int  selectedHours[7]        = {0, 1, 1, 1, 1, 1, 1};
int  selectedDays[7]         = {0, 1, 1, 1, 1, 1, 1};
int  selectedWeeks[7]        = {0, 1, 1, 1, 1, 1, 1};
bool includeNight[7]         = {false};

uint32_t nextDoseUnix[7]   = {0};
bool doseScheduled[7]      = {false};
bool alarmFired[7]         = {false};
uint32_t alarmFiredTime[7] = {0};
bool prePositioned[7]      = {false};

// --- Prototypes ---
void showWaitScreen();
void showAlarmScreen(int slot);
void showCompartmentScreen();
void showQuantityScreen();
void showIntervalTypeScreen();
void showSecondsScreen();
void showMinutesScreen();
void showHoursScreen();
void showDaysScreen();
void showWeeksScreen();
void showNightScreen();
void showConfirmScreen();
void showRefillScreen();
void scheduleNextDose(int slot);
void checkAlarm();
void checkMissedDoses();
void checkPrePosition();
void updateRainbow();
void moveStepperToPosition(long targetSteps, bool slowMode);
void moveCarouselToSlot(int slot);
void moveStepperHome();
bool dispenseAndVerify(int slot);
void confirmBeep();
void playMelodyUntilIRClear();
void formatCountdown(uint32_t secs, char* buf);
int  findLowPillSlot();
int  findNextDoseSlot();
void carouselPowerDown();
void carouselPowerRestore();

// ============================================================
//  POWER HELPERS
// ============================================================
void carouselPowerDown() {
  lcd.noBacklight();
  ring.clear();
  ring.show();
  ring.setBrightness(0);
  analogWrite(BUZZER_PIN, 0);
  gateServo.detach();
}

void carouselPowerRestore() {
  lcd.backlight();
  ring.setBrightness(currentState == WAIT_FOR_SWIPE ? BRIGHTNESS_IDLE : BRIGHTNESS_ACTIVE);
}

// ============================================================
//  SETUP
// ============================================================
void setup() {
  ring.begin();
  ring.show();
  ring.setBrightness(BRIGHTNESS_IDLE);

  lcd.init();
  lcd.backlight();

  pinMode(JOY_BTN,     INPUT_PULLUP);
  pinMode(BUZZER_PIN,  OUTPUT);
  pinMode(IR_PIN,      INPUT_PULLUP);
  pinMode(RTC_INT_PIN, INPUT_PULLUP);

  gateServo.detach();

  // Stepper setup — max torque configuration
  stepper.setMaxSpeed(STEPPER_MAX_SPEED);
  stepper.setAcceleration(STEPPER_ACCEL);
  stepper.setCurrentPosition(0);
  stepper.disableOutputs(); // Coils off until needed

  if (!rtc.begin()) { while (1); }
  if (rtc.lostPower()) {
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  }
  rtc.disable32K();
  rtc.writeSqwPinMode(DS3231_SquareWave1Hz);

  lastActivityTime = millis();
  showWaitScreen();
}

// ============================================================
//  LOOP
// ============================================================
void loop() {
  int  yVal       = analogRead(JOY_Y);
  int  xVal       = analogRead(JOY_X);
  bool btnPressed = (digitalRead(JOY_BTN) == LOW);
  unsigned long nowMillis = millis();

  bool joystickMoved = (yVal > JOY_DOWN || yVal < JOY_UP || xVal < JOY_LEFT);
  if (joystickMoved) { lastActivityTime = nowMillis; }

  if (btnPressed) { lastActivityTime = nowMillis; }

  switch (currentState) {

    // ----------------------------------------------------------
    case WAIT_FOR_SWIPE:
      checkAlarm();
      checkMissedDoses();
      checkPrePosition();

      if (nowMillis - lastClockUpdate >= 1000) {
        lastClockUpdate = nowMillis;
        showWaitScreen();
      }

      if (yVal > JOY_DOWN && nowMillis - lastJoyMove > DEBOUNCE) {
        lastJoyMove = nowMillis;
        currentState = PICK_COMPARTMENT;
        selectedCompartment = 1;
        ring.setBrightness(BRIGHTNESS_ACTIVE);
        showCompartmentScreen();
      }

      if (yVal < JOY_UP && nowMillis - lastJoyMove > DEBOUNCE) {
        lastJoyMove = nowMillis;
        int start = idleDisplaySlot;
        do {
          idleDisplaySlot = (idleDisplaySlot % 6) + 1;
        } while (!doseScheduled[idleDisplaySlot] && idleDisplaySlot != start);
        showWaitScreen();
      }

      if (xVal < JOY_LEFT && nowMillis - lastJoyMove > DEBOUNCE) {
        lastJoyMove = nowMillis;
        bool anyPills = false;
        for (int i = 1; i <= 6; i++) { if (totalPills[i] > 0) anyPills = true; }
        if (anyPills) {
          currentState = REFILL_MENU;
          for (int i = 1; i <= 6; i++) {
            if (totalPills[i] > 0) { selectedCompartment = i; break; }
          }
          showRefillScreen();
        } else {
          lcd.clear(); lcd.print("All Slots Empty");
          delay(1500); showWaitScreen();
        }
      }
      break;

    // ----------------------------------------------------------
    case REFILL_MENU:
      if (nowMillis - lastJoyMove > DEBOUNCE) {
        if (yVal > JOY_DOWN || yVal < JOY_UP) {
          lastJoyMove = nowMillis;
          int start = selectedCompartment;
          do {
            selectedCompartment = (yVal > JOY_DOWN)
              ? (selectedCompartment % 6) + 1
              : (selectedCompartment == 1 ? 6 : selectedCompartment - 1);
          } while (totalPills[selectedCompartment] == 0 && selectedCompartment != start);
          showRefillScreen();
        }
      }
      if (btnPressed) {
        confirmBeep(); delay(200);
        totalPills[selectedCompartment]    = 0;
        doseScheduled[selectedCompartment] = false;
        alarmFired[selectedCompartment]    = false;
        prePositioned[selectedCompartment] = false;
        lcd.clear(); lcd.print("Slot Reset!"); delay(2000);
        currentState = WAIT_FOR_SWIPE;
        ring.setBrightness(BRIGHTNESS_IDLE);
        showWaitScreen();
      }
      break;

    // ----------------------------------------------------------
    case ALARM_ACTIVE:
      if (totalPills[activeAlarmSlot] <= 3) {
        if (nowMillis % 400 < 200) {
          for (int i = 0; i < LED_COUNT; i++)
            ring.setPixelColor(i, ring.Color(255, 0, 0));
        } else { ring.clear(); }
        ring.show();
      } else {
        updateRainbow();
      }

      if (nowMillis % 1000 < 200) { analogWrite(BUZZER_PIN, 80); }
      else                        { analogWrite(BUZZER_PIN, 0);  }

      if (nowMillis - lastClockUpdate >= 1000) {
        lastClockUpdate = nowMillis;
        showAlarmScreen(activeAlarmSlot);
      }

      if (btnPressed) {
        confirmBeep();
        analogWrite(BUZZER_PIN, 0);
        ring.clear(); ring.show();
        ring.setBrightness(BRIGHTNESS_ACTIVE);

        // Verify position, correct if needed
        if (currentStepPos != compStepStart[activeAlarmSlot]) {
          moveCarouselToSlot(activeAlarmSlot);
        }
        delay(300);

        if (dispenseAndVerify(activeAlarmSlot)) {
          totalPills[activeAlarmSlot] -= 1;
          scheduleNextDose(activeAlarmSlot);
        }

        alarmFired[activeAlarmSlot]    = false;
        prePositioned[activeAlarmSlot] = false;

        lcd.clear(); lcd.print("Returning Home..");
        moveStepperHome();

        if (totalPills[activeAlarmSlot] == 0)
          doseScheduled[activeAlarmSlot] = false;

        currentState = WAIT_FOR_SWIPE;
        ring.setBrightness(BRIGHTNESS_IDLE);
        showWaitScreen();
      }
      break;

    // ----------------------------------------------------------
    case PICK_COMPARTMENT:
      if (nowMillis - lastJoyMove > DEBOUNCE) {
        if (yVal > JOY_DOWN) {
          lastJoyMove = nowMillis;
          selectedCompartment = (selectedCompartment % 6) + 1;
          showCompartmentScreen();
        } else if (yVal < JOY_UP) {
          lastJoyMove = nowMillis;
          selectedCompartment = (selectedCompartment == 1) ? 6 : selectedCompartment - 1;
          showCompartmentScreen();
        }
      }
      if (btnPressed) {
        confirmBeep(); delay(200);
        if (totalPills[selectedCompartment] > 0) {
          lcd.clear(); lcd.print("Slot Full!");
          delay(2000); showCompartmentScreen();
        } else {
          totalPills[selectedCompartment] = 1;
          currentState = ENTER_QUANTITY;
          showQuantityScreen();
        }
      }
      break;

    // ----------------------------------------------------------
    case ENTER_QUANTITY:
      if (nowMillis - lastJoyMove > DEBOUNCE) {
        if (yVal > JOY_DOWN) {
          lastJoyMove = nowMillis;
          totalPills[selectedCompartment] = min(totalPills[selectedCompartment] + 1, 99);
          showQuantityScreen();
        } else if (yVal < JOY_UP) {
          lastJoyMove = nowMillis;
          totalPills[selectedCompartment] = max(totalPills[selectedCompartment] - 1, 1);
          showQuantityScreen();
        }
      }
      if (btnPressed) {
        confirmBeep(); delay(200);
        currentState = PICK_INTERVAL;
        showIntervalTypeScreen();
      }
      break;

    // ----------------------------------------------------------
    case PICK_INTERVAL:
      if (nowMillis - lastJoyMove > DEBOUNCE) {
        if (yVal > JOY_DOWN) {
          lastJoyMove = nowMillis;
          selectedIntervalType[selectedCompartment] = (selectedIntervalType[selectedCompartment] + 1) % 5;
          showIntervalTypeScreen();
        } else if (yVal < JOY_UP) {
          lastJoyMove = nowMillis;
          selectedIntervalType[selectedCompartment] = (selectedIntervalType[selectedCompartment] + 4) % 5;
          showIntervalTypeScreen();
        }
      }
      if (btnPressed) {
        confirmBeep(); delay(200);
        int t = selectedIntervalType[selectedCompartment];
        if      (t == 0) { currentState = PICK_SECONDS; showSecondsScreen(); }
        else if (t == 1) { currentState = PICK_MINUTES; showMinutesScreen(); }
        else if (t == 2) { currentState = PICK_HOURS;   showHoursScreen();   }
        else if (t == 3) { currentState = PICK_DAYS;    showDaysScreen();    }
        else             { currentState = PICK_WEEKS;   showWeeksScreen();   }
      }
      break;

    // ----------------------------------------------------------
    case PICK_SECONDS:
      if (nowMillis - lastJoyMove > DEBOUNCE) {
        if (yVal > JOY_DOWN) {
          lastJoyMove = nowMillis;
          selectedSeconds[selectedCompartment] = min(selectedSeconds[selectedCompartment] + 1, 59);
          showSecondsScreen();
        } else if (yVal < JOY_UP) {
          lastJoyMove = nowMillis;
          selectedSeconds[selectedCompartment] = max(selectedSeconds[selectedCompartment] - 1, 1);
          showSecondsScreen();
        }
      }
      if (btnPressed) {
        confirmBeep(); delay(200);
        scheduleNextDose(selectedCompartment);
        currentState = CONFIRM_DONE; showConfirmScreen();
      }
      break;

    // ----------------------------------------------------------
    case PICK_MINUTES:
      if (nowMillis - lastJoyMove > DEBOUNCE) {
        if (yVal > JOY_DOWN) {
          lastJoyMove = nowMillis;
          selectedMinutes[selectedCompartment] = min(selectedMinutes[selectedCompartment] + 1, 59);
          showMinutesScreen();
        } else if (yVal < JOY_UP) {
          lastJoyMove = nowMillis;
          selectedMinutes[selectedCompartment] = max(selectedMinutes[selectedCompartment] - 1, 1);
          showMinutesScreen();
        }
      }
      if (btnPressed) {
        confirmBeep(); delay(200);
        currentState = ASK_NIGHT_HOURS; showNightScreen();
      }
      break;

    // ----------------------------------------------------------
    case PICK_HOURS:
      if (nowMillis - lastJoyMove > DEBOUNCE) {
        if (yVal > JOY_DOWN) {
          lastJoyMove = nowMillis;
          selectedHours[selectedCompartment] = min(selectedHours[selectedCompartment] + 1, 24);
          showHoursScreen();
        } else if (yVal < JOY_UP) {
          lastJoyMove = nowMillis;
          selectedHours[selectedCompartment] = max(selectedHours[selectedCompartment] - 1, 1);
          showHoursScreen();
        }
      }
      if (btnPressed) {
        confirmBeep(); delay(200);
        currentState = ASK_NIGHT_HOURS; showNightScreen();
      }
      break;

    // ----------------------------------------------------------
    case PICK_DAYS:
      if (nowMillis - lastJoyMove > DEBOUNCE) {
        if (yVal > JOY_DOWN) {
          lastJoyMove = nowMillis;
          selectedDays[selectedCompartment] = min(selectedDays[selectedCompartment] + 1, 30);
          showDaysScreen();
        } else if (yVal < JOY_UP) {
          lastJoyMove = nowMillis;
          selectedDays[selectedCompartment] = max(selectedDays[selectedCompartment] - 1, 1);
          showDaysScreen();
        }
      }
      if (btnPressed) {
        confirmBeep(); delay(200);
        currentState = ASK_NIGHT_HOURS; showNightScreen();
      }
      break;

    // ----------------------------------------------------------
    case PICK_WEEKS:
      if (nowMillis - lastJoyMove > DEBOUNCE) {
        if (yVal > JOY_DOWN) {
          lastJoyMove = nowMillis;
          selectedWeeks[selectedCompartment] = min(selectedWeeks[selectedCompartment] + 1, 4);
          showWeeksScreen();
        } else if (yVal < JOY_UP) {
          lastJoyMove = nowMillis;
          selectedWeeks[selectedCompartment] = max(selectedWeeks[selectedCompartment] - 1, 1);
          showWeeksScreen();
        }
      }
      if (btnPressed) {
        confirmBeep(); delay(200);
        scheduleNextDose(selectedCompartment);
        currentState = CONFIRM_DONE; showConfirmScreen();
      }
      break;

    // ----------------------------------------------------------
    case ASK_NIGHT_HOURS:
      if (nowMillis - lastJoyMove > DEBOUNCE) {
        if (yVal > JOY_DOWN || yVal < JOY_UP) {
          lastJoyMove = nowMillis;
          includeNight[selectedCompartment] = !includeNight[selectedCompartment];
          showNightScreen();
        }
      }
      if (btnPressed) {
        confirmBeep(); delay(200);
        scheduleNextDose(selectedCompartment);
        currentState = CONFIRM_DONE; showConfirmScreen();
      }
      break;

    // ----------------------------------------------------------
    case CONFIRM_DONE:
      delay(3000);
      currentState = WAIT_FOR_SWIPE;
      ring.setBrightness(BRIGHTNESS_IDLE);
      showWaitScreen();
      break;
  }
}

// ============================================================
//  STEPPER MOVEMENT — max torque approach:
//  1. Cut all peripherals to free up current
//  2. Enable coils
//  3. Run tight step loop — nothing else executes during move
//  4. Hold coils energized for STEPPER_HOLD_MS after stopping
//  5. Disable coils
//  6. Restore peripherals
// ============================================================
void moveStepperToPosition(long targetSteps, bool slowMode) {
  if (stepper.currentPosition() == targetSteps) return;

  carouselPowerDown();
  stepper.enableOutputs();

  if (slowMode) {
    stepper.setMaxSpeed(STEPPER_SWEEP_SPEED);
    stepper.setAcceleration(STEPPER_SWEEP_ACCEL);
  } else {
    stepper.setMaxSpeed(STEPPER_MAX_SPEED);
    stepper.setAcceleration(STEPPER_ACCEL);
  }

  stepper.moveTo(targetSteps);

  // Tight loop — nothing else runs, all power to stepper
  while (stepper.distanceToGo() != 0) {
    stepper.run();
  }

  // Hold coils energized briefly for full settle torque
  delay(STEPPER_HOLD_MS);

  currentStepPos = targetSteps;
  stepper.disableOutputs();
  carouselPowerRestore();
}

void moveCarouselToSlot(int slot) {
  long target = compStepStart[slot];
  if (currentStepPos == target) return;
  moveStepperToPosition(target, false);
}

void moveStepperHome() {
  if (currentStepPos == 0) return;
  carouselPowerDown();
  stepper.enableOutputs();
  stepper.setMaxSpeed(STEPPER_MAX_SPEED);
  stepper.setAcceleration(STEPPER_ACCEL);
  stepper.moveTo(0);
  while (stepper.distanceToGo() != 0) {
    stepper.run();
  }
  delay(STEPPER_HOLD_MS);
  currentStepPos = 0;
  stepper.disableOutputs();
  carouselPowerRestore();
}

// ============================================================
//  PRE-POSITION — silently move 5s before alarm
// ============================================================
void checkPrePosition() {
  DateTime now     = rtc.now();
  uint32_t nowUnix = now.unixtime();
  for (int i = 1; i <= 6; i++) {
    if (!doseScheduled[i] || alarmFired[i] || prePositioned[i]) continue;
    if (nowUnix >= nextDoseUnix[i] - PREPOSITION_SECS) {
      moveCarouselToSlot(i);
      if (currentStepPos != compStepStart[i]) {
        moveCarouselToSlot(i); // Correction attempt
      }
      prePositioned[i] = true;
      showWaitScreen();
    }
  }
}

// ============================================================
//  DISPENSE + VERIFY
// ============================================================
bool dispenseAndVerify(int slot) {
  bool pillDropped = false;
  long slotEnd     = compStepEnd[slot];
  long sweepPos    = currentStepPos;

  while (sweepPos <= slotEnd && !pillDropped) {

    lcd.clear(); lcd.print("Opening Gate...");
    gateServo.attach(GATE_PIN);
    gateServo.write(100);

    unsigned long startTime = millis();
    while (millis() - startTime < GATE_DOWN_TIME) {
      if (digitalRead(IR_PIN) == LOW) { pillDropped = true; break; }
      delay(10);
    }

    gateServo.write(90); delay(20);
    gateServo.write(80); delay(GATE_UP_TIME);
    gateServo.write(90); delay(20);
    gateServo.detach();

    if (!pillDropped) {
      sweepPos = min(sweepPos + (long)SWEEP_STEP_INC, slotEnd);
      if (sweepPos <= slotEnd) {
        moveStepperToPosition(sweepPos, true); // Slow precise nudge
      }
    }
  }

  if (pillDropped) {
    lcd.clear(); lcd.print("Pill Waiting...");
    lcd.setCursor(0, 1); lcd.print("PLEASE TAKE PILL");
    for (int i = 0; i < LED_COUNT; i++) {
      ring.setPixelColor(i, ring.Color(0, 255, 0));
      ring.show();
      delay(30);
    }
    playMelodyUntilIRClear();
    lcd.clear(); lcd.print("Pill Removed!");
    delay(2000);
    ring.clear(); ring.show();
    return true;
  }

  lcd.clear(); lcd.print("Check Slot ");
  lcd.print(slot); lcd.print("!");
  delay(3000);
  return false;
}

// ============================================================
//  MELODY
// ============================================================
void playMelodyUntilIRClear() {
  int noteIndex = 0;
  while (digitalRead(IR_PIN) == LOW) {
    tone(BUZZER_PIN, melody[noteIndex], noteDur[noteIndex]);
    unsigned long noteStart = millis();
    while (millis() - noteStart < (unsigned long)(noteDur[noteIndex] + 50)) {
      if (digitalRead(IR_PIN) != LOW) break;
      delay(5);
    }
    noTone(BUZZER_PIN);
    noteIndex = (noteIndex + 1) % melodyLen;
  }
  noTone(BUZZER_PIN);
}

// ============================================================
//  SCHEDULING
// ============================================================
void scheduleNextDose(int slot) {
  DateTime now = rtc.now();
  uint32_t intervalSecs;
  int t = selectedIntervalType[slot];
  if      (t == 0) intervalSecs = (uint32_t)selectedSeconds[slot];
  else if (t == 1) intervalSecs = (uint32_t)selectedMinutes[slot] * 60UL;
  else if (t == 2) intervalSecs = (uint32_t)selectedHours[slot]   * 3600UL;
  else if (t == 3) intervalSecs = (uint32_t)selectedDays[slot]    * 86400UL;
  else             intervalSecs = (uint32_t)selectedWeeks[slot]   * 604800UL;
  nextDoseUnix[slot]  = now.unixtime() + intervalSecs;
  doseScheduled[slot] = true;
  alarmFired[slot]    = false;
  prePositioned[slot] = false;
}

// ============================================================
//  ALARM CHECK
// ============================================================
void checkAlarm() {
  DateTime now     = rtc.now();
  uint32_t nowUnix = now.unixtime();
  for (int i = 1; i <= 6; i++) {
    if (!doseScheduled[i] || alarmFired[i]) continue;
    if (nowUnix >= nextDoseUnix[i]) {
      if (selectedIntervalType[i] != 0 && !includeNight[i] &&
          (now.hour() >= 22 || now.hour() < 6)) {
        nextDoseUnix[i] += 900; continue;
      }
      alarmFired[i]     = true;
      alarmFiredTime[i] = nowUnix;
      activeAlarmSlot   = i;
      currentState      = ALARM_ACTIVE;
      ring.setBrightness(BRIGHTNESS_ACTIVE);
      lastClockUpdate   = 0;
    }
  }
}

// ============================================================
//  MISSED DOSE CHECK
// ============================================================
void checkMissedDoses() {
  DateTime now     = rtc.now();
  uint32_t nowUnix = now.unixtime();
  for (int i = 1; i <= 6; i++) {
    if (!alarmFired[i]) continue;
    if (nowUnix - alarmFiredTime[i] >= MISSED_DOSE_SEC) {
      alarmFired[i] = false;
      scheduleNextDose(i);
      lcd.clear(); lcd.print("Missed: Slot ");
      lcd.print(i); delay(2000);
      showWaitScreen();
    }
  }
}

// ============================================================
//  RAINBOW
// ============================================================
void updateRainbow() {
  for (int i = 0; i < ring.numPixels(); i++) {
    int hue = pixelHue + (i * 65536L / ring.numPixels());
    ring.setPixelColor(i, ring.gamma32(ring.ColorHSV(hue)));
  }
  ring.show();
  pixelHue += 256;
}

// ============================================================
//  BEEPS
// ============================================================
void confirmBeep() {
  tone(BUZZER_PIN, NOTE_E4, 80);
  delay(100);
  noTone(BUZZER_PIN);
}


// ============================================================
//  ALARM SCREEN
// ============================================================
void showAlarmScreen(int slot) {
  char line1[17], line2[17];
  sprintf(line1, "SLOT %d  Pills:%-2d", slot, totalPills[slot]);
  int t = selectedIntervalType[slot];
  if      (t == 0) sprintf(line2, "Every %2ds  PRESS", selectedSeconds[slot]);
  else if (t == 1) sprintf(line2, "Every %2dm  PRESS", selectedMinutes[slot]);
  else if (t == 2) sprintf(line2, "Every %2dh  PRESS", selectedHours[slot]);
  else if (t == 3) sprintf(line2, "Every %2dd  PRESS", selectedDays[slot]);
  else             sprintf(line2, "Every %2dw  PRESS", selectedWeeks[slot]);
  lcd.setCursor(0, 0); lcd.print(line1);
  lcd.setCursor(0, 1); lcd.print(line2);
}

// ============================================================
//  IDLE SCREEN
// ============================================================
void showWaitScreen() {
  DateTime now = rtc.now();
  char line1[17], line2[17];
  sprintf(line1, "%02d:%02d  <Refill ", now.hour(), now.minute());

  unsigned long nowMs    = millis();
  bool          toggle   = ((nowMs / 3000) % 2 == 0);
  int           lowSlot  = findLowPillSlot();
  int           nextSlot = (idleDisplaySlot >= 1 && idleDisplaySlot <= 6 && doseScheduled[idleDisplaySlot])
                             ? idleDisplaySlot : findNextDoseSlot();

  if (!toggle && lowSlot > 0) {
    sprintf(line2, "Slot %d Low! (%d) ", lowSlot, totalPills[lowSlot]);
  } else if (nextSlot > 0) {
    uint32_t nowUnix   = now.unixtime();
    uint32_t remaining = (nextDoseUnix[nextSlot] > nowUnix) ? nextDoseUnix[nextSlot] - nowUnix : 0;
    char countBuf[10];
    formatCountdown(remaining, countBuf);
    sprintf(line2, "S%d Next:%-9s", nextSlot, countBuf);
  } else {
    sprintf(line2, "No doses set    ");
  }

  lcd.setCursor(0, 0); lcd.print(line1);
  lcd.setCursor(0, 1); lcd.print(line2);
}

// ============================================================
//  HELPERS
// ============================================================
void formatCountdown(uint32_t secs, char* buf) {
  if (secs >= 3600) {
    uint32_t h = secs / 3600;
    uint32_t m = (secs % 3600) / 60;
    sprintf(buf, "%luh%02lum", h, m);
  } else if (secs >= 60) {
    uint32_t m = secs / 60;
    uint32_t s = secs % 60;
    sprintf(buf, "%lum%02lus", m, s);
  } else {
    sprintf(buf, "%lus", secs);
  }
}

int findLowPillSlot() {
  for (int i = 1; i <= 6; i++) {
    if (totalPills[i] > 0 && totalPills[i] <= 3) return i;
  }
  return 0;
}

int findNextDoseSlot() {
  int      bestSlot = 0;
  uint32_t bestTime = 0xFFFFFFFF;
  for (int i = 1; i <= 6; i++) {
    if (doseScheduled[i] && nextDoseUnix[i] < bestTime) {
      bestTime = nextDoseUnix[i];
      bestSlot = i;
    }
  }
  return bestSlot;
}

// ============================================================
//  UI SCREENS
// ============================================================
void showCompartmentScreen() {
  lcd.clear(); lcd.print("Setup Compartment");
  lcd.setCursor(0,1); lcd.print("Slot: "); lcd.print(selectedCompartment);
}
void showQuantityScreen() {
  lcd.clear(); lcd.print("Quantity:");
  lcd.setCursor(0,1); lcd.print("Pills: "); lcd.print(totalPills[selectedCompartment]);
}
void showIntervalTypeScreen() {
  lcd.clear(); lcd.print("Interval Type:");
  lcd.setCursor(0,1);
  int t = selectedIntervalType[selectedCompartment];
  if      (t == 0) lcd.print("> Seconds");
  else if (t == 1) lcd.print("> Minutes");
  else if (t == 2) lcd.print("> Hours");
  else if (t == 3) lcd.print("> Days");
  else             lcd.print("> Weeks");
}
void showSecondsScreen() {
  lcd.clear(); lcd.print("Seconds?");
  lcd.setCursor(0,1); lcd.print(selectedSeconds[selectedCompartment]);
}
void showMinutesScreen() {
  lcd.clear(); lcd.print("Minutes?");
  lcd.setCursor(0,1); lcd.print(selectedMinutes[selectedCompartment]);
}
void showHoursScreen() {
  lcd.clear(); lcd.print("Hours?");
  lcd.setCursor(0,1); lcd.print(selectedHours[selectedCompartment]);
}
void showDaysScreen() {
  lcd.clear(); lcd.print("Days?");
  lcd.setCursor(0,1); lcd.print(selectedDays[selectedCompartment]);
}
void showWeeksScreen() {
  lcd.clear(); lcd.print("Weeks?");
  lcd.setCursor(0,1); lcd.print(selectedWeeks[selectedCompartment]);
}
void showNightScreen() {
  lcd.clear(); lcd.print("Include Night?");
  lcd.setCursor(0,1); lcd.print(includeNight[selectedCompartment] ? "YES" : "NO");
}
void showRefillScreen() {
  lcd.clear(); lcd.print("RESET SLOT?");
  lcd.setCursor(0,1); lcd.print("Slot: "); lcd.print(selectedCompartment);
}
void showConfirmScreen() {
  lcd.clear(); lcd.print("Slot ");
  lcd.print(selectedCompartment); lcd.print(" SET!");
}
