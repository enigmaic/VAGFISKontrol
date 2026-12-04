#include <TLBFISLib.h>
#include <SPI.h>

// Hardware configuration
#define SPI_INSTANCE          SPI
#define ENA_PIN               9

#define LOW_BEAM_PIN          4     // INPUT_PULLUP: HIGH = low beams ON, LOW = OFF (pulled to GND)
#define PARKING_PIN           5     // INPUT_PULLUP: HIGH = parking lights ON, LOW = OFF (pulled to GND)
#define STALK_BTN_PIN         3     // INPUT_PULLUP: LOW = stalk button pressed
#define GALA_PIN              2     // INT0: GALA speed pulse input (FALLING edge)

#define SCREEN_SIZE           TLBFISLib::HALFSCREEN

enum LightPriority : uint8_t {
  LIGHT_NONE = 0,
  LIGHT_PARKING = 1,
  LIGHT_LOW_BEAM = 2
};

// Calibrated from 58 Hz at 4 km/h Climatronic; verify at higher speed via:
// PPK_new = PPK * (shownKmh / climatronicKmh)
const float PPK = 52200.0f;
const float SPEED_DEADBAND_KMH = 3.5f;           // Keeps standstill jitter at 0 KM/H
const unsigned long SPEED_SAMPLE_MS = 500;
const unsigned long DEBOUNCE_MS = 35;
const unsigned long FAST_PRESS_MAX_MS = 250;     // Max press duration (ms) for each tap
const unsigned long DOUBLE_TAP_WINDOW_MS = 400;  // Max gap (ms) between first and second fast tap

void sendFunction(uint8_t data)
{
  SPI_INSTANCE.beginTransaction(SPISettings(125000, MSBFIRST, SPI_MODE3));
  SPI_INSTANCE.transfer(data);
  SPI_INSTANCE.endTransaction();
}

void beginFunction()
{
  SPI_INSTANCE.begin();
}

TLBFISLib FIS(ENA_PIN, sendFunction, beginFunction);

// GALA interrupt counter
volatile unsigned long galaPulses = 0;

// Flags set from FIS.errorFunction() to force redraw after bus errors/popups
volatile bool needsRadioRedraw = true;
volatile bool needsSpeedoRedraw = false;
volatile bool needsSpeedoReinit = false;

// Tracked states
LightPriority lastLightState = LIGHT_NONE;
bool speedoMenuActive = false;

// Debounce and double-tap tracking for stalk button
bool rawStalkPressed = false;
bool stableStalkPressed = false;
unsigned long lastStalkChangeMs = 0;
unsigned long stalkPressStartMs = 0;
bool waitingForSecondTap = false;
unsigned long firstTapTimeMs = 0;

// Speed timing
unsigned long lastSpeedSampleMs = 0;
float currentSpeedKmh = 0.0f;
float currentFreqHz = 0.0f;

void onGalaPulse()
{
  galaPulses++;
}

LightPriority readLightPriority()
{
  // HIGH = ON, LOW = OFF (pulled to GND when off)
  bool lowBeamOn = (digitalRead(LOW_BEAM_PIN) == HIGH);
  bool parkingOn = (digitalRead(PARKING_PIN) == HIGH);

  if (lowBeamOn) {
    return LIGHT_LOW_BEAM;
  }
  if (parkingOn) {
    return LIGHT_PARKING;
  }
  return LIGHT_NONE;
}

void drawTopLightStatus(LightPriority state)
{
  FIS.clearRadioText();

  if (state == LIGHT_LOW_BEAM) {
    FIS.writeRadioText(0, "LOW BEAM");
  } else if (state == LIGHT_PARKING) {
    FIS.writeRadioText(0, "PARK");
  } else {
    FIS.writeRadioText(0, "P/DRL");
  }
}

void drawSpeedoPage(float kmh, float hz, bool reinitScreen)
{
  if (reinitScreen) {
    FIS.initScreen(SCREEN_SIZE);
  }

  int speedRounded = (int)(kmh + 0.5f);
  if (speedRounded < 0) {
    speedRounded = 0;
  }

  int hzWhole = (int)hz;
  int hzTenths = (int)((hz - hzWhole) * 10.0f + 0.5f);
  if (hzTenths >= 10) {
    hzWhole++;
    hzTenths = 0;
  }
  if (hzWhole < 0) {
    hzWhole = 0;
    hzTenths = 0;
  }

  char speedBuf[16];
  char hzBuf[16];
  snprintf(speedBuf, sizeof(speedBuf), "%d KM/H", speedRounded);
  snprintf(hzBuf, sizeof(hzBuf), "%d.%d HZ", hzWhole, hzTenths);

  FIS.setFont(TLBFISLib::COMPACT);
  FIS.setTextAlignment(TLBFISLib::CENTER);
  FIS.writeText(0, 2, "SPEED");
  FIS.writeText(0, 10, speedBuf);
  FIS.writeText(0, 18, hzBuf);
}

void enterSpeedoPage()
{
  speedoMenuActive = true;
  needsSpeedoRedraw = false;
  needsSpeedoReinit = false;
  drawSpeedoPage(currentSpeedKmh, currentFreqHz, true);
}

void exitSpeedoPage()
{
  speedoMenuActive = false;
  needsSpeedoRedraw = false;
  needsSpeedoReinit = false;
  FIS.turnOff();
  needsRadioRedraw = true;
}

void setup()
{
  pinMode(LOW_BEAM_PIN, INPUT_PULLUP);
  pinMode(PARKING_PIN, INPUT_PULLUP);
  pinMode(STALK_BTN_PIN, INPUT_PULLUP);
  pinMode(GALA_PIN, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(GALA_PIN), onGalaPulse, FALLING);

  FIS.errorFunction(
    [](unsigned long duration) {
      (void)duration;
      needsRadioRedraw = true;
      if (speedoMenuActive) {
        needsSpeedoReinit = true;
        needsSpeedoRedraw = true;
      }
    }
  );

  FIS.begin();
  FIS.clearRadioText();

  unsigned long now = millis();
  lastSpeedSampleMs = now;
  lastStalkChangeMs = now;
  rawStalkPressed = (digitalRead(STALK_BTN_PIN) == LOW);
  stableStalkPressed = rawStalkPressed;
  if (stableStalkPressed) {
    stalkPressStartMs = now;
  }

  lastLightState = readLightPriority();
  drawTopLightStatus(lastLightState);
  needsRadioRedraw = false;
}

void loop()
{
  unsigned long now = millis();

  // Keep FIS connection and frame queue active
  FIS.update();

  // Expire pending double-tap window if no second fast tap occurs in time
  if (waitingForSecondTap && ((now - firstTapTimeMs) > DOUBLE_TAP_WINDOW_MS)) {
    waitingForSecondTap = false;
  }

  // 1. Stalk button fast double-tap toggle (LOW = pressed)
  bool currentRawPressed = (digitalRead(STALK_BTN_PIN) == LOW);
  if (currentRawPressed != rawStalkPressed) {
    rawStalkPressed = currentRawPressed;
    lastStalkChangeMs = now;
  }

  if ((now - lastStalkChangeMs) >= DEBOUNCE_MS) {
    if (currentRawPressed != stableStalkPressed) {
      stableStalkPressed = currentRawPressed;

      if (stableStalkPressed) {
        stalkPressStartMs = now;
      } else {
        unsigned long pressDuration = now - stalkPressStartMs;
        if (pressDuration <= FAST_PRESS_MAX_MS) {
          if (!waitingForSecondTap) {
            // First fast tap recorded; wait for second fast tap
            waitingForSecondTap = true;
            firstTapTimeMs = now;
          } else if ((now - firstTapTimeMs) <= DOUBLE_TAP_WINDOW_MS) {
            // Second fast tap within window -> toggle speedometer page
            waitingForSecondTap = false;
            if (!speedoMenuActive) {
              enterSpeedoPage();
            } else {
              exitSpeedoPage();
            }
          } else {
            // Window expired; treat this fast tap as a new first tap
            firstTapTimeMs = now;
          }
        } else {
          // Slow/normal press cancels any pending double-tap
          waitingForSecondTap = false;
        }
      }
    }
  }

  // 2. Light priority check (radio text line 0)
  LightPriority currentLightState = readLightPriority();
  if (currentLightState != lastLightState) {
    lastLightState = currentLightState;
    needsRadioRedraw = true;
  }

  if (needsRadioRedraw) {
    needsRadioRedraw = false;
    drawTopLightStatus(lastLightState);
  }

  // 3. Non-blocking GALA speed calculation
  if ((now - lastSpeedSampleMs) >= SPEED_SAMPLE_MS) {
    unsigned long elapsedMs = now - lastSpeedSampleMs;
    lastSpeedSampleMs = now;

    unsigned long count = 0;
    noInterrupts();
    count = galaPulses;
    galaPulses = 0;
    interrupts();

    float hz = (count * 1000.0f) / elapsedMs;
    currentFreqHz = hz;
    float rawKmh = (hz * 3600.0f) / PPK;
    currentSpeedKmh = (rawKmh < SPEED_DEADBAND_KMH) ? 0.0f : rawKmh;

    if (speedoMenuActive) {
      needsSpeedoRedraw = true;
    }
  }

  if (speedoMenuActive && needsSpeedoRedraw) {
    bool reinit = needsSpeedoReinit;
    needsSpeedoReinit = false;
    needsSpeedoRedraw = false;
    drawSpeedoPage(currentSpeedKmh, currentFreqHz, reinit);
  }
}
