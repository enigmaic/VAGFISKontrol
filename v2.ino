#include <TLBFISLib.h>
#include <SoftwareSerial.h>
#include <SPI.h>
#include <avr/pgmspace.h>

// Hardware configuration
#define SPI_INSTANCE          SPI
#define ENA_PIN               9

#define LOW_BEAM_PIN          4     // INPUT_PULLUP: HIGH = low beams ON, LOW = OFF (pulled to GND)
#define PARKING_PIN           5     // INPUT_PULLUP: HIGH = parking lights ON, LOW = OFF (pulled to GND)
#define STALK_BTN_PIN         3     // INPUT_PULLUP: LOW = stalk button pressed
#define GALA_PIN              2     // INT0: GALA speed pulse input (FALLING edge)

#define ESP_RX_PIN            6     // ESP32 TX -> Uno D6 (active only on PAGE_MEDIA)
#define ESP_TX_PIN            7     // Unused (one-way ESP32 -> Uno)
#define ESP_BAUD              9600

#define SCREEN_SIZE           TLBFISLib::HALFSCREEN

// Half-screen area is 64x48 px.
// Each digit is 20 px wide x 30 px tall -> 3 bytes/row * 30 rows = 90 bytes in PROGMEM.
const uint8_t DIGIT_W = 20;
const uint8_t DIGIT_H = 30;
const int16_t DIGIT_GAP_X = 4;
const int16_t DIGIT_Y = 14;

enum LightPriority : uint8_t {
  LIGHT_NONE = 0,
  LIGHT_PARKING = 1,
  LIGHT_LOW_BEAM = 2
};

enum ActivePage : uint8_t {
  PAGE_NONE = 0,
  PAGE_SPEEDO = 1,
  PAGE_MEDIA = 2
};

// Speed calibration & filtering
// Tune via: PPK_new = PPK * (shownKmh / actualKmh)
const float PPK = 4984.0f;
const float SPEED_DEADBAND_KMH = 3.5f;               // Keeps standstill jitter at 0 KM/H
const float SPEED_SMOOTHING_ALPHA = 0.20f;          // 0.0..1.0 (higher = faster response, less smoothing)
const unsigned long MIN_PULSE_INTERVAL_US = 400;     // Rejects rapid noise/ringing edges (< 400 us apart)
const unsigned long SPEED_SAMPLE_MS = 1000;
const unsigned long DEBOUNCE_MS = 35;
const unsigned long FAST_PRESS_MAX_MS = 250;         // Max press duration (ms) for each tap
const unsigned long DOUBLE_TAP_WINDOW_MS = 400;      // Max gap (ms) between first and second fast tap

// 20x30 bold digits (0..9) in PROGMEM (MSB-first per row, 3 bytes per row, 30 rows)
const uint8_t DIGIT_0[90] PROGMEM = {
  0x0F,0xF0,0x00, 0x3F,0xFC,0x00, 0x7F,0xFE,0x00, 0x78,0x1E,0x00, 0x70,0x0E,0x00,
  0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00,
  0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00,
  0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00,
  0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00,
  0x70,0x0E,0x00, 0x78,0x1E,0x00, 0x7F,0xFE,0x00, 0x3F,0xFC,0x00, 0x0F,0xF0,0x00
};

const uint8_t DIGIT_1[90] PROGMEM = {
  0x01,0xC0,0x00, 0x03,0xC0,0x00, 0x07,0xC0,0x00, 0x1F,0xC0,0x00, 0x3F,0xC0,0x00,
  0x07,0xC0,0x00, 0x07,0xC0,0x00, 0x07,0xC0,0x00, 0x07,0xC0,0x00, 0x07,0xC0,0x00,
  0x07,0xC0,0x00, 0x07,0xC0,0x00, 0x07,0xC0,0x00, 0x07,0xC0,0x00, 0x07,0xC0,0x00,
  0x07,0xC0,0x00, 0x07,0xC0,0x00, 0x07,0xC0,0x00, 0x07,0xC0,0x00, 0x07,0xC0,0x00,
  0x07,0xC0,0x00, 0x07,0xC0,0x00, 0x07,0xC0,0x00, 0x07,0xC0,0x00, 0x07,0xC0,0x00,
  0x07,0xC0,0x00, 0x07,0xC0,0x00, 0x7F,0xFF,0x00, 0x7F,0xFF,0x00, 0x7F,0xFF,0x00
};

const uint8_t DIGIT_2[90] PROGMEM = {
  0x0F,0xF0,0x00, 0x3F,0xFC,0x00, 0x7F,0xFE,0x00, 0x78,0x1E,0x00, 0x70,0x0E,0x00,
  0x00,0x0E,0x00, 0x00,0x0E,0x00, 0x00,0x0E,0x00, 0x00,0x1C,0x00, 0x00,0x38,0x00,
  0x00,0x70,0x00, 0x00,0xE0,0x00, 0x01,0xC0,0x00, 0x03,0x80,0x00, 0x07,0x00,0x00,
  0x0E,0x00,0x00, 0x1C,0x00,0x00, 0x38,0x00,0x00, 0x70,0x00,0x00, 0x70,0x00,0x00,
  0x70,0x00,0x00, 0x70,0x00,0x00, 0x70,0x00,0x00, 0x70,0x00,0x00, 0x70,0x00,0x00,
  0x70,0x00,0x00, 0x70,0x00,0x00, 0x7F,0xFE,0x00, 0x7F,0xFE,0x00, 0x7F,0xFE,0x00
};

const uint8_t DIGIT_3[90] PROGMEM = {
  0x0F,0xF0,0x00, 0x3F,0xFC,0x00, 0x7F,0xFE,0x00, 0x78,0x1E,0x00, 0x00,0x0E,0x00,
  0x00,0x0E,0x00, 0x00,0x0E,0x00, 0x00,0x0E,0x00, 0x00,0x1C,0x00, 0x00,0x78,0x00,
  0x0F,0xF0,0x00, 0x0F,0xF0,0x00, 0x00,0x78,0x00, 0x00,0x1C,0x00, 0x00,0x0E,0x00,
  0x00,0x0E,0x00, 0x00,0x0E,0x00, 0x00,0x0E,0x00, 0x00,0x0E,0x00, 0x00,0x0E,0x00,
  0x00,0x0E,0x00, 0x00,0x0E,0x00, 0x00,0x0E,0x00, 0x00,0x0E,0x00, 0x00,0x0E,0x00,
  0x00,0x0E,0x00, 0x78,0x1E,0x00, 0x7F,0xFE,0x00, 0x3F,0xFC,0x00, 0x0F,0xF0,0x00
};

const uint8_t DIGIT_4[90] PROGMEM = {
  0x00,0x3C,0x00, 0x00,0x7C,0x00, 0x00,0xFC,0x00, 0x01,0xDC,0x00, 0x03,0x9C,0x00,
  0x07,0x1C,0x00, 0x0E,0x1C,0x00, 0x1C,0x1C,0x00, 0x38,0x1C,0x00, 0x70,0x1C,0x00,
  0x70,0x1C,0x00, 0x70,0x1C,0x00, 0x70,0x1C,0x00, 0x70,0x1C,0x00, 0x7F,0xFF,0x00,
  0x7F,0xFF,0x00, 0x7F,0xFF,0x00, 0x00,0x1C,0x00, 0x00,0x1C,0x00, 0x00,0x1C,0x00,
  0x00,0x1C,0x00, 0x00,0x1C,0x00, 0x00,0x1C,0x00, 0x00,0x1C,0x00, 0x00,0x1C,0x00,
  0x00,0x1C,0x00, 0x00,0x1C,0x00, 0x00,0x1C,0x00, 0x00,0x1C,0x00, 0x00,0x1C,0x00
};

const uint8_t DIGIT_5[90] PROGMEM = {
  0x7F,0xFE,0x00, 0x7F,0xFE,0x00, 0x7F,0xFE,0x00, 0x70,0x00,0x00, 0x70,0x00,0x00,
  0x70,0x00,0x00, 0x70,0x00,0x00, 0x70,0x00,0x00, 0x70,0x00,0x00, 0x70,0x00,0x00,
  0x7F,0xF0,0x00, 0x7F,0xFC,0x00, 0x78,0x1E,0x00, 0x00,0x0E,0x00, 0x00,0x0E,0x00,
  0x00,0x0E,0x00, 0x00,0x0E,0x00, 0x00,0x0E,0x00, 0x00,0x0E,0x00, 0x00,0x0E,0x00,
  0x00,0x0E,0x00, 0x00,0x0E,0x00, 0x00,0x0E,0x00, 0x00,0x0E,0x00, 0x00,0x0E,0x00,
  0x00,0x0E,0x00, 0x78,0x1E,0x00, 0x7F,0xFE,0x00, 0x3F,0xFC,0x00, 0x0F,0xF0,0x00
};

const uint8_t DIGIT_6[90] PROGMEM = {
  0x0F,0xF0,0x00, 0x3F,0xFC,0x00, 0x7F,0xFE,0x00, 0x78,0x1E,0x00, 0x70,0x00,0x00,
  0x70,0x00,0x00, 0x70,0x00,0x00, 0x70,0x00,0x00, 0x70,0x00,0x00, 0x70,0x00,0x00,
  0x7F,0xF0,0x00, 0x7F,0xFC,0x00, 0x78,0x1E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00,
  0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00,
  0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00,
  0x70,0x0E,0x00, 0x78,0x1E,0x00, 0x7F,0xFE,0x00, 0x3F,0xFC,0x00, 0x0F,0xF0,0x00
};

const uint8_t DIGIT_7[90] PROGMEM = {
  0x7F,0xFE,0x00, 0x7F,0xFE,0x00, 0x7F,0xFE,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00,
  0x00,0x0E,0x00, 0x00,0x1C,0x00, 0x00,0x1C,0x00, 0x00,0x38,0x00, 0x00,0x38,0x00,
  0x00,0x70,0x00, 0x00,0x70,0x00, 0x00,0xE0,0x00, 0x00,0xE0,0x00, 0x01,0xC0,0x00,
  0x01,0xC0,0x00, 0x03,0x80,0x00, 0x03,0x80,0x00, 0x07,0x00,0x00, 0x07,0x00,0x00,
  0x0E,0x00,0x00, 0x0E,0x00,0x00, 0x1C,0x00,0x00, 0x1C,0x00,0x00, 0x38,0x00,0x00,
  0x38,0x00,0x00, 0x70,0x00,0x00, 0x70,0x00,0x00, 0x70,0x00,0x00, 0x70,0x00,0x00
};

const uint8_t DIGIT_8[90] PROGMEM = {
  0x0F,0xF0,0x00, 0x3F,0xFC,0x00, 0x7F,0xFE,0x00, 0x78,0x1E,0x00, 0x70,0x0E,0x00,
  0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x78,0x1E,0x00,
  0x3F,0xFC,0x00, 0x0F,0xF0,0x00, 0x3F,0xFC,0x00, 0x78,0x1E,0x00, 0x70,0x0E,0x00,
  0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00,
  0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00,
  0x70,0x0E,0x00, 0x78,0x1E,0x00, 0x7F,0xFE,0x00, 0x3F,0xFC,0x00, 0x0F,0xF0,0x00
};

const uint8_t DIGIT_9[90] PROGMEM = {
  0x0F,0xF0,0x00, 0x3F,0xFC,0x00, 0x7F,0xFE,0x00, 0x78,0x1E,0x00, 0x70,0x0E,0x00,
  0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00,
  0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x70,0x0E,0x00, 0x78,0x1E,0x00,
  0x3F,0xFE,0x00, 0x0F,0xFE,0x00, 0x00,0x0E,0x00, 0x00,0x0E,0x00, 0x00,0x0E,0x00,
  0x00,0x0E,0x00, 0x00,0x0E,0x00, 0x00,0x0E,0x00, 0x00,0x0E,0x00, 0x00,0x0E,0x00,
  0x00,0x0E,0x00, 0x78,0x1E,0x00, 0x7F,0xFE,0x00, 0x3F,0xFC,0x00, 0x0F,0xF0,0x00
};

const uint8_t* const DIGIT_PTRS[10] PROGMEM = {
  DIGIT_0, DIGIT_1, DIGIT_2, DIGIT_3, DIGIT_4,
  DIGIT_5, DIGIT_6, DIGIT_7, DIGIT_8, DIGIT_9
};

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
SoftwareSerial espSerial(ESP_RX_PIN, ESP_TX_PIN);

// GALA interrupt counter and edge guard
volatile unsigned long galaPulses = 0;
volatile unsigned long lastPulseMicros = 0;

// Flags set from FIS.errorFunction() to force redraw after bus errors/popups
volatile bool needsRadioRedraw = true;
volatile bool needsPageRedraw = false;
volatile bool needsPageReinit = false;

// Page and button states
LightPriority lastLightState = LIGHT_NONE;
ActivePage currentPage = PAGE_NONE;
ActivePage lastClosedPage = PAGE_SPEEDO;

bool rawStalkPressed = false;
bool stableStalkPressed = false;
unsigned long lastStalkChangeMs = 0;
unsigned long stalkPressStartMs = 0;
bool waitingForSecondTap = false;
unsigned long firstTapTimeMs = 0;
bool singleTapPending = false;
unsigned long singleTapDeadlineMs = 0;

// Speed timing and filtered values
unsigned long lastSpeedSampleMs = 0;
bool speedFilterInitialized = false;
float filteredFreqHz = 0.0f;
float currentSpeedKmh = 0.0f;
float currentFreqHz = 0.0f;

// ESP32 serial state (only active on PAGE_MEDIA)
bool espListening = false;
bool syncedToNewline = false;
char serialLineBuf[48];
uint8_t serialLineLen = 0;
char trackTitle[24] = "NO TRACK";
char trackArtist[24] = "";
bool mediaUpdated = false;

void onGalaPulse()
{
  unsigned long nowUs = micros();
  if ((nowUs - lastPulseMicros) >= MIN_PULSE_INTERVAL_US) {
    lastPulseMicros = nowUs;
    galaPulses++;
  }
}

void setEspListening(bool enable)
{
  if (enable && !espListening) {
    syncedToNewline = false;
    serialLineLen = 0;
    espSerial.begin(ESP_BAUD);
    espListening = true;
  } else if (!enable && espListening) {
    espSerial.end();
    espListening = false;
    syncedToNewline = false;
    serialLineLen = 0;
  }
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

void drawBigSpeedDigits(int speedRounded)
{
  if (speedRounded < 0) {
    speedRounded = 0;
  }
  if (speedRounded > 999) {
    speedRounded = 999;
  }

  char digitsStr[4];
  snprintf(digitsStr, sizeof(digitsStr), "%d", speedRounded);
  uint8_t count = strlen(digitsStr);

  // Use a clear workspace for the digits region so changing digit counts
  // (e.g. 100 -> 74) never leaves stray pixels behind.
  int16_t gapX = (count >= 3) ? 1 : DIGIT_GAP_X;
  int16_t totalWidth = (int16_t)count * DIGIT_W + (int16_t)(count - 1) * gapX;
  if (totalWidth > 64) {
    totalWidth = 64;
  }
  int16_t startX = (64 - totalWidth) / 2;

  FIS.setWorkspace(0, DIGIT_Y, 64, DIGIT_H, true);

  for (uint8_t i = 0; i < count; i++) {
    uint8_t d = (uint8_t)(digitsStr[i] - '0');
    const uint8_t* bmpPtr = (const uint8_t*)pgm_read_ptr(&DIGIT_PTRS[d]);
    int16_t xPos = startX + (int16_t)i * (DIGIT_W + gapX);
    FIS.drawBitmap(xPos, 0, DIGIT_W, DIGIT_H, bmpPtr);
  }
}

void drawSpeedoPage(float kmh, bool reinitScreen)
{
  if (reinitScreen) {
    FIS.initScreen(SCREEN_SIZE);
  }

  int speedRounded = (int)(kmh + 0.5f);
  if (speedRounded < 0) {
    speedRounded = 0;
  }

  FIS.setFont(TLBFISLib::COMPACT);
  FIS.setTextAlignment(TLBFISLib::CENTER);
  FIS.writeText(0, 1, "KM/H");

  drawBigSpeedDigits(speedRounded);
}

void drawMediaPage(bool reinitScreen)
{
  if (reinitScreen) {
    FIS.initScreen(SCREEN_SIZE);
  } else {
    FIS.setWorkspace(0, 0, 64, 48, true);
  }

  FIS.setFont(TLBFISLib::COMPACT);
  FIS.setTextAlignment(TLBFISLib::LEFT);
  FIS.writeText(0, 1, "PLAYING");

  FIS.writeText(0, 16, trackTitle);
  if (trackArtist[0] != '\0') {
    FIS.writeText(0, 30, trackArtist);
  }
}

void openPage(ActivePage page)
{
  currentPage = page;
  needsPageRedraw = false;
  needsPageReinit = false;

  if (currentPage == PAGE_NONE) {
    setEspListening(false);
    FIS.turnOff();
    needsRadioRedraw = true;
    return;
  }

  setEspListening(currentPage == PAGE_MEDIA);
  FIS.initScreen(SCREEN_SIZE);

  if (currentPage == PAGE_SPEEDO) {
    drawSpeedoPage(currentSpeedKmh, false);
  } else if (currentPage == PAGE_MEDIA) {
    drawMediaPage(false);
  }
}

void executeSingleTap()
{
  if (currentPage == PAGE_SPEEDO) {
    openPage(PAGE_MEDIA);
  } else if (currentPage == PAGE_MEDIA) {
    openPage(PAGE_SPEEDO);
  }
}

void executeDoubleTap()
{
  waitingForSecondTap = false;
  singleTapPending = false;

  if (currentPage != PAGE_NONE) {
    lastClosedPage = currentPage;
    openPage(PAGE_NONE);
  } else {
    ActivePage target = (lastClosedPage != PAGE_NONE) ? lastClosedPage : PAGE_SPEEDO;
    openPage(target);
  }
}

void handleMediaLine(const char* line)
{
  if (strncmp(line, "T:", 2) == 0) {
    strlcpy(trackTitle, line + 2, sizeof(trackTitle));
    mediaUpdated = true;
  } else if (strncmp(line, "A:", 2) == 0) {
    strlcpy(trackArtist, line + 2, sizeof(trackArtist));
    mediaUpdated = true;
  } else if (strncmp(line, "M:", 2) == 0) {
    const char* sep = strstr(line + 2, " - ");
    if (sep != nullptr) {
      size_t titleLen = (size_t)(sep - (line + 2));
      if (titleLen >= sizeof(trackTitle)) {
        titleLen = sizeof(trackTitle) - 1;
      }
      memcpy(trackTitle, line + 2, titleLen);
      trackTitle[titleLen] = '\0';
      strlcpy(trackArtist, sep + 3, sizeof(trackArtist));
    } else {
      strlcpy(trackTitle, line + 2, sizeof(trackTitle));
      trackArtist[0] = '\0';
    }
    mediaUpdated = true;
  }
}

void pollEspSerial()
{
  if (!espListening || currentPage != PAGE_MEDIA) {
    return;
  }

  while (espSerial.available() > 0) {
    char c = (char)espSerial.read();

    if (!syncedToNewline) {
      if (c == '\n') {
        syncedToNewline = true;
        serialLineLen = 0;
      }
      continue;
    }

    if (c == '\r') {
      continue;
    }

    if (c == '\n') {
      serialLineBuf[serialLineLen] = '\0';
      if (serialLineLen > 0) {
        handleMediaLine(serialLineBuf);
      }
      serialLineLen = 0;
    } else if (serialLineLen < (sizeof(serialLineBuf) - 1)) {
      serialLineBuf[serialLineLen++] = c;
    } else {
      // Overflow guard: drop corrupted/overlong line until next '\n'
      serialLineLen = 0;
      syncedToNewline = false;
    }
  }

  if (mediaUpdated) {
    mediaUpdated = false;
    needsPageRedraw = true;
  }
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
      if (currentPage != PAGE_NONE) {
        needsPageReinit = true;
        needsPageRedraw = true;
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

  // Read ESP32 UART only when on the playback page
  pollEspSerial();

  // Expire pending double-tap window if no second fast tap arrives
  if (waitingForSecondTap && ((now - firstTapTimeMs) > DOUBLE_TAP_WINDOW_MS)) {
    waitingForSecondTap = false;
  }

  // Commit deferred single tap once the double-tap window has elapsed
  if (singleTapPending && ((long)(now - singleTapDeadlineMs) >= 0)) {
    singleTapPending = false;
    executeSingleTap();
  }

  // 1. Stalk button single-tap (cycle pages) & fast double-tap (exit / reopen last)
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
            waitingForSecondTap = true;
            firstTapTimeMs = now;
            if (currentPage != PAGE_NONE) {
              singleTapPending = true;
              singleTapDeadlineMs = now + DOUBLE_TAP_WINDOW_MS;
            }
          } else if ((now - firstTapTimeMs) <= DOUBLE_TAP_WINDOW_MS) {
            executeDoubleTap();
          } else {
            firstTapTimeMs = now;
            if (currentPage != PAGE_NONE) {
              singleTapPending = true;
              singleTapDeadlineMs = now + DOUBLE_TAP_WINDOW_MS;
            }
          }
        } else {
          waitingForSecondTap = false;
          singleTapPending = false;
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

    float rawHz = (count * 1000.0f) / elapsedMs;
    if (!speedFilterInitialized) {
      filteredFreqHz = rawHz;
      speedFilterInitialized = true;
    } else {
      filteredFreqHz = (SPEED_SMOOTHING_ALPHA * rawHz) +
                       ((1.0f - SPEED_SMOOTHING_ALPHA) * filteredFreqHz);
    }

    currentFreqHz = filteredFreqHz;
    float rawKmh = (currentFreqHz * 3600.0f) / PPK;
    currentSpeedKmh = (rawKmh < SPEED_DEADBAND_KMH) ? 0.0f : rawKmh;

    if (currentPage == PAGE_SPEEDO) {
      needsPageRedraw = true;
    }
  }

  if (currentPage != PAGE_NONE && needsPageRedraw) {
    bool reinit = needsPageReinit;
    needsPageReinit = false;
    needsPageRedraw = false;

    if (currentPage == PAGE_SPEEDO) {
      drawSpeedoPage(currentSpeedKmh, reinit);
    } else if (currentPage == PAGE_MEDIA) {
      drawMediaPage(reinit);
    }
  }
}
