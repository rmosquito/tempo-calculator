#include <SPI.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <util/atomic.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32

#define OLED_RESET     -1
#define SCREEN_ADDRESS 0x3C
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

/*
 * Modes:
 * 0 24ppqn
 * 1 16th note
 * 2 Quarter note
 */

const byte runningPin   = 2;
const byte interruptPin = 3;
const byte buttonPin    = 5;

// ---- Tuning knobs ----

// Ignore interrupt edges that occur "too soon" after the previous valid edge.
// This is the main pulse debounce / bounce filter.
// 800–2000us is a common range depending on your source.
static const uint16_t PULSE_DEBOUNCE_US = 1000;

// How long the "beat" indicator stays lit after the last pulse
static const uint32_t BEAT_FLASH_US = 50000;

// OLED refresh rate limit (ms). 33–100ms are typical.
static const uint16_t DISPLAY_PERIOD_MS = 50;

// Show mode screen for this long (ms) after a mode change.
static const uint16_t MODE_OVERLAY_MS = 1000;

// Button debounce
static const uint16_t BUTTON_DEBOUNCE_MS = 30;

// Tempo “dropout”: if no pulses for this long, treat as stopped (ms)
static const uint16_t TEMPO_TIMEOUT_MS = 1500;

// Smoothing window size. Power of 2 makes it cheaper; 16 is a good start.
// Larger = steadier but slower response.
static const uint8_t BUF_LEN = 16;

// ---- Shared with ISR (must be volatile) ----
volatile uint32_t g_lastStampUs = 0;

volatile uint32_t g_intervals[BUF_LEN];
volatile uint8_t  g_wrIdx = 0;
volatile uint8_t  g_count = 0;
volatile uint32_t g_sumIntervals = 0;

// ---- UI / state ----
float   bpm = 0.0f;
uint8_t mode = 0;

bool is_running = true;
bool is_beat    = false;

uint32_t modeOverlayUntilMs = 0;
uint32_t lastDisplayMs = 0;

// Button debounce state
bool     btnReading = true;      // raw read (HIGH = not pressed with pullup)
bool     btnStable  = true;      // debounced stable state
uint32_t btnLastChangeMs = 0;

static inline float numeratorForMode(uint8_t m) {
  // bpm = numerator / average_interval_us
  // 24 PPQN: 60,000,000 / (dt * 24) = 2,500,000 / dt
  // 16th :   60,000,000 / (dt * 4)  = 15,000,000 / dt
  // quarter: 60,000,000 / dt
  switch (m) {
    case 0: return  2500000.0f;
    case 1: return 15000000.0f;
    default: return 60000000.0f;
  }
}

static void resetAverager() {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    g_lastStampUs = 0;
    g_wrIdx = 0;
    g_count = 0;
    g_sumIntervals = 0;
    for (uint8_t k = 0; k < BUF_LEN; k++) g_intervals[k] = 0;
  }
}

void setup() {
  pinMode(interruptPin, INPUT);      // pulldown on hardware IIRC
  pinMode(runningPin, INPUT);
  pinMode(buttonPin, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(interruptPin), isr, RISING);

  if (!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
    for(;;);
  }

  display.setRotation(3);
  display.clearDisplay();
  display.display();

  // Optional: speed up I2C if your wiring/device supports it
  // Wire.setClock(400000);

  resetAverager();
}

void loop() {
  // --- running indicator ---
  is_running = (digitalRead(runningPin) != 0);

  // --- button handling (debounced, edge-triggered) ---
  handleButton();

  // --- compute bpm + beat indicator from ISR data ---
  updateTempoAndBeat();

  // --- draw at a controlled rate ---
  const uint32_t nowMs = millis();
  if ((uint32_t)(nowMs - lastDisplayMs) >= DISPLAY_PERIOD_MS) {
    lastDisplayMs = nowMs;

    if ((int32_t)(modeOverlayUntilMs - nowMs) > 0) {
      drawModeScreen();
    } else {
      drawTempoScreen();
    }
  }
}

// -------------------- Button debounce --------------------

void handleButton() {
  const uint32_t nowMs = millis();
  bool reading = (digitalRead(buttonPin) != 0); // HIGH = not pressed

  if (reading != btnReading) {
    btnReading = reading;
    btnLastChangeMs = nowMs;
  }

  // If stable for long enough, accept as debounced
  if ((uint32_t)(nowMs - btnLastChangeMs) >= BUTTON_DEBOUNCE_MS) {
    if (btnStable != btnReading) {
      btnStable = btnReading;

      // Act on press (transition to LOW)
      if (btnStable == false) {
        modePress();
      }
    }
  }
}

void modePress() {
  mode = (mode + 1) % 3;
  modeOverlayUntilMs = millis() + MODE_OVERLAY_MS;

  // No need to reset averager for a mode change; same pulses, different scaling.
  // But if you want the display to "snap" quicker after mode change, uncomment:
  // resetAverager();
}

// -------------------- Tempo math --------------------

void updateTempoAndBeat() {
  uint32_t sum;
  uint8_t  count;
  uint32_t lastStamp;

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    sum = g_sumIntervals;
    count = g_count;
    lastStamp = g_lastStampUs;
  }

  // Beat indicator
  if (lastStamp != 0) {
    uint32_t ageUs = (uint32_t)(micros() - lastStamp);
    is_beat = (ageUs < BEAT_FLASH_US);
  } else {
    is_beat = false;
  }

  // Tempo timeout (treat as stopped)
  if (lastStamp != 0) {
    uint32_t ageMs = (uint32_t)((micros() - lastStamp) / 1000UL);
    if (ageMs > TEMPO_TIMEOUT_MS) {
      bpm = 0.0f;
      // Optionally clear the averager so it restarts clean:
      // resetAverager();
      return;
    }
  }

  // Need at least a few samples
  if (count < 4) return;

  uint32_t avg = sum / count;
  if (avg == 0) return;

  bpm = numeratorForMode(mode) / (float)avg;
}

// -------------------- OLED drawing --------------------

void drawModeScreen() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor(32, 0);

  if (mode == 0) {
    display.println("24");
    display.println("P");
    display.println("P");
    display.println("Q");
    display.println("N");
  } else if (mode == 1) {
    display.println("1");
    display.println("/");
    display.println("16");
    display.println("th");
  } else {
    display.println("1");
    display.println("/");
    display.println("4");
    display.println("th");
  }

  display.display();
}

static void bpmTo3Chars(uint16_t v, char out[4]) {
  // Right-aligned width 3, space padded: " 85" or "120"
  out[0] = ' ';
  out[1] = ' ';
  out[2] = ' ';
  out[3] = '\0';

  if (v > 999) v = 999;

  out[2] = char('0' + (v % 10));
  v /= 10;
  if (v) {
    out[1] = char('0' + (v % 10));
    v /= 10;
  }
  if (v) {
    out[0] = char('0' + (v % 10));
  }
}

void drawTempoScreen() {
  // Convert to 3 chars without float formatting overhead
  uint16_t bpm_int = (bpm <= 0.0f) ? 0 : (uint16_t)(bpm + 0.5f);

  char digits[4];
  bpmTo3Chars(bpm_int, digits);

  int x_offset = 0;
  int y_offset = 0;

  // If it's a 2-digit number, nudge the vertical layout
  if (digits[0] == ' ') {
    x_offset = 4;
    y_offset = -16;
  }

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  // Big vertical digits
  display.setTextSize(4);
  display.setCursor(8, y_offset);
  display.print(digits[0]);
  display.setCursor(8, y_offset + 32);
  display.print(digits[1]);
  display.setCursor(8, y_offset + 64);
  display.print(digits[2]);

  // "Less rounded" one-decimal display without float print
  // (bpm * 10) rounded
  uint16_t bpm10 = (bpm <= 0.0f) ? 0 : (uint16_t)(bpm * 10.0f + 0.5f);
  display.setTextSize(1);
  display.setCursor(2 + x_offset, 100);
  display.print(bpm10 / 10);
  display.print('.');
  display.print(bpm10 % 10);

  // Play symbol
  display.drawTriangle(4, 127, 4, 117, 14, 122, SSD1306_WHITE);
  if (is_running) {
    display.fillTriangle(4, 127, 4, 117, 14, 122, SSD1306_WHITE);
  }

  // Beat symbol
  display.drawCircle(26, 122, 5, SSD1306_WHITE);
  if (is_beat) {
    display.fillCircle(26, 122, 5, SSD1306_WHITE);
  }

  display.display();
}

// -------------------- ISR --------------------

void isr() {
  const uint32_t now = micros();

  // First pulse: just seed the timestamp
  if (g_lastStampUs == 0) {
    g_lastStampUs = now;
    return;
  }

  const uint32_t dt = now - g_lastStampUs;

  // Debounce / reject bounce edges: ignore very short intervals
  if (dt < PULSE_DEBOUNCE_US) {
    return;
  }

  g_lastStampUs = now;

  const uint8_t idx = g_wrIdx;

  if (g_count < BUF_LEN) {
    g_count++;
  } else {
    // Buffer full: remove the sample we’re about to overwrite
    g_sumIntervals -= g_intervals[idx];
  }

  g_intervals[idx] = dt;
  g_sumIntervals += dt;

  g_wrIdx = (uint8_t)((idx + 1) % BUF_LEN);
}
