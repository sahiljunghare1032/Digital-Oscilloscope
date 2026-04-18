#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>

/* ================= TFT ================= */
#define TFT_DC   20
#define TFT_RST  21
#define TFT_CS   22

Adafruit_ST7789 tft(&SPI, TFT_CS, TFT_DC, TFT_RST);

/* ================= SIGNAL ================= */
#define ADC_PIN   26
#define WAVE_PIN  15
#define TRI_PIN   12

/* ================= ENCODERS ================= */
#define ENC1_CLK 4
#define ENC1_DT  5
#define ENC2_CLK 6
#define ENC2_DT  7

volatile int voltIndex = 20;
volatile int timeIndex = 5;
volatile uint8_t lastEnc1State = 0;
volatile uint8_t lastEnc2State = 0;

/* ================= SWITCHES ================= */
#define BTN_RESET  2
#define BTN_HOLD   1

volatile bool holdActive   = false;
volatile bool resetRequest = false;

/* ================= LEDs ================= */
#define LED_RED    10
#define LED_GREEN  11

/* ================= SCREEN ================= */
#define GRAPH_Y  50
#define GRAPH_H  190
#define GRAPH_W  320
#define DISPLAY_SAMPLES 320

/* ================= COLORS ================= */
#define BG_COLOR       ST77XX_WHITE
#define WAVE_COLOR     ST77XX_BLUE
#define TEXT_COLOR     ST77XX_BLACK
#define GRID_COLOR     0xDEFB
#define GRID_MAJOR     0xC618
#define CENTER_COLOR   ST77XX_BLACK
#define PANEL_COLOR    0xC618
#define HOLD_COLOR     ST77XX_RED

/* ================= CONSTANTS ================= */
#define ADC_MAX        4095.0
#define VREF           3.3
#define PIXELS_PER_DIV 25
#define EDGE_THRESHOLD_PX 40

/* ================= FRONT END SCALING ================= */
// ADC 0V    = -15V real
// ADC 1.65V =   0V real
// ADC 3.3V  = +15V real
// Calibration offset: -0.4V to correct for virtual ground drift
#define VIRT_GND        1.65f
#define REAL_VMAX       15.0f
#define CAL_OFFSET      0.4f
#define ADC_TO_REAL(vadc)  (((vadc) - VIRT_GND) * (REAL_VMAX / VIRT_GND) - CAL_OFFSET)

uint16_t buffer[DISPLAY_SAMPLES];
uint8_t  data[DISPLAY_SAMPLES];

/* ================= TIME SCALE ================= */
int timeDelayTable[] = {
  0, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50,
  55, 60, 65, 70, 75, 80, 85, 90, 95, 100,
  105, 110, 115, 120, 125, 130, 135, 140, 145, 150,
  155, 160, 165, 170, 175, 180, 185, 190, 195, 200
};
#define TIME_STEPS (sizeof(timeDelayTable)/sizeof(timeDelayTable[0]))

const float stepTable[TIME_STEPS] = {
  0.010f, 0.010f, 0.010f, 0.010f,
  0.025f, 0.025f, 0.025f, 0.025f,
  0.050f, 0.050f, 0.050f, 0.050f,
  0.100f, 0.100f, 0.100f, 0.100f,
  0.200f, 0.200f, 0.200f, 0.200f,
  0.400f, 0.400f, 0.400f, 0.400f,
  0.600f, 0.600f, 0.600f, 0.600f,
  0.800f, 0.800f, 0.800f, 0.800f,
  1.000f, 1.000f, 1.000f, 1.000f,
  1.000f, 1.000f, 1.000f, 1.000f,
  1.000f
};

/* ================= TRIANGLE ================= */
uint16_t triValue     = 0;
bool     triDirection = true;
#define  TRI_STEP 100

/* ================= LED ================= */
void updateLED() {
  digitalWrite(LED_GREEN, holdActive ? LOW  : HIGH);
  digitalWrite(LED_RED,   holdActive ? HIGH : LOW);
}

/* ================= BUTTON ISRs ================= */
void holdISR() {
  static unsigned long lastDebounce = 0;
  unsigned long now = millis();
  if (now - lastDebounce < 50) return;
  lastDebounce = now;
  holdActive = !holdActive;
  updateLED();
}

void resetISR() {
  static unsigned long lastDebounce = 0;
  unsigned long now = millis();
  if (now - lastDebounce < 50) return;
  lastDebounce = now;
  holdActive   = false;
  resetRequest = true;
  updateLED();
}

/* ================= ENCODERS ================= */
void encoder1ISR() {
  uint8_t state = (digitalRead(ENC1_CLK) << 1) | digitalRead(ENC1_DT);
  if ((lastEnc1State == 0b00 && state == 0b01) ||
      (lastEnc1State == 0b01 && state == 0b11) ||
      (lastEnc1State == 0b11 && state == 0b10) ||
      (lastEnc1State == 0b10 && state == 0b00)) voltIndex++;
  else if ((lastEnc1State == 0b00 && state == 0b10) ||
           (lastEnc1State == 0b10 && state == 0b11) ||
           (lastEnc1State == 0b11 && state == 0b01) ||
           (lastEnc1State == 0b01 && state == 0b00)) voltIndex--;
  voltIndex = constrain(voltIndex, 0, 80);
  lastEnc1State = state;
}

void encoder2ISR() {
  uint8_t state = (digitalRead(ENC2_CLK) << 1) | digitalRead(ENC2_DT);
  if ((lastEnc2State == 0b00 && state == 0b01) ||
      (lastEnc2State == 0b01 && state == 0b11) ||
      (lastEnc2State == 0b11 && state == 0b10) ||
      (lastEnc2State == 0b10 && state == 0b00)) timeIndex++;
  else if ((lastEnc2State == 0b00 && state == 0b10) ||
           (lastEnc2State == 0b10 && state == 0b11) ||
           (lastEnc2State == 0b11 && state == 0b01) ||
           (lastEnc2State == 0b01 && state == 0b00)) timeIndex--;
  timeIndex = constrain(timeIndex, 0, TIME_STEPS - 1);
  lastEnc2State = state;
}

/* ================= SETUP ================= */
void setup() {
  pinMode(WAVE_PIN, OUTPUT);
  analogWriteFreq(1000);
  analogWrite(WAVE_PIN, 128);

  pinMode(TRI_PIN, OUTPUT);
  analogWriteRange(4095);

  pinMode(ENC1_CLK, INPUT_PULLUP);
  pinMode(ENC1_DT,  INPUT_PULLUP);
  pinMode(ENC2_CLK, INPUT_PULLUP);
  pinMode(ENC2_DT,  INPUT_PULLUP);

  pinMode(BTN_HOLD,  INPUT_PULLUP);
  pinMode(BTN_RESET, INPUT_PULLUP);

  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_RED,   OUTPUT);
  digitalWrite(LED_GREEN, HIGH);
  digitalWrite(LED_RED,   LOW);

  lastEnc1State = (digitalRead(ENC1_CLK) << 1) | digitalRead(ENC1_DT);
  lastEnc2State = (digitalRead(ENC2_CLK) << 1) | digitalRead(ENC2_DT);

  attachInterrupt(digitalPinToInterrupt(ENC1_CLK), encoder1ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC1_DT),  encoder1ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_CLK), encoder2ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_DT),  encoder2ISR, CHANGE);

  attachInterrupt(digitalPinToInterrupt(BTN_HOLD),  holdISR,  FALLING);
  attachInterrupt(digitalPinToInterrupt(BTN_RESET), resetISR, FALLING);

  SPI.begin();
  analogReadResolution(12);

  tft.init(240, 320);
  tft.setRotation(3);
  tft.fillScreen(BG_COLOR);
}

/* ================= LOOP ================= */
void loop() {
  updateTriangle();

  if (resetRequest) {
    resetRequest = false;
    autoScale();
  } else if (!holdActive) {
    captureSamples();
    drawWaveform();
  }

  updateMeasurements();
}

/* ================= TRIANGLE ================= */
void updateTriangle() {
  if (triDirection) {
    triValue += TRI_STEP;
    if (triValue >= 4095) triDirection = false;
  } else {
    triValue -= TRI_STEP;
    if (triValue <= 0) triDirection = true;
  }
  analogWrite(TRI_PIN, triValue);
}

/* ================= CAPTURE ================= */
void captureSamples() {
  int delayTime = timeDelayTable[timeIndex];

  for (int i = 0; i < DISPLAY_SAMPLES; i++) {
    buffer[i] = analogRead(ADC_PIN);
    delayMicroseconds(delayTime);
  }

  float voltsPerDiv   = 0.1 + voltIndex * 0.025;
  float voltsPerPixel = voltsPerDiv / PIXELS_PER_DIV;

  for (int i = 0; i < DISPLAY_SAMPLES; i++) {
    float vadc  = buffer[i] * VREF / ADC_MAX;
    float vreal = ADC_TO_REAL(vadc);
    int y       = (GRAPH_H / 2) - (int)(vreal / voltsPerPixel);
    data[i]     = constrain(y, 0, GRAPH_H);
  }
}

/* ================= AUTO SCALE ================= */
void autoScale() {

  // Step 1: probe capture at current settings
  int delayTime = timeDelayTable[timeIndex];
  for (int i = 0; i < DISPLAY_SAMPLES; i++) {
    buffer[i] = analogRead(ADC_PIN);
    delayMicroseconds(delayTime);
  }

  // Step 2: find min/max in real-world volts
  uint16_t mn = 4095, mx = 0;
  for (int i = 0; i < DISPLAY_SAMPLES; i++) {
    mn = min(mn, buffer[i]);
    mx = max(mx, buffer[i]);
  }

  float vadcMn  = mn * VREF / ADC_MAX;
  float vadcMx  = mx * VREF / ADC_MAX;
  float vrealMn = ADC_TO_REAL(vadcMn);
  float vrealMx = ADC_TO_REAL(vadcMx);
  float vpp_real = vrealMx - vrealMn;

  // Step 3: ideal voltIndex so waveform fills ~80% of GRAPH_H
  if (vpp_real > 0.1f) {
    float divsVisible  = (float)GRAPH_H / (float)PIXELS_PER_DIV;
    float idealVPerDiv = vpp_real / (divsVisible * 0.80f);
    int newVoltIndex   = (int)((idealVPerDiv - 0.1f) / 0.025f + 0.5f);
    voltIndex = constrain(newVoltIndex, 0, 80);
  }

  // Step 4: find frequency via rising edges
  uint16_t threshold = mn + (mx - mn) / 2;
  float usPerSample  = 2.0f + (float)timeDelayTable[timeIndex];


  int  risingEdges = 0;
  int  firstRising = -1;
  int  lastRising  = -1;
  bool prevHigh    = (buffer[0] > threshold);

  for (int i = 1; i < DISPLAY_SAMPLES; i++) {
    bool curHigh = (buffer[i] > threshold);
    if (!prevHigh && curHigh) {
      risingEdges++;
      if (firstRising == -1) firstRising = i;
      lastRising = i;
    }
    prevHigh = curHigh;
  }

  // Step 5: ideal timeIndex for ~2.5 cycles across screen
  if (risingEdges >= 2) {
    float periodSamples    = (float)(lastRising - firstRising) / (float)(risingEdges - 1);
    float periodUs         = periodSamples * usPerSample;
    float idealUsPerSample = (periodUs * 2.5f) / (float)DISPLAY_SAMPLES;

    float bestDiff = 1e9f;
    int   bestIdx  = timeIndex;
    for (int i = 0; i < (int)TIME_STEPS; i++) {
      float candidate = 2.0f + (float)timeDelayTable[i];
      float diff      = fabsf(candidate - idealUsPerSample);
      if (diff < bestDiff) {
        bestDiff = diff;
        bestIdx  = i;
      }
    }
    timeIndex = bestIdx;
  }

  // Step 6: final capture and draw with new settings
  captureSamples();
  drawWaveform();
}

/* ================= FREQUENCY & DUTY ================= */
void calcFreqDuty(float &freqHz, float &dutyPct) {

  freqHz  = 0;
  dutyPct = 0;

  uint16_t mn = 4095, mx = 0;
  for (int i = 0; i < DISPLAY_SAMPLES; i++) {
    mn = min(mn, buffer[i]);
    mx = max(mx, buffer[i]);
  }

  if ((mx - mn) < 200) return;

  uint16_t threshold = mn + (mx - mn) / 2;
  float usPerSample  = 2.0f + (float)timeDelayTable[timeIndex];

  int  risingEdges = 0;
  int  firstRising = -1;
  int  lastRising  = -1;
  bool prevHigh    = (buffer[0] > threshold);

  for (int i = 1; i < DISPLAY_SAMPLES; i++) {
    bool curHigh = (buffer[i] > threshold);
    if (!prevHigh && curHigh) {
      risingEdges++;
      if (firstRising == -1) firstRising = i;
      lastRising = i;
    }
    prevHigh = curHigh;
  }

  if (risingEdges >= 2) {
    float periodSamples = (float)(lastRising - firstRising) / (float)(risingEdges - 1);
    float periodUs      = periodSamples * usPerSample;
    freqHz              = 1000000.0f / periodUs;
  }

  if (risingEdges >= 2) {
    int edge1 = -1, edge2 = -1;
    prevHigh  = (buffer[0] > threshold);
    int edgeCount = 0;

    for (int i = 1; i < DISPLAY_SAMPLES; i++) {
      bool curHigh = (buffer[i] > threshold);
      if (!prevHigh && curHigh) {
        edgeCount++;
        if (edgeCount == 1) edge1 = i;
        if (edgeCount == 2) { edge2 = i; break; }
      }
      prevHigh = curHigh;
    }

    if (edge1 != -1 && edge2 != -1 && edge2 > edge1) {
      int periodLen   = edge2 - edge1;
      int highInCycle = 0;
      for (int i = edge1; i < edge2; i++) {
        if (buffer[i] > threshold) highInCycle++;
      }
      dutyPct = 100.0f * highInCycle / periodLen;
    }
  }
}

/* ================= DRAW ================= */
void drawWaveform() {
  float step = stepTable[constrain(timeIndex, 0, TIME_STEPS - 1)];

  for (int x = 0; x < GRAPH_W; x++) {

    tft.drawFastVLine(x, GRAPH_Y, GRAPH_H, BG_COLOR);

    for (int y = GRAPH_Y; y < GRAPH_Y + GRAPH_H; y++) {
      int gy = y - GRAPH_Y;

      if (gy == GRAPH_H / 2 || x == GRAPH_W / 2) {
        if ((x + y) % 6 < 3)
          tft.drawPixel(x, y, CENTER_COLOR);
      }
      else if ((x % 80 == 0) || (gy % 80 == 0))
        tft.drawPixel(x, y, GRID_MAJOR);
      else if ((x % 20 == 0) || (gy % 20 == 0))
        tft.drawPixel(x, y, GRID_COLOR);
    }

    int   si      = constrain((int)(x * step),       0, DISPLAY_SAMPLES - 2);
    int   si_next = constrain(si + 1,                0, DISPLAY_SAMPLES - 1);
    float frac    = (x * step) - si;
    int   y0      = (int)(data[si] + frac * (data[si_next] - data[si]));

    if (x > 0) {
      int   pi      = constrain((int)((x-1) * step), 0, DISPLAY_SAMPLES - 2);
      int   pi_next = constrain(pi + 1,              0, DISPLAY_SAMPLES - 1);
      float pfrac   = ((x-1) * step) - pi;
      int   y1      = (int)(data[pi] + pfrac * (data[pi_next] - data[pi]));

      int dy = abs(y0 - y1);
      if (dy > EDGE_THRESHOLD_PX)
        tft.drawFastVLine(x, GRAPH_Y + min(y0, y1), dy, WAVE_COLOR);
      else
        tft.drawLine(x - 1, GRAPH_Y + y1, x, GRAPH_Y + y0, WAVE_COLOR);
    }
  }
}

/* ================= MEASURE ================= */
void updateMeasurements() {

  static unsigned long last = 0;
  if (millis() - last < 200) return;
  last = millis();

  // Find min/max of raw buffer
  uint16_t mn = 4095, mx = 0;
  for (int i = 0; i < DISPLAY_SAMPLES; i++) {
    mn = min(mn, buffer[i]);
    mx = max(mx, buffer[i]);
  }

  // Convert to real-world voltages via calibrated macro
  float vadcMn   = mn * VREF / ADC_MAX;
  float vadcMx   = mx * VREF / ADC_MAX;
  float vrealMn  = ADC_TO_REAL(vadcMn);
  float vrealMx  = ADC_TO_REAL(vadcMx);

  // Instantaneous voltage (last sample)
  float vadcNow  = buffer[DISPLAY_SAMPLES - 1] * VREF / ADC_MAX;
  float vrealNow = ADC_TO_REAL(vadcNow);

  float voltsPerDiv = 0.1 + voltIndex * 0.025;

  float freqHz  = 0;
  float dutyPct = 0;
  calcFreqDuty(freqHz, dutyPct);

  tft.fillRect(0, 0, 320, 50, PANEL_COLOR);
  tft.setTextColor(TEXT_COLOR);

  // Row 1: Amplitude | V/div | T
  tft.setCursor(5, 5);
  tft.print("Amp:");
  if (vrealMx >= 0 && vrealMn >= 0) {
    // purely positive
    tft.print(vrealMx, 1);
    tft.print("V");
  } else if (vrealMx <= 0 && vrealMn <= 0) {
    // purely negative
    tft.print(vrealMn, 1);
    tft.print("V");
  } else {
    // bipolar AC
    tft.print("+");
    tft.print(vrealMx, 1);
    tft.print("/");
    tft.print(vrealMn, 1);
    tft.print("V");
  }

  tft.setCursor(175, 5);
  tft.print("V/d:");
  tft.print(voltsPerDiv, 2);

  // HOLD indicator replaces T readout when active
  if (holdActive) {
    tft.setTextColor(HOLD_COLOR);
    tft.setCursor(265, 5);
    tft.print("[HLD]");
    tft.setTextColor(TEXT_COLOR);
  } else {
    tft.setCursor(265, 5);
    tft.print("T:");
    tft.print(timeDelayTable[timeIndex]);
  }

  // Row 2: Freq | Duty | instant voltage
  tft.setCursor(5, 28);
  tft.print("F:");
  if (freqHz >= 1000000.0f) {
    tft.print(freqHz / 1000000.0f, 2);
    tft.print("MHz");
  } else if (freqHz >= 1000.0f) {
    tft.print(freqHz / 1000.0f, 2);
    tft.print("kHz");
  } else if (freqHz > 0) {
    tft.print(freqHz, 1);
    tft.print("Hz");
  } else {
    tft.print("---");
  }

  tft.setCursor(130, 28);
  tft.print("Duty:");
  if (freqHz > 0) {
    tft.print(dutyPct, 1);
    tft.print("%");
  } else {
    tft.print("---");
  }

  // Instantaneous voltage
  tft.setCursor(230, 28);
  tft.print("V:");
  if (vrealNow >= 0) tft.print("+");
  tft.print(vrealNow, 1);
}