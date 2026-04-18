#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>

/* ================= TFT ================= */
#define TFT_CS   20
#define TFT_DC   17
#define TFT_RST  16

Adafruit_ST7789 tft(&SPI, TFT_CS, TFT_DC, TFT_RST);

/* ================= SIGNAL ================= */
#define ADC_PIN   26
#define WAVE_PIN  22
#define TRI_PIN   21

/* ================= ENCODERS ================= */
#define ENC1_CLK 4
#define ENC1_DT  5
#define ENC2_CLK 6
#define ENC2_DT  7

volatile int voltIndex = 20;
volatile int timeIndex = 5;
volatile uint8_t lastEnc1State = 0;
volatile uint8_t lastEnc2State = 0;

/* ================= SCREEN ================= */
#define GRAPH_Y  30
#define GRAPH_H  200
#define GRAPH_W  320
#define DISPLAY_SAMPLES 320

/* ================= COLORS (INVERTED) ================= */
#define BG_COLOR       ST77XX_WHITE
#define WAVE_COLOR       ST77XX_BLUE   // yellow
#define TEXT_COLOR     ST77XX_BLACK
#define GRID_COLOR      0xDEFB    // light gray → visible on white
#define GRID_MAJOR     0xC618    // darker grid
#define CENTER_COLOR   ST77XX_BLACK
#define PANEL_COLOR    0xC618      // light gray panel

/* ================= CONSTANTS ================= */
#define ADC_MAX 4095.0
#define VREF    3.3
#define PIXELS_PER_DIV 25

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

/* ================= TRIANGLE ================= */
uint16_t triValue = 0;
bool triDirection = true;
#define TRI_STEP 100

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
  analogWriteFreq(6000);
  analogWrite(WAVE_PIN, 38);

  pinMode(TRI_PIN, OUTPUT);
  analogWriteRange(4095);

  pinMode(ENC1_CLK, INPUT_PULLUP);
  pinMode(ENC1_DT, INPUT_PULLUP);
  pinMode(ENC2_CLK, INPUT_PULLUP);
  pinMode(ENC2_DT, INPUT_PULLUP);

  lastEnc1State = (digitalRead(ENC1_CLK) << 1) | digitalRead(ENC1_DT);
  lastEnc2State = (digitalRead(ENC2_CLK) << 1) | digitalRead(ENC2_DT);

  attachInterrupt(digitalPinToInterrupt(ENC1_CLK), encoder1ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC1_DT), encoder1ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_CLK), encoder2ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_DT), encoder2ISR, CHANGE);

  SPI.begin();
  analogReadResolution(12);

  tft.init(240, 320);
  tft.setRotation(3);
  tft.fillScreen(BG_COLOR);
}

/* ================= LOOP ================= */
void loop() {
  updateTriangle();
  captureSamples();
  drawWaveform();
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

  float voltsPerDiv = 0.1 + voltIndex * 0.025;
  float voltsPerPixel = voltsPerDiv / PIXELS_PER_DIV;

  for (int i = 0; i < DISPLAY_SAMPLES; i++) {
    float vin = buffer[i] * VREF / ADC_MAX;
    float vcenter = vin - (VREF / 2.0);

    int y = (GRAPH_H / 2) - (vcenter / voltsPerPixel);
    data[i] = constrain(y, 0, GRAPH_H);
  }
}

/* ================= DRAW ================= */
void drawWaveform() {

  for (int x = 0; x < GRAPH_W; x++) {

    tft.drawFastVLine(x, GRAPH_Y, GRAPH_H, BG_COLOR);

    for (int y = GRAPH_Y; y < GRAPH_Y + GRAPH_H; y++) {

      int gy = y - GRAPH_Y;

      // Center dotted cross
      if (gy == GRAPH_H/2 || x == GRAPH_W/2) {
        if ((x + y) % 6 < 3)
          tft.drawPixel(x, y, CENTER_COLOR);
      }

      // Major grid
      else if ((x % 80 == 0) || (gy % 80 == 0))
        tft.drawPixel(x, y, GRID_MAJOR);

      // Minor grid
      else if ((x % 20 == 0) || (gy % 20 == 0))
        tft.drawPixel(x, y, GRID_COLOR);
    }

    if (x > 0) {
      tft.drawLine(x - 1, GRAPH_Y + data[x - 1],
                   x,     GRAPH_Y + data[x], WAVE_COLOR);
    }
  }
}

/* ================= MEASURE ================= */
void updateMeasurements() {

  static unsigned long last = 0;
  if (millis() - last < 200) return;

  uint16_t mn = 4095, mx = 0;
  for (int i = 0; i < DISPLAY_SAMPLES; i++) {
    mn = min(mn, buffer[i]);
    mx = max(mx, buffer[i]);
  }

  float vpp = (mx - mn) * VREF / ADC_MAX;
  float voltsPerDiv = 0.1 + voltIndex * 0.025;

  tft.fillRect(0, 0, 320, 30, PANEL_COLOR);
  tft.setTextColor(TEXT_COLOR);
  tft.setCursor(5, 5);

  tft.print("Vpp:");
  tft.print(vpp, 2);

  tft.setCursor(110, 5);
  tft.print("V/div:");
  tft.print(voltsPerDiv, 2);

  tft.setCursor(220, 5);
  tft.print("T:");
  tft.print(timeDelayTable[timeIndex]);
}