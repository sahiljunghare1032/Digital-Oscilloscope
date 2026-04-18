#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>

/* ================= TFT PINS ================= */
#define TFT_CS   20
#define TFT_DC   17
#define TFT_RST  16

/* ================= SIGNAL ================= */
#define ADC_PIN   26
#define WAVE_PIN  22
#define TRI_PIN   21

/* ================= ENCODER ================= */
#define ENC_CLK 6
#define ENC_DT  7

volatile int encoderCount = 30;   // start at NORMAL = 5V/div
volatile bool encChanged = false;
volatile uint8_t lastEncState = 0;

/* ================= SCREEN ================= */
#define GRAPH_Y  30
#define GRAPH_H  200
#define GRAPH_W  320
#define DISPLAY_SAMPLES 320

#define TIME_SCALE 1

/* ================= COLORS ================= */
#define BG_COLOR     ST77XX_BLACK
#define WAVE_COLOR   0x07FF
#define TEXT_COLOR   ST77XX_WHITE
#define GRID_COLOR   0x4208

/* ================= CONSTANTS ================= */
#define ADC_MAX 4095.0
#define VREF    3.3
#define PIXELS_PER_DIV 25   // 200px / 8 div

Adafruit_ST7789 tft(&SPI, TFT_CS, TFT_DC, TFT_RST);

/* ================= BUFFERS ================= */
uint16_t buffer[DISPLAY_SAMPLES];
uint8_t  data[DISPLAY_SAMPLES];
uint8_t  data_old[DISPLAY_SAMPLES];

/* ================= TRIANGLE ================= */
uint16_t triValue = 0;
bool triDirection = true;
#define TRI_STEP 100

/* ================= ENCODER ISR ================= */
void encoderISR() {
  uint8_t state = (digitalRead(ENC_CLK) << 1) | digitalRead(ENC_DT);

  if ((lastEncState == 0b00 && state == 0b01) ||
      (lastEncState == 0b01 && state == 0b11) ||
      (lastEncState == 0b11 && state == 0b10) ||
      (lastEncState == 0b10 && state == 0b00)) {
    encoderCount++;
  }
  else if ((lastEncState == 0b00 && state == 0b10) ||
           (lastEncState == 0b10 && state == 0b11) ||
           (lastEncState == 0b11 && state == 0b01) ||
           (lastEncState == 0b01 && state == 0b00)) {
    encoderCount--;
  }

  encoderCount = constrain(encoderCount, 0, 120);
  lastEncState = state;
  encChanged = true;
}

/* ================= SETUP ================= */
void setup() {
  Serial.begin(115200);

  pinMode(WAVE_PIN, OUTPUT);
  analogWriteFreq(600);
  analogWriteRange(255);
  analogWrite(WAVE_PIN, 178);

  pinMode(TRI_PIN, OUTPUT);
  analogWriteRange(4095);
  analogWriteFreq(200000);

  pinMode(ENC_CLK, INPUT_PULLUP);
  pinMode(ENC_DT, INPUT_PULLUP);
  lastEncState = (digitalRead(ENC_CLK) << 1) | digitalRead(ENC_DT);
  attachInterrupt(digitalPinToInterrupt(ENC_CLK), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_DT), encoderISR, CHANGE);

  SPI.setSCK(18);
  SPI.setTX(19);
  SPI.begin();
  analogReadResolution(12);

  tft.init(240, 320);
  tft.setRotation(3);
  tft.fillScreen(BG_COLOR);

  drawGrid();
  drawUI();
}

/* ================= LOOP ================= */
void loop() {
  updateTriangle();

  static int cnt = 0;
  if (++cnt >= 10) {
    cnt = 0;
    captureSamples();
    drawWaveform();
    updateMeasurements();
  }

  if (encChanged) {
    encChanged = false;
    Serial.print("Encoder = ");
    Serial.println(encoderCount);
  }
}

/* ================= TRIANGLE ================= */
void updateTriangle() {
  if (triDirection) {
    triValue += TRI_STEP;
    if (triValue >= 4095) {
      triValue = 4095;
      triDirection = false;
    }
  } else {
    if (triValue > TRI_STEP) triValue -= TRI_STEP;
    else {
      triValue = 0;
      triDirection = true;
    }
  }
  analogWrite(TRI_PIN, triValue);
  delayMicroseconds(10);
}

/* ================= CAPTURE ================= */
void captureSamples() {
  uint16_t prev = analogRead(ADC_PIN);
  unsigned long timeout = millis() + 100;

  while (millis() < timeout) {
    uint16_t cur = analogRead(ADC_PIN);
    if (prev < 1900 && cur >= 2200) break;
    prev = cur;
  }

  for (int i = 0; i < DISPLAY_SAMPLES; i++) {
    buffer[i] = analogRead(ADC_PIN);
    delayMicroseconds(12);
  }

  for (int i = 0; i < DISPLAY_SAMPLES; i++) {
    float vin = (buffer[i] * VREF) / ADC_MAX;
    float vcenter = vin - (VREF / 2.0);

    // Map encoder → volts/div
    float voltsPerDiv = map(encoderCount, 0, 80, 1, 20) / 10.0;
// gives range: 0.1 V/div → 2.0 V/div
;  
    // encoder ↑ → volts/div ↑ → waveform smaller

    float voltsPerPixel = voltsPerDiv / PIXELS_PER_DIV;

    int y = (GRAPH_H / 2) - (vcenter / voltsPerPixel);
    data[i] = constrain(y, 0, GRAPH_H);
  }
}

/* ================= DRAW ================= */
void drawWaveform() {
  for (int x = 1; x < GRAPH_W; x++) {
    int i1 = (x - 1) * TIME_SCALE;
    int i2 = x * TIME_SCALE;
    if (i2 >= DISPLAY_SAMPLES) break;

    tft.drawLine(x - 1, GRAPH_Y + data_old[i1],
                 x,     GRAPH_Y + data_old[i2], BG_COLOR);

    tft.drawLine(x - 1, GRAPH_Y + data[i1],
                 x,     GRAPH_Y + data[i2], WAVE_COLOR);
  }
  memcpy(data_old, data, DISPLAY_SAMPLES);
}

/* ================= MEASURE ================= */
void updateMeasurements() {
  static unsigned long last = 0;
  if (millis() - last < 400) return;

  uint16_t mn = 4095, mx = 0;
  for (int i = 0; i < DISPLAY_SAMPLES; i++) {
    mn = min(mn, buffer[i]);
    mx = max(mx, buffer[i]);
  }

  float vpp = (mx - mn) * VREF / ADC_MAX;
  float voltsPerDiv = map(encoderCount, 0, 40, 1, 10);

  tft.fillRect(0, 0, 300, 28, BG_COLOR);
  tft.setTextColor(TEXT_COLOR);
  tft.setTextSize(1);
  tft.setCursor(0, 0);
  tft.print("Vpp=");
  tft.print(vpp, 2);
  tft.print("V  V/div=");
  tft.print(voltsPerDiv);
}

/* ================= UI ================= */
void drawUI() {
  tft.setTextColor(TEXT_COLOR);
  tft.setTextSize(1);
  tft.setCursor(80, 10);
  tft.print("VOLTS/DIV MODE");
}

/* ================= GRID ================= */
void drawGrid() {
  for (int y = GRAPH_Y; y <= GRAPH_Y + GRAPH_H; y += 50)
    for (int x = 0; x < GRAPH_W; x += 6)
      tft.drawPixel(x, y, GRID_COLOR);

  for (int x = 0; x <= GRAPH_W; x += 64)
    for (int y = GRAPH_Y; y < GRAPH_Y + GRAPH_H; y += 10)
      tft.drawPixel(x, y, GRID_COLOR);
}
