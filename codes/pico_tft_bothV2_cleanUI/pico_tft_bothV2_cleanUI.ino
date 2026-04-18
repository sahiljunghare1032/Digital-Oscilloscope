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

/* ================= VOLT ENCODER ================= */
#define ENC1_CLK 4
#define ENC1_DT  5

volatile int voltIndex = 20;
volatile uint8_t lastEnc1State = 0;

/* ================= TIME ENCODER ================= */
#define ENC2_CLK 6
#define ENC2_DT  7

volatile int timeIndex = 5;
volatile uint8_t lastEnc2State = 0;

/* ================= SCREEN ================= */
#define GRAPH_Y  30
#define GRAPH_H  200
#define GRAPH_W  320
#define DISPLAY_SAMPLES 320

/* ================= COLORS ================= */
#define BG_COLOR       ST77XX_BLACK
#define WAVE_COLOR     0x07FF
#define TEXT_COLOR     ST77XX_WHITE
#define GRID_COLOR     0x3186
#define GRID_MAJOR     0x7BEF
#define CENTER_COLOR   ST77XX_RED
#define PANEL_COLOR    0x18E3

/* ================= CONSTANTS ================= */
#define ADC_MAX 4095.0
#define VREF    3.3
#define PIXELS_PER_DIV 25

/* ================= BUFFERS ================= */
uint16_t buffer[DISPLAY_SAMPLES];
uint8_t  data[DISPLAY_SAMPLES];
uint8_t  data_old[DISPLAY_SAMPLES];

/* ================= TRIANGLE ================= */
uint16_t triValue = 0;
bool triDirection = true;
#define TRI_STEP 100

/* ================= TIME SCALE TABLE ================= */
int timeDelayTable[] = {
  2,4,6,8,10,12,16,20,30,40,60,80,100,150,200
};
#define TIME_STEPS (sizeof(timeDelayTable)/sizeof(timeDelayTable[0]))

/* ================= GRID REFRESH ================= */
int gridRefreshCounter = 0;

/* ================= VOLT ENCODER ISR ================= */
void encoder1ISR() {
  uint8_t state = (digitalRead(ENC1_CLK) << 1) | digitalRead(ENC1_DT);

  if ((lastEnc1State == 0b00 && state == 0b01) ||
      (lastEnc1State == 0b01 && state == 0b11) ||
      (lastEnc1State == 0b11 && state == 0b10) ||
      (lastEnc1State == 0b10 && state == 0b00)) {
    voltIndex++;
  }
  else if ((lastEnc1State == 0b00 && state == 0b10) ||
           (lastEnc1State == 0b10 && state == 0b11) ||
           (lastEnc1State == 0b11 && state == 0b01) ||
           (lastEnc1State == 0b01 && state == 0b00)) {
    voltIndex--;
  }

  voltIndex = constrain(voltIndex, 0, 80);
  lastEnc1State = state;
}

/* ================= TIME ENCODER ISR ================= */
void encoder2ISR() {
  uint8_t state = (digitalRead(ENC2_CLK) << 1) | digitalRead(ENC2_DT);

  if ((lastEnc2State == 0b00 && state == 0b01) ||
      (lastEnc2State == 0b01 && state == 0b11) ||
      (lastEnc2State == 0b11 && state == 0b10) ||
      (lastEnc2State == 0b10 && state == 0b00)) {
    timeIndex++;
  }
  else if ((lastEnc2State == 0b00 && state == 0b10) ||
           (lastEnc2State == 0b10 && state == 0b11) ||
           (lastEnc2State == 0b11 && state == 0b01) ||
           (lastEnc2State == 0b01 && state == 0b00)) {
    timeIndex--;
  }

  timeIndex = constrain(timeIndex, 0, TIME_STEPS - 1);
  lastEnc2State = state;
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

  pinMode(ENC1_CLK, INPUT_PULLUP);
  pinMode(ENC1_DT, INPUT_PULLUP);
  lastEnc1State = (digitalRead(ENC1_CLK) << 1) | digitalRead(ENC1_DT);
  attachInterrupt(digitalPinToInterrupt(ENC1_CLK), encoder1ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC1_DT), encoder1ISR, CHANGE);

  pinMode(ENC2_CLK, INPUT_PULLUP);
  pinMode(ENC2_DT, INPUT_PULLUP);
  lastEnc2State = (digitalRead(ENC2_CLK) << 1) | digitalRead(ENC2_DT);
  attachInterrupt(digitalPinToInterrupt(ENC2_CLK), encoder2ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_DT), encoder2ISR, CHANGE);

  SPI.setSCK(18);
  SPI.setTX(19);
  SPI.begin();
  analogReadResolution(12);

  tft.init(240, 320);
  tft.setRotation(3);
  tft.fillScreen(BG_COLOR);

  drawGrid();
}

/* ================= LOOP ================= */
void loop() {
  updateTriangle();
  captureSamples();

  if (++gridRefreshCounter > 30) {
    drawGrid();
    gridRefreshCounter = 0;
  }

  drawWaveform();
  updateMeasurements();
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
}

/* ================= CAPTURE ================= */
void captureSamples() {
  int delayTime = timeDelayTable[timeIndex];

  for (int i = 0; i < DISPLAY_SAMPLES; i++) {
    buffer[i] = analogRead(ADC_PIN);
    delayMicroseconds(delayTime);
  }

  float voltsPerDiv = 0.1 + (voltIndex * 0.025);
  float voltsPerPixel = voltsPerDiv / PIXELS_PER_DIV;

  for (int i = 0; i < DISPLAY_SAMPLES; i++) {
    float vin = (buffer[i] * VREF) / ADC_MAX;
    float vcenter = vin - (VREF / 2.0);

    int y = (GRAPH_H / 2) - (vcenter / voltsPerPixel);
    data[i] = constrain(y, 0, GRAPH_H);
  }
}

/* ================= DRAW ================= */
void drawWaveform() {
  for (int x = 1; x < GRAPH_W; x++) {

    tft.drawLine(x - 1, GRAPH_Y + data_old[x - 1],
                 x,     GRAPH_Y + data_old[x], BG_COLOR);

    tft.drawLine(x - 1, GRAPH_Y + data[x - 1],
                 x,     GRAPH_Y + data[x], WAVE_COLOR);

    tft.drawPixel(x, GRAPH_Y + data[x], WAVE_COLOR);
  }
  memcpy(data_old, data, DISPLAY_SAMPLES);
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
  float voltsPerDiv = 0.1 + (voltIndex * 0.025);
  int timeVal = timeDelayTable[timeIndex];

  tft.fillRect(0, 0, 320, 30, PANEL_COLOR);

  tft.setTextColor(TEXT_COLOR);
  tft.setTextSize(1);

  tft.setCursor(5, 5);
  tft.print("Vpp:");
  tft.print(vpp, 2);

  tft.setCursor(110, 5);
  tft.print("V/div:");
  tft.print(voltsPerDiv, 2);

  tft.setCursor(220, 5);
  tft.print("T/div:");
  tft.print(timeVal);
  tft.print("us");

  last = millis();
}

/* ================= GRID ================= */
void drawGrid() {

  for (int x = 0; x < GRAPH_W; x += 20)
    tft.drawFastVLine(x, GRAPH_Y, GRAPH_H, GRID_COLOR);

  for (int y = GRAPH_Y; y < GRAPH_Y + GRAPH_H; y += 20)
    tft.drawFastHLine(0, y, GRAPH_W, GRID_COLOR);

  for (int x = 0; x < GRAPH_W; x += 100)
    tft.drawFastVLine(x, GRAPH_Y, GRAPH_H, GRID_MAJOR);

  for (int y = GRAPH_Y; y < GRAPH_Y + GRAPH_H; y += 100)
    tft.drawFastHLine(0, y, GRAPH_W, GRID_MAJOR);

  tft.drawFastHLine(0, GRAPH_Y + GRAPH_H / 2, GRAPH_W, CENTER_COLOR);
}