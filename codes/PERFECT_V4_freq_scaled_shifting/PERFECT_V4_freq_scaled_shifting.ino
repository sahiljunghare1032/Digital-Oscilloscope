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

volatile int verticalOffset = 0;
volatile int horizontalOffset = 0;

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

#define VIRT_GND        1.65f
#define REAL_VMAX       15.0f
#define CAL_OFFSET      0.4f
#define ADC_TO_REAL(vadc)  (((vadc) - VIRT_GND) * (REAL_VMAX / VIRT_GND) - CAL_OFFSET)

uint16_t buffer[DISPLAY_SAMPLES];
uint8_t  data[DISPLAY_SAMPLES];

/* ================= TIME SCALE ================= */
int timeDelayTable[] = {
  0,5,10,15,20,25,30,35,40,45,50,
  55,60,65,70,75,80,85,90,95,100,
  105,110,115,120,125,130,135,140,145,150,
  155,160,165,170,175,180,185,190,195,200
};
#define TIME_STEPS (sizeof(timeDelayTable)/sizeof(timeDelayTable[0]))

const float stepTable[TIME_STEPS] = {
  0.01,0.01,0.01,0.01,
  0.025,0.025,0.025,0.025,
  0.05,0.05,0.05,0.05,
  0.1,0.1,0.1,0.1,
  0.2,0.2,0.2,0.2,
  0.4,0.4,0.4,0.4,
  0.6,0.6,0.6,0.6,
  0.8,0.8,0.8,0.8,
  1.0,1.0,1.0,1.0,
  1.0,1.0,1.0,1.0,
  1.0
};

/* ================= TRIANGLE ================= */
uint16_t triValue = 0;
bool triDirection = true;
#define TRI_STEP 100

/* ================= LED ================= */
void updateLED() {
  digitalWrite(LED_GREEN, holdActive ? LOW : HIGH);
  digitalWrite(LED_RED,   holdActive ? HIGH : LOW);
}

/* ================= BUTTON ================= */
void holdISR() {
  static unsigned long t=0;
  if(millis()-t<50)return;
  t=millis();
  holdActive=!holdActive;
  updateLED();
}

void resetISR() {
  static unsigned long t=0;
  if(millis()-t<50)return;
  t=millis();

  holdActive=false;
  resetRequest=true;
  updateLED();
}

/* ================= ENCODERS ================= */
void encoder1ISR() {
  uint8_t state=(digitalRead(ENC1_CLK)<<1)|digitalRead(ENC1_DT);

  bool cw=(lastEnc1State==0b00&&state==0b01)||
          (lastEnc1State==0b01&&state==0b11)||
          (lastEnc1State==0b11&&state==0b10)||
          (lastEnc1State==0b10&&state==0b00);

  bool ccw=(lastEnc1State==0b00&&state==0b10)||
           (lastEnc1State==0b10&&state==0b11)||
           (lastEnc1State==0b11&&state==0b01)||
           (lastEnc1State==0b01&&state==0b00);

  if(holdActive){
    if(cw) verticalOffset+=2;
    if(ccw) verticalOffset-=2;
    verticalOffset=constrain(verticalOffset,-GRAPH_H,GRAPH_H);
  } else {
    if(cw) voltIndex++;
    if(ccw) voltIndex--;
    voltIndex=constrain(voltIndex,0,80);
  }

  lastEnc1State=state;
}

void encoder2ISR() {
  uint8_t state=(digitalRead(ENC2_CLK)<<1)|digitalRead(ENC2_DT);

  bool cw=(lastEnc2State==0b00&&state==0b01)||
          (lastEnc2State==0b01&&state==0b11)||
          (lastEnc2State==0b11&&state==0b10)||
          (lastEnc2State==0b10&&state==0b00);

  bool ccw=(lastEnc2State==0b00&&state==0b10)||
           (lastEnc2State==0b10&&state==0b11)||
           (lastEnc2State==0b11&&state==0b01)||
           (lastEnc2State==0b01&&state==0b00);

  if(holdActive){
    if(cw) horizontalOffset+=5;
    if(ccw) horizontalOffset-=5;
    horizontalOffset=constrain(horizontalOffset,-DISPLAY_SAMPLES,DISPLAY_SAMPLES);
  } else {
    if(cw) timeIndex++;
    if(ccw) timeIndex--;
    timeIndex=constrain(timeIndex,0,TIME_STEPS-1);
  }

  lastEnc2State=state;
}

/* ================= SETUP ================= */
void setup() {

  pinMode(WAVE_PIN,OUTPUT);
  analogWriteFreq(1000);
  analogWrite(WAVE_PIN,128);

  pinMode(TRI_PIN,OUTPUT);
  analogWriteRange(4095);

  pinMode(ENC1_CLK,INPUT_PULLUP);
  pinMode(ENC1_DT,INPUT_PULLUP);
  pinMode(ENC2_CLK,INPUT_PULLUP);
  pinMode(ENC2_DT,INPUT_PULLUP);

  pinMode(BTN_HOLD,INPUT_PULLUP);
  pinMode(BTN_RESET,INPUT_PULLUP);

  pinMode(LED_GREEN,OUTPUT);
  pinMode(LED_RED,OUTPUT);

  lastEnc1State=(digitalRead(ENC1_CLK)<<1)|digitalRead(ENC1_DT);
  lastEnc2State=(digitalRead(ENC2_CLK)<<1)|digitalRead(ENC2_DT);

  attachInterrupt(digitalPinToInterrupt(ENC1_CLK),encoder1ISR,CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC1_DT),encoder1ISR,CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_CLK),encoder2ISR,CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_DT),encoder2ISR,CHANGE);

  attachInterrupt(digitalPinToInterrupt(BTN_HOLD),holdISR,FALLING);
  attachInterrupt(digitalPinToInterrupt(BTN_RESET),resetISR,FALLING);

  SPI.begin();
  analogReadResolution(12);

  tft.init(240,320);
  tft.setRotation(3);
  tft.fillScreen(BG_COLOR);
}

/* ================= LOOP ================= */
void loop() {

  updateTriangle();

  if(resetRequest){
    resetRequest=false;

    voltIndex=20;
    timeIndex=5;
    verticalOffset=0;
    horizontalOffset=0;
  }

  if(!holdActive){
    captureSamples();
  }

  drawWaveform();
  updateMeasurements();   // 🔥 panel restored
}

/* ================= TRIANGLE ================= */
void updateTriangle(){
  if(triDirection){
    triValue+=TRI_STEP;
    if(triValue>=4095) triDirection=false;
  } else {
    triValue-=TRI_STEP;
    if(triValue<=0) triDirection=true;
  }
  analogWrite(TRI_PIN,triValue);
}

/* ================= CAPTURE ================= */
void captureSamples(){

  int delayTime=timeDelayTable[timeIndex];

  for(int i=0;i<DISPLAY_SAMPLES;i++){
    buffer[i]=analogRead(ADC_PIN);
    delayMicroseconds(delayTime);
  }

  float voltsPerDiv=0.1+voltIndex*0.025;
  float voltsPerPixel=voltsPerDiv/PIXELS_PER_DIV;

  for(int i=0;i<DISPLAY_SAMPLES;i++){
    float vadc=buffer[i]*VREF/ADC_MAX;
    float vreal=ADC_TO_REAL(vadc);
    int y=(GRAPH_H/2)-(int)(vreal/voltsPerPixel);
    data[i]=constrain(y,0,GRAPH_H);
  }
}

/* ================= DRAW ================= */
void drawWaveform(){

  float step=stepTable[timeIndex];

  for(int x=0;x<GRAPH_W;x++){

    // clear column
    tft.drawFastVLine(x,GRAPH_Y,GRAPH_H,BG_COLOR);

    // ===== GRID DRAW (THIS WAS MISSING) =====
    for(int y=GRAPH_Y; y<GRAPH_Y+GRAPH_H; y++){
      int gy = y - GRAPH_Y;

      // center cross (dotted)
      if(gy == GRAPH_H/2 || x == GRAPH_W/2){
        if((x + y) % 6 < 3)
          tft.drawPixel(x, y, CENTER_COLOR);
      }
      // major grid (every 4 divisions)
      else if(x % 80 == 0 || gy % 80 == 0){
        tft.drawPixel(x, y, GRID_MAJOR);
      }
      // minor grid
      else if(x % 20 == 0 || gy % 20 == 0){
        tft.drawPixel(x, y, GRID_COLOR);
      }
    }
    // =======================================

    int si=constrain((int)(x*step)+horizontalOffset,0,DISPLAY_SAMPLES-2);
    int si2=si+1;

    float frac=(x*step)-((int)(x*step));
    int y0=(int)(data[si]+frac*(data[si2]-data[si]))+verticalOffset;

    if(x>0){
      int pi=constrain((int)((x-1)*step)+horizontalOffset,0,DISPLAY_SAMPLES-2);
      int pi2=pi+1;
      float pfrac=((x-1)*step)-((int)((x-1)*step));

      int y1=(int)(data[pi]+pfrac*(data[pi2]-data[pi]))+verticalOffset;

      int dy = abs(y0 - y1);

      if(dy > EDGE_THRESHOLD_PX)
        tft.drawFastVLine(x, GRAPH_Y + min(y0, y1), dy, WAVE_COLOR);
      else
        tft.drawLine(x-1, GRAPH_Y + y1, x, GRAPH_Y + y0, WAVE_COLOR);
    }
  }
}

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