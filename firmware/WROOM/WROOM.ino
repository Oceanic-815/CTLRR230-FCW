/* MATCHED PAIR v12.3 INDEPENDENT_SECTORS | WROOM v12.3 + DISPLAY v12.3.
   Runtime settings stored in WROOM NVS; UART commands CRC16 with acknowledgements.
   Original UiFrame remains binary-compatible. Prototype; not a certified FCW.
*/
/* MATCHED PAIR: DYNAMIC_LANE_V2 | WROOM v12.1 + DISPLAY v12.1.
   v12.1: nearest eligible in-lane target first; secondary includes other in-lane targets.
   Prototype only; not a safety-certified collision-warning system.
   Negative radar Y is ASSUMED to be oncoming-traffic side: verify before driving.
*/
/*
  v11.6 HEATER ABSOLUTE CURRENT: ACS712-05B on GPIO39 (VN).
  Radar 0.15..0.30 A; heater 22 ohms (~0.55..0.65 A at 12..14.4 V).
  ON >=0.50 A, OFF <=0.40 A, confirm 1800 ms; no baseline learning.
  UART UiFrame.reserved: 0=OFF, 1=ON, 2=UNKNOWN.
  Based on v11.5. Radar tracking, CAN, GPS, UART, GPIO unchanged.
  IMPORTANT: ACS712 zero-offset and divider ratio must match hardware.
*/
/* CTLRR-230 Pro WROOM logic v11.6: absolute-current heater detection.
   Heater status encoded in existing UiFrame.reserved (0=off,1=on,2=unknown).
   No UART packet size/version change; older display firmware ignores it.
*/
/* CTLRR-230 Pro WROOM logic v11.4 - lane corridor filtering.
   Based on v11.3, preserving Y/VY inversion and other subsystems.
   Main target +/-1.5 deg, tracked +/-2.0 deg; lateral limit
   min(0.9+0.008*x,1.65)m (+0.15m tracked hysteresis).
   Adjacent lane targets outside corridor can remain secondary.
   Geometric approximation only; not a safety-certified FCW.
*/
/*
  CTLRR230 WROOM LOGIC v11.3 - RADAR LATERAL AXIS FLIP
  Based on working v11.2 STATUS LED.
  Only radar lateral position Y and lateral velocity VY are inverted
  after physical 180-degree roll correction of the radar.
  Forward X, VX, CAN, GPS, UART, warnings and GPIO mapping unchanged.
*/
/*
  CTLRR-230 RADAR CONTROLLER v11.2
  Logic MCU: classic ESP32-WROOM 38-pin
  Display link: UART to Waveshare ESP32-S3-Touch-AMOLED-1.75

  Wiring fixed for this project:
    Radar TWAI: TX=27, RX=34
    GPS GP-01:  RX=35 (GPS TX), TX=33 (GPS RX)
    Radar power optocoupler/MOSFET: GPIO25
    Warning outputs: GPIO26, GPIO32
    Display UART: RX=16, TX=17
    Diagnostic status LED: GPIO4 -> 1 kOhm -> LED -> GND
    MCP2515 reserved: CS=5 SCK=18 MISO=19 MOSI=23 INT=36

  Display protocol: packed binary frame + CRC16-CCITT, 30 Hz.
  Touch command from display toggles radar power.

  NOTE: AUDIO_ACTIVE_HIGH and RADAR_POWER_ACTIVE_HIGH can be changed below
  if the final optocoupler/audio modules are active-low.
*/

#include <Arduino.h>
#include <Preferences.h>
#include <driver/twai.h>
#include <TinyGPSPlus.h>
#include <math.h>
#include <string.h>

// ---------------- Pins ----------------
#define RADAR_CAN_TX 27
#define RADAR_CAN_RX 34
#define GPS_RX_PIN   35
#define GPS_TX_PIN   33

#define RADAR_POWER_PIN 25
#define AUDIO_WARN1_PIN 26
#define AUDIO_WARN2_PIN 32

#define DISP_RX_PIN 16
#define DISP_TX_PIN 17
#define STATUS_LED_PIN 4
#define HEATER_CURRENT_ADC_PIN 39  // VN, ADC1; ACS712 OUT via 10k/20k divider

// Reserved for future dashboard CAN / MCP2515
#define MCP_CS_PIN   5
#define MCP_SCK_PIN 18
#define MCP_MISO_PIN 19
#define MCP_MOSI_PIN 23
#define MCP_INT_PIN 36

const bool RADAR_POWER_ACTIVE_HIGH = true;
const bool AUDIO_ACTIVE_HIGH = true;

// ---------------- ACS712 heater monitor ----------------
// ACS712-05B, 185 mV/A, powered from 5 V. OUT -> 10k -> GPIO39,
// GPIO39 -> 20k -> GND, plus 100 nF GPIO39-to-GND.
// Sensor is in the common 12V supply feeding radar + independent heater.
// This is an INFERENCE from total current, not a direct heater control signal.
const float ACS712_SENS_MV_PER_A = 185.0f;
const float ACS712_DIVIDER_RATIO = 2.0f / 3.0f;
const float ACS712_ZERO_MV = 2500.0f; // nominal; adjustable after measurement
// Measured radar current: 0.15..0.30 A (periodically fluctuating).
// 22-ohm heater adds 0.55..0.65 A at 12..14.4 V.
// Absolute thresholds avoid the unreliable learned-baseline approach.
const float HEATER_ON_CURRENT_A = 0.50f;
const float HEATER_OFF_CURRENT_A = 0.40f;
const unsigned long HEATER_CONFIRM_MS = 1800;
const unsigned long HEATER_SAMPLE_INTERVAL_MS = 50;
// 0=OFF, 1=ON, 2=UNKNOWN (startup, mid-band or invalid sensor).
uint8_t heaterStatus = 2;
float heaterCurrentA = 0.0f;
float heaterCurrentFilteredA = NAN;
unsigned long heaterCandidateSinceMs = 0;
uint8_t heaterCandidate = 2;
unsigned long lastHeaterSampleMs = 0;

void updateHeaterCurrent();

// ---------------- Radar logic ----------------
const float RADAR_MAX_DIST_M = 260.0f;
// CTLRR-230 Pro: compensate for the 180-degree roll mounting change.
// A roll flip reverses the radar's lateral (Y) axis and lateral velocity,
// but NOT forward distance (X) or forward velocity (VX).
// Set false to restore the original v11.2 coordinate orientation.
const bool INVERT_RADAR_LATERAL_AXIS = true;

// DYNAMIC_LANE_V2: yaw arrives from display; existing UiFrame is unchanged.
// Verify that radar negative Y points toward oncoming traffic; invert if needed.
const float LANE_YAW_TO_RADAR_Y_SIGN=1.0f;
const float LANE_ONCOMING_SIDE_SIGN=-1.0f;
float LANE_ONCOMING_ANGLE_DEG=0.5f;
float LANE_OTHER_ANGLE_DEG=1.5f;
float WARNING_ONCOMING_ANGLE_DEG=0.4f;
float WARNING_OTHER_ANGLE_DEG=1.0f;
const float LANE_ONCOMING_WIDTH_RATIO=0.65f;
const float LANE_TRACKED_EXTRA_ANGLE_DEG=0.35f;
const float LANE_MAX_CENTER_OFFSET_M=8.0f;
const float LANE_MAX_PREDICT_DIST_M=120.0f;
const float LANE_MIN_SPEED_KMH=30.0f;
bool laneDynamicEnabled=true;
bool warning1Enabled=true;
bool warning2Enabled=true;
const unsigned long LANE_YAW_TIMEOUT_MS=300;
float laneYawDps=0.0f;
unsigned long laneYawRxMs=0;
const uint8_t CMD_LANE_YAW=0x42;
float passByYawDps=0.0f;
unsigned long passByYawSampleMs=0;
bool laneYawValid=false;
uint32_t uiSequence=0, yawEcho=0;
const unsigned long PASSBY_LINK_MS=100; // two yaw periods
// 0x42: valid, lane yaw, echoed UiFrame sequence, current yaw, sample age, CRC.

const float FRONT_ANGLE_DEG = 1.5f;
// v11.4: primary target stays within a narrow ego-lane corridor.
// This is a geometric approximation, not lane marking detection.
const float TRACKED_FRONT_ANGLE_DEG = 2.0f;
const float MAX_ABS_Y_M = 3.0f;
const float MIN_EXIST_PROB_PERCENT = 80.0f;
const float MIN_TARGET_DIST_M = 20.0f;
const float CORRIDOR_BASE_HALF_WIDTH_M = 0.9f;
const float CORRIDOR_GROW_PER_M = 0.008f;
const float CORRIDOR_MAX_HALF_WIDTH_M = 1.65f;
const float TRACKED_CORRIDOR_MARGIN_M = 0.15f;
const unsigned long TARGET_TIMEOUT_MS = 300;
const unsigned long RADAR_CAN_TIMEOUT_MS = 1000;
const unsigned long TRACKED_HOLD_MS = 900;

const float CUTIN_MIN_CLOSER_M = 25.0f;
const float CUTIN_MIN_EXIST_PROB = 85.0f;
const float CUTIN_MAX_ANGLE_DEG = 2.5f;
const float CUTIN_MIN_DIST_M = 25.0f;
const float CUTIN_MAX_DIST_M = 160.0f;
const float CUTIN_SCORE_BONUS = 450.0f;

const uint8_t MAX_SECONDARY_TARGETS = 6;
const float SECONDARY_MAX_ANGLE_DEG = 20.0f;
const float SECONDARY_MAX_ABS_Y_M = 8.0f;
const float SECONDARY_MIN_DIST_M = 10.0f;
const float SECONDARY_MAX_DIST_M = 220.0f;
const float SECONDARY_MIN_EXIST_PROB = 70.0f;
const float SECONDARY_MIN_ABS_SPEED_KMH = 10.0f;
const float SECONDARY_MAX_ABS_SPEED_KMH = 220.0f;

const float VEHICLE_SPEED_FACTOR_KMH_PER_BIT = 0.05625f;
const float TTC_MIN_GPS_SPEED_KMH = 30.0f;
const float TTC_MAX_GPS_SPEED_KMH = 140.0f;
const float TTC_MIN_CLOSING_SPEED_MS = 0.5f;

// Warning thresholds. Easy to change later.
float WARN1_TTC_SEC = 6.0f;
float WARN2_TTC_SEC = 3.0f;
const float WARN1_DIST_M = 50.0f;
const float WARN2_DIST_M = 20.0f;

struct RadarTarget {
  bool gotP1=false, gotP2=false, valid=false, measured=false;
  uint8_t objId=0xFF, type=0, motion=0;
  float x=0, y=0, vx=0, vy=0, exstProb=0;
  unsigned long lastMs=0;
  unsigned long partMs[2]={};
  uint8_t partCounter[2]={};
};
RadarTarget targets[40];

bool canOk=false, radarSeen=false, statusSeen=false;
bool radarWorking=false, radarBlocked=false;
uint8_t radarMisalign=0;
unsigned long lastRadarFrameMs=0;
uint8_t stableTargetId=0xFF;
unsigned long stableTargetLastMs=0;

// ---------------- GPS ----------------
TinyGPSPlus gps;
HardwareSerial GPSSerial(2);
const uint32_t GPS_BAUD=9600;
const unsigned long GPS_DATA_TIMEOUT_MS=3000;
const unsigned long GPS_SPEED_TIMEOUT_MS=3000;
const char GPS_CMD_GGA_RMC_ONLY[]="$PCAS03,1,0,0,0,1,0,0,0*02\r\n";
const char GPS_CMD_5HZ[]="$PCAS02,200*1D\r\n";
float gpsSpeedKmh=0;
bool gpsSpeedValid=false, gpsDataSeen=false, gpsFixValid=false;
unsigned long lastGpsByteMs=0, lastGpsValidSpeedMs=0, lastGpsFixMs=0;

// ---------------- Display UART ----------------
HardwareSerial DisplaySerial(1);
const uint32_t DISPLAY_BAUD=921600;
const uint16_t FRAME_MAGIC=0xA55A;
const uint8_t PROTOCOL_VERSION=1;
const uint8_t CMD_MAGIC1=0xC3, CMD_MAGIC2=0x3C;
bool radarPowerOn=true;

void updateHeaterCurrent(){
  const unsigned long now=millis();
  if(now-lastHeaterSampleMs<HEATER_SAMPLE_INTERVAL_MS)return;
  lastHeaterSampleMs=now;

  // ADC voltage -> original ACS712 output voltage -> total supply current.
  const float adcMv=(float)analogReadMilliVolts(HEATER_CURRENT_ADC_PIN);
  if(adcMv<100.0f || adcMv>3250.0f){
    heaterStatus=2;
    heaterCandidate=2;
    heaterCandidateSinceMs=now;
    heaterCurrentFilteredA=NAN;
    return;
  }
  const float sensorMv=adcMv/ACS712_DIVIDER_RATIO;
  float currentA=(sensorMv-ACS712_ZERO_MV)/ACS712_SENS_MV_PER_A;
  if(!isfinite(currentA) || currentA < -0.30f || currentA > 5.0f){
    heaterStatus=2;
    heaterCandidate=2;
    heaterCandidateSinceMs=now;
    heaterCurrentFilteredA=NAN;
    return;
  }
  if(currentA<0.0f)currentA=0.0f;
  if(!isfinite(heaterCurrentFilteredA))heaterCurrentFilteredA=currentA;
  else heaterCurrentFilteredA=0.85f*heaterCurrentFilteredA+0.15f*currentA;
  heaterCurrentA=heaterCurrentFilteredA;

  // Between 0.40 and 0.50 A retain the previous confirmed state.
  // On startup this band remains UNKNOWN until a threshold is crossed.
  uint8_t candidate=2;
  if(heaterCurrentA>=HEATER_ON_CURRENT_A)candidate=1;
  else if(heaterCurrentA<=HEATER_OFF_CURRENT_A)candidate=0;
  else candidate=heaterStatus;
  if(candidate!=heaterCandidate){
    heaterCandidate=candidate;
    heaterCandidateSinceMs=now;
  }
  if(candidate!=2 && now-heaterCandidateSinceMs>=HEATER_CONFIRM_MS)
    heaterStatus=candidate;
}


// Display heartbeat: S3 sends command 0x7E every 500 ms.
// WROOM considers the display alive for 1500 ms after the last heartbeat.
const uint8_t CMD_DISPLAY_HEARTBEAT=0x7E;
const unsigned long DISPLAY_HEARTBEAT_TIMEOUT_MS=1500;
unsigned long lastDisplayHeartbeatMs=0;
bool displayHeartbeatSeen=false;

enum GpsState : uint8_t { GPS_OFF=0, GPS_NO_FIX=1, GPS_FIX=2 };
enum Risk : uint8_t { RISK_GREEN=0, RISK_YELLOW=1, RISK_RED=2, RISK_OUTLINE=3 };

const uint8_t SETTING_SENSITIVITY=10, LAST_SETTING=SETTING_SENSITIVITY;
enum Sensitivity : uint8_t { SENS_NORMAL=0, SENS_HIGH=1, SENS_LOW=2 };
Sensitivity sensitivity=SENS_NORMAL;
const float MAX_CAN_X_M=16383.0f*0.015625f;
const float HIGH_YELLOW_SEC=8.0f, HIGH_RED_SEC=4.0f;
// The display owns the city scale and outline. Wire risk remains 0..2.

struct __attribute__((packed)) UiTarget {
  uint8_t valid;
  uint8_t id;
  uint8_t type;
  uint8_t risk;
  float x;
  float y;
  float vx;
  float ttc;
};

struct __attribute__((packed)) UiFrame {
  uint16_t magic;
  uint8_t version;
  uint8_t size;
  uint32_t sequence;
  uint8_t radarPower;
  uint8_t radarSeen;
  uint8_t radarWorking;
  uint8_t radarBlocked;
  uint8_t radarMisalign;
  uint8_t gpsState;
  uint8_t secondaryCount;
  uint8_t reserved;
  float gpsSpeed;
  UiTarget mainTarget;
  UiTarget secondary[MAX_SECONDARY_TARGETS];
  // Independent raw-CAN diagnostic target (not FCW filtered).
  uint8_t diagValid;
  uint8_t diagCount;
  float diagX;
  float diagY;
  float diagVx;
  uint16_t crc;
};

static_assert(sizeof(UiFrame)<=255,"UiFrame size must fit uint8_t size field");
uint16_t crc16(const uint8_t *data, size_t len) {
  uint16_t crc=0xFFFF;
  while(len--) {
    crc ^= (uint16_t)(*data++) << 8;
    for(uint8_t i=0;i<8;i++) crc = (crc & 0x8000) ? (crc<<1)^0x1021 : crc<<1;
  }
  return crc;
}

uint32_t getMotorolaUnsigned(const uint8_t *d, int startBit, int length) {
  uint32_t value=0;
  int byteIndex=startBit/8, bitIndex=startBit%8;
  for(int i=0;i<length;i++) {
    value=(value<<1)|((d[byteIndex]>>bitIndex)&1);
    bitIndex--;
    if(bitIndex<0){ bitIndex=7; byteIndex++; if(byteIndex>7) break; }
  }
  return value;
}

void setMotorolaUnsigned(uint8_t *d,int startBit,int length,uint32_t value) {
  int byteIndex=startBit/8, bitIndex=startBit%8;
  for(int i=0;i<length;i++) {
    int srcBit=length-1-i;
    bool b=(value>>srcBit)&1;
    if(b) d[byteIndex]|=(1<<bitIndex); else d[byteIndex]&=~(1<<bitIndex);
    bitIndex--;
    if(bitIndex<0){bitIndex=7;byteIndex++;if(byteIndex>7)break;}
  }
}

void resetPassByTracks();
void clearRadarTargets() {
  resetPassByTracks();
  for(auto &t:targets) t=RadarTarget();
  stableTargetId=0xFF; stableTargetLastMs=0;
}

void decodePart1(uint32_t id,const uint8_t *d) {
  uint8_t idx=id-0x50; if(idx>=40)return;
  auto &t=targets[idx];
  t.objId=getMotorolaUnsigned(d,7,8);
  t.motion=getMotorolaUnsigned(d,31,3);
  t.exstProb=getMotorolaUnsigned(d,41,6)*1.5873f;
  t.valid=(t.objId!=0xFF)&&(getMotorolaUnsigned(d,23,1)==1);
  t.gotP1=true;t.lastMs=millis();
}
void decodePart2(uint32_t id,const uint8_t *d) {
  uint8_t idx=id-0x20;if(idx>=40)return;
  auto &t=targets[idx];
  t.vx=getMotorolaUnsigned(d,7,11)*0.1f-102.4f;
  t.y=getMotorolaUnsigned(d,12,13)*0.015625f-64.0f;
  if(INVERT_RADAR_LATERAL_AXIS)t.y=-t.y;
  t.x=getMotorolaUnsigned(d,31,14)*0.015625f;
  t.type=getMotorolaUnsigned(d,33,2);
  t.measured=(getMotorolaUnsigned(d,52,1)==0);
  t.vy=getMotorolaUnsigned(d,47,11)*0.1f-102.4f;
  if(INVERT_RADAR_LATERAL_AXIS)t.vy=-t.vy;
  t.gotP2=true;t.lastMs=millis();
}
void decodeStatus(const uint8_t *d) {
  radarBlocked=getMotorolaUnsigned(d,40,1);
  radarWorking=getMotorolaUnsigned(d,41,1);
  radarMisalign=getMotorolaUnsigned(d,54,3);
  statusSeen=true;
}

bool initCan() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)RADAR_CAN_TX, (gpio_num_t)RADAR_CAN_RX, TWAI_MODE_NORMAL);
  g.rx_queue_len = 64;
  g.tx_queue_len = 16;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if(twai_driver_install(&g,&t,&f)!=ESP_OK)return false;
  return twai_start()==ESP_OK;
}
void sendCanFrame(uint32_t id,const uint8_t *data,uint8_t len) {
  if(!canOk||!radarPowerOn)return;
  twai_message_t m={};m.identifier=id;m.data_length_code=min((uint8_t)8,len);
  memcpy(m.data,data,m.data_length_code);twai_transmit(&m,0);
}

bool gpsHasData(){return gpsDataSeen&&(millis()-lastGpsByteMs<=GPS_DATA_TIMEOUT_MS);}
bool gpsHasFix(){return gpsHasData()&&gpsFixValid&&(millis()-lastGpsFixMs<=GPS_DATA_TIMEOUT_MS);}

float laneCenterY(float distanceM){
  if(!laneDynamicEnabled || !gpsSpeedValid || !gpsHasFix() || gpsSpeedKmh<LANE_MIN_SPEED_KMH ||
     !laneYawValid || millis()-laneYawRxMs>LANE_YAW_TIMEOUT_MS || !isfinite(laneYawDps))return 0.0f;
  const float v=gpsSpeedKmh/3.6f;
  if(v<8.33f)return 0.0f;
  const float x=fminf(distanceM,LANE_MAX_PREDICT_DIST_M);
  const float yawRad=laneYawDps*0.01745329252f;
  const float predicted=LANE_YAW_TO_RADAR_Y_SIGN*(yawRad*x*x/(2.0f*v));
  return fmaxf(-LANE_MAX_CENTER_OFFSET_M,fminf(LANE_MAX_CENTER_OFFSET_M,predicted));
}
uint8_t getGpsState(){return !gpsHasData()?GPS_OFF:(gpsHasFix()?GPS_FIX:GPS_NO_FIX);}

void configureGps5Hz(){
  delay(150); GPSSerial.print(GPS_CMD_GGA_RMC_ONLY); GPSSerial.flush();
  delay(100); GPSSerial.print(GPS_CMD_5HZ); GPSSerial.flush();
}
void readGps(){
  while(GPSSerial.available()){
    char c=GPSSerial.read();gpsDataSeen=true;lastGpsByteMs=millis();gps.encode(c);
  }
  if(gps.location.isValid()&&gps.location.age()<GPS_DATA_TIMEOUT_MS){gpsFixValid=true;lastGpsFixMs=millis();}
  else if(millis()-lastGpsFixMs>GPS_DATA_TIMEOUT_MS)gpsFixValid=false;
  if(gpsHasFix()&&gps.speed.isValid()&&gps.speed.age()<GPS_SPEED_TIMEOUT_MS){
    gpsSpeedKmh=gps.speed.kmph();gpsSpeedValid=true;lastGpsValidSpeedMs=millis();
  } else if(!gpsHasFix()||millis()-lastGpsValidSpeedMs>GPS_SPEED_TIMEOUT_MS){
    gpsSpeedKmh=0;gpsSpeedValid=false;
  }
}

void sendVehicleInputs(){
  static unsigned long last=0;if(millis()-last<20)return;last=millis();
  uint8_t d[8]={0};
  float s=gpsSpeedValid?constrain(gpsSpeedKmh,0.0f,270.0f):0;
  uint16_t raw=(uint16_t)(s/VEHICLE_SPEED_FACTOR_KMH_PER_BIT+0.5f);
  setMotorolaUnsigned(d,4,13,raw);setMotorolaUnsigned(d,16,1,0);sendCanFrame(0x330,d,8);
  memset(d,0,8);setMotorolaUnsigned(d,3,2,2);sendCanFrame(0x210,d,8);
  memset(d,0,8);setMotorolaUnsigned(d,7,16,0);setMotorolaUnsigned(d,23,8,0);
  setMotorolaUnsigned(d,30,1,1);setMotorolaUnsigned(d,31,1,0);sendCanFrame(0x221,d,8);
}

// Only pass-by needs a coherent pair. Keep the existing raw FCW/diagnostic path.
void observePart(uint8_t slot,uint8_t part,uint8_t counter);
void discardPair(uint8_t slot);
void consumePassByPair(uint8_t i,unsigned long now);

void readCan(){
  if(!canOk)return;
  twai_message_t m;
  while(twai_receive(&m,0)==ESP_OK){
    if(m.extd)continue;
    uint32_t id=m.identifier;
    if(m.rtr||m.data_length_code!=8){
      if(id>=0x50&&id<=0x77)discardPair(id-0x50);
      if(id>=0x20&&id<=0x47)discardPair(id-0x20);
      continue;
    }
    if(id>=0x50&&id<=0x77){radarSeen=true;lastRadarFrameMs=millis();decodePart1(id,m.data);
      observePart(id-0x50,1,getMotorolaUnsigned(m.data,51,4));
    }
    else if(id>=0x20&&id<=0x47){radarSeen=true;lastRadarFrameMs=millis();decodePart2(id,m.data);
      observePart(id-0x20,2,getMotorolaUnsigned(m.data,51,4));
    }
    else if(id==0x80){radarSeen=true;lastRadarFrameMs=millis();decodeStatus(m.data);}
  }
  if(millis()-lastRadarFrameMs>RADAR_CAN_TIMEOUT_MS){
    if(radarSeen)clearRadarTargets();
    radarSeen=false;statusSeen=false;radarWorking=false;radarBlocked=false;radarMisalign=0;
  }
}


// v12.4 EXPERIMENTAL trajectory-based oncoming pass-by classifier.
// This is NOT a safety-certified collision avoidance algorithm. In particular,
// the camera-free system cannot reliably distinguish lanes on an unseen bend.
// Fail-open for alerts: uncertain, stale or conflicting tracks remain MAIN.
// No logging, display protocol change or diagnostic telemetry.
struct PassByTrack {
  bool active=false;
  uint8_t motion=0;
  uint8_t samples=0;
  uint8_t consistent=0;
  unsigned long firstMs=0, lastMs=0;
  uint8_t id=0xFF;
  float x=0,y=0, predictedY=0;
  bool safe=false;
};
// Per slot, with explicit ID ownership. No history follows a reused ID.
struct PassByPair {
  uint8_t mask=0, counter=0;
  unsigned long firstPartMs=0;
  bool consumed=false;
};
PassByPair pairs[40];
PassByTrack passByTracks[40];
const unsigned long PAIR_WINDOW_MS=50;
const uint8_t PASSBY_MIN_SAMPLES=9;
const uint8_t PASSBY_MIN_CONSISTENT=6;
const unsigned long PASSBY_MIN_TRACK_MS=550;
const unsigned long PASSBY_MAX_GAP_MS=250;
const float PASSBY_CLEARANCE_M=5.0f;  // deliberately larger than a lane width

void discardPair(uint8_t slot){
  pairs[slot]=PassByPair();
  passByTracks[slot]=PassByTrack();
}

void resetPassByTracks(){
  for(uint8_t i=0;i<40;i++)discardPair(i);
}

void observePart(uint8_t slot,uint8_t part,uint8_t counter){
  RadarTarget &t=targets[slot];
  // Retain raw freshness independently of pass-by eligibility and mode.
  t.partMs[part-1]=t.lastMs;
  t.partCounter[part-1]=counter;
  PassByPair &p=pairs[slot];
  PassByTrack &h=passByTracks[slot];
  const unsigned long now=t.lastMs;
  if((part==1 && (!t.valid || t.exstProb<90.0f)) ||
     (part==2 && (!t.measured || (t.type!=1 && t.type!=2)))){
    discardPair(slot);
    return;
  }
  if(part==1 && h.active && h.id!=t.objId)h=PassByTrack();
  if(p.consumed){
    if(counter==p.counter){ // replay, including a changed payload with the same counter
      h=PassByTrack();
      return;
    }
    if(counter!=((p.counter+1)&15))h=PassByTrack();
    p=PassByPair();
  }
  if(p.mask && (p.counter!=counter || (p.mask&part) ||
                now-p.firstPartMs>PAIR_WINDOW_MS)){
    discardPair(slot);
    return;
  }
  if(!p.mask){p.firstPartMs=now;p.counter=counter;}
  p.mask|=part;
  // Consume before twai_receive can overwrite either half of this slot.
  if(p.mask==3)consumePassByPair(slot,now);
}

bool passByInputsOk(unsigned long now){
  return radarPowerOn && displayHeartbeatSeen &&
    now-lastDisplayHeartbeatMs<=DISPLAY_HEARTBEAT_TIMEOUT_MS &&
    laneYawValid && now-passByYawSampleMs<=PASSBY_LINK_MS && uiSequence-yawEcho<=3 &&
    isfinite(laneYawDps) && fabsf(laneYawDps)<=1.5f &&
    isfinite(passByYawDps) && fabsf(passByYawDps)<=1.5f &&
    gpsHasFix() && gpsSpeedValid && gpsSpeedKmh>=30.0f &&
    now-lastGpsValidSpeedMs<=GPS_SPEED_TIMEOUT_MS;
}

void updatePassByTracks(){
  const unsigned long now=millis();
  if(!passByInputsOk(now)){resetPassByTracks();return;}
  for(uint8_t i=0;i<40;i++){
    PassByPair &p=pairs[i];
    PassByTrack &h=passByTracks[i];
    if((h.active && now-h.lastMs>PASSBY_MAX_GAP_MS) ||
       (p.mask && !p.consumed && now-p.firstPartMs>PAIR_WINDOW_MS)){
      discardPair(i);
    }
  }
}

// now is the second part's decode time, not the end of the receive loop.
// Legacy twai_message_t has no bus timestamp. Never infer spacing from counters.
void consumePassByPair(uint8_t i,unsigned long now){
    const RadarTarget &t=targets[i];
    PassByPair &p=pairs[i];
    PassByTrack &h=passByTracks[i];
    if(!passByInputsOk(now) || !t.valid || !t.measured || t.objId==0xFF ||
       !isfinite(t.x)||!isfinite(t.y)||!isfinite(t.vx)||!isfinite(t.vy)){
      discardPair(i);
      return;
    }
    p.consumed=true;
    const bool continuous=h.active && now-h.lastMs<=PASSBY_MAX_GAP_MS && h.id==t.objId &&
      hypotf(t.x-h.x,t.y-h.y)<=8.0f && h.motion==t.motion;
    if(!continuous){h=PassByTrack();h.active=true;h.id=t.objId;h.firstMs=now;}
    h.lastMs=now;h.x=t.x;h.y=t.y;h.motion=t.motion;
    if(h.samples<255)h.samples++;
    bool clear=false;
    if((t.type==1||t.type==2) && t.exstProb>=90.0f &&
       t.x>=25.0f && t.x<=160.0f && t.vx<=-12.0f &&
       gpsSpeedKmh+t.vx*3.6f<=-20.0f && fabsf(t.vy)>=0.6f){
      const float crossingT=-t.x/t.vx;
      if(crossingT>=0.5f && crossingT<=6.0f){
        // Target's extrapolated lateral position when it reaches our x=0.
        // Include a conservative approximation of our own yaw displacement.
        const float yawRad=passByYawDps*0.01745329252f;
        const float egoShift=0.5f*(gpsSpeedKmh/3.6f)*yawRad*crossingT*crossingT;
        const float predictedY=t.y+t.vy*crossingT-LANE_YAW_TO_RADAR_Y_SIGN*egoShift;
        const float relativeY=t.y-laneCenterY(t.x);
        const float projectedClearance=fabsf(predictedY);
        // Never dismiss a track moving toward our lane or switching sides.
        const bool movingOut=(relativeY*t.vy>0.0f) &&
                             (relativeY*predictedY>0.0f);
        const bool stableProjection=h.samples<=1 ||
          (predictedY*h.predictedY>0.0f && fabsf(predictedY-h.predictedY)<2.0f);
        clear=movingOut && stableProjection && projectedClearance>=PASSBY_CLEARANCE_M &&
              fabsf(relativeY)>=0.6f && fabsf(egoShift)<2.0f;
        h.predictedY=predictedY;
      }
    }
    if(clear){if(h.consistent<255)h.consistent++;}
    else h.consistent=0;
    h.safe=clear && h.samples>=PASSBY_MIN_SAMPLES &&
      h.consistent>=PASSBY_MIN_CONSISTENT &&
      now-h.firstMs>=PASSBY_MIN_TRACK_MS;
}

// Keep suppression off until validated on recorded radar data.
const bool PASSBY_SUPPRESSION_ENABLED=false;

bool isConfidentPassBy(const RadarTarget &t){
  if(!PASSBY_SUPPRESSION_ENABLED)return false;
  const unsigned long now=millis();
  if(!passByInputsOk(now) || !t.valid || !t.measured)return false;
  for(uint8_t i=0;i<40;i++){
    if(&targets[i]!=&t)continue;
    const PassByTrack &h=passByTracks[i];
    return pairs[i].consumed && h.active && h.id==t.objId && h.safe &&
           now-h.lastMs<=PASSBY_MAX_GAP_MS && now-pairs[i].firstPartMs<=PASSBY_MAX_GAP_MS;
  }
  return false;
}

bool isFrontTarget(const RadarTarget &t){
  if(!t.gotP1||!t.gotP2||!t.valid)return false;
  if(millis()-t.lastMs>TARGET_TIMEOUT_MS)return false;
  if(t.x<MIN_TARGET_DIST_M||t.x>RADAR_MAX_DIST_M)return false;
  if(t.exstProb<MIN_EXIST_PROB_PERCENT||!t.measured)return false;

  // Small hysteresis for an already selected target, never 4.5 m.
  bool tracked=(t.objId==stableTargetId)&&
               (millis()-stableTargetLastMs<TRACKED_HOLD_MS);
  // Curved ego-lane center, derived from gyro yaw and GPS speed.
  // Classification corridor only; radar acquisition and secondary display unchanged.
  const float relativeY=t.y-laneCenterY(t.x);
  const float signedAngle=atan2f(relativeY,t.x)*57.29578f;
  const bool oncomingSide=(relativeY*LANE_ONCOMING_SIDE_SIGN)>0.0f;
  const float maxAngle=(oncomingSide?LANE_ONCOMING_ANGLE_DEG:LANE_OTHER_ANGLE_DEG)
                       +(tracked?LANE_TRACKED_EXTRA_ANGLE_DEG:0.0f);
  if(fabsf(signedAngle)>maxAngle)return false;
  float allowed=CORRIDOR_BASE_HALF_WIDTH_M+t.x*CORRIDOR_GROW_PER_M;
  allowed=min(allowed,CORRIDOR_MAX_HALF_WIDTH_M);
  if(oncomingSide)allowed*=LANE_ONCOMING_WIDTH_RATIO;
  if(tracked)allowed+=TRACKED_CORRIDOR_MARGIN_M;
  if(fabsf(relativeY)>allowed)return false;
  return true;
}

// v12.3: Warning sector is independent of MAIN TARGET classification.
// Main selection is unchanged. The warning output is permitted only when
// that same main target is inside these stricter angular bounds, measured
// relative to the dynamically predicted lane center.
bool inWarningSector(const RadarTarget &t){
  const float relativeY=t.y-laneCenterY(t.x);
  const bool oncoming=(relativeY*LANE_ONCOMING_SIDE_SIGN)>0.0f;
  const float angle=fabsf(atan2f(relativeY,t.x)*57.29578f);
  return angle <= (oncoming?WARNING_ONCOMING_ANGLE_DEG:WARNING_OTHER_ANGLE_DEG);
}

// v12.1: only candidates within this distance of the nearest detection
// may compete on quality/track stability. A distant car must not win merely
// because its radar existence probability or track ID is stronger.
const float MAIN_TARGET_DISTANCE_TIE_M=3.0f;
bool getBestFrontTarget(RadarTarget &best){
  float nearestX=RADAR_MAX_DIST_M+1.0f;
  for(uint8_t i=0;i<40;i++){
    if(isFrontTarget(targets[i]) && !isConfidentPassBy(targets[i]) && targets[i].x<nearestX)
      nearestX=targets[i].x;
  }
  if(nearestX>RADAR_MAX_DIST_M)return false;

  bool found=false;
  float bestScore=-1.0e9f;
  for(uint8_t i=0;i<40;i++){
    const RadarTarget &t=targets[i];
    if(!isFrontTarget(t) || isConfidentPassBy(t) || t.x>nearestX+MAIN_TARGET_DISTANCE_TIE_M)continue;
    const float relativeY=t.y-laneCenterY(t.x);
    const float relativeAngle=atan2f(relativeY,t.x)*57.29578f;
    // Distance dominates globally. For near-equal-distance targets,
    // prefer centered/high-confidence tracks and avoid ID flicker.
    float score=t.exstProb*2.0f-fabsf(relativeAngle)*40.0f
                -fabsf(relativeY)*20.0f-(t.x-nearestX)*20.0f;
    if(t.objId==stableTargetId && millis()-stableTargetLastMs<700)
      score+=40.0f;
    if(!found || score>bestScore){bestScore=score;best=t;found=true;}
  }
  if(found){stableTargetId=best.objId;stableTargetLastMs=millis();}
  return found;
}

bool isSecondaryTrafficTarget(const RadarTarget &t){
  if(!gpsHasFix()||!gpsSpeedValid)return false;
  if(!t.gotP1||!t.gotP2||!t.valid||!t.measured)return false;
  if(millis()-t.lastMs>TARGET_TIMEOUT_MS)return false;
  const float displayLimit=sensitivity==SENS_NORMAL ? SECONDARY_MAX_DIST_M : MAX_CAN_X_M;
  if(t.x<SECONDARY_MIN_DIST_M||t.x>displayLimit||t.exstProb<SECONDARY_MIN_EXIST_PROB)return false;
  // v12.1: also keep other in-lane vehicles visible as secondary outlines.
  // The selected main target is excluded by collectSecondary() below.
  if(!(t.type==1||t.type==2))return false;
  float a=fabsf(atan2f(t.y,t.x)*57.29578f);
  if(a>SECONDARY_MAX_ANGLE_DEG||fabsf(t.y)>SECONDARY_MAX_ABS_Y_M)return false;
  float absSpeed=gpsSpeedKmh+t.vx*3.6f;
  return isConfidentPassBy(t) || (absSpeed>=SECONDARY_MIN_ABS_SPEED_KMH&&absSpeed<=SECONDARY_MAX_ABS_SPEED_KMH);
}

uint8_t collectSecondary(const RadarTarget *mainT, RadarTarget out[]){
  uint8_t n=0;
  for(uint8_t i=0;i<40;i++){
    auto &t=targets[i];if(!isSecondaryTrafficTarget(t))continue;
    if(mainT&&t.objId==mainT->objId)continue;
    uint8_t pos=n;
    while(pos>0&&out[pos-1].x>t.x){if(pos<MAX_SECONDARY_TARGETS)out[pos]=out[pos-1];pos--;}
    if(pos<MAX_SECONDARY_TARGETS){out[pos]=t;if(n<MAX_SECONDARY_TARGETS)n++;}
  }
  return n;
}

bool calcTtc(const RadarTarget &t,float &ttc){
  ttc=-1.0f;
  if(!gpsHasFix()||!gpsSpeedValid||!isfinite(gpsSpeedKmh))return false;
  if(gpsSpeedKmh<TTC_MIN_GPS_SPEED_KMH||gpsSpeedKmh>=TTC_MAX_GPS_SPEED_KMH)return false;
  float closing=-t.vx;if(closing<=TTC_MIN_CLOSING_SPEED_MS||t.x<=0)return false;
  const float seconds=t.x/closing;
  if(!isfinite(seconds)||seconds<=0)return false;
  ttc=seconds;
  return true;
}
uint8_t riskFor(const RadarTarget &t,bool tv,float ttc){
  if(tv){if(ttc<3)return RISK_RED;if(ttc<6)return RISK_YELLOW;return RISK_GREEN;}
  if(t.x<20)return RISK_RED;if(t.x<50)return RISK_YELLOW;return RISK_GREEN;
}

void setRadarPower(bool on){
  radarPowerOn=on;
  digitalWrite(RADAR_POWER_PIN,(on==RADAR_POWER_ACTIVE_HIGH)?HIGH:LOW);
  if(!on){clearRadarTargets();radarSeen=false;radarWorking=false;}
}

uint16_t laneYawCrc16(const uint8_t *data,size_t len){
  uint16_t crc=0xFFFF;
  while(len--){
    crc^=(uint16_t)(*data++)<<8;
    for(uint8_t i=0;i<8;i++)crc=(crc&0x8000)?(crc<<1)^0x1021:(crc<<1);
  }
  return crc;
}


// SETTINGS_MENU_V1 protocol: S3->WROOM C3 3C 50 KEY FLOAT32 CRC16(KEY+FLOAT);
// request all: C3 3C 51; WROOM->S3 D4 4D KEY FLOAT32 CRC16(KEY+FLOAT).
// Keys 1/2 are positive angular magnitudes (oncoming/other), not signed angles.
// 3 dynamic corridor; 4/5 warning output enable; 6/7 TTC thresholds.
Preferences laneSettingsPrefs;
const uint8_t CMD_SETTINGS_SET=0x50, CMD_SETTINGS_GET=0x51, CMD_SETTINGS_RESET=0x52;
float settingValue(uint8_t key){
  switch(key){
    case 1:return LANE_ONCOMING_ANGLE_DEG;
    case 2:return LANE_OTHER_ANGLE_DEG;
    case 3:return laneDynamicEnabled?1.0f:0.0f;
    case 4:return warning1Enabled?1.0f:0.0f;
    case 5:return warning2Enabled?1.0f:0.0f;
    case 6:return WARN1_TTC_SEC;
    case 7:return WARN2_TTC_SEC;
    case 8:return WARNING_ONCOMING_ANGLE_DEG;
    case 9:return WARNING_OTHER_ANGLE_DEG;
    case SETTING_SENSITIVITY:return (float)sensitivity;
    default:return NAN;
  }
}
bool validSensitivity(float value){
  return value==(float)SENS_NORMAL || value==(float)SENS_HIGH || value==(float)SENS_LOW;
}

bool applySetting(uint8_t key,float value){
  if(!isfinite(value))return false;
  switch(key){
    case 1: if(value<0.3f||value>3.0f)return false; LANE_ONCOMING_ANGLE_DEG=value;break;
    case 2: if(value<0.5f||value>3.0f)return false; LANE_OTHER_ANGLE_DEG=value;break;
    case 3: if(value!=0.0f&&value!=1.0f)return false; laneDynamicEnabled=value>0.5f;break;
    case 4: if(value!=0.0f&&value!=1.0f)return false; warning1Enabled=value>0.5f;break;
    case 5: if(value!=0.0f&&value!=1.0f)return false; warning2Enabled=value>0.5f;break;
    case 6: if(value<3.0f||value>12.0f||value<=WARN2_TTC_SEC)return false;WARN1_TTC_SEC=value;break;
    case 7: if(value<1.0f||value>6.0f||value>=WARN1_TTC_SEC)return false;WARN2_TTC_SEC=value;break;
    case 8: if(value<0.1f||value>3.0f)return false;WARNING_ONCOMING_ANGLE_DEG=value;break;
    case 9: if(value<0.1f||value>3.0f)return false;WARNING_OTHER_ANGLE_DEG=value;break;
    case SETTING_SENSITIVITY:
      if(!validSensitivity(value))return false;
      if(laneSettingsPrefs.putFloat("s10",value)!=sizeof(float))return false;
      sensitivity=(Sensitivity)(uint8_t)value;
      return true;
    default:return false;
  }
  char keyName[8];snprintf(keyName,sizeof(keyName),"s%u",(unsigned)key);
  laneSettingsPrefs.putFloat(keyName,settingValue(key));
  return true;
}
void resetLaneSettings(){
  // Factory values matching the unmodified v12.3 firmware.
  LANE_ONCOMING_ANGLE_DEG=0.5f;
  LANE_OTHER_ANGLE_DEG=1.5f;
  laneDynamicEnabled=true;
  warning1Enabled=true;
  warning2Enabled=true;
  WARN1_TTC_SEC=6.0f;
  WARN2_TTC_SEC=3.0f;
  WARNING_ONCOMING_ANGLE_DEG=0.4f;
  WARNING_OTHER_ANGLE_DEG=1.0f;
  sensitivity=SENS_NORMAL;
  for(uint8_t key=1;key<=LAST_SETTING;key++){
    char name[8];snprintf(name,sizeof(name),"s%u",(unsigned)key);
    laneSettingsPrefs.putFloat(name,settingValue(key));
  }
}
void sendSettingReply(uint8_t key){
  const float value=settingValue(key);
  if(!isfinite(value))return;
  uint8_t packet[9]={0xD4,0x4D,key};
  memcpy(packet+3,&value,4);
  const uint16_t crc=laneYawCrc16(packet+2,5);
  packet[7]=(uint8_t)crc;packet[8]=(uint8_t)(crc>>8);
  DisplaySerial.write(packet,sizeof(packet));
}
void loadLaneSettings(){
  laneSettingsPrefs.begin("lane-v12",false);
  sensitivity=SENS_NORMAL;
  for(uint8_t key=1;key<=LAST_SETTING;key++){
    char name[8];snprintf(name,sizeof(name),"s%u",(unsigned)key);
    if(laneSettingsPrefs.isKey(name)){
      float value=laneSettingsPrefs.getFloat(name,NAN);
      // Load only validated values, do not rewrite flash on startup.
      switch(key){
        case 1:if(value>=0.3f&&value<=3.0f)LANE_ONCOMING_ANGLE_DEG=value;break;
        case 2:if(value>=0.5f&&value<=3.0f)LANE_OTHER_ANGLE_DEG=value;break;
        case 3:if(value==0.0f||value==1.0f)laneDynamicEnabled=value>0.5f;break;
        case 4:if(value==0.0f||value==1.0f)warning1Enabled=value>0.5f;break;
        case 5:if(value==0.0f||value==1.0f)warning2Enabled=value>0.5f;break;
        case 6:if(value>=3.0f&&value<=12.0f)WARN1_TTC_SEC=value;break;
        case 7:if(value>=1.0f&&value<=6.0f)WARN2_TTC_SEC=value;break;
        case 8:if(value>=0.1f&&value<=3.0f)WARNING_ONCOMING_ANGLE_DEG=value;break;
        case 9:if(value>=0.1f&&value<=3.0f)WARNING_OTHER_ANGLE_DEG=value;break;
        case SETTING_SENSITIVITY:
          if(validSensitivity(value))sensitivity=(Sensitivity)(uint8_t)value;
          break;
      }
    }
  }
  if(WARN2_TTC_SEC>=WARN1_TTC_SEC){WARN1_TTC_SEC=6.0f;WARN2_TTC_SEC=3.0f;}
}
void invalidateYaw(){
  laneYawValid=false;
  resetPassByTracks();
}

void processDisplayCommands(){
  static uint8_t state=0,cmd=0,yawBuf[17]={CMD_LANE_YAW},yawPos=0,settingBuf[7],settingPos=0;
  static unsigned long lastByteMs=0;
  if(!passByInputsOk(millis()))resetPassByTracks();
  if(state==3 && millis()-lastByteMs>100){invalidateYaw();state=0;}
  while(DisplaySerial.available()){
    const uint8_t b=DisplaySerial.read();
    const unsigned long now=millis();
    if(now-lastByteMs>100)state=0; // abandon incomplete command
    lastByteMs=now;
    if(state==0){if(b==CMD_MAGIC1)state=1;}
    else if(state==1){state=(b==CMD_MAGIC2)?2:(b==CMD_MAGIC1?1:0);}
    else if(state==2){
      cmd=b;
      if(cmd==CMD_LANE_YAW){yawPos=1;state=3;}
      else if(cmd==CMD_SETTINGS_SET){settingPos=0;state=4;}
      else if(cmd==CMD_SETTINGS_GET){state=0;for(uint8_t k=1;k<=LAST_SETTING;k++)sendSettingReply(k);}
      else if(cmd==CMD_SETTINGS_RESET){state=0;resetLaneSettings();for(uint8_t k=1;k<=LAST_SETTING;k++)sendSettingReply(k);}
      else{
        state=0;
        if(cmd==1)setRadarPower(!radarPowerOn);
        else if(cmd==2)setRadarPower(true);
        else if(cmd==3)setRadarPower(false);
        else if(cmd==CMD_DISPLAY_HEARTBEAT){
          lastDisplayHeartbeatMs=now;displayHeartbeatSeen=true;
        }
      }
    }else if(state==3){
      yawBuf[yawPos++]=b;
      if(yawPos==sizeof(yawBuf)){
        float value,current;
        uint32_t echo;
        memcpy(&value,yawBuf+2,sizeof(value));
        memcpy(&echo,yawBuf+6,sizeof(echo));
        memcpy(&current,yawBuf+10,sizeof(current));
        const uint16_t received=yawBuf[15]|((uint16_t)yawBuf[16]<<8);
        if(laneYawCrc16(yawBuf,15)==received && yawBuf[1]==1 && yawBuf[14]<=50 &&
           isfinite(value) && fabsf(value)<=45.0f && isfinite(current) && uiSequence-echo<=3){
          laneYawDps=value;laneYawRxMs=now;yawEcho=echo;laneYawValid=true;
          passByYawDps=current;passByYawSampleMs=now-yawBuf[14];
          if(!passByInputsOk(now))resetPassByTracks();
        }else invalidateYaw();
        state=0;
      }
    }else if(state==4){
      settingBuf[settingPos++]=b;
      if(settingPos==7){
        const uint16_t received=(uint16_t)settingBuf[5]|((uint16_t)settingBuf[6]<<8);
        uint8_t payload[6]={CMD_SETTINGS_SET,settingBuf[0],settingBuf[1],settingBuf[2],settingBuf[3],settingBuf[4]};
        if(laneYawCrc16(payload,sizeof(payload))==received){
          float value;memcpy(&value,settingBuf+1,4);
          if(applySetting(settingBuf[0],value))sendSettingReply(settingBuf[0]);
          else sendSettingReply(settingBuf[0]); // authoritative value on rejection
        }
        state=0;
      }
    }
  }
}

uint8_t updateWarnings(bool hasMain,const RadarTarget &m){
  bool w1=false,w2=false;
  if(hasMain&&radarPowerOn&&inWarningSector(m)){
    float ttc;bool tv=calcTtc(m,ttc);
    if(tv){w2=ttc<WARN2_TTC_SEC;w1=!w2&&ttc<WARN1_TTC_SEC;}
    else {w2=m.x<WARN2_DIST_M;w1=!w2&&m.x<WARN1_DIST_M;}
  }
  digitalWrite(AUDIO_WARN1_PIN,((w1 && warning1Enabled)==AUDIO_ACTIVE_HIGH)?HIGH:LOW);
  digitalWrite(AUDIO_WARN2_PIN,((w2 && warning2Enabled)==AUDIO_ACTIVE_HIGH)?HIGH:LOW);
  return w2 ? RISK_RED : (w1 ? RISK_YELLOW : RISK_GREEN);
}

// Extra city TTC is visual only. Never feed it into the audio path.
bool cityTtc(const RadarTarget &t,float &ttc){
  ttc=-1.0f;
  const unsigned long now=millis();
  const unsigned long a=now-t.partMs[0], b=now-t.partMs[1];
  if(!gpsHasFix() || !gpsSpeedValid || !(gpsSpeedKmh>=0 && gpsSpeedKmh<TTC_MIN_GPS_SPEED_KMH) ||
     !gps.speed.isValid() || gps.speed.age()>=GPS_SPEED_TIMEOUT_MS ||
     !gps.location.isValid() || gps.location.age()>=GPS_DATA_TIMEOUT_MS ||
     !t.valid || !t.measured || !t.gotP1 || !t.gotP2 ||
     a>TARGET_TIMEOUT_MS || b>TARGET_TIMEOUT_MS || (a>b?a-b:b-a)>PAIR_WINDOW_MS ||
     t.partCounter[0]!=t.partCounter[1] || !isfinite(t.vx) ||
     -t.vx<=TTC_MIN_CLOSING_SPEED_MS || t.x<=0)return false;
  const float seconds=t.x/(-t.vx);
  if(!isfinite(seconds)||seconds<=0)return false;
  ttc=seconds;
  return true;
}

uint8_t visualRisk(const RadarTarget &t,uint8_t warning,float &ttc){
  bool tv=calcTtc(t,ttc);
  uint8_t risk=riskFor(t,tv,ttc);
  if(sensitivity!=SENS_LOW){
    if(sensitivity==SENS_HIGH && tv){
      if(ttc<HIGH_RED_SEC)return RISK_RED;
      if(ttc<HIGH_YELLOW_SEC)return RISK_YELLOW;
    }
    return risk;
  }
  if(!tv && cityTtc(t,ttc)){
    const uint8_t city=riskFor(t,true,ttc);
    if(city>risk)risk=city;
  }
  return warning>risk ? warning : risk;
}

// Closest valid raw radar object within +/-2 degrees of physical radar axis.
// Independent of GPS, ego-lane, TTC, classification, and warning selection.
// Stationary objects are allowed if the radar actually transmits them.
bool findDiagnosticTarget(RadarTarget &best,uint8_t &count){
  count=0;
  bool found=false;
  float nearest=1.0e9f;
  const unsigned long now=millis();
  for(uint8_t i=0;i<40;i++){
    const RadarTarget &t=targets[i];
    if(!t.gotP1 || !t.gotP2 || !t.valid)continue;
    if(now-t.lastMs>TARGET_TIMEOUT_MS)continue;
    if(!isfinite(t.x)||!isfinite(t.y)||t.x<=0.0f||t.x>RADAR_MAX_DIST_M)continue;
    if(fabsf(atan2f(t.y,t.x)*57.2957795f)>2.0f)continue;
    if(count<255)count++;
    float distance=hypotf(t.x,t.y);
    if(distance<nearest){nearest=distance;best=t;found=true;}
  }
  return found;
}

void sendUiFrame(){
  static unsigned long last=0;
  if(millis()-last<33)return;last=millis();

  RadarTarget mainT;bool hasMain=radarPowerOn&&radarSeen&&getBestFrontTarget(mainT);
  RadarTarget sec[MAX_SECONDARY_TARGETS];uint8_t n=collectSecondary(hasMain?&mainT:nullptr,sec);
  const uint8_t warning=updateWarnings(hasMain,mainT);

  UiFrame f={};f.magic=FRAME_MAGIC;f.version=PROTOCOL_VERSION;f.size=sizeof(UiFrame);
  f.sequence=++uiSequence;f.radarPower=radarPowerOn;f.radarSeen=radarSeen;f.radarWorking=radarWorking;
  f.radarBlocked=radarBlocked;f.radarMisalign=radarMisalign;f.gpsState=getGpsState();
  f.secondaryCount=n;f.gpsSpeed=gpsSpeedValid?gpsSpeedKmh:0;
  f.reserved=heaterStatus; // protocol v1 reserved byte: 0 OFF, 1 ON, 2 UNKNOWN
  RadarTarget diag={};uint8_t diagCount=0;
  if(radarPowerOn && radarSeen && findDiagnosticTarget(diag,diagCount)){
    f.diagValid=1;f.diagCount=diagCount;
    f.diagX=diag.x;f.diagY=diag.y;f.diagVx=diag.vx;
  }else{f.diagValid=0;f.diagCount=0;}


  f.mainTarget.ttc=-1.0f;
  for(uint8_t i=0;i<MAX_SECONDARY_TARGETS;i++)f.secondary[i].ttc=-1.0f;
  if(hasMain){
    float ttc=-1.0f;
    const uint8_t risk=visualRisk(mainT,warning,ttc);
    f.mainTarget={1,mainT.objId,mainT.type,risk,mainT.x,mainT.y,mainT.vx,ttc};
  }
  for(uint8_t i=0;i<n;i++) f.secondary[i]={1,sec[i].objId,sec[i].type,0,sec[i].x,sec[i].y,sec[i].vx,-1.0f};

  f.crc=crc16((uint8_t*)&f,sizeof(f)-2);
  DisplaySerial.write((uint8_t*)&f,sizeof(f));
}


// Diagnostic LED patterns (active HIGH):
//   everything OK              -> 80 ms flash every 2 s
//   radar missing              -> 500 ms ON / 500 ms OFF
//   display heartbeat missing  -> two short flashes, then pause
//   radar + display missing    -> three short flashes, then pause
//
// An intentionally powered-off radar is NOT treated as a radar fault.
void updateStatusLed(){
  const unsigned long now=millis();

  const bool displayOk =
      displayHeartbeatSeen &&
      (now-lastDisplayHeartbeatMs <= DISPLAY_HEARTBEAT_TIMEOUT_MS);

  const bool radarOk =
      !radarPowerOn ||
      (radarSeen && (now-lastRadarFrameMs <= RADAR_CAN_TIMEOUT_MS));

  bool led=false;

  if(radarOk && displayOk){
    // 80 ms heartbeat once every 2 seconds.
    led=(now%2000UL)<80UL;
  }else if(!radarOk && displayOk){
    // Radar fault: unmistakable slow square wave.
    led=(now%1000UL)<500UL;
  }else{
    // Display fault = 2 flashes; both faults = 3 flashes.
    const uint8_t flashes=radarOk?2:3;
    const unsigned long cycle=2000UL;
    const unsigned long t=now%cycle;
    // Each flash: 120 ms ON + 120 ms OFF.
    for(uint8_t i=0;i<flashes;i++){
      const unsigned long start=(unsigned long)i*240UL;
      if(t>=start && t<start+120UL){led=true;break;}
    }
  }

  digitalWrite(STATUS_LED_PIN,led?HIGH:LOW);
}

void setup(){
  Serial.begin(115200);
  loadLaneSettings();
  pinMode(HEATER_CURRENT_ADC_PIN,INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(HEATER_CURRENT_ADC_PIN,ADC_11db);
  pinMode(STATUS_LED_PIN,OUTPUT);digitalWrite(STATUS_LED_PIN,LOW);
  pinMode(RADAR_POWER_PIN,OUTPUT);pinMode(AUDIO_WARN1_PIN,OUTPUT);pinMode(AUDIO_WARN2_PIN,OUTPUT);
  setRadarPower(true);
  digitalWrite(AUDIO_WARN1_PIN,AUDIO_ACTIVE_HIGH?LOW:HIGH);
  digitalWrite(AUDIO_WARN2_PIN,AUDIO_ACTIVE_HIGH?LOW:HIGH);

  GPSSerial.begin(GPS_BAUD,SERIAL_8N1,GPS_RX_PIN,GPS_TX_PIN);
  configureGps5Hz();
  DisplaySerial.begin(DISPLAY_BAUD,SERIAL_8N1,DISP_RX_PIN,DISP_TX_PIN);
  canOk=initCan();
}

void loop(){
  processDisplayCommands();
  readGps();
  sendVehicleInputs();
  readCan();
  updateHeaterCurrent();
  updatePassByTracks();
  sendUiFrame();
  updateStatusLed();
}
