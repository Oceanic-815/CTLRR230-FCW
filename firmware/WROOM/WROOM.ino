// v12.8 ADAPTIVE TARGET TRACKING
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
const bool AUDIO_ACTIVE_HIGH = false;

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
float diagnosticAdcMv=NAN;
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
  bool gotP1=false, gotP2=false, valid=false, measured=false, newObject=false;
  uint8_t objId=0xFF, type=0, motion=0;
  float x=0, y=0, vx=0, vy=0, exstProb=0;
  unsigned long lastMs=0;
  unsigned long partMs[2]={};
  uint8_t partCounter[2]={};
  uint8_t slot=255;
};
RadarTarget targets[40];
struct CityTrace; // visible to Arduino-generated function prototypes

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
// Separate low-rate reply after its matching UiFrame. No v1 fields repurposed.
struct __attribute__((packed)) DriveInfo {
  uint16_t magic;
  uint8_t version,flags; // bit 0 fresh speed, 1 fresh COG, 2 session active
  uint32_t sequence,tripDm;
  uint16_t courseCdeg,crc;
};
static_assert(sizeof(DriveInfo)==16,"DriveInfo size");
const uint16_t DRIVE_MAGIC=0x47D6;
const uint8_t PROTOCOL_VERSION=1;
const uint8_t CMD_MAGIC1=0xC3, CMD_MAGIC2=0x3C;
bool radarPowerOn=true;

// Average four existing 50 ms samples for the meter only. Keep the actual
// pin voltage visible even when the heater model rejects the inferred amps.
void sampleDiagnosticAdc(float mv,bool gap){
  static float samples[4]={};
  static uint8_t count=0,pos=0;
  if(gap)count=pos=0;
  if(mv<100 || mv>3250 || !isfinite(mv)){
    count=pos=0;
    diagnosticAdcMv=mv;
    return;
  }
  samples[pos]=mv;
  pos=(pos+1)%4;
  if(count<4)count++;
  float sum=0;
  for(uint8_t i=0;i<count;i++)sum+=samples[i];
  diagnosticAdcMv=sum/count;
}

void updateHeaterCurrent(){
  const unsigned long now=millis();
  if(now-lastHeaterSampleMs<HEATER_SAMPLE_INTERVAL_MS)return;
  const bool gap=now-lastHeaterSampleMs>=3*HEATER_SAMPLE_INTERVAL_MS;
  lastHeaterSampleMs=now;

  // ADC voltage -> original ACS712 output voltage -> total supply current.
  const float adcMv=(float)analogReadMilliVolts(HEATER_CURRENT_ADC_PIN);
  sampleDiagnosticAdc(adcMv,gap);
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

const uint8_t SETTING_SENSITIVITY=10, LAST_SETTING=19, SESSION_KEY=17;
enum Sensitivity : uint8_t { SENS_NORMAL=0, SENS_HIGH=1, SENS_LOW=2 };
Sensitivity sensitivity=SENS_NORMAL;
// s11..s16 and s18..s19. Index 6 is reserved, never persisted as s17.
enum Experiment : uint8_t { EXP_PASS=11, EXP_CITY, EXP_PED_ICON, EXP_PED_WARN, EXP_TRUCK, EXP_HOLD,
                            EXP_MAIN=18, EXP_ADAPT };
bool preferences[9]={true,false,false,false,true,true,false,false,false};
bool sessionActive=false;
bool visualOnly=false;
bool experimentKey(uint8_t key){
  return (key>=EXP_PASS && key<=EXP_HOLD) || key==EXP_MAIN || key==EXP_ADAPT;
}
// Shared setting codes and profile values on both boards. Compatibility
// grants neither a session nor permission to bypass sensor/FCW checks.
bool experimentFits(uint8_t key,uint8_t mode){
  if(mode>2)return false;
  switch(key){
    case 11:case 15:case 16:return true;
    case 12:return mode==2;             // CITY MODE: LOW
    case 13:case 14:return mode==1;     // PED ICON, PED WARN: HIGH
    case 18:case 19:return mode!=2;     // MAIN HOLD, ADAPT HOLD
    default:return false;
  }
}
bool experimentOn(uint8_t key){
  if(visualOnly && (key==EXP_PASS || key==EXP_CITY || key==EXP_PED_WARN))return false;
  return sessionActive && experimentFits(key,sensitivity) && preferences[key-EXP_PASS];
}
// A single visual owner. Never feed this state back into stableTargetId.
struct VisualHold {
  unsigned long seen=0,outsideSince=0;
  float initialExcess=0;
  uint8_t slot=255,id=255,counter=255,motion=0;
  bool outside=false,advanced=false;
  uint8_t previousStep=0,outwardSteps=0;
};
VisualHold visualHold;
bool cityEnabled(){return experimentOn(EXP_CITY);}
bool audioRecheck=false;
bool cityPulse=false;
uint8_t soundTestKey=0,activeSoundKey=0;
unsigned long soundTestStart=0;
struct NormalAudio {
  uint8_t slot=255,id=255;
  bool warn1=false,warn2=false;
  unsigned long seen=0;
};
NormalAudio normalAudio;
void stopExperiments();
void resetCity();
void driveAudio(bool w1,bool w2);
void sendSettingReply(uint8_t key);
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
void loseTrack(uint8_t i);
// Keep one unpublished half. targets[] holds only complete snapshots.
struct CanSlot {
  uint8_t data[8]={};
  unsigned long since=0,last=0;
  uint8_t half=0,counter=0,p1=0,p2=0,owner=255;
  bool synced=false;
  uint8_t trialP1=255,trialOffset=255,trialId=255,trialSpan=0;
  unsigned long trialEnd=0;
  uint8_t rejected=255;
  unsigned long rejectedMs=0;
};
CanSlot assembly[40];

void rejectHalf(uint8_t i);
void forgetCity(uint8_t id);
void clearRadarTargets() {
  for(int i=0;i<255;i++)forgetCity(i);
  for(uint8_t i=0;i<40;i++){loseTrack(i);rejectHalf(i);assembly[i]=CanSlot();}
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
// Trip odometer lives on WROOM only. Never persisted or reset by the menu.
const unsigned long TRIP_GAP_MS=1250;
struct TripMeter {
  double meters=0,lat=0,lon=0;
  float kmh=0;
  unsigned long received=0;
  uint32_t stamp=0;
  uint16_t courseCdeg=0;
  bool seen=false,good=false,courseGood=false;
};
TripMeter trip;
void loseTripFix(){
  trip.good=false;trip.courseGood=false;
}
void tripSample(uint32_t stamp,float kmh,double lat,double lon,int cog,unsigned long now){
  if(!isfinite(kmh) || kmh<0 || kmh>270 || !isfinite(lat) || !isfinite(lon) ||
     fabs(lat)>90 || fabs(lon)>180 || stamp>=86400000u){loseTripFix();return;}
  if(trip.seen && stamp==trip.stamp)return; // same UTC epoch, even when replayed
  if(trip.seen && now-trip.received<=TRIP_GAP_MS){
    const uint32_t dt=stamp>=trip.stamp?stamp-trip.stamp:86400000u-trip.stamp+stamp;
    // Keep the last accepted UTC as a watermark even across bad RMCs.
    if(dt>43200000u){loseTripFix();return;}
    if(trip.good && dt<=TRIP_GAP_MS){
      const double sec=dt*0.001;
      const double dy=(lat-trip.lat)*111195.0;
      double dl=lon-trip.lon;
      if(dl>180)dl-=360;
      if(dl< -180)dl+=360;
      const double dx=dl*(111195.0*cos(trip.lat*0.017453292519943295));
      const double limit=25.0+fmax(kmh,trip.kmh)*sec/3.6;
      if(dx*dx+dy*dy>limit*limit || fabs(kmh-trip.kmh)>3.0+43.2*sec){
        loseTripFix();return;
      }
      const double a=trip.kmh<1.5f?0:trip.kmh;
      const double b=kmh<1.5f?0:kmh;
      trip.meters+=(a+b)*sec/7.2;
    }
  }
  trip.seen=trip.good=true;trip.received=now;trip.stamp=stamp;
  trip.kmh=kmh;trip.lat=lat;trip.lon=lon;
  trip.courseGood=cog>=0 && cog<=36000;
  trip.courseCdeg=trip.courseGood?(uint16_t)(cog%36000):0;
}

// TinyGPS++ can re-commit an earlier field on an empty RMC term. Check
// presence on this same checksum-approved sentence before reading values.
bool nmeaNumber(const char *s){
  if(*s<'0' || *s>'9')return false;
  bool dot=false;
  for(;*s;s++){
    if(*s=='.' && !dot && s[1])dot=true;
    else if(*s<'0' || *s>'9')return false;
  }
  return true;
}
void acceptTripRmc(char *line){
  if(strncmp(line,"$GPRMC,",7) && strncmp(line,"$GNRMC,",7))return;
  char *f[9]={line};
  int count=1;
  for(char *p=line;*p;p++){
    if(*p=='*'){*p=0;break;}
    if(*p==','){
      *p=0;
      if(count==9)break;
      f[count++]=p+1;
    }
  }
  if(count!=9 || strcmp(f[2],"A") || !nmeaNumber(f[1]) || !nmeaNumber(f[3]) ||
     !nmeaNumber(f[5]) || !nmeaNumber(f[7]) || !gps.speed.isValid() ||
     !gps.location.isValid() || !gps.time.isValid() ||
     (strcmp(f[4],"N") && strcmp(f[4],"S")) || (strcmp(f[6],"W") && strcmp(f[6],"E"))){
    loseTripFix();return;
  }
  uint32_t utc=gps.time.value();
  unsigned hh=utc/1000000,mm=(utc/10000)%100,ss=(utc/100)%100;
  if(hh>=24 || mm>=60 || ss>=60 || strspn(f[1],"0123456789")!=6){
    loseTripFix();return;
  }
  const int cog=nmeaNumber(f[8]) && gps.course.isValid()?(int)gps.course.value():-1;
  tripSample(((hh*60+mm)*60+ss)*1000+(utc%100)*10,gps.speed.kmph(),
             gps.location.lat(),gps.location.lng(),cog,millis());
}
void feedTripNmea(char c,bool checksumOk){
  static char line[100];
  static uint8_t n=0;
  if(c=='$')n=0;
  if(n<sizeof(line)-1 && c!='\r' && c!='\n')line[n++]=c;
  if(c=='\r' || c=='\n'){
    if(n && checksumOk && n<sizeof(line)-1){line[n]=0;acceptTripRmc(line);}
    n=0;
  }
}
void readGps(){
  while(GPSSerial.available()){
    char c=GPSSerial.read();gpsDataSeen=true;lastGpsByteMs=millis();
    feedTripNmea(c,gps.encode(c));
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

// Independent class evidence and pass-by, with the original raw FCW path.
void expireClasses(unsigned long now);
void rejectHalf(uint8_t i);
void receiveHalf(uint8_t i,uint8_t part,uint8_t counter,const uint8_t *data);
const unsigned long PAIR_WINDOW_MS=50;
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
      if(id>=0x50&&id<=0x77)rejectHalf(id-0x50);
      if(id>=0x20&&id<=0x47)rejectHalf(id-0x20);
      continue;
    }
    if(id>=0x50&&id<=0x77){
      radarSeen=true;lastRadarFrameMs=millis();
      receiveHalf(id-0x50,1,getMotorolaUnsigned(m.data,51,4),m.data);
    }
    else if(id>=0x20&&id<=0x47){
      radarSeen=true;lastRadarFrameMs=millis();
      receiveHalf(id-0x20,2,getMotorolaUnsigned(m.data,51,4),m.data);
    }
    else if(id==0x80){radarSeen=true;lastRadarFrameMs=millis();decodeStatus(m.data);}
  }
  expireClasses(millis());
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
const uint8_t PASSBY_MIN_SAMPLES=9;
const uint8_t PASSBY_MIN_CONSISTENT=6;
const unsigned long PASSBY_MIN_TRACK_MS=550;
const unsigned long PASSBY_MAX_GAP_MS=250;
const float PASSBY_CLEARANCE_M=5.0f;  // deliberately larger than a lane width

void discardPair(uint8_t slot){
  pairs[slot]=PassByPair();
  passByTracks[slot]=PassByTrack();
}

// Experimental presentation only. Keep UiTarget.type unmodified.
enum class VisualClass : uint8_t { Unknown, FourWheeler, LegacyTruck, PossibleWalker };
struct ClassTrack {
  float x=0,y=0,vx=0,vy=0;
  unsigned long seen=0,start=0,firstPart=0,confirmedAt=0;
  uint8_t id=255,last=255,mask=0,counter=0,count=0;
  uint8_t candidate=0;
  VisualClass confirmed=VisualClass::Unknown;
};
ClassTrack classes[40];
const uint8_t CLASS_REQUIRED=3;
const unsigned long CLASS_MIN_MS=80;
const unsigned long CLASS_GAP_MS=TARGET_TIMEOUT_MS;

void loseTrack(uint8_t i){
  if(visualHold.slot==i)visualHold=VisualHold();
  if(normalAudio.slot==i)normalAudio=NormalAudio();
  if(classes[i].id!=255 && classes[i].id==stableTargetId)stableTargetId=255;
  classes[i]=ClassTrack();
  discardPair(i);
}

// Hold margins replace the stock 0.15 m, after lane asymmetry.
float visualMargin(float x,bool oncoming){
  if(!experimentOn(EXP_ADAPT) || x>=200.0f)return oncoming?0.30f:0.50f;
  if(x<=50.0f)return TRACKED_CORRIDOR_MARGIN_M;
  if(oncoming)return 0.15f+(x-50.0f)*0.001f;
  if(x<=100.0f)return 0.15f+(x-50.0f)*(0.12f/50.0f);
  if(x<=150.0f)return 0.27f+(x-100.0f)*(0.11f/50.0f);
  return 0.38f+(x-150.0f)*(0.12f/50.0f);
}

bool withinVisualHold(const RadarTarget &t,unsigned long now){
  if(!isfinite(t.x) || !isfinite(t.y) || !isfinite(t.vx) || !isfinite(t.vy) ||
     now-t.lastMs>TARGET_TIMEOUT_MS)return false;
  const float y=t.y-laneCenterY(t.x);
  if(!isfinite(y))return false;
  const bool oncoming=y*LANE_ONCOMING_SIDE_SIGN>0;
  const float angle=oncoming?LANE_ONCOMING_ANGLE_DEG:LANE_OTHER_ANGLE_DEG;
  if(fabsf(atan2f(y,t.x)*57.29578f)>angle+LANE_TRACKED_EXTRA_ANGLE_DEG)return false;
  float width=min(CORRIDOR_BASE_HALF_WIDTH_M+t.x*CORRIDOR_GROW_PER_M,CORRIDOR_MAX_HALF_WIDTH_M);
  if(oncoming)width*=LANE_ONCOMING_WIDTH_RATIO;
  if(fabsf(y)>width+visualMargin(t.x,oncoming))return false;
  if(!experimentOn(EXP_MAIN))return true;
  // Compare fresh observations relative to the moving lane edge. observeClass
  // has already checked X/Y against the previous VX/VY and rejected jumps.
  const unsigned long exitMs=400;
  const float excess=fabsf(y)-(width+TRACKED_CORRIDOR_MARGIN_M);
  if(excess<=0){visualHold.outside=false;return true;}
  // The hard limit bounds this excess to 0.35 m. Count directional changes
  // at radar resolution, never repeated evaluations of the same sample.
  const uint8_t step=(uint8_t)(excess*64.0f+0.5f);
  if(visualHold.outside){
    if(t.lastMs==visualHold.seen)return true;
    if(step>visualHold.previousStep && visualHold.outwardSteps<2)visualHold.outwardSteps++;
    if(step<visualHold.previousStep)visualHold.outwardSteps=0;
    visualHold.previousStep=step;
    if(t.lastMs-visualHold.outsideSince<exitMs)return true;
    const float growth=excess-visualHold.initialExcess;
    if(visualHold.outwardSteps>=2 && (growth>0.015625f || (growth>0 && y*t.vy>0)))return false;
  }
  visualHold.outside=true;
  visualHold.previousStep=step;
  visualHold.outwardSteps=0;
  visualHold.initialExcess=excess;
  visualHold.outsideSince=t.lastMs;
  return true;
}

void receiveHalf(uint8_t i,uint8_t part,uint8_t counter,const uint8_t *data){
  CanSlot &s=assembly[i];
  RadarTarget &t=targets[i];
  const unsigned long now=millis();
  if(s.synced && now-s.last>TARGET_TIMEOUT_MS){s.synced=false;s.half=0;}
  if(s.trialP1!=255 && now-s.trialEnd>TARGET_TIMEOUT_MS)s.trialP1=255;
  if(s.half && now-s.since>PAIR_WINDOW_MS)rejectHalf(i);
  if(part==2 && s.rejected==counter && now-s.rejectedMs<=PAIR_WINDOW_MS)return;
  const bool first=part==1;
  const bool valid=!first || (data[0]!=255 && (data[2]&0x80));
  // A second slot claiming this ID invalidates the visual privilege immediately.
  if(first && valid && visualHold.id==data[0] && visualHold.slot!=i)visualHold=VisualHold();
  const bool change=first && (data[0]!=s.owner || !(data[1]&0x80));
  const uint8_t step=(counter-(first?s.p1:s.p2))&15;
  // Do not reject a new owner based on the previous owner's counter.
  // A late P2 might precede a counter restart. Keep it unpublished.
  const bool newOwner=change && (data[0]!=s.owner || !t.newObject || step!=0);
  if(s.synced && valid && step==0 && !newOwner){
    discardPair(i);
    return;
  }
  if(s.synced && step>8 && !newOwner && s.half &&
     ((s.counter-(first?s.p2:s.p1))&15)<=8 &&
     !(s.half==1 && (s.data[0]!=s.owner || !(s.data[1]&0x80))))return;
  if(valid && s.half==part){
    const uint8_t advance=(counter-s.counter)&15;
    if(!advance && (!first || s.data[0]==data[0])){rejectHalf(i);return;}
    if(advance>8 && !change && !(s.synced && step>0 && step<=8))return;
    rejectHalf(i);
  }
  if(first && (!valid || change)){
    // A brief invalid cycle must not re-arm the distance pulse.
    if(cityEnabled() && valid && !(data[1]&0x80))forgetCity(data[0]);
    if(t.objId==stableTargetId)stableTargetId=255;
    t=RadarTarget();
    loseTrack(i);
    if(!valid){
      s.half=0;s.owner=255;s.trialP1=255;s.rejected=counter;s.rejectedMs=now;
      return;
    }
  }
  // Do not reuse the tail of a rejected pair across the next cycle.
  if(s.half && s.trialP1!=255 && s.since==s.trialEnd && now-s.since>=s.trialSpan)
    s.half=0;
  if(!s.half){
    if(s.synced && step!=1)discardPair(i);
    else pairs[i]=PassByPair();
    s.half=part;s.counter=counter;s.since=now;
    for(int j=0;j<8;j++)s.data[j]=data[j];
    return;
  }
  const uint8_t *one=first?data:s.data;
  const uint8_t *two=first?s.data:data;
  const uint8_t p1=first?counter:s.counter,p2=first?s.counter:counter;
  const uint8_t offset=(p2-p1)&15;
  const bool boundary=one[0]!=s.owner || !(one[1]&0x80);
  const bool late=s.synced && !boundary && ((p1-s.p1)&15)>8;
  const uint8_t expected=s.synced?((s.p2-s.p1)&15):0;
  if(offset!=expected || late){
    // Acquire a different phase only from two independently spaced pairs.
    // Cross-cycle halves generally have a larger span than the gap between pairs.
    const unsigned long span=now-s.since,gap=s.since-s.trialEnd;
    const bool confirmed=s.trialP1!=255 && s.trialId==one[0] &&
        s.trialOffset==offset && p1==((s.trialP1+1)&15) &&
        gap>span && gap>s.trialSpan;
    if(!confirmed){
      s.trialP1=p1;s.trialOffset=offset;s.trialId=one[0];
      s.trialSpan=span;s.trialEnd=now;
      discardPair(i);classes[i].count=0;
      // Keep only the latest half for recovery after a single dropped message.
      s.half=part;s.counter=counter;s.since=now;
      for(int j=0;j<8;j++)s.data[j]=data[j];
      return;
    }
    loseTrack(i);
  }
  s.trialP1=255;
  s.p1=p1;s.p2=p2;
  s.owner=one[0];s.last=now;s.synced=true;
  decodePart1(0x50+i,one);decodePart2(0x20+i,two);
  t.slot=i;
  t.newObject=(one[1]&0x80)==0;
  t.lastMs=s.since;
  observePart(i,s.half,s.counter);
  t.lastMs=now;
  observePart(i,part,counter);
  s.half=0;
  // Check every published pair, including intermediate samples in a CAN burst.
  // observeClass/loseTrack already invalidated jumps in X/Y/VX/VY and new owners.
  if(visualHold.slot==i){
    const bool broken=experimentOn(EXP_MAIN) &&
        (p1!=p2 || p1!=((visualHold.counter+1)&15) || t.motion!=visualHold.motion);
    if(broken || t.objId!=visualHold.id || !t.valid || !t.measured ||
       t.exstProb<MIN_EXIST_PROB_PERCENT || t.x<MIN_TARGET_DIST_M || t.x>RADAR_MAX_DIST_M ||
       now-visualHold.seen>TARGET_TIMEOUT_MS || !withinVisualHold(t,now)){
      visualHold=VisualHold();
    }else{
      visualHold.seen=now;
      visualHold.counter=p1;
      visualHold.advanced=true;
    }
  }
}

void rejectHalf(uint8_t i){
  assembly[i].half=0;
  discardPair(i);
  classes[i].mask=classes[i].count=0;
}

void observeClass(uint8_t i,uint8_t part,uint8_t counter){
  ClassTrack &c=classes[i];
  RadarTarget &t=targets[i];
  const unsigned long now=t.lastMs;
  if(c.id!=255 && now-c.seen>CLASS_GAP_MS)loseTrack(i);
  if(part==1 && !t.valid){loseTrack(i);return;}
  if(c.last==counter){
    // A replay must not replace the first half of a pending observation.
    if(c.mask&part){c.mask=0;c.count=0;}
    return;
  }
  if(c.mask && (counter!=c.counter || now-c.firstPart>PAIR_WINDOW_MS)){
    c.mask=0;c.count=0;
  }
  if(c.mask&part){c.mask=0;c.count=0;return;}
  if(!c.mask){c.firstPart=now;c.counter=counter;}
  c.mask|=part;
  if(c.mask!=3)return;
  c.mask=0;
  if(!t.valid || !t.measured || t.exstProb<MIN_EXIST_PROB_PERCENT){
    c.count=0;c.confirmed=VisualClass::Unknown;
    return;
  }
  // Loose discontinuity gates, not motion limits or FCW thresholds.
  const float dt=(now-c.seen)*0.001f;
  if(c.id!=255 && (
     fabsf(t.x-c.x-c.vx*dt)>3.0f+10*dt || fabsf(t.y-c.y-c.vy*dt)>1.5f+5*dt ||
     fabsf(t.vx-c.vx)>10+15*dt || fabsf(t.vy-c.vy)>5+10*dt))loseTrack(i);
  if(counter!=((c.last+1)&15))c.count=0;
  c.id=t.objId;c.last=counter;c.seen=now;
  c.x=t.x;c.y=t.y;c.vx=t.vx;c.vy=t.vy;
  // Briefly retain a confirmed icon across a noisy class change, but never
  // count held evidence as a fresh pedestrian warning or extend it on misses.
  if((!experimentOn(EXP_HOLD) && c.candidate!=t.type) || now-c.confirmedAt>CLASS_GAP_MS)
    c.confirmed=VisualClass::Unknown;
  if(!t.type || (t.type!=1 && !sessionActive)){
    c.count=0;return;
  }
  if(c.candidate!=t.type){c.candidate=t.type;c.count=0;}
  if(!c.count)c.start=now;
  if(c.count<CLASS_REQUIRED)c.count++;
  if(c.count>=CLASS_REQUIRED && now-c.start>=CLASS_MIN_MS){
    c.confirmed=(VisualClass)t.type;c.confirmedAt=now;
  }
}

void expireClasses(unsigned long now){
  for(uint8_t i=0;i<40;i++){
    ClassTrack &c=classes[i];
    if(c.id!=255 && now-c.seen>CLASS_GAP_MS)loseTrack(i);
    RadarTarget &t=targets[i];
    if(assembly[i].half && now-assembly[i].since>PAIR_WINDOW_MS)rejectHalf(i);
    if(assembly[i].rejected!=255 && now-assembly[i].rejectedMs>PAIR_WINDOW_MS)
      assembly[i].rejected=255;
    const bool lost1=t.gotP1 && now-t.partMs[0]>TARGET_TIMEOUT_MS;
    const bool lost2=t.gotP2 && now-t.partMs[1]>TARGET_TIMEOUT_MS;
    if((lost1 || lost2) && t.objId==stableTargetId)stableTargetId=255;
    if(lost1 || lost2)t=RadarTarget();
  }
}

void resetPassByTracks(){
  for(uint8_t i=0;i<40;i++)discardPair(i);
}

void observePart(uint8_t slot,uint8_t part,uint8_t counter){
  RadarTarget &t=targets[slot];
  // Retain raw freshness independently of pass-by eligibility and mode.
  t.partMs[part-1]=t.lastMs;
  t.partCounter[part-1]=counter;
  observeClass(slot,part,counter);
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
  return radarPowerOn && canOk && !radarBlocked && displayHeartbeatSeen &&
    now-lastDisplayHeartbeatMs<=DISPLAY_HEARTBEAT_TIMEOUT_MS &&
    laneYawValid && now-passByYawSampleMs<=PASSBY_LINK_MS && uiSequence-yawEcho<=3 &&
    isfinite(laneYawDps) && fabsf(laneYawDps)<=1.5f &&
    isfinite(passByYawDps) && fabsf(passByYawDps)<=1.5f &&
    gpsHasFix() && gpsSpeedValid && gps.speed.isValid() && gps.location.isValid() &&
    gps.speed.age()<GPS_SPEED_TIMEOUT_MS && gps.location.age()<GPS_DATA_TIMEOUT_MS &&
    isfinite(gpsSpeedKmh) && gpsSpeedKmh>=30.0f &&
    now-lastGpsValidSpeedMs<=GPS_SPEED_TIMEOUT_MS;
}

void updatePassByTracks(){
  const unsigned long now=millis();
  if(!passByInputsOk(now)){resetPassByTracks();return;}
  for(uint8_t i=0;i<40;i++){
    PassByPair &p=pairs[i];
    PassByTrack &h=passByTracks[i];
    if((assembly[i].half && now-assembly[i].since>PAIR_WINDOW_MS) ||
       (h.active && now-h.lastMs>PASSBY_MAX_GAP_MS) ||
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

// Keep the analysis running independently of authorization. Never mask urgent TTC.
bool isConfidentPassBy(const RadarTarget &t){
  if(!experimentOn(EXP_PASS) || radarBlocked || !t.gotP1 || !t.gotP2 ||
     !isfinite(t.exstProb) ||
     t.partCounter[0]!=t.partCounter[1] || t.exstProb<MIN_EXIST_PROB_PERCENT ||
     !isfinite(t.x) || !isfinite(t.y) || !isfinite(t.vx) || !isfinite(t.vy) ||
     t.vx>=0 || t.x<=-t.vx*WARN2_TTC_SEC)return false;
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
  if(t.x<(cityEnabled()?1.0f:MIN_TARGET_DIST_M)||t.x>RADAR_MAX_DIST_M)return false;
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
  if(t.x<SECONDARY_MIN_DIST_M||t.x>MAX_CAN_X_M||t.exstProb<SECONDARY_MIN_EXIST_PROB)return false;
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
  const bool restarting=on && !radarPowerOn;
  radarPowerOn=on;
  if(!on){soundTestKey=0;driveAudio(false,false);} // release before cutting radar power
  // The CAN receiver can still see frames while power is commanded off.
  if(!on || restarting){clearRadarTargets();radarSeen=false;radarWorking=false;}
  digitalWrite(RADAR_POWER_PIN,(on==RADAR_POWER_ACTIVE_HIGH)?HIGH:LOW);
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
const uint8_t CMD_READ_CURRENT=0x60; // read-only diagnostic, not an NVS key
const uint8_t REPLY_ADC_MV=0x61;
float settingValue(uint8_t key){
  if(experimentKey(key))return preferences[key-EXP_PASS]?1.0f:0.0f;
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

bool assignSetting(uint8_t key,float value){
  if(experimentKey(key)){
    if(value!=0 && value!=1)return false;
    preferences[key-EXP_PASS]=value==1;
    return true;
  }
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
      if(value!=(float)sensitivity){visualHold=VisualHold();resetCity();}
      sensitivity=(Sensitivity)(uint8_t)value;
      return true;
    default:return false;
  }
  return true;
}
void factoryValues(){
  for(uint8_t i=0;i<9;i++)preferences[i]=(i==0 || i==4 || i==5);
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
}

const float defaults[]={0,0.5f,1.5f,1,1,1,6,3,0.4f,1.0f,0,1,0,0,0,1,1,0,0,0};
bool settingsReady=false,resetPending=false;
// SET 17 echoes the stationarity grant, negated for visual-only sessions.
// Status bit 23 identifies that scope. Neither scope nor grant is persisted.
// Integers up to 2^24 are represented exactly by the existing float payload.
uint32_t sessionNonce=1;
unsigned long stillSince=0,lastSessionEcho=0,lastStillCheck=0;
bool checkingStill=false,stationary=false,echoSeen=false;
bool experimentLink(){
  const unsigned long now=millis();
  return displayHeartbeatSeen && now-lastDisplayHeartbeatMs<=DISPLAY_HEARTBEAT_TIMEOUT_MS &&
         echoSeen && now-lastSessionEcho<350;
}
bool stoppedForSettings(){
  return stationary && experimentLink() && gpsHasFix() && gpsSpeedValid &&
         gps.speed.isValid() && gps.location.isValid() && gps.speed.age()<600 && gps.location.age()<600 &&
         gpsSpeedKmh>=0 && gpsSpeedKmh<=0.5f;
}
float sessionStatus(){
  return (float)(sessionNonce*8u+(visualOnly?0x800000u:0)+(sessionActive?1:0)+(stoppedForSettings()?2:0)+
                 ((!settingsReady || resetPending)?4:0));
}
void rotateGrant(){sessionNonce=sessionNonce%1048575u+1;}
void stopExperiments(){
  visualOnly=false;
  visualHold=VisualHold();
  rotateGrant();
  if(!sessionActive)return;
  sessionActive=false;
  resetCity();
  resetPassByTracks();
  for(auto &c:classes)c=ClassTrack();
}
bool setSession(float token){
  if(token==0){stopExperiments();return true;}
  if(sessionActive || !settingsReady || resetPending || !stoppedForSettings() ||
     fabsf(token)!=sessionStatus())return false;
  visualOnly=token<0; // negative echo requests visual experiments only
  rotateGrant();
  sessionActive=true;
  audioRecheck=true;
  resetPassByTracks();
  return true;
}
void serviceExperiments(){
  const unsigned long now=millis();
  const bool wasStill=stationary;
  if(echoSeen && now-lastSessionEcho>=350)echoSeen=false;
  if(!experimentLink() || !gpsHasFix() || !gpsSpeedValid || !gps.speed.isValid() || !gps.location.isValid() ||
     gps.speed.age()>=600 || gps.location.age()>=600 ||
     !(gpsSpeedKmh>=0 && gpsSpeedKmh<=0.5f)){
    checkingStill=stationary=false;
  }else{
    if(!checkingStill || now-lastStillCheck>600){checkingStill=true;stillSince=now;}
    stationary=now-stillSince>=2000;
  }
  lastStillCheck=now;
  // Revoke the old START token, not an already authorized moving test.
  if(wasStill!=stationary)rotateGrant();
  if(wasStill!=stationary)sendSettingReply(SESSION_KEY);
}
float checkedRead(const char *name){
  float v=laneSettingsPrefs.getFloat(name,NAN);
  if(!isfinite(v))v=laneSettingsPrefs.getFloat(name,NAN);
  return v;
}

float resetIntent(){
  if(!laneSettingsPrefs.isKey("rst"))return 0;
  return checkedRead("rst");
}

bool persistValue(uint8_t key,float value){
  char name[8];snprintf(name,sizeof(name),"s%u",(unsigned)key);
  return laneSettingsPrefs.putFloat(name,value)==sizeof(float) &&
         checkedRead(name)==value;
}

bool applySetting(uint8_t key,float value){
  if(key==SESSION_KEY)return setSession(value);
  if(!settingsReady || resetPending || key<1 || key>LAST_SETTING)return false;
  if(key>=EXP_PASS){
    if(!experimentFits(key,sensitivity) || (value!=0 && value!=1) || !stoppedForSettings())return false;
    // Never add a warning experiment to a running test without a new START.
    if(sessionActive && value==1 && settingValue(key)==0 &&
       (key==EXP_PASS || key==EXP_CITY || key==EXP_PED_WARN))return false;
    if(value!=settingValue(key)){
      rotateGrant(); // a pending START cannot authorize a different selection
      if(key==EXP_MAIN || key==EXP_ADAPT)visualHold=VisualHold();
      if(key==EXP_PASS)resetPassByTracks();
      if(key==EXP_CITY)resetCity();
      audioRecheck=true;
    }
  }
  const float before=settingValue(key);
  if(!assignSetting(key,value))return false;
  char name[8];snprintf(name,sizeof(name),"s%u",(unsigned)key);
  if(laneSettingsPrefs.isKey(name)){
    const float stored=checkedRead(name);
    if(stored==value)return true;
  }else if(value==defaults[key])return true;
  if(persistValue(key,value))return true;
  // A failed verification cannot undo a flash write. Reconcile this key
  // independently, keeping the last valid live value if still unreadable.
  const float actual=checkedRead(name);
  assignSetting(key,before);
  if(isfinite(actual))assignSetting(key,actual);
  return actual==value;
}

void readStoredSettings();
void resetLaneSettings(){
  if(soundTestKey){soundTestKey=0;driveAudio(false,false);}
  stopExperiments();
  checkingStill=stationary=false;
  stillSince=lastStillCheck=0;
  if(!settingsReady)return;
  const float intent=resetIntent();
  resetPending=intent!=0;
  if(resetPending && intent!=1)return; // unknown marker, never guess on boot
  const bool lowerUrgentFirst=WARN2_TTC_SEC>=defaults[6];
  for(uint8_t n=1;n<=LAST_SETTING;n++){
    if(n==SESSION_KEY)continue;
    const uint8_t k=lowerUrgentFirst && (n==6 || n==7)?13-n:n;
    char name[8];snprintf(name,sizeof(name),"s%u",(unsigned)k);
    if(!laneSettingsPrefs.isKey(name))continue; // absent already means factory
    if(checkedRead(name)==defaults[k])continue;
    if(!resetPending){
      const bool written=laneSettingsPrefs.putFloat("rst",1)==sizeof(float);
      const float marker=checkedRead("rst");
      resetPending=marker!=0;
      if(!written || marker!=1)return;
    }
    if(!persistValue(k,defaults[k])){
      readStoredSettings();
      return;
    }
  }
  // Verify all stored keys before clearing the durable intent.
  readStoredSettings();
  for(uint8_t k=1;k<=LAST_SETTING;k++){
    if(k==SESSION_KEY)continue;
    char name[8];snprintf(name,sizeof(name),"s%u",(unsigned)k);
    if(laneSettingsPrefs.isKey(name) && checkedRead(name)!=defaults[k])return;
  }
  if(resetPending && laneSettingsPrefs.putFloat("rst",0)==sizeof(float) &&
     checkedRead("rst")==0)resetPending=false;
}

void loadLaneSettings(){
  stopExperiments();
  settingsReady=laneSettingsPrefs.begin("lane-v12",false);
  if(!settingsReady)return;
  readStoredSettings();
  const float intent=resetIntent();
  resetPending=intent!=0;
  if(intent==1)resetLaneSettings();
}
void sendFloatReply(uint8_t key,float value){
  if(!isfinite(value))return;
  uint8_t packet[9]={0xD4,0x4D,key};
  memcpy(packet+3,&value,4);
  const uint16_t crc=laneYawCrc16(packet+2,5);
  packet[7]=(uint8_t)crc;packet[8]=(uint8_t)(crc>>8);
  DisplaySerial.write(packet,sizeof(packet));
}
void sendSettingReply(uint8_t key){
  if(key<1 || key>LAST_SETTING)return;
  sendFloatReply(key,key==SESSION_KEY?sessionStatus():settingValue(key));
}
void readStoredSettings(){
  factoryValues();
  for(uint8_t key=1;key<=LAST_SETTING;key++){
    if(key==SESSION_KEY)continue;
    char name[8];snprintf(name,sizeof(name),"s%u",(unsigned)key);
    if(laneSettingsPrefs.isKey(name)){
      float value=checkedRead(name);
      if(key>=EXP_PASS){assignSetting(key,value);continue;}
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

// Only a user SET goes through this path. Boot, GET and RESET never audition.
void soundSettingChanged(uint8_t key,bool enabled){
  if(!enabled){
    if(key==soundTestKey || key==activeSoundKey){
      soundTestKey=0;
      driveAudio(false,false);
    }
    if(key==4)cityPulse=false;
  }else if(!soundTestKey && !activeSoundKey && stoppedForSettings()){
    soundTestStart=millis();
    soundTestKey=key;
  }
  // Evaluate hazards before the first diagnostic LOW, even between UiFrames.
  audioRecheck=true;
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
      else if(cmd==CMD_READ_CURRENT){
        state=0;
        // The filter becomes NaN on ADC failure; heaterCurrentA retains the old value.
        const bool fresh=now-lastHeaterSampleMs<3*HEATER_SAMPLE_INTERVAL_MS;
        sendFloatReply(cmd,fresh && isfinite(heaterCurrentFilteredA)?heaterCurrentFilteredA:-1.0f);
        sendFloatReply(REPLY_ADC_MV,fresh && isfinite(diagnosticAdcMv)?diagnosticAdcMv:-1.0f);
      }
      else if(cmd==CMD_SETTINGS_GET || cmd==CMD_SETTINGS_RESET){
        state=0;
        // RESET always disarms and restores preferences. No GPS grant needed.
        if(cmd==CMD_SETTINGS_RESET)resetLaneSettings();
        for(uint8_t k=1;k<=LAST_SETTING;k++)sendSettingReply(k);
      }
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
        const bool freshEcho=laneYawCrc16(yawBuf,15)==received && uiSequence-echo<=3;
        // A valid transport echo is also available with an invalid gyro.
        if(freshEcho){lastSessionEcho=now;echoSeen=true;}
        if(freshEcho && yawBuf[1]==1 && yawBuf[14]<=50 &&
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
          const uint8_t key=settingBuf[0];
          const bool sound=key==4 || key==5;
          const float before=sound?settingValue(key):0;
          if(applySetting(key,value) && sound && before!=value)
            soundSettingChanged(key,value==1);
          sendSettingReply(key); // authoritative even on rejection
          if(experimentKey(key))sendSettingReply(SESSION_KEY);
        }
        state=0;
      }
    }
  }
}

// Opt-in LOW only. No inference of physical near range from the DBC.
const float PROXIMITY_DISTANCE_M=3.0f;
const float PROXIMITY_REPEAT_STEP_M=0.5f;
const float PROXIMITY_REARM_DISTANCE_M=4.0f;
const unsigned long PROXIMITY_PULSE_MS=300;
const unsigned long CITY_CONFIRM_MS=80;
const unsigned long CITY_TREND_MS=400;

struct CityTrace {
  unsigned long seen=0,window=0,candidateSince=0;
  float x=0,y=0,vx=0,vy=0,anchor=0,notified=0,seconds=-1;
  uint8_t counter=255,hits=0,action=0;
  bool closing=false,opening=false;
  float proximityX=0;
};
// Indexed by radar ID, never by display position.
CityTrace cityTracks[255];
uint8_t pulseOwner=255;
unsigned long pulseStart=0;
void forgetCity(uint8_t id){
  if(id==255)return;
  cityTracks[id]=CityTrace();
  if(pulseOwner==id){
    if(cityPulse)audioRecheck=radarPowerOn;
    pulseOwner=255;cityPulse=false;pulseStart=0;
  }
}

void sampleCity(const RadarTarget &m,CityTrace &c,unsigned long now,bool primary){
  const uint8_t counter=m.partCounter[0];
  if(c.counter!=255 && now-c.seen>TARGET_TIMEOUT_MS)forgetCity(m.objId);
  if(c.counter==counter && c.seen==m.lastMs)return;
  const float dt=(m.lastMs-c.seen)*0.001f;
  if(c.counter!=255 && (fabsf(m.x-c.x-c.vx*dt)>3+10*dt ||
     fabsf(m.y-c.y-c.vy*dt)>1.5f+5*dt || fabsf(m.vx-c.vx)>10+15*dt ||
     fabsf(m.vy-c.vy)>5+10*dt))forgetCity(m.objId);
  if(c.counter==255 || counter!=((c.counter+1)&15)){
    c.hits=0;c.action=0;c.anchor=m.x;c.window=m.lastMs;c.closing=false;
  }
  c.counter=counter;c.seen=m.lastMs;c.x=m.x;c.y=m.y;c.vx=m.vx;c.vy=m.vy;
  const unsigned long elapsed=m.lastMs-c.window;
  const float reduction=c.anchor-m.x;
  // A net change over several cycles, not monotonic frame-to-frame TTC.
  if(elapsed>=CITY_CONFIRM_MS)c.closing=reduction>=0.03125f;
  if(elapsed>=CITY_TREND_MS){c.window=m.lastMs;c.anchor=m.x;}
  c.seconds=-1;
  if(c.closing && m.vx<0 && fabsf(m.vy)<=1.5f)
    c.seconds=m.x/(-m.vx);

  if(!primary){c.hits=0;c.action=0;return;}
  const float limit=c.notified>0?c.notified-PROXIMITY_REPEAT_STEP_M:PROXIMITY_DISTANCE_M;
  const uint8_t action=m.x<=limit?1:(c.notified>0 && m.x>=PROXIMITY_REARM_DISTANCE_M?2:0);
  if(!action || action!=c.action){
    c.hits=0;c.action=action;c.candidateSince=m.lastMs;
    c.proximityX=m.x;c.opening=false;
  }
  if(!action)return;
  // Proximity only. A new ID already inside the zone can be moving away.
  // Keep the last notification intact until a fresh approach or rearm.
  if(action==1){
    if(!c.opening){
      if(m.x<c.proximityX)c.proximityX=m.x;
      if(m.vx>0 || m.x-c.proximityX>=0.03125f)c.opening=true;
    }
    if(c.opening){
      c.hits=0;
      if(m.x>c.proximityX)c.proximityX=m.x;
      if(m.vx>0 || c.proximityX-m.x<0.03125f)return;
      c.opening=false;c.proximityX=m.x;c.candidateSince=m.lastMs;
    }
  }
  if(c.hits<3)c.hits++;
  if(c.hits<3 || m.lastMs-c.candidateSince<CITY_CONFIRM_MS)return;
  c.hits=0;c.action=0;
  if(action==2){c.notified=0;return;}
  c.notified=m.x; // consume once, including while muted or overridden
  if(!cityPulse && warning1Enabled && (pulseOwner!=m.objId || now-pulseStart>=PROXIMITY_PULSE_MS+100)){
    cityPulse=true;pulseStart=now;pulseOwner=m.objId;
  }
}

void cityRisk(const RadarTarget &m,bool primary,bool &w1,bool &w2){
  const unsigned long now=millis();
  if(m.objId==255 || !m.valid || !m.measured || !m.gotP1 || !m.gotP2 ||
     m.exstProb<MIN_EXIST_PROB_PERCENT || now-m.partMs[0]>TARGET_TIMEOUT_MS ||
     now-m.partMs[1]>TARGET_TIMEOUT_MS)return;
  float seconds;
  if(calcTtc(m,seconds)){
    if(seconds<WARN2_TTC_SEC)w2=true;
    else if(seconds<WARN1_TTC_SEC)w1=true;
  }
  if(radarBlocked || m.partCounter[0]!=m.partCounter[1])return;
  CityTrace &c=cityTracks[m.objId];
  sampleCity(m,c,now,primary);
  if(c.seconds>0){
    if(c.seconds<WARN2_TTC_SEC)w2=true;
    else if(c.seconds<WARN1_TTC_SEC)w1=true;
  }
}

bool cityAudio(bool eligible,const RadarTarget &m,bool &w1,bool &w2,uint8_t &mainRisk){
  const unsigned long now=millis();
  if(!eligible || !radarSeen || radarBlocked || pulseOwner!=m.objId ||
     now-pulseStart>=PROXIMITY_PULSE_MS)cityPulse=false;
  if(eligible && radarSeen)cityRisk(m,true,w1,w2);
  // Keep the displayed ID, risk and TTC attached to the selected object.
  mainRisk=w2?RISK_RED:(w1?RISK_YELLOW:RISK_GREEN);
  if(radarPowerOn && radarSeen){
    for(const auto &other:targets){
      if(other.objId==m.objId || !isFrontTarget(other) || !inWarningSector(other))continue;
      cityRisk(other,false,w1,w2);
    }
  }
  if(w2 && warning2Enabled)w1=false;
  if(w1 || w2 || !warning1Enabled || !displayHeartbeatSeen ||
     now-lastDisplayHeartbeatMs>DISPLAY_HEARTBEAT_TIMEOUT_MS)cityPulse=false;
  return cityPulse;
}

void driveAudio(bool w1,bool w2){
  if(!radarPowerOn)w1=w2=false;
  if(w1 || w2)soundTestKey=0;
  activeSoundKey=w2 && warning2Enabled?5:w1 && warning1Enabled?4:0;
  const uint8_t key=activeSoundKey?activeSoundKey:soundTestKey;
  const int idle=AUDIO_ACTIVE_HIGH?LOW:HIGH,play=AUDIO_ACTIVE_HIGH?HIGH:LOW;
  // Release the other KEY first, including on WARN2 -> WARN1 transitions.
  if(key!=4)digitalWrite(AUDIO_WARN1_PIN,idle);
  if(key!=5)digitalWrite(AUDIO_WARN2_PIN,idle);
  if(key==4)digitalWrite(AUDIO_WARN1_PIN,play);
  if(key==5)digitalWrite(AUDIO_WARN2_PIN,play);
}

void serviceSoundTest(){
  const unsigned long testMs=300;
  if(soundTestKey && (millis()-soundTestStart>=testMs || !stoppedForSettings())){
    soundTestKey=0;
    driveAudio(false,false); // any real request already cancelled the test
  }
}

void resetCity(){
  normalAudio=NormalAudio();
  if(cityPulse)driveAudio(false,false);
  for(auto &c:cityTracks)c=CityTrace();
  cityPulse=false;pulseStart=0;pulseOwner=255;
  audioRecheck=radarPowerOn;
}

// Experimental icon hints in the valid byte, bit 0 still denotes a valid target.
// No class can change risk, longitudinal selection, TTC or authorize suppression.
uint8_t experimentType(const RadarTarget &t,bool requireHold){
  if(!sessionActive || radarBlocked || t.slot>=40 || !t.gotP1 || !t.gotP2 ||
     !t.valid || !t.measured || t.exstProb<MIN_EXIST_PROB_PERCENT ||
     t.partCounter[0]!=t.partCounter[1])return 0;
  const unsigned long now=millis();
  const ClassTrack &c=classes[t.slot];
  if(c.id!=t.objId || c.last!=t.partCounter[0] || c.seen!=t.lastMs ||
     now-t.partMs[0]>TARGET_TIMEOUT_MS || now-t.partMs[1]>TARGET_TIMEOUT_MS)return 0;
  return requireHold?(uint8_t)c.confirmed:t.type;
}
uint8_t uiValidity(const RadarTarget &t){
  if(!sessionActive)return 1;
  const uint8_t type=experimentType(t,experimentOn(EXP_HOLD));
  if(type==2 && experimentOn(EXP_TRUCK))return 3;
  if(type==3 && experimentOn(EXP_PED_ICON))return 5;
  return 1;
}
bool pedestrianRequest(){
  if(sensitivity!=SENS_HIGH || !experimentOn(EXP_PED_WARN) || !warning1Enabled ||
     !radarPowerOn || !radarSeen || radarBlocked)return false;
  for(const auto &t:targets){
    if(t.type==3 && experimentType(t,true)==3 && classes[t.slot].count>=CLASS_REQUIRED &&
       isFrontTarget(t) && inWarningSector(t))return true;
  }
  return false;
}

void normalWarnings(const RadarTarget &m,bool tv,float ttc,bool &w1,bool &w2){
  const unsigned long now=millis();
  const unsigned long a=now-m.partMs[0], b=now-m.partMs[1];
  const bool freshPair=canOk && radarSeen && !radarBlocked && m.valid && m.measured &&
      m.gotP1 && m.gotP2 && m.exstProb>=MIN_EXIST_PROB_PERCENT && isfinite(m.vx) &&
      a<=TARGET_TIMEOUT_MS && b<=TARGET_TIMEOUT_MS && (a>b?a-b:b-a)<=PAIR_WINDOW_MS;
  const bool freshGps=gpsHasFix() && gpsSpeedValid && isfinite(gpsSpeedKmh) && gpsSpeedKmh>=0 &&
      gps.speed.isValid() && gps.speed.age()<GPS_SPEED_TIMEOUT_MS &&
      gps.location.isValid() && gps.location.age()<GPS_DATA_TIMEOUT_MS &&
      now-lastGpsValidSpeedMs<=GPS_SPEED_TIMEOUT_MS;
  if(!freshPair || !freshGps || !tv){
    normalAudio=NormalAudio();
    // Measured VX works on the first complete pair, even below the GPS
    // speed gate. Never infer separation from missing samples or TTC=-1.
    if(freshPair && freshGps && -m.vx<=TTC_MIN_CLOSING_SPEED_MS)return;
    // Unknown inputs or real closing outside the TTC speed range.
    // Preserve a more urgent TTC request if the cached GPS still allows it.
    w2=w2 || m.x<WARN2_DIST_M;
    w1=!w2 && (w1 || m.x<WARN1_DIST_M);
    return;
  }
  // Exit-only margin for the same live track. Never delay escalation.
  const float releaseSec=0.2f;
  if(normalAudio.slot==m.slot && normalAudio.id==m.objId &&
     now-normalAudio.seen<=TARGET_TIMEOUT_MS){
    if(normalAudio.warn2 && warning2Enabled &&
       ttc<WARN2_TTC_SEC+releaseSec && ttc<WARN1_TTC_SEC)w2=true;
    w1=!w2 && (w1 || (normalAudio.warn1 && ttc<WARN1_TTC_SEC+releaseSec));
  }
  normalAudio={m.slot,m.objId,w1 && warning1Enabled,w2 && warning2Enabled,m.lastMs};
}

uint8_t updateWarnings(bool hasMain,const RadarTarget &m){
  bool w1=false,w2=false,pulse=false;
  const bool eligible=hasMain && radarPowerOn && inWarningSector(m);
  if(!eligible || sensitivity!=SENS_NORMAL)normalAudio=NormalAudio();
  if(eligible){
    float ttc;bool tv=calcTtc(m,ttc);
    if(tv){w2=ttc<WARN2_TTC_SEC;w1=!w2&&ttc<WARN1_TTC_SEC;}
    if(sensitivity==SENS_NORMAL)normalWarnings(m,tv,ttc,w1,w2);
    else if(!tv && !cityEnabled())
    {w2=m.x<WARN2_DIST_M;w1=!w2&&m.x<WARN1_DIST_M;}
  }
  uint8_t mainRisk=w2?RISK_RED:(w1?RISK_YELLOW:RISK_GREEN);
  if(cityEnabled())pulse=cityAudio(eligible,m,w1,w2,mainRisk);
  else cityPulse=false;
  if(!w1 && !w2 && pedestrianRequest())w1=true;
  driveAudio(w1 || pulse,w2);
  return mainRisk;
}

void expireCityPulse(){
  // A hazard cancels cityPulse before driveAudio(), so its outputs cannot
  // be cleared by an old pulse deadline.
  if(cityPulse && millis()-pulseStart>=PROXIMITY_PULSE_MS){
    cityPulse=false;driveAudio(false,false);
  }
}

// GPS-based visual estimate, separate from the experimental radar trend.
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
  if(cityEnabled() && !tv && t.objId!=255){
    const CityTrace &c=cityTracks[t.objId];
    if(c.seen==t.lastMs && c.seconds>0)ttc=c.seconds;
    else cityTtc(t,ttc);
    risk=ttc>0?riskFor(t,true,ttc):RISK_GREEN;
    return warning>risk?warning:risk;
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

// Only a stock winner can arm the extension. Never modify FCW selection state.
bool selectVisualMain(bool fcw,RadarTarget &mainT){
  const unsigned long now=millis();
  if(!(experimentOn(EXP_MAIN) || experimentOn(EXP_ADAPT)) ||
     !radarPowerOn || !radarSeen || !canOk || radarBlocked ||
     (laneDynamicEnabled && (!gpsHasFix() || !gpsSpeedValid || !isfinite(gpsSpeedKmh) || gpsSpeedKmh<0 ||
     !gps.speed.isValid() || !gps.location.isValid() || gps.speed.age()>=GPS_SPEED_TIMEOUT_MS ||
     gps.location.age()>=GPS_DATA_TIMEOUT_MS || now-lastGpsValidSpeedMs>GPS_SPEED_TIMEOUT_MS ||
     (gpsSpeedKmh>=LANE_MIN_SPEED_KMH && (!laneYawValid || !isfinite(laneYawDps) ||
      now-laneYawRxMs>LANE_YAW_TIMEOUT_MS || now-passByYawSampleMs>LANE_YAW_TIMEOUT_MS))))){
    visualHold=VisualHold();
    return fcw;
  }
  if(fcw){
    const bool continuous=visualHold.slot==mainT.slot && visualHold.id==mainT.objId && visualHold.advanced;
    visualHold=VisualHold();
    if(!experimentOn(EXP_MAIN) || mainT.partCounter[0]==mainT.partCounter[1]){
      visualHold.advanced=continuous;
      visualHold.slot=mainT.slot;
      visualHold.id=mainT.objId;
      visualHold.seen=mainT.lastMs;
      visualHold.counter=mainT.partCounter[0];
      visualHold.motion=mainT.motion;
    }
    return true;
  }
  if(visualHold.slot>=40)return false;
  const RadarTarget &t=targets[visualHold.slot];
  if((experimentOn(EXP_MAIN) && !visualHold.advanced) ||
     t.slot!=visualHold.slot || t.objId!=visualHold.id || t.lastMs!=visualHold.seen ||
     !t.gotP1 || !t.gotP2 || !t.valid || !t.measured || t.exstProb<MIN_EXIST_PROB_PERCENT ||
     now-t.partMs[0]>TARGET_TIMEOUT_MS || now-t.partMs[1]>TARGET_TIMEOUT_MS ||
     isConfidentPassBy(t) || !withinVisualHold(t,now)){
    visualHold=VisualHold();
    return false;
  }
  mainT=t;
  return true;
}

void sendUiFrame(){
  static unsigned long last=0;
  const bool due=millis()-last>=33;
  if(!due && !audioRecheck)return;
  audioRecheck=false;
  if(due)last=millis();

  RadarTarget mainT;const bool fcw=radarPowerOn&&radarSeen&&getBestFrontTarget(mainT);
  // A mode/session change must not leave the previous GPIO levels latched
  // until the next display frame. Do not send an extra UART packet.
  const uint8_t warning=updateWarnings(fcw,mainT);
  if(!due)return;
  const bool hasMain=selectVisualMain(fcw,mainT);
  RadarTarget sec[MAX_SECONDARY_TARGETS];uint8_t n=collectSecondary(hasMain?&mainT:nullptr,sec);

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
    f.mainTarget={uiValidity(mainT),mainT.objId,mainT.type,risk,mainT.x,mainT.y,mainT.vx,ttc};
  }
  for(uint8_t i=0;i<n;i++) f.secondary[i]={uiValidity(sec[i]),sec[i].objId,sec[i].type,0,sec[i].x,sec[i].y,sec[i].vx,-1.0f};

  f.crc=crc16((uint8_t*)&f,sizeof(f)-2);
  DisplaySerial.write((uint8_t*)&f,sizeof(f));
}


uint8_t driveFlags(unsigned long now){
  uint8_t flags=sessionActive?4:0;
  if(trip.good && now-trip.received>TRIP_GAP_MS)loseTripFix();
  if(trip.good && gpsHasFix() && gpsSpeedValid &&
     gps.speed.age()<GPS_SPEED_TIMEOUT_MS && gps.location.age()<GPS_DATA_TIMEOUT_MS &&
     fabsf(trip.kmh-gpsSpeedKmh)<0.001f){
    flags|=1;
    if(trip.courseGood && trip.kmh>=5.0f)flags|=2;
  }
  return flags;
}
void sendDriveInfo(){
  static uint32_t previous=0;
  static unsigned long last=0;
  static uint8_t lastFlags=255;
  if(previous==uiSequence)return;
  previous=uiSequence;
  const unsigned long now=millis();
  uint8_t flags=driveFlags(now);
  if(now-last<200 && flags==lastFlags)return;
  DriveInfo f={};
  f.magic=DRIVE_MAGIC;f.version=1;f.flags=flags;f.sequence=uiSequence;
  f.tripDm=(uint32_t)fmin(4294967295.0,trip.meters*10.0);
  f.courseCdeg=trip.courseCdeg;
  f.crc=crc16((uint8_t*)&f,sizeof(f)-2);
  DisplaySerial.write((uint8_t*)&f,sizeof(f));
  last=now;lastFlags=flags;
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
  sessionNonce=esp_random()%1048575u+1;
  loadLaneSettings();
  pinMode(HEATER_CURRENT_ADC_PIN,INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(HEATER_CURRENT_ADC_PIN,ADC_11db);
  pinMode(STATUS_LED_PIN,OUTPUT);digitalWrite(STATUS_LED_PIN,LOW);
  pinMode(RADAR_POWER_PIN,OUTPUT);pinMode(AUDIO_WARN1_PIN,OUTPUT);pinMode(AUDIO_WARN2_PIN,OUTPUT);
  driveAudio(false,false);
  setRadarPower(true);

  GPSSerial.begin(GPS_BAUD,SERIAL_8N1,GPS_RX_PIN,GPS_TX_PIN);
  configureGps5Hz();
  DisplaySerial.begin(DISPLAY_BAUD,SERIAL_8N1,DISP_RX_PIN,DISP_TX_PIN);
  canOk=initCan();
}

void loop(){
  readGps();
  serviceExperiments();
  processDisplayCommands();
  sendVehicleInputs();
  readCan();
  updateHeaterCurrent();
  updatePassByTracks();
  sendUiFrame();
  sendDriveInfo();
  expireCityPulse();
  serviceSoundTest();
  updateStatusLed();
}
