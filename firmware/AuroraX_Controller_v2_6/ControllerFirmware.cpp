/*
  AURORA X - CONTROLLER ESP32-S3 v2.6
  Four displays, MPU-9250/6500, two joysticks, CI1302 and Wi-Fi UDP.
  Sends drive and five-servo arm commands to the rover and receives motor/encoder/arm feedback.

  Board: ESP32S3 Dev Module
  Arduino-ESP32 core: 3.x
*/
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Preferences.h>
#include <Adafruit_GFX.h>
#include <Adafruit_GC9A01A.h>
#include <Adafruit_ST7789.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include "ControllerDisplays.h"
#include "RoundRoverHud.h"
#include "RadioV4.h"
#include "JoystickCalibration.h"

// Aurora X integrated controller core.
// ESP32-S3 controller -> Wi-Fi UDP -> ESP32-S3 rover + 5-servo arm.

namespace ax {
constexpr float PI_F = 3.14159265358979323846f;
constexpr float D2R = PI_F / 180.0f;
constexpr float R2D = 180.0f / PI_F;

// Drive behavior preserved from the validated car report.
constexpr float DEAD_DEG = 8.0f;
constexpr float FULL_DEG = 35.0f;
constexpr float CARDINAL_SNAP = 0.28f;
constexpr float CARDINAL_BOUNDARY_DEG = 21.2505f;
constexpr float MAX_SAFE_TILT = 65.0f;
constexpr float STOP_PIXELS = 18.0f;
constexpr float MAX_DOT_PIXELS = 69.0f;
constexpr float COMMAND_RISE_PER_SEC = 1.80f;  // 180 %/s
constexpr float COMMAND_FALL_PER_SEC = 2.60f;  // 260 %/s

// Current MPU physical convention: roll -> steering, pitch -> throttle.
constexpr float PITCH_FORWARD_SIGN = 1.0f;
constexpr float ROLL_RIGHT_SIGN = 1.0f;

constexpr float JOY_DEAD = 0.10f;
// Ordering: J1 X, J1 Y, J2 X, J2 Y.
constexpr int JOY_SIGN[4] = {1, 1, 1, 1};
// Physical joystick axes in order: J1 X/Y, then J2 X/Y.
constexpr int JOINT_FOR_AXIS[4] = {1, 2, 0, 4};
// Protocol v4 sends Base, Gripper rotation, Shoulder, Elbow in that order.
constexpr int PHYSICAL_AXIS_FOR_V4[4] = {2, 3, 0, 1};
constexpr float JOINT_MIN[5] = {0, 0, 0, 0, 0};
constexpr float JOINT_MAX[5] = {180, 180, 180, 110, 180};
constexpr float JOINT_HOME[5] = {90, 90, 90, 0, 90};
// Logical angular rates at full joystick deflection.
constexpr float JOINT_RATE[5] = {60, 45, 60, 120, 90};

inline float limit(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}
inline int ilimit(int v, int lo, int hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}
inline float wrap180(float a) {
  while (a > 180) a -= 360;
  while (a < -180) a += 360;
  return a;
}
inline float smoothStep01(float x) {
  x = limit(x, 0.0f, 1.0f);
  return x * x * (3.0f - 2.0f * x);
}
inline float stepToward(float x, float target, float step) {
  return x + limit(target - x, -step, step);
}
inline float rampPositive(float current, float target, float dt) {
  current = limit(current, 0.0f, 1.0f);
  target = limit(target, 0.0f, 1.0f);
  float rate = target > current ? COMMAND_RISE_PER_SEC : COMMAND_FALL_PER_SEC;
  return stepToward(current, target, rate * dt);
}

struct Vec3 {
  float x, y, z;
  Vec3 operator+(Vec3 v) const { return {x+v.x, y+v.y, z+v.z}; }
  Vec3 operator-(Vec3 v) const { return {x-v.x, y-v.y, z-v.z}; }
  Vec3 operator*(float v) const { return {x*v, y*v, z*v}; }
};
inline float norm(Vec3 v) { return std::sqrt(v.x*v.x+v.y*v.y+v.z*v.z); }
inline Vec3 unit(Vec3 v) {
  float n = norm(v);
  return n > 0.00001f ? v*(1.0f/n) : Vec3{0,0,1};
}
inline Vec3 cross(Vec3 a, Vec3 b) {
  return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}
inline Vec3 yawRotate(Vec3 v, float a) {
  float c = std::cos(a), s = std::sin(a);
  return {c*v.x-s*v.y, s*v.x+c*v.y, v.z};
}

// Tracks gravity using accelerometer + gyro. No magnetometer / no absolute yaw.
struct TiltFilter {
  Vec3 gravity{0,0,1}, bias{0,0,0};
  float neutralX=0, neutralY=0, x=0, y=0;
  void reset(Vec3 acc) { gravity=unit(acc); x=0; y=0; }
  void setNeutral(Vec3 acc) {
    reset(acc);
    neutralX = std::atan2(gravity.y, gravity.z)*R2D;
    neutralY = std::atan2(-gravity.x,
                        std::sqrt(gravity.y*gravity.y+gravity.z*gravity.z))*R2D;
  }
  void update(Vec3 acc, Vec3 gyroDps, float dt) {
    Vec3 omega=(gyroDps-bias)*D2R;
    Vec3 predicted=unit(gravity+cross(gravity,omega)*dt);
    float acceleration=norm(acc);
    float accelTrust=1.0f-smoothStep01((std::fabs(acceleration-1.0f)-0.03f)/0.15f);
    float gain=accelTrust*(1.0f-std::exp(-dt/0.45f));
    gravity=unit(predicted*(1-gain)+unit(acc)*gain);
    float rx=wrap180(std::atan2(gravity.y,gravity.z)*R2D-neutralX);
    float ry=std::atan2(-gravity.x,
                  std::sqrt(gravity.y*gravity.y+gravity.z*gravity.z))*R2D-neutralY;
    float smooth=1.0f-std::exp(-dt/0.035f);
    x += smooth*wrap180(rx-x);   // roll-like X angle
    y += smooth*(ry-y);          // pitch-like Y angle
  }
};

enum Zone : uint8_t {
  AX_ZONE_STOP, AX_ZONE_FORWARD, AX_ZONE_BACKWARD, AX_ZONE_RIGHT, AX_ZONE_LEFT,
  AX_ZONE_FR, AX_ZONE_FL, AX_ZONE_BR, AX_ZONE_BL
};
inline const char* zoneName(Zone z) {
  const char* names[] = {"S", "F", "B", "R", "L", "FR", "FL", "BR", "BL"};
  return names[static_cast<unsigned>(z)];
}

struct Drive {
  float forward=0, steering=0, speed=0, dotX=0, dotY=0;
  Zone zone=AX_ZONE_STOP;
  bool overTilt=false;
};

// Old validated Aurora car logic, adapted to current MPU front-end.
inline Drive driveFromTilt(float rollX, float pitchY) {
  Drive d;
  float r = rollX * ROLL_RIGHT_SIGN;
  float f = pitchY * PITCH_FORWARD_SIGN;
  float m = std::sqrt(f*f + r*r);
  if (!std::isfinite(m)) { d.overTilt=true; return d; }
  if (m < 0.00001f) return d;

  float s = smoothStep01((m-DEAD_DEG)/(FULL_DEG-DEAD_DEG));
  float radius = (m<=DEAD_DEG) ? STOP_PIXELS*m/DEAD_DEG
                 : STOP_PIXELS+s*(MAX_DOT_PIXELS-STOP_PIXELS);
  d.dotX = r/m*radius;
  d.dotY = -f/m*radius;
  d.overTilt = m>MAX_SAFE_TILT;
  if (d.overTilt || m<=DEAD_DEG) return d;
  d.speed = s;

  float absR=std::fabs(r), absF=std::fabs(f);
  float total=absR+absF;
  if(total<0.0001f) return d;
  float sideRatio=absR/total;
  float sideShare=0;
  if(sideRatio<=CARDINAL_SNAP) sideShare=0;
  else if(sideRatio>=1.0f-CARDINAL_SNAP) sideShare=1;
  else sideShare=smoothStep01((sideRatio-CARDINAL_SNAP)/(1.0f-2.0f*CARDINAL_SNAP));
  float straightShare=1.0f-sideShare;

  d.forward = (f>=0?1.0f:-1.0f)*s*straightShare;
  d.steering = (r>=0?1.0f:-1.0f)*s*sideShare;

  if(sideShare<=0.0001f) d.zone=f>=0?AX_ZONE_FORWARD:AX_ZONE_BACKWARD;
  else if(straightShare<=0.0001f) d.zone=r>=0?AX_ZONE_RIGHT:AX_ZONE_LEFT;
  else d.zone=f>=0?(r>=0?AX_ZONE_FR:AX_ZONE_FL):(r>=0?AX_ZONE_BR:AX_ZONE_BL);
  return d;
}

inline float joystickCommand(float raw, float center, float low, float high) {
  float denom=(raw>=center)?high-center:center-low;
  if (denom<MinimumAxisTravel) return 0;
  float n=limit((raw-center)/denom,-1,1);
  if (std::fabs(n)<=JOY_DEAD) return 0;
  float a=(std::fabs(n)-JOY_DEAD)/(1-JOY_DEAD);
  a=0.35f*a+0.65f*a*a;
  return n>=0?a:-a;
}

struct Arm {
  float angle[5]={90,90,90,0,90};
  float velocity[5]={0,0,0,0,0};
  float clampTarget=0;
  void home() {
    for (int i=0;i<5;i++) { angle[i]=JOINT_HOME[i]; velocity[i]=0; }
    clampTarget=0;
  }
  void update(const float command[4], bool closeEdge, bool openEdge,
              bool closeHeld, bool openHeld, float dt) {
    if (!(closeHeld && openHeld)) {
      if (closeEdge && !openHeld) clampTarget=110;
      if (openEdge && !closeHeld) clampTarget=0;
    }
    for (int a=0;a<4;a++) {
      int j=JOINT_FOR_AXIS[a];
      float before=angle[j];
      angle[j]=limit(before+command[a]*JOY_SIGN[a]*JOINT_RATE[j]*dt,
                     JOINT_MIN[j],JOINT_MAX[j]);
      velocity[j]=dt>0?(angle[j]-before)/dt:0;
    }
    float before=angle[3];
    angle[3]=stepToward(angle[3],clampTarget,JOINT_RATE[3]*dt);
    angle[3]=limit(angle[3],0,110);
    velocity[3]=dt>0?(angle[3]-before)/dt:0;
  }
};

struct Pose { Vec3 base, shoulder, elbow, wrist, jawL0, jawL1, jawR0, jawR1; };
inline Pose armPose(const Arm& arm) {
  float yaw=(arm.angle[0]-90)*D2R;
  float s=arm.angle[1]*D2R;
  float e=(arm.angle[2]-90)*D2R;
  float roll=(arm.angle[4]-90)*D2R;
  Vec3 root{0,0,0.23f};
  Vec3 elbow=root+Vec3{std::cos(s),0,std::sin(s)};
  Vec3 direction{std::cos(s+e),0,std::sin(s+e)};
  Vec3 wrist=elbow+direction*1.12f;
  Vec3 side=Vec3{-std::sin(s+e),0,std::cos(s+e)}*std::cos(roll)
             +Vec3{0,1,0}*std::sin(roll);
  float gap=0.035f+0.27f*(110.0f-arm.angle[3])/110.0f;
  Pose p;
  p.base={0,0,0};
  p.shoulder=yawRotate(root,yaw);
  p.elbow=yawRotate(elbow,yaw);
  p.wrist=yawRotate(wrist,yaw);
  p.jawL0=yawRotate(wrist+side*gap,yaw);
  p.jawR0=yawRotate(wrist-side*gap,yaw);
  p.jawL1=yawRotate(wrist+direction*0.36f+side*gap,yaw);
  p.jawR1=yawRotate(wrist+direction*0.36f-side*gap,yaw);
  return p;
}
} // namespace ax

/*
 AURORA X / DUAL HUD v2.2-S3 -- encoder feedback integration
 ESP32S3 Dev Module (DevKitC-style headers), GC9A01 240x240, ST7789V3 240x280,
 MPU-9250/6500, two joysticks, Wi-Fi UDP car + five-servo arm control.

 The round TFT has NO BL pin. Only the rectangular TFT has BLK.
 Shared SPI clock/data; separate CS, DC and reset for each TFT.
 Keep the successful MPU jumper configuration from your bench test.
 Controller transmits live drive + arm commands and receives rover feedback.
*/

#if !defined(CONFIG_IDF_TARGET_ESP32S3) && !defined(AX_HOST_TEST)
#error "This project requires ESP32S3 Dev Module, not ESP32 Dev Module / C3 / S2."
#endif

// Native USB CDC uses Serial. A USB-to-UART bridge uses Serial0.
// Select the connector AND the matching Tools > USB CDC On Boot setting.
// Never wait indefinitely for a computer: both displays run without one.
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
#define AX_CONSOLE Serial
#else
#define AX_CONSOLE Serial0
#endif

namespace axfw {
using namespace ax;
// ================== HARDWARE AND TIMING ==================
// S3 GPIO numbers, NOT physical header-position numbers.
// Preserve the earlier S3 MPU 8/9 and joystick 4/5/6/7, SW 10/11 mapping.
constexpr int SDA_IMU=8, SCL_IMU=9;
constexpr int SPI_SCK=12, SPI_MOSI=13; // Shared by BOTH TFTs; MISO unused.
constexpr int ROUND_CS=15, ROUND_DC=16, ROUND_RST=17;
constexpr int ARM_CS=18, ARM_DC=21, ARM_RST=14;
constexpr int JOY_PIN[4]={4,5,6,7};   // J1 X/Y, J2 X/Y; S3 ADC1 channels.
constexpr int J1_SW=10, J2_SW=11;     // CLOSE / OPEN, active LOW.

// Keep USB 19/20, UART0 43/44, boot straps and memory pins unused.
constexpr int ASSIGNED_PINS[]={SDA_IMU,SCL_IMU,SPI_SCK,SPI_MOSI,
  ROUND_CS,ROUND_DC,ROUND_RST,ARM_CS,ARM_DC,ARM_RST,
  JOY_PIN[0],JOY_PIN[1],JOY_PIN[2],JOY_PIN[3],J1_SW,J2_SW};
constexpr bool distinctPins() {
  for(size_t i=0;i<sizeof(ASSIGNED_PINS)/sizeof(ASSIGNED_PINS[0]);i++)
    for(size_t j=i+1;j<sizeof(ASSIGNED_PINS)/sizeof(ASSIGNED_PINS[0]);j++)
      if(ASSIGNED_PINS[i]==ASSIGNED_PINS[j]) return false;
  return true;
}
constexpr bool joystickPinsAreADC1() {
  for(int pin:JOY_PIN) if(pin<1 || pin>10) return false;
  return true;
}
static_assert(distinctPins(),"An assigned GPIO is used by two different functions.");
static_assert(joystickPinsAreADC1(),"S3 joystick inputs must use ADC1 GPIO1..10.");
#if defined(CONFIG_FREERTOS_UNICORE) && CONFIG_FREERTOS_UNICORE
constexpr int INPUT_CORE_ID=0;
#elif defined(ARDUINO_RUNNING_CORE) && ARDUINO_RUNNING_CORE==0
constexpr int INPUT_CORE_ID=1;
#else
constexpr int INPUT_CORE_ID=0; // Default Arduino loop core is 1.
#endif
// Keep 10 MHz for first power-up: this is the working round-TFT setting.
// After both screens are stable, 20000000 is an OPTIONAL bench test,
// not a guaranteed supported speed for every generic breakout/wiring.
constexpr uint32_t DISPLAY_SPI_HZ=10000000;
constexpr uint32_t IMU_I2C_HZ=100000;
constexpr uint32_t CONTROL_PERIOD_MS=10; // requested 100 Hz
constexpr uint32_t UI_PERIOD_MS=20;      // requested 50 UI cycles/s
constexpr uint8_t ROUND_ROTATION=0;
constexpr uint8_t ARM_ROTATION=0; // 0 or 2 ONLY; UI is portrait 240x280.
constexpr bool ARM_INVERT=true;
constexpr bool ARM_SWAP_RED_BLUE=false;
static_assert(ARM_ROTATION==0 || ARM_ROTATION==2,"Arm UI requires portrait.");
static_assert(CARDINAL_SNAP>0 && CARDINAL_SNAP<0.5f,"Invalid cardinal snap.");


// ================== WIRELESS PROTOCOL ==================
constexpr char WIFI_SSID[]="Aurora-Rover";
constexpr char WIFI_PASSWORD[]="AuroraX-CHANGE-ME";
const IPAddress CAR_IP(192,168,4,1);
constexpr uint16_t CAR_PORT=4210;
constexpr uint16_t CONTROLLER_PORT=4211;
constexpr uint32_t CONTROL_MAGIC=0x41585238; // AXR8
constexpr uint32_t FEEDBACK_MAGIC=0x41584638; // AXF8
constexpr uint16_t PROTOCOL_VERSION=4;
constexpr uint32_t TX_PERIOD_MS=20;          // 50 Hz command link
constexpr uint32_t FEEDBACK_TIMEOUT_MS=500;

struct __attribute__((packed)) ControlPacket {
  uint32_t magic;
  uint16_t version;
  uint16_t bytes;
  uint32_t sequence;
  uint16_t forward1000,backward1000,left1000,right1000;
  int16_t joy1000[4];
  uint16_t clampTarget10;
  int16_t roll10,pitch10;
  uint8_t imuOK,driveReady;
};
struct __attribute__((packed)) FeedbackPacket {
  uint32_t magic;
  uint16_t version;
  uint16_t bytes;
  uint32_t ackSequence;
  int16_t motorLeft10,motorRight10;          // final corrected motor command, x10 percent
  int16_t wheelLeftRPM10,wheelRightRPM10;   // signed wheel rpm, x10
  int16_t encoderLeftCPS,encoderRightCPS;   // signed quadrature counts / second
  int32_t encoderLeftCount,encoderRightCount;// accumulated x4 counts
  uint16_t angle10[5];
  uint16_t clampTarget10;
  uint8_t linkOK,encoderOK;
  uint32_t roverMillis;
};
static_assert(sizeof(ControlPacket)==36,"Control packet size mismatch.");
static_assert(sizeof(FeedbackPacket)==50,"Feedback packet size mismatch.");
WiFiUDP udp;
bool udpStarted=false;
uint32_t txSequence=0,lastTxMs=0,lastFeedbackMs=0,lastWifiRetry=0;
ax24ctrl::ExtensionLink extension;
ax24ctrl::ExtraDisplays extraDisplays;
#if AX_USE_RF24
ax24radio::RadioV4 controlRadio(42, 41);
bool radioMotionReady = false;
#endif

Adafruit_GC9A01A roundTFT(ROUND_CS,ROUND_DC,ROUND_RST);
ax24ctrl::RoundRoverHud roverHud;
// ST7789::init() calls commonInit()->begin(). Override begin so even
// the initialization commands use our conservative configured SPI clock.
class ArmPanel : public Adafruit_ST7789 {
public:
  ArmPanel(int cs,int dc,int rst):Adafruit_ST7789(cs,dc,rst) {}
  void begin(uint32_t ignored=0) override {
    (void)ignored;
    Adafruit_ST77xx::begin(DISPLAY_SPI_HZ);
  }
};
ArmPanel armTFT(ARM_CS,ARM_DC,ARM_RST);

constexpr uint16_t C_BG=0x0842, C_PANEL=0x1083, C_GRID=0x2105;
constexpr uint16_t C_MUTED=0x6B6E, C_LINE=0x39E8, C_WHITE=0xEF7D;
constexpr uint16_t C_CYAN=0x05DF, C_AMBER=0xFD00, C_RED=0xF923;
constexpr int SCENE_W=216, SCENE_H=112, SCENE_X=12, SCENE_Y=32;
constexpr int TILE=16;
GFXcanvas16 scene(SCENE_W,SCENE_H);
GFXcanvas16 rowCanvas(224,18);
GFXcanvas16 armFooter(216,10);
uint16_t* sceneShadow=nullptr;
bool sceneHasShadow=false;
uint32_t pixelsSent=0, displayedFPS=0;

// Project prefix prevents collisions with system macros (notably F_OK).
enum Fault : uint8_t {
  AX_FAULT_NONE,AX_FAULT_I2C_START,AX_FAULT_NOT_FOUND,AX_FAULT_ID,AX_FAULT_CONFIG,AX_FAULT_READ,
  AX_FAULT_CAL_SAMPLES,AX_FAULT_CAL_MOVE,AX_FAULT_CAL_POSE,AX_FAULT_TIMING
};
const char* faultText(Fault f) {
  switch (f) {
    case AX_FAULT_NONE: return "OK";
    case AX_FAULT_I2C_START: return "I2C START";
    case AX_FAULT_NOT_FOUND: return "NO MPU";
    case AX_FAULT_ID: return "MPU ID";
    case AX_FAULT_CONFIG: return "MPU CONFIG";
    case AX_FAULT_READ: return "I2C READ";
    case AX_FAULT_CAL_SAMPLES: return "CAL READ";
    case AX_FAULT_CAL_MOVE: return "CAL MOVE";
    case AX_FAULT_CAL_POSE: return "CAL POSE";
    case AX_FAULT_TIMING: return "TASK LATE";
  }
  return "UNKNOWN";
}
struct Frame {
  Arm arm;
  Arm roverArm;
  Drive drive;
  ax24ctrl::Snapshot extension;
  float tiltX=0,tiltY=0;
  float joyCmd[4]={0,0,0,0};
  float cmdForward=0,cmdBackward=0,cmdLeft=0,cmdRight=0;
  float remoteMotorLeft=0,remoteMotorRight=0;
  float wheelLeftRPM=0,wheelRightRPM=0;
  int encoderLeftCPS=0,encoderRightCPS=0;
  int32_t encoderLeftCount=0,encoderRightCount=0;
  bool encoderOK=false;
  int raw[4]={0,0,0,0},center[4]={2048,2048,2048,2048};
  bool axisOK[4]={false,false,false,false};
  bool imuOK=false,driveReady=false,calibrating=false;
  bool sweeping=false,travelLearned=false,armReceived=false;
  uint8_t sweepResult=0;
  bool closeHeld=false,openHeld=false;
  bool wifiConnected=false,feedbackOK=false;
  Fault fault=AX_FAULT_NOT_FOUND;
  int rssi=0;
  uint8_t address=0,identity=0;
  uint32_t stamp=0,ticks=0,readErrors=0;
  uint32_t txSequence=0,ackSequence=0,feedbackAge=0;
};
Frame shared, control;
portMUX_TYPE frameMutex=portMUX_INITIALIZER_UNLOCKED;
char pendingCommand=0;
TiltFilter tiltFilter;
float adcFiltered[4]={2048,2048,2048,2048};
JoystickTravel joystickTravel;
JoystickSweep joystickSweep;
uint32_t sweepStarted=0,armNeutralSince=0;
bool requireArmNeutral=true;
bool i2cStarted=false,mpuConfigured=false,mpuCalibrated=false;
uint8_t mpuAddress=0x68;
uint32_t neutralSince=0;

void publish() {
  control.stamp=millis();
  portENTER_CRITICAL(&frameMutex);
  shared=control;
  portEXIT_CRITICAL(&frameMutex);
}
Frame snapshot() {
  portENTER_CRITICAL(&frameMutex);
  Frame s=shared;
  portEXIT_CRITICAL(&frameMutex);
  return s;
}
char takeCommand() {
  portENTER_CRITICAL(&frameMutex);
  char c=pendingCommand; pendingCommand=0;
  portEXIT_CRITICAL(&frameMutex);
  return c;
}
void requestCommand(char c) {
  portENTER_CRITICAL(&frameMutex);
  if(pendingCommand!='s' || c=='s') pendingCommand=c;
  portEXIT_CRITICAL(&frameMutex);
}

// ================== MPU AND INPUT ACQUISITION ==================
bool readRegs(uint8_t reg,uint8_t* data,size_t n) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false)!=0) return false;
  size_t got=Wire.requestFrom(mpuAddress,n,true);
  if (got!=n) { while(Wire.available()) Wire.read(); return false; }
  for (size_t i=0;i<n;i++) data[i]=static_cast<uint8_t>(Wire.read());
  return true;
}
bool writeReg(uint8_t reg,uint8_t value) {
  Wire.beginTransmission(mpuAddress); Wire.write(reg); Wire.write(value);
  return Wire.endTransmission()==0;
}
int16_t signed16(const uint8_t* p) {
  return static_cast<int16_t>((static_cast<uint16_t>(p[0])<<8)|p[1]);
}
bool sensorSample(Vec3& acc,Vec3& gyro) {
  uint8_t b[14];
  if (!readRegs(0x3B,b,sizeof(b))) return false;
  acc={signed16(b)/16384.0f,signed16(b+2)/16384.0f,signed16(b+4)/16384.0f};
  // GYRO_CONFIG = 0x08 => +/-500 dps => 65.5 LSB/(deg/s).
  gyro={signed16(b+8)/65.5f,signed16(b+10)/65.5f,signed16(b+12)/65.5f};
  float n=norm(acc);
  // Reject clearly invalid packets/freefall for this handheld controller.
  return std::isfinite(n) && n>0.15f && n<3.5f;
}
Fault configureMPU() {
  if (!i2cStarted) return AX_FAULT_I2C_START;
  bool ack=false,matched=false;
  uint8_t id=0;
  for (uint8_t a=0x68;a<=0x69;a++) {
    mpuAddress=a;
    if (!readRegs(0x75,&id,1)) continue;
    ack=true; control.address=a; control.identity=id;
    if (id==0x70 || id==0x71 || id==0x73) { matched=true; break; }
  }
  if (!ack) return AX_FAULT_NOT_FOUND;
  if (!matched) return AX_FAULT_ID; // Do not silently configure an unknown chip.
  if (!writeReg(0x6B,0x80)) return AX_FAULT_CONFIG;
  delay(100);
  if (!writeReg(0x6B,0x01)) return AX_FAULT_CONFIG;
  delay(100);
  const uint8_t regs[][2]={{0x6C,0x00},{0x19,0x09},{0x1A,0x03},
                         {0x1B,0x08},{0x1C,0x00},{0x1D,0x03}};
  for (const auto& r:regs) if (!writeReg(r[0],r[1])) return AX_FAULT_CONFIG;
  delay(50);
  return AX_FAULT_NONE;
}
int readJoystick(int pin) {
  int total=0, low=AdcMaximum, high=0;
  for(int i=0;i<5;i++) {
    int value=analogRead(pin);
    total+=value;
    low=std::min(low,value);
    high=std::max(high,value);
  }
  return (total-low-high+1)/3;
}
struct Button {
  bool lastRaw=false,down=false,pressed=false;
  uint32_t changed=0;
  void sample(int pin,uint32_t now) {
    bool r=digitalRead(pin)==LOW; pressed=false;
    if(r!=lastRaw) { lastRaw=r; changed=now; }
    if(r!=down && now-changed>=35) { down=r; pressed=down; }
  }
};
Button closeButton,openButton;

bool saveJoystickTravel(const JoystickTravel &travel) {
  Preferences storage;
  if(!storage.begin("aurora-input",false)) return false;
  bool saved=storage.putBytes("travel-v1",&travel,sizeof(travel))==sizeof(travel);
  storage.end();
  return saved;
}

void loadJoystickTravel() {
  Preferences storage;
  if(!storage.begin("aurora-input",true)) return;
  JoystickTravel saved;
  if(storage.getBytesLength("travel-v1")==sizeof(saved) &&
      storage.getBytes("travel-v1",&saved,sizeof(saved))==sizeof(saved)) {
    bool usable=true;
    for(int axis=0;axis<4;axis++) usable &= saved.accepts(axis,control.center[axis]);
    if(usable) { joystickTravel=saved; control.travelLearned=true; }
  }
  storage.end();
}

void calibrate() {
  control.calibrating=true; control.imuOK=false; control.driveReady=false;
  control.drive=Drive(); neutralSince=0;
  for(float& v:control.arm.velocity) v=0;
  requireArmNeutral=true; armNeutralSince=0;
  // Do not continue a previous clamp motion after calibration.
  control.arm.clampTarget=control.arm.angle[3];
  publish();
  control.fault=configureMPU();
  mpuConfigured=control.fault==AX_FAULT_NONE; mpuCalibrated=false;
  double js[4]={},js2[4]={};
  Vec3 sa{0,0,0},sg{0,0,0},sg2{0,0,0};
  int good=0;
  constexpr int N=220;
  for(int n=0;n<N;n++) {
    for(int j=0;j<4;j++) {
      int raw=readJoystick(JOY_PIN[j]);
      js[j]+=raw; js2[j]+=static_cast<double>(raw)*raw;
    }
    Vec3 acc,gyro;
    if(mpuConfigured && sensorSample(acc,gyro)) {
      good++; sa=sa+acc; sg=sg+gyro;
      sg2=sg2+Vec3{gyro.x*gyro.x,gyro.y*gyro.y,gyro.z*gyro.z};
    }
    delay(7);
  }
  for(int j=0;j<4;j++) {
    float mean=js[j]/N;
    float variance=static_cast<float>(js2[j]/N)-mean*mean;
    float sd=std::sqrt(variance>0?variance:0);
    control.center[j]=static_cast<int>(mean+0.5f);
    control.raw[j]=control.center[j]; adcFiltered[j]=mean;
    control.axisOK[j]=mean>500 && mean<3600 && sd<70;
  }
  for(int j=0;j<4;j++) {
    if(joystickTravel.accepts(j,control.center[j])) continue;
    joystickTravel=JoystickTravel{};
    control.travelLearned=false;
    break;
  }
  if(mpuConfigured) {
    if(good<N*9/10) control.fault=AX_FAULT_CAL_SAMPLES;
    else {
      Vec3 meanA=sa*(1.0f/good),meanG=sg*(1.0f/good);
      Vec3 variance=sg2*(1.0f/good)-Vec3{meanG.x*meanG.x,meanG.y*meanG.y,meanG.z*meanG.z};
      float worst=std::fmax(variance.x,std::fmax(variance.y,variance.z));
      if(worst>2.25f || norm(meanG)>10) control.fault=AX_FAULT_CAL_MOVE;
      else if(norm(meanA)<0.8f || norm(meanA)>1.2f || unit(meanA).z<0.6f)
        control.fault=AX_FAULT_CAL_POSE;
      else {
        tiltFilter.bias=meanG; tiltFilter.setNeutral(meanA);
        control.tiltX=control.tiltY=0;
        mpuCalibrated=true; control.imuOK=true; control.fault=AX_FAULT_NONE;
      }
    }
  }
  closeButton=Button(); openButton=Button();
  control.calibrating=false; publish();
}

// Wi-Fi and UDP are serviced only from this control task after startup.
void startWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
#if AX_USE_RF24
  WiFi.config(IPAddress(192,168,4,20), CAR_IP, IPAddress(255,255,255,0));
#endif
  WiFi.begin(WIFI_SSID,WIFI_PASSWORD);
  lastWifiRetry=millis();
}

void serviceNetwork(uint32_t now) {
  bool connected=WiFi.status()==WL_CONNECTED;
  control.wifiConnected=connected;
  control.rssi=connected ? WiFi.RSSI() : 0;
  if(!connected && now-lastWifiRetry>=2000) {
    lastWifiRetry=now;
    WiFi.reconnect();
  }

#if AX_USE_RF24
  const bool transportReady = controlRadio.ready();
  if (!control.feedbackOK || !lastFeedbackMs ||
      now - lastFeedbackMs > 200 || !control.driveReady) {
    radioMotionReady = false;
  } else if (std::hypot(control.tiltX, control.tiltY) <= DEAD_DEG) {
    radioMotionReady = true;
  }
#else
  if(!connected) {
    control.feedbackOK=false;
    control.feedbackAge=0xFFFFFFFFu;
    if(udpStarted) { udp.stop(); udpStarted=false; }
    return;
  }
  if(!udpStarted) udpStarted=udp.begin(CONTROLLER_PORT)!=0;
  const bool transportReady = udpStarted;
#endif

  if(transportReady && now-lastTxMs>=TX_PERIOD_MS) {
    lastTxMs=now;
    ControlPacket p{};
    p.magic=CONTROL_MAGIC;
    p.version=PROTOCOL_VERSION;
    p.bytes=sizeof(p);
    p.sequence=txSequence++;
    p.forward1000=static_cast<uint16_t>(std::lround(limit(control.cmdForward,0,1)*1000));
    p.backward1000=static_cast<uint16_t>(std::lround(limit(control.cmdBackward,0,1)*1000));
    p.left1000=static_cast<uint16_t>(std::lround(limit(control.cmdLeft,0,1)*1000));
    p.right1000=static_cast<uint16_t>(std::lround(limit(control.cmdRight,0,1)*1000));
    for(int i=0;i<4;i++)
      p.joy1000[i]=static_cast<int16_t>(std::lround(limit(control.joyCmd[PHYSICAL_AXIS_FOR_V4[i]],-1,1)*1000));
    p.clampTarget10=static_cast<uint16_t>(std::lround(limit(control.arm.clampTarget,0,110)*10));
    p.roll10=static_cast<int16_t>(std::lround(limit(control.tiltX,-180,180)*10));
    p.pitch10=static_cast<int16_t>(std::lround(limit(control.tiltY,-180,180)*10));
    p.imuOK=control.imuOK?1:0;
    p.driveReady=control.driveReady?1:0;
    if(control.extension.voiceMotion || control.extension.manualStop) {
      p.forward1000=p.backward1000=p.left1000=p.right1000=0;
      if(control.extension.manualStop) p.driveReady=0;
    }
    control.txSequence=p.sequence;
#if AX_USE_RF24
    if (!radioMotionReady) {
      p.forward1000 = p.backward1000 = p.left1000 = p.right1000 = 0;
      p.driveReady = 0;
    }
    controlRadio.sendControl(p);
#else
    if (udp.beginPacket(CAR_IP,CAR_PORT)) {
      udp.write(reinterpret_cast<const uint8_t*>(&p),sizeof(p));
      udp.endPacket();
    }
#endif
  }

  for(int n=0;n<8;n++) {
    FeedbackPacket fb{};
#if AX_USE_RF24
    if (!controlRadio.takeFeedback(fb, FEEDBACK_MAGIC, PROTOCOL_VERSION)) break;
#else
    int packetSize=udp.parsePacket();
    if(packetSize<=0) break;
    if(packetSize!=static_cast<int>(sizeof(FeedbackPacket)) || udp.remoteIP()!=CAR_IP) {
      udp.clear();
      continue;
    }
    int got=udp.read(reinterpret_cast<uint8_t*>(&fb),sizeof(fb));
    if(got!=sizeof(fb) || fb.magic!=FEEDBACK_MAGIC ||
       fb.version!=PROTOCOL_VERSION || fb.bytes!=sizeof(fb)) continue;
#endif
    // ACKs must correspond to recently sent commands. Duplicates and old
    // responses must not refresh display or voice-link freshness.
    if(txSequence-1u-fb.ackSequence > FEEDBACK_TIMEOUT_MS/TX_PERIOD_MS) continue;
    if(lastFeedbackMs && now-lastFeedbackMs<=FEEDBACK_TIMEOUT_MS &&
       !ax24::newer(fb.ackSequence,control.ackSequence)) continue;

    float fdt=lastFeedbackMs ? (now-lastFeedbackMs)*0.001f : 0.02f;
    fdt=limit(fdt,0.005f,0.20f);
    for(int j=0;j<5;j++) {
      float newAngle=limit(fb.angle10[j]*0.1f,JOINT_MIN[j],JOINT_MAX[j]);
      float oldAngle=control.roverArm.angle[j];
      control.roverArm.angle[j]=newAngle;
      control.roverArm.velocity[j]=control.armReceived && now-lastFeedbackMs<=FEEDBACK_TIMEOUT_MS
                                  ? (newAngle-oldAngle)/fdt : 0;
      control.arm.angle[j]=newAngle;
    }
    control.roverArm.clampTarget=limit(fb.clampTarget10*0.1f,0,110);
    control.armReceived=true;
    control.remoteMotorLeft=fb.motorLeft10*0.1f;
    control.remoteMotorRight=fb.motorRight10*0.1f;
    control.wheelLeftRPM=fb.wheelLeftRPM10*0.1f;
    control.wheelRightRPM=fb.wheelRightRPM10*0.1f;
    control.encoderLeftCPS=fb.encoderLeftCPS;
    control.encoderRightCPS=fb.encoderRightCPS;
    control.encoderLeftCount=fb.encoderLeftCount;
    control.encoderRightCount=fb.encoderRightCount;
    control.encoderOK=fb.encoderOK!=0;
    control.ackSequence=fb.ackSequence;
    lastFeedbackMs=now;
    control.feedbackOK=fb.linkOK!=0;
  }

  if(lastFeedbackMs) {
    control.feedbackAge=now-lastFeedbackMs;
    if(control.feedbackAge>FEEDBACK_TIMEOUT_MS) control.feedbackOK=false;
  } else {
    control.feedbackAge=0xFFFFFFFFu;
    control.feedbackOK=false;
  }
}

// ONLY this task accesses I2C, ADC and Wi-Fi/UDP after startup calibration.
// Graphics/SPI run on the Arduino loop task, not here.
void controlTask(void*) {
  TickType_t wake=xTaskGetTickCount();
  uint32_t before=micros();
  bool reseedFilter=false;
#if AURORA_CI1302
  uint8_t pendingClampButton=0;
  uint32_t clampButtonAt=0;
#endif
  for(;;) {
    char command=takeCommand();
    if(command=='c') {
      if(extension.state().voiceMotion || extension.state().retreatRequested) extension.stop(millis());
      control.sweeping=false; control.sweepResult=0;
      calibrate(); before=micros(); wake=xTaskGetTickCount(); reseedFilter=false;
      control.cmdForward=control.cmdBackward=control.cmdLeft=control.cmdRight=0;
    }
    uint32_t now=millis(),us=micros();
    float dt=(us-before)*0.000001f; before=us;
    bool timingBad=dt>0.045f;
    dt=limit(dt,0.001f,0.03f);

    if(command=='t' && !control.sweeping) {
      if(extension.state().voiceMotion || extension.state().retreatRequested) extension.stop(now);
      control.sweeping=true; sweepStarted=now;
      control.sweepResult=0; joystickSweep=JoystickSweep{};
      control.arm.clampTarget=control.arm.angle[3];
    } else if(control.sweeping &&
              (command=='t' || command=='s' || now-sweepStarted>=30000)) {
      control.sweeping=false;
      control.sweepResult=3;
      if(command=='t') {
        JoystickTravel candidate;
        bool centersValid=std::all_of(control.axisOK,control.axisOK+4,
                                     [](bool ok) { return ok; });
        if(centersValid && joystickSweep.finish(control.center,candidate)) {
          joystickTravel=candidate; control.travelLearned=true;
          control.sweepResult=saveJoystickTravel(candidate)?1:4;
        } else control.sweepResult=2;
      }
    }

    closeButton.sample(J1_SW,now); openButton.sample(J2_SW,now);
    control.closeHeld=closeButton.down; control.openHeld=openButton.down;
    float joy[4]={};
    bool sticksNeutral=!closeButton.lastRaw && !openButton.lastRaw;
    for(int a=0;a<4;a++) {
      int raw=readJoystick(JOY_PIN[a]); control.raw[a]=raw;
      if(control.sweeping) joystickSweep.record(a,static_cast<uint16_t>(raw));
      float k=1-std::exp(-dt/0.025f);
      adcFiltered[a]+=k*(raw-adcFiltered[a]);
      float low=joystickTravel.low[a],high=joystickTravel.high[a];
      float rawCommand=joystickCommand(raw,control.center[a],low,high);
      if(control.axisOK[a] && rawCommand!=0) sticksNeutral=false;
      joy[a]=control.axisOK[a] && rawCommand!=0
               ? joystickCommand(adcFiltered[a],control.center[a],low,high) : 0;
    }
    if(control.sweeping || timingBad) {
      requireArmNeutral=true; armNeutralSince=0;
    } else if(requireArmNeutral) {
      if(!sticksNeutral) armNeutralSince=0;
      else if(!armNeutralSince) armNeutralSince=now;
      else if(now-armNeutralSince>=250) requireArmNeutral=false;
    }
    for(int a=0;a<4;a++) {
      if(requireArmNeutral) joy[a]=0;
      control.joyCmd[a]=joy[a];
    }

    bool closeEdge = !requireArmNeutral && closeButton.pressed;
    bool openEdge = !requireArmNeutral && openButton.pressed;
#if AURORA_CI1302
    // Give a two-button voice chord a short window before acting on one button.
    const bool bothRaw = closeButton.lastRaw && openButton.lastRaw;
    if (bothRaw || requireArmNeutral) pendingClampButton = 0;
    else if (closeEdge || openEdge) {
      pendingClampButton = closeEdge ? 1 : 2;
      clampButtonAt = now;
    }
    const bool singleButton = pendingClampButton && now - clampButtonAt >= 85;
    closeEdge = singleButton && pendingClampButton == 1;
    openEdge = singleButton && pendingClampButton == 2;
    if (singleButton) pendingClampButton = 0;
#endif
    control.arm.update(joy,closeEdge,openEdge,closeButton.down,openButton.down,dt);

    control.drive=Drive();
    if(mpuConfigured && mpuCalibrated) {
      Vec3 acc,gyro;
      if(!sensorSample(acc,gyro)) {
        control.imuOK=false; control.driveReady=false; control.fault=AX_FAULT_READ;
        control.readErrors++; neutralSince=0; reseedFilter=true;
      } else if(timingBad) {
        control.imuOK=false; control.driveReady=false; control.fault=AX_FAULT_TIMING;
        neutralSince=0; reseedFilter=true;
      } else {
        if(reseedFilter) { tiltFilter.gravity=unit(acc); reseedFilter=false; }
        tiltFilter.update(acc,gyro,dt);
        control.tiltX=tiltFilter.x; control.tiltY=tiltFilter.y;
        control.imuOK=true; control.fault=AX_FAULT_NONE;
        Drive d=driveFromTilt(control.tiltX,control.tiltY);
        if(control.sweeping) {
          control.driveReady=false;
          neutralSince=0;
        } else if(!control.driveReady) {
          if(std::hypot(control.tiltX,control.tiltY)<=DEAD_DEG) {
            if(!neutralSince) neutralSince=now;
            if(now-neutralSince>=350) control.driveReady=true;
          } else neutralSince=0;
        }
        control.drive=d;
        if(!control.driveReady) {
          control.drive.forward=control.drive.steering=control.drive.speed=0;
          control.drive.zone=AX_ZONE_STOP;
        }
      }
    }

    float tf=control.drive.forward>0?control.drive.forward:0;
    float tb=control.drive.forward<0?-control.drive.forward:0;
    float tr=control.drive.steering>0?control.drive.steering:0;
    float tl=control.drive.steering<0?-control.drive.steering:0;

    if(!control.imuOK || !control.driveReady || control.drive.overTilt) {
      control.cmdForward=control.cmdBackward=control.cmdLeft=control.cmdRight=0;
    } else {
      control.cmdForward=rampPositive(control.cmdForward,tf,dt);
      control.cmdBackward=rampPositive(control.cmdBackward,tb,dt);
      control.cmdLeft=rampPositive(control.cmdLeft,tl,dt);
      control.cmdRight=rampPositive(control.cmdRight,tr,dt);
    }

    bool neutral=control.imuOK && control.driveReady &&
                 std::hypot(control.tiltX,control.tiltY)<=DEAD_DEG;
    bool legacyReady=control.feedbackOK && now-lastFeedbackMs<=FEEDBACK_TIMEOUT_MS;
    extension.step(now,WiFi.status()==WL_CONNECTED,legacyReady,neutral,
                   !requireArmNeutral && closeButton.down && openButton.down,command);
    control.extension=extension.state();
    serviceNetwork(now);
    control.ticks++; publish();
    vTaskDelayUntil(&wake,pdMS_TO_TICKS(CONTROL_PERIOD_MS));
  }
}

// ================== GRAPHICS: SMALL BUFFERS / DIRTY TILES ==================
void text(Adafruit_GFX& g,const char* s,int x,int y,uint16_t c,int size=1) {
  g.setTextWrap(false); g.setTextSize(size); g.setTextColor(c);
  g.setCursor(x,y); g.print(s);
}
void centered(Adafruit_GFX& g,const char* s,int x,int y,uint16_t c,int size=1) {
  int16_t bx,by; uint16_t w,h;
  g.setTextSize(size); g.getTextBounds(s,0,0,&bx,&by,&w,&h);
  text(g,s,x-static_cast<int>(w)/2-bx,y-static_cast<int>(h)/2-by,c,size);
}
void blit(Adafruit_SPITFT& t,GFXcanvas16& c,int x,int y) {
  t.drawRGBBitmap(x,y,c.getBuffer(),c.width(),c.height());
  pixelsSent+=static_cast<uint32_t>(c.width())*c.height();
}
void brackets(Adafruit_GFX& g,int x,int y,int w,int h,uint16_t color) {
  constexpr int n=8;
  g.drawFastHLine(x,y,n,color); g.drawFastVLine(x,y,n,color);
  g.drawFastHLine(x+w-n,y,n,color); g.drawFastVLine(x+w-1,y,n,color);
  g.drawFastHLine(x,y+h-1,n,color); g.drawFastVLine(x,y+h-n,n,color);
  g.drawFastHLine(x+w-n,y+h-1,n,color); g.drawFastVLine(x+w-1,y+h-n,n,color);
}
struct Point { int x,y; };
Point project(Vec3 v) {
  return {static_cast<int>(std::lround(108+24*(0.80f*v.x-0.65f*v.y))),
          static_cast<int>(std::lround(80-24*(0.90f*v.z-0.25f*v.x-0.30f*v.y)))};
}
void modelLine(Vec3 a,Vec3 b,uint16_t color,int width=1) {
  Point p=project(a),q=project(b);
  scene.drawLine(p.x,p.y,q.x,q.y,color);
  if(width>1) {
    scene.drawLine(p.x+1,p.y,q.x+1,q.y,color);
    scene.drawLine(p.x-1,p.y,q.x-1,q.y,color);
  }
}
void modelBeam(Vec3 a,Vec3 b,uint16_t accent) {
  Point p=project(a),q=project(b);
  float dx=q.x-p.x,dy=q.y-p.y;
  float length=std::sqrt(dx*dx+dy*dy);
  if(length<1) return;
  float nx=-dy/length,ny=dx/length;
  for(int offset=-3;offset<=3;offset++) {
    int ox=static_cast<int>(std::lround(nx*offset));
    int oy=static_cast<int>(std::lround(ny*offset));
    uint16_t color=(offset==-3)?accent:((offset==3)?C_MUTED:C_LINE);
    scene.drawLine(p.x+ox,p.y+oy,q.x+ox,q.y+oy,color);
  }
  scene.drawLine(p.x,p.y,q.x,q.y,C_PANEL);
}
void modelJoint(Vec3 a,uint16_t color,int r=3) {
  Point p=project(a); scene.fillCircle(p.x,p.y,r,C_BG);
  scene.drawCircle(p.x,p.y,r,color); scene.drawPixel(p.x,p.y,C_WHITE);
}
void drawMiniDial(int x,int y,float angle,const char* name,uint16_t color) {
  scene.drawCircle(x,y,13,C_LINE);
  float r=(angle-90)*D2R;
  scene.drawLine(x,y,x+std::lround(10*std::sin(r)),y-std::lround(10*std::cos(r)),color);
  scene.fillCircle(x,y,2,color);
  centered(scene,name,x,y+20,C_MUTED,1);
}
void renderArmScene(const Frame& s) {
  scene.fillScreen(C_BG);
  centered(scene,"CALCULATED POSE",108,6,C_MUTED,1);
  for(int i=-2;i<=2;i++) {
    modelLine({static_cast<float>(i),-2,0},{static_cast<float>(i),2,0},C_GRID);
    modelLine({-2,static_cast<float>(i),0},{2,static_cast<float>(i),0},C_GRID);
  }
  float yaw=(s.arm.angle[0]-90)*D2R;
  for(int i=0;i<12;i++) {
    float a=i*PI_F/6,b=(i+1)*PI_F/6;
    modelLine({0.48f*std::cos(a),0.48f*std::sin(a),0},
              {0.48f*std::cos(b),0.48f*std::sin(b),0},C_LINE);
  }
  modelLine({0,0,0},yawRotate({0.60f,0,0},yaw),C_AMBER,2);
  Pose p=armPose(s.arm);
  modelLine(p.base,p.shoulder,C_MUTED,3);
  modelBeam(p.shoulder,p.elbow,std::fabs(s.arm.velocity[1])>0.5f?C_CYAN:C_WHITE);
  modelBeam(p.elbow,p.wrist,std::fabs(s.arm.velocity[2])>0.5f?C_CYAN:C_WHITE);
  modelLine(p.jawL0,p.jawR0,C_MUTED,2);
  modelLine(p.jawL0,p.jawL1,C_CYAN,2);
  modelLine(p.jawR0,p.jawR1,C_CYAN,2);
  modelJoint(p.shoulder,C_AMBER,5); modelJoint(p.elbow,C_CYAN,5);
  modelJoint(p.wrist,C_AMBER,3);
  drawMiniDial(22,24,s.arm.angle[4],"ROLL",C_AMBER);
  drawMiniDial(194,24,s.arm.angle[0],"BASE",C_CYAN);
}

bool tileChanged(int x,int y,int w,int h) {
  uint16_t* now=scene.getBuffer();
  for(int r=0;r<h;r++) if(std::memcmp(now+(y+r)*SCENE_W+x,
                                    sceneShadow+(y+r)*SCENE_W+x,w*2)!=0) return true;
  return false;
}
void pushSceneRect(int x,int y,int w,int h) {
  uint16_t* src=scene.getBuffer();
  armTFT.startWrite(); armTFT.setAddrWindow(SCENE_X+x,SCENE_Y+y,w,h);
  for(int r=0;r<h;r++) {
    uint16_t* p=src+(y+r)*SCENE_W+x;
    armTFT.writePixels(p,w); // blocking RGB565 transfer; buffer stays valid.
    std::memcpy(sceneShadow+(y+r)*SCENE_W+x,p,w*2);
  }
  armTFT.endWrite(); pixelsSent+=static_cast<uint32_t>(w)*h;
}
void paintArmScene(const Frame& s) {
  renderArmScene(s); // Drawing happens in RAM, not by per-pixel SPI commands.
  if(!sceneHasShadow) { pushSceneRect(0,0,SCENE_W,SCENE_H); sceneHasShadow=true; return; }
  // Compare 16x16 tiles; merge neighboring dirty tiles in each strip.
  for(int y=0;y<SCENE_H;y+=TILE) {
    int h=ilimit(SCENE_H-y,1,TILE),x=0;
    while(x<SCENE_W) {
      int w=ilimit(SCENE_W-x,1,TILE);
      if(!tileChanged(x,y,w,h)) { x+=w; continue; }
      int begin=x; x+=w;
      while(x<SCENE_W) {
        w=ilimit(SCENE_W-x,1,TILE);
        if(!tileChanged(x,y,w,h)) break;
        x+=w;
      }
      pushSceneRect(begin,y,x-begin,h);
    }
  }
}
const char* jointState(const Frame& s,int j) {
  if(s.calibrating || s.sweeping) return "CAL";
  if(s.armReceived && !s.feedbackOK) return "STALE";
  if(std::fabs(s.arm.velocity[j])<=0.5f)
    for(int a=0;a<4;a++) if(JOINT_FOR_AXIS[a]==j && !s.axisOK[a]) return "ADC?";
  if(std::fabs(s.arm.velocity[j])>0.5f) return s.arm.velocity[j]>0?"INC":"DEC";
  if(j==3 && s.arm.angle[j]<0.6f) return "OPEN";
  if(j==3 && s.arm.angle[j]>109.4f) return "CLOSE";
  if(s.arm.angle[j]<=JOINT_MIN[j]+0.1f || s.arm.angle[j]>=JOINT_MAX[j]-0.1f) return "LIMIT";
  return "HOLD";
}
void paintJointRows(const Frame& s) {
  static int previous[5]={-1,-1,-1,-1,-1};
  static char previousMode[5][8]={};
  const char* names[]={"BASE","SHOULDER","ELBOW","GRIPPER","WRIST ROLL"};
  for(int j=0;j<5;j++) {
    int angle=static_cast<int>(std::lround(s.arm.angle[j]));
    const char* mode=jointState(s,j);
    if(previous[j]==angle && std::strcmp(previousMode[j],mode)==0) continue;
    bool moving=std::fabs(s.arm.velocity[j])>0.5f;
    uint16_t color=moving?C_CYAN:C_WHITE;
    if(std::strcmp(mode,"LIMIT")==0 || std::strcmp(mode,"ADC?")==0 ||
       std::strcmp(mode,"STALE")==0) color=C_AMBER;
    rowCanvas.fillScreen(C_BG);
    text(rowCanvas,names[j],0,0,C_WHITE,1);
    text(rowCanvas,mode,97,0,color,1);
    char number[8]; std::snprintf(number,sizeof(number),"%3d",angle);
    text(rowCanvas,number,157,0,color,2); text(rowCanvas,"deg",199,7,C_MUTED,1);
    float f=(s.arm.angle[j]-JOINT_MIN[j])/(JOINT_MAX[j]-JOINT_MIN[j]);
    rowCanvas.fillRect(0,12,145,3,C_GRID);
    int n=static_cast<int>(std::lround(145*limit(f,0,1)));
    if(n) rowCanvas.fillRect(0,12,n,3,moving?C_CYAN:C_LINE);
    for(int p=29;p<145;p+=29) rowCanvas.drawFastVLine(p,12,3,C_BG);
    blit(armTFT,rowCanvas,8,153+j*21);
    previous[j]=angle; std::snprintf(previousMode[j],sizeof(previousMode[j]),"%s",mode);
  }
}
void paintArmFooter(const Frame& s) {
  static char old[64]="";
  char b[64];
  if(s.sweeping) std::snprintf(b,sizeof(b),"SWEEP STICKS / SEND T TO SAVE");
  else if(s.calibrating) std::snprintf(b,sizeof(b),"KEEP STILL / RELEASE STICKS");
  else if(s.sweepResult==2) std::snprintf(b,sizeof(b),"CAL FAILED / CHECK TRAVEL");
  else if(s.sweepResult==3) std::snprintf(b,sizeof(b),"SWEEP CANCELLED");
  else if(s.sweepResult==4) std::snprintf(b,sizeof(b),"TRAVEL APPLIED / SAVE FAILED");
  else if(s.feedbackOK) std::snprintf(b,sizeof(b),"ROVER COMMANDS / %lu ms",
                                       static_cast<unsigned long>(s.feedbackAge));
  else std::snprintf(b,sizeof(b),"%s",s.armReceived?"STALE ROVER COMMANDS":"LOCAL TARGETS / NO FEEDBACK");
  if(std::strcmp(b,old)==0) return;
  armFooter.fillScreen(C_BG);
  uint16_t color=s.feedbackOK&&!s.calibrating&&!s.sweeping?C_MUTED:C_AMBER;
  text(armFooter,b,0,1,color,1);
  blit(armTFT,armFooter,12,265);
  std::snprintf(old,sizeof(old),"%s",b);
}
void drawArmStatic() {
  armTFT.fillScreen(C_BG);
  text(armTFT,"ARM",12,7,C_WHITE,2);
  text(armTFT,"SERVO COMMANDS",143,10,C_CYAN,1);
  armTFT.fillRect(12,25,216,1,C_LINE);
  brackets(armTFT,8,30,224,116,C_LINE);
  armTFT.drawFastHLine(12,261,216,C_LINE);
}
void messageBoth(const char* first,const char* second) {
  roundTFT.fillScreen(C_BG); armTFT.fillScreen(C_BG);
  centered(roundTFT,first,120,105,C_CYAN,2);
  centered(roundTFT,second,120,136,C_WHITE,1);
  centered(armTFT,first,120,110,C_CYAN,2);
  centered(armTFT,second,120,144,C_WHITE,1);
}
bool consoleReady() {
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  return static_cast<bool>(AX_CONSOLE);
#else
  return true;
#endif
}
bool consoleAnnounced=false;
void printConsoleInfo() {
  if(!consoleReady()) return;
  Frame s=snapshot();
  AX_CONSOLE.println("\nAURORA X / INTEGRATED CONTROLLER v2.6-S3");
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  AX_CONSOLE.println("Console: native USB CDC (Serial)");
#else
  AX_CONSOLE.println("Console: UART0 bridge (Serial0), 115200 baud");
#endif
  AX_CONSOLE.printf("MPU SDA=%d SCL=%d | SPI SCK=%d MOSI=%d | INPUT CORE=%d\n",
                    SDA_IMU,SCL_IMU,SPI_SCK,SPI_MOSI,INPUT_CORE_ID);
  AX_CONSOLE.printf("Round CS/DC/RST=%d/%d/%d | Arm CS/DC/RES=%d/%d/%d\n",
                    ROUND_CS,ROUND_DC,ROUND_RST,ARM_CS,ARM_DC,ARM_RST);
  AX_CONSOLE.printf("MPU address=0x%02X WHO_AM_I=0x%02X result=%s\n",
                    s.address,s.identity,faultText(s.fault));
  AX_CONSOLE.printf("WiFi SSID=%s | CAR=%s:%u | controller UDP=%u\n",
                    WIFI_SSID,CAR_IP.toString().c_str(),CAR_PORT,CONTROLLER_PORT);
  for(int a=0;a<4;a++) AX_CONSOLE.printf("J%d %c GPIO%d center=%d valid=%d\n",
      a/2+1,a%2?'Y':'X',JOY_PIN[a],s.center[a],s.axisOK[a]);
  AX_CONSOLE.println("c = recalibrate MPU + joystick centers; ? = diagnostics");
  AX_CONSOLE.println("t = start joystick endpoint learning, sweep both sticks, then t = save");
  AX_CONSOLE.printf("Joystick range: %s | sweep status: %u\n",
                    s.travelLearned?"learned":"factory ADC range",s.sweepResult);
  AX_CONSOLE.println("a = grant voice movement while neutral and awake; s = stop; r = clear stop while neutral");
  AX_CONSOLE.println("h or green long release = arm/cancel one heat+gas retreat (rear path must be clear)");
  AX_CONSOLE.println("Feedback includes both wheel RPM/CPS/counts plus final motor commands.");
  AX_CONSOLE.println("UI = cycles/s, not LCD native refresh");
}
void fatal(const char* why) {
  messageBoth("START ERROR",why);
  for(;;) {
    if(consoleReady()) { AX_CONSOLE.print("START ERROR: "); AX_CONSOLE.println(why); }
    delay(1500);
  }
}
void begin() {
  AX_CONSOLE.begin(115200); delay(600);
  pinMode(ROUND_CS,OUTPUT); digitalWrite(ROUND_CS,HIGH);
  pinMode(ARM_CS,OUTPUT); digitalWrite(ARM_CS,HIGH);
  pinMode(ROUND_RST,OUTPUT); digitalWrite(ROUND_RST,HIGH);
  pinMode(ARM_RST,OUTPUT); digitalWrite(ARM_RST,HIGH);
  extraDisplays.deselect();
  SPI.begin(SPI_SCK, AX_USE_RF24 ? 2 : -1, SPI_MOSI, ROUND_CS);
#if AX_USE_RF24
  if (!controlRadio.begin(SPI, false)) AX_CONSOLE.println("RF24 init failed; control locked.");
#endif
  roundTFT.begin(DISPLAY_SPI_HZ); roundTFT.setRotation(ROUND_ROTATION);
  armTFT.init(240,280,SPI_MODE0); armTFT.setSPISpeed(DISPLAY_SPI_HZ);
  armTFT.setRotation(ARM_ROTATION); armTFT.invertDisplay(ARM_INVERT);
  if(ARM_SWAP_RED_BLUE) {
    uint8_t madctl=(ARM_ROTATION==0?0xC0:0x00)|0x08;
    armTFT.sendCommand(0x36,&madctl,1);
  }
  // Brief power-up color bars: actual visual test, NOT electronic ID detection.
  armTFT.fillScreen(0xF800); delay(180);
  armTFT.fillScreen(0x07E0); delay(180);
  armTFT.fillScreen(0x001F); delay(180);
  if(!scene.getBuffer() || !rowCanvas.getBuffer() || !armFooter.getBuffer())
    fatal("RAM BUFFER");
  sceneShadow=static_cast<uint16_t*>(std::malloc(SCENE_W*SCENE_H*2));
  if(!sceneShadow) fatal("RAM SHADOW");
  messageBoth("KEEP STILL","RELEASE BOTH JOYSTICKS");
  analogReadResolution(12);
  for(int p:JOY_PIN) { pinMode(p,INPUT); analogSetPinAttenuation(p,ADC_11db); }
  pinMode(J1_SW,INPUT_PULLUP); pinMode(J2_SW,INPUT_PULLUP);
  i2cStarted=Wire.begin(SDA_IMU,SCL_IMU,IMU_I2C_HZ);
  Wire.setTimeOut(15);
  calibrate();
  loadJoystickTravel();
  publish();
  extension.begin();
  startWiFi();
  extraDisplays.begin(DISPLAY_SPI_HZ);
  roverHud.begin(roundTFT);
  drawArmStatic();
  if(xTaskCreatePinnedToCore(controlTask,"AX_INPUT_NET",8192,nullptr,2,nullptr,INPUT_CORE_ID)!=pdPASS)
    fatal("INPUT TASK");
  if(consoleReady()) { printConsoleInfo(); consoleAnnounced=true; }
}
void run() {
  // Re-announce when the native USB monitor is opened after startup.
  if(consoleReady() && !consoleAnnounced) { printConsoleInfo(); consoleAnnounced=true; }
  if(!consoleReady()) consoleAnnounced=false;
  while(AX_CONSOLE.available()) {
    char c=static_cast<char>(AX_CONSOLE.read());
    if(c=='c'||c=='C') requestCommand('c');
    if(c=='a'||c=='A') requestCommand('a');
    if(c=='s'||c=='S') requestCommand('s');
    if(c=='r'||c=='R') requestCommand('r');
    if(c=='t'||c=='T') requestCommand('t');
    if(c=='h'||c=='H') requestCommand('h');
    if(c=='?') printConsoleInfo();
  }
  static uint32_t next=0,rateTime=0,frames=0,previousTicks=0;
  uint32_t now=millis();
  if(rateTime==0) { rateTime=now; previousTicks=snapshot().ticks; pixelsSent=0; }
  if(static_cast<int32_t>(now-next)<0) { delay(1); return; }
  next=now+UI_PERIOD_MS;
  Frame s=snapshot();
  if(!s.calibrating && now-s.stamp>250) {
    s.imuOK=false; s.driveReady=false; s.feedbackOK=false;
    s.drive=Drive(); s.fault=AX_FAULT_TIMING;
  }
  if(s.extension.received && now-s.extension.receivedAt>ax24ctrl::ExtensionTimeoutMs)
    s.extension.received=false;
  if(s.extension.diagnosticsReceived &&
     now-s.extension.diagnosticsAt>ax24ctrl::DiagnosticsTimeoutMs)
    s.extension.diagnosticsReceived=false;
  ax24ctrl::RoundRoverReadings readings{};
  readings.handX = s.tiltX;
  readings.handY = s.tiltY;
  readings.handTiltValid = s.imuOK && !s.calibrating;
  readings.roverRoll = s.extension.telemetry.rollCd / 100.0f;
  readings.roverPitch = s.extension.telemetry.pitchCd / 100.0f;
  readings.roverTiltValid = s.extension.received && (s.extension.telemetry.status & ax24::Imu);
  readings.leftRpm = s.wheelLeftRPM;
  readings.rightRpm = s.wheelRightRPM;
  readings.leftCps = s.encoderLeftCPS;
  readings.rightCps = s.encoderRightCPS;
  readings.controlLinked = s.feedbackOK && now - s.stamp <= 250;
  readings.encodersValid = readings.controlLinked && s.encoderOK;
  readings.ready = s.driveReady;
  readings.calibrating = s.calibrating || s.sweeping;
  readings.stopLocked = s.extension.manualStop;
  readings.voiceMoving = s.extension.voiceMotion;
  readings.retreatRequested = s.extension.retreatRequested;
  readings.retreatStatus = s.extension.received ? s.extension.telemetry.status : 0;
  readings.voiceAllowed = s.extension.permission;
  readings.voiceAwake = s.extension.awake;
  readings.radioControl = AX_USE_RF24;
  readings.feedbackAgeMs = s.feedbackAge;
  readings.driveCommand = zoneName(s.drive.zone);
  const uint16_t diagFlags=s.extension.diagnosticsReceived?s.extension.diagnostics.status:0;
  readings.driveSpeedMps=s.extension.diagnostics.driveSpeedCms*0.01f;
  readings.speedValid=(diagFlags & ax25::DriveSpeed)!=0;
  readings.rpmValid=(diagFlags & ax25::EncoderRpm)!=0;
  readings.trackDirectionValid=(diagFlags & ax25::EncoderDirection)!=0;
  readings.invertLeftTrack=(diagFlags & ax25::LeftEncoderReversed)!=0;
  readings.invertRightTrack=(diagFlags & ax25::RightEncoderReversed)!=0;
  roverHud.step(roundTFT, readings, now);
  static uint32_t armPaintAt=0;
  if(now-armPaintAt>=75) {
    armPaintAt=now;
    Frame armFrame=s;
    if(s.armReceived) armFrame.arm=s.roverArm;
    if(s.armReceived && !s.feedbackOK)
      for(float& velocity:armFrame.arm.velocity) velocity=0;
    paintArmScene(armFrame); paintJointRows(armFrame); paintArmFooter(armFrame);
  }
  extraDisplays.step(now,s.extension);
  frames++;
  now=millis();
  if(now-rateTime>=1000) {
    uint32_t elapsed=now-rateTime;
    displayedFPS=frames*1000/elapsed;
    uint32_t inputHz=(s.ticks-previousTicks)*1000/elapsed;
    (void)inputHz;
    rateTime=now; frames=0; pixelsSent=0; previousTicks=s.ticks;
  }
  static uint32_t serialMs=0;
  if(consoleReady() && now-serialMs>=250) {
    serialMs=now;
    const char* link = AX_USE_RF24 ? (s.feedbackOK ? "RF_OK" : "NO_RF_ACK") :
                       (!s.wifiConnected ? "NO_WIFI" : (s.feedbackOK ? "OK" : "NO_FB"));
    uint32_t age=s.feedbackAge==0xFFFFFFFFu?9999:s.feedbackAge;
    char countText[40];
    if (AX_USE_RF24) snprintf(countText, sizeof(countText), "n/a");
    else snprintf(countText, sizeof(countText), "%ld %ld",
                  static_cast<long>(s.encoderLeftCount), static_cast<long>(s.encoderRightCount));
    char wheelSpeed[48];
    if(readings.rpmValid)
      std::snprintf(wheelSpeed,sizeof(wheelSpeed),"L=%+.1f RPM R=%+.1f RPM",
                    s.wheelLeftRPM,s.wheelRightRPM);
    else std::snprintf(wheelSpeed,sizeof(wheelSpeed),"RPM needs CPR");
    AX_CONSOLE.printf(
      "CTRL LINK=%s FB=%lums RSSI=%d | ROLL=%+.1f PITCH=%+.1f DIR=%s "
      "F=%03d B=%03d L=%03d R=%03d | "
      "J1X=%+04d J1Y=%+04d J2X=%+04d J2Y=%+04d | "
      "ANG[B=%03d S=%03d E=%03d C=%03d R=%03d] | "
      "MOTOR[L=%+04d R=%+04d] | "
      "ENC[L=%+06d CPS R=%+06d CPS %s / %s] | "
      "CNT[%s] TX=%lu ACK=%lu UI=%lu\n",
      link,static_cast<unsigned long>(age),s.rssi,s.tiltX,s.tiltY,zoneName(s.drive.zone),
      static_cast<int>(std::lround(s.cmdForward*100)),
      static_cast<int>(std::lround(s.cmdBackward*100)),
      static_cast<int>(std::lround(s.cmdLeft*100)),
      static_cast<int>(std::lround(s.cmdRight*100)),
      static_cast<int>(std::lround(s.joyCmd[0]*100)),
      static_cast<int>(std::lround(s.joyCmd[1]*100)),
      static_cast<int>(std::lround(s.joyCmd[2]*100)),
      static_cast<int>(std::lround(s.joyCmd[3]*100)),
      static_cast<int>(std::lround(s.arm.angle[0])),
      static_cast<int>(std::lround(s.arm.angle[1])),
      static_cast<int>(std::lround(s.arm.angle[2])),
      static_cast<int>(std::lround(s.arm.angle[3])),
      static_cast<int>(std::lround(s.arm.angle[4])),
      static_cast<int>(std::lround(s.remoteMotorLeft)),
      static_cast<int>(std::lround(s.remoteMotorRight)),
      s.encoderLeftCPS,s.encoderRightCPS,readings.encodersValid?"OK":"NO",wheelSpeed,
      countText,
      static_cast<unsigned long>(s.txSequence),
      static_cast<unsigned long>(s.ackSequence),
      static_cast<unsigned long>(displayedFPS));
  }
  // Yield even if rendering took longer than the requested frame period.
  delay(1);
}
} // namespace axfw

void setup() { axfw::begin(); }
void loop()  { axfw::run(); }
