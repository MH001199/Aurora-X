/*
  AURORA X - ROVER / ARM ESP32-S3 v2.5 INTEGRATION + QUADRATURE ENCODERS
  ------------------------------------------------------------
  Receives live UDP commands from Controller_S3_DualHUD.
  Controls:
    - two six-wire GB37-52-class DC gearmotors with quadrature feedback
      (2 motor wires + A/B Hall encoder + encoder VCC/GND)
    - MD-AT8236-style 4-input motor driver
    - PCA9685 with 5 hobby servos
  Reads both A/B quadrature encoders for wheel speed/direction and straight-line balancing.
  Sends feedback to the controller:
    - final left/right motor command
    - calibrated wheel RPM when available, counts-per-second and accumulated counts
    - commanded angle of all 5 servos

  Target: Arduino-ESP32 core 3.x, Board = ESP32S3 Dev Module.
*/

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <math.h>
#include <string.h>
#include <driver/gpio.h>
#include "RadioV4.h"
#include "RoverOptions.h"

#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#error "Select ESP32S3 Dev Module for the rover."
#endif

#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
#define AX_LOG Serial
#else
#define AX_LOG Serial0
#endif

// ============================================================
// MOTOR DRIVER - same car-side mapping as the validated project
// ============================================================
constexpr int AN1 = 4;  // left motor input 1
constexpr int AN2 = 5;  // left motor input 2
constexpr int BN1 = 6;  // right motor input 1
constexpr int BN2 = 7;  // right motor input 2

constexpr uint32_t MOTOR_PWM_HZ = 20000;
constexpr uint8_t MOTOR_PWM_BITS = 8;
constexpr float TURN_DIRECTION = -1.0f;
constexpr float TURN_GAIN = 0.55f;
constexpr float LEFT_MOTOR_SCALE = 1.00f;
constexpr float RIGHT_MOTOR_SCALE = 1.00f;

// Physical motor direction calibration.
// User observed the LEFT wheel runs opposite to the requested direction,
// so its sign starts at -1. Keep RIGHT at +1 unless its physical direction
// proves reversed during the lifted-wheel test.
constexpr int LEFT_MOTOR_SIGN = -1;
constexpr int RIGHT_MOTOR_SIGN = +1;

// Real motors currently do not overcome static friction below about 50% raw PWM.
// Preserve the controller's 0..100% scale, but remap 10..100% logical command
// to MIN_PWM..255 so physical motion can begin from about 10% command.
constexpr float MOTOR_START_PERCENT = 10.0f;
constexpr int LEFT_MIN_PWM = 128;
constexpr int RIGHT_MIN_PWM = 128;
constexpr int MOTOR_MAX_PWM = 255;

int lastLeftPWM = 0;
int lastRightPWM = 0;

// ============================================================
// MOTOR HALL ENCODERS - 6-wire motors
// ============================================================
// Seller photo used for this wiring: green=A, yellow=B, blue=VCC, black=GND.
// If your cable batch labels A/B opposite, swap A/B physically OR flip the sign below.
constexpr int ENC_LEFT_A  = 10;
constexpr int ENC_LEFT_B  = 11;
constexpr int ENC_RIGHT_A = 12;
constexpr int ENC_RIGHT_B = 13;
constexpr int LEFT_ENCODER_SIGN  = +1;
constexpr int RIGHT_ENCODER_SIGN = +1;

// These installed motors do not have a verified pulses-per-revolution value.
// Both edges of both channels are counted; enter measured x4 counts in RoverOptions.h.
constexpr uint32_t ENCODER_SAMPLE_MS = 50;
constexpr float ENCODER_FILTER_TAU_MS = 95.0f;

// Straight-line encoder assist. Disabled while intentionally steering.
constexpr bool ENCODER_BALANCE_ENABLE = true;
constexpr float BALANCE_STEERING_WINDOW = 6.0f;  // percent steering
constexpr float BALANCE_MIN_THROTTLE = 15.0f;   // percent
constexpr float BALANCE_KP = 0.30f;              // trim % per speed-error %
constexpr float BALANCE_MAX_TRIM = 12.0f;        // maximum command correction

volatile uint32_t leftEncoderCount=0;
volatile uint32_t rightEncoderCount=0;
volatile uint8_t leftPrevAB=0;
volatile uint8_t rightPrevAB=0;
volatile uint32_t leftEncoderGlitches=0;
volatile uint32_t rightEncoderGlitches=0;
portMUX_TYPE encoderMux=portMUX_INITIALIZER_UNLOCKED;

float leftEncoderCPS=0;
float rightEncoderCPS=0;
float leftWheelRPM=0;
float rightWheelRPM=0;
bool leftEncoderSeen=false;
bool rightEncoderSeen=false;
uint32_t lastEncoderSampleMs=0;
int32_t lastLeftEncoderSample=0;
int32_t lastRightEncoderSample=0;
float lastBalanceTrim=0;

// ============================================================
// PCA9685 / SERVO ARM
// ============================================================
constexpr int PCA_SDA = 17;
constexpr int PCA_SCL = 18;
// v2.3: moved off GPIO8/9 after the original rover ESP32-S3 showed a hardware I2C fault.
// GPIO17/18 are otherwise unused in this rover pin map.
constexpr uint8_t PCA_ADDR = 0x40;
constexpr float SERVO_FREQ_HZ = 50.0f;

constexpr uint8_t SERVO_CH[5] = {0,1,2,3,4};
// Logical ordering: Base, Shoulder, Elbow, Clamp, Gripper rotation.
constexpr float JOINT_MIN[5]  = {0,0,0,0,0};
constexpr float JOINT_MAX[5]  = {180,180,180,110,180};
constexpr float JOINT_HOME[5] = {90,90,90,0,90};
constexpr float JOINT_RATE[5] = {60,45,60,120,90}; // deg/s
constexpr int JOINT_FOR_AXIS[4] = {0,4,1,2};       // J1X,J1Y,J2X,J2Y
constexpr int JOY_SIGN[4] = {1,1,1,1};

// These pulse endpoints are starting values, not mechanical calibration.
constexpr uint16_t SERVO_MIN_US[5] = {600,600,600,600,600};
constexpr uint16_t SERVO_MAX_US[5] = {2400,2400,2400,2400,2400};
constexpr bool SERVO_REVERSED[5] = {false,false,false,false,false};

float servoAngle[5] = {90,90,90,0,90};
float servoVelocity[5] = {0,0,0,0,0};
float clampTarget = 0;
bool pcaReady = false;
bool motorPwmReady = false;
uint32_t pcaWriteErrors = 0;
uint32_t pcaRecoveryAttempts = 0;
uint32_t lastPcaRecoveryMs = 0;
uint8_t pcaMode1Readback = 0;
uint8_t pcaMode2Readback = 0;
uint8_t pcaPrescaleReadback = 0;

// ============================================================
// WIFI / UDP
// ============================================================
constexpr char WIFI_SSID[] = "Aurora-Rover";
constexpr char WIFI_PASSWORD[] = "AuroraX-CHANGE-ME";
constexpr uint16_t CAR_PORT = 4210;
constexpr uint16_t CONTROLLER_PORT = 4211;
constexpr uint32_t FAILSAFE_MS = 400;

constexpr uint32_t CONTROL_MAGIC = 0x41585238; // AXR8
constexpr uint32_t FEEDBACK_MAGIC = 0x41584638; // AXF8
constexpr uint16_t PROTOCOL_VERSION = 4;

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
  int16_t motorLeft10,motorRight10;
  int16_t wheelLeftRPM10,wheelRightRPM10;
  int16_t encoderLeftCPS,encoderRightCPS;
  int32_t encoderLeftCount,encoderRightCount;
  uint16_t angle10[5];
  uint16_t clampTarget10;
  uint8_t linkOK,encoderOK;
  uint32_t roverMillis;
};

static_assert(sizeof(ControlPacket)==36,"Control packet size mismatch.");
static_assert(sizeof(FeedbackPacket)==50,"Feedback packet size mismatch.");

WiFiUDP udp;
#if AX_USE_RF24
ax24radio::RadioV4 controlRadio(47, 40);
#endif
IPAddress controllerIP;
uint32_t lastValidPacket = 0;
uint32_t lastSequence = 0;
bool controllerConnected = false;
bool haveSequence = false;

ControlPacket lastCommand{};
float lastMotorLeft = 0;
float lastMotorRight = 0;
float lastThrottle = 0;
float lastSteering = 0;
uint32_t lastArmUpdateUs = 0;

// ============================================================
// HELPERS
// ============================================================
float limitf(float v,float lo,float hi) {
  return v<lo?lo:(v>hi?hi:v);
}

float stepToward(float value,float target,float step) {
  float d=target-value;
  if(d>step) d=step;
  if(d<-step) d=-step;
  return value+d;
}

bool consoleReady() {
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  return static_cast<bool>(AX_LOG);
#else
  return true;
#endif
}

// ============================================================
// QUADRATURE ENCODER ISR / SPEED ESTIMATION
// ============================================================
int8_t IRAM_ATTR quadratureDelta(uint8_t previous,uint8_t current) {
  uint8_t t=(uint8_t)((previous<<2)|current);
  if(t==0x1 || t==0x7 || t==0xE || t==0x8) return +1;
  if(t==0x2 || t==0xB || t==0xD || t==0x4) return -1;
  if(previous==current) return 0;
  return 2; // illegal transition: usually noise or missed edge
}

void IRAM_ATTR leftEncoderISR() {
  uint8_t current=(uint8_t)((gpio_get_level((gpio_num_t)ENC_LEFT_A)<<1) |
                             gpio_get_level((gpio_num_t)ENC_LEFT_B));
  portENTER_CRITICAL_ISR(&encoderMux);
  int8_t d=quadratureDelta(leftPrevAB,current);
  leftPrevAB=current;
  if(d==2) leftEncoderGlitches++;
  else if(d) leftEncoderCount += LEFT_ENCODER_SIGN*d;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

void IRAM_ATTR rightEncoderISR() {
  uint8_t current=(uint8_t)((gpio_get_level((gpio_num_t)ENC_RIGHT_A)<<1) |
                             gpio_get_level((gpio_num_t)ENC_RIGHT_B));
  portENTER_CRITICAL_ISR(&encoderMux);
  int8_t d=quadratureDelta(rightPrevAB,current);
  rightPrevAB=current;
  if(d==2) rightEncoderGlitches++;
  else if(d) rightEncoderCount += RIGHT_ENCODER_SIGN*d;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

void readEncoderCounts(int32_t &left,int32_t &right) {
  portENTER_CRITICAL(&encoderMux);
  left=static_cast<int32_t>(leftEncoderCount);
  right=static_cast<int32_t>(rightEncoderCount);
  portEXIT_CRITICAL(&encoderMux);
}

void initEncoders() {
  pinMode(ENC_LEFT_A,INPUT);
  pinMode(ENC_LEFT_B,INPUT);
  pinMode(ENC_RIGHT_A,INPUT);
  pinMode(ENC_RIGHT_B,INPUT);

  leftPrevAB=(uint8_t)((digitalRead(ENC_LEFT_A)<<1)|digitalRead(ENC_LEFT_B));
  rightPrevAB=(uint8_t)((digitalRead(ENC_RIGHT_A)<<1)|digitalRead(ENC_RIGHT_B));

  attachInterrupt(digitalPinToInterrupt(ENC_LEFT_A),leftEncoderISR,CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_LEFT_B),leftEncoderISR,CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_RIGHT_A),rightEncoderISR,CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_RIGHT_B),rightEncoderISR,CHANGE);

  int32_t l=0,r=0;
  readEncoderCounts(l,r);
  lastLeftEncoderSample=l;
  lastRightEncoderSample=r;
  lastEncoderSampleMs=millis();
}

void updateEncoderSpeed(uint32_t now) {
  if(now-lastEncoderSampleMs<ENCODER_SAMPLE_MS) return;
  uint32_t elapsed=now-lastEncoderSampleMs;
  if(elapsed==0) return;

  int32_t l=0,r=0;
  readEncoderCounts(l,r);
  int32_t dl=static_cast<int32_t>(uint32_t(l)-uint32_t(lastLeftEncoderSample));
  int32_t dr=static_cast<int32_t>(uint32_t(r)-uint32_t(lastRightEncoderSample));
  lastLeftEncoderSample=l;
  lastRightEncoderSample=r;
  lastEncoderSampleMs=now;

  float rawLeft=(float)dl*1000.0f/(float)elapsed;
  float rawRight=(float)dr*1000.0f/(float)elapsed;
  const float alpha=elapsed/(elapsed+ENCODER_FILTER_TAU_MS);
  leftEncoderCPS += alpha*(rawLeft-leftEncoderCPS);
  rightEncoderCPS += alpha*(rawRight-rightEncoderCPS);

  if(dl!=0) leftEncoderSeen=true;
  if(dr!=0) rightEncoderSeen=true;

  if(rover24::leftRpmCalibrated)
    leftWheelRPM=leftEncoderCPS*60.0f/rover24::leftCountsPerOutputRev;
  if(rover24::rightRpmCalibrated)
    rightWheelRPM=rightEncoderCPS*60.0f/rover24::rightCountsPerOutputRev;
}

const char* wheelDirection(float cps) {
  if(cps>5.0f) return "F";
  if(cps<-5.0f) return "R";
  return "S";
}

// ============================================================
// PCA9685 - direct I2C driver
// ============================================================
bool pcaWrite8(uint8_t reg,uint8_t value) {
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission()==0;
}

bool pcaRead8(uint8_t reg,uint8_t &value) {
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(reg);
  if(Wire.endTransmission(false)!=0) return false;
  if(Wire.requestFrom(PCA_ADDR,(uint8_t)1)!=(uint8_t)1) return false;
  value=Wire.read();
  return true;
}

bool pcaSetPWM(uint8_t channel,uint16_t on,uint16_t off) {
  if(channel>15) return false;
  uint8_t reg=0x06+4*channel;
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(reg);
  Wire.write(on & 0xFF);
  Wire.write(on >> 8);
  Wire.write(off & 0xFF);
  Wire.write(off >> 8);
  return Wire.endTransmission()==0;
}

bool initPCA9685() {
  // First confirm the PCA9685 acknowledges at 0x40.
  Wire.beginTransmission(PCA_ADDR);
  if(Wire.endTransmission()!=0) return false;

  uint8_t oldMode=0;
  if(!pcaRead8(0x00,oldMode)) return false;

  // NXP sequence: enter sleep before writing PRE_SCALE.
  uint8_t sleepMode=(uint8_t)((oldMode & 0x7F) | 0x10);
  if(!pcaWrite8(0x00,sleepMode)) return false;

  uint8_t prescale=(uint8_t)lroundf(25000000.0f/(4096.0f*SERVO_FREQ_HZ)-1.0f);
  if(!pcaWrite8(0xFE,prescale)) return false;

  // Totem-pole outputs, update on STOP.
  if(!pcaWrite8(0x01,0x04)) return false;

  // Wake oscillator, preserve existing MODE1 flags, enable auto-increment.
  uint8_t wakeMode=(uint8_t)((oldMode & ~0x10) | 0x20);
  if(!pcaWrite8(0x00,wakeMode)) return false;
  delayMicroseconds(700);

  // RESTART + AI after oscillator stabilization.
  if(!pcaWrite8(0x00,(uint8_t)(wakeMode | 0x80))) return false;
  delay(2);

  // Read back key registers so Serial Monitor can prove configuration.
  if(!pcaRead8(0x00,pcaMode1Readback)) return false;
  if(!pcaRead8(0x01,pcaMode2Readback)) return false;
  if(!pcaRead8(0xFE,pcaPrescaleReadback)) return false;

  // Verify that the programmed prescale survived.
  if(pcaPrescaleReadback!=prescale) return false;

  pcaWriteErrors=0;
  return true;
}

uint16_t angleToTicks(int joint,float logicalAngle) {
  logicalAngle=limitf(logicalAngle,JOINT_MIN[joint],JOINT_MAX[joint]);
  float physical=SERVO_REVERSED[joint]?180.0f-logicalAngle:logicalAngle;
  physical=limitf(physical,0,180);
  float us=SERVO_MIN_US[joint] + (SERVO_MAX_US[joint]-SERVO_MIN_US[joint])*(physical/180.0f);
  uint16_t ticks=(uint16_t)lroundf(us*4096.0f/20000.0f);
  return constrain((int)ticks,1,4094);
}

bool writeServo(int joint) {
  if(!pcaReady) return false;

  bool ok=pcaSetPWM(
    SERVO_CH[joint],
    0,
    angleToTicks(joint,servoAngle[joint])
  );

  if(!ok) {
    pcaWriteErrors++;
    if(pcaWriteErrors>=3) pcaReady=false;
  }

  return ok;
}

bool writeAllServos() {
  if(!pcaReady) return false;

  bool ok=true;
  for(int j=0;j<5;j++) ok &= writeServo(j);
  return ok;
}

void homeArm() {
  for(int j=0;j<5;j++) {
    servoAngle[j]=JOINT_HOME[j];
    servoVelocity[j]=0;
  }

  // Updated clamp calibration: 0 deg OPEN, 110 deg CLOSED.
  clampTarget=0;
  writeAllServos();
}

void servicePCARecovery(uint32_t now) {
  if(pcaReady) return;
  if(now-lastPcaRecoveryMs<1000) return;

  lastPcaRecoveryMs=now;
  pcaRecoveryAttempts++;

  if(initPCA9685()) {
    pcaReady=true;
    pcaWriteErrors=0;
    writeAllServos();

    if(consoleReady()) {
      AX_LOG.printf(
        "PCA9685 RECOVERED MODE1=0x%02X MODE2=0x%02X PRESCALE=%u\n",
        pcaMode1Readback,
        pcaMode2Readback,
        pcaPrescaleReadback
      );
    }
  }
}

// ============================================================
// MOTOR PWM
// ============================================================
bool initMotorPWM() {
  bool ok=true;
  ok &= ledcAttach(AN1,MOTOR_PWM_HZ,MOTOR_PWM_BITS);
  ok &= ledcAttach(AN2,MOTOR_PWM_HZ,MOTOR_PWM_BITS);
  ok &= ledcAttach(BN1,MOTOR_PWM_HZ,MOTOR_PWM_BITS);
  ok &= ledcAttach(BN2,MOTOR_PWM_HZ,MOTOR_PWM_BITS);
  return ok;
}

int commandToPWM(float command,int minPWM) {
  float magnitude=fabsf(command);

  if(magnitude<MOTOR_START_PERCENT) return 0;

  float normalized=(magnitude-MOTOR_START_PERCENT)/(100.0f-MOTOR_START_PERCENT);
  normalized=limitf(normalized,0.0f,1.0f);

  int duty=minPWM+(int)lroundf(normalized*(MOTOR_MAX_PWM-minPWM));
  return constrain(duty,minPWM,MOTOR_MAX_PWM);
}

void writeMotorPair(
  int in1,
  int in2,
  float logicalCommand,
  int motorSign,
  int minPWM,
  int &lastPWM
) {
  if(!motorPwmReady) {
    lastPWM=0;
    return;
  }

  logicalCommand=limitf(logicalCommand,-100,100);
  int duty=commandToPWM(logicalCommand,minPWM);
  lastPWM=duty;

  if(duty==0) {
    ledcWrite(in1,0);
    ledcWrite(in2,0);
    return;
  }

  float electricalCommand=logicalCommand*(float)motorSign;

  if(electricalCommand>0.0f) {
    ledcWrite(in1,duty);
    ledcWrite(in2,0);
  } else {
    ledcWrite(in1,0);
    ledcWrite(in2,duty);
  }
}

void stopMotors() {
  writeMotorPair(AN1,AN2,0,LEFT_MOTOR_SIGN,LEFT_MIN_PWM,lastLeftPWM);
  writeMotorPair(BN1,BN2,0,RIGHT_MOTOR_SIGN,RIGHT_MIN_PWM,lastRightPWM);
  lastMotorLeft=lastMotorRight=0;
  lastThrottle=lastSteering=0;
  lastBalanceTrim=0;
}

void applyDrive(const ControlPacket &p) {
  if(!p.imuOK || !p.driveReady) {
    stopMotors();
    return;
  }

  float forward=p.forward1000*0.1f;   // 0..100
  float backward=p.backward1000*0.1f;
  float left=p.left1000*0.1f;
  float right=p.right1000*0.1f;

  float throttle=forward-backward;
  float steering=(right-left)*TURN_DIRECTION*TURN_GAIN;

  float motorLeft=throttle-steering;
  float motorRight=throttle+steering;

  float maximum=fmaxf(fabsf(motorLeft),fabsf(motorRight));
  if(maximum>100.0f) {
    motorLeft=motorLeft/maximum*100.0f;
    motorRight=motorRight/maximum*100.0f;
  }

  motorLeft*=LEFT_MOTOR_SCALE;
  motorRight*=RIGHT_MOTOR_SCALE;

  // Encoder straight-line assist: only when the operator is asking for
  // essentially straight travel. It compares actual wheel speeds, so it
  // compensates for different motor/load/battery behavior without fighting turns.
  lastBalanceTrim=0;
  bool sameDirection=(motorLeft>0.5f && motorRight>0.5f) ||
                     (motorLeft<-0.5f && motorRight<-0.5f);
  if(ENCODER_BALANCE_ENABLE && leftEncoderSeen && rightEncoderSeen &&
     sameDirection && fabsf(steering)<=BALANCE_STEERING_WINDOW &&
     fabsf(throttle)>=BALANCE_MIN_THROTTLE) {
    float l=fabsf(leftEncoderCPS);
    float r=fabsf(rightEncoderCPS);
    const bool enoughSamples=0.5f*(l+r)>30.0f;
    if (rover24::distanceCalibrationValid) {
      l/=rover24::leftCountsPerMetre;
      r/=rover24::rightCountsPerMetre;
    } else if (rover24::leftRpmCalibrated && rover24::rightRpmCalibrated) {
      l/=rover24::leftCountsPerOutputRev;
      r/=rover24::rightCountsPerOutputRev;
    }
    const float avg=0.5f*(l+r);
    if(enoughSamples && avg>0) {
      float errorPercent=(l-r)/avg*100.0f; // positive = left wheel faster
      lastBalanceTrim=limitf(errorPercent*BALANCE_KP,-BALANCE_MAX_TRIM,BALANCE_MAX_TRIM);
      float sign=throttle>=0?1.0f:-1.0f;
      motorLeft -= sign*lastBalanceTrim;
      motorRight += sign*lastBalanceTrim;
    }
  }

  motorLeft=limitf(motorLeft,-100,100);
  motorRight=limitf(motorRight,-100,100);

  writeMotorPair(AN1,AN2,motorLeft,LEFT_MOTOR_SIGN,LEFT_MIN_PWM,lastLeftPWM);
  writeMotorPair(BN1,BN2,motorRight,RIGHT_MOTOR_SIGN,RIGHT_MIN_PWM,lastRightPWM);

  lastThrottle=throttle;
  lastSteering=steering;
  lastMotorLeft=motorLeft;
  lastMotorRight=motorRight;
}

// ============================================================
// ARM CONTROL - velocity joystick control + clamp target
// ============================================================
void applyArm(const ControlPacket &p,uint32_t nowUs) {
  // Do not pretend the arm is moving if the PCA9685 bus is offline.
  if(!pcaReady) {
    lastArmUpdateUs=nowUs;
    for(int j=0;j<5;j++) servoVelocity[j]=0;
    return;
  }

  float dt=lastArmUpdateUs?(nowUs-lastArmUpdateUs)*0.000001f:0.02f;
  lastArmUpdateUs=nowUs;
  dt=limitf(dt,0.001f,0.06f);

  float joy[4];
  for(int i=0;i<4;i++) joy[i]=limitf(p.joy1000[i]/1000.0f,-1,1);

  for(int axis=0;axis<4;axis++) {
    int j=JOINT_FOR_AXIS[axis];
    float before=servoAngle[j];
    servoAngle[j]+=joy[axis]*JOY_SIGN[axis]*JOINT_RATE[j]*dt;
    servoAngle[j]=limitf(servoAngle[j],JOINT_MIN[j],JOINT_MAX[j]);
    servoVelocity[j]=(servoAngle[j]-before)/dt;
  }

  clampTarget=limitf(p.clampTarget10*0.1f,0,110);
  float before=servoAngle[3];
  servoAngle[3]=stepToward(servoAngle[3],clampTarget,JOINT_RATE[3]*dt);
  servoAngle[3]=limitf(servoAngle[3],0,110);
  servoVelocity[3]=(servoAngle[3]-before)/dt;

  if(!writeAllServos() && consoleReady()) {
    AX_LOG.printf("ARM PWM WRITE ERROR count=%lu\n",(unsigned long)pcaWriteErrors);
  }
}

// ============================================================
// FEEDBACK
// ============================================================
void sendFeedback(uint32_t ackSequence) {
  if(controllerIP[0]==0 && controllerIP[1]==0 && controllerIP[2]==0 && controllerIP[3]==0) return;
  FeedbackPacket fb{};
  fb.magic=FEEDBACK_MAGIC;
  fb.version=PROTOCOL_VERSION;
  fb.bytes=sizeof(fb);
  fb.ackSequence=ackSequence;
  fb.motorLeft10=(int16_t)lroundf(lastMotorLeft*10.0f);
  fb.motorRight10=(int16_t)lroundf(lastMotorRight*10.0f);
  fb.wheelLeftRPM10=(int16_t)constrain((int)lroundf(leftWheelRPM*10.0f),-32768,32767);
  fb.wheelRightRPM10=(int16_t)constrain((int)lroundf(rightWheelRPM*10.0f),-32768,32767);
  fb.encoderLeftCPS=(int16_t)constrain((int)lroundf(leftEncoderCPS),-32768,32767);
  fb.encoderRightCPS=(int16_t)constrain((int)lroundf(rightEncoderCPS),-32768,32767);
  int32_t encLeft=0,encRight=0;
  readEncoderCounts(encLeft,encRight);
  fb.encoderLeftCount=encLeft;
  fb.encoderRightCount=encRight;
  for(int j=0;j<5;j++) fb.angle10[j]=(uint16_t)lroundf(servoAngle[j]*10.0f);
  fb.clampTarget10=(uint16_t)lroundf(clampTarget*10.0f);
  fb.linkOK=controllerConnected?1:0;
  fb.encoderOK=(leftEncoderSeen && rightEncoderSeen)?1:0;
  fb.roverMillis=millis();

#if AX_USE_RF24
  controlRadio.publishFeedback(fb);
#else
  if (udp.beginPacket(controllerIP,CONTROLLER_PORT)) {
    udp.write((const uint8_t*)&fb,sizeof(fb));
    udp.endPacket();
  }
#endif
}

// ============================================================
// WIFI ACCESS POINT
// ============================================================
void setupWiFi() {
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  IPAddress localIP(192,168,4,1);
  IPAddress gateway(192,168,4,1);
  IPAddress subnet(255,255,255,0);
  WiFi.softAPConfig(localIP,gateway,subnet);
  bool ok=WiFi.softAP(WIFI_SSID,WIFI_PASSWORD);
#if AX_USE_RF24
  SPI.begin(39, 42, 41, -1);
  if (!controlRadio.begin(SPI, true)) AX_LOG.println("RF24 init failed; control locked.");
#else
  udp.begin(CAR_PORT);
#endif

  if(consoleReady()) {
    AX_LOG.println();
    AX_LOG.println(ok?"WIFI AP STARTED":"WIFI AP FAILED");
    AX_LOG.print("SSID: "); AX_LOG.println(WIFI_SSID);
    AX_LOG.print("Car IP: "); AX_LOG.println(WiFi.softAPIP());
    AX_LOG.print("UDP port: "); AX_LOG.println(CAR_PORT);
  }
}

void printConfiguration() {
  if(!consoleReady()) return;
  AX_LOG.println();
  AX_LOG.println("==============================================");
  AX_LOG.println(" AURORA X ROVER + ARM + DUAL ENCODERS v2.6-S3");
  AX_LOG.println("==============================================");
  AX_LOG.printf("Motors: AN1=%d AN2=%d BN1=%d BN2=%d | gain=%.2f turnSign=%.0f\n",
                AN1,AN2,BN1,BN2,TURN_GAIN,TURN_DIRECTION);
  AX_LOG.printf("Encoders: LEFT A/B=%d/%d RIGHT A/B=%d/%d | measured x4 counts/output-rev L=%.1f R=%.1f (0 unavailable)\n",
                ENC_LEFT_A,ENC_LEFT_B,ENC_RIGHT_A,ENC_RIGHT_B,
                rover24::leftCountsPerOutputRev,rover24::rightCountsPerOutputRev);
  AX_LOG.println("Encoder supply and A/B wire colors must match the fitted harness and 3.3 V logic limits.");
  AX_LOG.printf("Encoder seller reference: %u PPR before gearing (nominal x4 %u per motor turn); verify output counts\n",
                rover24::reportedMotorShaftPpr, rover24::nominalMotorShaftX4);
  AX_LOG.printf("Track geometry estimate only: %.0f mm / %d pitches; sprocket %d teeth, %.0f mm outside; %.1f mm/rev estimated\n",
                rover24::measuredBeltLengthMm, rover24::beltTeeth, rover24::driveSprocketTeeth,
                rover24::driveSprocketOutsideDiameterMm, rover24::estimatedBeltAdvanceMm);
  AX_LOG.printf("Loaded x4 counts/m: L=%.1f R=%.1f | voice motion calibration: %s\n",
                rover24::leftCountsPerMetre, rover24::rightCountsPerMetre,
                rover24::voiceDistancesCalibrated ? "entered" : "required");
  AX_LOG.printf("Thermal plus gas retreat: %s\n",
                rover24::thermalGasRetreatEnabled?"operator arming required":"motion disabled");
  AX_LOG.printf("PCA9685: SDA=%d SCL=%d address=0x%02X | servo channels 0..4\n",
                PCA_SDA,PCA_SCL,PCA_ADDR);
  AX_LOG.println("Arm v4 wire axes: 0=BASE 1=ROTATION 2=SHOULDER 3=ELBOW");
  AX_LOG.println("Clamp v4 targets: 110 CLOSED, 0 OPEN");
  AX_LOG.printf("Motor direction signs: LEFT=%+d RIGHT=%+d | start=%.0f%% | minPWM L/R=%d/%d\n",
                LEFT_MOTOR_SIGN,RIGHT_MOTOR_SIGN,MOTOR_START_PERCENT,LEFT_MIN_PWM,RIGHT_MIN_PWM);
  AX_LOG.println("Failsafe: 400 ms -> motors STOP and arm HOLD");
}

// ============================================================
// SETUP
// ============================================================
#include "RoverExtension.h"
rover24::Extension roverExtension;

void setup() {
  AX_LOG.begin(115200);
  delay(500);
  printConfiguration();

  motorPwmReady=initMotorPWM();
  if(!motorPwmReady) {
    if(consoleReady()) AX_LOG.println("ERROR: motor LEDC init failed");
  }
  stopMotors();
  initEncoders();
  if(consoleReady()) AX_LOG.println("ENCODER INPUTS READY (waiting for wheel motion to validate both channels)");

  if(!Wire.begin(PCA_SDA,PCA_SCL,100000)) {
    if(consoleReady()) AX_LOG.println("ERROR: rover I2C start failed");
  }
  Wire.setTimeOut(20);

  pcaReady=initPCA9685();
  if(!pcaReady) {
    if(consoleReady()) AX_LOG.println("ERROR: PCA9685 not found/config/readback failed");
  } else {
    if(consoleReady()) {
      AX_LOG.printf(
        "PCA9685 READY MODE1=0x%02X MODE2=0x%02X PRESCALE=%u\n",
        pcaMode1Readback,
        pcaMode2Readback,
        pcaPrescaleReadback
      );
    }
    homeArm();
    if(consoleReady()) {
      AX_LOG.printf(
        "ARM HOME WRITE %s | Base=%.0f Shoulder=%.0f Elbow=%.0f Clamp=%.0f Rotation=%.0f\n",
        pcaReady ? "OK" : "ERROR",
        servoAngle[0],servoAngle[1],servoAngle[2],servoAngle[3],servoAngle[4]
      );
    }
  }

  setupWiFi();
  roverExtension.begin();
  if(consoleReady()) AX_LOG.println("Waiting for controller...");
}

// ============================================================
// LOOP
// ============================================================
void loop() {
  uint32_t now=millis();
  updateEncoderSpeed(now);
  servicePCARecovery(now);
  // Hard link-loss behavior: stop the car and freeze arm angles.
  if(controllerConnected && now-lastValidPacket>FAILSAFE_MS) {
#if AX_USE_RF24
    roverExtension.serialStop(now);
#else
    stopMotors();
#endif
    controllerConnected=false;
    haveSequence=false;
    lastArmUpdateUs=0;
    if(consoleReady()) AX_LOG.println("CONNECTION LOST -> MOTORS STOP / ARM HOLD");
  }
  ControlPacket p{};
  IPAddress remote;
  bool received = false;
#if AX_USE_RF24
  received = controlRadio.receiveControl(p, CONTROL_MAGIC, PROTOCOL_VERSION);
  remote = IPAddress(192,168,4,20);
#else
  const int packetSize = udp.parsePacket();
  if (packetSize == sizeof(p)) {
    remote = udp.remoteIP();
    received = udp.read(reinterpret_cast<uint8_t*>(&p), sizeof(p)) == sizeof(p);
  } else if (packetSize > 0) {
    udp.clear();
  }
#endif
  const bool valid = received && p.magic == CONTROL_MAGIC &&
                     p.version == PROTOCOL_VERSION && p.bytes == sizeof(p);
  const bool freshCommand = valid && (!haveSequence || (int32_t)(p.sequence-lastSequence)>0);
  if (freshCommand) {
    haveSequence=true;
    lastSequence=p.sequence;
    lastCommand=p;
    controllerIP=remote;
    lastValidPacket=now;

    if (!controllerConnected) {
      controllerConnected=true;
      lastArmUpdateUs=micros();
      if (consoleReady()) AX_LOG.println("CONTROLLER CONNECTED");
    }

  }
  roverExtension.serviceBeforeDrive(now);
  if (freshCommand) {
    if (roverExtension.permitManual(p, now)) applyDrive(p);
    if (!AX_USE_RF24 || p.driveReady) applyArm(p,micros());
    else lastArmUpdateUs=micros();
    sendFeedback(p.sequence);
  }


  roverExtension.serviceTelemetry(now);
  // Detailed rover serial output: received commands, motor mix and all angles.
  static uint32_t lastPrint=0;
  if(consoleReady() && now-lastPrint>=250) {
    lastPrint=now;
    uint32_t age=controllerConnected?now-lastValidPacket:9999;
    AX_LOG.printf(
      "ROVER LINK=%s AGE=%lums RX=%lu | "
      "CMD[F=%03d B=%03d L=%03d R=%03d] THR=%+05.1f STR=%+05.1f | "
      "MOTOR[L=%+05.1f R=%+05.1f BAL=%+04.1f] PWM[L=%03d R=%03d] | "
      "PCA=%s WERR=%lu | "
      "ENC[L=%s/%+06.1fRPM/%+07.0fCPS R=%s/%+06.1fRPM/%+07.0fCPS] | "
      "JOY[J1X=%+04d J1Y=%+04d J2X=%+04d J2Y=%+04d] | "
      "ANG[B=%03d S=%03d E=%03d C=%03d R=%03d] CLAMP=%03d\n",
      controllerConnected?"OK":"LOST",(unsigned long)age,(unsigned long)lastSequence,
      (int)lroundf(lastCommand.forward1000*0.1f),
      (int)lroundf(lastCommand.backward1000*0.1f),
      (int)lroundf(lastCommand.left1000*0.1f),
      (int)lroundf(lastCommand.right1000*0.1f),
      lastThrottle,lastSteering,lastMotorLeft,lastMotorRight,lastBalanceTrim,
      lastLeftPWM,lastRightPWM,
      pcaReady?"OK":"ERR",(unsigned long)pcaWriteErrors,
      wheelDirection(leftEncoderCPS),leftWheelRPM,leftEncoderCPS,
      wheelDirection(rightEncoderCPS),rightWheelRPM,rightEncoderCPS,
      (int)lroundf(lastCommand.joy1000[0]*0.1f),
      (int)lroundf(lastCommand.joy1000[1]*0.1f),
      (int)lroundf(lastCommand.joy1000[2]*0.1f),
      (int)lroundf(lastCommand.joy1000[3]*0.1f),
      (int)lroundf(servoAngle[0]),(int)lroundf(servoAngle[1]),
      (int)lroundf(servoAngle[2]),(int)lroundf(servoAngle[3]),
      (int)lroundf(servoAngle[4]),(int)lroundf(clampTarget));

    int32_t lc=0,rc=0; readEncoderCounts(lc,rc);
    AX_LOG.printf("  ENC_COUNT[L=%ld R=%ld] GLITCH[L=%lu R=%lu]\n",
                  (long)lc,(long)rc,(unsigned long)leftEncoderGlitches,
                  (unsigned long)rightEncoderGlitches);
  }

  while(AX_LOG.available()) {
    char c=(char)AX_LOG.read();
    if(c=='?') printConfiguration();

    // Explicit diagnostics only. Keep the rover lifted before using these.
    if((c=='m'||c=='M') && !roverExtension.automationEngaged()) {
      AX_LOG.println("MOTOR TEST: LEFT then RIGHT at logical 15% (wheels must be lifted)");
      writeMotorPair(AN1,AN2,15,LEFT_MOTOR_SIGN,LEFT_MIN_PWM,lastLeftPWM);
      delay(700);
      stopMotors();
      delay(300);
      writeMotorPair(BN1,BN2,15,RIGHT_MOTOR_SIGN,RIGHT_MIN_PWM,lastRightPWM);
      delay(700);
      stopMotors();
      AX_LOG.println("MOTOR TEST COMPLETE");
    }

    if((c=='a'||c=='A') && !roverExtension.automationEngaged()) {
      if(!pcaReady) {
        AX_LOG.println("ARM TEST BLOCKED: PCA9685 OFFLINE");
      } else {
        AX_LOG.println("ARM TEST: Base +10 deg then return (make sure movement is mechanically safe)");
        float old=servoAngle[0];
        servoAngle[0]=limitf(old+10,JOINT_MIN[0],JOINT_MAX[0]);
        writeServo(0);
        delay(600);
        servoAngle[0]=old;
        writeServo(0);
        AX_LOG.println("ARM TEST COMPLETE");
      }
    }
    if(c=='s'||c=='S') {
      roverExtension.serialStop(millis());
      if(consoleReady()) AX_LOG.println("MANUAL SERIAL STOP -> MOTORS ZERO");
    }
  }

  delay(2);
}
