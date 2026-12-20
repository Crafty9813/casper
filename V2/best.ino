#include <Servo.h>
#include <math.h>
#include <LiquidCrystal.h>

LiquidCrystal lcd(39, 38, 40, 41, 42, 43);
//#include <NewPing.h>

//#define trig_pin 2
//#define echo_pin 3

//NewPing sonar(trig_pin, echo_pin, 400);

Servo abFL;
Servo hipFL;
Servo kneeFL;

Servo abFR;
Servo hipFR;
Servo kneeFR;

Servo abBL;
Servo hipBL;
Servo kneeBL;

Servo abBR;
Servo hipBR;
Servo kneeBR;

#define joy_translate 18
#define joy_turn 19
#define joy_strafe 20
#define joy_mode 21
#define joy_crouch 2

// Offsets for forwards and turning
float hipOffsetF = 50; // 60
float kneeOffsetF = 10; // 20

// Offsets for backwards
float hipOffsetB = 45;
float kneeOffsetB = 20;

// Offsets for strafing
float hipOffsetS = 40;
float kneeOffsetS = 45;

float currHipOffset = 50;
float currKneeOffset = 10;

// Unit: mm
const float l1 = 143.0; // Femur length
const float l2 = 130.0; // Tibia length

const float r2d = 57.2957795; // Rad to deg

float timeStep = 0.0;
float stepSpeed;

float ellipseWidth; // Step length
float ellipseHeight; // How high foot lifts

const float startX = 0.0; // Center X
const float startZ = -150.0;

volatile uint32_t throttleStart = 0;
volatile int throttlePulse = 1500;

volatile uint32_t turnStart = 0;
volatile int turnPulse = 1500;

volatile uint32_t strafeStart = 0;
volatile int strafePulse = 1500;

volatile uint32_t modeStart = 0;
volatile int modePulse = 1000;

volatile uint32_t crouchStart = 0;
volatile int crouchPulse = 1000;

float filteredCrouch = 1000;

float crouchAmount = 0.0f; // 0 = normal height, 1 = fully crouched

const float crouchDepth = 50.0f;    // How far the legs fold at full stick (mm)
const float crouchMinLift = 20.0f;  // Minimum foot lift while walking crouched (mm)
const float crouchMinPulse = 1030.0f; // Just above 1000 so stick jitter doesn't cause crouching
const float crouchMaxPulse = 2000.0f;
const float crouchSpeed = 2.0f;     // Max change per second (2 = full crouch in 0.5 s)

// Foot position that puts every servo at 90 degrees (normal standing pose)
// Only valid with hipOffsetF = 50 and kneeOffsetF = 10
const float standX = -20.66f;
const float standZ = -174.54f;
const float standHipOffset = 50.0f;
const float standKneeOffset = 10.0f;

// Gait easing: starting, stopping and changing direction blend over about 3x this time
const float gaitEaseTime = 0.1f; // Seconds

// Current (eased) gait shape. Leg order: FL, FR, BL, BR
float strideNow[4] = {0, 0, 0, 0};  // + = forward, - = backward
float latAmpNow[4] = {0, 0, 0, 0};  // Sideways swing (mm)
float latPoseNow[4] = {0, 0, 0, 0}; // Fixed sideways offset for pose mode (mm)
float liftNow = 0.0f;
float baseXNow = standX;
float baseZNow = standZ;

// Change to -1 if the robot strafes or turns on the spot the wrong way
const float strafeSign = 1.0f;
const float turnSign = 1.0f;

const int servoDeadband = 4; // Microseconds, about 0.4 degrees

float filteredThrottle = 1500;
float filteredTurn = 1500;
float filteredStrafe = 1500;
float filteredMode = 1000;

float PHASE_FL = 0.0;
float PHASE_FR = PI;
float PHASE_BR = 0.0;
float PHASE_BL = PI;

const float swingPhase = PI;

// Last pulse sent to each servo in microseconds (0 = nothing sent yet)
int lastAbFL = 0;
int lastHipFL = 0;
int lastKneeFL = 0;

int lastAbFR = 0;
int lastHipFR = 0;
int lastKneeFR = 0;

int lastAbBL = 0;
int lastHipBL = 0;
int lastKneeBL = 0;

int lastAbBR = 0;
int lastHipBR = 0;
int lastKneeBR = 0;

void setup() {
  lcd.begin(16, 2);
  lcd.setCursor(0, 0);
  lcd.print("Casper V2! :D");
  lcd.setCursor(0, 1);
  lcd.print("By Jonathan Li");
  //Serial.begin(115200);

  abFL.attach(10);
  hipFL.attach(9);
  kneeFL.attach(8);

  abFR.attach(22);
  hipFR.attach(23);
  kneeFR.attach(24);

  abBR.attach(51);
  hipBR.attach(52);
  kneeBR.attach(53);

  abBL.attach(13);
  hipBL.attach(12);
  kneeBL.attach(11);

  pinMode(joy_translate, INPUT);
  pinMode(joy_turn, INPUT);
  pinMode(joy_strafe, INPUT);
  pinMode(joy_mode, INPUT);

  pinMode(joy_crouch, INPUT);

  attachInterrupt(digitalPinToInterrupt(joy_translate), throttleISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(joy_turn), steeringISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(joy_strafe), strafeISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(joy_mode), modeISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(joy_crouch), crouchISR, CHANGE);
  
}

static uint32_t prevTime = micros();
//unsigned long obsModeUntil = 0;

void loop() {
  //Serial.println(sonar.ping_cm());
  uint32_t now = micros();
  float dt = (now - prevTime) / 1000000.0f; // Time elapsed
  prevTime = now;

  if (dt > 0.02f) dt = 0.02f;
  
  noInterrupts();
  int rawThrottle = throttlePulse;
  int rawTurn = turnPulse;
  int rawStrafe = strafePulse;
  int rawMode = modePulse;
  int rawCrouch = crouchPulse;
  interrupts();

  // LPFs for joysticks
  filteredThrottle = 0.9 * filteredThrottle + 0.1 * rawThrottle;
  int t = (int)filteredThrottle;
  float throttleMag = abs(t - 1500);
  throttleMag = max(0.0f, throttleMag - 50.0f);

  filteredTurn = 0.9 * filteredTurn + 0.1 * rawTurn;
  int turn = (int)filteredTurn;

  filteredStrafe = 0.9 * filteredStrafe + 0.1 * rawStrafe;
  int strafe = (int)filteredStrafe;
  float strafeMag = abs(strafe - 1500);
  strafeMag = max(0.0f, strafeMag - 150.0f);

  filteredMode = 0.9 * filteredMode + 0.1 * rawMode;
  int mode = (int)filteredMode;

  filteredCrouch = 0.9f * filteredCrouch + 0.1f * rawCrouch;

  // Linear: stick position maps directly to crouch height
  float crouchTarget = (filteredCrouch - crouchMinPulse) / (crouchMaxPulse - crouchMinPulse);
  crouchTarget = constrain(crouchTarget, 0.0f, 1.0f);

  // Limit how fast the height can change
  float crouchChange = crouchSpeed * dt;
  float crouchError = crouchTarget - crouchAmount;
  crouchAmount += constrain(crouchError, -crouchChange, crouchChange);

  bool backward = (t > 1550);
  bool forward = (t < 1450);
  bool turnRight = (turn < 1400);
  bool turnLeft = (turn > 1600);
  bool strafeLeft = (strafe < 1350);
  bool strafeRight = (strafe > 1650);
  bool poseMode = mode > 1500;
  //bool obsDetected = sonar.ping_cm() < 40;

  //if (obsDetected) {
  //  obsModeUntil = millis() + 10000;
  //}

  //bool obsMode = millis() < obsModeUntil;

  // Gait shape to ease towards. Defaults = standing still
  float strideTarget[4] = {0, 0, 0, 0};
  float latAmpTarget[4] = {0, 0, 0, 0};
  float latPoseTarget[4] = {0, 0, 0, 0};
  float liftTarget = 0.0f;
  float baseXTarget = standX;
  float baseZTarget = standZ;
  float hipTarget = standHipOffset;
  float kneeTarget = standKneeOffset;

  if (forward || backward || turnLeft || turnRight || strafeLeft || strafeRight) {
    // Speed logic for forward and backward
    if (forward || backward) {
      if (forward) {
        stepSpeed = 1.5f + (throttleMag / 450.0f) * 2.0f;
      } else {
        stepSpeed = 1.5f + (throttleMag / 450.0f) * 2.0f;
      }
    } else if (strafeLeft || strafeRight) {
      stepSpeed = 1.5f + (strafeMag / 350.0f) * 2.0f;
    }
    
    stepSpeed = constrain(stepSpeed, 1.5f, 3.5f);

    /*
    if (!poseMode) {
      timeStep += stepSpeed * TWO_PI * dt;

      if (timeStep >= TWO_PI) timeStep -= TWO_PI;
    }*/

    if (!poseMode && (forward || backward || turnLeft || turnRight || strafeLeft || strafeRight)) {
      timeStep += stepSpeed * TWO_PI * dt;

      if (timeStep >= TWO_PI) timeStep -= TWO_PI;
    }

    PHASE_FL = 0.0;
    PHASE_FR = PI;
    PHASE_BR = 0.0;
    PHASE_BL = PI;

    // Direction multipliers
    // +1 = forward gait
    // -1 = backward gait
    int dirFL = 0;
    int dirFR = 0;
    int dirBL = 0;
    int dirBR = 0;

    ellipseHeight = 90;
    ellipseWidth = 90;

    float strideFL = 1;
    float strideFR = 1;
    float strideBL = 1;
    float strideBR = 1;

    float latFL = 0;
    float latFR = 0;
    float latBL = 0;
    float latBR = 0;

    int moveDir = 0;
    if (forward) moveDir = 1;
    if (backward) moveDir = -1;

    dirFL = dirFR = dirBL = dirBR = moveDir;

    if (moveDir != 0 && (turnLeft || turnRight)) {
      float innerStride = 0.5;
      float outerStride = 1;

      bool leftInner;

      if (moveDir > 0) {
        // Forward
        leftInner = turnRight;
      } else {
        // Backward (steering reverses)
        leftInner = turnLeft;
      }

      strideFL = strideBL = leftInner ? innerStride : outerStride;
      strideFR = strideBR = leftInner ? outerStride : innerStride;
    }
    
    if (strafeLeft || strafeRight) {
      float strafeDir = strafeSign * (strafeLeft ? -1.0f : 1.0f);
      ellipseHeight = 35;

      latFL = strafeDir * 25.0;
      latFR = strafeDir * 25.0;
      latBL = strafeDir * 25.0;
      latBR = strafeDir * 25.0;
    }

    if (moveDir == 0 && (turnLeft || turnRight)) {
      float turnDir = turnSign * (turnLeft ? -1.0f : 1.0f);
      float amp = 30.0f;
      stepSpeed = 2;
      //ellipseHeight = 20;

      latFL = -turnDir * amp;
      latBL = turnDir * amp;
      latFR = -turnDir * amp;
      latBR = turnDir * amp;
    }

    /*
    if (obsMode) {
      ellipseHeight = 150;
      ellipseWidth = 50;
      stepSpeed = 4;
      PHASE_FL = 0.0;
      PHASE_BR = 0.5 * PI;
      PHASE_FR = PI;
      PHASE_BL = 1.5 * PI;
    }*/

    if (poseMode) {
      float yawPose = 45.0f;

      if (turnLeft) {
        latFL =  yawPose;
        latFR =  yawPose;

        latBL = -yawPose;
        latBR = -yawPose;
      }
      else if (turnRight) {
        latFL = -yawPose;
        latFR = -yawPose;

        latBL =  yawPose;
        latBR =  yawPose;
      }
    }

    /*
    if (forward || turnLeft || turnRight) {
      currHipOffset = hipOffsetF;
      currKneeOffset = kneeOffsetF;
    } else if (backward) {
      currHipOffset = hipOffsetB;
      currKneeOffset = kneeOffsetB;
    } else { // For strafing
      currHipOffset = hipOffsetS;
      currKneeOffset = kneeOffsetS;
    }*/

    if (forward || backward || turnLeft || turnRight || (!strafeLeft && !strafeRight)) {
      hipTarget = backward ? hipOffsetB : hipOffsetF;
      kneeTarget = backward ? kneeOffsetB : kneeOffsetF;
    } else {
      hipTarget = hipOffsetS;
      kneeTarget = kneeOffsetS;
    }

    // Legs are already partly folded when crouched, so lift less to stay in range
    ellipseHeight = max(crouchMinLift, ellipseHeight - crouchDepth * crouchAmount);

    liftTarget = ellipseHeight;
    baseXTarget = startX;
    baseZTarget = startZ;

    strideTarget[0] = dirFL * strideFL;
    strideTarget[1] = dirFR * strideFR;
    strideTarget[2] = dirBL * strideBL;
    strideTarget[3] = dirBR * strideBR;

    // Turning in pose mode holds a fixed twist, everything else swings with the gait
    float* lat = (poseMode && (turnLeft || turnRight)) ? latPoseTarget : latAmpTarget;
    lat[0] = latFL;
    lat[1] = latFR;
    lat[2] = latBL;
    lat[3] = latBR;
  }
  else if (!poseMode && liftNow > 1.0f) {
    // Keep stepping while the gait fades out
    timeStep += stepSpeed * TWO_PI * dt;

    if (timeStep >= TWO_PI) timeStep -= TWO_PI;
  }

  // Ease the gait shape towards its target
  float ease = 1.0f - exp(-dt / gaitEaseTime);

  for (int i = 0; i < 4; i++) {
    strideNow[i] += (strideTarget[i] - strideNow[i]) * ease;
    latAmpNow[i] += (latAmpTarget[i] - latAmpNow[i]) * ease;
    latPoseNow[i] += (latPoseTarget[i] - latPoseNow[i]) * ease;
  }

  liftNow += (liftTarget - liftNow) * ease;
  baseXNow += (baseXTarget - baseXNow) * ease;
  baseZNow += (baseZTarget - baseZNow) * ease;
  currHipOffset += (hipTarget - currHipOffset) * ease;
  currKneeOffset += (kneeTarget - currKneeOffset) * ease;

  moveLeg(abFL, hipFL, kneeFL, timeStep + PHASE_FL, 0);
  moveLeg(abFR, hipFR, kneeFR, timeStep + PHASE_FR, 1);
  moveLeg(abBL, hipBL, kneeBL, timeStep + PHASE_BL, 2);
  moveLeg(abBR, hipBR, kneeBR, timeStep + PHASE_BR, 3);
}

// Same angle scale as Servo.write(), but with fractions of a degree
void writeServoSmooth(Servo& s, float angle, int& lastPulse) {
  angle = constrain(angle, 0.0f, 180.0f);
  int pulse = 544.0f + angle * (2400.0f - 544.0f) / 180.0f + 0.5f;

  if (abs(pulse - lastPulse) >= servoDeadband) {
    s.writeMicroseconds(pulse);
    lastPulse = pulse;
  }
}

void moveLeg(Servo& abd, Servo& hip, Servo& knee, float phase, int leg) {
  float phaseNorm = fmod(phase, 2 * PI);

  float path; // Foot position along its stroke, -0.5 to 0.5
  float z;

  if (phaseNorm < swingPhase) {
    float t = phaseNorm / swingPhase;

    // Swing: foot leaves and lands already moving at ground speed, so it doesn't scuff
    path = -0.5f - t + 6.0f * t * t - 4.0f * t * t * t;

    // Lift: vertical speed is zero at lift-off and touchdown, so it doesn't stomp
    z = baseZNow - liftNow * 0.5f * (1.0f - cos(2.0f * PI * t));

  }
  else {
    float t = (phaseNorm - swingPhase) / (2 * PI - swingPhase);

    // Stance: push back across the ground at a steady speed
    path = 0.5f - t;

    z = baseZNow;
  }

  // Crouch: more negative z folds the leg on this robot (same direction as foot lift)
  z -= crouchDepth * crouchAmount;

  // Forward/back and sideways use the same stroke
  float x = baseXNow + ellipseWidth * strideNow[leg] * path;
  float y = 2.0f * latAmpNow[leg] * path + latPoseNow[leg];

  writeLeg(abd, hip, knee, x, y, z, currHipOffset, currKneeOffset);
}

// Moves one foot to (x, y, z) using IK
void writeLeg(Servo& abd, Servo& hip, Servo& knee, float x, float y, float z, float hipOffset, float kneeOffset) {
  // Abduction angle
  float abdAngle = atan2(y, -z) * r2d;

  // Project into leg plane
  float zProj = sqrt(y*y + z*z);

  // IK
  float L = sqrt(x*x + zProj * zProj);
  L = constrain(L, 10, l1 + l2 - 5);

  float val = (sq(l1) + sq(l2) - sq(L)) / (2 * l1 * l2);
  val = constrain(val, -1, 1);
  float A = acos(val);

  float B = acos((sq(l1) + sq(L) - sq(l2)) / (2 * l1 * L)) + atan2(x, zProj);

  float kneeAngle = A * r2d;
  float hipAngle  = B * r2d;

  float abCmd = 90 + abdAngle;
  float hipCmd = 180 - (hipAngle + hipOffset);
  float kneeCmd = kneeAngle + kneeOffset;

  int* lastAb;
  int* lastHip;
  int* lastKnee;

  if (&hip == &hipFL) {
    lastAb = &lastAbFL;
    lastHip = &lastHipFL;
    lastKnee = &lastKneeFL;
  }
  else if (&hip == &hipFR) {
    lastAb = &lastAbFR;
    lastHip = &lastHipFR;
    lastKnee = &lastKneeFR;
  }
  else if (&hip == &hipBL) {
    lastAb = &lastAbBL;
    lastHip = &lastHipBL;
    lastKnee = &lastKneeBL;
  }
  else {
    lastAb = &lastAbBR;
    lastHip = &lastHipBR;
    lastKnee = &lastKneeBR;
  }

  writeServoSmooth(abd, abCmd, *lastAb);
  writeServoSmooth(hip, hipCmd, *lastHip);
  writeServoSmooth(knee, kneeCmd, *lastKnee);
}

void throttleISR() {
  if (digitalRead(joy_translate) == HIGH) {
    throttleStart = micros();
  } else {
    throttlePulse = micros() - throttleStart;
  }
}

void steeringISR() {
  if (digitalRead(joy_turn) == HIGH) {
    turnStart = micros();
  } else {
    turnPulse = micros() - turnStart;
  }
}

void strafeISR() {
  if (digitalRead(joy_strafe) == HIGH) {
    strafeStart = micros();
  } else {
    strafePulse = micros() - strafeStart;
  }
}

void modeISR() {
  if (digitalRead(joy_mode) == HIGH) {
    modeStart = micros();
  } else {
    modePulse = micros() - modeStart;
  }
}

void crouchISR() {
  if (digitalRead(joy_crouch) == HIGH) {
    crouchStart = micros();
  } else {
    crouchPulse = micros() - crouchStart;
  }
}
