// Rotary Stewart platform -- Arduino Uno R3, six DFRobot SER0046 servos.
// No IMU required. Serial Monitor: 115200 baud, Newline.
// DEMO is a provisional small-motion test using the verified unloaded direction mask.
// Requires physical near-neutral assembly, support and clear linkages. No measured feedback.
// V7: coordinated Cartesian neutral teaching and EEPROM pose reference.
// Pose commands are offsets in base XYZ and the original CAD roll/pitch/yaw coordinate convention.
// SYNC ON enables pose telemetry and a 2.5 s host heartbeat watchdog.
// Packet T,kind,frame,6 pose integer milli-units,6 applied pulse widths.
// Packet G,shift,radius,rod,neutralZ in integer micromillimeters (mm*1000).
// Hard quick-mode pulse range 1375..1625 us (nominal +/-16.875 horn degrees).
// STOP holds; OFF releases torque. No hardware collision/position feedback.
// Flipped mount: 180 degrees about outward shaft direction in existing pockets.
// Original SER0037 STEP mount-hole midpoint to shaft = 5.1 mm; estimate shift=10.2 mm.
// GEOM shift radius rod z (mm) enters measured/symmetric geometry; CONFIRM only after verification.
// Horn angle convention: positive raises tip around new neutral; signed CAL slope is measured.
// Keep rods disconnected during TEST; support the plate before OFF.
// Servo pulse is a position command, NOT measured position.
// Upload with the external servo supply OFF.
#include <Servo.h>
#include <EEPROM.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

const byte N = 6;
const byte PIN[N] = {9, 3, 5, 11, 6, 10};
const int TEST_MIN = 1300, TEST_MAX = 1700;
const int PULSE_MIN = 500, PULSE_MAX = 2500;
const float RAD = 0.01745329252f;
const float DEG = 57.29577951f;
float shaftShift = 10.2f; // provisional estimate from old motor CAD, not measured SER0046
float hornRadius = 22.0f; // old CAD effective ball-center radius (20 mm mounting hole)
float rodLength = 110.5f; // old CAD ball-center span
float neutralZ = 115.552f;
const float HARD_HORN_LIMIT = 25.0f; // commissioning limit, degrees from CAD
const float POSE_LIMIT[N] = {7, 7, 6, 4, 4, 5.3}; // mm, mm, mm, deg, deg, deg
const float STEP_LIMIT[N] = {0.20, 0.20, 0.20, 0.12, 0.12, 0.12};
const unsigned long STEP_MS = 50; // coordinated pose increments
const int MAX_PULSE_STEP = 12;

struct Vec { float x, y, z; };
const Vec OLD_CENTER[N] = {
  {87.390892, 25.138346, 18.9}, {-21.925, 88.251905, 18.9},
  {-65.465892, 63.113560, 18.9}, {-65.465892, -63.113560, 18.9},
  {-21.925, -88.251905, 18.9}, {87.390892, -25.138346, 18.9}
};
const Vec AXIS[N] = {
  {.866025404, .5, 0}, {0, 1, 0}, {-.866025404, .5, 0},
  {-.866025404, -.5, 0}, {0, -1, 0}, {.866025404, -.5, 0}
};
const Vec LOWER_CAD[N] = {
  {95.447787, 11.183395, 33.878177}, {-40.704909, 88.251905, 30.359277},
  {-56.974657, 77.820810, 32.885553}, {-56.974657, -77.820810, 32.885553},
  {-40.704909, -88.251905, 30.359277}, {95.447787, -11.183395, 33.878177}
};
const Vec TOP_OFFSET[N] = {
  {49.737591, 72.919873, -4.593634}, {38.340857, 79.5, -4.686786},
  {-87.955849, 6.580127, -5.719079}, {-87.955849, -6.580127, -5.719079},
  {38.340857, -79.5, -4.686786}, {49.737591, -72.919873, -4.593634}
};
Vec TOP_NEUTRAL = {-3.863, 0, 115.552};
Vec CENTER[N];
const int8_t SHIFT_SIGN[N] = {1,-1,1,-1,1,-1};

struct Calibration { int neutral; float usPerDeg; int lo, hi; };
// EDIT after measuring each motor. Zero slope = uncalibrated, ARM blocked.
// Positive slope means raising the horn tip near neutral requires a greater pulse.
// Do not transfer the demo's provisional alternating mask blindly into CAL.
// Nominal magnitude 2000/270=7.407 us/deg; actual signed slope must be measured.
Calibration cal[N] = {
  {1500, 0, 1300, 1700}, {1500, 0, 1300, 1700},
  {1500, 0, 1300, 1700}, {1500, 0, 1300, 1700},
  {1500, 0, 1300, 1700}, {1500, 0, 1300, 1700}
};

Servo motors[N];
Vec U[N], V[N];
float branch[N];
enum Mode { DISABLED, BENCH, PLATFORM };
Mode mode = DISABLED;
int selected = -1;
int benchPulse = 1500;
bool geometryConfirmed = false;
bool geometryEntered = false;
bool geometryValid = false;
float currentPose[N] = {0}, startPose[N] = {0}, targetPose[N] = {0};
int lastPulse[N] = {1500,1500,1500,1500,1500,1500};
unsigned int steps = 0, stepNo = 0;
// Quick demo session (assumed calibration is never persisted).
bool quickMode = false, demoRunning = false;
byte demoIndex = 0;
byte demoLevel = 4; // default: expanded commissioning demo
unsigned long demoDwellStart = 0;
const byte DEMO_COUNT = 22;
const int DEMO_LOW = 1375, DEMO_HIGH = 1625;
const int TRIM_LOW = 1450, TRIM_HIGH = 1550;
// Retain any V6 electrical baseline record, but never adjust servos individually.
int neutralPulse[N] = {1500,1500,1500,1500,1500,1500};
const float TRIM_POSE_LIMIT[N]={5,5,5,3,3,3};
float poseReference[N]={0}, poseTrimTarget[N]={0};
bool trimMode=false, trimCancelPending=false, poseTrimPending=false;
float showScale=1.0f, demoScale=1.0f;
bool showRunning = false;
unsigned int showFrame = 0;
unsigned int showPeriod = 80; // frames per nominal sinusoid cycle
unsigned long showTick = 0;
bool syncEnabled = false;
unsigned long syncLastPing = 0;
const unsigned long SYNC_TIMEOUT_MS = 2500;
const unsigned int SHOW_SEG = 200, SHOW_FADE = 35, SHOW_FRAMES = 1000;
const unsigned long SHOW_MS = 25;
const int SHOW_MAX_PULSE_STEP = 14;
const float DEMO_UDP = 2000.0f / 270.0f;
const int8_t DEMO_SIGN[N] = {1,-1,1,-1,1,-1};
Calibration savedCal[N];
unsigned long tick = 0;
char line[112];
byte used = 0;
bool overflow = false;

// Store a small tagged/checksummed record at the end of the Uno EEPROM.
struct NeutralRecord { uint16_t magic; uint16_t pulse[6]; uint16_t checksum; };
const uint16_t NEUTRAL_MAGIC=0x6D06;
uint16_t neutralChecksum(const uint16_t *pulse) {
  uint16_t h=0x51B7;
  for(byte i=0;i<N;i++) h=(uint16_t)((h<<5)|(h>>11))^pulse[i];
  return h ^ NEUTRAL_MAGIC;
}
void loadNeutral() {
  NeutralRecord r;
  EEPROM.get(EEPROM.length()-sizeof(r),r);
  bool valid=(r.magic==NEUTRAL_MAGIC && r.checksum==neutralChecksum(r.pulse));
  for(byte i=0;i<N;i++) if(r.pulse[i]<TRIM_LOW || r.pulse[i]>TRIM_HIGH) valid=false;
  if(valid) for(byte i=0;i<N;i++) neutralPulse[i]=(int)r.pulse[i];
}
// Separate record preserves any electrical baseline saved by V6.
struct PoseRecord { uint16_t magic; uint16_t encoded[6]; uint16_t checksum; };
const uint16_t POSE_MAGIC=0x6D07;
void loadPoseReference() {
  PoseRecord r;
  EEPROM.get(EEPROM.length()-sizeof(NeutralRecord)-sizeof(r),r);
  bool ok=(r.magic==POSE_MAGIC && r.checksum==(neutralChecksum(r.encoded)^POSE_MAGIC));
  float p[N];
  for(byte i=0;i<N;i++){
    p[i]=(int16_t)r.encoded[i]/1000.0f;
    if(fabs(p[i])>POSE_LIMIT[i]) ok=false;
  }
  if(ok) memcpy(poseReference,p,sizeof(p));
}
void persistPoseReference() {
  PoseRecord r; r.magic=POSE_MAGIC;
  for(byte i=0;i<N;i++) r.encoded[i]=(uint16_t)(int16_t)lround(poseReference[i]*1000.0f);
  r.checksum=neutralChecksum(r.encoded)^POSE_MAGIC;
  EEPROM.put(EEPROM.length()-sizeof(NeutralRecord)-sizeof(r),r);
}
void applyQuickCalibration() {
  for(byte i=0;i<N;i++) cal[i]={neutralPulse[i],DEMO_SIGN[i]*DEMO_UDP,DEMO_LOW,DEMO_HIGH};
}
bool trimMoving() {return trimMode && (steps || poseTrimPending);}
void absolutePose(const float *relative,float *absolute) {
  for(byte i=0;i<N;i++) absolute[i]=poseReference[i]+relative[i];
}

Vec add(Vec a, Vec b) { return {a.x+b.x,a.y+b.y,a.z+b.z}; }
Vec sub(Vec a, Vec b) { return {a.x-b.x,a.y-b.y,a.z-b.z}; }
Vec scale(Vec a, float k) { return {a.x*k,a.y*k,a.z*k}; }
float dot(Vec a, Vec b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
Vec cross(Vec a, Vec b) {
  return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};
}

float wrapDeg(float x) {
  while(x>180) x-=360; while(x< -180) x+=360; return x;
}

bool buildGeometry() {
  TOP_NEUTRAL.z=neutralZ;
  geometryValid=false;
  for(byte i=0;i<N;i++) {
    // +tangent is CCW around base, not servo electrical direction.
    Vec t=cross({0,0,1},AXIS[i]);
    CENTER[i]=add(OLD_CENTER[i],scale(t,shaftShift*SHIFT_SIGN[i]));
    Vec u=sub(LOWER_CAD[i],OLD_CENTER[i]);
    u=sub(u,scale(AXIS[i],dot(u,AXIS[i])));
    float mag=sqrt(dot(u,u));
    if(mag<1e-4f) return false;
    u=scale(u,hornRadius/mag);
    Vec v=cross(AXIS[i],u);
    Vec d=sub(add(TOP_NEUTRAL,TOP_OFFSET[i]),CENTER[i]);
    float a=dot(d,u), b=dot(d,v);
    float rhs=0.5f*(dot(d,d)+dot(u,u)-rodLength*rodLength);
    float amp=sqrt(a*a+b*b);
    if(amp<1e-4f || fabs(rhs)>=0.995f*amp) return false;
    float h=atan2(b,a)*DEG, c=acos(rhs/amp)*DEG;
    float th1=wrapDeg(h+c), th2=wrapDeg(h-c);
    // Of the two neutral closure roots, choose the one nearest the old horn direction.
    float th=(fabs(th1)<fabs(th2)?th1:th2)*RAD;
    U[i]=add(scale(u,cos(th)),scale(v,sin(th)));
    V[i]=cross(AXIS[i],U[i]);
    // Positive modeled angle raises the tip near neutral on BOTH mirrored groups.
    if(fabs(V[i].z)<0.05f*hornRadius) return false;
    if(V[i].z<0) V[i]=scale(V[i],-1);
    branch[i]=(dot(d,V[i])>0)?-1.0f:1.0f;
  }
  geometryValid=true;
  return true;
}

bool inPoseBox(const float *p) {
  for (byte i=0;i<N;i++)
    if (!isfinite(p[i]) || fabs(p[i])>POSE_LIMIT[i]+0.00001f) return false;
  return true;
}

// Solve rod closure a*cos(theta)+b*sin(theta)=rhs.
// Fixed branch matches the CAD neutral. Reject close to branch singularities.
// Rotation is Rz(yaw)*Ry(pitch)*Rx(roll), relative to exported top orientation.
bool solveIK(const float *p, float *angle) {
  if (!geometryValid || !inPoseBox(p)) return false;
  // Cartesian offsets are from the user-taught pose, but the IK always
  // solves the original CAD geometry at the corresponding absolute pose.
  float absPose[N]; absolutePose(p,absPose);
  if (!inPoseBox(absPose)) return false;
  float sx=sin(absPose[3]*RAD), cx=cos(absPose[3]*RAD);
  float sy=sin(absPose[4]*RAD), cy=cos(absPose[4]*RAD);
  float sz=sin(absPose[5]*RAD), cz=cos(absPose[5]*RAD);
  Vec position=add(TOP_NEUTRAL,{absPose[0],absPose[1],absPose[2]});
  for (byte i=0;i<N;i++) {
    Vec t=TOP_OFFSET[i];
    Vec r={t.x,cx*t.y-sx*t.z,sx*t.y+cx*t.z};
    Vec q={cy*r.x+sy*r.z,r.y,-sy*r.x+cy*r.z};
    Vec rotated={cz*q.x-sz*q.y,sz*q.x+cz*q.y,q.z};
    Vec d=sub(add(position,rotated),CENTER[i]);
    float a=dot(d,U[i]), b=dot(d,V[i]);
    float rhs=0.5f*(dot(d,d)+dot(U[i],U[i])-rodLength*rodLength);
    float amp=sqrt(a*a+b*b);
    if (amp<1e-4f || fabs(rhs)>=0.995f*amp) return false;
    float th=(atan2(b,a)+branch[i]*acos(rhs/amp))*DEG;
    while (th>180) th-=360;
    while (th< -180) th+=360;
    if (!isfinite(th) || fabs(th)>HARD_HORN_LIMIT) return false;
    angle[i]=th;
  }
  return true;
}

bool validCal(byte i) {
  Calibration c=cal[i];
  return isfinite(c.usPerDeg) && fabs(c.usPerDeg)>=3 &&
         fabs(c.usPerDeg)<=15 && c.lo>=TEST_MIN && c.hi<=TEST_MAX &&
         c.lo<c.neutral && c.neutral<c.hi;
}
bool toPulses(const float *angle, int *out) {
  for (byte i=0;i<N;i++) {
    if (!validCal(i)) return false;
    float us=cal[i].neutral+cal[i].usPerDeg*angle[i];
    if (!isfinite(us) || us<cal[i].lo || us>cal[i].hi) return false;
    out[i]=(int)lround(us);
  }
  return true;
}
bool solvePulses(const float *p,int *out) {
  float a[N];
  return solveIK(p,a) && toPulses(a,out);
}
bool atQuickNeutral() {
  float p[N]={0}; int home[N];
  if(!solvePulses(p,home)) return false;
  for(byte i=0;i<N;i++)
    if(fabs(currentPose[i])>0.0001f || lastPulse[i]!=home[i]) return false;
  return true;
}
void pulsesOff() {
  demoRunning=false; showRunning=false; trimMode=false; trimCancelPending=false; poseTrimPending=false;
  if (quickMode) { memcpy(cal,savedCal,sizeof(cal)); quickMode=false; }
  for (byte i=0;i<N;i++) {
    if (motors[i].attached()) motors[i].detach();
    digitalWrite(PIN[i],LOW); pinMode(PIN[i],OUTPUT);
  }
  mode=DISABLED; selected=-1; steps=0; stepNo=0;
}
void attachAt(byte i,int us) {
  motors[i].writeMicroseconds(us);
  motors[i].attach(PIN[i], PULSE_MIN, PULSE_MAX);
  motors[i].writeMicroseconds(us);
}
void printPose(const float *p) {
  for (byte i=0;i<N;i++) { Serial.print(' '); Serial.print(p[i],2); }
  Serial.println();
}
void printAngles(const float *a) {
  Serial.print(F("Horn deg S1..S6:"));
  for (byte i=0;i<N;i++) { Serial.print(' '); Serial.print(a[i],2); }
  Serial.println();
}
void printPulses(const int *us) {
  Serial.print(F("Pulse us S1..S6:"));
  for (byte i=0;i<N;i++) { Serial.print(' '); Serial.print(us[i]); }
  Serial.println();
}
void status() {
  if (quickMode) {
    if (trimMode) Serial.println(F("TRIM active, coordinated Cartesian motion"));
    else if (showRunning) Serial.println(F("SHOW running, assumed calibration"));
    else Serial.println(demoRunning?F("QUICK DEMO running, assumed calibration"):F("QUICK MODE holding, assumed calibration"));
  }
  Serial.print(F("Mode: "));
  if (mode==DISABLED) Serial.println(F("OFF"));
  else if (mode==BENCH) {
    Serial.print(F("TEST S")); Serial.print(selected+1);
    Serial.print(F(" at ")); Serial.println(benchPulse);
  } else {
    Serial.println((steps || showRunning)?F("PLATFORM moving"):F("PLATFORM holding"));
    Serial.print(F("Commanded pose:")); printPose(currentPose);
    printPulses(lastPulse);
  }
  Serial.print(F("Saved Cartesian neutral relative to CAD:")); printPose(poseReference);
  Serial.print(F("Electrical baseline (us):")); printPulses(neutralPulse);
  Serial.print(F("Geometry confirmed: ")); Serial.println(geometryConfirmed?F("YES"):F("NO"));
  Serial.print(F("Geometry entered: ")); Serial.println(geometryEntered?F("YES"):F("NO, PROVISIONAL CAD ESTIMATE"));
  Serial.print(F("Neutral closure: ")); Serial.println(geometryValid?F("OK"):F("INVALID"));
  for (byte i=0;i<N;i++) {
    Serial.print(F("S")); Serial.print(i+1);
    Serial.print(F(" D")); Serial.print(PIN[i]);
    Serial.print(F(" CAL ")); Serial.print(cal[i].neutral); Serial.print(' ');
    Serial.print(cal[i].usPerDeg,3); Serial.print(' ');
    Serial.print(cal[i].lo); Serial.print(' '); Serial.print(cal[i].hi);
    Serial.println(validCal(i)?F(" OK"):F(" NEEDS CALIBRATION"));
  }
}
void help() {
  Serial.println(F("HELP | STATUS | MODEL | OFF | STOP | DEMO [1..5] | SHOW [1..2]"));
  Serial.println(F("MATLAB: SYNC ON | SYNC OFF | PING (heartbeat)"));
  Serial.println(F("TRIM BEGIN | TRIMPOSE x y z rx ry rz | TRIM SAVE | TRIM CANCEL | TRIM STATUS | TRIM RESET (OFF only)"));
  Serial.println(F("SHOW: continuous orbit, heave, tilt, yaw, six-axis swirl; 1=smooth, 2=fast default."));
  Serial.println(F("DEMO: 6-axis cycle, 1..3 original; 4=expanded default, 5=largest"));
  Serial.println(F("Quick-mode hard pulse range: 1375..1625 us; assumed neutral and directions."));
  Serial.println(F("GEOM shift radius rod neutralZ (mm, OFF; enter measured values)"));
  Serial.println(F("TEST n us       (one bare servo, 1300..1700 us)"));
  Serial.println(F("CAL n neutral signedUsPerDeg min max (OFF only, RAM)"));
  Serial.println(F("CAL signed slope positive if larger pulse raises horn tip."));
  Serial.println(F("PREVIEW x y z rx ry rz (no motion)"));
  Serial.println(F("CONFIRM (verified geometry and rod/clearance checks, OFF only)"));
  Serial.println(F("ARM (manual neutral assembly; calibrated; enables all six)"));
  Serial.println(F("POSE x y z rx ry rz | NEUTRAL (ARM required)"));
  Serial.println(F("Units mm/deg from CAD. OFF releases holding torque; support plate first."));
}
bool number(const char *s,float &v) {
  if (!s || !*s) return false;
  char *end;
  v=(float)strtod(s,&end);
  return end!=s && *end=='\0' && isfinite(v);
}
bool integer(const char *s,int &v) {
  float f;
  if (!number(s,f) || f< -32768.0f || f>32767.0f || floor(f)!=f) return false;
  v=(int)f; return true;
}
void interpolate(const float *a,const float *b,float fraction,float *p) {
  for (byte i=0;i<N;i++) p[i]=a[i]+fraction*(b[i]-a[i]);
}
bool pulseStepOK(const int *a,const int *b) {
  for (byte i=0;i<N;i++) if (abs(a[i]-b[i])>MAX_PULSE_STEP) return false;
  return true;
}
void holdMotion() {
  demoRunning=false; showRunning=false;
  if(trimMode) { poseTrimPending=false; trimCancelPending=false; }
  steps=0; stepNo=0;
  Serial.println(F("Holding last commanded position."));
}
void moveTo(const float *p) {
  if (mode!=PLATFORM) { Serial.println(F("ARM first.")); return; }
  if (steps) { Serial.println(F("Busy: STOP or wait.")); return; }
  if (!inPoseBox(p)) { Serial.println(F("Outside commissioning pose limits.")); return; }
  unsigned int count=1;
  for (byte i=0;i<N;i++) {
    unsigned int n=(unsigned int)ceil(fabs(p[i]-currentPose[i])/STEP_LIMIT[i]);
    if (n>count) count=n;
  }
  // Preflight every intermediate point; no servo writes until entire path passes.
  // Refine interpolation if any pulse increment would exceed the slew limit.
  float q[N]; int prev[N],us[N];
  bool pass=false;
  while (count<=256) {
    memcpy(prev,lastPulse,sizeof(prev));
    bool tooFast=false;
    for (unsigned int k=1;k<=count;k++) {
      interpolate(currentPose,p,(float)k/count,q);
      if (!solvePulses(q,us)) { Serial.println(F("Rejected: path violates IK or calibrated limits.")); return; }
      if (!pulseStepOK(prev,us)) tooFast=true;
      memcpy(prev,us,sizeof(prev));
    }
    if (!tooFast) { pass=true; break; }
    count*=2;
  }
  if (!pass) { Serial.println(F("Rejected: pulse slew limit.")); return; }
  memcpy(startPose,currentPose,sizeof(currentPose));
  memcpy(targetPose,p,sizeof(targetPose));
  steps=count; stepNo=0; tick=millis();
  Serial.println(F("Accepted; moving."));
}
// Emit only after commands are applied. Integer milli-units keep serial load low.
void syncGeometry() {
  if(!syncEnabled) return;
  Serial.print(F("G,"));
  Serial.print(lround(shaftShift*1000.0f)); Serial.print(',');
  Serial.print(lround(hornRadius*1000.0f)); Serial.print(',');
  Serial.print(lround(rodLength*1000.0f)); Serial.print(',');
  Serial.println(lround(neutralZ*1000.0f));
}
void syncNeutral() {
  if(!syncEnabled) return;
  Serial.print(F("N"));
  for(byte i=0;i<N;i++){Serial.print(',');Serial.print(neutralPulse[i]);}
  Serial.println();
}
void syncPoseReference() {
  if(!syncEnabled) return;
  Serial.print(F("B"));
  for(byte i=0;i<N;i++){Serial.print(',');Serial.print(lround(poseReference[i]*1000.0f));}
  Serial.println();
}
void syncFrame(char kind,unsigned int frame) {
  if(!syncEnabled) return;
  Serial.print(F("T,")); Serial.print(kind); Serial.print(','); Serial.print(frame);
  for(byte i=0;i<N;i++) { Serial.print(','); Serial.print(lround(currentPose[i]*1000.0f)); }
  for(byte i=0;i<N;i++) { Serial.print(','); Serial.print(lastPulse[i]); }
  Serial.println();
}
void beginTrim() {
  if(trimMode || demoRunning || showRunning || steps || mode==BENCH ||
     (mode==PLATFORM && (!quickMode || !atQuickNeutral()))) {
    Serial.println(F("TRIM blocked: stop, return to neutral, or OFF first.")); return;
  }
  if(!geometryValid) { Serial.println(F("TRIM blocked: invalid model.")); return; }
  if(mode==DISABLED) {
    memcpy(savedCal,cal,sizeof(cal));
    applyQuickCalibration();
    float p[N]={0}; int home[N];
    if(!solvePulses(p,home)) {
      memcpy(cal,savedCal,sizeof(cal));
      Serial.println(F("TRIM blocked: saved pose outside model or pulse limits.")); return;
    }
    for(byte i=0;i<N;i++) {attachAt(i,home[i]); lastPulse[i]=home[i];}
    memset(currentPose,0,sizeof(currentPose));
    geometryConfirmed=false; quickMode=true; mode=PLATFORM;
  }
  trimMode=true; trimCancelPending=false; poseTrimPending=false;
  memcpy(poseTrimTarget,currentPose,sizeof(poseTrimTarget));
  if(syncEnabled) syncLastPing=millis();
  Serial.println(F("TRIM READY: coordinated pose sliders, offsets from saved neutral."));
  syncNeutral(); syncPoseReference(); syncFrame('R',0);
}
void finishTrim(bool save) {
  if(save) {
    float oldRef[N]; memcpy(oldRef,poseReference,sizeof(oldRef));
    for(byte i=0;i<N;i++) poseReference[i]=lround((oldRef[i]+currentPose[i])*1000.0f)/1000.0f;
    float zero[N]={0}; int home[N];
    bool ok=solvePulses(zero,home);
    for(byte i=0;i<N&&ok;i++) if(abs(home[i]-lastPulse[i])>1) ok=false;
    if(!ok) {
      memcpy(poseReference,oldRef,sizeof(oldRef));
      Serial.println(F("TRIM rejected: new reference did not preserve commanded pulses."));
      syncFrame('R',0); return;
    }
    // The quantized reference may differ by at most 1 us; no large jump.
    for(byte i=0;i<N;i++) {
      if(home[i]!=lastPulse[i]) motors[i].writeMicroseconds(home[i]);
      lastPulse[i]=home[i];
    }
    persistPoseReference();
  } else if(!atQuickNeutral()) {
    trimCancelPending=false;
    Serial.println(F("TRIM rejected: return to saved neutral did not finish.")); return;
  }
  memset(currentPose,0,sizeof(currentPose));
  trimMode=false; trimCancelPending=false; poseTrimPending=false;
  Serial.println(save?F("TRIM SAVED to EEPROM; pose is now zero."):F("TRIM CANCELLED; saved neutral restored."));
  syncPoseReference(); syncFrame('H',0);
}
void serviceTrim() {
  if(!trimMode || mode!=PLATFORM || steps) return;
  if(trimCancelPending) {finishTrim(false); return;}
  if(poseTrimPending) {
    poseTrimPending=false;
    moveTo(poseTrimTarget);
    if(!steps) { Serial.println(F("TRIM rejected: coordinated path not reachable.")); syncFrame('R',0); }
  }
}
void advance() {
  if (mode!=PLATFORM || !steps || millis()-tick<STEP_MS) return;
  tick=millis();
  float q[N]; int us[N];
  interpolate(startPose,targetPose,(float)(stepNo+1)/steps,q);
  if (!solvePulses(q,us) || !pulseStepOK(lastPulse,us)) {
    Serial.println(F("FAULT: path check failed."));
    holdMotion(); return;
  }
  for (byte i=0;i<N;i++) motors[i].writeMicroseconds(us[i]);
  memcpy(lastPulse,us,sizeof(lastPulse));
  memcpy(currentPose,q,sizeof(currentPose));
  syncFrame(trimMode?'R':'M',stepNo+1);
  if (++stepNo==steps) {
    steps=0; stepNo=0;
    Serial.print(F("Reached commanded pose:")); printPose(currentPose);
    printPulses(lastPulse);
  }
}

// 0: neutral, 1..18: positive, negative, neutral for each axis,
// 19..21: positive all, negative all, neutral. Units mm and degrees.
void demoPose(byte index,float *p) {
  for (byte i=0;i<N;i++) p[i]=0;
  if (index==0 || index>=DEMO_COUNT) return;
  // Levels 1..3 retain the earlier amplitudes. Levels 4 and 5 expand
  // isolated axes but deliberately reduce combined motions to remain in bounds.
  const float tr=demoLevel==1?1.0f:demoLevel==2?2.0f:demoLevel==3?2.5f:demoLevel==4?4.0f:5.0f;
  const float rot=demoLevel==5?3.0f:0.5f*tr;
  const float combined=demoLevel==1?1.0f:demoLevel<=3?1.5f:demoLevel==4?2.5f:3.0f;
  if (index<=18) {
    byte axis=(index-1)/3, phase=(index-1)%3;
    p[axis]=(phase==0?1.0f:phase==1?-1.0f:0.0f)*(axis<3?tr:rot);
  } else {
    float sign=index==19?1.0f:index==20?-1.0f:0.0f;
    for (byte i=0;i<N;i++) p[i]=sign*(i<3?combined:combined*0.5f);
  }
  for(byte i=0;i<N;i++) p[i]*=demoScale;
}
bool demoPreflight(const float *initial) {
  float prev[N],p[N],q[N]; int us[N];
  memcpy(prev,initial,sizeof(prev));
  for (byte i=0;i<DEMO_COUNT;i++) {
    demoPose(i,p);
    for (byte j=0;j<=20;j++) {
      interpolate(prev,p,(float)j/20.0f,q);
      if (!solvePulses(q,us)) return false;
      for (byte m=0;m<N;m++)
        if (us[m]<DEMO_LOW || us[m]>DEMO_HIGH) return false;
    }
    memcpy(prev,p,sizeof(prev));
  }
  return true;
}
bool fitDemo(const float *initial) {
  for(byte trial=0;trial<7;trial++) {
    demoScale=1.0f-0.15f*trial;
    if(demoPreflight(initial)) return true;
  }
  return false;
}
void startDemo(byte level) {
  if (trimMode || demoRunning || showRunning || steps || mode==BENCH || (mode==PLATFORM && !quickMode)) {
    Serial.println(F("DEMO busy or another mode active. STOP or OFF first.")); return;
  }
  if (!geometryValid) { Serial.println(F("DEMO blocked: invalid model geometry.")); return; }
  demoLevel=level;
  float neutral[N]={0};
  if (mode==DISABLED) {
    memcpy(savedCal,cal,sizeof(cal));
    applyQuickCalibration();
    if (!fitDemo(neutral)) {
      memcpy(cal,savedCal,sizeof(cal));
      Serial.println(F("DEMO rejected: provisional path exceeds bounds.")); return;
    }
    // Operator must physically align and support the plate near modeled neutral.
    int us[N];
    if (!solvePulses(neutral,us)) {
      memcpy(cal,savedCal,sizeof(cal));
      Serial.println(F("DEMO rejected: invalid neutral.")); return;
    }
    for (byte i=0;i<N;i++) attachAt(i,us[i]);
    memcpy(lastPulse,us,sizeof(lastPulse));
    memcpy(currentPose,neutral,sizeof(currentPose));
    geometryConfirmed=false;
    quickMode=true;
    mode=PLATFORM;
  } else if (!fitDemo(currentPose)) {
    Serial.println(F("DEMO rejected: path exceeds bounds.")); return;
  }
  demoIndex=0; demoRunning=true;
  if(syncEnabled) { syncLastPing=millis(); syncFrame('H',0); }
  demoDwellStart=millis();
  Serial.print(F("DEMO scale: ")); Serial.print(demoScale*100.0f,0); Serial.println(F("%"));
  Serial.print(F("DEMO level ")); Serial.print(demoLevel);
  Serial.println(F(" starting: ASSUMED neutral and directions; STOP holds, OFF releases."));
}
void serviceDemo() {
  if (!demoRunning || mode!=PLATFORM) return;
  if (steps) { demoDwellStart=millis(); return; }
  if (millis()-demoDwellStart<350) return;
  if (demoIndex>=DEMO_COUNT) {
    demoRunning=false;
    Serial.println(F("DEMO COMPLETE: holding neutral. Repeat DEMO or STOP/OFF.")); return;
  }
  float p[N]; demoPose(demoIndex,p);
  Serial.print(F("DEMO waypoint ")); Serial.print(demoIndex+1); Serial.print(F(":"));
  printPose(p);
  moveTo(p);
  if (!steps) {
    demoRunning=false;
    Serial.println(F("DEMO ABORTED; holding current commanded position.")); return;
  }
  ++demoIndex;
  demoDwellStart=millis();
}

// Continuous show: five overlapping motion motifs, with smoothstep entry,
// crossfades and exit. No waypoint dwell or hard changes of velocity.
float smooth01(float x) {
  if(x<=0) return 0;
  if(x>=1) return 1;
  return x*x*(3.0f-2.0f*x);
}
void showMotif(byte k,float t,float *p) {
  float a=sin(t),b=cos(t),c=sin(2.0f*t);
  for(byte i=0;i<N;i++) p[i]=0;
  switch(k) {
    case 0: // XY orbit, diameter 14 mm
      p[0]=7.0f*b; p[1]=7.0f*a; p[2]=0.25f*c; break;
    case 1: // heave, subtle yaw
      p[2]=6.0f*a; p[5]=0.45f*b; break;
    case 2: // continuous coning tilt
      p[3]=4.0f*a; p[4]=4.0f*b; break;
    case 3: // yaw sweep
      p[2]=0.20f*c; p[5]=5.3f*a; break;
    default: // simultaneous six-axis swirl
      p[0]=3.1f*b; p[1]=3.1f*a; p[2]=1.3f*c;
      p[3]=1.3f*a; p[4]=1.3f*b; p[5]=1.4f*sin(1.5f*t); break;
  }
}
void showPose(unsigned int frame,float *p) {
  for(byte i=0;i<N;i++) p[i]=0;
  if(frame>=SHOW_FRAMES) return;
  byte k=frame/SHOW_SEG;
  unsigned int local=frame%SHOW_SEG;
  float t=6.283185307f*(float)frame/(float)showPeriod;
  showMotif(k,t,p);
  if(k<4 && local>SHOW_SEG-SHOW_FADE) {
    float q[N]; showMotif(k+1,t,q);
    float f=smooth01((float)(local-(SHOW_SEG-SHOW_FADE))/SHOW_FADE);
    for(byte i=0;i<N;i++) p[i]+=(q[i]-p[i])*f;
  }
  float envelope=smooth01((float)frame/SHOW_FADE) *
                 smooth01((float)(SHOW_FRAMES-frame)/SHOW_FADE);
  for(byte i=0;i<N;i++) p[i]*=envelope*showScale;
}
bool showPulseStepOK(const int *prev,const int *us) {
  for(byte i=0;i<N;i++)
    if(us[i]<DEMO_LOW || us[i]>DEMO_HIGH || abs(us[i]-prev[i])>SHOW_MAX_PULSE_STEP) return false;
  return true;
}
bool showPreflight() {
  float p[N]={0}; int prev[N],us[N];
  if(!solvePulses(p,prev)) return false;
  for(unsigned int f=0;f<=SHOW_FRAMES;f++) {
    showPose(f,p);
    if(!solvePulses(p,us)||!showPulseStepOK(prev,us)) {
      return false;
    }
    memcpy(prev,us,sizeof(prev));
  }
  return true;
}
void startShow(byte speed) {
  if(trimMode || showRunning || demoRunning || steps || mode==BENCH || (mode==PLATFORM && !quickMode)) {
    Serial.println(F("SHOW busy: STOP or OFF first.")); return;
  }
  if(!geometryValid) { Serial.println(F("SHOW blocked: invalid geometry.")); return; }
  if(mode==PLATFORM && !atQuickNeutral()) {
    Serial.println(F("Send NEUTRAL and wait before SHOW.")); return;
  }
  showPeriod=speed==1?100:80;
  bool newlyArmed=(mode==DISABLED);
  if(newlyArmed) {
    memcpy(savedCal,cal,sizeof(cal));
    applyQuickCalibration();
  }
  Serial.println(F("Checking entire SHOW path and speed..."));
  bool fits=false;
  for(byte trial=0;trial<7;trial++) {
    showScale=1.0f-0.15f*trial;
    if(showPreflight()) { fits=true; break; }
  }
  if(!fits) {
    if(newlyArmed) memcpy(cal,savedCal,sizeof(cal));
    Serial.println(F("SHOW rejected: even reduced amplitude exceeds pulse bounds.")); return;
  }
  Serial.print(F("SHOW scale: ")); Serial.print(showScale*100.0f,0); Serial.println(F("%"));
  if(newlyArmed) {
    float p[N]={0}; int home[N];
    if(!solvePulses(p,home)) {memcpy(cal,savedCal,sizeof(cal)); Serial.println(F("SHOW rejected: invalid saved neutral."));return;}
    for(byte i=0;i<N;i++) attachAt(i,home[i]);
    for(byte i=0;i<N;i++) { lastPulse[i]=home[i]; currentPose[i]=0; }
    geometryConfirmed=false;
    quickMode=true; mode=PLATFORM;
  }
  showFrame=0; showTick=millis(); showRunning=true;
  if(syncEnabled) syncLastPing=millis();
  Serial.print(F("SHOW ")); Serial.print(speed);
  Serial.println(F(" started. STOP holds, OFF releases."));
}
void serviceShow() {
  if(!showRunning || mode!=PLATFORM || millis()-showTick<SHOW_MS) return;
  // Use successive validated frames; if computation is slow, never skip frames.
  showTick=millis();
  float p[N]; int us[N];
  showPose(showFrame,p);
  if(!solvePulses(p,us)||!showPulseStepOK(lastPulse,us)) {
    Serial.println(F("SHOW FAULT: limit or slew check; holding.")); holdMotion(); return;
  }
  for(byte i=0;i<N;i++) motors[i].writeMicroseconds(us[i]);
  memcpy(lastPulse,us,sizeof(lastPulse));
  memcpy(currentPose,p,sizeof(currentPose));
  syncFrame('S',showFrame);
  if(showFrame>=SHOW_FRAMES) {
    showRunning=false;
    Serial.println(F("SHOW COMPLETE: holding neutral. Repeat SHOW or STOP/OFF."));
    return;
  }
  ++showFrame;
}

void printModel() {
  Serial.print(F("Shift/radius/rod/neutral Z mm: "));
  Serial.print(shaftShift,3); Serial.print(' '); Serial.print(hornRadius,3); Serial.print(' ');
  Serial.print(rodLength,3); Serial.print(' '); Serial.println(neutralZ,3);
  Serial.println(geometryEntered?F("Operator-entered geometry"):F("PROVISIONAL old-CAD estimate; not verified"));
  if(!geometryValid) {Serial.println(F("No valid neutral geometry."));return;}
  for(byte i=0;i<N;i++){
    Serial.print(F("S")); Serial.print(i+1); Serial.print(F(" shaft XYZ "));
    Serial.print(CENTER[i].x,3); Serial.print(' '); Serial.print(CENTER[i].y,3); Serial.print(' '); Serial.print(CENTER[i].z,3);
    Serial.print(F(" neutral tip elevation deg ")); Serial.println(asin(U[i].z/hornRadius)*DEG,2);
  }
}
void command(char *s) {
  char *arg[8];
  byte n=0;
  char *tok=strtok(s," ,\t");
  while (tok && n<8) { arg[n++]=tok; tok=strtok(NULL," ,\t"); }
  if (!n) return;
  if (tok) { Serial.println(F("Too many arguments.")); return; }
  for (char *c=arg[0];*c;c++) *c=toupper((unsigned char)*c);
  if (n==1 && !strcmp(arg[0],"HELP")) { help(); return; }
  if (n==1 && !strcmp(arg[0],"STATUS")) { status(); return; }
  if (n==1 && !strcmp(arg[0],"MODEL")) { printModel(); return; }
  if (n==1 && !strcmp(arg[0],"PING")) { if(syncEnabled) syncLastPing=millis(); return; }
  if (n==2 && !strcmp(arg[0],"SYNC")) {
    if(!strcmp(arg[1],"ON")) {
      syncEnabled=true; syncLastPing=millis();
      syncGeometry(); syncNeutral(); syncPoseReference(); Serial.println(F("SYNC READY V3"));
      if(mode==PLATFORM) syncFrame(trimMode?'R':'H',0);
      if(trimMode) Serial.println(F("TRIM READY"));
    } else if(!strcmp(arg[1],"OFF")) {
      if(showRunning || demoRunning || steps || trimMode) holdMotion();
      syncEnabled=false; Serial.println(F("SYNC OFF"));
    } else Serial.println(F("Use SYNC ON or SYNC OFF."));
    return;
  }
  if (!strcmp(arg[0],"TRIMPOSE")) {
    if(!trimMode || trimCancelPending || n!=7) {Serial.println(F("TRIM blocked: use TRIM BEGIN then TRIMPOSE x y z rx ry rz."));return;}
    float p[N]; int us[N];
    bool valid=true;
    for(byte i=0;i<N;i++) if(!number(arg[i+1],p[i]) || fabs(p[i])>TRIM_POSE_LIMIT[i]+0.0001f) valid=false;
    if(!valid || !solvePulses(p,us)) {
      holdMotion(); Serial.println(F("TRIM rejected: pose exceeds geometry or pulse limits."));syncFrame('R',0);return;
    }
    memcpy(poseTrimTarget,p,sizeof(poseTrimTarget)); poseTrimPending=true; return;
  }
  if (!strcmp(arg[0],"TRIM")) {
    if(n==2 && !strcmp(arg[1],"BEGIN")) {beginTrim();return;}
    if(n==2 && !strcmp(arg[1],"STATUS")) {
      Serial.print(F("TRIM saved CAD-relative pose:")); printPose(poseReference);
      syncPoseReference(); if(trimMode) syncFrame('R',0); return;
    }
    if(n==2 && !strcmp(arg[1],"RESET")) {
      if(mode!=DISABLED) {Serial.println(F("TRIM reset blocked: OFF first."));return;}
      memset(poseReference,0,sizeof(poseReference));
      persistPoseReference(); syncPoseReference(); Serial.println(F("TRIM RESET: saved pose is CAD neutral.")); return;
    }
    if(!trimMode || trimCancelPending) {Serial.println(F("TRIM blocked: BEGIN or wait for CANCEL."));return;}
    if(n==2 && !strcmp(arg[1],"SAVE")) {
      if(trimMoving()) {Serial.println(F("TRIM wait for pose movement to settle."));return;}
      finishTrim(true); return;
    }
    if(n==2 && !strcmp(arg[1],"CANCEL")) {
      poseTrimPending=false; steps=0; stepNo=0;
      float zero[N]={0}; moveTo(zero);
      if(steps) {trimCancelPending=true;Serial.println(F("TRIM restoring saved pose..."));}
      else Serial.println(F("TRIM rejected: return path not reachable."));
      return;
    }
    Serial.println(F("Use TRIMPOSE x y z rx ry rz while trimming.")); return;
  }
  if (!strcmp(arg[0],"SHOW")) {
    int speed=2;
    if (n>2 || (n==2 && (!integer(arg[1],speed) || speed<1 || speed>2))) {
      Serial.println(F("Use SHOW 1 or SHOW 2.")); return;
    }
    startShow((byte)speed); return;
  }
  if (!strcmp(arg[0],"DEMO")) {
    int level=4;
    if (n>2 || (n==2 && (!integer(arg[1],level) || level<1 || level>5))) {
      Serial.println(F("Use DEMO 1, 2, 3, 4, or 5.")); return;
    }
    startDemo((byte)level); return;
  }
  if (n==5 && !strcmp(arg[0],"GEOM")) {
    if(mode!=DISABLED){Serial.println(F("OFF first."));return;}
    float shift,rad,rod,z;
    if(!number(arg[1],shift)||!number(arg[2],rad)||!number(arg[3],rod)||!number(arg[4],z)||
       shift<=0 || shift>25 || rad<5 || rad>40 || rod<50 || rod>180 || z<70 || z>180) {
      Serial.println(F("Invalid GEOM parameters."));return;
    }
    float oldShift=shaftShift,oldRad=hornRadius,oldRod=rodLength,oldZ=neutralZ;
    shaftShift=shift;hornRadius=rad;rodLength=rod;neutralZ=z;
    if(!buildGeometry()){
      shaftShift=oldShift;hornRadius=oldRad;rodLength=oldRod;neutralZ=oldZ;buildGeometry();
      Serial.println(F("New geometry has no valid neutral; old parameters retained."));return;
    }
    geometryEntered=true;geometryConfirmed=false;
    for(byte i=0;i<N;i++) cal[i]={1500,0,TEST_MIN,TEST_MAX};
    Serial.println(F("GEOM accepted (RAM). Calibration cleared; verify physical geometry."));
    printModel();syncGeometry();return;
  }
  if (n==1 && !strcmp(arg[0],"STOP")) { holdMotion(); return; }
  if (n==1 && !strcmp(arg[0],"OFF")) {
    pulsesOff(); Serial.println(F("Pulses OFF. Switch external servo power off.")); return;
  }
  if (n==3 && !strcmp(arg[0],"TEST")) {
    int m,us;
    if (!integer(arg[1],m)||!integer(arg[2],us)||m<1||m>N||
        us<TEST_MIN||us>TEST_MAX) { Serial.println(F("Use TEST 1..6 1300..1700.")); return; }
    if (mode==PLATFORM || (mode==BENCH && selected!=m-1)) {
      Serial.println(F("OFF first (support platform / remove rods).")); return;
    }
    if (mode==DISABLED) {
      if (us!=1500) { Serial.println(F("Begin each TEST at 1500 us with rods removed.")); return; }
      attachAt(m-1,us); mode=BENCH; selected=m-1;
    } else {
      if (abs(us-benchPulse)>40) { Serial.println(F("Use steps of <=40 us.")); return; }
      motors[m-1].writeMicroseconds(us);
    }
    benchPulse=us; geometryConfirmed=false;
    Serial.print(F("TEST S")); Serial.print(m); Serial.print(F(" pulse us ")); Serial.println(us); return;
  }
  if (n==6 && !strcmp(arg[0],"CAL")) {
    int m,center,lo,hi; float slope;
    if (mode!=DISABLED) { Serial.println(F("OFF first.")); return; }
    if (!integer(arg[1],m)||!integer(arg[2],center)||!number(arg[3],slope)||
        !integer(arg[4],lo)||!integer(arg[5],hi)||m<1||m>N) {
      Serial.println(F("Use CAL n center signedUsPerDeg min max.")); return;
    }
    Calibration old=cal[m-1];
    cal[m-1]={center,slope,lo,hi};
    if (!validCal(m-1)) { cal[m-1]=old; Serial.println(F("Invalid CAL; unchanged.")); return; }
    geometryConfirmed=false;
    Serial.println(F("CAL set for this session only. Copy results into sketch for persistence.")); return;
  }
  if (n==1 && !strcmp(arg[0],"CONFIRM")) {
    if (mode!=DISABLED) { Serial.println(F("OFF first.")); return; }
    if(!geometryValid || !geometryEntered){Serial.println(F("Enter verified GEOM parameters before CONFIRM."));return;}
    geometryConfirmed=true; Serial.println(F("Geometry confirmed by operator.")); return;
  }
  if (n==1 && !strcmp(arg[0],"ARM")) {
    if (mode!=DISABLED || !geometryConfirmed) {
      Serial.println(F("OFF, complete calibration and geometry checks, then CONFIRM.")); return;
    }
    float p[N]={0}; int us[N];
    if (!solvePulses(p,us)) { Serial.println(F("ARM blocked: calibration or geometry invalid.")); return; }
    // No actual angle feedback: operator must set the assembled horns to
    // the calibrated neutral before enabling. This is not a homing routine.
    for (byte i=0;i<N;i++) attachAt(i,us[i]);
    memcpy(lastPulse,us,sizeof(lastPulse)); memcpy(currentPose,p,sizeof(currentPose));
    mode=PLATFORM;
    Serial.println(F("ARMED at commanded CAD neutral.")); printPulses(us); return;
  }
  if ((n==7 && (!strcmp(arg[0],"POSE")||!strcmp(arg[0],"PREVIEW")))||
      (n==1 && !strcmp(arg[0],"NEUTRAL"))) {
    if (strcmp(arg[0],"PREVIEW") && trimMode) { Serial.println(F("TRIM active: SAVE or CANCEL first.")); return; }
    if (strcmp(arg[0],"PREVIEW") && (demoRunning || showRunning)) {
      Serial.println(F("DEMO/SHOW running: STOP first.")); return;
    }
    if (quickMode && !strcmp(arg[0],"POSE")) {
      Serial.println(F("Quick mode: only DEMO, SHOW, NEUTRAL, STOP or OFF for motion.")); return;
    }
    float p[N]={0},a[N]; int us[N];
    if (n==7) for (byte i=0;i<N;i++) if (!number(arg[i+1],p[i])) {
      Serial.println(F("Invalid number.")); return;
    }
    if (!strcmp(arg[0],"PREVIEW")) {
      if (!solveIK(p,a)) { Serial.println(F("Rejected: outside commissioning IK limits.")); return; }
      printAngles(a);
      if (toPulses(a,us)) printPulses(us);
      else Serial.println(F("No pulse preview: calibration missing or pulse limit exceeded."));
    } else moveTo(p);
    return;
  }
  Serial.println(F("Unknown command. Type HELP."));
}
void setup() {
  pulsesOff(); loadNeutral(); loadPoseReference(); buildGeometry();
  Serial.begin(115200);
  Serial.println(F("Stewart platform flipped mount | NO IMU | outputs OFF"));
  if(!geometryValid) Serial.println(F("WARNING: no valid provisional neutral."));
  help();
}
void loop() {
  while (Serial.available()) {
    char c=(char)Serial.read();
    if (c=='\r'||c=='\n') {
      if (overflow) Serial.println(F("Line too long; ignored."));
      else if (used) { line[used]='\0'; command(line); }
      used=0; overflow=false;
    } else if (!overflow) {
      if (used<sizeof(line)-1) line[used++]=c;
      else overflow=true;
    }
  }
  if(syncEnabled && (showRunning || demoRunning || steps || trimMoving()) && millis()-syncLastPing>SYNC_TIMEOUT_MS) {
    holdMotion(); Serial.println(F("SYNC TIMEOUT: holding position."));
  }
  serviceTrim();
  serviceDemo();
  serviceShow();
  advance();
}
