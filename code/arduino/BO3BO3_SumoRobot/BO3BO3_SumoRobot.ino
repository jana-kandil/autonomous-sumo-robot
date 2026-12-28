// BO3BO3 | THE SUMO ROBOT | ESP32-S3 | Arduino-ESP32 3.3.12
// 1. Required libraries
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <Preferences.h>
#include <VL53L1X.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <lwip/sockets.h>
#include <errno.h>
#include <stdarg.h>
#include <strings.h>

enum class Mode : uint8_t { Monitor, Manual, Autonomous };
enum class State : uint8_t {
  Disarmed, Countdown, Search, Align, Approach, Push, EdgeRecovery, Manual, Fault, Finished
};
enum class Link : uint8_t { None, Http, Usb };
enum class RangeState : uint8_t {
  Waiting, Valid, NoTarget, Invalid, Timeout, CommunicationError, DeviceError, Stale, Recovering, Disconnected, Off
};

// 2. GPIO definitions
constexpr uint8_t DirPin[] = {4, 6};
constexpr uint8_t PwmPin[] = {5, 7};
constexpr uint8_t EncoderPin[][2] = {{11, 12}, {13, 14}}; // Green, yellow
constexpr uint8_t IrPin[] = {15, 16, 17, 18};             // FL, FR, RL, RR
constexpr uint8_t SdaPin = 9, SclPin = 10, ButtonPin = 1;
// GPIO2, GPIO8, GPIO21, strapping pins and native USB are left unassigned.

// 3. Hardware configuration
constexpr uint8_t Mux = 0x70, TofAddress = 0x29, ImuAddress = 0x68, OledAddress = 0x3C;
constexpr uint8_t TofChannel[] = {0, 1, 7};             // Front, left, right
constexpr uint8_t ImuChannel = 3, OledChannel = 4;
constexpr uint32_t BusHz = 400000, BusSafeHz = 100000, SerialBaud = 115200;
constexpr char RobotName[] = "BO3BO3";
constexpr char RobotSubtitle[] = "THE SUMO ROBOT";
// Production target. The independent study image is kept in the rollback archive.
#if defined(BO3BO3_COMMISSIONING) && BO3BO3_COMMISSIONING
#error "Use the original PERF5-LAB project for the output-locked study."
#endif
constexpr char Version[] = "1.3.4+apex.8";

// 4. Adjustable parameters
// Owner settings. Boot and monitoring work with unknown physical values.
// Enter confirmed motor polarities and an approved duty cap before enabling motion.
// +1 means DIR HIGH is forward; -1 means DIR LOW; 0 means unknown.
constexpr int8_t ForwardLevel[] = {-1, -1};            // Owner-confirmed left, right
constexpr int MaxDuty = 255;                             // Sole operating limit, 0-255; 0 locks motion
constexpr char ApPassword[] = "REPLACE_ME";                     // Wi-Fi only: 8-63 printable ASCII characters
constexpr char ApiToken[] = "REPLACE_ME";                        // HTTP only: 16-64 ASCII letters/digits/_/-
// Autonomous only: FL, FR, RL, RR edge level (0 LOW, 1 HIGH, -1 unknown).
constexpr int8_t EdgeLevel[] = {0, 0, 0, 0};

// Standard PWM and control timing
constexpr uint32_t PwmHz = 18000;
constexpr uint8_t PwmBits = 8;
static_assert(MaxDuty >= 0 && MaxDuty < (1 << PwmBits), "MaxDuty must fit the hardware PWM range");
// 0 to 255 in about 50 ms, 255 to 0 in about 20 ms.
constexpr float AccelDutyPerSec = 5100, DecelDutyPerSec = 12750;
constexpr uint32_t ReverseMs = 10, ControlMs = 5;
constexpr uint32_t MaxStepMs = 20; // A late pass is clamped, never a match-ending fault.
constexpr uint32_t WatchdogMs = 2000;

// Optional advanced calibration. These values are independent of basic manual control.
// Encoder polarity applies a sign to the raw A/B count. Exclude disabled intervals.
// No-load output speed of the fitted motors, from the label.
constexpr float MotorRpm = 280;
// Counts per wheel turn = 44 per motor turn x gearbox ratio.
// 280 RPM: 1:20.4, 897.6. One hand turn of the left wheel counted 894 on 22 December 2026.
// 210 RPM: the old pair measured 1493 and 1427. Any other motor: turn each wheel
// once by hand and put the count change from Monitor here.
// Encoder direction for a forward turn. The 280 RPM pair counts opposite to the old one.
constexpr int8_t EncoderSign[] = {MotorRpm == 210 ? -1 : 1, MotorRpm == 210 ? 1 : -1};
constexpr float EncoderCpr[] = {MotorRpm == 210 ? 1493.0f : 898.0f, MotorRpm == 210 ? 1427.0f : 898.0f};
// Only uninterrupted, valid dual-wheel samples can establish no rotation.
constexpr bool UseEncoderProgress = true;
constexpr uint32_t EncoderSampleMs = 20;
constexpr unsigned MaxInvalidPerSample = 0;
constexpr float EffectiveRadiusM[] = {0.0325f, 0.0325f}; // Owner-confirmed nominal wheel radii.
constexpr float EffectiveTrackM = 0.234f; // Owner-confirmed nominal center-to-center track.
// Adaptive speed PID. Gains act on speed normalized by each wheel's own top
// speed, learned while driving, so a different motor needs no retuning.
constexpr float PidKp = 1.2f, PidKi = 6.0f, PidKd = 0.012f;
// Team choices for the Neural Fighter.
constexpr bool FrontPriority = true, ZigzagSearch = true;
constexpr float FrontTrim = 0.35f, ZigzagSteer = 0.45f;
constexpr uint32_t ZigzagMs = 350;
constexpr float BalanceRate = 2.0f, BalanceLimit = 0.35f; // Straight running at full stick
constexpr float FullEffort = 0.97f;       // At or above this the slower wheel always gets 255
constexpr uint8_t LearnSamples = 6;       // Steady encoder frames before learning top speed
constexpr uint8_t WrongWaySamples = 25;   // Encoder disagrees with DIR: drive open loop
constexpr bool AllowMemoryYaw = false;
constexpr bool AllowHeadingAssist = false;
constexpr float HeadingGain = 0.65f, HeadingTrimLimit = 0.20f;
constexpr float StraightSteeringBand = 0.04f;

// Sensor acquisition and filtering. Sample asserted edges on every control pass.
constexpr uint32_t IrClearSampleMs = 3, ButtonDebounceMs = 25, ButtonStopMs = 10;
constexpr uint8_t IrClearSamples = 3;
// White for this long without a break is a broken or misplaced sensor, not an edge.
// It is ignored until it reads black again. Edge recovery takes far less.
constexpr uint32_t IrStuckMs = 1500;
constexpr uint16_t WireTimeoutMs = 4, TofLibraryTimeoutMs = 15;
constexpr uint32_t TofBudgetUs = 20000, TofPeriodMs = 25, TofPollMs = 2;
constexpr uint32_t TofTimeoutMs = 150, TofRecoveryMs = 2000;
constexpr uint32_t TargetFreshMs = 220, LostTargetMs = 650;
constexpr float TofMinMm = 30, TofMaxMm = 3000, DetectMm = 1250;
constexpr uint8_t ConfirmSamples = 2;
constexpr float RangeFilterAlpha = 0.45f, MaxRangeJumpMm = 270, ClosingAlpha = 0.25f;

// Signed axes 1/2/3 select sensor X/Y/Z. Set a right-handed mapping for robot X/Y/Z.
// Native readings are exposed even when the mounting map or gyro bias is unknown.
constexpr int8_t ImuAxes[] = {1, -2, -3};
constexpr bool GyroBiasKnown = true;
constexpr float GyroBiasDps[] = {6.46972f, -4.26413f, 1.3906f};              // Robot axes after mapping
constexpr uint32_t ImuPeriodMs = 20, ImuFreshMs = 120, OledPeriodMs = 350;
// Peak step identification requires a loaded impact threshold. Zero reports
// the measured acceleration change only, never a contact or motor decision.
constexpr float ImpactStepG = 0;
constexpr float VibrationAlpha = 0.08f, SlipYawThreshold = 0.6f;
constexpr float AccelerationGateMinG = 0.85f, AccelerationGateMaxG = 1.15f;
constexpr bool EnableTiltStop = false;
constexpr float TiltLimitRad = 0.65f;

// Network and serial timing
constexpr uint16_t HttpPort = 80;
// Still a dead-man lease, but wide enough for ordinary Wi-Fi retransmissions.
constexpr uint32_t ManualTimeoutMs = 600, ManualAgeMs = 500, CommandAgeMs = 1500;
constexpr uint32_t HttpDeadlineMs = 600, StationPollMs = 60, SerialPeriodMs = 1000;
constexpr float NeutralBand = 0.025f;

constexpr uint32_t DefaultStartMs = 0, MinStartMs = 0, MaxStartMs = 60000;
constexpr uint32_t SearchSweepMs = 1100, OpeningMs = 950;
constexpr uint32_t FeintMs = 310;
constexpr uint32_t ProgressMs = 480, ProgressRecoveryMs = 320, MatchLimitMs = 0;
constexpr uint8_t MaxProgressRetries = 2;
// Search only speeds up on explicit, current no-return coverage.
// These policy choices are evaluated in simulation, not motor calibrations.
// Extra clear-sector coverage, limited to a fresh, unobstructed sweep.
// The prediction horizon never authorizes forward drive or contact.
constexpr uint32_t ClearSpanMs = 3300;
constexpr float ForecastMs = 45.0f;
constexpr float ClearScan = 0.50f;
constexpr uint32_t RecheckMs = 95;
constexpr float PursuitEffort = 0.60f;
constexpr uint32_t CutMs = 140;
constexpr float CutSteer = 0.07f;
constexpr float SearchEffort = 0.45f, AlignEffort = 0.60f, AlignMin = 0.28f;
constexpr float ApproachEffort = 0.85f, PushEffort = 1.0f, OpeningEffort = 0.70f;
constexpr float EdgeEffort = 1.0f, RecoveryTurnEffort = 0.60f, FlankSteering = 0.24f;
// Three distinct near returns support a straight push request, not proof
// of contact, current headroom or traction. MaxDuty remains the only limit.
constexpr uint8_t SustainedCloseSamples = ConfirmSamples + 1;
constexpr float PushReleaseMm = 27.0f; // small threshold hysteresis
constexpr float SwitchMargin = 0.10f; // incumbent tolerance on distance/confidence cost
constexpr float TrackGain = 1.4f, AlignThresholdRad = 0.50f, CloseMm = 140, DefensiveMm = 460;
constexpr float DefensiveClosingMmPerSec = 180, SideHuntOffsetRad = 0.25f;
constexpr float ProgressRangeMm = 65, ProgressYawRad = 0.16f;
constexpr float ProgressEffort = 0.20f;

// 5. Mechanical geometry (coordinates in mm, motion calculations in SI)
struct PointMm { float x, y, z; };
// A half field of view of zero records an unknown optical footprint.
struct TofPose { PointMm origin; float yawRad, rangeOffsetMm, halfFovRad; };
constexpr float Pi = 3.14159265358979323846f;
constexpr float NominalRadiusM = 0.0325f, NominalTrackM = 0.234f;
constexpr float FrontBoundaryMm = 107, RearBoundaryMm = -112.3f, HalfWidthMm = 130;
// The 1500 mm label may refer to either diameter. Never infer pose from it.
constexpr float ArenaLabelMm = 1500, ArenaEdgeWidthMm = 50;
constexpr float ArenaRadiusMm = ArenaLabelMm / 2; // legacy API label radius
constexpr float blackDiameterMm(bool labelIsOuter) {
  return ArenaLabelMm - (labelIsOuter ? 2 * ArenaEdgeWidthMm : 0);
}
constexpr PointMm IrPosition[] = {{36.5f,80,5.5f}, {36.5f,-80,5.5f},
                                  {-101,77,5.5f}, {-101,-77,5.5f}};
constexpr TofPose TofPosition[] = {{{42.5f,0,88},0,0,0}, {{-12.5f,103,88},Pi/2,0,0},
                                   {{-12.5f,-103,88},-Pi/2,0,0}};
constexpr PointMm ImuPosition = {-17.1f,0,70};

const char *const ModeName[] = {"MONITOR", "MANUAL", "AUTONOMOUS"};
const char *const StateName[] = {"DISARMED","COUNTDOWN","SEARCH","ALIGN","APPROACH",
  "PUSH","EDGE_RECOVERY","MANUAL","FAULT","FINISHED"};
const char *const StrategyName[] = {"Direct Attack","Left Flank","Right Flank",
  "Fake Right","Fake Left","Defensive Counter","Side Hunting","Randomized Opening",
  "Adaptive","Reverse Feint","Neural Fighter"};
constexpr uint8_t StrategyCount = 11, NeuralStrategy = 11;
const char *const RangeName[] = {"WAITING","VALID","NO_TARGET","INVALID","TIMEOUT",
  "COMMUNICATION_ERROR","DEVICE_ERROR","STALE","RECOVERING","DISCONNECTED","OFF"};
Mode mode = Mode::Autonomous; // Ready for a deliberate physical start; state is still disarmed.
State state = State::Disarmed;
Link manualLink = Link::None;
uint32_t stateAt, controlEpoch, lastSeq, startDelayMs = DefaultStartMs;
uint32_t countdownDurationMs = DefaultStartMs;
constexpr uint8_t DefaultStrategy = NeuralStrategy; // Trained policy on every boot.
uint8_t strategy = DefaultStrategy, openingStrategy = DefaultStrategy, adaptiveStrategy = 1;
uint32_t matchesStarted, fightStartedAt, lastFightMs;
bool matchInProgress;
const char *fault = nullptr;
const char *lastStop = "BOOT";
bool pwmReady[2], watchdogReady, hardFault, buttonRaw, buttonPressed, buttonStartPending;
bool speedPid = true; // Self-calibrating, open loop until the first speed is learned
bool headingAssist, oledReady, wifiReady, i2cReady;
uint8_t stations;
uint32_t transportErrors, rejectedCommands, lastDriveAt;
// Volatile participation, separate from physical power and from STOP.
constexpr uint16_t AllSensors = 0x3ff, IrBits = 0x78, EncoderBits = 0x300;
uint16_t sensorMask = AllSensors & ~0x4; // right ToF off
bool enabledBit(uint8_t bit) { return sensorMask & (1u << bit); }
bool edgeCoverage() { return (sensorMask & IrBits) == IrBits; }
void applySensors(uint16_t mask, uint32_t now);
void resetFeedback();
void resetHeadingFrame();
bool manualNeutral;
float requested[2];
uint32_t lastControlAt, maxControlGapMs, maxLoopWorkUs;
uint32_t preferenceChangeAt;
bool preferencesDirty;
// Explicit declarations keep Arduino's automatic prototype generation from
// placing signatures that use sketch-defined types before their definitions.
struct Range;
struct Packet;
struct Output;
struct CommandResult;
struct HttpRequest;
const char *startAuto(uint32_t now, uint32_t seed, uint32_t delayMs);
void stopMotion(uint32_t now, const char *reason, State next = State::Disarmed);
void motorMix(float throttle, float steering, float scale = 1.0f);
bool writeReg(uint8_t address, uint16_t reg, uint8_t value, bool wide = false);
bool readRegs(uint8_t address, uint16_t reg, uint8_t *out, uint8_t length, bool wide = false);
void invalidateRange(Range &range, RangeState status);
RangeState rangeStatus(const Range &range, uint32_t now);
bool parsePacket(char *cursor, Packet &packet);
const char *stringField(const Packet &p, const char *key);
bool uintField(const Packet &p, const char *key, uint32_t &result);
bool boolField(const Packet &p, const char *key, bool &result);
bool numberField(const Packet &p, const char *key, float &result);
void writeCustomText(Output &out);
void writeConfig(Output &out);
void vectorJson(Output &out, const float values[3], bool valid);
void writeStatus(Output &out, uint32_t now);
int hexDigit(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

CommandResult executeCommand(const Packet &p, Link link, uint32_t now);
void writeCommandResult(Output &out, CommandResult result);
void completeHttp(HttpRequest &r, int status, Output &out);
void httpError(HttpRequest &r, int status, const char *reason);
void parseHttpHeader(HttpRequest &r);

uint32_t elapsed(uint32_t now, uint32_t then) { return now - then; }

// Trained parameters. simulation/embed.py rewrites the block between markers.
// Inputs, memory and hidden units of the policy network, then ten bounded
// tactical settings trained together with it. Values are thousandths.
constexpr int NeuralIn = 24, NeuralMem = 4, NeuralHid = 20, NeuralOut = 2 + NeuralMem;
enum Tune : uint8_t { TuneBackMs, TuneForwardMs, TuneTurnMs, TuneBackSteer, TuneSideSteer,
  TuneScanTurn, TuneScanDrive, TuneMemoryMs, TuneSideDrive, TuneFrontSteer, TuneCount };
constexpr int NeuralNet = (NeuralIn + NeuralMem + 1) * NeuralHid + (NeuralHid + 1) * NeuralOut;
constexpr int NeuralSize = NeuralNet + TuneCount;
constexpr float TuneRange[TuneCount][2] = {{60,420},{40,350},{60,450},{0,.8f},{.1f,1},
  {.25f,1},{0,.7f},{150,1500},{-.4f,.6f},{0,.8f}};
// BEGIN NEURAL WEIGHTS
constexpr int16_t NeuralWeights[NeuralSize] = {
  258,-37,-18,-76,-465,-317,-151,652,-72,-377,9,89,-272,-369,279,22,-424,2,-698,-486,
  -680,94,-532,203,94,82,-623,-538,-23,-414,-335,-204,-35,-397,-3,-238,-127,301,-411,-95,
  243,-99,-428,259,645,-560,-29,179,-223,469,235,-285,147,329,-13,332,-405,544,600,-403,
  -106,-163,92,-234,129,250,408,245,-102,-477,89,-473,-376,-183,615,8,2,-432,192,522,
  -474,115,30,487,226,-156,151,-523,453,599,-338,50,-261,269,353,178,-276,-86,-373,-1099,
  127,-295,129,869,-358,-93,-142,498,-51,-139,248,270,-232,-174,-237,-617,277,-397,225,-26,
  42,-114,-48,-789,-641,136,-313,327,-367,194,-238,317,352,-731,283,631,-205,23,15,-277,
  292,-165,0,-199,-306,-489,348,225,177,-252,-338,-197,-226,40,-87,94,-226,-353,233,-240,
  -505,328,333,-519,-122,-89,-1242,-40,-8,253,9,-65,-32,45,-319,-318,616,-180,67,-17,
  186,18,227,-292,79,-320,759,152,-57,-193,-675,334,440,-104,200,620,503,337,-776,963,
  -281,193,75,181,945,312,-669,-810,362,-769,-112,360,-542,-400,-380,-270,-98,-5,-70,-156,
  -407,-149,-545,201,-274,158,-119,-188,-519,-377,184,-291,-264,142,654,-841,179,-26,274,-678,
  -203,215,-341,-293,12,487,99,-770,-125,-472,-1096,-176,385,5,-257,-520,293,-103,128,183,
  184,360,413,268,-263,250,-316,487,-560,-68,-185,-402,718,439,-201,193,399,-632,225,-47,
  -85,-203,146,-386,294,-201,-333,133,-379,-354,-751,554,662,428,-61,-117,-82,24,-73,6,
  307,424,145,-116,-517,657,-150,127,-103,-302,47,-17,-278,315,-89,189,-377,-302,-109,267,
  -516,461,688,-295,-144,-206,19,-25,141,1010,353,-210,-127,-238,-221,-507,445,-439,698,812,
  -71,-191,507,-223,-396,-504,431,390,261,-176,-388,-66,331,181,321,11,-122,218,206,155,
  185,480,-3,-63,-712,391,-646,-484,77,182,-310,-487,-115,-159,-255,845,-153,-250,-648,-176,
  130,-111,-42,-343,454,269,572,-281,146,-34,-225,200,-294,-669,73,0,213,293,-775,-226,
  584,319,-132,355,-195,-70,-572,448,96,-385,805,188,674,22,-238,-364,727,343,516,-416,
  360,-459,-120,233,-445,-85,-77,-137,-195,-460,2,45,-131,144,-545,-424,-106,615,-678,126,
  -305,-788,784,101,828,-545,40,77,-387,256,-336,22,72,-318,-46,-104,280,-483,60,-324,
  575,-400,-512,125,534,-365,-596,-181,-399,404,-264,-524,364,-155,213,-50,-780,-941,356,-23,
  193,-338,378,-1,807,-554,-611,-319,-402,501,-1,-596,-819,-189,468,-537,298,-107,544,-614,
  130,-384,-411,305,521,-161,-287,-841,-257,-15,241,8,-182,-56,-128,290,777,-143,-408,-239,
  -129,-206,-98,-286,-221,147,-40,-249,-713,-261,-204,-469,225,1,-319,231,-213,-353,-172,-605,
  -142,29,-31,-38,-717,-260,-441,-264,65,-240,-122,2,-79,-166,-53,-734,280,284,-311,421,
  -324,61,489,73,305,-267,-40,125,186,-143,-337,427,-16,-1045,161,-788,-620,-288,237,-199,
  26,46,156,-30,192,70,197,290,126,211,90,344,-20,-351,122,-145,-36,-28,136,35,
  319,-210,-195,37,139,125,152,227,-47,272,-182,183,152,-187,396,-31,394,-452,-102,-9,
  -65,-63,-15,-9,-111,-123,87,146,-92,-90,122,75,-331,436,115,82,-97,345,-150,2,
  44,64,-353,-224,5,-42,193,192,-48,-239,390,-446,190,-196,-264,92,-199,290,-412,182,
  376,186,40,-121,155,323,-98,160,208,-288,1,49,7,155,53,77,-234,121,177,-14,
  -178,99,-234,-48,-17,147,17,215,148,157,-145,-45,-201,-116,443,453,112,-92,-168,9,
  254,321,-34,-215,37,150,-662,-768,1565,-71,810,1143,1476,902,-617,-2924
};
// END NEURAL WEIGHTS
float weight(int i) { return NeuralWeights[i] * .001f; }
float tune(int t) {
  const float unit = 1 / (1 + expf(-weight(NeuralNet + t)));
  return TuneRange[t][0] + unit * (TuneRange[t][1] - TuneRange[t][0]);
}

float wrapAngle(float value) {
  return remainderf(value, 2 * Pi);
}

void setState(State next, uint32_t now) {
  if (state != next) {
    state = next;
    stateAt = now;
  }
}

bool active() {
  return state != State::Disarmed && state != State::Finished && state != State::Fault;
}

// 6. Motor control
struct Motor {
  float effort;
  uint8_t duty;
  int8_t direction;
  uint32_t zeroAt;
};
Motor motor[2];

bool validSign(int value) { return value == -1 || value == 1; }

bool motionConfigured() {
  return watchdogReady && pwmReady[0] && pwmReady[1] && MaxDuty > 0 &&
         validSign(ForwardLevel[0]) && validSign(ForwardLevel[1]);
}

void setDuty(uint8_t index, uint8_t duty, uint32_t now) {
  Motor &wheel = motor[index];
  if (duty == wheel.duty) return;
  if (!ledcWrite(PwmPin[index], duty)) {
    // Drop the failed LEDC output back to a driven LOW.
    ledcDetach(PwmPin[index]);
    pinMode(PwmPin[index], OUTPUT);
    digitalWrite(PwmPin[index], LOW);
    pwmReady[index] = false;
    hardFault = true;
    fault = "PWM_WRITE";
    duty = 0;
  }
  if (!duty) wheel.zeroAt = now;
  wheel.duty = duty;
}

void zeroMotion(uint32_t now) {
  for (uint8_t i = 0; i < 2; ++i) {
    requested[i] = 0;
    motor[i].effort = 0;
    setDuty(i, 0, now);
  }
}

void stopMotion(uint32_t now, const char *reason, State next) {
  zeroMotion(now);
  resetFeedback();
  manualLink = Link::None;
  manualNeutral = false;
  buttonStartPending = false;
  ++controlEpoch; // Invalidate queued arm/start/drive messages.
  lastSeq = 0;
  lastStop = reason;
  if (matchInProgress) {
    lastFightMs = elapsed(now, fightStartedAt);
    matchInProgress = false;
  }
  if (hardFault) next = State::Fault;
  if (next == State::Fault) {
    if (!hardFault || !fault) fault = reason;
  } else fault = nullptr;
  setState(next, now);
}

void motorMix(float throttle, float steering, float scale) {
  float left = throttle + steering;
  float right = throttle - steering;
  const float divisor = fmaxf(1, fmaxf(fabsf(left), fabsf(right)));
  requested[0] = scale * left / divisor;
  requested[1] = scale * right / divisor;
}

void updateMotor(uint8_t index, float command, float dt, uint32_t now) {
  Motor &wheel = motor[index];
  const int8_t sign = (command > 0) - (command < 0);
  // Once the complete zero-duty interval has elapsed, the first normal
  // ramp step can be applied on this pass instead of waiting another tick.
  if (sign && wheel.direction && sign != wheel.direction && !wheel.duty &&
      elapsed(now, wheel.zeroAt) >= ReverseMs) {
    wheel.direction = sign;
    wheel.effort = 0;
    digitalWrite(DirPin[index], sign * ForwardLevel[index] > 0 ? HIGH : LOW);
    dt = fminf(dt, ControlMs * 0.001f);
  }
  const bool reversing = sign && wheel.direction && sign != wheel.direction;
  const float goal = reversing ? 0 : fabsf(command) * MaxDuty;
  const float difference = goal - wheel.effort;
  wheel.effort += constrain(difference, -DecelDutyPerSec * dt, AccelDutyPerSec * dt);
  const uint8_t duty = lroundf(wheel.effort);
  if (!duty && (reversing || !sign)) wheel.effort = 0;
  if (sign && !wheel.direction) {
    digitalWrite(DirPin[index], sign * ForwardLevel[index] > 0 ? HIGH : LOW);
    wheel.direction = sign;
  }
  setDuty(index, duty, now);
}

void initMotors() {
  for (uint8_t i = 0; i < 2; ++i) {
    pinMode(PwmPin[i], OUTPUT);
    digitalWrite(PwmPin[i], LOW);
    pinMode(DirPin[i], OUTPUT);
    digitalWrite(DirPin[i], LOW);
    pwmReady[i] = ledcAttach(PwmPin[i], PwmHz, PwmBits);
    if (pwmReady[i] && !ledcWrite(PwmPin[i], 0)) {
      ledcDetach(PwmPin[i]);
      pwmReady[i] = false;
    }
    if (!pwmReady[i]) {
      pinMode(PwmPin[i], OUTPUT);
      digitalWrite(PwmPin[i], LOW);
      hardFault = true;
      fault = "PWM_INIT";
    }
  }
}

// 7. Encoder processing
// Keep the ISR table and state in RAM. Both channels trigger on each edge.
DRAM_ATTR const int8_t Quadrature[16] = {0,1,-1,0,-1,0,0,1,1,0,0,-1,0,-1,1,0};
struct Encoder {
  volatile uint32_t count, invalid, changes;
  bool prime, sampled;
  uint32_t sampleMs;
  volatile uint8_t previous;
  uint32_t sample, badSample, baseline, badBaseline;
  int32_t delta;
  int64_t total;
  float rpm, speed;
};
Encoder enc[2];
portMUX_TYPE encoderLock = portMUX_INITIALIZER_UNLOCKED;
uint32_t encoderAt;
float encoderDt;
bool encoderSampled, odometryValid;
float odomX, odomY, odomYaw, odomV, odomOmega, yawMismatch, turnMismatch = NAN;
bool slipEstimate;

template<uint8_t Index, uint8_t A, uint8_t B>
void ARDUINO_ISR_ATTR encoderEdge() {
  const uint8_t current = (digitalRead(A) << 1) | digitalRead(B);
  portENTER_CRITICAL_ISR(&encoderLock);
  const uint8_t old = enc[Index].previous;
  if ((old ^ current) == 3) enc[Index].invalid = enc[Index].invalid + 1;
  else enc[Index].count += Quadrature[(old << 2) | current];
  // Include direction changes that cancel between RPM samples.
  if (current != old) enc[Index].changes = enc[Index].changes + 1;
  enc[Index].previous = current;
  portEXIT_CRITICAL_ISR(&encoderLock);
}

void initEncoders() {
  for (uint8_t i = 0; i < 2; ++i) {
    pinMode(EncoderPin[i][0], INPUT);
    pinMode(EncoderPin[i][1], INPUT);
    enc[i].previous = (digitalRead(EncoderPin[i][0]) << 1) | digitalRead(EncoderPin[i][1]);
    enc[i].rpm = enc[i].speed = NAN;
  }
  attachInterrupt(EncoderPin[0][0], encoderEdge<0,EncoderPin[0][0],EncoderPin[0][1]>, CHANGE);
  attachInterrupt(EncoderPin[0][1], encoderEdge<0,EncoderPin[0][0],EncoderPin[0][1]>, CHANGE);
  attachInterrupt(EncoderPin[1][0], encoderEdge<1,EncoderPin[1][0],EncoderPin[1][1]>, CHANGE);
  attachInterrupt(EncoderPin[1][1], encoderEdge<1,EncoderPin[1][0],EncoderPin[1][1]>, CHANGE);
}

// Store demand and actual output at the encoder boundary, before the next control tick.
int16_t snapshotDemand[2], snapshotDuty[2];
void sampleEncoders(uint32_t nowUs) {
  const uint32_t period = elapsed(nowUs, encoderAt);
  if (period < EncoderSampleMs * 1000) return;
  const bool freshPeriod = encoderAt && period <= EncoderSampleMs * 3000;
  encoderAt = nowUs;
  encoderDt = period * 1e-6f;
  portENTER_CRITICAL(&encoderLock);
  for (Encoder &wheel : enc) {
    wheel.sample = wheel.count;
    wheel.badSample = wheel.invalid;
  }
  portEXIT_CRITICAL(&encoderLock);
  const uint32_t sampledAt = millis(); // Simultaneous encoder snapshot.
  for (uint8_t i = 0; i < 2; ++i) {
    snapshotDemand[i] = lroundf(requested[i] * MaxDuty);
    snapshotDuty[i] = int(motor[i].direction) * int(motor[i].duty);
    Encoder &wheel = enc[i];
    wheel.rpm = wheel.speed = NAN;
    if (!enabledBit(8 + i)) continue;
    if (wheel.prime) {
      wheel.baseline = wheel.sample;
      wheel.badBaseline = wheel.badSample;
      wheel.prime = false;
      continue;
    }
    wheel.sampled = true;
    wheel.sampleMs = sampledAt;
    const uint32_t rawDelta = wheel.sample - wheel.baseline;
    wheel.delta = rawDelta <= INT32_MAX ? int32_t(rawDelta) :
                  -1 - int32_t(UINT32_MAX - rawDelta);
    wheel.total += wheel.delta;
    wheel.baseline = wheel.sample;
    const uint32_t bad = wheel.badSample - wheel.badBaseline;
    wheel.badBaseline = wheel.badSample;
    if (rawDelta != 0x80000000u && freshPeriod && bad <= MaxInvalidPerSample && validSign(EncoderSign[i]) && EncoderCpr[i] > 0) {
      wheel.rpm = float(wheel.delta) * EncoderSign[i] * 60.0f / (EncoderCpr[i] * encoderDt);
      if (EffectiveRadiusM[i] > 0) wheel.speed = 2 * Pi * EffectiveRadiusM[i] * wheel.rpm / 60;
    }
  }
  encoderSampled = true;
}

// 8. IR sensor processing and physical Start/STOP button
struct IrReading { bool raw, edge; uint8_t clear; uint32_t sampledAt; bool stuck; uint32_t whiteSince; };
IrReading ir[4];
uint8_t edgeMask, unknownIrMask, stuckIrMask;
uint32_t buttonChangeAt, irReadAt;

void serviceIr(uint32_t now) {
  irReadAt = now;
  edgeMask = unknownIrMask = stuckIrMask = 0;
  for (uint8_t i = 0; i < 4; ++i) {
    IrReading &line = ir[i];
    if (!enabledBit(3 + i)) { unknownIrMask |= 1 << i; continue; }
    line.raw = digitalRead(IrPin[i]);
    if (EdgeLevel[i] != 0 && EdgeLevel[i] != 1) {
      unknownIrMask |= 1 << i;
      continue;
    }
    if (line.raw == EdgeLevel[i]) {
      if (!line.edge || !line.whiteSince) line.whiteSince = now ? now : 1;
      line.edge = true;
      line.clear = 0;
      line.sampledAt = now;
      if (elapsed(now, line.whiteSince) >= IrStuckMs) line.stuck = true;
    } else {
      line.stuck = false;
      line.whiteSince = 0;
      if (elapsed(now, line.sampledAt) >= IrClearSampleMs) {
        line.sampledAt = now;
        if (line.clear < IrClearSamples && ++line.clear == IrClearSamples) line.edge = false;
      }
    }
    if (line.stuck) stuckIrMask |= 1 << i;
    else if (line.edge) edgeMask |= 1 << i;
  }
}

bool irStable() {
  if (unknownIrMask || edgeMask) return false;
  for (const IrReading &line : ir) if (line.clear < IrClearSamples) return false;
  return true;
}

void serviceButton(uint32_t now) {
  // The switch latches, so either steady level is normal. Only a confirmed
  // change acts. Motor noise shorter than ButtonStopMs cannot stop a run.
  const bool raw = digitalRead(ButtonPin) == LOW;
  if (raw != buttonRaw) {
    buttonRaw = raw;
    buttonChangeAt = now;
  }
  if (raw == buttonPressed) { buttonStartPending = false; return; }
  if (active()) {
    if (elapsed(now, buttonChangeAt) < ButtonStopMs) return;
    buttonPressed = raw;
    stopMotion(now, "PHYSICAL_STOP");
    return;
  }
  buttonStartPending = raw && mode == Mode::Autonomous;
  if (elapsed(now, buttonChangeAt) < ButtonDebounceMs) return;
  buttonPressed = raw;
  if (!buttonStartPending) return;
  buttonStartPending = false;
  const char *reason = startAuto(now, esp_random(), startDelayMs);
  if (reason) lastStop = reason;
}

// Start fast. Repeated transfer errors drop the bus to its old speed for good.
uint8_t busFaults;
void noteBusFault() {
  if (busFaults < 8 && ++busFaults == 8) Wire.setClock(BusSafeHz);
}

bool selectMux(uint8_t channel) {
  Wire.beginTransmission(Mux);
  Wire.write(1 << channel);
  if (Wire.endTransmission() == 0) return true;
  noteBusFault();
  return false;
}

bool writeReg(uint8_t address, uint16_t reg, uint8_t value, bool wide) {
  Wire.beginTransmission(address);
  if (wide) Wire.write(reg >> 8);
  Wire.write(reg & 0xFF);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t address, uint16_t reg, uint8_t *out, uint8_t length, bool wide) {
  Wire.beginTransmission(address);
  if (wide) Wire.write(reg >> 8);
  Wire.write(reg & 0xFF);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(address, length) != length) return false;
  for (uint8_t i = 0; i < length; ++i) {
    const int byteRead = Wire.read();
    if (byteRead < 0) return false;
    out[i] = byteRead;
  }
  return true;
}

uint16_t bigEndian(const uint8_t *data) {
  return (uint16_t(data[0]) << 8) | data[1];
}


// 9. ToF sensor processing
struct Range {
  VL53L1X sensor;
  RangeState status = RangeState::Waiting;
  bool initialized, measured, discardPending, muxError;
  uint8_t hits, closeHits, sensorCode = 255;
  uint32_t acquisitionAt, recoveryAt, frameStartedAt, lastProbeAt;
  float mm = NAN, closing = NAN, lastRaw = NAN;
};
Range tof[3];
uint32_t tofAt;
uint8_t nextTof;

void invalidateRange(Range &range, RangeState status) {
  range.status = status;
  range.hits = range.closeHits = 0;
  range.mm = range.closing = range.lastRaw = NAN;
}

RangeState tofBusStatus(uint8_t code) {
  noteBusFault();
  // Arduino Wire code 2 indicates an address NACK, not a diagnosis of the wiring.
  return code == 2 ? RangeState::Disconnected : RangeState::CommunicationError;
}

void initTofChannel(uint8_t index) {
  Range &range = tof[index];
  range.sensor = VL53L1X{};
  range.sensor.setTimeout(TofLibraryTimeoutMs);
  range.initialized = range.measured = range.discardPending = false;
  range.sensorCode = 255;
  range.recoveryAt = millis();
  invalidateRange(range, RangeState::CommunicationError);
  range.muxError = !selectMux(TofChannel[index]);
  if (range.muxError) return;
  if (!range.sensor.init() || !range.sensor.setDistanceMode(VL53L1X::Short) ||
      !range.sensor.setMeasurementTimingBudget(TofBudgetUs)) {
    range.status = range.sensor.timeoutOccurred() ? RangeState::Timeout :
                   (range.sensor.busError() ? tofBusStatus(range.sensor.busError()) : RangeState::DeviceError);
    return;
  }
  range.sensor.startContinuous(TofPeriodMs);
  range.initialized = range.sensor.busError() == 0;
  range.status = range.initialized ? RangeState::Waiting : tofBusStatus(range.sensor.busError());
  range.acquisitionAt = millis();
}

bool rangeNeedsRecovery(RangeState status) {
  return status == RangeState::Timeout || status == RangeState::CommunicationError ||
         status == RangeState::DeviceError || status == RangeState::Disconnected;
}

RangeState rangeStatus(const Range &range, uint32_t now) {
  if (range.initialized && elapsed(now, range.acquisitionAt) > TargetFreshMs &&
      (range.status == RangeState::Valid || range.status == RangeState::NoTarget ||
       range.status == RangeState::Invalid)) return RangeState::Stale;
  return range.status;
}

void readTof(uint8_t index, uint32_t now) {
  Range &range = tof[index];
  if (!enabledBit(index)) return;
  if (range.status == RangeState::Recovering) {
    if (!active() && !buttonStartPending) initTofChannel(index);
    return;
  }
  if (rangeNeedsRecovery(range.status)) {
    // During Manual, an initialized sensor can retry normal acquisition at
    // most once per cooldown. Full sensor initialization is idle-only.
    if (elapsed(now, range.recoveryAt) < TofRecoveryMs) return;
    if (!active()) {
      range.status = RangeState::Recovering;
      return;
    }
    range.recoveryAt = now;
  }
  if (!range.initialized) return;
  range.muxError = !selectMux(TofChannel[index]);
  if (range.muxError) {
    invalidateRange(range, RangeState::CommunicationError);
    return;
  }
  range.sensor.clearBusError();
  const uint8_t ready = range.sensor.readReg(VL53L1X::GPIO__TIO_HV_STATUS);
  if (range.sensor.busError()) {
    invalidateRange(range, tofBusStatus(range.sensor.busError()));
    return;
  }
  if (ready & 1) {
    if (elapsed(now, range.acquisitionAt) > TofTimeoutMs) invalidateRange(range, RangeState::Timeout);
    return;
  }
  // The bundled driver checks all result bytes and the acknowledgement.
  // It exposes no reading if any transaction in this acquisition failed.
  const uint16_t sample = range.sensor.read(false);
  if (range.sensor.busError()) {
    invalidateRange(range, tofBusStatus(range.sensor.busError()));
    return;
  }
  const VL53L1X::RangeStatus code = range.sensor.ranging_data.range_status;
  const uint32_t stamp = millis();
  const uint32_t age = elapsed(stamp, range.acquisitionAt);
  if (range.discardPending) {
    // The device kept ranging while excluded. Flush the latched pre-enable result.
    range.discardPending = false;
    range.acquisitionAt = stamp;
    return;
  }
  range.measured = true;
  range.acquisitionAt = stamp;
  range.frameStartedAt = now;
  range.sensorCode = code;
  const float mm = sample + TofPosition[index].rangeOffsetMm;
  if (code == VL53L1X::SynchronizationInt || code == VL53L1X::RangeValidNoWrapCheckFail)
    invalidateRange(range, RangeState::Waiting);
  else if (code == VL53L1X::HardwareFail) invalidateRange(range, RangeState::DeviceError);
  else if (code == VL53L1X::OutOfBoundsFail || code == VL53L1X::SignalFail) {
    invalidateRange(range, RangeState::NoTarget);
  } else if (code != VL53L1X::RangeValid || mm < TofMinMm || mm > TofMaxMm) {
    invalidateRange(range, RangeState::Invalid);
  } else if (mm > DetectMm) {
    invalidateRange(range, RangeState::NoTarget);
    range.mm = mm;
  } else {
    const bool consecutive = age <= TofPeriodMs * 2 && range.status == RangeState::Valid &&
                             fabsf(mm - range.mm) <= MaxRangeJumpMm;
    if (consecutive && age > 0) {
      // Differentiate actual samples, not the lagging filtered position.
      const float rate = ((isfinite(range.lastRaw) ? range.lastRaw : range.mm) - mm) * 1000 / age;
      if (!isfinite(range.closing) || rate == 0 || (range.closing > 0) != (rate > 0))
        range.closing = rate * RangeFilterAlpha;
      else range.closing += ClosingAlpha * (rate - range.closing);
      range.mm += RangeFilterAlpha * (mm - range.mm);
      if (range.hits < ConfirmSamples) ++range.hits;
    } else {
      range.mm = mm;
      range.closing = NAN;
      range.hits = 1;
    }
    range.lastRaw = mm;
    if (mm > CloseMm) range.closeHits = 0;
    else if (!consecutive || !age) range.closeHits = 1;
    else if (range.closeHits < SustainedCloseSamples) ++range.closeHits;
    // Three independent near samples outweigh residual filter history.
    if (index == 0 && range.closeHits >= SustainedCloseSamples && range.mm > CloseMm)
      range.mm = mm;
    range.status = RangeState::Valid;
  }
}

bool tofOperational(uint32_t now) {
  if (!enabledBit(0)) return false;
  bool usable = false;
  for (const Range &range : tof) {
    if (range.status == RangeState::Off) continue;
    const RangeState outcome = rangeStatus(range, now);
    if (outcome == RangeState::Valid || outcome == RangeState::NoTarget) usable = true;
    else if (outcome != RangeState::Invalid) return false;
  }
  return usable;
}

// 10. IMU processing
struct ImuReading {
  bool initialized, valid, mapped, headingValid, yawClipped;
  float accel[3], gyro[3], robotAccel[3], robotGyro[3];
  double unwrappedRad;
  float yaw, pitch = NAN, roll = NAN, vibration, accelMean;
  float stepG = NAN;
  uint32_t sampledAt;
  uint8_t identity;
  const char *status = "WAITING";
};
ImuReading imu;
uint32_t imuAt;
// Windowed, advisory wheel/gyro comparison. Neither rate changes competition commands.
struct FusionWindow {
  bool primed;
  uint32_t sampleAt;
  float origin, difference = NAN, rate = NAN;
};
FusionWindow fusion;

bool axesConfigured() {
  int determinant = 1;
  uint8_t axis[3], used = 0;
  for (uint8_t i = 0; i < 3; ++i) {
    const int a = abs(ImuAxes[i]);
    if (a < 1 || a > 3 || (used & (1 << a))) return false;
    axis[i] = a;
    used |= 1 << a;
    if (ImuAxes[i] < 0) determinant = -determinant;
    for (uint8_t j = 0; j < i; ++j) if (axis[j] > axis[i]) determinant = -determinant;
  }
  return determinant == 1;
}

void initImu() {
  imu.mapped = axesConfigured();
  if (!selectMux(ImuChannel) || !readRegs(ImuAddress, 0x75, &imu.identity, 1)) {
    imu.status = "COMMUNICATION_ERROR";
    return;
  }
  if (imu.identity != 0x70) {
    imu.status = "DEVICE_ERROR";
    return;
  }
  imu.initialized = writeReg(ImuAddress, 0x6B, 0x01) && writeReg(ImuAddress, 0x1B, 0) &&
                    writeReg(ImuAddress, 0x1C, 0) && writeReg(ImuAddress, 0x1A, 0x03) &&
                    writeReg(ImuAddress, 0x1D, 0x03);
  imu.status = imu.initialized ? "WAITING" : "COMMUNICATION_ERROR";
}

void readImu(uint32_t now) {
  if (!enabledBit(7) || !imu.initialized) return;
  uint8_t bytes[14];
  if (!selectMux(ImuChannel) || !readRegs(ImuAddress, 0x3B, bytes, sizeof(bytes))) {
    imu.status = "COMMUNICATION_ERROR";
    imu.valid = imu.headingValid = false;
    resetHeadingFrame();
    return;
  }
  now = millis(); // Timestamp the completed transfer consistently with ToF.
  const int16_t rawZ = imu.mapped ? int16_t(bigEndian(bytes + 8 + 2 * (abs(ImuAxes[2]) - 1))) : 0;
  imu.yawClipped = rawZ == INT16_MIN || rawZ == INT16_MAX;
  const bool continuous = imu.valid && elapsed(now, imu.sampledAt) <= ImuFreshMs;
  float step2 = 0;
  for (uint8_t i = 0; i < 3; ++i) {
    const float prior = imu.accel[i];
    imu.accel[i] = int16_t(bigEndian(bytes + 2 * i)) / 16384.0f;
    step2 += sq(imu.accel[i] - prior);
    imu.gyro[i] = int16_t(bigEndian(bytes + 8 + 2 * i)) / 131.0f;
  }
  const float g = sqrtf(sq(imu.accel[0]) + sq(imu.accel[1]) + sq(imu.accel[2]));
  imu.stepG = continuous ? sqrtf(step2) : NAN;
  if (!continuous) {
    imu.accelMean = g;
    imu.vibration = 0;
  } else {
    const float residual = g - imu.accelMean;
    imu.accelMean += VibrationAlpha * residual;
    imu.vibration += VibrationAlpha * (sq(residual) - imu.vibration);
  }
  if (imu.mapped) {
    const float previousZ = imu.robotGyro[2];
    for (uint8_t i = 0; i < 3; ++i) {
      const int sign = ImuAxes[i] > 0 ? 1 : -1;
      const unsigned axis = abs(ImuAxes[i]) - 1;
      imu.robotAccel[i] = sign * imu.accel[axis];
      imu.robotGyro[i] = sign * imu.gyro[axis] - (GyroBiasKnown ? GyroBiasDps[i] : 0);
    }
    imu.pitch = imu.roll = NAN;
    if (g >= AccelerationGateMinG && g <= AccelerationGateMaxG) {
      imu.pitch = atan2f(-imu.robotAccel[0], hypotf(imu.robotAccel[1], imu.robotAccel[2]));
      imu.roll = atan2f(imu.robotAccel[1], imu.robotAccel[2]);
    }
    if (imu.yawClipped) {
      imu.headingValid = false;
      resetHeadingFrame();
    } else if (GyroBiasKnown) {
      const uint32_t dt = elapsed(now, imu.sampledAt);
      if (imu.headingValid && dt && dt <= ImuFreshMs) {
        const float step = .5f * (previousZ + imu.robotGyro[2]) * (Pi / 180) * (dt * .001f);
        imu.unwrappedRad += step;
        imu.yaw = wrapAngle(imu.yaw + step);
      } else {
        imu.unwrappedRad = 0;
        imu.yaw = 0;
        resetHeadingFrame(); // Never subtract a heading from a previous origin.
      }
      imu.headingValid = true;
    }
  }
  imu.sampledAt = now;
  imu.valid = true;
  imu.status = "VALID";
}

bool imuFresh(uint32_t now) {
  return imu.valid && elapsed(now, imu.sampledAt) <= ImuFreshMs;
}

bool headingFresh(uint32_t now) {
  return imu.headingValid && imuFresh(now);
}

// 11. OLED display
Adafruit_SSD1306 oled(128, 64, &Wire, -1, BusHz, BusHz);
constexpr uint16_t OledBytes = 128 * 64 / 8;
constexpr uint8_t OledChunk = 24;
uint16_t oledOffset = OledBytes, oledEnd = OledBytes;
uint8_t oledShadow[OledBytes];
bool oledSynced;

// Horizontal addressing can narrow columns on a single dirty page.
// Multiple pages keep the contiguous 128-byte stride of the framebuffer.
// Compare only with the last complete acknowledged frame.
bool changedPages(const uint8_t *pixels, uint16_t &first, uint16_t &end) {
  first = 0;
  end = OledBytes;
  if (!oledSynced) return true;
  while (first < end && !memcmp(pixels + first, oledShadow + first, 128)) first += 128;
  while (end > first && !memcmp(pixels + end - 128, oledShadow + end - 128, 128)) end -= 128;
  if (end - first == 128) {
    while (first < end && pixels[first] == oledShadow[first]) ++first;
    while (end > first && pixels[end-1] == oledShadow[end-1]) --end;
  }
  return end > first;
}
uint32_t oledAt, oledInitAt;
uint8_t oledProbe;
bool displayEnabled = true, oledError, oledPriority;
uint8_t displayMode;
constexpr uint8_t CustomDisplayMode = 6;
constexpr uint8_t DisplayModeCount = 7;
char customText[64];
Preferences preferences;
bool preferencesReady;
uint16_t storedDisplayPreferences;
uint32_t storedStartMs;

uint16_t encodePreferences() {
  return DefaultStrategy | (uint16_t(displayMode == CustomDisplayMode ? 0 : displayMode) << 4) | (uint16_t(displayEnabled) << 7);
}

void initPreferences() {
  preferencesReady = preferences.begin("sumo-new", false);
  if (!preferencesReady) return;
  storedStartMs = preferences.getUInt("startMs", DefaultStartMs);
  if (storedStartMs <= MaxStartMs) startDelayMs = storedStartMs;
  storedDisplayPreferences = preferences.getUShort("display", encodePreferences());
  const uint8_t storedStrategy = storedDisplayPreferences & 15;
  const uint8_t storedMode = (storedDisplayPreferences >> 4) & 7;
  if (storedStrategy < 1 || storedStrategy > StrategyCount || storedMode >= DisplayModeCount ||
      (storedDisplayPreferences & 0xff00)) return;
  displayMode = storedMode;
  displayEnabled = storedDisplayPreferences & 0x80;
}

void servicePreferences(uint32_t now) {
  if (!preferencesReady || !preferencesDirty || active() ||
      buttonStartPending || elapsed(now, preferenceChangeAt) < 750) return;
  const uint16_t value = encodePreferences();
  preferencesDirty = false;
  if (value != storedDisplayPreferences && preferences.putUShort("display", value) == sizeof(value)) {
    storedDisplayPreferences = value;
  }
  if (startDelayMs != storedStartMs && preferences.putUInt("startMs", startDelayMs) == sizeof(uint32_t)) {
    storedStartMs = startDelayMs;
  }
}

const char *shortRangeStatus(RangeState status) {
  switch (status) {
    case RangeState::Off: return "Off";
    case RangeState::Valid: return "Valid";
    case RangeState::NoTarget: return "No target";
    case RangeState::Waiting: return "Waiting";
    case RangeState::Recovering: return "Recovering";
    case RangeState::Invalid: return "Invalid";
    case RangeState::Stale: return "Stale";
    case RangeState::Disconnected: return "Disconnected";
    default: return "Sensor fault";
  }
}

uint32_t countdownRemaining(uint32_t now) {
  if (state != State::Countdown || elapsed(now, stateAt) >= countdownDurationMs) return 0;
  return countdownDurationMs - elapsed(now, stateAt);
}

void initOled() {
  oledInitAt = millis();
  oledReady = oledSynced = false;
  oledError = true;
  oledOffset = OledBytes;
  oledProbe = 255; // mux selection failed or not attempted
  if (!selectMux(OledChannel)) return;
  Wire.beginTransmission(OledAddress);
  oledProbe = Wire.endTransmission();
  if (oledProbe) return;
  oledReady = oled.begin(SSD1306_SWITCHCAPVCC, OledAddress, false, false);
  oledError = !oledReady;
  oledAt = millis() - OledPeriodMs;
  if (busFaults >= 8) Wire.setClock(BusSafeHz); // begin() restores the fast clock
}

bool oledCommands(const uint8_t *commands, uint8_t length) {
  Wire.beginTransmission(OledAddress);
  Wire.write(0x00);
  Wire.write(commands, length);
  return Wire.endTransmission() == 0;
}

void serviceOled(uint32_t now) {
  if (!oledReady) return;
  const bool critical = fault || state == State::Countdown;
  if (critical != oledPriority) {
    oledPriority = critical;
    oledAt = now - OledPeriodMs;
    oledOffset = OledBytes;
  }
  if (oledOffset == OledBytes) {
    if (elapsed(now, oledAt) < OledPeriodMs) return;
    oledAt = now;
    const bool show = displayEnabled || fault || state == State::Countdown;
    const uint8_t power = show ? SSD1306_DISPLAYON : SSD1306_DISPLAYOFF;
    oledError = !selectMux(OledChannel) || !oledCommands(&power, 1);
    if (!show || oledError) { oledSynced = false; return; }
    oled.clearDisplay();
    oled.setTextColor(SSD1306_WHITE);
    oled.setTextSize(1);
    oled.setTextWrap(false);
    oled.setCursor(0, 8);
    if (displayMode != CustomDisplayMode || fault || state == State::Countdown) {
      oled.println(RobotName);
      oled.println(RobotSubtitle);
    }
    if (fault || state == State::Countdown || displayMode < 2) {
      oled.printf("%s  %s\n", ModeName[uint8_t(mode)], stations ? "WiFi" :
                  (manualLink == Link::Usb ? "USB" : "OFFLINE"));
      oled.println(StateName[uint8_t(state)]);
      oled.println(StrategyName[strategy - 1]);
      if (fault) oled.println(fault);
      else if (state == State::Countdown) {
        oled.printf("Start in %lus\n", (unsigned long)((countdownRemaining(now) + 999) / 1000));
      } else if (displayMode == 1) {
        oled.println(irStable() && tofOperational(now) ? "Sensors ready" : "Check sensors");
        if (!active()) oled.println("Use Start button");
      } else {
        oled.printf("ToF:%s IR:%s IMU:%s\n", tofOperational(now) ? "OK" : "-",
                    unknownIrMask ? "-" : "OK", imuFresh(now) ? "OK" : "-");
        if (!active()) oled.println("STOP");
      }
    } else if (displayMode == 2) {
      const char *const labels[] = {"Front", "Left", "Right"};
      for (uint8_t i = 0; i < 3; ++i) {
        const RangeState status = rangeStatus(tof[i], now);
        if ((status == RangeState::Valid || status == RangeState::NoTarget) && isfinite(tof[i].mm))
          oled.printf("%s %.0fmm%s\n", labels[i], tof[i].mm, status == RangeState::NoTarget ? " (out)" : "");
        else oled.printf("%s %s\n", labels[i], shortRangeStatus(status));
      }
    } else if (displayMode == 3) {
      const char *const labels[] = {"Front Left", "Front Right", "Back Left", "Back Right"};
      for (uint8_t i = 0; i < 4; ++i) oled.printf("%s %s\n", labels[i], (unknownIrMask & (1 << i)) ? "?" : ir[i].raw == EdgeLevel[i] ? "WHITE" : "BLACK");
    } else if (displayMode == 4) {
      for (uint8_t i = 0; i < 2; ++i)
        oled.printf("%s PWM %u %s\n", i ? "R" : "L", unsigned(motor[i].duty),
                    !motor[i].duty ? "STOP" : motor[i].direction > 0 ? "FWD" : "REV");
    } else if (displayMode == CustomDisplayMode) {
      for (uint8_t i = 0; customText[i]; ++i) {
        if (i && i % 21 == 0) oled.println();
        oled.write(customText[i]);
      }
    } else if (imuFresh(now) && imu.mapped) {
      oled.printf("Accel(g) %.1f %.1f %.1f\n", imu.robotAccel[0], imu.robotAccel[1], imu.robotAccel[2]);
      oled.printf("Gyro %.1f %.1f %.1f\n", imu.robotGyro[0], imu.robotGyro[1], imu.robotGyro[2]);
      if (headingFresh(now)) oled.printf("Yaw %.1f deg\n", imu.yaw * 180 / Pi);
    } else oled.println(!enabledBit(7) ? "IMU off" : imuFresh(now) ? "Not calibrated" : "IMU unavailable");
    uint16_t first;
    if (!changedPages(oled.getBuffer(), first, oledEnd)) return;
    const uint8_t window[] = {SSD1306_COLUMNADDR, uint8_t(first % 128), uint8_t((oledEnd - 1) % 128),
                              SSD1306_PAGEADDR, uint8_t(first / 128), uint8_t((oledEnd - 1) / 128)};
    oledSynced = false; // partial transfer, power loss or preemption requires a full retry
    oledError = !oledCommands(window, sizeof(window));
    if (!oledError) oledOffset = first;
    return;
  }
  const uint16_t length = min<uint16_t>(OledChunk, oledEnd - oledOffset);
  if (!selectMux(OledChannel)) oledError = true;
  else {
    Wire.beginTransmission(OledAddress);
    Wire.write(0x40);
    Wire.write(oled.getBuffer() + oledOffset, length);
    oledError = Wire.endTransmission() != 0;
  }
  if (oledError) { oledOffset = OledBytes; return; }
  memcpy(oledShadow + oledOffset, oled.getBuffer() + oledOffset, length);
  oledOffset += length;
  if (oledOffset == oledEnd) { oledSynced = true; oledOffset = OledBytes; }
}


// 12. Wi-Fi communication
WiFiServer server(HttpPort);
uint32_t stationAt;

bool tokenCharacter(char c) {
  return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
         (c >= '0' && c <= '9') || c == '_' || c == '-';
}

const char *wifiStatus = "NOT_CONFIGURED";

void initWifi() {
  const size_t passLength = strlen(ApPassword);
  const size_t tokenLength = strlen(ApiToken);
  wifiStatus = "AP_PASSWORD_REQUIRED";
  if (passLength < 8 || passLength > 63) return;
  for (const char *p = ApPassword; *p; ++p) if (*p < 32 || *p > 126) return;
  wifiStatus = "API_TOKEN_REQUIRED";
  if (tokenLength < 16 || tokenLength > 64) return;
  for (const char *p = ApiToken; *p; ++p) if (!tokenCharacter(*p)) return;
  const IPAddress ip(192,168,4,1), subnet(255,255,255,0);
  wifiReady = WiFi.mode(WIFI_AP) && WiFi.softAPConfig(ip, ip, subnet) &&
              WiFi.softAP(RobotName, ApPassword);
  if (wifiReady) {
    WiFi.setSleep(false); // Lowest control latency
    WiFi.setTxPower(WIFI_POWER_19_5dBm);
    server.begin();
    wifiReady = static_cast<bool>(server);
    // HTTP headers and bodies are sent separately. Avoid Nagle/delayed-ACK stalls.
    if (wifiReady) server.setNoDelay(true);
  }
  wifiStatus = wifiReady ? "READY" : "AP_START_FAILED";
  if (!wifiReady) WiFi.mode(WIFI_OFF);
}

void serviceStationCount(uint32_t now) {
  if (!wifiReady || elapsed(now, stationAt) < StationPollMs) return;
  stationAt = now;
  stations = WiFi.softAPgetStationNum();
  if (!stations && manualLink == Link::Http) stopMotion(now, "WIFI_LOSS");
}

// 13. Communication API (v1)
// HTTP at 192.168.4.1:80. GET /api/v1/status or /api/v1/config;
// POST /api/v1/command with a flat JSON object and Content-Type application/json.
// All HTTP requests need Authorization: Bearer <ApiToken>. No CORS or chunked bodies.
// Every command except stop/disarm needs epoch, seq and atMs from the current clock
// domain. Use a single writer. Sequence starts at 1 in a new epoch and only increases.
// Sample clockMs from GET status; advance it by local monotonic elapsed time if needed,
// without exceeding the robot clock. A stale manual packet never renews the drive lease.
// After an epoch change, discard pending commands and read state before further control.
// USB uses one JSON object per line, with the same commands on the local USB link.
// USB additionally accepts {"op":"status"} and {"op":"config"} without command fields.

struct JsonField { char *key; char *value; bool quoted; };
struct Packet {
  JsonField fields[10];
  uint8_t size = 0;

  const JsonField *find(const char *key) const {
    for (uint8_t i = 0; i < size; ++i) if (!strcmp(fields[i].key, key)) return fields + i;
    return nullptr;
  }
};

bool jsonSpace(char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n'; }

bool parsePacket(char *cursor, Packet &packet) {
  while (jsonSpace(*cursor)) ++cursor;
  if (*cursor++ != '{') return false;
  for (;;) {
    while (jsonSpace(*cursor)) ++cursor;
    if (*cursor++ != '"' || packet.size == 10) return false;
    char *key = cursor;
    while (tokenCharacter(*cursor)) ++cursor;
    if (*cursor != '"' || cursor == key) return false;
    *cursor++ = 0;
    if (packet.find(key)) return false;
    while (jsonSpace(*cursor)) ++cursor;
    if (*cursor++ != ':') return false;
    while (jsonSpace(*cursor)) ++cursor;
    const bool quoted = *cursor == '"';
    if (quoted) ++cursor;
    char *value = cursor;
    if (quoted) {
      while (tokenCharacter(*cursor)) ++cursor;
      if (*cursor != '"' || cursor == value) return false;
      *cursor++ = 0;
    } else {
      while (tokenCharacter(*cursor) || *cursor == '.' || *cursor == '+') ++cursor;
      if (cursor == value) return false;
    }
    char terminator = *cursor;
    if (jsonSpace(terminator)) {
      *cursor++ = 0;
      while (jsonSpace(*cursor)) ++cursor;
      terminator = *cursor;
    }
    if (terminator != ',' && terminator != '}') return false;
    *cursor++ = 0;
    packet.fields[packet.size++] = {key, value, quoted};
    if (terminator == '}') break;
  }
  while (jsonSpace(*cursor)) ++cursor;
  return !*cursor;
}

const char *stringField(const Packet &p, const char *key) {
  const JsonField *field = p.find(key);
  return field && field->quoted ? field->value : "";
}

bool parseUnsigned(const char *s, uint32_t &result) {
  if (!*s || (*s == '0' && s[1])) return false;
  result = 0;
  for (; *s; ++s) {
    if (*s < '0' || *s > '9' || result > (UINT32_MAX - (*s - '0')) / 10) return false;
    result = result * 10 + (*s - '0');
  }
  return true;
}

bool uintField(const Packet &p, const char *key, uint32_t &result) {
  const JsonField *f = p.find(key);
  return f && !f->quoted && parseUnsigned(f->value, result);
}

bool boolField(const Packet &p, const char *key, bool &result) {
  const JsonField *f = p.find(key);
  if (!f || f->quoted) return false;
  if (!strcmp(f->value, "true")) { result = true; return true; }
  if (!strcmp(f->value, "false")) { result = false; return true; }
  return false;
}

bool numberField(const Packet &p, const char *key, float &result) {
  const JsonField *f = p.find(key);
  if (!f || f->quoted) return false;
  const char *s = f->value;
  if (*s == '-') ++s;
  if (*s < '0' || *s > '9' || (*s == '0' && s[1] >= '0' && s[1] <= '9')) return false;
  while (*s >= '0' && *s <= '9') ++s;
  if (*s == '.') {
    ++s;
    if (*s < '0' || *s > '9') return false;
    while (*s >= '0' && *s <= '9') ++s;
  }
  if (*s == 'e' || *s == 'E') {
    ++s;
    if (*s == '-' || *s == '+') ++s;
    if (*s < '0' || *s > '9') return false;
    while (*s >= '0' && *s <= '9') ++s;
  }
  if (*s) return false;
  errno = 0;
  result = strtof(f->value, nullptr);
  return !errno && isfinite(result);
}

struct Output {
  char *data;
  size_t capacity;
  size_t size = 0;
  bool full = false;

  // Avoid a variadic formatter for fixed JSON fragments.
  template<size_t N> void literal(const char (&part)[N]) { append(part, N-1); }
  void append(const char *dataPart, size_t n) {
    if (full || n >= capacity - size) { full = true; return; }
    memcpy(data + size, dataPart, n);
    size += n;
    data[size] = 0;
  }
  void add(const char *format, ...) __attribute__((format(printf, 2, 3))) {
    if (full) return;
    va_list args;
    va_start(args, format);
    const int written = vsnprintf(data + size, capacity - size, format, args);
    va_end(args);
    if (written < 0 || size_t(written) >= capacity - size) { full = true; return; }
    size += written;
  }

  void number(float value) {
    if (isfinite(value)) add("%.4f", double(value));
    else literal("null");
  }

  void text(const char *value) {
    // All output strings come from compile-time labels restricted to plain ASCII.
    if (value) add("\"%s\"", value);
    else literal("null");
  }
};

void writeCustomText(Output &out) {
  out.literal(",\"customTextHex\":\"");
  constexpr char hex[] = "0123456789abcdef";
  for (const char *p = customText; *p; ++p) {
    const uint8_t v = uint8_t(*p);
    const char pair[2] = {hex[v >> 4], hex[v & 15]};
    out.append(pair, 2);
  }
  out.literal("\"");
}

constexpr size_t JsonCapacity = 4608;
const char *jsonBool(bool value) { return value ? "true" : "false"; }

struct Target {
  int8_t sensor = -1;
  float mm = NAN, bearing = NAN, closing = NAN, confidence = 0;
  uint32_t sampleMs = 0;
  float rawRangeMm = NAN;
};
Target target;

bool pidConfigured();
const char *armManual(uint32_t now, Link link);
const char *driveManual(const Packet &packet, uint32_t now, Link link);

void writeConfig(Output &out) {
  out.add("{\"api\":1,\"name\":\"%s\",\"pwmHz\":%lu,\"maxDuty\":%u,\"delayMinMs\":%lu,"
          "\"delayMaxMs\":%lu,\"manualTimeoutMs\":%lu,\"manualMaxAgeMs\":%lu,"
          "\"commandMaxAgeMs\":%lu,\"strategy\":%u,\"startDelayMs\":%lu,"
          "\"headingAssist\":%s,\"speedPid\":%s,\"pidConfigured\":%s,\"displayEnabled\":%s,\"displayMode\":%u,\"ledSupported\":false,\"strategies\":[",
          RobotName, (unsigned long)PwmHz, unsigned(MaxDuty), (unsigned long)MinStartMs,
          (unsigned long)MaxStartMs, (unsigned long)ManualTimeoutMs, (unsigned long)ManualAgeMs,
          (unsigned long)CommandAgeMs, unsigned(strategy), (unsigned long)startDelayMs,
          jsonBool(headingAssist), jsonBool(speedPid), jsonBool(pidConfigured()), jsonBool(displayEnabled),
          unsigned(displayMode));
  for (uint8_t i = 0; i < StrategyCount; ++i) {
    if (i) out.literal(",");
    out.add("{\"id\":%u,\"name\":", unsigned(i + 1));
    out.text(StrategyName[i]);
    out.literal("}");
  }
  out.add("],\"sensorMask\":%u,\"headingConfigured\":%s,\"sustainedPushSamples\":%u",
          unsigned(sensorMask), jsonBool(AllowHeadingAssist && enabledBit(7) && imu.mapped && GyroBiasKnown), unsigned(SustainedCloseSamples));
  writeCustomText(out);
  out.add(",\"encoderProgress\":%s,\"feedforward\":%s,\"precisionTurn\":%s,\"impactConfigured\":%s",
          jsonBool(UseEncoderProgress), jsonBool(false),
          jsonBool(false), jsonBool(ImpactStepG > 0));
  out.add(",\"geometry\":{\"nominalWheelRadiusMm\":%.2f,\"nominalTrackMm\":%.1f,"
          "\"frontMm\":%.1f,\"rearMm\":%.1f,\"halfWidthMm\":%.1f,\"arenaRadiusMm\":%.1f,"
          "\"boundaryWidthMm\":%.1f,\"irMm\":[", NominalRadiusM * 1000, NominalTrackM * 1000,
          FrontBoundaryMm, RearBoundaryMm, HalfWidthMm, ArenaRadiusMm, ArenaEdgeWidthMm);
  for (uint8_t i = 0; i < 4; ++i) {
    const PointMm &p = IrPosition[i];
    out.add("%s[%.2f,%.2f,%.2f]", i ? "," : "", p.x, p.y, p.z);
  }
  out.literal("],\"tofMmRad\":[");
  for (uint8_t i = 0; i < 3; ++i) {
    const TofPose &p = TofPosition[i];
    out.add("%s[%.2f,%.2f,%.2f,%.5f]", i ? "," : "", p.origin.x, p.origin.y, p.origin.z, p.yawRad);
  }
  out.literal("],\"tofHalfFovRad\":[");
  for (uint8_t i = 0; i < 3; ++i) {
    if (i) out.literal(",");
    out.number(TofPosition[i].halfFovRad > 0 ? TofPosition[i].halfFovRad : NAN);
  }
  out.add("],\"arenaLabelMm\":%.0f,\"blackDiameterOptionsMm\":[%.0f,%.0f],\"absolutePose\":false",
          ArenaLabelMm, blackDiameterMm(true), blackDiameterMm(false));
  out.add(",\"imuMm\":[%.2f,%.2f,%.2f]}}", ImuPosition.x, ImuPosition.y, ImuPosition.z);
}

void vectorJson(Output &out, const float values[3], bool valid) {
  if (!valid) { out.literal("null"); return; }
  out.literal("[");
  out.number(values[0]); out.literal(",");
  out.number(values[1]); out.literal(",");
  out.number(values[2]); out.literal("]");
}

void writeStatus(Output &out, uint32_t now) {
  out.add("{\"api\":1,\"version\":\"%s\",\"name\":\"%s\",\"clockMs\":%lu,"
          "\"epoch\":%lu,\"lastSeq\":%lu,\"mode\":\"%s\",\"state\":\"%s\","
          "\"strategy\":%u,\"openingStrategy\":%u,\"adaptiveStrategy\":%u,"
          "\"countdownMs\":%lu,\"startDelayMs\":%lu,\"motionConfigured\":%s,"
          "\"manualNeutral\":%s,\"manualLink\":\"%s\",\"watchdogReady\":%s,\"buttonPressed\":%s,"
          "\"buttonRawLow\":%s,\"wifi\":\"%s\",\"stations\":%u,\"oled\":\"%s\","
          "\"transportErrors\":%lu,\"rejectedCommands\":%lu,\"lastStop\":",
          Version, RobotName, (unsigned long)now, (unsigned long)controlEpoch,
          (unsigned long)lastSeq, ModeName[uint8_t(mode)], StateName[uint8_t(state)],
          unsigned(strategy), unsigned(openingStrategy), unsigned(adaptiveStrategy),
          (unsigned long)countdownRemaining(now), (unsigned long)startDelayMs, jsonBool(motionConfigured()),
          jsonBool(manualNeutral), manualLink == Link::Http ? "HTTP" : manualLink == Link::Usb ? "USB" : "NONE",
          jsonBool(watchdogReady), jsonBool(buttonPressed), jsonBool(buttonRaw), wifiStatus, unsigned(stations),
          !oledReady || oledError ? "ERROR" : (displayEnabled || fault || state == State::Countdown) ? "ON" : "OFF",
          (unsigned long)transportErrors, (unsigned long)rejectedCommands);
  out.text(lastStop);
  out.literal(",\"oledProbe\":");
  if (i2cReady && oledProbe != 255) out.add("%u", unsigned(oledProbe));
  else out.literal("null");
  out.add(",\"sensorMask\":%u,\"tofReady\":%s,\"irReady\":%s,\"irSampleMs\":%lu",
          unsigned(sensorMask), jsonBool(tofOperational(now)), jsonBool(irStable()), (unsigned long)irReadAt);
  out.add(",\"freeHeap\":%lu,\"minHeap\":%lu,\"freePsram\":%lu,\"stackLowBytes\":%lu",
          (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMinFreeHeap(),
          (unsigned long)ESP.getFreePsram(), (unsigned long)uxTaskGetStackHighWaterMark(nullptr));
  out.literal(",\"fault\":"); out.text(fault);
  out.add(",\"i2cReady\":%s,\"resetReason\":%d", jsonBool(i2cReady), int(esp_reset_reason()));
  const char *const reasons[] = {"FORWARD_LEVEL_LEFT", "FORWARD_LEVEL_RIGHT", "MAX_DUTY",
                                 "PWM_LEFT", "PWM_RIGHT", "WATCHDOG"};
  const bool blocked[] = {!validSign(ForwardLevel[0]), !validSign(ForwardLevel[1]), MaxDuty == 0,
                          !pwmReady[0], !pwmReady[1], !watchdogReady};
  out.literal(",\"motionBlockers\":[");
  bool comma = false;
  for (uint8_t i = 0; i < 6; ++i) {
    if (blocked[i]) {
      if (comma) out.literal(",");
      out.text(reasons[i]);
      comma = true;
    }
  }
  out.literal("]");
  out.add(",\"displayMode\":%u,\"autonomousReady\":%s,\"maxControlGapMs\":%lu,\"maxLoopWorkUs\":%lu",
          unsigned(displayMode),
          jsonBool(state == State::Disarmed && mode == Mode::Autonomous && motionConfigured() &&
                   irStable() && tofOperational(now)),
          (unsigned long)maxControlGapMs, (unsigned long)maxLoopWorkUs);
  writeCustomText(out);
  out.add(",\"matchesStarted\":%lu,\"fightMs\":%lu", (unsigned long)matchesStarted,
          (unsigned long)(matchInProgress ? elapsed(now, fightStartedAt) : lastFightMs));
  out.literal(",\"motors\":[");
  for (uint8_t i = 0; i < 2; ++i) {
    out.add("%s{\"pwm\":%u,\"direction\":%d,\"requestedPwm\":%ld,",
            i ? "," : "", unsigned(motor[i].duty), motor[i].duty ? int(motor[i].direction) : 0,
            lroundf(requested[i] * MaxDuty));
    const bool sampled = enabledBit(8 + i) && enc[i].sampled;
    const bool recent = sampled && elapsed(now, enc[i].sampleMs) <= EncoderSampleMs * 3;
    if (sampled) {
      out.add("\"count\":%lld,\"delta\":%ld,\"invalidTransitions\":%lu,\"sampleMs\":%lu",
              (long long)enc[i].total, (long)enc[i].delta, (unsigned long)enc[i].badSample,
              (unsigned long)enc[i].sampleMs);
    } else out.literal("\"count\":null,\"delta\":null,\"invalidTransitions\":null,\"sampleMs\":null");
    out.literal(",\"rpm\":"); out.number(recent ? enc[i].rpm : NAN);
    out.literal(",\"mps\":"); out.number(recent ? enc[i].speed : NAN); out.literal("}");
  }
  out.add("],\"edgeMask\":%u,\"unknownIrMask\":%u,\"stuckIrMask\":%u,\"edges\":{", unsigned(edgeMask), unsigned(unknownIrMask), unsigned(stuckIrMask));
  const char *const directions[] = {"front", "rear", "left", "right"};
  constexpr uint8_t masks[] = {0x03, 0x0C, 0x05, 0x0A};
  uint8_t uncertain = unknownIrMask;
  for (uint8_t i = 0; i < 4; ++i) if (ir[i].clear < IrClearSamples) uncertain |= 1 << i;
  for (uint8_t i = 0; i < 4; ++i) {
    out.add("%s\"%s\":%s", i ? "," : "", directions[i],
            edgeMask & masks[i] ? "true" : uncertain & masks[i] ? "null" : "false");
  }
  out.literal("},\"ir\":[");
  for (uint8_t i = 0; i < 4; ++i) {
    out.add("%s{\"high\":%s,\"white\":%s,\"edge\":%s}", i ? "," : "", enabledBit(3 + i) ? jsonBool(ir[i].raw) : "null",
            (unknownIrMask & (1 << i)) ? "null" : jsonBool(ir[i].raw == EdgeLevel[i]),
            (unknownIrMask & (1 << i)) || (!ir[i].edge && ir[i].clear < IrClearSamples)
              ? "null" : jsonBool(ir[i].edge));
  }
  out.literal("],\"tof\":[");
  for (uint8_t i = 0; i < 3; ++i) {
    const Range &r = tof[i];
    const RangeState status = rangeStatus(r, now);
    out.add("%s{\"channel\":%u,\"status\":\"%s\",\"mm\":", i ? "," : "",
            unsigned(TofChannel[i]), RangeName[uint8_t(status)]);
    out.number(status == RangeState::Valid || status == RangeState::NoTarget ? r.mm : NAN);
    out.literal(",\"sampleMs\":");
    if (r.measured) out.add("%lu", (unsigned long)r.acquisitionAt);
    else out.literal("null");
    out.literal(",\"sensorCode\":");
    if (r.measured) out.add("%u", unsigned(r.sensorCode));
    else out.literal("null");
    out.add(",\"muxError\":%s,\"busError\":", status == RangeState::Off || !i2cReady ?
            "null" : jsonBool(r.muxError));
    if (i2cReady && status != RangeState::Off && !r.muxError && r.sensor.busError())
      out.add("%u", unsigned(r.sensor.busError()));
    else out.literal("null");
    out.add(",\"confirmed\":%s}", jsonBool(status == RangeState::Valid &&
            elapsed(now, r.acquisitionAt) <= 2 * TofPeriodMs && r.hits >= ConfirmSamples));
  }
  out.literal("],\"target\":");
  if (target.sensor < 0 || target.sampleMs != tof[target.sensor].acquisitionAt || rangeStatus(tof[target.sensor], now) != RangeState::Valid ||
      elapsed(now, target.sampleMs) > 2 * TofPeriodMs ||
      tof[target.sensor].hits < ConfirmSamples) out.literal("null");
  else {
    out.add("{\"sensor\":%d,\"distanceMm\":", int(target.sensor)); out.number(target.mm);
    out.literal(",\"bearingRad\":"); out.number(target.bearing);
    out.literal(",\"closingMmPerSec\":"); out.number(target.closing);
    out.add(",\"sampleMs\":%lu,\"confidence\":", (unsigned long)target.sampleMs);
    out.number(target.confidence); out.literal("}");
  }
  const bool fresh = imuFresh(now);
  out.add(",\"imu\":{\"status\":\"%s\",\"whoAmI\":%u,\"nativeAccelG\":",
          imu.valid && !fresh ? "STALE" : imu.status, unsigned(imu.identity));
  vectorJson(out, imu.accel, fresh); out.literal(",\"nativeGyroDps\":"); vectorJson(out, imu.gyro, fresh);
  out.literal(",\"robotAccelG\":"); vectorJson(out, imu.robotAccel, fresh && imu.mapped);
  out.literal(",\"robotGyroDps\":"); vectorJson(out, imu.robotGyro, fresh && imu.mapped);
  out.add(",\"yawClipped\":%s", fresh && imu.mapped ? jsonBool(imu.yawClipped) : "null");
  out.literal(",\"yawRad\":"); out.number(headingFresh(now) ? imu.yaw : NAN);
  out.literal(",\"unwrappedRad\":"); out.number(headingFresh(now) ? float(imu.unwrappedRad) : NAN);
  out.literal(",\"rollRad\":"); out.number(fresh ? imu.roll : NAN);
  out.literal(",\"pitchRad\":"); out.number(fresh ? imu.pitch : NAN);
  out.literal(",\"vibrationRmsG\":"); out.number(fresh ? sqrtf(imu.vibration) : NAN);
  out.literal(",\"sampleMs\":");
  if (imu.valid) out.add("%lu", (unsigned long)imu.sampledAt);
  else out.literal("null");
  out.literal(",\"stepG\":"); out.number(fresh ? imu.stepG : NAN);
  out.add(",\"impactCandidate\":%s", fresh && isfinite(imu.stepG) && ImpactStepG > 0 ?
          jsonBool(imu.stepG >= ImpactStepG) : "null");
  out.literal("},\"odometry\":");
  if (!odometryValid || elapsed(now, enc[0].sampleMs) > 3 * EncoderSampleMs) out.literal("null");
  else {
    out.literal("{\"xM\":"); out.number(odomX); out.literal(",\"yM\":"); out.number(odomY);
    out.literal(",\"yawRad\":"); out.number(odomYaw);
    out.literal(",\"vMps\":"); out.number(odomV); out.literal(",\"omegaRadPerSec\":"); out.number(odomOmega);
    const bool slipValid = headingFresh(now) && isfinite(yawMismatch);
    out.literal(",\"yawMismatchRadPerSec\":"); out.number(slipValid ? yawMismatch : NAN);
    out.literal(",\"turnMagnitudeMismatchRadPerSec\":"); out.number(slipValid ? turnMismatch : NAN);
    const bool window = slipValid && isfinite(fusion.difference) &&
                        elapsed(now, fusion.sampleAt) <= ImuFreshMs;
    out.literal(",\"windowMismatchRadPerSec\":"); out.number(window ? fusion.difference : NAN);
    out.add(",\"slipAgreement\":%s", window ?
            jsonBool(slipEstimate && fabsf(fusion.difference) >= SlipYawThreshold &&
                     turnMismatch * fusion.difference > 0) : "null");
    out.literal(",\"studyRateRadPerSec\":null"); // Legacy signed estimate stays disabled.
    out.literal(",\"commonTurnMagnitudeRadPerSec\":"); out.number(window ? fusion.rate : NAN);
    out.add(",\"possibleSlip\":%s}", slipValid ? jsonBool(slipEstimate) : "null");
  }
  out.literal("}");
}

struct CommandResult { int status; const char *error; };

CommandResult executeCommand(const Packet &p, Link link, uint32_t now) {
  const char *op = stringField(p, "op");
  if (!strcmp(op, "stop") || !strcmp(op, "disarm")) {
    if (p.size != 1) return {400, "FIELDS"};
    stopMotion(now, op[0] == 's' ? "STOP" : "DISARM");
    return {200, nullptr};
  }
  uint32_t epoch, seq, atMs;
  if (!uintField(p, "epoch", epoch) || !uintField(p, "seq", seq) || !uintField(p, "atMs", atMs))
    return {400, "COMMAND_ENVELOPE"};
  const bool drive = !strcmp(op, "drive");
  if (epoch != controlEpoch || !seq || seq <= lastSeq) return {409, "EPOCH_OR_SEQUENCE"};
  if (elapsed(now, atMs) > (drive ? ManualAgeMs : CommandAgeMs)) return {409, "COMMAND_AGE"};
  lastSeq = seq;
  if (drive) {
    const char *error = driveManual(p, now, link);
    return {error ? (strcmp(error, "DRIVE_FIELDS") ? 409 : 400) : 200, error};
  }
  if (!strcmp(op, "sensors")) {
    uint32_t mask;
    if (p.size != 5 || !uintField(p, "mask", mask) || mask > AllSensors) return {400, "SENSOR_MASK"};
    if (active() || state == State::Fault || buttonStartPending) return {409, "STOP_FIRST"};
    applySensors(mask, now);
    return {200, nullptr};
  }
  if (!strcmp(op, "mode")) {
    const char *value = stringField(p, "mode");
    for (uint8_t i = 0; p.size == 5 && i < 3; ++i) {
      if (!strcmp(value, ModeName[i])) {
        stopMotion(now, "MODE_CHANGE");
        mode = static_cast<Mode>(i);
        return {200, nullptr};
      }
    }
    return {400, "MODE"};
  }
  if (!strcmp(op, "displayText")) {
    if (active()) return {409, "ACTIVE"};
    bool enabled;
    const char *encoded = stringField(p, "textHex");
    const size_t length = strcmp(encoded, "-") ? strlen(encoded) : 0;
    if (p.size != 6 || !*encoded || length > 2 * (sizeof(customText) - 1) ||
        length % 2 || !boolField(p, "displayEnabled", enabled)) return {400, "DISPLAY_TEXT"};
    char text[sizeof(customText)] = {};
    for (size_t i = 0; i < length; i += 2) {
      const int hi = hexDigit(encoded[i]), lo = hexDigit(encoded[i + 1]);
      if (hi < 0 || lo < 0) return {400, "DISPLAY_TEXT"};
      const int c = 16 * hi + lo;
      if (c < 32 || c > 126) return {400, "DISPLAY_TEXT"};
      text[i / 2] = char(c);
    }
    memcpy(customText, text, sizeof(customText));
    displayMode = CustomDisplayMode;
    displayEnabled = enabled;
    preferenceChangeAt = now;
    preferencesDirty = true;
    return {200, nullptr};
  }
  if (!strcmp(op, "configure")) {
    uint32_t id, delayMs, screen = displayMode;
    const bool hasScreen = p.find("displayMode") != nullptr;
    bool useHeading, usePid, display;
    if (p.size != (hasScreen ? 10 : 9) ||
        (hasScreen && (!uintField(p, "displayMode", screen) || screen >= DisplayModeCount)) || !uintField(p, "strategy", id) || id < 1 || id > StrategyCount ||
        !uintField(p, "startDelayMs", delayMs) || delayMs < MinStartMs || delayMs > MaxStartMs ||
        !boolField(p, "headingAssist", useHeading) || !boolField(p, "speedPid", usePid) ||
        !boolField(p, "displayEnabled", display)) return {400, "CONFIG_FIELDS"};
    if (active()) return {409, "ACTIVE"};
    if (usePid && !pidConfigured()) return {409, "PID_NOT_CONFIGURED"};
    if (useHeading && (!enabledBit(7) || !AllowHeadingAssist || !imu.mapped || !GyroBiasKnown)) return {409, "HEADING_NOT_CONFIGURED"};
    strategy = id;
    startDelayMs = delayMs;
    headingAssist = useHeading; speedPid = usePid; displayEnabled = display;
    displayMode = static_cast<uint8_t>(screen);
    preferenceChangeAt = now;
    preferencesDirty = true;
    return {200, nullptr};
  }
  if (!strcmp(op, "arm")) {
    if (p.size != 4) return {400, "FIELDS"};
    const char *error = armManual(now, link);
    return {error ? 409 : 200, error};
  }
  if (!strcmp(op, "start")) {
    uint32_t seed;
    if (p.size != 5 || !uintField(p, "seed", seed)) return {400, "START_SEED"};
    const char *error = startAuto(now, seed, startDelayMs);
    return {error ? 409 : 200, error};
  }
  return {400, "UNKNOWN_OP"};
}

void writeCommandResult(Output &out, CommandResult result) {
  if (result.status != 200) ++rejectedCommands;
  out.add("{\"ok\":%s,\"epoch\":%lu,\"lastSeq\":%lu,\"error\":",
          jsonBool(result.status == 200), (unsigned long)controlEpoch, (unsigned long)lastSeq);
  out.text(result.error);
  out.literal("}");
}

constexpr size_t HttpHeaderLimit = 1024, BodyLimit = 256;
constexpr uint8_t HttpSlots = 5;
struct HttpRequest {
  WiFiClient client;
  uint32_t openedAt;
  size_t received, headerSize, bodySize, sent, responseSize, responseHeaderSize;
  bool authorized, pendingStatus;
  char header[HttpHeaderLimit + BodyLimit + 1];
  char responseHeader[224], response[JsonCapacity];
};
HttpRequest requests[HttpSlots];

bool tokenMatches(const char *value) {
  constexpr char prefix[] = "Bearer ";
  if (strncmp(value, prefix, sizeof(prefix) - 1)) return false;
  value += sizeof(prefix) - 1;
  const size_t length = strlen(ApiToken);
  if (strlen(value) != length) return false;
  unsigned difference = 0;
  for (size_t i = 0; i < length; ++i) difference |= uint8_t(value[i]) ^ uint8_t(ApiToken[i]);
  return difference == 0;
}

void completeHttp(HttpRequest &r, int status, Output &out) {
  if (out.full) {
    status = 500;
    out = Output{r.response, sizeof(r.response)};
    out.literal("{\"error\":\"RESPONSE_LIMIT\"}");
  }
  const char *message = status == 200 ? "OK" : status == 401 ? "Unauthorized" :
      status == 404 ? "Not Found" : status == 409 ? "Conflict" :
      status == 413 ? "Content Too Large" : status == 415 ? "Unsupported Media Type" :
      status == 500 ? "Internal Server Error" : "Bad Request";
  r.responseSize = out.size;
  r.responseHeaderSize = snprintf(r.responseHeader, sizeof(r.responseHeader),
      "HTTP/1.1 %d %s\r\nContent-Type: application/json\r\nCache-Control: no-store\r\n"
      "Connection: close\r\nContent-Length: %u\r\n\r\n", status, message, unsigned(out.size));
}

void httpError(HttpRequest &r, int status, const char *reason) {
  Output out{r.response, sizeof(r.response)};
  writeCommandResult(out, {status, reason});
  completeHttp(r, status, out);
}

void parseHttpHeader(HttpRequest &r) {
  char *line = r.header;
  char *end = strstr(line, "\r\n");
  char *headerEnd = r.header + r.headerSize - 2;
  *end = 0;
  char *path = strchr(line, ' ');
  if (!path) { httpError(r, 400, "REQUEST_LINE"); return; }
  *path++ = 0;
  char *version = strchr(path, ' ');
  if (!version || strcmp(version + 1, "HTTP/1.1")) { httpError(r, 400, "HTTP_VERSION"); return; }
  *version = 0;
  const bool get = !strcmp(line, "GET");
  const bool post = !strcmp(line, "POST") && !strcmp(path, "/api/v1/command");
  uint32_t length = 0;
  bool hasLength = false, hasAuth = false, json = false, hasType = false;
  for (line = end + 2; line < headerEnd; line = end + 2) {
    end = strstr(line, "\r\n");
    if (!end) { httpError(r, 400, "HEADER"); return; }
    *end = 0;
    char *value = strchr(line, ':');
    if (!value || value == line) { httpError(r, 400, "HEADER"); return; }
    *value++ = 0;
    while (*value == ' ' || *value == '\t') ++value;
    if (!strcasecmp(line, "Authorization")) {
      if (hasAuth) { httpError(r, 400, "DUPLICATE_HEADER"); return; }
      hasAuth = true; r.authorized = tokenMatches(value);
    } else if (!strcasecmp(line, "Content-Length")) {
      if (hasLength || !parseUnsigned(value, length)) { httpError(r, 400, "CONTENT_LENGTH"); return; }
      hasLength = true;
    } else if (!strcasecmp(line, "Content-Type")) {
      if (hasType) { httpError(r, 400, "DUPLICATE_HEADER"); return; }
      hasType = true; json = !strcasecmp(value, "application/json");
    } else if (!strcasecmp(line, "Transfer-Encoding") || !strcasecmp(line, "Expect")) {
      httpError(r, 400, "UNSUPPORTED_HEADER"); return;
    }
  }
  if (!r.authorized) { httpError(r, 401, "AUTH_REQUIRED"); return; }
  if (post) {
    if (!json) { httpError(r, 415, "JSON_REQUIRED"); return; }
    if (!hasLength || !length) { httpError(r, 400, "CONTENT_LENGTH"); return; }
    if (length > BodyLimit) { httpError(r, 413, "BODY_LIMIT"); return; }
    r.bodySize = length;
    return;
  }
  if (!get || (strcmp(path, "/api/v1/status") && strcmp(path, "/api/v1/config"))) {
    httpError(r, 404, "ROUTE"); return;
  }
  if (length) { httpError(r, 400, "UNEXPECTED_BODY"); return; }
  Output out{r.response, sizeof(r.response)};
  if (!strcmp(path, "/api/v1/status")) {
    r.pendingStatus = true;
    return;
  }
  writeConfig(out);
  completeHttp(r, 200, out);
}

bool httpSnapshotWritten;
void serviceHttp(uint32_t now) {
  httpSnapshotWritten = false;
  if (!wifiReady) return;
  bool accepting = true;
  for (HttpRequest &r : requests) {
    if (r.client.fd() < 0) {
      if (!accepting) continue;
      r.client = server.accept();
      if (r.client.fd() < 0) { accepting = false; continue; }
      r.openedAt = now;
      r.received = r.headerSize = r.bodySize = r.sent = r.responseHeaderSize = 0;
      r.pendingStatus = r.authorized = false;
    }
    if (elapsed(now, r.openedAt) > HttpDeadlineMs) {
      ++transportErrors;
      r.client.stop();
      continue;
    }
    if (r.pendingStatus) continue;
    const int fd = r.client.fd();
    if (r.responseHeaderSize) {
      const bool sendingHeader = r.sent < r.responseHeaderSize;
      const size_t offset = sendingHeader ? r.sent : r.sent - r.responseHeaderSize;
      const char *data = sendingHeader ? r.responseHeader : r.response;
      const size_t size = sendingHeader ? r.responseHeaderSize : r.responseSize;
      const int sent = send(fd, data + offset, min<size_t>(size - offset, 1024), MSG_DONTWAIT);
      if (sent > 0) {
        r.sent += sent;
        if (r.sent == r.responseHeaderSize + r.responseSize) r.client.stop();
      } else if (sent < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
        ++transportErrors;
        r.client.stop();
      }
      continue;
    }
    const size_t limit = r.headerSize ? r.headerSize + r.bodySize : HttpHeaderLimit;
    const int received = recv(fd, r.header + r.received, limit - r.received, MSG_DONTWAIT);
    if (received == 0 || (received < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
      if (received < 0) ++transportErrors;
      r.client.stop(); continue;
    }
    if (received < 0) continue;
    if (memchr(r.header + r.received, 0, received)) { httpError(r, 400, "NUL_BYTE"); continue; }
    r.received += received;
    r.header[r.received] = 0;
    if (!r.headerSize) {
      const char *marker = strstr(r.header, "\r\n\r\n");
      if (!marker) {
        if (r.received == HttpHeaderLimit) httpError(r, 413, "HEADER_LIMIT");
        continue;
      }
      r.headerSize = marker - r.header + 4;
      parseHttpHeader(r);
      if (r.pendingStatus) continue;
    }
    if (!r.responseHeaderSize && r.received >= r.headerSize + r.bodySize) {
      if (r.received != r.headerSize + r.bodySize) { httpError(r, 400, "EXTRA_BYTES"); continue; }
      Packet p;
      if (!parsePacket(r.header + r.headerSize, p)) { httpError(r, 400, "JSON"); continue; }
      Output out{r.response, sizeof(r.response)};
      const CommandResult result = executeCommand(p, Link::Http, millis());
      writeCommandResult(out, result);
      completeHttp(r, result.status, out);
    }
  }
  // Drain ready commands first. Bound HTTP formatting to one live snapshot per pass.
  static uint8_t nextSnapshot;
  for (uint8_t k = 0; k < HttpSlots; ++k) {
    const uint8_t i = (nextSnapshot + k) % HttpSlots;
    HttpRequest &r = requests[i];
    if (!r.pendingStatus || r.client.fd() < 0) continue;
    r.pendingStatus = false;
    Output out{r.response, sizeof(r.response)};
    writeStatus(out, millis());
    httpSnapshotWritten = true;
    completeHttp(r, 200, out);
    nextSnapshot = (i + 1) % HttpSlots;
    break;
  }
}


// 14. Manual driving
float manualThrottle, manualSteering, manualScale, headingReference;
bool headingCaptured;

const char *armManual(uint32_t now, Link link) {
  if (mode != Mode::Manual) return "MANUAL_STATE";
  if (hardFault) return "FAULT_LATCHED";
  if (!motionConfigured()) return "MOTOR_NOT_CONFIGURED";
  // Arming again, or after a recoverable fault, simply starts a fresh session.
  zeroMotion(now);
  fault = nullptr;
  manualLink = link;
  manualNeutral = false;
  headingCaptured = false;
  manualThrottle = manualSteering = manualScale = 0;
  lastDriveAt = now;
  setState(State::Manual, now);
  return nullptr;
}

const char *driveManual(const Packet &packet, uint32_t now, Link link) {
  float throttle, steering, scale;
  bool held;
  if (packet.size != 8 || !numberField(packet, "throttle", throttle) || fabsf(throttle) > 1 ||
      !numberField(packet, "steering", steering) || fabsf(steering) > 1 ||
      !numberField(packet, "scale", scale) || scale < 0 || scale > 1 ||
      !boolField(packet, "held", held)) return "DRIVE_FIELDS";
  if (state != State::Manual || manualLink != link) return "MANUAL_STATE";
  if (elapsed(now, lastDriveAt) >= ManualTimeoutMs) {
    stopMotion(now, "COMMAND_TIMEOUT");
    return "MANUAL_EXPIRED";
  }
  // L2 must be released once after arming. Until then hold zero and keep the
  // session alive instead of rejecting the packet and letting the lease lapse.
  if (!held) manualNeutral = true;
  else if (!manualNeutral) held = false;
  if (!held) {
    zeroMotion(now);
    resetFeedback();
  }
  manualThrottle = held ? throttle : 0;
  manualSteering = held ? steering : 0;
  manualScale = held ? scale : 0;
  lastDriveAt = now;
  return nullptr;
}

void manualCommand(uint32_t now) {
  float steering = manualSteering;
  if (headingAssist && headingFresh(now) && fabsf(steering) <= StraightSteeringBand &&
      fabsf(manualThrottle) > NeutralBand && manualScale > 0) {
    if (!headingCaptured) headingReference = imu.yaw;
    headingCaptured = true;
    const float error = wrapAngle(headingReference - imu.yaw);
    steering -= constrain(HeadingGain * error, -HeadingTrimLimit, HeadingTrimLimit);
  } else headingCaptured = false;
  motorMix(manualThrottle, steering, manualScale);
}

// 15. Odometry and optional PID control
struct SpeedLoop { float integral, previous, trim; int8_t sign; bool primed; };
SpeedLoop speedLoop[2];
// Learned top speed [forward, reverse] in encoder RPM. Kept until power off.
struct WheelModel { float top[2]; uint8_t steady, wrongWay, rightWay, lastDuty; bool reject; };
WheelModel wheelModel[2];
uint32_t pidSampleAt;
bool odometryGap;

bool pidConfigured() {
  return (sensorMask & EncoderBits) == EncoderBits && validSign(EncoderSign[0]) &&
         validSign(EncoderSign[1]) && EncoderCpr[0] > 0 && EncoderCpr[1] > 0;
}

bool wheelFresh(uint8_t i) {
  return enabledBit(8+i) && enc[i].sampled && isfinite(enc[i].rpm) &&
         elapsed(micros(), encoderAt) <= EncoderSampleMs * 3000 &&
         encoderDt > 0 && encoderDt <= EncoderSampleMs * .003f;
}

void updateOdometry(uint32_t now) {
  const bool calibration = validSign(EncoderSign[0]) && validSign(EncoderSign[1]) &&
                           EncoderCpr[0] > 0 && EncoderCpr[1] > 0 && EffectiveTrackM > 0 &&
                           EffectiveRadiusM[0] > 0 && EffectiveRadiusM[1] > 0;
  if (!encoderSampled || !calibration) return;
  const bool valid = isfinite(enc[0].speed) && isfinite(enc[1].speed);
  // Losing a sample can lose displacement. Start a new local origin on the next valid pair.
  if (!valid) {
    odometryValid = false;
    odometryGap = true;
    return;
  }
  if (odometryGap) { odomX = odomY = odomYaw = 0; odometryGap = false; }
  const float ds = (enc[1].speed + enc[0].speed) * encoderDt / 2;
  const float dYaw = (enc[1].speed - enc[0].speed) * encoderDt / EffectiveTrackM;
  if (ds != 0) {
    const float midpoint = odomYaw + dYaw / 2;
    // Exact constant-curvature chord. Use the continuous limit at zero.
    const float half = dYaw * 0.5f;
    const float chord = half == 0 ? ds : ds * (sinf(half) / half);
    odomX += chord * cosf(midpoint); odomY += chord * sinf(midpoint);
  }
  odomYaw = wrapAngle(odomYaw + dYaw);
  odomV = ds / encoderDt; odomOmega = dYaw / encoderDt;
  yawMismatch = headingFresh(now) ? odomOmega - imu.robotGyro[2] * Pi / 180 : NAN;
  // Compare magnitudes until the installed yaw sign is independently resolved.
  turnMismatch = isfinite(yawMismatch) ? fabsf(odomOmega) - fabsf(imu.robotGyro[2] * Pi / 180) : NAN;
  slipEstimate = isfinite(turnMismatch) &&
      fabsf(turnMismatch) >= SlipYawThreshold;
  odometryValid = true;
}

void updateFusion(uint32_t now) {
  if (!encoderSampled) return;
  const uint32_t age = elapsed(now, imu.sampledAt);
  if (!odometryValid || !headingFresh(now) || age > 2 * ImuPeriodMs ||
      !(encoderDt > 0 && encoderDt <= 3 * EncoderSampleMs * .001f)) {
    fusion = FusionWindow{};
    return;
  }
  // Project each gyro endpoint to its encoder snapshot by holding the last rate.
  const float endpoint = imu.yaw + imu.robotGyro[2] * (Pi / 180) * (.001f * age);
  fusion.rate = fusion.difference = NAN;
  if (fusion.primed && fusion.sampleAt != imu.sampledAt) {
    const float gyro = wrapAngle(endpoint - fusion.origin) / encoderDt;
    fusion.difference = fabsf(odomOmega) - fabsf(gyro);
    // Conservative common turn magnitude, never a signed heading or motor input.
    // Suppress disagreement, clipping, stale intervals and invalid pairs.
    if (fabsf(fusion.difference) < SlipYawThreshold && !imu.yawClipped)
      fusion.rate = fminf(fabsf(gyro), fabsf(odomOmega));
  }
  fusion.primed = true;
  fusion.origin = endpoint;
  fusion.sampleAt = imu.sampledAt;
}

// Once per encoder frame. Top speed is what this wheel would reach at 255 now.
void learnWheel(uint8_t i) {
  WheelModel &m = wheelModel[i];
  const Motor &w = motor[i];
  if (!wheelFresh(i) || !w.direction) { m.steady = 0; return; }
  const float rpm = enc[i].rpm * w.direction;
  if (w.duty >= MaxDuty * 2 / 5) {
    // A reversed encoder would turn feedback into runaway. Being pushed back
    // looks the same, so the verdict clears as soon as the wheel agrees again.
    if (rpm < -5) { m.rightWay = 0; if (m.wrongWay < WrongWaySamples && ++m.wrongWay == WrongWaySamples) m.reject = true; }
    else if (rpm > 5) { m.wrongWay = 0; if (m.rightWay < WrongWaySamples && ++m.rightWay == WrongWaySamples) m.reject = false; }
  }
  const bool level = abs(int(w.duty) - int(m.lastDuty)) <= 3;
  m.lastDuty = w.duty;
  if (!level || w.duty < MaxDuty * 7 / 20) { m.steady = 0; return; }
  if (m.steady < LearnSamples) { ++m.steady; return; }
  float &top = m.top[w.direction < 0];
  const float estimate = rpm * MaxDuty / w.duty;
  // Rise quickly to a proven speed. Sink slowly, so a push is not a new motor.
  if (estimate > top) top += .35f * (estimate - top);
  else if (rpm > 0) top += .002f * (estimate - top);
}

float wheelTop(uint8_t i, bool reverse) {
  const WheelModel &m = wheelModel[i];
  return m.top[reverse] > 1 ? m.top[reverse] : m.top[!reverse];
}

// Two motors are never equal. At full stick the faster side is eased down until
// both wheels turn alike. The slower side always keeps 255. Learned separately
// for forward and reverse, + means the left wheel is the faster one.
float balance[2];

// 1 while both wheels run freely, 0 when a load holds them back.
float freeRunning(bool reverse) {
  float slowest = 1;
  for (int i = 0; i < 2; ++i) {
    const float top = wheelTop(i, reverse);
    if (!wheelFresh(i) || wheelModel[i].reject || top <= 1) return 0;
    slowest = fminf(slowest, (reverse ? -enc[i].rpm : enc[i].rpm) / top);
  }
  return constrain((slowest - .45f) / .2f, 0.0f, 1.0f);
}

void learnBalance() {
  if (fabsf(requested[0]) < FullEffort || fabsf(requested[1]) < FullEffort || requested[0] * requested[1] <= 0) return;
  const bool reverse = requested[0] < 0;
  if (freeRunning(reverse) < 1) return;
  const float left = fabsf(enc[0].rpm), right = fabsf(enc[1].rpm);
  balance[reverse] = constrain(balance[reverse] + BalanceRate * encoderDt * 2 * (left - right) / (left + right),
                               -BalanceLimit, BalanceLimit);
}

float balanceScale(uint8_t i, bool reverse) {
  // In a shove both motors get everything.
  const float trim = i ? -balance[reverse] : balance[reverse];
  return 1 - fmaxf(0, trim) * freeRunning(reverse);
}

// Request in -1..1 is a fraction of the speed both wheels can reach. Feedback
// may use the whole duty range. Missing feedback falls back to open loop.
float pidCommand(uint8_t i, float request, bool newSample) {
  SpeedLoop &pid = speedLoop[i];
  const int8_t sign = (request > 0) - (request < 0);
  const float magnitude = fabsf(request);
  if (!sign) { pid = SpeedLoop{}; return 0; }
  const float top = wheelTop(i, sign < 0);
  if (magnitude >= FullEffort) { pid = SpeedLoop{}; return sign * balanceScale(i, sign < 0); }
  if (!wheelFresh(i) || wheelModel[i].reject || top <= 1 || motor[i].direction != sign) {
    pid = SpeedLoop{};
    return request;
  }
  if (pid.sign != sign) { pid = SpeedLoop{}; pid.sign = sign; }
  if (newSample) {
    const float other = wheelTop(1 - i, requested[1 - i] < 0);
    const float share = other > 1 ? fminf(1, other / top) : 1;
    const float measured = sign * enc[i].rpm / top;
    const float error = magnitude * share - measured;
    const float slope = pid.primed ? (measured - pid.previous) / encoderDt : 0;
    const float integral = pid.integral + PidKi * error * encoderDt;
    const float raw = magnitude + PidKp * error + integral - PidKd * slope;
    // Integrate only while it can still move the output.
    if ((raw < 1 || error < 0) && (raw > 0 || error > 0)) pid.integral = constrain(integral, -1.0f, 1.0f);
    pid.trim = PidKp * error + pid.integral - PidKd * slope;
    pid.previous = measured;
    pid.primed = true;
  }
  return sign * constrain(magnitude + pid.trim, 0.0f, 1.0f);
}

// 16. Autonomous intelligence
struct AutoRun {
  uint32_t cutAt, frontAt;
  bool cutActive;
  int8_t cutSign;
  uint32_t startedAt, lastVisibleAt, sweepAt, recoveryAt, phaseAt, progressAt;
  uint32_t invalidCounts[2], changesAtStart[2];
  bool encoderWindow, progressAlign;
  int64_t counts[2];
  float lastBearing, lastHeading, progressRange, progressHeading, edgeTurn;
  uint8_t progressRetries, edgeFlags, edgePhase;
  int8_t searchSign, progressSensor, lastSensor;
  bool sawTarget, lastHeadingValid, progressRecovery, defenceEngaged, progressArmed, openingCancelled, extendedSweep;
};
AutoRun run;
float tofRayX[3], tofRayY[3];

void resetHeadingFrame() {
  fusion = FusionWindow{};
  headingCaptured = false;
  run.lastHeadingValid = false;
  run.progressHeading = NAN;
  yawMismatch = turnMismatch = NAN;
  slipEstimate = false;
}

void resetFeedback() {
  headingCaptured = false;
  for (SpeedLoop &pid : speedLoop) pid = SpeedLoop{};
  pidSampleAt = encoderAt;
}

void applySensors(uint16_t mask, uint32_t now) {
  stopMotion(now, "SENSOR_CHANGE");
  const uint16_t changed = sensorMask ^ mask;
  sensorMask = mask;
  run = AutoRun{};
  target = Target{};
  for (uint8_t i = 0; i < 3; ++i) {
    if (!(changed & (1u << i))) continue;
    Range &r = tof[i];
    r.sensor.clearBusError();
    r.muxError = false;
    r.measured = false;
    r.sensorCode = 255;
    r.acquisitionAt = now;
    r.discardPending = enabledBit(i) && r.initialized;
    invalidateRange(r, !enabledBit(i) ? RangeState::Off :
                    r.initialized ? RangeState::Waiting : RangeState::Recovering);
  }
  for (uint8_t i = 0; i < 4; ++i) {
    if (changed & (1u << (3 + i))) { ir[i] = IrReading{}; ir[i].sampledAt = now; }
  }
  serviceIr(now);
  if (changed & 0x80) {
    headingAssist = false;
    imu.valid = imu.headingValid = false;
    imu.sampledAt = imuAt = now;
    imu.status = !enabledBit(7) ? "OFF" : imu.initialized ? "WAITING" : "DEVICE_ERROR";
    if (enabledBit(7) && !imu.initialized && i2cReady) initImu();
    yawMismatch = turnMismatch = NAN;
    slipEstimate = false;
  }
  if (changed & (EncoderBits | 0x80)) fusion = FusionWindow{};
  if (changed & EncoderBits) {
    speedPid = odometryValid = slipEstimate = false;
    odometryGap = true;
    yawMismatch = turnMismatch = NAN;
    for (uint8_t i = 0; i < 2; ++i) {
      if (!(changed & (1u << (8 + i)))) continue;
      enc[i].prime = true;
      enc[i].sampled = false;
      enc[i].rpm = enc[i].speed = NAN;
      enc[i].delta = enc[i].sampleMs = 0;
      enc[i].total = 0;
    }
  }
}

void locateTarget(uint32_t now) {
  // Use only fresh, confirmed returns. Score the expected radial change
  // during at most one frame, never a fabricated position or a push trigger.
  auto weight = [&](int i, float confidence) {
    const Range &r = tof[i];
    float change = 0;
    if (isfinite(r.closing) && r.mm > CloseMm) {
      const float limit = fminf(ProgressRangeMm, r.mm * SwitchMargin);
      change = constrain(r.closing * ForecastMs * .001f, -limit, limit);
    }
    const float hold = target.sensor == i ? 1 - SwitchMargin : 1;
    return hold * (1 - change / fmaxf(r.mm, TofMinMm)) / confidence;
  };
  Target candidate;
  float bestCost = INFINITY, bestX = 0, bestY = 0;
  for (uint8_t i = 0; i < 3; ++i) {
    const Range &r = tof[i];
    const uint32_t age = elapsed(now, r.acquisitionAt);
    if (r.status != RangeState::Valid || r.hits < ConfirmSamples ||
        age > 2 * TofPeriodMs || age > TargetFreshMs) continue;
    const TofPose &p = TofPosition[i];
    const float x = p.origin.x + r.mm * tofRayX[i];
    const float y = p.origin.y + r.mm * tofRayY[i];
    const float freshness = 1 - float(age) / TargetFreshMs;
    const float ambiguity = constrain(p.halfFovRad / Pi, 0.0f, 0.25f);
    const float confidence = constrain(0.55f + 0.30f * freshness + (i == 0 ? 0.15f : 0) - ambiguity, 0.0f, 1.0f);
    // Compare squared costs. Only the winner needs a square root and bearing.
    const float distance2 = x * x + y * y;
    // Hold an established lock through minor side-to-side cost changes.
    // A confirmed close front return has priority over side reflections.
    const bool frontHold = i == 0 && (r.mm <= CloseMm ||
        (target.sensor == 0 && state == State::Push && r.mm <= CloseMm + PushReleaseMm));
    // No arbitration cost is needed unless another valid ray competes.
    if (candidate.sensor >= 0) {
      if (bestCost == INFINITY) {
        const float w = weight(candidate.sensor, candidate.confidence);
        bestCost = candidate.mm * w * w;
      }
      const float w = weight(i, confidence);
      const float cost = distance2 * w * w;
      if (!(cost < bestCost)) continue; // Stable tie order, as in PERF3.
      bestCost = cost;
    }
    bestX = x;
    bestY = y;
    candidate = {int8_t(i), distance2, 0, r.closing, confidence, r.acquisitionAt, r.mm};
    if (frontHold) break;
  }
  if (candidate.sensor >= 0) {
    if (candidate.sensor == target.sensor && candidate.sampleMs == target.sampleMs &&
        candidate.rawRangeMm == target.rawRangeMm) {
      candidate.mm = target.mm;
      candidate.bearing = target.bearing;
    } else if (bestY == 0 && bestX > 0) {
      // Exact for the centered front ray. Other poses keep the general path.
      candidate.mm = bestX;
      candidate.bearing = 0;
    } else {
      candidate.mm = sqrtf(candidate.mm);
      candidate.bearing = atan2f(bestY, bestX);
    }
  }
  target = candidate;
}

float rotateToward(float bearing) {
  if (fabsf(bearing) < 0.03f) return 0;
  const float effort = constrain(fabsf(bearing * TrackGain), AlignMin, AlignEffort);
  return bearing > 0 ? -effort : effort; // Positive yaw points left; positive mixer steering points right.
}

bool serviceEdge(uint32_t now) {
  if (edgeMask) {
    if (state != State::EdgeRecovery) {
      setState(State::EdgeRecovery, now);
      run.edgeFlags = 0;
      run.progressRecovery = run.progressArmed = false;
      run.openingCancelled = true;
      tof[0].closeHits = 0;
    }
    // Remember both corners of the end that is out. A change of end replaces it.
    const uint8_t keep = !(edgeMask & 0x0C) ? 0x03 : !(edgeMask & 0x03) ? 0x0C : 0;
    run.edgeFlags = (run.edgeFlags & keep) | edgeMask;
    run.edgePhase = 0;
    run.phaseAt = now;
  }
  if (state != State::EdgeRecovery) return false;
  const uint8_t flags = run.edgeFlags;
  const bool front = flags & 0x03, rear = flags & 0x0C;
  const int side = ((flags & 0x05) ? 1 : 0) - ((flags & 0x0A) ? 1 : 0); // + means turn right
  const uint32_t age = elapsed(now, run.phaseAt);
  if (!run.edgePhase) {
    if (edgeMask || age < uint32_t(front ? tune(TuneBackMs) : tune(TuneForwardMs))) {
      if (front && rear) motorMix(EdgeEffort, side * tune(TuneSideSteer));
      else if (front) motorMix(-EdgeEffort, side * tune(TuneBackSteer));
      else motorMix(EdgeEffort, 0); // Rear out: full power back in, through any opponent.
      return true;
    }
    run.edgePhase = 1;
    run.phaseAt = now;
    run.edgeTurn = side ? side : run.searchSign ? run.searchSign : 1;
  }
  const bool targetAhead = tof[0].status == RangeState::Valid && elapsed(now, tof[0].acquisitionAt) <= 2 * TofPeriodMs;
  if (front && !rear && !targetAhead && elapsed(now, run.phaseAt) < uint32_t(tune(TuneTurnMs))) {
    motorMix(0, run.edgeTurn);
    return true;
  }
  run.sweepAt = now;
  run.extendedSweep = false;
  if (front && !rear) run.searchSign = run.edgeTurn > 0 ? 1 : -1;
  setState(State::Search, now);
  return false;
}

bool serviceProgressRecovery(uint32_t now) {
  if (!run.progressRecovery) return false;
  if (target.sensor == 0 && tof[0].mm <= CloseMm) {
    // A confirmed close frontal handover supersedes a timed search turn.
    run.progressRecovery = run.progressArmed = false;
    zeroMotion(now);
    return false;
  }
  if (elapsed(now, run.recoveryAt) < ProgressRecoveryMs) {
    setState(State::Search, now);
    motorMix(0, run.searchSign * RecoveryTurnEffort);
    return true;
  }
  run.progressRecovery = false;
  run.progressArmed = false;
  run.sweepAt = now;
  return false;
}

void checkProgress(uint32_t now) {
  const bool tracking = state == State::Align || state == State::Approach; // Holding a push is not a stall.
  if (!tracking || target.sensor < 0 || fmaxf(fabsf(requested[0]), fabsf(requested[1])) < ProgressEffort) {
    run.progressArmed = false;
    return;
  }
  // Require actual forward output at the approach baseline before timing
  // an obstruction. Near targets and deliberate pushes never enter this test.
  if (state == State::Approach && (target.sensor != 0 || tof[0].mm <= DefensiveMm ||
      motor[0].direction <= 0 || motor[1].direction <= 0 ||
      motor[0].duty < lroundf(ApproachEffort * MaxDuty) ||
      motor[1].duty < lroundf(ApproachEffort * MaxDuty))) {
    run.progressArmed = false;
    return;
  }
  const bool wheelsFresh = UseEncoderProgress && (sensorMask & EncoderBits) == EncoderBits &&
      odometryValid && enc[0].sampled && enc[1].sampled &&
      elapsed(micros(), encoderAt) <= EncoderSampleMs * 3000;
  if (!run.progressArmed || target.sensor != run.progressSensor ||
      run.progressAlign != (state == State::Align)) {
    run.progressAlign = state == State::Align;
    run.encoderWindow = wheelsFresh;
    run.progressArmed = true;
    run.progressAt = now;
    run.progressSensor = target.sensor;
    run.progressRange = tof[target.sensor].mm;
    run.progressHeading = headingFresh(now) ? imu.yaw : NAN;
    run.changesAtStart[0] = enc[0].changes;
    run.changesAtStart[1] = enc[1].changes;
    run.counts[0] = enc[0].total;
    run.counts[1] = enc[1].total;
    run.invalidCounts[0] = enc[0].badSample;
    run.invalidCounts[1] = enc[1].badSample;
    return;
  }
  run.encoderWindow &= wheelsFresh;
  // Treat even a single count or bad transition as inconclusive for a
  // stationary classification. Net-zero back-and-forth is not stationary.
  for (uint8_t i = 0; i < 2; ++i) {
    if (enc[i].changes != run.changesAtStart[i] || enc[i].total != run.counts[i] ||
        enc[i].badSample != run.invalidCounts[i])
      run.encoderWindow = false;
  }
  if (elapsed(now, run.progressAt) < ProgressMs) return;
  const bool closing = run.progressRange - tof[target.sensor].mm >= ProgressRangeMm;
  const bool yawKnown = headingFresh(now) && isfinite(run.progressHeading);
  const bool yawMovement = yawKnown && fabsf(wrapAngle(imu.yaw - run.progressHeading)) >= ProgressYawRad;
  run.progressArmed = false;
  // The gyro remains authoritative when wheels slip in a turn. Encoder
  // fallback only acts on a complete window with zero observed movement.
  const bool stalled = state == State::Align ?
      (yawKnown ? !yawMovement : run.encoderWindow) :
      run.encoderWindow && !closing && !yawMovement;
  if (!stalled) {
    run.progressRetries = 0;
    return;
  }
  zeroMotion(now);
  // Keep alternating escape directions. Giving up loses the match.
  if (run.progressRetries < MaxProgressRetries) ++run.progressRetries;
  run.searchSign = -run.searchSign;
  run.recoveryAt = now;
  run.progressRecovery = true;
  run.sawTarget = false;
  setState(State::Search, now);
}

// 17. All ten autonomous strategies
uint8_t selectedOpening(uint8_t selected, uint32_t seed) {
  if (selected != 8) return selected;
  constexpr uint8_t openings[] = {1, 2, 3, 4, 5, 6, 7, 10};
  seed ^= seed >> 16;
  seed *= 0x7feb352dU;
  seed ^= seed >> 15;
  return openings[seed % (sizeof(openings) / sizeof(openings[0]))];
}

bool commandOpening(uint32_t now) {
  const uint32_t age = elapsed(now, run.startedAt);
  if (run.openingCancelled) return false;
  if (age >= OpeningMs) run.openingCancelled = true;
  // Never stretch a blind opening across a lost ray or a feint across
  // a closing threat. Flanks cut out and back relative to first lock.
  if (target.sensor == 0 && isfinite(target.closing) &&
      target.closing >= DefensiveClosingMmPerSec) run.openingCancelled = true;
  if (run.cutActive && target.sensor != 0) {
    run.searchSign = -run.cutSign;
    run.openingCancelled = true;
  }
  if (run.openingCancelled) return false;
  if (target.sensor == 0 && tof[0].mm <= DefensiveMm) {
    run.openingCancelled = true;
    return false;
  }
  if (target.sensor > 0) {
    // A confirmed lateral return warrants aiming now, not finishing a blind arc.
    run.openingCancelled = true;
    return false;
  }
  // A missing or unconfirmed front ray permits the planned turn only.
  float forward = 0;
  if (target.sensor == 0) {
    const float near = constrain((DetectMm - tof[0].mm) / (DetectMm - DefensiveMm), 0.0f, 1.0f);
    forward = OpeningEffort + near * (ApproachEffort - OpeningEffort);
  }
  switch (openingStrategy) {
    case 2:
    case 3: {
      const int side = openingStrategy == 2 ? -1 : 1;
      if (target.sensor != 0) { motorMix(0, side * FlankSteering); break; }
      if (!run.cutActive) { run.cutAt = now; run.cutActive = true; }
      const uint32_t t = elapsed(now, run.cutAt);
      if (t >= 2 * CutMs) { run.openingCancelled = true; return false; }
      run.cutSign = t < CutMs ? side : -side;
      motorMix(forward, run.cutSign * CutSteer);
      break;
    }
    case 4: motorMix(forward, age < FeintMs ? FlankSteering : -FlankSteering); break;
    case 5: motorMix(forward, age < FeintMs ? -FlankSteering : FlankSteering); break;
    case 7: motorMix(forward, run.searchSign * FlankSteering); break; // Side Hunting
    case 10:
      if (age < FeintMs) motorMix(0, -run.searchSign * FlankSteering);
      else motorMix(forward, run.searchSign * FlankSteering);
      break;
    default: return false; // Direct, defensive and adaptive use their engagement logic immediately.
  }
  setState(State::Search, now);
  return true;
}

uint8_t chooseAdaptive() {
  if (target.sensor < 0) return 6;
  // Wheel/IMU disagreement is telemetry only, never a competition control input.
  if (run.progressRetries) return 7;
  // A confirmed side ray is actionable even at lower confidence. Waiting
  // for front-ray confidence on the side used to strand Adaptive in Counter.
  if (target.sensor > 0) return 7;
  const bool closingFast = isfinite(target.closing) && target.closing >= DefensiveClosingMmPerSec;
  if (target.mm > DefensiveMm && !closingFast &&
      target.confidence < (adaptiveStrategy == 6 ? 0.80f : 0.80f - SwitchMargin)) return 6;
  return 1;
}

void searchForTarget(uint32_t now, bool defensive) {
  setState(State::Search, now);
  if (defensive && openingStrategy != 9 && !run.defenceEngaged) {
    motorMix(0, 0);
    return;
  }
  if (run.sawTarget && elapsed(now, run.lastVisibleAt) < LostTargetMs) {
    // Adaptive distinguishes a frontal dropout from a lateral crossing.
    // On frontal loss both wheels are already cut. A short stationary
    // recheck avoids a needless pivot and reversal on a one-frame gap.
    // Lost side returns justify rotation only, never forward travel.
    if (openingStrategy == 9 && !run.progressRetries) {
      if (run.lastSensor == 0 && elapsed(now, run.lastVisibleAt) < RecheckMs) {
        motorMix(0, 0);
        return;
      }
      if (run.lastSensor > 0 && !AllowMemoryYaw) {
        motorMix(0, run.searchSign * PursuitEffort);
        return;
      }
    }
    float bearing = run.lastBearing;
    if (AllowMemoryYaw && headingFresh(now) && run.lastHeadingValid) bearing = wrapAngle(bearing - wrapAngle(imu.yaw - run.lastHeading));
    const float steering = rotateToward(bearing);
    motorMix(0, steering == 0 ? SearchEffort * run.searchSign : steering);
    return;
  }
  run.sawTarget = false;
  // Break a repetitive short arc when the entire sector is clear.
  // A missing/invalid sensor immediately restores the ordinary sweep.
  bool allClear = true;
  for (const Range &r : tof) {
    if (rangeStatus(r, now) != RangeState::NoTarget ||
        elapsed(now, r.acquisitionAt) > 2 * TofPeriodMs) { allClear = false; break; }
  }
  const bool broad = (openingStrategy == 9 || openingStrategy == 7) && allClear;
  // After an edge, use the normal sector until a deliberate new run.
  const uint32_t span = broad && !run.edgeFlags ? ClearSpanMs : SearchSweepMs;
  if (elapsed(now, run.sweepAt) >= span * (run.extendedSweep ? 2u : 1u)) {
    run.extendedSweep = true;
    run.searchSign = -run.searchSign;
    run.sweepAt = now;
  }
  // The amount of clearance after a recovery is unknown. Stay with
  // PROD2's first sweep until the next search pass, even on a clear bus.
  const bool clearSweep = allClear && (run.extendedSweep ||
                          (!run.edgeFlags && (openingStrategy == 1 || broad)));
  motorMix(0, (clearSweep ? (run.extendedSweep ? AlignEffort : ClearScan) : SearchEffort) * run.searchSign);
}

void trackOpponent(uint32_t now, bool sideHunting) {
  if (target.sensor < 0 || elapsed(now, tof[target.sensor].acquisitionAt) > 2 * TofPeriodMs) {
    zeroMotion(now);
    return;
  }
  const float frontRange = tof[target.sensor].mm;
  float bearing = target.bearing;
  if (sideHunting && openingStrategy != 9 && target.sensor == 0 && frontRange > DefensiveMm &&
      elapsed(now, run.frontAt) < CutMs && !(target.closing >= DefensiveClosingMmPerSec)) {
    bearing = wrapAngle(bearing - run.searchSign * SideHuntOffsetRad);
  }
  if (target.sensor != 0 || fabsf(bearing) > AlignThresholdRad) {
    setState(State::Align, now);
    float turn = rotateToward(bearing);
    if (target.sensor != 0 && frontRange < DefensiveMm) {
      const float urgency = constrain((DefensiveMm - frontRange) / (DefensiveMm - CloseMm), 0.0f, 1.0f);
      turn = copysignf(AlignEffort + urgency * (ApproachEffort - AlignEffort), turn);
    }
    // Adaptive closes a lateral gap faster if range is falling quickly.
    if (openingStrategy == 9 && target.sensor > 0 &&
        target.closing >= DefensiveClosingMmPerSec)
      turn = copysignf(ApproachEffort, turn);
    motorMix(0, turn);
    return;
  }
  const bool close = frontRange <= CloseMm ||
                     (state == State::Push && frontRange <= CloseMm + PushReleaseMm);
  setState(close ? State::Push : State::Approach, now);
  const float steer = constrain(-TrackGain * bearing, -AlignEffort, AlignEffort);
  // Project only one sample period along the confirmed front ray. This
  // estimate cannot create a lock, trigger PUSH, or survive a missing sample.
  float effort = close ? PushEffort : ApproachEffort;
  if (!close) {
    // Reach push-entry effort by the defensive range. Preserve the original
    // one-frame projection when fast closing calls for earlier commitment.
    const float lead = isfinite(target.closing) && target.closing > 0 ?
        fminf(ProgressRangeMm, target.closing * (0.001f * TofPeriodMs)) : 0;
    const bool chase = openingStrategy == 9 && target.confidence >= 0.80f &&
                       (target.closing <= -DefensiveClosingMmPerSec || run.progressRetries ||
                        (target.closing >= DefensiveClosingMmPerSec && frontRange <= 2 * DefensiveMm));
    // Commit on rapid range change or after a progress retry. Reach existing
    // push-entry effort sooner. No increase in the push or slew limits.
    const float blend = chase ? 1.0f : constrain((DetectMm + lead - frontRange) / (DetectMm - DefensiveMm), 0.0f, 1.0f);
    effort = blend >= 1 ? PushEffort : effort + blend * (PushEffort - ApproachEffort);
  }
  // Require three actual near readings. A second timer after confirmation
  // would delay the same evidence and can mature without another sample.
  if (close && frontRange <= CloseMm && steer == 0 &&
      tof[0].closeHits >= SustainedCloseSamples)
    effort = 1.0f; // Same 0..MaxDuty path and slew as full stick, in every strategy.
  motorMix(fminf(effort, 1.0f - fabsf(steer)), steer);
}

// 17b. Neural Fighter
// A full-power attack reflex plus a small recurrent network that can bend or
// override it. Trained in simulation/train.py against scripted robots, the
// previous firmware and itself. Boundary recovery always runs first.
struct NeuralState { float memory[NeuralMem], action[2]; uint32_t seenAt[3], edgeAt[2]; bool seen[3], edge[2]; int8_t side; };
NeuralState neural;

void neuralCommand(uint32_t now) {
  float in[NeuralIn + NeuralMem + 1];
  int n = 0;
  bool see[3];
  float closeness[3];
  for (int i = 0; i < 3; ++i) {
    const Range &r = tof[i];
    see[i] = r.status == RangeState::Valid && elapsed(now, r.acquisitionAt) <= 2 * TofPeriodMs;
    closeness[i] = see[i] ? 1 - r.mm / DetectMm : 0;
    if (see[i]) { neural.seen[i] = true; neural.seenAt[i] = r.acquisitionAt; }
    in[n++] = see[i];
    in[n++] = closeness[i];
    in[n++] = neural.seen[i] ? expf(-.004f * elapsed(now, neural.seenAt[i])) : 0;
    in[n++] = see[i] && isfinite(r.closing) ? constrain(r.closing * .001f, -1.5f, 1.5f) : 0;
  }
  // Which way to turn if the target disappears: + is right.
  if (see[1] != see[2]) neural.side = see[2] ? 1 : -1;
  in[n++] = neural.side;
  for (int i = 0; i < 2; ++i) {
    const float top = wheelTop(i, false);
    in[n++] = wheelFresh(i) ? constrain(enc[i].rpm / (top > 1 ? top : MotorRpm), -1.5f, 1.5f) : neural.action[i];
    in[n++] = neural.action[i];
  }
  // Wheel driven hard but slow: we are in a shoving match.
  in[n++] = wheelFresh(0) && wheelFresh(1) ? neural.action[0] + neural.action[1] - in[13] - in[15] : 0;
  for (int i = 0; i < 2; ++i) in[n++] = neural.edge[i] ? expf(-.003f * elapsed(now, neural.edgeAt[i])) : 0;
  in[n++] = expf(-.0015f * elapsed(now, run.startedAt));
  in[n++] = (see[0] && tof[0].mm < 150) ? 1 : 0;
  in[n++] = odometryValid ? constrain(odomOmega * .2f, -1.5f, 1.5f) : 0;
  in[n++] = run.searchSign;
  for (int i = 0; i < NeuralMem; ++i) in[n++] = neural.memory[i];
  in[n++] = 1;

  float hidden[NeuralHid + 1];
  int w = 0;
  for (int h = 0; h < NeuralHid; ++h) {
    float sum = 0;
    for (int i = 0; i < NeuralIn + NeuralMem + 1; ++i) sum += weight(w++) * in[i];
    hidden[h] = tanhf(sum);
  }
  hidden[NeuralHid] = 1;
  float out[NeuralOut];
  for (int o = 0; o < NeuralOut; ++o) {
    float sum = 0;
    for (int h = 0; h <= NeuralHid; ++h) sum += weight(w++) * hidden[h];
    out[o] = tanhf(sum);
  }
  for (int i = 0; i < NeuralMem; ++i) neural.memory[i] += .1f * (out[2 + i] - neural.memory[i]);

  // Reflex
  float drive, turn;
  const bool lostRecently = neural.side && (elapsed(now, neural.seenAt[neural.side > 0 ? 2 : 1]) < tune(TuneMemoryMs) ||
      (neural.seen[0] && elapsed(now, neural.seenAt[0]) < tune(TuneMemoryMs)));
  if (see[0]) {
    drive = 1;
    turn = tune(TuneFrontSteer) * (see[2] - see[1]);
    setState(tof[0].mm <= CloseMm ? State::Push : State::Approach, now);
  } else if (see[1] || see[2]) {
    const int side = see[1] && see[2] ? (tof[2].mm < tof[1].mm ? 1 : -1) : neural.side;
    drive = tune(TuneSideDrive);
    turn = side;
    run.searchSign = side;
    setState(State::Align, now);
  } else if (lostRecently) {
    drive = 0;
    turn = neural.side;
    setState(State::Search, now);
  } else {
    drive = tune(TuneScanDrive);
    turn = tune(TuneScanTurn) * run.searchSign;
    setState(State::Search, now);
  }
  if (see[0] && FrontPriority) {
    // Front ToF has priority: full power at the target, only steering is learned.
    motorMix(1, constrain(turn + FrontTrim * out[1], -1.0f, 1.0f));
  } else if (!see[0] && !see[1] && !see[2] && !lostRecently && ZigzagSearch) {
    // Nothing seen: full speed forward, weaving. The edge reflex turns it back.
    const float weave = (elapsed(now, run.startedAt) / ZigzagMs) % 2 ? 1 : -1;
    motorMix(1, ZigzagSteer * weave);
  } else
    motorMix(constrain(drive + 2 * out[0], -1.0f, 1.0f), constrain(turn + 2 * out[1], -1.0f, 1.0f));
  neural.action[0] = requested[0];
  neural.action[1] = requested[1];
}

// 18. State machine
const char *startAuto(uint32_t now, uint32_t seed, uint32_t delayMs) {
  if (mode != Mode::Autonomous || active()) return "AUTONOMOUS_STATE";
  if (hardFault) return "FAULT_LATCHED";
  if (!motionConfigured()) return "MOTOR_NOT_CONFIGURED";
  fault = nullptr;
  zeroMotion(now);
  run = AutoRun{};
  neural = NeuralState{};
  run.searchSign = seed & 1 ? 1 : -1;
  openingStrategy = selectedOpening(strategy, seed);
  adaptiveStrategy = 1;
  countdownDurationMs = delayMs;
  setState(State::Countdown, now);
  return nullptr;
}

void autonomousCommand(uint32_t now) {
  // A failed sensor is ignored. The remaining ones keep fighting.
  if (state == State::Countdown) {
    if (countdownRemaining(now)) return;
    tof[0].closeHits = 0; // discard any countdown push history
    run.startedAt = run.sweepAt = now;
    fightStartedAt = now;
    matchInProgress = true;
    ++matchesStarted;
    setState(State::Search, now);
  }
  if (MatchLimitMs && elapsed(now, run.startedAt) >= MatchLimitMs) {
    stopMotion(now, "MATCH_FINISHED", State::Finished);
    return;
  }
  for (int i = 0; i < 2; ++i) if (edgeMask & (i ? 0x0C : 0x03)) { neural.edge[i] = true; neural.edgeAt[i] = now; }
  if (serviceEdge(now)) return;
  if (openingStrategy == NeuralStrategy) { neuralCommand(now); return; }
  if (serviceProgressRecovery(now)) return;
  // Do not inherit a full-push streak across an expired front frame.
  if (elapsed(now, tof[0].acquisitionAt) > 2 * TofPeriodMs) tof[0].closeHits = 0;
  // A missing front measurement cannot authorize blind forward opening travel.
  if (rangeStatus(tof[0], now) == RangeState::Invalid) run.openingCancelled = true;
  if (target.sensor != 0 && (state == State::Push || state == State::Approach ||
      requested[0] + requested[1] > 0 || (motor[0].duty && motor[1].duty &&
      motor[0].direction > 0 && motor[1].direction > 0))) {
    // Drop old forward effort before evaluating any new search or handover.
    zeroMotion(now);
  }
  // A single front return can arrest an ongoing search pivot, never
  // initiate travel. A second distinct sample is still required to advance.
  if (target.sensor < 0 && tof[0].status == RangeState::Valid &&
      tof[0].hits == 1 && elapsed(now, tof[0].acquisitionAt) <= TofPeriodMs) {
    run.progressArmed = false;
    setState(State::Search, now);
    motorMix(0, 0);
    return;
  }
  if (commandOpening(now)) return;

  adaptiveStrategy = openingStrategy == 9 ? chooseAdaptive() : openingStrategy;
  const bool defensive = adaptiveStrategy == 6;
  if (target.sensor < 0) {
    // Stop advancing before reacquiring. A later lock starts a new progress window.
    run.progressArmed = false;
    searchForTarget(now, defensive);
    return;
  }
  // Counter faces side threats but holds its ground until intercept.
  if (defensive && target.sensor == 0 && tof[0].mm > DefensiveMm &&
      (!isfinite(target.closing) || target.closing < DefensiveClosingMmPerSec)) {
    run.progressArmed = false;
    setState(State::Search, now);
    motorMix(0, 0);
    return;
  }
  run.defenceEngaged = true;
  if (target.sensor == 0 && (!run.sawTarget || run.lastSensor != 0))
    run.frontAt = now;
  // Anchor memory once per actual ray. Reusing a ray cannot refresh its yaw.
  if (!run.sawTarget || run.lastSensor != target.sensor ||
      run.lastVisibleAt != tof[target.sensor].acquisitionAt) {
    run.lastSensor = target.sensor;
    run.lastBearing = target.bearing;
    run.lastHeading = imu.yaw;
    run.lastHeadingValid = headingFresh(now);
    run.lastVisibleAt = tof[target.sensor].acquisitionAt;
  }
  run.sawTarget = true;
  run.extendedSweep = false;
  run.sweepAt = now;
  if (fabsf(target.bearing) > AlignThresholdRad) run.searchSign = target.bearing > 0 ? -1 : 1;
  trackOpponent(now, adaptiveStrategy == 7);
  checkProgress(now);
}

// Preserve the requested arc instead of ramping both wheels straight until
// the slower wheel reaches its target. Never accelerate either wheel faster.
// Falling arcs, stops, pivots and recovery retain independent deceleration.
void coordinateArc(float *goal, float dt) {
  const bool manualArc = state == State::Manual && !speedPid && !headingAssist;
  if (!manualArc && state != State::Search && state != State::Approach) return;
  if (goal[0] * goal[1] <= 0 || goal[0] == goal[1] || MaxDuty <= 0) return;
  const int sign = goal[0] > 0 ? 1 : -1;
  float gap[2];
  for (int i = 0; i < 2; ++i) {
    if (motor[i].direction * sign < 0 &&
        (manualArc || motor[i].duty || motor[1-i].duty)) return;
    gap[i] = fabsf(goal[i]) * MaxDuty - motor[i].effort;
  }
  const bool rising = gap[0] > 0 && gap[1] > 0;
  if (!rising) return;
  const float step = dt * AccelDutyPerSec;
  const float largest = fmaxf(fabsf(gap[0]), fabsf(gap[1]));
  if (largest <= step) return;
  for (int i = 0; i < 2; ++i)
    goal[i] = sign * (motor[i].effort + gap[i] * (step / largest)) / (MaxDuty ? MaxDuty : 1);
}

void runControl(uint32_t now) {
  const uint32_t dtMs = elapsed(now, lastControlAt);
  if (dtMs < ControlMs) return;
  lastControlAt = now;
  maxControlGapMs = max(maxControlGapMs, dtMs);
  if (!active()) { locateTarget(now); return; }
  if (hardFault) {
    stopMotion(now, "PWM_FAILURE", State::Fault);
    return;
  }
  if (EnableTiltStop && imuFresh(now) && (fabsf(imu.roll) > TiltLimitRad || fabsf(imu.pitch) > TiltLimitRad)) {
    stopMotion(now, "TILT_LIMIT", State::Fault);
    return;
  }
  if (state == State::Manual) {
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
    if (manualLink == Link::Usb && !Serial) {
      stopMotion(now, "USB_LOSS");
      return;
    }
#endif
    if (elapsed(now, lastDriveAt) >= ManualTimeoutMs) {
      stopMotion(now, "COMMAND_TIMEOUT");
      return;
    }
    locateTarget(now);
    manualCommand(now);
  } else {
    locateTarget(now);
    autonomousCommand(now);
  }
  if (!active()) return;
  // When starting a two-wheel autonomous maneuver from rest, neither
  // wheel should creep alone during the other's reversal dwell. Edge
  // withdrawal always retains the original independent response.
  bool pairedRestart = false;
  if (state != State::Manual && state != State::EdgeRecovery &&
      !motor[0].duty && !motor[1].duty && requested[0] && requested[1]) {
    for (uint8_t i = 0; i < 2; ++i) {
      if (motor[i].direction * requested[i] >= 0) continue;
      if (elapsed(now, motor[i].zeroAt) < ReverseMs) return;
      pairedRestart = true;
    }
  }
  const bool freshSample = pidSampleAt != encoderAt;
  pidSampleAt = encoderAt;
  float goal[2];
  for (uint8_t i = 0; i < 2; ++i) {
    if (freshSample) { learnWheel(i); if (i) learnBalance(); }
    goal[i] = speedPid ? pidCommand(i, requested[i], freshSample) : requested[i];
  }
  const float dt = (pairedRestart ? ControlMs : min<uint32_t>(dtMs, MaxStepMs)) * 0.001f;
  coordinateArc(goal, dt);
  for (uint8_t i = 0; i < 2; ++i) {
    updateMotor(i, goal[i], dt, now);
    if (hardFault) {
      stopMotion(now, "PWM_FAILURE", State::Fault);
      return;
    }
  }
}


// 19. Serial Monitor and native USB commands
char serialInput[BodyLimit + 1], serialOutput[JsonCapacity], serialAck[192];
size_t serialUsed, serialSize, serialSent, serialAckSize;
bool serialDiscard;
uint8_t serialQuery; // 1 = status, 2 = config, 3 = synchronized wheel sample
uint32_t serialAt;

void queueSerialStatus(bool configuration, uint32_t now) {
  if (serialSize != serialSent) return;
  Output out{serialOutput, sizeof(serialOutput)};
  if (configuration) writeConfig(out);
  else writeStatus(out, now);
  out.literal("\n");
  serialSize = out.full ? 0 : out.size;
  serialSent = 0;
}

// One read-only USB query per response. No continuous high-rate traffic by default.
void queueSample() {
  Output out{serialOutput, sizeof(serialOutput)};
  out.add("{\"sampleUs\":%lu,\"version\":\"%s\",\"wheel\":[", (unsigned long)encoderAt,Version);
  for (uint8_t i=0; i<2; ++i) {
    out.add("%s",i ? "," : "");
    if (!wheelFresh(i)) { out.literal("null"); continue; }
    out.add("[%d,%d,%lu,%lu,",int(snapshotDemand[i]),int(snapshotDuty[i]),
            (unsigned long)enc[i].sample,(unsigned long)enc[i].badSample);
    out.number(enc[i].rpm);
    out.literal("]");
  }
  out.literal("]}\n");
  serialSize = out.full ? 0 : out.size;
  serialSent = 0;
}

void serialLine(uint32_t now) {
  Packet p;
  if (!serialDiscard && parsePacket(serialInput, p)) {
    const char *op = stringField(p, "op");
    if (p.size == 1 && !strcmp(op, "sample")) { serialQuery = 3; return; }
    if (p.size == 1 && (!strcmp(op, "status") || !strcmp(op, "config"))) {
      serialQuery = !strcmp(op, "config") ? 2 : 1;
      return;
    }
    Output out{serialAck, sizeof(serialAck)};
    writeCommandResult(out, executeCommand(p, Link::Usb, now));
    out.literal("\n");
    serialAckSize = out.full ? 0 : out.size;
  } else {
    Output out{serialAck, sizeof(serialAck)};
    writeCommandResult(out, {400, "JSON"});
    out.literal("\n");
    serialAckSize = out.size;
  }
}

void serviceSerial(uint32_t now) {
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  if (!Serial) {
    serialUsed = serialSize = serialSent = serialAckSize = serialQuery = 0;
    serialDiscard = false;
    return;
  }
#endif
  for (uint8_t n = 0; n < 64 && Serial.available() > 0; ++n) {
    const int input = Serial.read();
    if (input < 0) break;
    if (input == '\n') {
      serialInput[serialUsed] = 0;
      if (serialDiscard || serialUsed) serialLine(millis());
      serialUsed = 0;
      serialDiscard = false;
    } else if (input == 0 || serialUsed == BodyLimit) serialDiscard = true;
    else if (!serialDiscard) serialInput[serialUsed++] = char(input);
  }

  const int space = Serial.availableForWrite();
  if (space <= 0) return;
  if (serialSent == serialSize && serialAckSize) {
    // Keep replies and periodic telemetry on separate complete lines.
    memcpy(serialOutput, serialAck, serialAckSize);
    serialSize = serialAckSize;
    serialSent = serialAckSize = 0;
  }
  now = millis();
  if (serialSent == serialSize && serialQuery) {
    if (serialQuery == 3) queueSample();
    else queueSerialStatus(serialQuery == 2, now);
    serialQuery = 0;
  }
  // Explicit USB queries and STOP are never deferred. Piggyback the
  // periodic report on a quieter pass, with one control-period deadline.
  if (serialSent == serialSize && elapsed(now, serialAt) >= SerialPeriodMs &&
      (!httpSnapshotWritten || elapsed(now, serialAt) >= SerialPeriodMs + ControlMs)) {
    serialAt = now;
    queueSerialStatus(false, now);
  }
  if (serialSent < serialSize) {
    const size_t length = min<size_t>(min<size_t>(space, 64), serialSize - serialSent);
    serialSent += Serial.write(reinterpret_cast<const uint8_t *>(serialOutput + serialSent), length);
  }
}

// 20. setup()
void setup() {
  initMotors();
  for (uint8_t i = 0; i < 3; ++i) {
    tofRayX[i] = cosf(TofPosition[i].yawRad);
    tofRayY[i] = sinf(TofPosition[i].yawRad);
  }
  Serial.begin(SerialBaud);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
  Serial.setTxTimeoutMs(0); // Bound USB backpressure when the host stops reading.
#endif

  pinMode(ButtonPin, INPUT_PULLUP);
  buttonRaw = buttonPressed = digitalRead(ButtonPin) == LOW;
  buttonChangeAt = millis();
  for (uint8_t i = 0; i < 4; ++i) pinMode(IrPin[i], INPUT);
  initEncoders();
  i2cReady = Wire.begin(SdaPin, SclPin, BusHz);
  Wire.setTimeOut(WireTimeoutMs);
  if (i2cReady) {
    for (uint8_t i = 0; i < 3; ++i) initTofChannel(i);
    initImu();
    initOled();
  } else {
    for (Range &range : tof) range.status = RangeState::CommunicationError;
    imu.status = "COMMUNICATION_ERROR";
  }
  initPreferences();
  initWifi();

  // Register the Arduino loop with the ESP32 task watchdog. Keep motion disabled if unavailable.
  uint32_t idleMask = 0;
#if CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU0
  idleMask |= 1;
#endif
#if CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU1
  idleMask |= 2;
#endif
  const esp_task_wdt_config_t watchdogConfig = {WatchdogMs, idleMask, true};
  const esp_err_t oldStatus = esp_task_wdt_status(nullptr);
  const esp_err_t configStatus = oldStatus == ESP_ERR_INVALID_STATE ?
      esp_task_wdt_init(&watchdogConfig) : esp_task_wdt_reconfigure(&watchdogConfig);
  watchdogReady = configStatus == ESP_OK &&
      (esp_task_wdt_status(nullptr) == ESP_OK || esp_task_wdt_add(nullptr) == ESP_OK);
  if (!watchdogReady) {
    if (!hardFault) fault = "WATCHDOG_INIT";
    hardFault = true;
  }

  controlEpoch = esp_random();
  const uint32_t now = millis();
  stateAt = lastControlAt = now;
  encoderAt = micros();
  if (hardFault) setState(State::Fault, now);
  serviceIr(now);
}

// Schedule one job. Skip early ready-register reads during the quiet part
// of each continuous frame. Retain round-robin fairness and the bus speed.
int nextRangeJob(uint32_t now) {
  // A pending front lock or third near return gets the first due bus
  // slot. One attempt per frame, then resume the previous round-robin slot.
  Range &front = tof[0];
  const bool pending = ((state == State::Push || state == State::Approach) &&
                        target.sensor == 0) || front.hits == 1 ||
      (front.closeHits && front.closeHits < SustainedCloseSamples);
  if (active() && enabledBit(0) && pending && front.measured &&
      front.status == RangeState::Valid && front.lastProbeAt == front.frameStartedAt &&
      elapsed(now, front.frameStartedAt) >= TofPeriodMs &&
      elapsed(now, front.acquisitionAt) <= 2 * TofPeriodMs) {
    front.lastProbeAt = now;
    return 0;
  }
  for (uint8_t slot = 0; slot < 3; ++slot) {
    const uint8_t i = (nextTof + slot) % 3;
    Range &r = tof[i];
    if (!enabledBit(i) || elapsed(now, r.lastProbeAt) < TofPollMs) continue;
    // Start the next probe one millis tick before nominal frame completion.
    // Time the period from transaction start, not after the result transfer.
    if (r.measured && !rangeNeedsRecovery(r.status) && r.status != RangeState::Recovering &&
        elapsed(now, r.frameStartedAt) < TofPeriodMs - 1) continue;
    if (elapsed(now, tofAt) < TofPollMs &&
        (!r.measured || elapsed(now, r.frameStartedAt) < TofPeriodMs)) continue;
    if (rangeNeedsRecovery(r.status) && elapsed(now, r.recoveryAt) < TofRecoveryMs) continue;
    if (r.status == RangeState::Recovering && (active() || buttonStartPending)) continue;
    r.lastProbeAt = now;
    nextTof = (i + 1) % 3;
    return i;
  }
  return -1;
}

void serviceBus(uint32_t now) {
  // Keep IMU service bounded even when each ToF read takes a full slot.
  if (enabledBit(7) && imu.initialized && elapsed(now, imuAt) >= ImuPeriodMs + TofPollMs) {
    imuAt = now;
    readImu(now);
    return;
  }
  const int channel = nextRangeJob(now);
  if (channel >= 0) {
    tofAt = now;
    readTof(channel, now);
  } else if (enabledBit(7) && imu.initialized && elapsed(now, imuAt) >= ImuPeriodMs) {
    imuAt = now;
    readImu(now);
  } else if (!active() && !buttonStartPending && (!oledReady || oledError) &&
             elapsed(now, oledInitAt) >= TofRecoveryMs) {
    initOled(); // one idle-only retry after a missed startup probe or a failed transfer
  } else if (oledReady && (oledPriority != bool(fault || state == State::Countdown) ||
                           oledOffset != OledBytes || elapsed(now, oledAt) >= OledPeriodMs)) {
    serviceOled(now);
  }
}

void serviceControl(uint32_t now) {
  const uint8_t previousEdges = edgeMask;
  serviceIr(now);
  serviceButton(now);
  if (mode == Mode::Autonomous && active() && (edgeMask & ~previousEdges)) zeroMotion(now);
  runControl(now);
}

void serviceWatchdog(uint32_t now) {
  if (watchdogReady && esp_task_wdt_reset() != ESP_OK) {
    watchdogReady = false;
    hardFault = true;
    fault = "WATCHDOG_FEED";
    stopMotion(now, "WATCHDOG_FEED", State::Fault);
  }
}

// 21. loop()
void loop() {
  const uint32_t loopStartedUs = micros();
  uint32_t now = millis();
  serviceWatchdog(now);
  serviceControl(now);

  encoderSampled = false;
  sampleEncoders(micros());
  now = millis();
  updateOdometry(now);
  updateFusion(now);
  serviceStationCount(now);
  serviceHttp(millis());
  now = millis();
  if (active() && now != irReadAt) serviceControl(now);
  serviceSerial(millis());

  // Skip the bus job when networking consumed the remaining control period.
  // Slow clients cannot force an extra I2C transaction before the next STOP check.
  now = millis();
  if (active() && now != irReadAt) serviceControl(now);
  if (i2cReady && elapsed(now, lastControlAt) < ControlMs) serviceBus(now);
  // Recheck STOP and boundaries before yielding after a bus or network job.
  now = millis();
  if (active()) serviceControl(now); // runControl still enforces the 5 ms period.
  servicePreferences(now);
  maxLoopWorkUs = max(maxLoopWorkUs, elapsed(micros(), loopStartedUs));
  vTaskDelay(1); // Let the idle task run between bounded control passes.
}


/*
HTTP API v1  -  Control Center integration
  odometry.windowMismatchRadPerSec is wheel minus gyro turn magnitude over one
  valid encoder window. slipAgreement requires a matching instantaneous indication.
  Both may be null. studyRateRadPerSec is always null in production.
  imu.yawClipped is null without fresh mapped data. A rail hit invalidates yaw and resets its origin.

ESP32: http://192.168.4.1:80 on the BO3BO3 WPA2 access point.
Browser clients reach it through the planned local same-origin bridge. Keep
the bearer token on that bridge. The firmware serves JSON and no website.

Transport
* HTTP/1.1, one request per TCP connection. Requests are authenticated with
  Authorization: Bearer <ApiToken>. No CORS, upgrades, pipelining or compression.
* GET requests have no body. POST requests require Content-Type: application/json
  and Content-Length. The maximum header and body lengths are 1024 and 256 bytes.
  Send a complete request promptly. An incomplete connection can close after
  HttpDeadlineMs (default 140 ms on the robot after accept).
* Commands are flat JSON objects. Field names are case-sensitive. JSON strings
  in commands are restricted to letters, digits, hyphens and underscores.
  Booleans are JSON true/false. Unsigned integers are decimal u32 values.
  Unknown/extra fields, duplicate keys, malformed numeric values and non-finite
  inputs are rejected. Responses have Cache-Control: no-store.

Endpoints
* GET /api/v1/status  -  live snapshot (fields below).
* GET /api/v1/config  -  current volatile options, motion limits, strategy names
  and nominal geometry. No stored credentials are returned.
* POST /api/v1/command  -  use the command forms below. The acknowledgment is
  {"ok":true,"epoch":123,"lastSeq":2,"error":null}. On a rejection, ok=false and
  error is a machine-readable string. 400 invalid command/request, 401 missing
  or wrong token, 404 route, 409 state/freshness conflict, 413 size, 415 media
  type, 500 response limit. An HTTP timeout has no JSON guarantee.

Command envelope and timing
* Except for stop/disarm, each command adds epoch (from status or acknowledgment),
  seq (strictly above lastSeq; start at 1), and atMs (the robot clock when the
  event was created). Poll status, estimate the robot clock conservatively
  with a local monotonic clock, and do not refresh timestamps on queued inputs.
* u32 clock and ages wrap at 2^32. New/future, expired, wrong-epoch and replayed
  commands cannot move the motors. Once a command passes the envelope checks,
  its seq is consumed even if its arguments/state are subsequently rejected.
* A STOP, disarm, mode change, timeout or fault invalidates the old epoch.
  Read the new epoch before sending another action. Keep one command writer.
  A timed-out response can follow an executed command. Read state to reconcile;
  never issue another start, arm or motion command automatically on reconnect.

Commands (replace epoch/seq/atMs with current values)
  {"op":"sensors","epoch":123,"seq":1,"atMs":1000,"mask":1023}
  {"op":"mode","epoch":123,"seq":1,"atMs":1000,"mode":"MANUAL"}
  {"op":"arm","epoch":124,"seq":1,"atMs":1030}
  {"op":"drive","epoch":124,"seq":2,"atMs":1050,"throttle":0,"steering":0,"scale":0.4,"held":false}
  {"op":"drive","epoch":124,"seq":3,"atMs":1100,"throttle":0.6,"steering":-0.2,"scale":0.4,"held":true}
  {"op":"stop"}
  {"op":"disarm"}
  {"op":"mode","epoch":125,"seq":1,"atMs":1200,"mode":"AUTONOMOUS"}
  {"op":"configure","epoch":126,"seq":1,"atMs":1240,"strategy":8,"startDelayMs":5000,"headingAssist":false,"speedPid":false,"displayEnabled":true,"displayMode":1}
  {"op":"start","epoch":126,"seq":2,"atMs":1280,"seed":10813}

* sensors: complete volatile bitmask 0..1023. Bits 0..9 = Front, Left, Right
  ToF, FL, FR, RL, RR IR, IMU, left and right encoder. Boot enables all.
  Only while stopped. STOP_FIRST if active, pending a physical start or
  faulted. SENSOR_MASK if malformed. Success disarms and advances epoch.
  Confirm sensorMask via fresh status. Any IR off is stationary-only.
  Front ToF required for autonomous. Side ToFs may be explicitly excluded.
  OFF is distinct from NO_TARGET. Disabled measurements are null.
* mode: MONITOR, MANUAL or AUTONOMOUS. A mode change stops motion.
* arm: deliberate activation in MANUAL. The same link (HTTP or USB) must send
  the neutral, released drive packet before accepting held=true.
* drive: throttle and steering [-1,1], scale [0,1], held boolean. Positive
  throttle is forward, positive steering is right. Send input about every 50 ms,
  including while released if it should remain armed. held=false immediately
  zeros PWM. A packet older than 220 ms cannot refresh the 250 ms manual lease.
  Lease expiration, Wi-Fi/USB loss and STOP require a new arm and neutral input.
* configure: changes runtime options as a group, while stopped. Supply
  the current values of unchanged options from GET config. Strategy 1-10,
  startDelayMs 5000-15000, three booleans, and optional displayMode 0-6.
  Omit displayMode to retain it. Standard OLED modes and display enabled are
  saved while disarmed. Strategy defaults to Adaptive (9) at each power-on.
  IDs: 0 Robot Status; 1 Competition; 2 ToF; 3 IR; 4 Motors; 5 IMU; 6 Custom Text.
* displayText: while stopped, send textHex with up to 63 printable ASCII
  characters encoded as lowercase hex ("-" clears it) and displayEnabled.
  Selects Custom Text for this boot. Status and config expose customTextHex.
* start: deliberate start in AUTONOMOUS. seed is a u32 match seed. The physical
  latching switch starts a five-second countdown on a fresh, debounced HIGH-to-LOW
  transition from rest. Either raw transition during an active run stops it.
  Booting LOW never starts a run. Website Start uses the configured delay.
  The robot executes the countdown and match locally without a network
  heartbeat. The browser still sends STOP if the operator requests it.
* stop/disarm: both zero PWM, invalidate queued commands and clear recoverable
  fault state. Hard PWM/watchdog failures stay latched until reset.

Status response
  api, version, name, clockMs, epoch, lastSeq
  sensorMask, tofReady, irReady, irSampleMs, freeHeap, minHeap, freePsram,
  stackLowBytes (bytes). Motor requestedPwm is signed pre-ramp demand.
  Motors and IMU supply sampleMs on the same clock, null before sampling.
  mode, state, strategy, openingStrategy, adaptiveStrategy, countdownMs, startDelayMs
  motionConfigured, manualNeutral, manualLink ("HTTP","USB","NONE"), watchdogReady
  motionBlockers: array of active conditions from FORWARD_LEVEL_LEFT,
    FORWARD_LEVEL_RIGHT, MAX_DUTY, PWM_LEFT, PWM_RIGHT, WATCHDOG.
    An empty array means the motor configuration gate is clear. Other state,
    button or autonomous sensor conditions can still reject a command.
  buttonPressed (debounced), buttonRawLow (raw), wifi, stations, oled, i2cReady
  wifi: READY, AP_PASSWORD_REQUIRED, API_TOKEN_REQUIRED or AP_START_FAILED.
  displayMode, autonomousReady, maxControlGapMs, maxLoopWorkUs
  The timing maxima cover the current boot, including disarmed work.
  transportErrors, rejectedCommands, lastStop, fault (null when clear), resetReason
  motors[LEFT,RIGHT]: pwm (0-255), direction (-1 reverse, 0 zero duty, 1 forward),
    count (signed raw cumulative quadrature count), delta (raw sample increment),
    invalidTransitions, rpm (signed after calibration), mps (signed after calibration).
  edgeMask, unknownIrMask: bit order FL,FR,RL,RR from least significant bit.
  edges: front, rear, left, right; booleans or null when insufficient IR information.
  ir[FL,FR,RL,RR]: high (raw boolean), edge (true for configured boundary level,
    false for stable clear, null when not configured or not yet settled).
  oledProbe is the last OLED Wire address probe result or null if not attempted.
  tof[FRONT,LEFT,RIGHT]: channel, status, mm, sampleMs, sensorCode, confirmed,
    muxError and busError (nullable bundled driver transport code).
    WAITING, VALID, NO_TARGET, INVALID, TIMEOUT, COMMUNICATION_ERROR,
    DEVICE_ERROR, STALE, RECOVERING, DISCONNECTED. DISCONNECTED means the sensor
    address did not acknowledge on its mux channel. VALID can precede confirmation. NO_TARGET can have
    a valid distance beyond the acquisition threshold or null for no return.
    sensorCode is the last Pololu RangeStatus; sampleMs is the last acquisition time.
  target: null or {sensor,distanceMm,bearingRad,closingMmPerSec,confidence,sampleMs}.
    sensor is the ToF array index, distanceMm is from the axle frame using the
    configured sensor ray, bearing is positive left, and closing speed is along
    the sensing ray. Confidence [0,1] is a heuristic, not a probability.
  imu: status, whoAmI, nativeAccelG[3], nativeGyroDps[3], robotAccelG[3],
    robotGyroDps[3], yawRad, rollRad, pitchRad, vibrationRmsG.
    stepG is the acceleration vector change between consecutive samples.
    impactCandidate stays null without a qualified threshold.
    Yaw is local and resets after a measurement gap. Native axes need no mapping.
  odometry: null or {xM,yM,yawRad,vMps,omegaRadPerSec,yawMismatchRadPerSec,possibleSlip}.
    Origin is relative and restarts after an invalid encoder interval. Slip is
    advisory only. turnMagnitudeMismatchRadPerSec compares magnitudes while yaw sign is unverified.
  Unavailable numeric readings are null. No battery or simulated data is emitted.

Config response
  encoderProgress, feedforward, precisionTurn, impactConfigured,
  sensorMask, headingConfigured, sustainedPushSamples, api, name, pwmHz, maxDuty, delayMinMs, delayMaxMs, manualTimeoutMs,
  manualMaxAgeMs, commandMaxAgeMs, strategy, startDelayMs, headingAssist, speedPid,
  pidConfigured, displayEnabled, displayMode, ledSupported,
  strategies[{id,name}], geometry. ledSupported is false for this board configuration.
  geometry has nominalWheelRadiusMm, nominalTrackMm, frontMm, rearMm, halfWidthMm,
  arenaRadiusMm, boundaryWidthMm, irMm[4][x,y,z], tofMmRad[3][x,y,z,yaw],
  tofHalfFovRad[3] (null when unknown), imuMm[x,y,z]. Positive X forward, Y left,
  Z up. Coordinate origin is the ground projection of the drive-axle midpoint.

Native USB: 115200 baud, newline-delimited JSON. Same command envelopes and
acknowledgments over the local USB link, without HTTP headers. Use one in-flight
command at a time. Send {"op":"status"} or {"op":"config"} to request a snapshot.
Status is also emitted once per second when USB can drain the transmit buffer.
*/
