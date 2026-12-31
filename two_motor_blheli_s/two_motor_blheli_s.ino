/*
  Closed-loop control of TWO Ingenium 23:1 gearmotors (3670 1200KV), forwards and
  backwards, from one BLHeli_S 60A 4-in-1 ESC.
  Parts: Teensy 4.1, ReadytoSky 60A BLHeli_S 4-in-1 ESC (3-6S), and one AS5600 on the
         MOTOR shaft (before the gearbox) of each motor.
  Only for BLHeli_S ESCs like this one. Never use it with a one-way car or boat ESC.
  Tested against a simulated ESC and motors only, never yet on the real parts.

  WIRING
    ESC signal 1 -> pin 2     motor A on the three pads of ESC output 1
    ESC signal 2 -> pin 3     motor B on the three pads of ESC output 2
    ESC GND      -> GND
    ESC BAT/VBAT -> nothing!  It carries the full battery voltage and kills the Teensy.
    Sensor A: SDA 18, SCL 19, VCC 3.3V, GND and DIR to GND
    Sensor B: SDA 17, SCL 16, VCC 3.3V, GND and DIR to GND   (its own two pins: both
              sensors have the same address, so they cannot share wires)
    Run it from the battery, not a bench supply: slowing down sends current back.

  FIRST TIME: take the load off both shafts, connect the battery, type e. It switches the
  ESC to two-way mode, finds which way each motor turns, and saves both.

  COMMANDS   (a = only motor A, b = only motor B, neither = both)
    90              both turn 90 degrees forward, stop, and keep that position: if
                    something pushes a shaft more than KEEP_DEG away it turns back BY
                    ITSELF. Send x before touching a shaft.
    a 90            only motor A
    a 90 b -45      A forward and B backwards at the same time
    90 50           the same with at most about 50 kg.cm. A second number up to 70 is torque
    90 300 50       at up to 300 RPM and about 50 kg.cm
    g 90            go to 90 degrees counted from zero, undoing any extra turns
    s 250  s -250   keep turning at 250 RPM, forwards or backwards. s 250 50 sets torque too
    x               stop, let go of the position, clear a fault
    z               make the present position zero
    r 300           speed for angle moves     (60 to 400 RPM, 400 at power-up)
    q 50            torque limit              (10 to 70 kg.cm, 60 at power-up; calculated)
    l 10            seconds of hard work allowed before a 60 s rest
    v 24.6          battery voltage from a multimeter, at rest: the torque limit needs it
    p               print status
    d               print the recording of the last move
    e               set up the ESC

  Short angles go past the target and come back. Once this ESC starts a motor it always
  finishes a fixed start sequence, about a third of a turn of the output shaft; "e"
  measures how much. The ESC makes no torque at standstill: only friction holds the load.

  Control it with control_panel.html (Chrome or Edge) or with the Serial Monitor: 115200
  baud, line ending "Newline". Closing either of them stops both motors.
*/
#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>

#if !defined(__IMXRT1062__)
#error "This sketch needs a Teensy 4.1: the ESC signal must be timed to a fraction of a microsecond."
#endif

// ---------- Settings you may change ----------
const uint8_t ESC_PIN_A = 2;
const uint8_t ESC_PIN_B = 3;
const uint32_t DSHOT_BITS_PER_S = 300000;   // 150000 is slower but better over long wires
const bool STOP_BOTH_ON_FAULT = true;       // a fault on one motor also stops the other

const float GEAR_RATIO = 23.0f;   // use the exact ratio if known: errors add up every turn
const float MAX_RPM = 400.0f;     // output shaft limit (faults at 1.25 times this)
const float MIN_RPM = 60.0f;      // the ESC switches itself off at about 27 RPM (4-pole motor)
const float CREEP_RPM = 60.0f;    // speed just before stopping (more if the motor has only 2 poles)
const float RAMP_RPM_PER_S = 1000.0f;       // speeding up
const float SLOW_RPM_PER_S = 1000.0f;       // slowing down
const float CREEP_DEG = 6.0f;               // distance at CREEP_RPM, to settle
const float MAX_MOVE_DEG = 3600.0f;

const float KEEP_DEG = 20.0f;               // pushed further than this = go back
const float KEEP_MOVED_DEG = 5.0f;          // and only if something moved it
const unsigned long KEEP_WAIT_MS = 1500;    // shaft must be still this long first
const unsigned long KEEP_OK_MS = 3000;      // still in place this long = it worked
const uint8_t KEEP_TRIES = 3;               // then let go: the load is too heavy to keep

// Torque limit. There is no current sensor, so the current is calculated from the
// throttle, the speed and the battery voltage. Never checked with a real load.
const float TORQUE_MIN = 10.0f;             // kg.cm at the output shaft
const float TORQUE_MAX = 70.0f;
const float TORQUE_SPARE = 1.5f;            // so that the set torque is there with weak parts
const float ESC_MAX_A = 60.0f;              // per motor, from the ESC's listing
const float BRAKE_A = 30.0f;                // while slowing down
const float AMPS_PER_KGCM = 0.67f;          // 1200 KV motor, gearbox 80 % efficient
const float VOLTS_PER_RPM = GEAR_RATIO / 1200.0f;
const float MOTOR_OHMS = 0.022f;            // with the ESC
const float BATTERY_OHMS = 0.11f;           // pack, wires and fuse
const float BATTERY_MAX_A = 25.0f;          // for both motors together: what the cells are rated for
const float BATTERY_PEAK_A = 30.0f;         // the fuse
const float MAX_DUTY = 0.60f;

// Burst limit. Nothing here measures temperature, so time under load is limited instead.
const float HARD_A = 16.0f;                 // more motor current than this = hard work
const float REST_S = 60.0f;
const float BURST_MIN_S = 5.0f;
const float BURST_MAX_S = 60.0f;

const float KP = 0.5f * VOLTS_PER_RPM;      // volts per RPM of error
const float KI = 15.0f * VOLTS_PER_RPM;     // volts per RPM per second
const float I_MAX_V = 3.0f;

const unsigned long START_STALL_MS = 1500;  // not turning: the ESC itself tries 4 times
const unsigned long RUN_STALL_MS = 250;     // stopped while running
const unsigned long TOO_SLOW_MS = 2000;     // far under the wanted speed
const int WEAK_MS = 100;
const uint8_t MAGNET_GAIN_MAX = 120;        // of 128. Good runs had 45 to 90
// ---------------------------------------------

// ESC values: 0 = stop, 48 to 1047 = one way, 1048 to 2047 = the other way, slowest
// first. 1 to 47 are commands, which only count with the last bit set and sent over 6 times.
// DANGER: if the ESC is NOT in two-way mode, 1048 means half throttle forwards. So every
// start switches two-way mode on again, and the first one also proves that it is on.
const uint16_t ESC_STOP = 0;
const uint16_t ONE_WAY = 48;
const uint16_t OTHER_WAY = 1048;
const uint16_t CMD_TWO_WAY_ON = 10;
const uint16_t CMD_SAVE = 12;
const unsigned long WAKE_CMD_MS = 20;       // two-way command at every start
const unsigned long WAKE_GAP_MS = 20;
const unsigned long WAKE_PROOF_MS = 300;    // slowest reverse: nothing may move

const uint8_t AS5600_ADDR = 0x36;
const uint8_t REG_CONF_HI = 0x07;
const uint8_t REG_STATUS = 0x0B;
const uint8_t REG_RAW_ANGLE = 0x0C;
const uint8_t REG_AGC = 0x1A;
const long COUNTS_PER_REV = (long)(4096.0f * GEAR_RATIO + 0.5f);  // per output turn
const unsigned long TICK_US = 1000;         // both sensors and both motors, every ms
const float TICK_S = 0.001f;
const unsigned long BAD_READ_US = 20000;    // no good reading for this long = fault
const unsigned long LOST_US = 100000;       // out of touch too long to know the angle
const unsigned long FREEZE_MS = 50;         // sketch stuck this long = the timer slows the motors
const uint16_t FREEZE_STEP = 3;             // of 1000, per ms
const float RPM_TAU_S = 0.008f;             // speed filter
const uint32_t LOG_MAX = 16000;             // 16 s per motor

enum Mode { STOPPED, WAKING, SPEED, MOVING, BRAKING, FAULT, SETUP };

struct Motor {
  const uint8_t index;
  const char name;
  TwoWire &bus;

  // sensor
  bool sensorOk = false;
  bool magnetWeak = false;
  int weakMs = 0;
  int lastRaw = 0;
  unsigned long lastGoodUs = 0;
  int64_t counts = 0;               // 64 bit so long runs cannot overflow
  int64_t zero = 0;
  float rpm = 0;                    // output shaft, + = forward
  unsigned long stillSince = 0;     // last time the shaft was seen moving

  // saved by "e"
  bool ready = false;
  int8_t escSign = 1;               // which half of the ESC's range is forward
  float minMoveDeg = 150;           // shortest turn the ESC can make

  // settings
  float moveRpm = MAX_RPM;
  float torque = 60;
  float burstLimitS = 15;

  // running
  Mode mode = STOPPED;
  Mode afterWake = MOVING;
  int dir = 1;
  bool proven = false;              // the ESC was seen to be in two-way mode
  unsigned long wakeSince = 0;
  int64_t wakeCounts = 0;
  float topRpm = 0;                 // for this run, after sharing the battery
  float plannedA = 0;               // battery current this run may need
  float refRpm = 0;
  float integralV = 0;
  float volts = 0;                  // to the motor
  float amps = 0;                   // calculated motor current
  bool turning = false;
  unsigned long stuckSince = 0;     // time and place of the last full motor turn
  int64_t turnMark = 0;
  uint8_t quarters = 0;             // one bit for each quarter of the motor turn
  unsigned long reverseSince = 0;
  unsigned long slowSince = 0;
  unsigned long brakeSince = 0;
  unsigned long faultSince = 0;

  // angle moves
  int64_t goal = 0;                 // where it must end
  int64_t legGoal = 0;              // where this leg ends
  bool comeBack = false;            // a second leg follows
  int64_t moveStart = 0;
  int64_t cutCounts = 0;
  float cutRpm = 0;                 // 0 = this stop was not aimed at a place
  float stopS[2] = {0.008f, 0.008f};   // stopping distance / speed, backwards and forwards; learned
  bool keep = false;
  uint8_t keepTries = 0;
  int64_t restCounts = 0;

  float burstUsedS = 0;
  bool resting = false;
  uint32_t logCount = 0;

  Motor(uint8_t i, char n, TwoWire &b) : index(i), name(n), bus(b) {}
};

Motor motors[2] = {Motor(0, 'A', Wire), Motor(1, 'B', Wire1)};
DMAMEM uint32_t logBuf[2][LOG_MAX];   // angle 12 bits, throttle 10 bits, gap/4 us 10 bits

struct Saved {
  uint32_t magic;
  int8_t escSign[2];
  uint8_t ready[2];
  float minMoveDeg[2];
};
const uint32_t SAVED_MAGIC = 0x32534C42;

struct Request {                    // one typed command for one motor
  Motor *motor;
  char cmd;                         // 0 = angle from here
  uint8_t count;
  float values[3];
};

const char HELP_TEXT[] = "Type an angle for both motors, or a 90, b -90, a 90 b -45. "
                         "Commands: g angle, s rpm, x, z, r rpm, q torque, l s, v volts, p, d, e. Firmware 2";

float batteryV = 24.0f;
unsigned long lastTickUs = 0;
unsigned long lastPrint = 0;
char line[48];
uint8_t lineLen = 0;

bool isRunning(const Motor &m) {
  return m.mode == WAKING || m.mode == SPEED || m.mode == MOVING || m.mode == BRAKING;
}

// Drops text instead of waiting for the computer while a motor runs.
class SafeSerial : public Print {
 public:
  size_t write(uint8_t c) override {
    bool busy = isRunning(motors[0]) || isRunning(motors[1]);
    if (busy && Serial.availableForWrite() < 1) return 1;
    return Serial.write(c);
  }
  using Print::write;
};
SafeSerial out;

void say(const Motor &m, const __FlashStringHelper *text) {
  out.print(m.name);
  out.print(F(": "));
  out.println(text);
}

// True once when the control panel or Serial Monitor is closed: nobody can press stop then.
// Programs that never report being open do not trigger it.
bool portClosed() {
  static bool open = false;
  bool before = open;
  open = Serial.dtr();
  return before && !open;
}

float countsToDeg(int64_t c) { return (float)c * (360.0f / COUNTS_PER_REV); }
int64_t degToCounts(float d) { return (int64_t)lroundf(d * (COUNTS_PER_REV / 360.0f)); }
bool isStill(const Motor &m) { return millis() - m.stillSince > 300; }

// ---------- ESC signal (DShot) ----------

volatile uint16_t escPacket[2] = {0, 0};
volatile unsigned long lastTickMs = 0;
volatile bool froze = false;
uint32_t bitCycles, zeroCycles, oneCycles;
IntervalTimer escTimer;

uint16_t makePacket(uint16_t value, bool command) {
  uint16_t p = (value << 1) | (command ? 1 : 0);
  return (p << 4) | ((p ^ (p >> 4) ^ (p >> 8)) & 0x0F);
}

void setEsc(Motor &m, uint16_t value) { escPacket[m.index] = makePacket(value, false); }

void sendCommand(Motor &m, uint16_t command) { escPacket[m.index] = makePacket(command, true); }

// The start of the range that turns the motor this way.
uint16_t escBase(const Motor &m, int dir) { return dir * m.escSign > 0 ? ONE_WAY : OTHER_WAY; }

// If the sketch hangs, this brings the motors down gently. If this stops too, the ESC
// switches off by itself after 0.3 s without a signal.
void slowDownFrozen() {
  for (int i = 0; i < 2; i++) {
    uint16_t value = escPacket[i] >> 5;
    if (value < ONE_WAY) continue;
    froze = true;
    uint16_t base = value >= OTHER_WAY ? OTHER_WAY : ONE_WAY;
    value = value - base > FREEZE_STEP ? value - FREEZE_STEP : base;
    escPacket[i] = makePacket(value, false);
  }
}

// Sends one packet to both ESC channels at once, every ms, from a timer. Takes 53 us.
FASTRUN void sendPackets() {
  if (millis() - lastTickMs > FREEZE_MS) slowDownFrozen();
  uint16_t a = escPacket[0];
  uint16_t b = escPacket[1];
  noInterrupts();
  uint32_t start = ARM_DWT_CYCCNT;
  for (uint16_t bit = 0x8000; bit; bit >>= 1) {
    digitalWriteFast(ESC_PIN_A, HIGH);
    digitalWriteFast(ESC_PIN_B, HIGH);
    while (ARM_DWT_CYCCNT - start < zeroCycles) {}
    if (!(a & bit)) digitalWriteFast(ESC_PIN_A, LOW);
    if (!(b & bit)) digitalWriteFast(ESC_PIN_B, LOW);
    while (ARM_DWT_CYCCNT - start < oneCycles) {}
    digitalWriteFast(ESC_PIN_A, LOW);
    digitalWriteFast(ESC_PIN_B, LOW);
    while (ARM_DWT_CYCCNT - start < bitCycles) {}
    start += bitCycles;
  }
  interrupts();
}

// ---------- Sensors ----------

bool readRegs(Motor &m, uint8_t reg, uint8_t *buf, uint8_t n) {
  m.bus.beginTransmission(AS5600_ADDR);
  m.bus.write(reg);
  if (m.bus.endTransmission() != 0) return false;
  if (m.bus.requestFrom(AS5600_ADDR, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = m.bus.read();
  return true;
}

bool readRaw(Motor &m, int &raw) {
  uint8_t status, b[2];
  if (!readRegs(m, REG_STATUS, &status, 1)) return false;
  if (!(status & 0x20)) return false;     // no magnet detected
  m.magnetWeak = status & 0x10;
  if (!readRegs(m, REG_RAW_ANGLE, b, 2)) return false;
  raw = ((b[0] & 0x0F) << 8) | b[1];
  return true;
}

bool setupSensor(Motor &m) {
  m.sensorOk = false;
  uint8_t conf;
  if (!readRegs(m, REG_CONF_HI, &conf, 1)) return false;
  m.bus.beginTransmission(AS5600_ADDR);
  m.bus.write(REG_CONF_HI);
  m.bus.write((uint8_t)(conf | 0x03));    // fastest filter
  if (m.bus.endTransmission() != 0) return false;
  if (!readRaw(m, m.lastRaw)) return false;
  m.lastGoodUs = micros();
  m.rpm = 0;
  m.weakMs = 0;
  m.sensorOk = true;
  return true;
}

void fault(Motor &m, const __FlashStringHelper *why);
bool magnetOk(Motor &m);

void sampleSensor(Motor &m) {
  if (!m.sensorOk) return;                // a dead sensor must not slow the other motor down
  int raw;
  bool ok = readRaw(m, raw);
  unsigned long t = micros();
  unsigned long gap = t - m.lastGoodUs;
  if (!ok) {
    if (gap > BAD_READ_US) {
      m.sensorOk = false;
      fault(m, F("the sensor is not answering, or sees no magnet. Check its wires."));
    }
    return;
  }
  m.lastGoodUs = t;
  if (gap > LOST_US) {                    // start again from here
    m.lastRaw = raw;
    m.rpm = 0;
    return;
  }
  if (isRunning(m) && m.logCount < LOG_MAX) {
    uint16_t value = escPacket[m.index] >> 5;
    uint32_t steps = value >= OTHER_WAY ? value - OTHER_WAY : value >= ONE_WAY ? value - ONE_WAY : 0;
    logBuf[m.index][m.logCount++] = (uint32_t)raw | (steps << 12)
                                    | ((uint32_t)constrain(gap / 4, 0UL, 1023UL) << 22);
  }
  // After a short gap the shaft can have passed half a turn, so choose the number of
  // whole turns that fits the speed already measured.
  float dt = gap * 1e-6f;
  float expected = m.rpm * COUNTS_PER_REV / 60.0f * dt;
  long d = raw - m.lastRaw;
  d += 4096L * lroundf((expected - d) / 4096.0f);
  m.lastRaw = raw;
  m.quarters |= 1 << (raw >> 10);
  m.counts += d;
  float now = (float)d / COUNTS_PER_REV * 60.0f / dt;
  m.rpm += (now - m.rpm) * dt / (RPM_TAU_S + dt);
}

// ---------- Stopping and faults ----------

void clearRun(Motor &m) {
  m.turning = false;
  m.refRpm = 0;
  m.integralV = 0;
  m.weakMs = 0;
  m.stuckSince = m.reverseSince = m.slowSince = 0;
}

void startBraking(Motor &m, bool aimed) {
  float along = m.dir * m.rpm;
  clearRun(m);
  m.cutCounts = m.counts;
  m.cutRpm = aimed ? max(along, 1.0f) : 0;
  m.brakeSince = millis();
  m.mode = BRAKING;
}

void letGo(Motor &m) {
  m.keep = false;
  m.comeBack = false;
}

void stopMotor(Motor &m) {
  letGo(m);
  if (m.mode == WAKING) {
    setEsc(m, ESC_STOP);
    m.plannedA = 0;
    m.mode = STOPPED;
  } else if (m.mode == SPEED || m.mode == MOVING) {
    startBraking(m, false);
  } else if (m.mode == BRAKING) {
    m.cutRpm = 0;
  }
}

void fault(Motor &m, const __FlashStringHelper *why) {
  if (m.mode == FAULT) return;
  bool wasIdle = m.mode == STOPPED;
  letGo(m);
  // Jammed or turning the wrong way: off at once. Otherwise down in steps, because a
  // sudden zero at speed shorts the motor and makes a very large current.
  if (m.dir * m.rpm < 30) m.volts = 0;
  bool offNow = wasIdle || m.mode == WAKING || m.mode == SETUP || m.dir * m.rpm < -30;
  m.faultSince = offNow ? 0 : millis();
  if (offNow) m.volts = m.amps = 0;
  if (offNow && !m.sensorOk) m.rpm = 0;   // no longer known
  clearRun(m);
  m.plannedA = 0;
  m.proven = false;                       // the ESC may have lost its power
  m.mode = FAULT;
  if (!m.faultSince) setEsc(m, ESC_STOP);
  out.print(m.name);
  out.print(F(": FAULT: "));
  out.println(why);
  out.println(F("Fix it, then send x to clear."));
  Motor &other = motors[1 - m.index];
  if (STOP_BOTH_ON_FAULT && !wasIdle && isRunning(other)) {
    say(other, F("stopping too."));
    stopMotor(other);
  }
}

// ---------- Limits ----------

// The ESC switches off when the motor is too slow, and starting again would overshoot.
// The fewer poles the motor has, the longer its shortest turn and the higher that speed,
// so the turn measured by "e" also gives a safe slow speed: 60 RPM for 4 poles.
float creepRpm(const Motor &m) { return constrain(0.41f * (m.minMoveDeg - 10.0f), CREEP_RPM, 140.0f); }

float frictionAmps(float rpm) { return 0.9f + 0.0085f * rpm; }

float motorAmps(float torque, float rpm) { return torque * AMPS_PER_KGCM + frictionAmps(rpm); }

float batteryAmps(float torque, float rpm) {
  float a = motorAmps(torque, rpm);
  return ((VOLTS_PER_RPM * rpm + MOTOR_OHMS * a) * a + 12.0f) / batteryV;   // 12 W in the ESC
}

// Most motor current allowed at this speed.
float ampsAllowed(const Motor &m, float rpm) {
  float a = min(m.torque * TORQUE_SPARE * AMPS_PER_KGCM + frictionAmps(rpm), ESC_MAX_A);
  float share = motors[1 - m.index].plannedA > 0 ? 1.2f * m.plannedA : BATTERY_PEAK_A;
  float v = VOLTS_PER_RPM * rpm + MOTOR_OHMS * a;
  return min(a, max(share * batteryV - 12.0f, 50.0f) / v);
}

// Battery voltage under the load that both motors make now.
float loadedBattery() {
  float watts = 0;
  for (const Motor &m : motors) watts += m.volts * m.amps;
  return max(batteryV - BATTERY_OHMS * watts / batteryV, 15.0f);
}

// Highest speed, up to the wanted one, that keeps the battery within this current.
float speedThatFits(float wanted, float torque, float batteryA) {
  float rpm = wanted;
  while (rpm >= MIN_RPM && batteryAmps(torque, rpm) > batteryA) rpm -= 5.0f;
  return rpm;
}

float restNeeded(const Motor &m, float workS) {
  if (m.burstUsedS <= 0) return 0;
  float over = m.resting ? m.burstUsedS : m.burstUsedS + workS - m.burstLimitS;
  return max(over, 0.0f) * REST_S / m.burstLimitS;
}

void updateBurst(Motor &m) {
  bool running = m.mode == SPEED || m.mode == MOVING;
  if (running && m.amps > HARD_A) m.burstUsedS += TICK_S;
  else m.burstUsedS = max(m.burstUsedS - TICK_S * m.burstLimitS / REST_S, 0.0f);

  if (m.resting && m.burstUsedS <= 0) {
    m.resting = false;
    say(m, F("rested, ready again."));
  }
  // An angle move may finish, so that it still stops in the right place.
  if (running && m.burstUsedS >= m.burstLimitS + (m.mode == MOVING ? 5.0f : 0.0f)) {
    m.resting = true;
    stopMotor(m);
    out.print(m.name);
    out.print(F(": BURST LIMIT after "));
    out.print(m.burstLimitS, 0);
    out.println(F(" s of hard work. It must rest. Check the motor and ESC temperature."));
  }
}

void checkSafety(Motor &m, unsigned long now) {
  if (m.mode == STOPPED || m.mode == FAULT) return;
  float along = m.dir * m.rpm;
  if (fabsf(m.rpm) > 1.25f * MAX_RPM) {
    fault(m, F("too fast."));
    return;
  }
  if (m.mode == SETUP || m.mode == WAKING) return;
  if (along < -40) {
    if (!m.reverseSince) m.reverseSince = now;
    if (now - m.reverseSince > 30) {
      fault(m, F("turning the wrong way. If motor wires were changed, type e again."));
      return;
    }
  } else {
    m.reverseSince = 0;
  }
  if (m.mode == BRAKING) return;

  if (along > 30 && !m.turning) {
    m.turning = true;
    m.stuckSince = now;                   // the shorter limit counts from here
  }
  // A real turn passes through all four quarters. With a loose or off-centre magnet the
  // angle only swings, always by less than half a turn, while the motor may run freely.
  if (!m.stuckSince || (m.quarters == 15 && m.dir * (m.counts - m.turnMark) >= 4096)) {
    m.stuckSince = now;
    m.turnMark = m.counts;
    m.quarters = 0;
  } else if (now - m.stuckSince > (m.turning ? RUN_STALL_MS : START_STALL_MS)) {
    fault(m, m.turning ? F("no full motor turn seen. Shaft stuck, or magnet loose or off-centre.")
                       : F("did not start. Battery off, shaft stuck, or magnet loose or off-centre?"));
    return;
  }

  if (m.turning && along < 0.6f * m.refRpm) {
    if (!m.slowSince) m.slowSince = now;
    if (now - m.slowSince > TOO_SLOW_MS) {
      fault(m, F("cannot reach the speed: load too heavy, battery low, or the ESC's startup power is set too low."));
      return;
    }
  } else {
    m.slowSince = 0;
  }

  m.weakMs = max(m.weakMs + (m.magnetWeak ? 1 : -1), 0);
  if (m.weakMs > WEAK_MS) fault(m, F("magnet signal too weak. Check that it is tight and close to the sensor."));
}

// ---------- Running ----------

void setVolts(Motor &m, float volts) {
  m.volts = max(volts, 0.0f);
  float now = (m.volts - VOLTS_PER_RPM * max(m.dir * m.rpm, 0.0f)) / MOTOR_OHMS;
  m.amps += (max(now, 0.0f) - m.amps) * 0.02f;
  float duty = min(m.volts / loadedBattery(), MAX_DUTY);
  setEsc(m, escBase(m, m.dir) + (uint16_t)lroundf(duty * 999.0f));
}

// Speed control: the voltage for the wanted speed, corrected by the sensor and kept
// within the current limits.
void drive(Motor &m, float wantedRpm) {
  float along = m.dir * m.rpm;
  float emf = VOLTS_PER_RPM * max(along, 0.0f);
  float high = emf + MOTOR_OHMS * ampsAllowed(m, max(along, 0.0f));
  if (!m.turning) {                       // push with the allowed torque until it turns
    m.refRpm = creepRpm(m);
    setVolts(m, high);
    return;
  }
  m.refRpm = max(min(wantedRpm, m.refRpm + RAMP_RPM_PER_S * TICK_S), creepRpm(m));
  float err = m.refRpm - along;
  float want = VOLTS_PER_RPM * m.refRpm + MOTOR_OHMS * frictionAmps(m.refRpm) + KP * err + m.integralV;
  float low = max(emf - MOTOR_OHMS * BRAKE_A, 0.0f);
  bool atLimit = (want > high && err > 0) || (want < low && err < 0);
  if (!atLimit) m.integralV = constrain(m.integralV + KI * err * TICK_S, -I_MAX_V, I_MAX_V);
  setVolts(m, constrain(want, low, high));
}

void updateSpeed(Motor &m) {
  float slowest = m.refRpm - SLOW_RPM_PER_S * TICK_S;
  drive(m, max(m.topRpm, slowest));
}

void updateMove(Motor &m) {
  float along = m.dir * m.rpm;
  float left = m.dir * countsToDeg(m.legGoal - m.counts);
  float stopDeg = 6.0f * max(along, 0.0f) * m.stopS[m.dir > 0];
  if (left <= stopDeg) {
    startBraking(m, true);
    return;
  }
  float room = max(left - stopDeg - CREEP_DEG, 0.0f);
  float creep = creepRpm(m);
  float safe = sqrtf(creep * creep + 2.0f * SLOW_RPM_PER_S * room / 6.0f);
  drive(m, min(m.topRpm, safe));
}

void startLeg(Motor &m, int dir, Mode next) {
  m.dir = dir;
  m.afterWake = next;
  m.wakeSince = millis();
  m.wakeCounts = m.counts;
  m.mode = WAKING;
}

// Switches two-way mode on, and once after every power-up or fault proves that it is on.
void updateWake(Motor &m, unsigned long now) {
  unsigned long t = now - m.wakeSince;
  unsigned long proof = m.proven ? 0 : WAKE_PROOF_MS;
  if (t < WAKE_CMD_MS) {
    sendCommand(m, CMD_TWO_WAY_ON);
  } else if (t < WAKE_CMD_MS + WAKE_GAP_MS) {
    setEsc(m, ESC_STOP);
  } else if (t < WAKE_CMD_MS + WAKE_GAP_MS + proof) {
    setEsc(m, OTHER_WAY);
    if (llabs(m.counts - m.wakeCounts) > 400) {
      fault(m, F("the ESC is not in two-way mode, so it was stopped. Type x, then e."));
    }
  } else {
    m.proven = true;
    clearRun(m);
    m.quarters = 0;
    m.mode = m.afterWake;
  }
}

void startMove(Motor &m, int64_t goal) {
  float deg = countsToDeg(goal - m.counts);
  int dir = deg < 0 ? -1 : 1;
  m.goal = m.legGoal = goal;
  m.comeBack = fabsf(deg) < m.minMoveDeg;
  if (m.comeBack) m.legGoal = goal + dir * degToCounts(m.minMoveDeg);
  m.moveStart = m.counts;
  m.keep = false;
  startLeg(m, dir, MOVING);
}

void updateBrake(Motor &m, unsigned long now) {
  if (!isStill(m)) {
    // Only ever downwards, so that a bad sensor reading cannot drive the motor again.
    float brake = VOLTS_PER_RPM * max(m.dir * m.rpm, 0.0f) - MOTOR_OHMS * BRAKE_A;
    setVolts(m, min(brake, m.volts - 0.02f));
    if (now - m.brakeSince > 5000) fault(m, F("still turning 5 s after stopping. Is the load pulling it?"));
    return;
  }
  setEsc(m, ESC_STOP);
  m.volts = m.amps = 0;
  m.mode = STOPPED;
  if (m.cutRpm == 0) {
    m.plannedA = 0;
    say(m, F("stopped."));
    return;
  }
  if (m.cutRpm > 0.5f * creepRpm(m)) {      // learn how far it turns after the cut
    float &s = m.stopS[m.dir > 0];
    float seen = m.dir * countsToDeg(m.counts - m.cutCounts) / (6.0f * m.cutRpm);
    s = constrain(s + 0.4f * (seen - s), 0.0f, 0.1f);
  }
  if (m.comeBack) {
    m.comeBack = false;
    m.legGoal = m.goal;
    if (magnetOk(m)) startLeg(m, m.goal < m.counts ? -1 : 1, MOVING);
    else m.plannedA = 0;
    return;
  }
  m.plannedA = 0;
  m.keep = true;
  m.restCounts = m.counts;
  out.print(m.name);
  out.print(F(": stopped. Turned "));
  out.print(countsToDeg(m.counts - m.moveStart), 1);
  out.print(F(" deg, off by "));
  out.print(countsToDeg(m.counts - m.goal), 1);
  out.println(F(". Keeping this position; send x to let go."));
}

void updateFault(Motor &m, unsigned long now) {
  if (!m.faultSince) return;              // already off
  if (now - m.faultSince > 600) {
    setEsc(m, ESC_STOP);
    m.volts = m.amps = 0;
    m.faultSince = 0;
    if (!m.sensorOk) m.rpm = 0;           // no longer known
  } else {
    setVolts(m, m.volts - 0.06f);
  }
}

void updateKeep(Motor &m, unsigned long now) {
  if (!m.keep) return;
  float away = countsToDeg(m.counts - m.goal);
  if (fabsf(away) <= KEEP_DEG) {
    if (now - m.stillSince > KEEP_OK_MS) m.keepTries = 0;
    return;
  }
  if (m.keepTries == 0 && fabsf(countsToDeg(m.counts - m.restCounts)) < KEEP_MOVED_DEG) return;
  if (now - m.stillSince < KEEP_WAIT_MS) return;      // still being pushed
  if (m.keepTries >= KEEP_TRIES) {
    m.keep = false;
    say(m, F("still off after 3 tries, so letting go."));
    return;
  }
  Motor &other = motors[1 - m.index];
  float rpm = speedThatFits(m.moveRpm, m.torque, BATTERY_MAX_A - other.plannedA);
  if (restNeeded(m, 1.0f) > 0 || !magnetOk(m)) {      // never start by itself after a long rest
    m.keep = false;
    say(m, F("pushed away, but it cannot go back now, so letting go."));
    return;
  }
  if (rpm < MIN_RPM) return;                          // wait until the other motor is done
  m.keepTries++;
  m.topRpm = rpm;
  m.plannedA = batteryAmps(m.torque, rpm);
  out.print(m.name);
  out.print(F(": off by "));
  out.print(away, 1);
  out.println(F(" deg. Going back."));
  startMove(m, m.goal);
}

void updateMotor(Motor &m, unsigned long now) {
  if (fabsf(m.rpm) > 2) m.stillSince = now;
  checkSafety(m, now);
  updateBurst(m);
  switch (m.mode) {
    case STOPPED: updateKeep(m, now); break;
    case WAKING: updateWake(m, now); break;
    case SPEED: updateSpeed(m); break;
    case MOVING: updateMove(m); break;
    case BRAKING: updateBrake(m, now); break;
    case FAULT: updateFault(m, now); break;
    case SETUP: break;                    // "e" is in control
  }
}

bool tickIfDue() {
  if (micros() - lastTickUs < TICK_US) return false;
  lastTickUs = micros();
  if (froze) {
    for (Motor &m : motors) {
      if (isRunning(m) || m.mode == SETUP) fault(m, F("the sketch was stuck. Motors slowed down."));
    }
    froze = false;
  }
  for (Motor &m : motors) sampleSensor(m);
  unsigned long now = millis();
  for (Motor &m : motors) updateMotor(m, now);
  lastTickMs = millis();
  return true;
}

// ---------- Starting from a command ----------

// Never start on a poor signal: the motor could run without the sketch noticing.
bool magnetOk(Motor &m) {
  uint8_t status, gain;
  if (!m.sensorOk || !readRegs(m, REG_STATUS, &status, 1) || !readRegs(m, REG_AGC, &gain, 1)) {
    say(m, F("NOT STARTING: the sensor is not answering. Check its wires."));
    return false;
  }
  if ((status & 0x20) && !(status & 0x10) && gain < MAGNET_GAIN_MAX) return true;
  out.print(m.name);
  out.print(F(": NOT STARTING: magnet signal too weak, gain "));
  out.print(gain);
  out.println(F(". It must be tight, centred and 1 to 2 mm from the sensor."));
  return false;
}

bool readyToStart(Motor &m, float workS) {
  if (m.mode == FAULT) {
    say(m, F("in fault. Send x first."));
  } else if (!m.ready) {
    say(m, F("not set up yet. Take the load off, connect the battery and type e."));
  } else if (m.mode != STOPPED || !isStill(m)) {
    say(m, F("still moving. Wait, or send x."));
  } else if (restNeeded(m, workS) > 0) {
    out.print(m.name);
    out.print(F(": resting after hard work. Try again in "));
    out.print(restNeeded(m, workS) + 0.5f, 0);
    out.println(F(" s."));
  } else {
    return magnetOk(m);
  }
  return false;
}

void setTorque(Motor &m, float torque) {
  if (torque == m.torque) return;
  m.torque = torque;
  float seconds = torque <= 40 ? 30.0f : torque <= 60 ? 15.0f : 10.0f;
  m.burstUsedS *= seconds / m.burstLimitS;
  m.burstLimitS = seconds;
}

bool settingsOk(float rpm, float torque) {
  if (!(rpm >= MIN_RPM && rpm <= MAX_RPM)) {
    out.println(F("Speed must be from 60 to 400 RPM."));
    return false;
  }
  if (!(torque >= TORQUE_MIN && torque <= TORQUE_MAX)) {
    out.println(F("Torque must be from 10 to 70 kg.cm."));
    return false;
  }
  return true;
}

// Sets the speed for this run so that both motors together stay within the battery's
// limit. "sharing" is how many motors this command starts.
bool shareBattery(Motor &m, float rpm, float torque, int sharing) {
  Motor &other = motors[1 - m.index];
  if (rpm < creepRpm(m)) {
    rpm = creepRpm(m);
    out.print(m.name);
    out.print(F(": this motor cannot run that slowly, so using "));
    out.print(rpm, 0);
    out.println(F(" RPM."));
  }
  float budget = sharing == 2 ? BATTERY_MAX_A / 2 : BATTERY_MAX_A - other.plannedA;
  float fits = speedThatFits(rpm, torque, budget);
  if (fits < MIN_RPM) {
    say(m, F("not enough battery current left while the other motor runs. Use less torque, or wait."));
    return false;
  }
  if (fits < rpm) {
    out.print(m.name);
    out.print(F(": limited to "));
    out.print(fits, 0);
    out.println(F(" RPM, to keep the battery under 25 A."));
  }
  m.topRpm = fits;
  m.plannedA = batteryAmps(torque, fits);
  return true;
}

void commandMove(Motor &m, bool absolute, float deg, float rpm, float torque, int sharing) {
  if (!readyToStart(m, fabsf(deg) / (6.0f * rpm))) return;
  if (!shareBattery(m, rpm, torque, sharing)) return;
  setTorque(m, torque);
  m.moveRpm = rpm;
  m.keepTries = 0;
  m.logCount = 0;
  int64_t goal = degToCounts(deg) + (absolute ? m.zero : m.counts);
  float turn = countsToDeg(goal - m.counts);
  if (fabsf(turn) < 1.0f) {
    m.plannedA = 0;
    say(m, F("already there."));
    return;
  }
  out.print(m.name);
  out.print(F(": turning "));
  out.print(turn, 1);
  out.print(F(" deg, up to "));
  out.print(m.topRpm, 0);
  out.print(F(" RPM and about "));
  out.print(torque, 0);
  out.println(F(" kg.cm."));
  startMove(m, goal);
  if (m.comeBack) {
    out.print(m.name);
    out.print(F(": too short for this ESC, so it goes "));
    out.print(m.minMoveDeg, 0);
    out.println(F(" deg past and comes back."));
  }
}

void commandSpeed(Motor &m, float rpm, float torque, int sharing) {
  int dir = rpm < 0 ? -1 : 1;
  if (m.mode == SPEED) {
    if (dir != m.dir) {
      say(m, F("running the other way. Send x first."));
      return;
    }
  } else if (!readyToStart(m, 0)) {
    return;
  }
  if (!shareBattery(m, fabsf(rpm), torque, sharing)) return;
  setTorque(m, torque);
  letGo(m);
  if (m.mode == SPEED) return;
  m.logCount = 0;
  startLeg(m, dir, SPEED);
}

void commandStop(Motor &m) {
  stopMotor(m);
  if (m.mode != FAULT) return;
  if (m.faultSince || !isStill(m)) {
    say(m, F("still turning. Send x again when it has stopped."));
    return;
  }
  bool lost = !m.sensorOk;
  if (lost && !setupSensor(m)) {
    say(m, F("sensor still not answering, or no magnet."));
    return;
  }
  m.mode = STOPPED;
  say(m, lost ? F("cleared. The angle was lost: line up the shaft and send z.") : F("cleared."));
}

// ---------- ESC setup, "e" ----------

bool cancelled = false;             // stops the setup of the other motor as well

// Keeps sensors and ESC signal going. False if a key was sent, the port was closed or the
// motor faulted.
bool waitMs(Motor &m, unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    tickIfDue();
    if (m.mode != SETUP) return false;
    if (portClosed() || Serial.available()) {
      cancelled = true;
      out.println(F("Cancelled."));
      return false;
    }
  }
  return true;
}

// The shortest turn the ESC can make: stop as soon as the shaft moves.
bool shortTurn(Motor &m, uint16_t base, int64_t &turned) {
  int64_t from = m.counts;
  m.quarters = 0;
  setEsc(m, base + (uint16_t)lroundf(999.0f * 1.2f / batteryV));    // at most about 60 RPM
  unsigned long t0 = millis();
  while (llabs(m.counts - from) < 2048) {
    if (!waitMs(m, 1)) return false;
    if (millis() - t0 > 2000) {
      say(m, F("no turn seen. Battery off, ESC still beeping, motor wire loose, or magnet off-centre?"));
      return false;
    }
  }
  setEsc(m, base);
  t0 = millis();
  do {
    if (!waitMs(m, 1)) return false;
    if (millis() - t0 > 4000) {
      say(m, F("did not stop."));
      return false;
    }
  } while (!isStill(m));
  setEsc(m, ESC_STOP);
  turned = m.counts - from;
  if (llabs(turned) < 4096 || m.quarters != 15) {
    say(m, F("the sensor did not see a full motor turn. Centre the magnet over the chip."));
    return false;
  }
  return waitMs(m, 300);
}

bool setupMotor(Motor &m) {
  setEsc(m, ESC_STOP);
  if (!waitMs(m, 300)) return false;
  sendCommand(m, CMD_TWO_WAY_ON);
  if (!waitMs(m, 25)) return false;
  setEsc(m, ESC_STOP);
  if (!waitMs(m, 50)) return false;
  int64_t before = m.counts;
  setEsc(m, OTHER_WAY);                   // slowest reverse: in two-way mode nothing moves
  bool ok = true;
  for (unsigned long t0 = millis(); ok && millis() - t0 < WAKE_PROOF_MS;) {
    if (!waitMs(m, 1)) return false;
    ok = llabs(m.counts - before) < 400;
  }
  setEsc(m, ESC_STOP);
  if (!ok) {
    say(m, F("the ESC did not accept two-way mode. Is it really running BLHeli_S?"));
    return false;
  }
  if (!waitMs(m, 100)) return false;

  float longest = 0;
  int sign = 0;
  for (int i = 0; i < 4; i++) {
    bool otherWay = i & 1;
    int64_t turned;
    if (!shortTurn(m, otherWay ? OTHER_WAY : ONE_WAY, turned)) return false;
    int now = (turned > 0) == otherWay ? -1 : 1;
    if (sign && now != sign) {
      say(m, F("it did not change direction. Is the ESC really running BLHeli_S?"));
      return false;
    }
    sign = now;
    longest = max(longest, fabsf(countsToDeg(turned)));
  }

  // Save it in the ESC as well. 7 packets make it save once, 14 would make it save twice.
  sendCommand(m, CMD_SAVE);
  if (!waitMs(m, 11)) return false;
  setEsc(m, ESC_STOP);
  if (!waitMs(m, 500)) return false;

  m.escSign = sign;
  m.minMoveDeg = constrain(1.15f * longest + 10.0f, 30.0f, 720.0f);
  m.ready = true;
  out.print(m.name);
  out.print(F(": ready. Shortest direct turn "));
  out.print(m.minMoveDeg, 0);
  out.println(F(" deg; shorter ones go past and come back."));
  return true;
}

void saveSetup() {
  Saved s;
  s.magic = SAVED_MAGIC;
  for (const Motor &m : motors) {
    s.escSign[m.index] = m.escSign;
    s.ready[m.index] = m.ready;
    s.minMoveDeg[m.index] = m.minMoveDeg;
  }
  EEPROM.put(0, s);
}

void loadSetup() {
  Saved s;
  EEPROM.get(0, s);
  if (s.magic != SAVED_MAGIC) return;
  for (Motor &m : motors) {
    bool sane = abs(s.escSign[m.index]) == 1 && s.minMoveDeg[m.index] >= 30 && s.minMoveDeg[m.index] <= 720;
    if (s.ready[m.index] != 1 || !sane) continue;
    m.escSign = s.escSign[m.index];
    m.minMoveDeg = s.minMoveDeg[m.index];
    m.ready = true;
  }
}

bool waitForYes() {
  while (Serial.available()) Serial.read();
  unsigned long t0 = millis();
  while (millis() - t0 < 60000) {
    tickIfDue();
    if (portClosed()) break;
    if (!Serial.available()) continue;
    char c = Serial.read();
    if (c == 'y') {
      delay(20);                          // the rest of the line
      while (Serial.available()) Serial.read();
      return true;
    }
    if (c > ' ') break;
  }
  out.println(F("Cancelled."));
  return false;
}

void commandSetup(uint8_t which) {
  for (Motor &m : motors) {
    if (m.mode != STOPPED && m.mode != FAULT) {
      out.println(F("Send x and wait until both motors have stopped."));
      return;
    }
    letGo(m);
  }
  out.println(F("TAKE THE LOAD OFF. Each motor makes 4 short turns, up to about half a turn each."));
  out.println(F("Battery connected and the ESC finished beeping? Send y. Any key stops it."));
  if (!waitForYes()) return;
  cancelled = false;
  for (Motor &m : motors) {
    if (!(which & (1 << m.index))) continue;
    if (m.mode == FAULT) {
      say(m, F("skipped: in fault. Send x first."));
      continue;
    }
    if (!magnetOk(m)) continue;
    m.ready = false;
    m.dir = 1;
    m.mode = SETUP;
    bool ok = setupMotor(m);
    setEsc(m, ESC_STOP);
    if (m.mode == SETUP) m.mode = STOPPED;
    m.proven = false;
    if (!ok) say(m, F("NOT set up."));
    while (Serial.available()) Serial.read();
    if (cancelled) break;
  }
  saveSetup();
}

// ---------- Typing ----------

void printStatus(Motor &m) {
  static const char *const names[] = {"stopped", "starting", "speed", "moving", "stopping", "FAULT", "setup"};
  out.print(m.name);
  out.print(F(": "));
  out.print(m.keep && m.mode == STOPPED ? "keeping" : names[m.mode]);
  out.print(F("  rpm "));
  out.print(m.rpm, 0);
  out.print(F("  angle "));
  out.print(countsToDeg(m.counts - m.zero), 1);
  out.print(F("  motor turns "));
  out.print((float)(m.counts - m.zero) / 4096.0f, 2);
  out.print(F("  volts "));
  out.print(m.volts, 1);
  out.print(F("  about "));
  out.print(m.amps, 0);
  out.print(F(" A  limit kg.cm "));
  out.print(m.torque, 0);
  if (m.resting) {
    out.print(F("  RESTING "));
    out.print(restNeeded(m, 0), 0);
    out.print(F(" s"));
  } else {
    out.print(F("  hard work "));
    out.print(m.burstUsedS, 0);
    out.print(F(" of "));
    out.print(m.burstLimitS, 0);
    out.print(F(" s"));
  }
  uint8_t st, agc;
  // Also shown in a fault, to help place the magnet. A dead sensor is left alone while a
  // motor runs, because asking it can take too long.
  bool ask = m.sensorOk || !(isRunning(motors[0]) || isRunning(motors[1]));
  if (ask && readRegs(m, REG_STATUS, &st, 1) && readRegs(m, REG_AGC, &agc, 1)) {
    out.print(F("  magnet "));
    out.print(!(st & 0x20) ? F("none") : (st & 0x10) ? F("weak") : (st & 0x08) ? F("strong") : F("ok"));
    out.print(F(" gain "));
    out.print(agc);
  } else {
    out.print(F("  sensor NOT ANSWERING"));
  }
  if (!m.ready) out.print(F("  not set up: type e"));
  out.println();
}

void dumpLog(Motor &m) {
  out.print(F("motor "));
  out.println(m.name);
  out.println(F("angle,throttle,gap_us"));
  for (uint32_t i = 0; i < m.logCount; i++) {
    uint32_t v = logBuf[m.index][i];
    out.print((int)(v & 0xFFF));
    out.print(F(","));
    out.print((int)((v >> 12) & 0x3FF));
    out.print(F(","));
    out.println((int)((v >> 22) * 4));
  }
  out.println(F("end"));
}

// Reads up to 3 numbers separated by spaces or commas. Returns how many, or 0 if there
// is anything else, so that a typing mistake cannot start a motor.
uint8_t parseNumbers(const char *text, float *values) {
  uint8_t n = 0;
  while (true) {
    while (*text == ' ' || (*text == ',' && n > 0)) text++;
    if (*text == 0) return n;
    if (n == 3) return 0;
    char *end;
    values[n] = strtof(text, &end);
    if (end == text || (*end != 0 && *end != ' ' && *end != ',') || !isfinite(values[n])) return 0;
    n++;
    text = end;
  }
}

// Fills in the speed and torque that were left out. False if they are not allowed.
bool runSettings(const Request &r, float &rpm, float &torque) {
  rpm = r.cmd == 's' ? fabsf(r.values[0]) : r.motor->moveRpm;
  torque = r.motor->torque;
  if (r.cmd == 's') {
    if (r.count == 2) torque = r.values[1];
  } else {
    if (r.count == 3) torque = r.values[2];
    if (r.count == 2 && r.values[1] <= TORQUE_MAX && r.values[1] >= TORQUE_MIN) torque = r.values[1];
    else if (r.count > 1) rpm = r.values[1];
    if (fabsf(r.values[0]) > MAX_MOVE_DEG || (r.cmd == 0 && r.values[0] == 0)) {
      out.println(F("Angle must be from -3600 to 3600, and not 0."));
      return false;
    }
  }
  return settingsOk(rpm, torque);
}

bool requestOk(const Request &r) {
  uint8_t most;
  switch (r.cmd) {
    case 0: case 'g': most = 3; break;
    case 's': most = 2; break;
    case 'r': case 'q': case 'l': most = 1; break;
    case 'x': case 'z': case 'p': case 'd': most = 0; break;
    default: return false;
  }
  return most == 0 ? r.count == 0 : r.count >= 1 && r.count <= most;
}

void runRequest(const Request &r, int sharing) {
  Motor &m = *r.motor;
  float value = r.values[0];
  bool idle = m.mode == STOPPED || m.mode == FAULT;
  float rpm, torque;
  switch (r.cmd) {
    case 0:
    case 'g':
      if (runSettings(r, rpm, torque)) commandMove(m, r.cmd == 'g', value, rpm, torque, sharing);
      break;
    case 's':
      if (runSettings(r, rpm, torque)) commandSpeed(m, value, torque, sharing);
      break;
    case 'x': commandStop(m); break;
    case 'p': printStatus(m); break;
    case 'd':
      if (isRunning(motors[0]) || isRunning(motors[1])) say(m, F("wait until both motors have stopped."));
      else dumpLog(m);
      break;
    case 'z':
      m.zero = m.counts;
      say(m, F("zero set."));
      break;
    default:                              // r, q, l
      if (!idle) {
        say(m, F("still moving. Wait, or send x."));
        break;
      }
      if (r.cmd == 'l') {
        if (!(value >= BURST_MIN_S && value <= BURST_MAX_S)) {
          out.println(F("Burst limit must be from 5 to 60 seconds."));
          break;
        }
        m.burstUsedS *= value / m.burstLimitS;
        m.burstLimitS = value;
      } else {
        if (!settingsOk(r.cmd == 'r' ? value : m.moveRpm, r.cmd == 'q' ? value : m.torque)) break;
        if (r.cmd == 'r') m.moveRpm = value;
        else setTorque(m, value);
      }
      out.print(m.name);
      out.print(F(": angle moves up to "));
      out.print(m.moveRpm, 0);
      out.print(F(" RPM, about "));
      out.print(m.torque, 0);
      out.print(F(" kg.cm, burst "));
      out.print(m.burstLimitS, 0);
      out.println(F(" s."));
  }
}

// Reads "90 300", "s 250", ... into a request. False if it makes no sense.
bool parseRequest(char *text, Motor *motor, Request &r) {
  while (*text == ' ') text++;
  char c = *text;
  bool isNumber = (c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.';
  r.motor = motor;
  r.cmd = isNumber ? 0 : c;
  char *rest = isNumber || c == 0 ? text : text + 1;
  r.values[0] = r.values[1] = r.values[2] = 0;
  r.count = parseNumbers(rest, r.values);
  while (*rest == ' ') rest++;
  if (*rest != 0 && r.count == 0) return false;       // something unreadable after the command
  return (isNumber || c != 0) && requestOk(r);
}

void handleLine() {
  char first = line[0];
  if (first == 'v') {
    float v[3];
    if (parseNumbers(line + 1, v) != 1 || !(v[0] >= 19.0f && v[0] <= 25.5f)) {
      out.println(F("Battery voltage must be from 19 to 25.5, such as v 24.6. Under 19 V, charge it."));
    } else if (isRunning(motors[0]) || isRunning(motors[1])) {
      out.println(F("Wait until both motors have stopped."));
    } else {
      batteryV = v[0];
      out.print(F("Battery "));
      out.print(batteryV, 1);
      out.println(F(" V."));
    }
    return;
  }
  if (!strcmp(line, "e")) { commandSetup(3); return; }
  if (!strcmp(line, "a e")) { commandSetup(1); return; }
  if (!strcmp(line, "b e")) { commandSetup(2); return; }

  Request requests[2];
  int n = 0;
  bool ok = true;
  if (first == 'a' || first == 'b') {     // a ... b ...
    char *second = strpbrk(line + 1, "ab");
    char secondName = second ? *second : 0;
    if (second) *second = 0;
    ok = parseRequest(line + 1, &motors[first - 'a'], requests[n++]);
    if (second) {
      ok = parseRequest(second + 1, &motors[secondName - 'a'], requests[n++]) && ok && secondName != first;
    }
  } else {
    for (Motor &m : motors) ok = parseRequest(line, &m, requests[n++]) && ok;
  }
  if (!ok) {
    out.println(HELP_TEXT);
    return;
  }
  int starting = 0;                       // motors that would share the battery
  for (int i = 0; i < n; i++) {
    const Request &r = requests[i];
    bool starts = r.cmd == 0 || r.cmd == 'g' || r.cmd == 's';
    if (starts && r.motor->ready && r.motor->mode != FAULT) starting++;
  }
  for (int i = 0; i < n; i++) runRequest(requests[i], starting);
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
    if (c == '\n' || c == '\r') {
      while (lineLen && line[lineLen - 1] == ' ') lineLen--;
      line[lineLen] = 0;
      if (lineLen) handleLine();
      lineLen = 0;
    } else if (c == ' ' && lineLen == 0) {
      continue;
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = c;
    } else {
      line[0] = '?';                      // too long to be a command: make it unreadable
    }
  }
}

void setup() {
  pinMode(ESC_PIN_A, OUTPUT);
  pinMode(ESC_PIN_B, OUTPUT);
  digitalWriteFast(ESC_PIN_A, LOW);
  digitalWriteFast(ESC_PIN_B, LOW);
  bitCycles = F_CPU_ACTUAL / DSHOT_BITS_PER_S;
  zeroCycles = bitCycles * 3 / 8;
  oneCycles = bitCycles * 3 / 4;
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);
  Wire1.begin();
  Wire1.setClock(400000);
  lastTickMs = millis();
  escTimer.priority(64);
  escTimer.begin(sendPackets, 1000);      // the stop signal, which the ESC needs to arm
  loadSetup();
  delay(2000);                            // time to open the Serial Monitor
  for (Motor &m : motors) {
    if (!setupSensor(m)) fault(m, F("sensor not found, or no magnet."));
  }
  out.println(HELP_TEXT);
  for (Motor &m : motors) printStatus(m);
}

void loop() {
  tickIfDue();
  if (portClosed()) {
    for (Motor &m : motors) stopMotor(m);
  }
  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    for (Motor &m : motors) {
      if (m.mode == SPEED || m.mode == MOVING) printStatus(m);
    }
  }
  readSerial();
}
