// =============================================================================
//  MazeRobot_Phase1.ino - ECNG 4504 maze robot, PHASE 1
//
//  EXPLORE the whole unknown maze -> build a graph map -> confirm exploration is
//  complete -> compute the SHORTEST path start->finish -> drive back to the start ->
//  DRIVE the shortest path to the finish.   (BLE / PC app not included yet.)
//
//  Hardware : Arduino Mega 2560, L298N, 4 DC motors (skid steer), 5-ch digital IR bar,
//             NO wheel encoders. Pins and orientation flags are unchanged from Phase 0.
//  Track    : 3 cm black line on white, 90-degree turns only, 10 cm radius circles.
//
//  ---------------------------------------------------------------------------
//  TWO-LEVEL FINITE STATE MACHINE
//
//  Mission FSM (what the robot is trying to achieve)        variable: mission_
//    NONE --start circle held 2 s / 't'--> EXPLORING
//    EXPLORING    --node has no unexplored exit--------> BACKTRACKING
//    BACKTRACKING --reached a node with an unexplored exit--> EXPLORING
//    EXPLORING/BACKTRACKING --no unexplored exit anywhere--> (shortest path computed)
//                 --> RETURNING (or straight to WAIT if already on the start circle)
//    RETURNING    --arrived on start circle--> (motion WAIT_SOLVE, 3 s) --> SOLVING
//    SOLVING      --arrived on finish circle--> DONE
//    any active mission --navigation / map error--> FAULT (robot stopped, map kept)
//
//  Motion FSM (what the wheels are doing, ticked at 250 Hz)  variable: motion_
//    IDLE / STOPPED --auto-start--> LEAVE_START --> FOLLOW_LINE
//    FOLLOW_LINE   --branch pattern / line ended--> APPROACH_NODE
//    FOLLOW_LINE   --line only on an outer sensor--> TURNING(edge)  (recentre or corner)
//    APPROACH_NODE --solid black disc--> [node event]
//    APPROACH_NODE --crossed the junction--> [node event]  or  TURNING(dead end)
//    [node event] = identify node, update map, choose exit  (one control tick), then
//                   FOLLOW_LINE (straight) | TURNING(node / circle U-turn) | WAIT_SOLVE | STOPPED
//    TURNING       --middle sensors counted the right line--> FOLLOW_LINE / [node event]
//    every moving state has a timeout or distance limit --> FAULT
//
//  PC map viewer: maze_viewer.py draws the map live from the '@' telemetry lines
//  (see sendTelemetry / MazeMap::emit*). Turn it off with APP_TELEMETRY = false.
//
//  Serial 115200 (USB, and the HC-05 Bluetooth module on Serial1 - both work at the same time):
//    t train (new map)   r resume training on existing map   g go: solve now
//    x stop   s sensor monitor   m motor test   p print map   o print route
//    w save map to EEPROM   l load map from EEPROM   c clear map   h help
// =============================================================================
#include <Arduino.h>
#include <EEPROM.h>
#include <stdarg.h>

// ============================== 1. CONFIGURATION ==============================
// ---- Pins (unchanged from Phase 0)
const uint8_t SENSOR_PINS[5]   = {36, 37, 38, 39, 40};                // OUT1..OUT5 (moved from 30..34)
const uint8_t MOTOR_PINS[2][3] = {{5, 22, 23}, {6, 24, 25}};          // L298N {EN, IN_a, IN_b}: A = left, B = right
const uint8_t PIN_LED = LED_BUILTIN;

// ---- Orientation (unchanged from Phase 0; verify with 's' and 'm')
const uint8_t SENSOR_BLACK_LEVEL    = LOW;     // sensor output over black
const bool    SENSOR_ORDER_REVERSED = false;   // true if OUT1 is on the robot's RIGHT
const bool    SWAP_MOTOR_SIDES      = false;   // true if channel A drives the RIGHT side
const bool    LEFT_MOTOR_REVERSED   = false, RIGHT_MOTOR_REVERSED = false;
// If a PLAIN straight line ever shows "L-branch"/"R-branch" in the sensor monitor while you
// slide the robot sideways across it, your sensors are too close together: set this true
// (a branch then needs 4 black sensors in a row instead of 3).
const bool    STRICT_BRANCH         = false;

// ---- Speeds (PWM 0..255, before the deadband mapping in Motors::write)
const int16_t SPEED_BASE = 12, SPEED_MAX = 12;              // cruise / wheel clamp while training (was 35; 21 = -40 %)
const int16_t SPEED_BASE_SOLVE = 12, SPEED_MAX_SOLVE = 12;  // solving run: raise only after everything works (was 35)
const int16_t SPEED_MIN_FOLLOW = -40;                       // inner wheel may reverse a little
const int16_t SPEED_CREEP = 12, SPEED_TURN = 60;            // creep = speed over a junction / circle. It was 24, which is
                                                            // FASTER than the cruise 12 (PWM 74 vs 64): the sensors flipped
                                                            // too quickly exactly at the junctions. Now the same as cruise.
const int16_t MOTOR_DEADBAND = 55;                          // PWM below which the motors only hum

// ---- PID on the line position (-2 far left .. +2 far right, in sensor pitches)
const float PID_KP = 15.0f, PID_KI = 0.0f, PID_KD = 0.3f;
const float PID_D_ALPHA = 0.3f;                   // derivative low-pass (1 = unfiltered)
const float PID_I_LIMIT = 40.0f;                  // anti-windup clamp (PWM)
const float APPROACH_STEER_GAIN = 10.0f;          // P-only steering while creeping over a junction

// ---- Junction / circle detection: TIME-based (they do not depend on the odometry calibration).
//      Phase 0 values were 110 / 250 ms at SPEED_CREEP 35. The creep is now slower (24), so both are
//      stretched by about the same factor (x1.25-1.3) to cover the same distance on the track.
const uint16_t NODE_ADVANCE_MS   = 160;   // creep after a branch is seen so the axle reaches the junction (140 at creep PWM 74;
                                          // 160 at PWM 64 covers the same distance)
const uint16_t CIRCLE_CONFIRM_MS = 300;   // (almost) solid black this long = start/finish circle
const uint16_t NODE_COOLDOWN_MS  = 400;   // ignore junction patterns this long after leaving a node (was 120 at cruise
                                          // speed 35; at cruise 12 the robot needs ~3x longer to clear the junction it left)
const int16_t CIRCLE_RADIUS_MM  = 100;    // track spec. An edge that starts/ends at a circle is up to this much
                                          // shorter or longer depending on where on the disc the robot stood

// ---- Timing (ms unless stated)
const uint32_t CONTROL_PERIOD_US   = 4000;   // 250 Hz control loop
const uint8_t  NODE_CONFIRM_TICKS  = 3;      // a branch / edge pattern must be seen this many ticks in a row
const uint8_t  BRANCH_SEEN_TICKS   = 4;      // while creeping, a side counts as an exit after this many ticks
                                             // (a real 3 cm branch is visible for ~60 ticks; noise for 1)
const uint16_t PAIR_WAIT_MS       = 250;    // an outer-sensor pair this long after the advance = a line beside us, not a junction arm
const uint8_t  STRAIGHT_TICKS      = 3;      // after the crossing line is cleared: line under the middle sensors this many
                                             // ticks in a row = there IS a straight-ahead exit
const uint8_t  NO_STRAIGHT_TICKS   = 8;      // ... middle sensors white this many ticks in a row (32 ms) = there is NOT
const uint16_t LINE_LOST_CONFIRM_MS = 100;   // all white this long while centred = the line has ended / is lost
                                             // (was 40: a wobbling robot loses the line for a moment all the time. While
                                             // waiting it keeps steering toward the side the line was last seen on)
const float    TURN_IGNORE_Q       = 0.25f;  // a line met in the first 0.25 quarter of a spin is the one we started
                                             // on, never a new exit (exits are 90 deg apart)
const float    LINE_LEAD_Q         = 0.3f;   // the 3 middle sensors reach a line ~0.3 quarter BEFORE the robot
                                             // is aligned with it (line width + sensor spread at the bar radius)
const int16_t  SPEED_ALIGN         = 36;     // slow extra spin that centres the bar on the new line after a turn
const uint16_t ALIGN_MAX_MS        = 350;    // ... gives up after this long (a turn is never held up for ever)
const float    ALIGN_TOL           = 0.5f;   // ... line counts as centred when its position is within +-this (sensor pitches)
const uint16_t TURN_BRAKE_MS       = 40;     // active-brake pulse before / after each spin
const uint16_t TURN_90_MS          = 1000;   // quarter turn at SPEED_TURN: calibrate with 'm' (auto-refined in use)
const int8_t   TURN_BACK_DIR       = +1;     // preferred spin side for U-turns: +1 right, -1 left
const uint16_t LEAVE_START_TIMEOUT_MS  = 4000;
const uint16_t SOLVE_START_DELAY_MS    = 3000;   // pause on the start circle before the solving run
const bool     STOP_AT_FINISH          = false;  // false = never stop on its own: finish -> back to the start -> solve again ->
                                                 //         ... until you press 'x'.  true = stop (DONE) at the finish.
const bool     AUTO_START_ON_CIRCLE    = false;  // false = the robot NEVER starts by itself, it moves only on a command
                                                 //         ('t' train, 'r' resume, 'g' solve).  true = start when placed on
                                                 //         the start circle and left there START_HOLD_MS
const bool     AUTO_SOLVE_AFTER_TRAINING = false; // false = when the map is complete it drives back to the start circle
                                                  //         and WAITS there for 'g'.  true = it solves by itself after
                                                  //         SOLVE_START_DELAY_MS
const uint16_t START_HOLD_MS           = 2000;   // (auto-start only) how long it must sit on the start circle

// ---- Mapping / planning
const bool     EXPLORE_LEFT_HAND    = true;    // TIE-BREAK ONLY between several unexplored exits
// Speed at PWM 255 AFTER the deadband mapping (Motors::effective). No encoders: distance = this x time.
// 1430 comes from a full real training run on the 1.5 x 2 m sheet: at 1120 every edge after the first came out
// 20-30 % short against the PDF (cruise 12 = PWM 64 = about 360 mm/s). It depends on the battery: refine it with 'm' (step 3) - see runMotorTest().
const float    ODOM_MM_PER_S_AT_255 = 1430.0f;
const int16_t  MATCH_PERP_TOL_MM    = 120;     // loop closure: sideways tolerance
const int16_t  MATCH_ALONG_TOL_MM   = 120;     // loop closure: along-the-edge tolerance ...
const uint8_t  MATCH_ALONG_TOL_PCT  = 25;      // ... plus this % of the measured edge length
const int16_t  CIRCLE_MERGE_MM      = 300;     // a circle within this distance of a known circle is the same circle
const uint16_t MAX_EDGE_MM          = 3000;    // longer than any edge on a 1.5 x 2 m sheet = something is wrong
const uint16_t NODE_COST_MM         = 100;     // route cost added per node (creeping / turning costs time)
const bool     SHORTEST_BY_DISTANCE = true;    // false = fewest edges (pure BFS hop count)
const bool     LOAD_MAP_AT_BOOT     = false;   // true = reload the last complete map from EEPROM at power-up
const uint8_t  MAX_NODES            = 64;

const uint32_t SERIAL_BAUD = 115200;
const bool     APP_TELEMETRY       = true;   // send '@' lines for maze_viewer.py (pose, nodes, edges, route)
const uint16_t TELEMETRY_PERIOD_MS = 100;    // pose + sensor update rate for the viewer (10 Hz)

// ---- Bluetooth: an HC-05 (Bluetooth Classic serial) on the Mega's Serial1
//      HC-05 TXD -> pin 19 (RX1)     HC-05 RXD <- pin 18 (TX1) THROUGH a 5 V -> 3.3 V divider
// Everything the robot prints goes to BOTH the USB cable and the HC-05, and commands are
// accepted from either one, so the PC viewer works over USB or over Bluetooth.
const bool     USE_BLUETOOTH = true;     // false = USB only (Serial1 is never touched)
const uint32_t BT_BAUD       = 115200;   // must match the HC-05 (AT+UART=115200,0,0, see HC05_AT_Setup.ino)

// ============================ 2. TYPES (before any function) ===================
// The Arduino IDE inserts auto-generated prototypes above the first function, so
// every type used in a signature must already be defined here.
enum Dir : uint8_t { NORTH = 0, EAST = 1, SOUTH = 2, WEST = 3 };        // absolute, start = NORTH
enum class Move : char { LEFT = 'L', STRAIGHT = 'S', RIGHT = 'R', BACK = 'B' };   // relative

// Bit i set = sensor i over black. Index 0 = robot's far LEFT, 4 = far RIGHT.
struct LineReading {
  uint8_t bits;
  bool black(uint8_t i) const { return bits & (1u << i); }
  bool allBlack() const       { return bits == 0x1F; }
  bool centreOnLine() const   { return bits & 0x0E; }                  // any of sensors 1..3
  bool leftBranch() const     { return STRICT_BRANCH ? (bits & 0x0F) == 0x0F : (bits & 0x07) == 0x07; }
  bool rightBranch() const    { return STRICT_BRANCH ? (bits & 0x1E) == 0x1E : (bits & 0x1C) == 0x1C; }
  bool anyBranch() const      { return leftBranch() || rightBranch(); }  // includes all-black
  bool plainLine() const      { return centreOnLine() && !anyBranch(); }
  bool leftOnly() const       { return (bits & 0x1D) == 0x01; }       // 10000 / 11000
  bool rightOnly() const      { return (bits & 0x17) == 0x10; }       // 00001 / 00011
  uint8_t count() const       { uint8_t n = 0; for (uint8_t i = 0; i < 5; ++i) n += black(i); return n; }

  bool position(float& pos) const {              // mean index of the black sensors, -2..+2
    if (bits == 0) return false;
    int8_t sum = 0, n = 0;
    for (uint8_t i = 0; i < 5; ++i) if (black(i)) { sum += int8_t(i) - 2; ++n; }
    pos = float(sum) / n;
    return true;
  }
};

// What the robot saw when it reached a node, RELATIVE to the heading it arrived with.
struct Observation {
  bool left, straight, right;  // branches seen (the line it came on is always an exit)
  bool circle;                 // solid black disc (start / finish)
  bool preTurned;              // the robot already rotated onto an exit while detecting the node
  Move preMove;                // ...which one (relative to the arrival heading)
};

// One node of the maze graph. Exits are compass directions (bit d = Dir d).
// nbr[d] = neighbour node through exit d, or NO_NODE if that exit is not explored yet.
struct MapNode {
  int16_t  x, y;       // dead-reckoned position (mm) - used only as a loop-closure hint
  uint8_t  exits;      // exits that physically exist
  uint8_t  nbr[4];     // graph edges
  uint16_t len[4];     // estimated edge length (mm) per exit
  uint8_t  visits;
  uint8_t  flags;      // NF_* below
};
const uint8_t NF_CIRCLE = 1, NF_START = 2, NF_FINISH = 4, NF_DEAD_END = 8;
const uint8_t NO_NODE = 0xFF;
const int8_t  DIR_DX[4] = {0, 1, 0, -1}, DIR_DY[4] = {1, 0, -1, 0};   // NORTH = +y

// ---- Link: the robot's one text channel = USB serial + (optionally) the HC-05 on Serial1.
// Writes are copied to both; reads come from whichever has a byte. Use io.print / io.println
// everywhere instead of Serial.print / Serial.println.
// LINK BEGIN
class Link : public Stream {
public:
  using Print::write;                            // keep the write(const char*) overloads visible
  void begin(uint32_t usbBaud) {
    Serial.begin(usbBaud);
    if (USE_BLUETOOTH) Serial1.begin(BT_BAUD);
  }
  int available() override { return Serial.available() + (USE_BLUETOOTH ? Serial1.available() : 0); }
  int read() override {
    if (Serial.available()) return Serial.read();
    if (USE_BLUETOOTH && Serial1.available()) return Serial1.read();
    return -1;
  }
  int peek() override {
    if (Serial.available()) return Serial.peek();
    if (USE_BLUETOOTH && Serial1.available()) return Serial1.peek();
    return -1;
  }
  size_t write(uint8_t b) override {
    Serial.write(b);
    if (USE_BLUETOOTH) Serial1.write(b);
    return 1;
  }
  size_t write(const uint8_t* buf, size_t n) override {
    Serial.write(buf, n);
    if (USE_BLUETOOTH) Serial1.write(buf, n);
    return n;
  }
  void flush() override {
    Serial.flush();
    if (USE_BLUETOOTH) Serial1.flush();
  }
};
// LINK END
Link io;

// ============================ 3. SMALL HELPERS ================================
inline Dir turned(Dir h, Move m) {               // clockwise quarter turns: S 0, R 1, B 2, L 3
  return Dir((h + (m == Move::RIGHT ? 1 : m == Move::BACK ? 2 : m == Move::LEFT ? 3 : 0)) & 3);
}
inline Dir opposite(Dir d)              { return Dir((d + 2) & 3); }
inline Dir rotated(Dir d, int8_t q)     { return Dir((int8_t(d) + q + 8) & 3); }   // q quarters, + = clockwise
inline uint8_t dirMask(Dir d)           { return uint8_t(1u << d); }
inline char dirChar(Dir d)              { return "NESW"[d & 3]; }
inline Move relMove(Dir heading, Dir target) {   // which relative move points the robot at target
  const uint8_t q = (target - heading) & 3;
  return q == 0 ? Move::STRAIGHT : q == 1 ? Move::RIGHT : q == 2 ? Move::BACK : Move::LEFT;
}
inline uint8_t bitCount4(uint8_t m) { return (m & 1) + ((m >> 1) & 1) + ((m >> 2) & 1) + ((m >> 3) & 1); }
inline int32_t iabs32(int32_t v)     { return v < 0 ? -v : v; }
inline void maskToStr(uint8_t m, char* s) {      // e.g. 0b0101 -> "N.S."
  for (uint8_t d = 0; d < 4; ++d) s[d] = (m & (1u << d)) ? "NESW"[d] : '.';
  s[4] = '\0';
}

// printf-style println (USB + Bluetooth) with the format string kept in FLASH (saves SRAM on AVR).
#define LOG(fmt, ...) logP(PSTR(fmt), ##__VA_ARGS__)
void logP(const char* fmt, ...) {
  char b[128];
  va_list a;
  va_start(a, fmt);
  vsnprintf_P(b, sizeof b, fmt, a);
  va_end(a);
  io.println(b);
}

// =============================== 4. LINE SENSOR ===============================
LineReading readLine() {
  LineReading r = {0};
  for (uint8_t i = 0; i < 5; ++i)
    if (digitalRead(SENSOR_PINS[i]) == SENSOR_BLACK_LEVEL)
      r.bits |= uint8_t(1u << (SENSOR_ORDER_REVERSED ? 4 - i : i));
  return r;
}

// ================================= 5. MOTORS ==================================
class Motors {
public:
  void begin() {
    for (uint8_t i = 0; i < 5; ++i) pinMode(SENSOR_PINS[i], INPUT);
    for (uint8_t c = 0; c < 2; ++c) for (uint8_t p = 0; p < 3; ++p) pinMode(MOTOR_PINS[c][p], OUTPUT);
    drive(0, 0);
  }
  void drive(int16_t l, int16_t r) {             // signed PWM per side
    left_  = constrain(l, -255, 255);
    right_ = constrain(r, -255, 255);
    write(SWAP_MOTOR_SIDES ? 1 : 0, LEFT_MOTOR_REVERSED ? -left_ : left_);
    write(SWAP_MOTOR_SIDES ? 0 : 1, RIGHT_MOTOR_REVERSED ? -right_ : right_);
  }
  void brake() {                                 // L298N fast stop: both inputs HIGH
    left_ = right_ = 0;
    for (uint8_t c = 0; c < 2; ++c) {
      digitalWrite(MOTOR_PINS[c][1], HIGH);
      digitalWrite(MOTOR_PINS[c][2], HIGH);
      analogWrite(MOTOR_PINS[c][0], 255);
    }
  }
  void coast() { drive(0, 0); }
  int16_t left() const  { return left_; }        // last commands (used for odometry)
  int16_t right() const { return right_; }

  // What the L298N REALLY receives for a command s: 1..255 is mapped onto MOTOR_DEADBAND..255
  // (small PWM only makes the motors hum). Command 12 is really PWM ~64, not 12 - the speed of
  // the robot follows THIS number, so the odometry must use it too.
  static int16_t effective(int16_t s) {
    if (s == 0) return 0;
    const int16_t mag = s > 0 ? s : -s;
    const int16_t pwm = MOTOR_DEADBAND + int32_t(mag) * (255 - MOTOR_DEADBAND) / 255;
    return s > 0 ? pwm : -pwm;
  }

private:
  static void write(uint8_t ch, int16_t s) {
    const int16_t e = effective(s);
    digitalWrite(MOTOR_PINS[ch][1], s > 0);
    digitalWrite(MOTOR_PINS[ch][2], s < 0);
    analogWrite(MOTOR_PINS[ch][0], e < 0 ? -e : e);
  }
  int16_t left_ = 0, right_ = 0;
};

// ==================================== 6. PID ===================================
class PidController {
public:
  void reset() { integral_ = dFilt_ = 0; hasPrev_ = false; }
  float update(float error, float dt) {
    if (!hasPrev_) { prev_ = error; hasPrev_ = true; }   // no derivative kick on the first sample
    integral_ = constrain(integral_ + PID_KI * error * dt, -PID_I_LIMIT, PID_I_LIMIT);
    dFilt_ += PID_D_ALPHA * ((error - prev_) / dt - dFilt_);
    prev_ = error;
    return PID_KP * error + integral_ + PID_KD * dFilt_;
  }
private:
  float integral_ = 0, dFilt_ = 0, prev_ = 0;
  bool hasPrev_ = false;
};

// ================================= 7. MAZE MAP =================================
// Topological graph: nodes = junctions, corners, dead ends and the two circles; an
// edge = one straight piece of line between two nodes (corners are nodes, so every
// edge is straight and has ONE compass direction). Heading is exact (90-degree turns
// are counted), distance is only an estimate (no encoders).
class MazeMap {
public:
  void reset() {
    count_ = 0;
    finish_ = NO_NODE;
    complete_ = false;
    addNode(0, 0, dirMask(NORTH), NF_CIRCLE | NF_START);   // node 0 = START circle, robot faces NORTH
    nodes_[0].visits = 1;
    setPose(0, 0, NORTH);
    emitAll();
  }

  // ---- telemetry for the PC viewer: one line per fact, starting with '@' ----
  //   @C                          map cleared
  //   @N,id,x,y,exits,flags,visits node (exits = bit mask N=1 E=2 S=4 W=8, flags = NF_*)
  //   @E,a,dir,b,len              edge: exit dir (0..3 = N,E,S,W) of node a leads to node b
  void emitNode(uint8_t id) const {
    if (!APP_TELEMETRY || id >= count_) return;
    const MapNode& n = nodes_[id];
    LOG("@N,%u,%d,%d,%u,%u,%u", id, n.x, n.y, n.exits, n.flags, n.visits);
  }
  void emitEdge(uint8_t a, uint8_t d) const {
    if (!APP_TELEMETRY || a >= count_ || nodes_[a].nbr[d] == NO_NODE) return;
    LOG("@E,%u,%u,%u,%u", a, d, nodes_[a].nbr[d], nodes_[a].len[d]);
  }
  void emitAll() const {
    if (!APP_TELEMETRY) return;
    io.println(F("@C"));
    for (uint8_t i = 0; i < count_; ++i) emitNode(i);
    for (uint8_t i = 0; i < count_; ++i)
      for (uint8_t d = 0; d < 4; ++d) if (nodes_[i].nbr[d] != NO_NODE && nodes_[i].nbr[d] > i) emitEdge(i, d);
  }

  // ---- robot pose (dead reckoning) ----
  void setPose(float x, float y, Dir h) { x_ = x; y_ = y; heading_ = h; }
  void snapTo(uint8_t id)               { x_ = nodes_[id].x; y_ = nodes_[id].y; }
  void addDistance(float mm)            { x_ += DIR_DX[heading_] * mm; y_ += DIR_DY[heading_] * mm; }
  Dir  heading() const                  { return heading_; }
  void setHeading(Dir h)                { heading_ = h; }
  int16_t xi() const { return int16_t(x_ + (x_ >= 0 ? 0.5f : -0.5f)); }
  int16_t yi() const { return int16_t(y_ + (y_ >= 0 ? 0.5f : -0.5f)); }

  // ---- access ----
  uint8_t count() const                 { return count_; }
  const MapNode& node(uint8_t id) const { return nodes_[id]; }
  MapNode& nodeRef(uint8_t id)          { return nodes_[id]; }
  uint8_t finish() const                { return finish_; }
  void setFinish(uint8_t id)            { finish_ = id; nodes_[id].flags |= NF_FINISH; }
  bool complete() const                 { return complete_; }
  void setComplete(bool c)              { complete_ = c; }
  bool isCircle(uint8_t id) const       { return nodes_[id].flags & NF_CIRCLE; }

  uint8_t unexplored(uint8_t id) const {         // exits that exist but have not been driven yet
    uint8_t m = 0;
    for (uint8_t d = 0; d < 4; ++d)
      if ((nodes_[id].exits & (1u << d)) && nodes_[id].nbr[d] == NO_NODE) m |= uint8_t(1u << d);
    return m;
  }
  uint8_t unexploredTotal() const {
    uint8_t n = 0;
    for (uint8_t i = 0; i < count_; ++i) n += bitCount4(unexplored(i));
    return n;
  }
  uint8_t edgeCount() const {
    uint8_t n = 0;
    for (uint8_t i = 0; i < count_; ++i)
      for (uint8_t d = 0; d < 4; ++d) if (nodes_[i].nbr[d] != NO_NODE) ++n;
    return n / 2;
  }

  // ---- building ----
  uint8_t addNode(int16_t x, int16_t y, uint8_t exits, uint8_t flags) {   // NO_NODE if full
    if (count_ >= MAX_NODES) return NO_NODE;
    MapNode& n = nodes_[count_];
    n.x = x; n.y = y; n.exits = exits; n.visits = 0; n.flags = flags;
    for (uint8_t d = 0; d < 4; ++d) { n.nbr[d] = NO_NODE; n.len[d] = 0; }
    return count_++;
  }

  // Connect exit d of node a with exit opposite(d) of node b. Refuses (returns false)
  // instead of overwriting an existing, different connection.
  bool link(uint8_t a, Dir d, uint8_t b, uint16_t len) {
    const Dir bd = opposite(d);
    if (a == b) return false;
    if (nodes_[a].nbr[d]  != NO_NODE && nodes_[a].nbr[d]  != b) return false;
    if (nodes_[b].nbr[bd] != NO_NODE && nodes_[b].nbr[bd] != a) return false;
    nodes_[a].exits |= dirMask(d);  nodes_[a].nbr[d]  = b; nodes_[a].len[d]  = len;
    nodes_[b].exits |= dirMask(bd); nodes_[b].nbr[bd] = a; nodes_[b].len[bd] = len;
    return true;
  }

  void refineLength(uint8_t a, Dir d, uint16_t len) {   // running average over traversals
    const uint8_t b = nodes_[a].nbr[d];
    if (b == NO_NODE || len == 0) return;
    const uint16_t avg = uint16_t((uint32_t(nodes_[a].len[d]) * 3 + len) / 4);
    nodes_[a].len[d] = avg;
    nodes_[b].len[opposite(d)] = avg;
  }

  // Loop closure. The robot left node `from` through exit d on an UNEXPLORED edge and now
  // stands at (px,py) seeing exits `seen`. Is this a node we already know?
  // A known node B is accepted only if ALL of these hold:
  //   * same kind (circle / not circle)
  //   * B's exit facing us (opposite(d)) is still unconnected - otherwise this edge would
  //     already be in the map
  //   * B's exits equal what we see now (or differ in one exit, with half the tolerance)
  //   * B lies ahead of `from` along d, within MATCH_PERP_TOL_MM sideways (edges are
  //     straight, so sideways error is only accumulated drift) and within the along-edge
  //     tolerance of where odometry says we are.
  // Best-scoring candidate wins. Returns NO_NODE = a new node.
  uint8_t matchNewEdge(uint8_t from, Dir d, uint8_t seen, bool circle,
                       int16_t px, int16_t py, uint16_t len) const {
    const Dir back = opposite(d);
    uint8_t best = NO_NODE;
    int32_t bestScore = 0x7FFFFFFFL;
    for (uint8_t i = 0; i < count_; ++i) {
      if (i == from) continue;
      const MapNode& n = nodes_[i];
      if (bool(n.flags & NF_CIRCLE) != circle) continue;
      if (n.nbr[back] != NO_NODE) continue;
      const int32_t dx = int32_t(n.x) - px, dy = int32_t(n.y) - py;
      if (circle) {                              // circles: no exits visible, use distance only
        const int32_t d2 = dx * dx + dy * dy;
        if (d2 <= int32_t(CIRCLE_MERGE_MM) * CIRCLE_MERGE_MM && d2 < bestScore) { bestScore = d2; best = i; }
        continue;
      }
      const int32_t ahead = (int32_t(n.x) - nodes_[from].x) * DIR_DX[d] + (int32_t(n.y) - nodes_[from].y) * DIR_DY[d];
      if (ahead <= 0) continue;
      const uint8_t diff = bitCount4(n.exits ^ seen);
      if (diff > 1) continue;
      const int32_t along = iabs32(dx * DIR_DX[d] + dy * DIR_DY[d]);
      const int32_t perp  = iabs32(dx * DIR_DY[d] - dy * DIR_DX[d]);
      int32_t tolA = MATCH_ALONG_TOL_MM + int32_t(len) * MATCH_ALONG_TOL_PCT / 100;
      int32_t tolP = MATCH_PERP_TOL_MM;
      if (diff) { tolA /= 2; tolP /= 2; }
      if (along > tolA || perp > tolP) continue;
      const int32_t score = along * 1000 / tolA + perp * 1000 / tolP + (diff ? 1000 : 0);
      if (score < bestScore) { bestScore = score; best = i; }
    }
    return best;
  }

  uint8_t nearestNode(int16_t x, int16_t y, uint8_t except, int32_t& dist) const {
    uint8_t best = NO_NODE;
    int32_t bd2 = 0x7FFFFFFFL;
    for (uint8_t i = 0; i < count_; ++i) {
      if (i == except) continue;
      const int32_t dx = int32_t(nodes_[i].x) - x, dy = int32_t(nodes_[i].y) - y;
      if (dx * dx + dy * dy < bd2) { bd2 = dx * dx + dy * dy; best = i; }
    }
    dist = best == NO_NODE ? 0 : int32_t(sqrt(float(bd2)));
    return best;
  }

  // ---- planning: Dijkstra over the known edges (64 nodes -> O(n^2) is trivial) ----
  // goal = node id, or NO_NODE = "nearest node that still has an unexplored exit".
  // departMask limits which exits may be used to leave src (e.g. a circle can only be
  // left the way the robot came in). Circles are never passed THROUGH (no exits are
  // visible on a black disc), only used as a start or a goal.
  // Output: path[0]=src .. path[n-1]=target, pdir[i] = exit taken from path[i].
  uint8_t plan(uint8_t src, uint8_t departMask, uint8_t goal, bool byDistance,
               uint8_t* path, uint8_t* pdir, uint8_t& n, uint32_t* costOut) const {
    static uint32_t dist[MAX_NODES];
    static uint8_t  prev[MAX_NODES], prevDir[MAX_NODES];
    static bool     done[MAX_NODES];
    for (uint8_t i = 0; i < count_; ++i) { dist[i] = 0xFFFFFFFFUL; prev[i] = NO_NODE; done[i] = false; }
    dist[src] = 0;
    uint8_t found = NO_NODE;
    for (;;) {
      uint8_t u = NO_NODE;
      uint32_t best = 0xFFFFFFFFUL;
      for (uint8_t i = 0; i < count_; ++i) if (!done[i] && dist[i] < best) { best = dist[i]; u = i; }
      if (u == NO_NODE) break;
      done[u] = true;
      if (u != src) {
        if (goal == NO_NODE ? unexplored(u) != 0 : u == goal) { found = u; break; }
        if (isCircle(u)) continue;               // no driving through a circle
      }
      for (uint8_t d = 0; d < 4; ++d) {
        const uint8_t v = nodes_[u].nbr[d];
        if (v == NO_NODE) continue;
        if (u == src && !(departMask & (1u << d))) continue;
        const uint32_t w = byDistance ? uint32_t(nodes_[u].len[d]) + NODE_COST_MM : 1;
        if (dist[u] + w < dist[v]) { dist[v] = dist[u] + w; prev[v] = u; prevDir[v] = d; }
      }
    }
    n = 0;
    if (found == NO_NODE) return NO_NODE;
    for (uint8_t v = found; v != NO_NODE; v = prev[v]) ++n;
    uint8_t v = found;
    for (int16_t i = int16_t(n) - 1; i >= 0; --i) {
      path[i] = v;
      if (i > 0) pdir[i - 1] = prevDir[v];
      v = prev[v];
    }
    if (costOut) *costOut = dist[found];
    return found;
  }

  // ---- reporting ----
  void print() const {
    LOG("\n=========== MAZE MAP: %u nodes, %u edges, %u unexplored exits%s ===========",
        count_, edgeCount(), unexploredTotal(), complete_ ? ", COMPLETE" : "");
    io.println(F(" id  (    x,    y) mm   N   E   S   W  visits  type"));
    for (uint8_t i = 0; i < count_; ++i) {
      const MapNode& n = nodes_[i];
      char c[4][4];
      for (uint8_t d = 0; d < 4; ++d) {
        if (!(n.exits & (1u << d)))       { c[d][0] = ' '; c[d][1] = ' '; c[d][2] = '-'; c[d][3] = 0; }
        else if (n.nbr[d] == NO_NODE)     { c[d][0] = ' '; c[d][1] = ' '; c[d][2] = '?'; c[d][3] = 0; }
        else snprintf_P(c[d], 4, PSTR("%3u"), n.nbr[d]);
      }
      LOG("%3u  (%5d,%5d)    %s %s %s %s   %3u   %s%s%s%s", i, n.x, n.y, c[0], c[1], c[2], c[3], n.visits,
          (n.flags & NF_START) ? "START " : "", (n.flags & NF_FINISH) ? "FINISH " : "",
          (n.flags & NF_DEAD_END) ? "dead-end " : "",
          (n.flags & NF_CIRCLE) ? "(circle)" : bitCount4(n.exits) == 2 ? "corner/pass" : bitCount4(n.exits) >= 3 ? "junction" : "");
    }
    io.println(F("edges (estimated length):"));
    for (uint8_t i = 0; i < count_; ++i)
      for (uint8_t d = 0; d < 4; ++d)
        if (nodes_[i].nbr[d] != NO_NODE && nodes_[i].nbr[d] > i)
          LOG("  %u -%c- %u   %u mm", i, dirChar(Dir(d)), nodes_[i].nbr[d], nodes_[i].len[d]);
    io.println(F("legend: number = neighbour node, ? = exit not explored yet, - = no exit"));
    io.println(F("=================================================================="));
    emitAll();                                   // keeps the PC viewer in sync
  }

  // ---- EEPROM persistence (only complete maps are saved) ----
  void save() const {
    uint16_t sum = 0;
    for (uint8_t i = 0; i < count_; ++i) {
      EEPROM.put(EE_NODES + i * sizeof(MapNode), nodes_[i]);
      const uint8_t* p = reinterpret_cast<const uint8_t*>(&nodes_[i]);
      for (uint8_t k = 0; k < sizeof(MapNode); ++k) sum += p[k];
    }
    const uint32_t magic = EE_MAGIC_VALUE;          // local copy: put() takes a reference
    EEPROM.put(EE_MAGIC, magic);
    EEPROM.put(EE_COUNT, count_);
    EEPROM.put(EE_FINISH, finish_);
    EEPROM.put(EE_SUM, sum);
  }
  bool load() {
    uint32_t magic;
    uint8_t cnt, fin;
    uint16_t sum, check = 0;
    EEPROM.get(EE_MAGIC, magic);
    EEPROM.get(EE_COUNT, cnt);
    EEPROM.get(EE_FINISH, fin);
    EEPROM.get(EE_SUM, sum);
    if (magic != EE_MAGIC_VALUE || cnt == 0 || cnt > MAX_NODES || fin >= cnt) return false;
    for (uint8_t i = 0; i < cnt; ++i) {
      EEPROM.get(EE_NODES + i * sizeof(MapNode), nodes_[i]);
      const uint8_t* p = reinterpret_cast<const uint8_t*>(&nodes_[i]);
      for (uint8_t k = 0; k < sizeof(MapNode); ++k) check += p[k];
    }
    if (check != sum) { reset(); return false; }
    count_ = cnt;
    finish_ = fin;
    complete_ = true;
    setPose(0, 0, NORTH);
    emitAll();
    return true;
  }

private:
  static const int EE_MAGIC = 0, EE_COUNT = 4, EE_FINISH = 5, EE_SUM = 6, EE_NODES = 16;
  static const uint32_t EE_MAGIC_VALUE = 0x4D5A5031UL;      // "MZP1"

  MapNode nodes_[MAX_NODES];
  uint8_t count_ = 0, finish_ = NO_NODE;
  bool    complete_ = false;
  float   x_ = 0, y_ = 0;
  Dir     heading_ = NORTH;
};

// ================================= 8. ROBOT FSM ================================
class Robot {
public:
  enum class Motion : uint8_t {
    IDLE, SENSOR_MONITOR, LEAVE_START, FOLLOW_LINE, APPROACH_NODE, TURNING, WAIT_SOLVE, STOPPED
  };
  enum class Mission : uint8_t { NONE, EXPLORING, BACKTRACKING, RETURNING, SOLVING, DONE, FAULT };

  void begin() {
    io.begin(SERIAL_BAUD);
    motors_.begin();
    pinMode(PIN_LED, OUTPUT);
    maze_.reset();
    if (LOAD_MAP_AT_BOOT && maze_.load()) LOG("Loaded a COMPLETE map from EEPROM (%u nodes): auto-start will SOLVE. 'c' clears it.", maze_.count());
    printHelp();
    nowMs_ = millis();
    lastTickUs_ = micros();
    enterMotion(Motion::IDLE);
  }

  void update() {                                // call from loop()
    nowMs_ = millis();
    handleSerial();

    const uint32_t nowUs = micros();             // fixed-rate tick: PID gains need a steady dt
    if (nowUs - lastTickUs_ < CONTROL_PERIOD_US) return;
    float dt = (nowUs - lastTickUs_) * 1e-6f;
    lastTickUs_ = nowUs;
    if (dt > 0.05f) dt = 0.05f;                  // e.g. right after a blocking bench test

    const LineReading r = readLine();
    lastBits_ = r.bits;
    // Dead reckoning (no encoders): forward speed from the commanded PWM. Spins cancel out;
    // reversing counts negative.
    const float fwd = 0.5f * (Motors::effective(motors_.left()) + Motors::effective(motors_.right()));
    stepMm_ = fwd / 255.0f * ODOM_MM_PER_S_AT_255 * dt;
    if (missionActive()) { maze_.addDistance(stepMm_); edgeMm_ += stepMm_; segMm_ += stepMm_; }

    switch (motion_) {
      case Motion::IDLE:           motors_.coast(); if (checkAutoStart(r)) autoStart(); break;
      case Motion::SENSOR_MONITOR: handleSensorMonitor(r);  break;
      case Motion::LEAVE_START:    handleLeaveStart(r);     break;
      case Motion::FOLLOW_LINE:    handleFollowLine(r, dt); break;
      case Motion::APPROACH_NODE:  handleApproachNode(r);   break;
      case Motion::TURNING:        handleTurning(r);        break;
      case Motion::WAIT_SOLVE:     handleWaitSolve();       break;
      case Motion::STOPPED:        handleStopped(r);        break;
    }
    updateLed();
    if (APP_TELEMETRY && nowMs_ - lastTelemetryMs_ >= TELEMETRY_PERIOD_MS) sendTelemetry(r);
  }

private:
  //   @P,ms,x,y,heading,motion,mission,sensors   robot pose (mm, N/E/S/W), state numbers, bar e.g. ..##.
  void sendTelemetry(const LineReading& r) {
    lastTelemetryMs_ = nowMs_;
    char sb[6];
    for (uint8_t i = 0; i < 5; ++i) sb[i] = r.black(i) ? '#' : '.';
    sb[5] = '\0';
    LOG("@P,%lu,%d,%d,%c,%u,%u,%s", (unsigned long)nowMs_, maze_.xi(), maze_.yi(), dirChar(maze_.heading()),
        uint8_t(motion_), uint8_t(mission_), sb);
  }

  enum class TurnKind : uint8_t { NODE, EDGE, DEAD_END, CIRCLE_UTURN };
  enum class TurnPhase : uint8_t { BRAKE_IN, SPIN, ALIGN, BRAKE_OUT };

  // ======================================================== motion handlers ==
  void handleStopped(const LineReading& r) {     // finished, fault or user stop
    if (timeInState() < 300) motors_.brake(); else motors_.coast();
    if (checkAutoStart(r)) autoStart();
  }

  void handleSensorMonitor(const LineReading& r) {
    motors_.coast();
    if (nowMs_ - lastMonitorMs_ < 100) return;
    lastMonitorMs_ = nowMs_;
    char s[6];
    for (uint8_t i = 0; i < 5; ++i) s[i] = r.black(i) ? '#' : '.';
    s[5] = '\0';
    float pos = 0;
    const bool ok = r.position(pos);
    const int p100 = int(pos * 100);
    LOG("[%s] pos=%c%d.%02d%s%s%s%s%s", s, p100 < 0 ? '-' : '+', abs(p100) / 100, abs(p100) % 100,
        r.allBlack() ? "  ALL-BLACK" : "", r.leftBranch() ? "  L-branch" : "", r.rightBranch() ? "  R-branch" : "",
        r.plainLine() ? "  plain" : "", ok ? "" : "  (no line)");
  }

  void handleLeaveStart(const LineReading& r) {
    motors_.drive(SPEED_CREEP, SPEED_CREEP);
    // Off the circle once the bar sees an ordinary single line for a few ticks.
    clearTicks_ = r.plainLine() ? uint8_t(clearTicks_ + 1) : 0;
    if (clearTicks_ >= 3) beginFollow();
    else if (timeInState() > LEAVE_START_TIMEOUT_MS) fault(PSTR("could not leave the start circle"));
  }

  void handleFollowLine(const LineReading& r, float dt) {
    if (r.black(0)) lastLeftSeenMs_ = nowMs_;    // remembered for the dead-end spin direction
    if (r.black(4)) lastRightSeenMs_ = nowMs_;
    if (edgeOverrun()) return;

    // 1) Junction ahead? Only once the bar has locked onto a plain line (after a turn it may
    //    still see the line at an angle), not right after a node, and it must persist.
    //    With widely spaced sensors a robot slightly off-centre sees a branch only on the two
    //    OUTER sensors of that side ([...##]). If the line was near the centre just before,
    //    that cannot be drift (a line does not jump sideways that fast): it is a branch.
    float pp;
    if (r.plainLine()) {
      if (plainTicks_ < 255) ++plainTicks_;
      if (r.position(pp)) posFilt_ += 0.2f * (pp - posFilt_);
    }
    const bool leftWide  = (r.bits & 0x03) == 0x03 && posFilt_ > -0.75f;
    const bool rightWide = (r.bits & 0x18) == 0x18 && posFilt_ <  0.75f;
    const bool left = r.leftBranch() || leftWide, right = r.rightBranch() || rightWide;
    if (plainTicks_ >= 5 && timeInState() > followCooldownMs_ && (left || right)) {
      if (++branchTicks_ >= NODE_CONFIRM_TICKS) { beginApproach(left, right); return; }
    } else {
      branchTicks_ = 0;
    }
    // 2) Black only on the outer sensors of one side: spin toward it (recentre, or a corner).
    if (r.leftOnly() || r.rightOnly()) {
      if (++edgeTicks_ >= NODE_CONFIRM_TICKS) { beginEdgeTurn(r.leftOnly() ? -1 : +1); return; }
    } else {
      edgeTicks_ = 0;
    }
    // 3) Line position; if no sensor sees it, work out why.
    float pos;
    if (r.position(pos)) {
      lastLinePos_ = pos;
      lineLost_ = false;
    } else {
      if (!lineLost_) { lineLost_ = true; lineLostSinceMs_ = nowMs_; }
      if (fabsf(lastLinePos_) <= 1.0f) {         // vanished from the middle: the line ended
        if (nowMs_ - lineLostSinceMs_ >= LINE_LOST_CONFIRM_MS) { beginApproach(false, false); return; }
        pos = lastLinePos_;                      // keep straight while confirming
      } else {                                   // slid off an edge: spin back toward it
        beginEdgeTurn(lastLinePos_ < 0 ? -1 : +1);
        return;
      }
    }
    // 4) PID steering: pos > 0 = line to the right -> speed up the left wheels.
    const bool solving = mission_ == Mission::SOLVING;
    const int16_t base = solving ? SPEED_BASE_SOLVE : SPEED_BASE, vmax = solving ? SPEED_MAX_SOLVE : SPEED_MAX;
    const int16_t c = int16_t(constrain(pid_.update(pos, dt), -255.0f, 255.0f));
    motors_.drive(constrain(base + c, SPEED_MIN_FOLLOW, vmax), constrain(base - c, SPEED_MIN_FOLLOW, vmax));
  }

  void handleApproachNode(const LineReading& r) {
    if (edgeOverrun()) return;
    // Creep over the junction so the axle ends on it, remembering every branch swept
    // (including the outer-two-sensor pattern when the robot came in near the centre).
    const bool leftSeen  = r.leftBranch()  || ((r.bits & 0x03) == 0x03 && approachPos_ > -0.75f);
    const bool rightSeen = r.rightBranch() || ((r.bits & 0x18) == 0x18 && approachPos_ <  0.75f);
    if (leftSeen  && leftTicks_  < 255) ++leftTicks_;
    if (rightSeen && rightTicks_ < 255) ++rightTicks_;

    // A circle = (almost) solid black for a long stretch. 4 of 5 is enough so that one
    // flickering sensor does not restart the count; a crossing line is too short anyway.
    if (r.count() >= 4) {
      if (!onBlack_) { onBlack_ = true; blackSinceMs_ = nowMs_; }
      if (nowMs_ - blackSinceMs_ >= CIRCLE_CONFIRM_MS) {
        motors_.brake();
        Observation o = makeObs(false, false, false, true, false, Move::STRAIGHT);
        onNodeArrival(o);
        return;
      }
    } else {
      if (onBlack_ && nowMs_ - blackSinceMs_ > 20)
        LOG("  (black stretch %lu ms - a crossing line, not a circle)", (unsigned long)(nowMs_ - blackSinceMs_));
      onBlack_ = false;
    }

    // Gentle heading correction only while the bar sees a plain single line CLOSE to the middle. With the line far
    // to one side ([##...] = the arm of a corner, or a robot that drifted) a full steer makes one wheel reverse: the
    // robot then pivots on the spot (forward speed 360 -> ~50 mm/s), never reaches the junction centre, and even
    // starts turning onto the arm by itself - so the corner was never noticed and the heading was wrong.
    const bool overJunction = r.anyBranch();
    float pos;
    const int16_t steer = (!overJunction && r.position(pos) && fabsf(pos) <= 1.0f) ? int16_t(APPROACH_STEER_GAIN * pos) : 0;
    motors_.drive(SPEED_CREEP + steer, SPEED_CREEP - steer);

    // Decide once the axle is on the junction AND the bar has cleared the crossing line:
    // what the middle sensors see now is the straight-ahead branch. Needs a few CONSECUTIVE ticks
    // either way (the old rule judged from just 2 ticks = 8 ms, so one unlucky tick, a wobble or a
    // sensor flicker at that instant hid a real straight exit: "exits NES." at a 4-way crossing).
    // Two outer sensors on one side ([##...] / [...##]) are still the arm of the junction under the bar's end, so
    // wait until the bar is clear of it: spinning with the bar still on the arm loses that arm (it is never counted).
    const bool outerPair = (r.bits & 0x03) == 0x03 || (r.bits & 0x18) == 0x18;
    if (timeInState() >= NODE_ADVANCE_MS && !overJunction && !outerPair) {
      if (r.centreOnLine()) { if (straightTicks_ < 255) ++straightTicks_; clearTicks_ = 0; }
      else                  { if (clearTicks_ < 255) ++clearTicks_;       straightTicks_ = 0; }   // clearTicks_ = white ticks
      if (straightTicks_ >= STRAIGHT_TICKS) decideApproach(true);
      else if (clearTicks_ >= NO_STRAIGHT_TICKS) decideApproach(false);
    } else if (timeInState() >= uint32_t(NODE_ADVANCE_MS) + PAIR_WAIT_MS && !overJunction && r.count() < 4) {
      decideApproach(r.centreOnLine());          // an outer pair that never clears is a line off to the side, not a 30 mm arm
    } else if (timeInState() >= uint32_t(NODE_ADVANCE_MS) + CIRCLE_CONFIRM_MS + 300) {   // stuck on black: disc at an angle
      if (r.count() >= 4) {
        motors_.brake();
        Observation o = makeObs(false, false, false, true, false, Move::STRAIGHT);
        onNodeArrival(o);
      } else {
        decideApproach(false);
      }
    } else {
      clearTicks_ = straightTicks_ = 0;
    }
  }

  void decideApproach(bool straight) {
    const bool seenLeft = leftTicks_ >= BRANCH_SEEN_TICKS, seenRight = rightTicks_ >= BRANCH_SEEN_TICKS;
    if (VERBOSE_MOTION)                          // what the decision was based on (for debugging a wrong exit list)
      LOG("  decision: left %u ticks, right %u ticks, straight %s | after %lu ms, bar [%c%c%c%c%c]", leftTicks_, rightTicks_,
          straight ? "YES" : "no", (unsigned long)timeInState(), lastBits_ & 1 ? '#' : '.', lastBits_ & 2 ? '#' : '.',
          lastBits_ & 4 ? '#' : '.', lastBits_ & 8 ? '#' : '.', lastBits_ & 16 ? '#' : '.');
    if (!seenLeft && !seenRight) {
      if (straight) {                            // line came back: it was a glitch, not a node
        LOG("  line reappeared - continuing");
        beginFollow(0, false);
        return;
      }
      // Nothing ahead. On a KNOWN edge, well before its end, that is a lost line - not a dead end (a dead end
      // there would contradict the map and fault). Search for the line on the side it was last seen instead.
      if (expectNode_ != NO_NODE) {
        const uint16_t stored = maze_.node(fromNode_).len[fromDir_];
        if (stored > 150 && edgeMm_ < 0.75f * stored) {       // (measured edge lengths repeat to within ~10 %)
          const int8_t side = lastLinePos_ < -0.3f ? -1 : lastLinePos_ > 0.3f ? +1
                            : nowMs_ - lastLeftSeenMs_ < 600 ? -1 : nowMs_ - lastRightSeenMs_ < 600 ? +1 : TURN_BACK_DIR;
          LOG("  line lost after %d of ~%u mm on a known edge - searching for it on the %s", int(edgeMm_), stored, side < 0 ? "left" : "right");
          beginEdgeTurn(side);
          searchKnownEdge_ = true;
          return;
        }
      }
      beginDeadEndTurn();                        // nothing ahead: turn around (and look for a missed corner)
      return;
    }
    Observation o = makeObs(seenLeft, straight, seenRight, false, false, Move::STRAIGHT);
    onNodeArrival(o);
  }

  // Spin in place. The middle of the bar counts the lines it sweeps across; each line that
  // leaves the node crosses the bar's circle once, so "the k-th line" identifies the exit.
  void handleTurning(const LineReading& r) {
    const uint32_t t = nowMs_ - turnPhaseSinceMs_;
    switch (turnPhase_) {
      case TurnPhase::BRAKE_IN:                  // kill forward momentum: pivot on the junction
        motors_.brake();
        if (t >= TURN_BRAKE_MS) beginSpin(preBrakeReading_);
        break;

      case TurnPhase::SPIN: {
        motors_.drive(turnDir_ * SPEED_TURN, -turnDir_ * SPEED_TURN);
        // A line "under the centre" = any of the 3 middle sensors (the centre sensor alone
        // misses lines when the pivot drifts sideways: skid steer, motor mismatch). A recentring
        // edge turn is short and must end truly centred, so it uses the centre sensor only.
        const bool onLine = turnKind_ == TurnKind::EDGE ? r.black(2) : r.centreOnLine();
        if (onLine) { if (blackTicks_ < 255) ++blackTicks_; whiteTicks_ = 0; }
        else                  { if (whiteTicks_ < 255) ++whiteTicks_; blackTicks_ = 0; }
        const float q = float(t) / quarterMs_;               // quarter turns so far (estimate)
        if (VERBOSE_MOTION && nowMs_ - lastSpinLogMs_ >= 100) {   // what the bar sees while spinning
          lastSpinLogMs_ = nowMs_;
          char sb[6];
          for (uint8_t i = 0; i < 5; ++i) sb[i] = r.black(i) ? '#' : '.';
          sb[5] = '\0';
          LOG("    spin %4lu ms [%s]", (unsigned long)t, sb);
        }
        // circle U-turn: the centre starts on the black disc; the line behind is ~2 quarters away
        const float ignoreQ = turnKind_ == TurnKind::EDGE ? 0.0f : turnKind_ == TurnKind::CIRCLE_UTURN ? 1.0f : TURN_IGNORE_Q;
        const bool ignoring = q < ignoreQ;
        if (startOnLine_ && startExitMs_ == 0 && whiteTicks_ >= 3) startExitMs_ = t;   // left the start line
        if (ignoring && blackTicks_) armed_ = false;         // still on / crossing the line we started on
        else if (!armed_ && whiteTicks_ >= 3) armed_ = true; // must be off a line before counting the next
        if (armed_ && !ignoring && blackTicks_ >= 3) {       // the middle of the bar reached a line
          armed_ = false;
          if (skipFirst_) {                      // the straight line we started beside: not an exit
            skipFirst_ = false;
            LOG("    (crossed the straight line at %d%% - not counted)", int(q * 100));
            break;
          }
          ++lineCount_;
          if (turnKind_ != TurnKind::EDGE)
            LOG("    line %u at %lu ms (%d%% of a quarter; quarter = %d ms)", lineCount_, (unsigned long)t, int(q * 100), int(quarterMs_));
          const uint32_t prevEntry = lastEntryMs_;
          lastEntryMs_ = t;
          if (onTurnLine(q, t, prevEntry)) break;
        }
        checkTurnLimits(q);
        break;
      }

      case TurnPhase::ALIGN: {
        // The spin ends as soon as the middle sensors first TOUCH the new line, ~0.3 quarter (about 25 deg)
        // before the robot points along it. Driving off from there made it slide away from the line
        // (-> false "line ended" / "line reappeared" events, missed branches, a false dead end on the way
        // back from a dead end). So keep turning, slowly, until the line is centred under the bar.
        motors_.drive(turnDir_ * SPEED_ALIGN, -turnDir_ * SPEED_ALIGN);
        float pp;
        const bool centred = r.centreOnLine() && r.position(pp) && fabsf(pp) <= ALIGN_TOL;
        if (centred || t >= ALIGN_MAX_MS) {
          if (VERBOSE_MOTION) LOG("  %s after %lu ms", centred ? "centred on the line" : "align timeout", (unsigned long)t);
          if (edgeRecentre_) {                   // a recentring spin: back to following the same edge
            edgeRecentre_ = searchKnownEdge_ = false;
            beginFollow(0, false);
            seedLineSide();                      // if the line vanishes again at once, it is on the side we just turned to
            break;
          }
          turnPhase_ = TurnPhase::BRAKE_OUT;
          turnPhaseSinceMs_ = nowMs_;
        }
        break;
      }

      case TurnPhase::BRAKE_OUT:                 // stop the spin's momentum (less overshoot)
        motors_.brake();
        if (t >= TURN_BRAKE_MS) finishTurn();
        break;
    }
  }

  // Unbiased quarter-turn measurement -> slowly refine the estimate (battery voltage changes it).
  void learnQuarter(float measuredMs) {
    if (measuredMs < 0.7f * quarterMs_ || measuredMs > 1.4f * quarterMs_) return;   // outlier
    quarterMs_ = constrain(0.7f * quarterMs_ + 0.3f * measuredMs, TURN_90_MS * 0.6f, TURN_90_MS * 1.6f);
  }

  // A line was counted during a spin. Returns true if the spin is over.
  bool onTurnLine(float q, uint32_t t, uint32_t prevEntryMs) {
    switch (turnKind_) {
      case TurnKind::EDGE:
        if (t < uint32_t(quarterMs_ / 2) || (searchKnownEdge_ && t < uint32_t(0.9f * quarterMs_))) {   // just recentred
          edgeRecentre_ = true;                  // finish centring (ALIGN), then carry on along the same edge
          turnPhase_ = TurnPhase::ALIGN;
          turnPhaseSinceMs_ = nowMs_;
          return true;
        }
        LOG("  edge turn %lu ms (%d%% of a quarter) -> corner", (unsigned long)t, int(q * 100));
        endSpin(q);
        return true;
      case TurnKind::DEAD_END:
        endSpin(q);
        return true;
      case TurnKind::CIRCLE_UTURN:
        endSpin(q);
        return true;
      case TurnKind::NODE:
        if (searching_) { resolveFalseBranch(q); return true; }
        if (lineCount_ >= 2 && q > 1.4f && q < 2.0f) learnQuarter(float(t - prevEntryMs));   // adjacent exits = 1 quarter
        if (lineCount_ >= turnLines_ ||          // counted the right number of lines, or ...
            (turnQuarters_ == 2 && lineCount_ + 1 == turnLines_ && q >= 1.3f)) {   // ... missed the side line
          // leaving the start line + reaching the target = k quarters (the detection lead cancels out)
          // (only from a line that arrived where expected: a wrong line must not teach a wrong time)
          const float expect = turnQuarters_ - LINE_LEAD_Q;
          if (startOnLine_ && startExitMs_ && lineCount_ == turnLines_ && fabsf(q - expect) < 0.3f)
            learnQuarter(float(startExitMs_ + t) / turnQuarters_);
          endSpin(q);
          return true;
        }
        return false;
    }
    return false;
  }

  void checkTurnLimits(float q) {                // no endless spinning, ever
    switch (turnKind_) {
      case TurnKind::EDGE:
        if (q > 1.0f) {                          // nothing beside us: the line ended while we were off-centre
          LOG("  line ended during a recentring turn - treating it as a line end");
          turnKind_ = TurnKind::DEAD_END;        // keep spinning the same way; same time base
        }
        break;
      case TurnKind::DEAD_END:     if (q > 2.6f) fault(PSTR("dead end: no line found while turning around")); break;
      case TurnKind::CIRCLE_UTURN: if (q > 2.6f) fault(PSTR("U-turn off the circle found no line")); break;
      case TurnKind::NODE:
        // A 90-degree target is reached at ~0.7 quarter, a U-turn target at ~1.7 (lines are seen
        // early). Anything later is the NEXT line, so stop looking for this one.
        if (!searching_ && q > (turnQuarters_ == 1 ? 1.2f : 2.4f)) {
          if (turnToUnexplored_) {               // the exit we wanted was never there: a false branch
            searching_ = true;
            LOG("  no line at exit %c - it was a false branch, looking for a known exit", dirChar(turnTarget_));
          } else {
            fault(PSTR("turn: the mapped exit was not found"));
          }
        } else if (searching_ && q > 3.6f) {
          fault(PSTR("turn: no line found at all"));
        }
        break;
    }
  }

  void endSpin(float q) {
    turnResultQ_ = q;
    turnPhase_ = turnKind_ == TurnKind::EDGE ? TurnPhase::BRAKE_OUT : TurnPhase::ALIGN;   // an edge turn already ends centred
    turnPhaseSinceMs_ = nowMs_;
  }

  // While searching after a false branch the centre sensor found a line: pick the mapped
  // exit whose angle best matches the spin time, delete the false exit, decide again.
  void resolveFalseBranch(float q) {
    const MapNode& n = maze_.node(cur_);
    int8_t bestQ = 0;
    float bestErr = 0.6f;
    for (int8_t k = turnQuarters_ + 1; k <= 3; ++k) {
      const Dir d = rotated(turnStartHeading_, int8_t(turnDir_ * k));
      if (d == turnTarget_ || !(n.exits & dirMask(d))) continue;
      const float e = fabsf(q + LINE_LEAD_Q - k);
      if (e < bestErr) { bestErr = e; bestQ = k; }
    }
    if (bestQ == 0) { fault(PSTR("lost at a node after a false branch")); return; }
    maze_.nodeRef(cur_).exits &= uint8_t(~dirMask(turnTarget_));
    maze_.emitNode(cur_);
    maze_.setHeading(rotated(turnStartHeading_, int8_t(turnDir_ * bestQ)));
    LOG("  false exit %c removed from node %u; now facing %c", dirChar(turnTarget_), cur_, dirChar(maze_.heading()));
    replanAfterTurn_ = true;
    endSpin(q);
  }

  void finishTurn() {
    switch (turnKind_) {
      case TurnKind::NODE:
        if (replanAfterTurn_) { replanAfterTurn_ = false; decideAtNode(0x0F); return; }
        beginFollow();
        seedLineSide();
        return;
      case TurnKind::CIRCLE_UTURN:
        beginFollow(0);                          // no cooldown: a junction may be close to the circle
        seedLineSide();
        return;
      case TurnKind::EDGE: {                     // a corner found the hard way: the turn is already done
        const bool left = turnDir_ < 0;
        Observation o = makeObs(left, false, !left, false, true, left ? Move::LEFT : Move::RIGHT);
        onNodeArrival(o);
        return;
      }
      case TurnKind::DEAD_END: {
        // Found a line after ~1 quarter = a corner on the spin side we failed to see;
        // after ~2 quarters = the line we came on = a real dead end. (Lines are detected
        // ~0.3 quarter early, so ~0.7 vs ~1.7: the threshold sits in the middle.)
        const bool corner = turnResultQ_ < 1.2f, left = turnDir_ < 0;
        Observation o = makeObs(corner && left, false, corner && !left, false, true,
                                corner ? (left ? Move::LEFT : Move::RIGHT) : Move::BACK);
        LOG("  turn-around spin %d%% of a quarter -> %s", int(turnResultQ_ * 100), corner ? "missed CORNER" : "DEAD END");
        onNodeArrival(o);
        return;
      }
    }
  }

  void handleWaitSolve() {
    if (timeInState() < 300) motors_.brake(); else motors_.coast();
    if (timeInState() >= SOLVE_START_DELAY_MS) startSolve(true);
  }

  // ================================================= node event (the "brain") ==
  // Called once when the robot stands on a node: identify it, update the map, decide.
  void onNodeArrival(const Observation& o) {
    const Dir h = maze_.heading();               // heading while driving INTO the node
    uint8_t seen = dirMask(opposite(h));         // the line we came on is always an exit
    if (!o.circle) {
      if (o.left)     seen |= dirMask(turned(h, Move::LEFT));
      if (o.straight) seen |= dirMask(h);
      if (o.right)    seen |= dirMask(turned(h, Move::RIGHT));
    }
    const uint16_t len = edgeMm_ <= 0 ? 0 : edgeMm_ > 65000.0f ? 65000 : uint16_t(edgeMm_);
    const char* how;
    uint8_t id;

    if (expectNode_ != NO_NODE) {                // drove a KNOWN edge: we know where we must be
      id = expectNode_;
      const uint16_t stored = maze_.node(fromNode_).len[fromDir_];
      const bool fromCircle = maze_.isCircle(fromNode_);
      const uint16_t minLen = fromCircle ? (stored > CIRCLE_RADIUS_MM ? (stored - CIRCLE_RADIUS_MM) / 2 : 0) : stored / 2;
      if (!o.circle && !o.preTurned && stored > 150 && len < minLen) {
        // Far too early for the node we expect: a glitch on a known edge. Ignore it and keep going.
        LOG("  node pattern after only %u of ~%u mm on a known edge - ignored", len, stored);
        beginFollow(0, false);
        return;
      }
      if (!verifyKnownNode(id, seen, o, h, len, stored)) return;
      maze_.refineLength(fromNode_, fromDir_, len);
      maze_.snapTo(id);                          // trust the map, remove odometry drift
      how = PSTR("expected");
    } else {                                     // drove a NEW edge: new node or loop closure?
      id = maze_.matchNewEdge(fromNode_, fromDir_, seen, o.circle, maze_.xi(), maze_.yi(), len);
      if (id != NO_NODE) {
        maze_.nodeRef(id).exits |= seen;
        maze_.snapTo(id);
        how = PSTR("LOOP CLOSED - known node");
      } else {
        int32_t nearMm;
        const uint8_t other = maze_.nearestNode(maze_.xi(), maze_.yi(), NO_NODE, nearMm);
        const uint8_t flags = o.circle ? NF_CIRCLE : (seen == dirMask(opposite(h)) ? NF_DEAD_END : 0);
        id = maze_.addNode(maze_.xi(), maze_.yi(), seen, flags);
        if (id == NO_NODE) { fault(PSTR("MAP FULL - raise MAX_NODES")); return; }
        if (other != NO_NODE && nearMm < 80)
          LOG("  warning: new node is only %ld mm from node %u (check MATCH_* tolerances)", (long)nearMm, other);
        how = PSTR("NEW node");
      }
      if (!maze_.link(fromNode_, fromDir_, id, len)) { fault(PSTR("inconsistent edge - refusing to corrupt the map")); return; }
      if (o.circle && !(maze_.node(id).flags & NF_START)) {
        if (maze_.finish() == NO_NODE) {
          maze_.setFinish(id);
          LOG("\n*** FINISH DISCOVERED: node %u - recorded, exploration CONTINUES ***", id);
        } else if (id != maze_.finish()) {
          LOG("  warning: a second circle (node %u); node %u stays the finish", id, maze_.finish());
        }
      }
    }

    MapNode& n = maze_.nodeRef(id);
    if (n.visits < 255) ++n.visits;
    cur_ = id;
    if (o.preTurned) maze_.setHeading(turned(h, o.preMove));
    maze_.emitNode(id);                          // PC viewer: the node, the node we came from, the edge
    if (fromNode_ != id) maze_.emitNode(fromNode_);
    maze_.emitEdge(fromNode_, fromDir_);
    char ex[5], howBuf[28];
    maskToStr(n.exits, ex);
    strncpy_P(howBuf, how, sizeof howBuf - 1);
    howBuf[sizeof howBuf - 1] = '\0';
    LOG("[%lu ms] node %u (%d,%d) %s | came %c, edge %u mm | exits %s | visit %u%s", (unsigned long)nowMs_, id,
        n.x, n.y, howBuf, dirChar(h), len, ex, n.visits, o.circle ? " | CIRCLE" : "");
    decideAtNode(o.circle ? dirMask(opposite(h)) : 0x0F);   // a circle can only be left the way we came
  }

  // On a known edge the node we reach must match the stored node. Evidence: the distance
  // driven (an edge cannot hide a junction) and the exits seen (from this direction).
  bool verifyKnownNode(uint8_t id, uint8_t seen, const Observation& o, Dir h, uint16_t len, uint16_t stored) {
    const MapNode& n = maze_.node(id);
    const bool circle = o.circle;
    const bool circleEdge = maze_.isCircle(fromNode_) || circle;
    const int32_t tol = 80 + int32_t(stored) * 30 / 100 + (circleEdge ? CIRCLE_RADIUS_MM : 0);
    const bool lenOk = stored == 0 || iabs32(int32_t(len) - stored) <= tol;
    if (stored && int32_t(len) > int32_t(stored) + tol + 150) {
      LOG("  drove %u mm on an edge of ~%u mm", len, stored);
      fault(PSTR("passed the expected node without seeing it"));
      return false;
    }
    if (bool(n.flags & NF_CIRCLE) != circle) {
      LOG("  expected node %u, but %s", id, circle ? "found a circle" : "found a line instead of the circle");
      fault(PSTR("map mismatch (circle)"));
      return false;
    }
    if (circle) return true;
    const uint8_t diff = seen ^ n.exits;
    if (!diff) return true;
    char a[5], b[5];
    maskToStr(n.exits, a);
    maskToStr(seen, b);
    if (bitCount4(diff) == 2 && lenOk && !o.preTurned) {   // skewed arrival misread the pattern
      LOG("  node %u: exits misread (map %s, saw %s) but the distance matches - trusting the map", id, a, b);
      return true;
    }
    if (bitCount4(diff) >= 2) {
      LOG("  expected node %u with exits %s (arriving %c) but saw %s, edge %u/%u mm", id, a, dirChar(h), b, len, stored);
      fault(PSTR("map mismatch - not at the expected node"));
      return false;
    }
    if (seen & diff) {                           // an exit the map did not have
      if (mission_ == Mission::EXPLORING || mission_ == Mission::BACKTRACKING) {
        maze_.nodeRef(id).exits |= diff;
        LOG("  node %u: new exit discovered (map %s, saw %s) - will be explored", id, a, b);
      } else {
        LOG("  node %u: saw an extra exit (map %s, saw %s) - ignored", id, a, b);
      }
    } else {
      LOG("  node %u: one mapped exit not seen this time (map %s, saw %s) - kept", id, a, b);
    }
    return true;
  }

  // ------------------------------------------------------------ decision ----
  void decideAtNode(uint8_t departMask) {
    switch (mission_) {
      case Mission::EXPLORING:
      case Mission::BACKTRACKING: {
        const uint8_t un = maze_.unexplored(cur_) & departMask;
        if (un) {                                // unexplored exit here: take it (tie-break by hand rule)
          setMission(Mission::EXPLORING);
          executeExit(pickUnexplored(un));
          return;
        }
        uint8_t n;
        const uint8_t target = maze_.plan(cur_, departMask, NO_NODE, SHORTEST_BY_DISTANCE, pathNode_, pathDir_, n, nullptr);
        if (target == NO_NODE) { explorationComplete(departMask); return; }
        if (mission_ != Mission::BACKTRACKING)
          LOG("  nothing new here - BACKTRACKING to node %u (%u edges away)", target, uint8_t(n - 1));
        setMission(Mission::BACKTRACKING);
        executeExit(Dir(pathDir_[0]));
        return;
      }
      case Mission::RETURNING: {
        if (cur_ == 0) { arrivedAtStart(); return; }
        uint8_t n;
        if (maze_.plan(cur_, departMask, 0, SHORTEST_BY_DISTANCE, pathNode_, pathDir_, n, nullptr) == NO_NODE) {
          fault(PSTR("no known route back to the start"));
          return;
        }
        executeExit(Dir(pathDir_[0]));
        return;
      }
      case Mission::SOLVING: {
        ++routeIdx_;
        if (routeIdx_ >= routeLen_ || routeNode_[routeIdx_] != cur_) { fault(PSTR("solve: not on the planned route")); return; }
        if (cur_ == maze_.finish()) {
          if (STOP_AT_FINISH) solveComplete();
          else                nextLap(departMask);   // keep going: back to the start, then solve again
          return;
        }
        executeExit(Dir(routeDir_[routeIdx_]));
        return;
      }
      default:
        fault(PSTR("node event outside a mission"));
        return;
    }
  }

  Dir pickUnexplored(uint8_t un) const {         // hand rule = TIE-BREAK only
    static const Move L_ORDER[4] = {Move::LEFT, Move::STRAIGHT, Move::RIGHT, Move::BACK};
    static const Move R_ORDER[4] = {Move::RIGHT, Move::STRAIGHT, Move::LEFT, Move::BACK};
    for (uint8_t i = 0; i < 4; ++i) {
      const Dir d = turned(maze_.heading(), EXPLORE_LEFT_HAND ? L_ORDER[i] : R_ORDER[i]);
      if (un & dirMask(d)) return d;
    }
    return maze_.heading();                      // not reached (un != 0)
  }

  // Leave the current node through absolute exit e.
  void executeExit(Dir e) {
    const MapNode& n = maze_.node(cur_);
    if (!(n.exits & dirMask(e))) { fault(PSTR("internal: chosen exit does not exist")); return; }
    setTravel(cur_, e);
    const Move m = relMove(maze_.heading(), e);
    if (expectNode_ == NO_NODE) LOG("  -> exit %c (%c) : NEW edge", dirChar(e), char(m));
    else                        LOG("  -> exit %c (%c) : known edge to node %u", dirChar(e), char(m), expectNode_);
    if (n.flags & NF_CIRCLE) {
      // U-turn in place where the circle was confirmed (the axle is at the circle's edge).
      // The centre sensor starts on the disc, sweeps white, and stops on the line behind.
      if (m != Move::BACK) { fault(PSTR("a circle can only be left the way the robot came in")); return; }
      startTurn(TurnKind::CIRCLE_UTURN, TURN_BACK_DIR, 2, 1, e, true);
      return;
    }
    if (m == Move::STRAIGHT) { beginFollow(); return; }
    beginNodeTurn(m, e);
  }

  // Turn at a junction toward absolute exit `target`. lines = how many lines the centre
  // sensor will cross (side exits passed on the way + the target itself).
  void beginNodeTurn(Move m, Dir target) {
    const uint8_t ex = maze_.node(cur_).exits;
    const Dir h = maze_.heading();
    const bool hasR = ex & dirMask(turned(h, Move::RIGHT)), hasL = ex & dirMask(turned(h, Move::LEFT));
    int8_t dir;
    uint8_t k, lines;
    if (m == Move::RIGHT)     { dir = +1; k = 1; lines = 1; }
    else if (m == Move::LEFT) { dir = -1; k = 1; lines = 1; }
    else {                                       // U-turn: spin toward the side with no exit if possible
      k = 2;
      dir = (hasR != hasL) ? (hasR ? -1 : +1) : TURN_BACK_DIR;
      lines = 1 + ((dir > 0) ? hasR : hasL);
    }
    startTurn(TurnKind::NODE, dir, k, lines, target, true);
    turnToUnexplored_ = maze_.node(cur_).nbr[target] == NO_NODE;
  }

  void startTurn(TurnKind kind, int8_t dir, uint8_t quarters, uint8_t lines, Dir target, bool brakeFirst) {
    turnKind_ = kind;
    turnDir_ = dir;
    turnQuarters_ = quarters;
    turnLines_ = lines;
    turnTarget_ = target;
    turnStartHeading_ = maze_.heading();
    turnPhase_ = brakeFirst ? TurnPhase::BRAKE_IN : TurnPhase::SPIN;
    turnPhaseSinceMs_ = nowMs_;
    searching_ = turnToUnexplored_ = replanAfterTurn_ = edgeRecentre_ = searchKnownEdge_ = false;
    straightExists_ = kind == TurnKind::NODE && (maze_.node(cur_).exits & dirMask(maze_.heading()));
    turnResultQ_ = 0;
    // A node turn / U-turn is executed as planned: the heading changes now (spinning in
    // place does not move the dead-reckoned position). Edge and dead-end spins only learn
    // their result at the end.
    if (kind == TurnKind::NODE || kind == TurnKind::CIRCLE_UTURN) maze_.setHeading(target);
    if (kind == TurnKind::NODE)
      LOG("  turn %c: %s, %u line(s) to count", char(relMove(turnStartHeading_, target)), dir > 0 ? "spin right" : "spin left", lines);
    enterMotion(Motion::TURNING);
    preBrakeReading_ = readLine();               // what the bar saw when the robot reached the node
    if (!brakeFirst) beginSpin(preBrakeReading_);
  }

  // The spin starts now. r0 = what the bar saw when the node turn was decided (before the
  // brake pulse; braking a skid-steer robot can twist it slightly, so the earlier view is
  // the more reliable one - this choice was confirmed in simulation).
  void beginSpin(const LineReading& r0) {
    turnPhase_ = TurnPhase::SPIN;
    turnPhaseSinceMs_ = nowMs_;
    lineCount_ = blackTicks_ = whiteTicks_ = 0;
    armed_ = turnKind_ == TurnKind::EDGE;        // edge turn: the centre is already off the line
    startOnLine_ = r0.centreOnLine();
    startExitMs_ = lastEntryMs_ = 0;
    // At a junction the straight-ahead line may be BESIDE the middle sensors (robot stopped a
    // little off-centre). If it is on the side we spin toward, the spin will cross it first:
    // skip exactly that one line. (On the other side, or under the middle, nothing to skip.)
    float p0;
    skipFirst_ = straightExists_ && !startOnLine_ && r0.position(p0) && p0 * turnDir_ > 0;
  }

  void beginEdgeTurn(int8_t dir) { startTurn(TurnKind::EDGE, dir, 1, 1, maze_.heading(), false); }

  void beginDeadEndTurn() {
    // Spin toward the side where an outer sensor last saw black (a corner we may have
    // missed is most likely there); otherwise the default U-turn side.
    int8_t dir = TURN_BACK_DIR;
    const bool l = nowMs_ - lastLeftSeenMs_ < 300, r = nowMs_ - lastRightSeenMs_ < 300;
    if (l != r) dir = l ? -1 : +1;
    LOG("  line ended - turning around (%s) to check for a missed corner / dead end", dir > 0 ? "right" : "left");
    startTurn(TurnKind::DEAD_END, dir, 2, 1, maze_.heading(), true);
  }

  // ------------------------------------------------- mission transitions ----
  void autoStart() {
    if (maze_.complete() && maze_.finish() != NO_NODE) startSolve(false);
    else if (maze_.count() > 1)                         startTraining(false);   // resume, keep the map
    else                                                startTraining(true);
  }

  // Robot sits on the START circle facing its exit line (as for Phase 0).
  void startTraining(bool freshMap) {
    if (freshMap) maze_.reset();
    maze_.setComplete(false);
    runs_ = 0;
    LOG("\n*** TRAINING %s ***", freshMap ? "STARTED (new map)" : "RESUMED from the start circle (map kept)");
    placeOnStart();
    setTravel(0, NORTH);
    setMission(expectNode_ == NO_NODE ? Mission::EXPLORING : Mission::BACKTRACKING);
    missionStartMs_ = nowMs_;
    clearTicks_ = 0;
    enterMotion(Motion::LEAVE_START);
  }

  void placeOnStart() {
    atStartFacingIn_ = false;
    cur_ = 0;
    maze_.setPose(maze_.node(0).x, maze_.node(0).y, NORTH);
    startHolding_ = false;
  }

  // Exploration is complete only when NO reachable node has an unexplored exit.
  void explorationComplete(uint8_t departMask) {
    motors_.brake();
    LOG("\n*** EXPLORATION COMPLETE after %lu s: every reachable exit has been driven ***",
        (unsigned long)((nowMs_ - missionStartMs_) / 1000));
    if (maze_.unexploredTotal())
      LOG("  warning: %u unexplored exit(s) can only be reached through a circle - ignored", maze_.unexploredTotal());
    if (maze_.finish() == NO_NODE) { fault(PSTR("whole maze explored but no finish circle was found")); return; }
    if (!computeRoute()) { fault(PSTR("no route from start to finish in the map")); return; }
    maze_.setComplete(true);                     // SHORTEST-PATH COMPUTED from the finished graph
    maze_.print();
    maze_.save();
    io.println(F("  (map saved to EEPROM)"));
    printRoute();
    setMission(Mission::RETURNING);
    if (cur_ == 0) { arrivedAtStart(); return; }
    LOG("  RETURNING to the start circle using the map");
    decideAtNode(departMask);
  }

  void arrivedAtStart() {
    motors_.brake();
    // First arrival after training with manual solving: stay put until the user presses 'g'. The robot faces
    // INTO the circle, so 'g' must do the circle U-turn (startSolve(true)): atStartFacingIn_ remembers that.
    // Later arrivals (runs_ > 0) are laps of a solving run already in progress: they carry on by themselves.
    if (!AUTO_SOLVE_AFTER_TRAINING && runs_ == 0) {
      atStartFacingIn_ = true;
      LOG("\n*** ON THE START CIRCLE - the map is complete. Press 'g' to solve (the robot waits) ***");
      setMission(Mission::NONE);
      enterMotion(Motion::STOPPED);
      return;
    }
    LOG("\n*** ON THE START CIRCLE - solving starts in %u ms ***", SOLVE_START_DELAY_MS);
    enterMotion(Motion::WAIT_SOLVE);
  }

  // fromArrival = the robot drove onto the start circle itself (it faces INTO the circle);
  // otherwise it was placed on it facing the exit line.
  void startSolve(bool fromArrival) {
    atStartFacingIn_ = false;
    if (!maze_.complete() || maze_.finish() == NO_NODE) {
      io.println(F("No complete map yet - train first (press 't')."));
      if (motion_ == Motion::WAIT_SOLVE) enterMotion(Motion::STOPPED);
      return;
    }
    if (!computeRoute()) { fault(PSTR("no route from start to finish")); return; }
    routeIdx_ = 0;
    setMission(Mission::SOLVING);
    missionStartMs_ = nowMs_;
    LOG("\n*** SOLVING: driving the shortest route (%u nodes) ***", routeLen_);
    printRoute();
    if (fromArrival) {
      cur_ = 0;
      executeExit(Dir(routeDir_[0]));            // circle -> U-turn in place onto the start line
    } else {
      placeOnStart();
      if (Dir(routeDir_[0]) != NORTH) { fault(PSTR("route leaves the start by an exit the robot is not facing")); return; }
      setTravel(0, NORTH);
      clearTicks_ = 0;
      enterMotion(Motion::LEAVE_START);
    }
  }

  // Reached the finish on a solving run and STOP_AT_FINISH is false: do not stop. Drive back to the start
  // with the normal RETURNING mission; arrivedAtStart() -> WAIT_SOLVE -> startSolve() then begins the next
  // run, so the robot keeps shuttling start <-> finish until the user sends 'x'.
  void nextLap(uint8_t departMask) {
    ++runs_;
    LOG("\n*** FINISH reached after %lu ms (run %u) - driving back to the start; keeps going until 'x' ***",
        (unsigned long)(nowMs_ - missionStartMs_), runs_);
    setMission(Mission::RETURNING);
    decideAtNode(departMask);                    // a circle can only be left the way the robot came in
  }

  void solveComplete() {
    motors_.brake();
    LOG("\n*** MAZE SOLVED: finish reached in %lu ms via the shortest route ***", (unsigned long)(nowMs_ - missionStartMs_));
    setMission(Mission::DONE);
    startArmed_ = false;                         // standing on black: lift before auto-start re-arms
    enterMotion(Motion::STOPPED);
  }

  // Shortest route start -> finish from the stored graph (NOT the exploration route).
  bool computeRoute() {
    uint32_t cost;
    const uint8_t t = maze_.plan(0, 0x0F, maze_.finish(), SHORTEST_BY_DISTANCE, routeNode_, routeDir_, routeLen_, &cost);
    routeCost_ = cost;
    return t != NO_NODE && routeLen_ >= 2;
  }

  void printRoute() {
    if (routeLen_ < 2) { io.println(F("no route computed yet")); return; }
    uint32_t mm = 0;
    for (uint8_t i = 0; i + 1 < routeLen_; ++i) mm += maze_.node(routeNode_[i]).len[routeDir_[i]];
    LOG("SHORTEST ROUTE (%s): %u edges, ~%lu mm estimated", SHORTEST_BY_DISTANCE ? "estimated distance" : "fewest edges",
        uint8_t(routeLen_ - 1), (unsigned long)mm);
    char line[100];
    uint8_t k = 0;
    for (uint8_t i = 0; i < routeLen_ && k < sizeof(line) - 8; ++i) {
      k += snprintf_P(line + k, sizeof(line) - k, PSTR("%u"), routeNode_[i]);
      if (i + 1 < routeLen_) k += snprintf_P(line + k, sizeof(line) - k, PSTR(" -%c-> "), dirChar(Dir(routeDir_[i])));
    }
    LOG("  nodes: %s", line);
    k = 0;                                       // turn sequence at the intermediate nodes (for BLE later)
    for (uint8_t i = 1; i + 1 < routeLen_ && k < sizeof(line) - 2; ++i)
      line[k++] = char(relMove(Dir(routeDir_[i - 1]), Dir(routeDir_[i])));
    line[k] = '\0';
    LOG("  moves at nodes: %s", k ? line : "(none)");
    if (APP_TELEMETRY) {                         // @R,node,dir,node,dir,...,node  (dir as N/E/S/W)
      io.print(F("@R"));
      for (uint8_t i = 0; i < routeLen_; ++i) {
        io.print(','); io.print(routeNode_[i]);
        if (i + 1 < routeLen_) { io.print(','); io.print(dirChar(Dir(routeDir_[i]))); }
      }
      io.println();
    }
    uint8_t n;                                   // for comparison: the fewest-edges route
    uint8_t p[MAX_NODES], pd[MAX_NODES];
    if (maze_.plan(0, 0x0F, maze_.finish(), !SHORTEST_BY_DISTANCE, p, pd, n, nullptr) != NO_NODE)
      LOG("  (the %s route has %u edges)", SHORTEST_BY_DISTANCE ? "fewest-edges" : "distance", uint8_t(n - 1));
  }

  // ------------------------------------------------- motion transitions -----
  void setTravel(uint8_t from, Dir d) {
    fromNode_ = from;
    fromDir_ = d;
    expectNode_ = maze_.node(from).nbr[d];
    if (APP_TELEMETRY)                           // @T,from,dir,expected (-1 = new edge)
      LOG("@T,%u,%u,%d", from, d, expectNode_ == NO_NODE ? -1 : int(expectNode_));
    edgeMm_ = 0;
  }

  // newEdge = leaving a node (reset the plain-line lock); false = resuming the same edge
  // after a recentring spin or an ignored glitch.
  void beginFollow(uint16_t cooldownMs = NODE_COOLDOWN_MS, bool newEdge = true) {
    pid_.reset();
    branchTicks_ = edgeTicks_ = 0;
    if (newEdge) plainTicks_ = 0;
    lineLost_ = false;
    lastLinePos_ = posFilt_ = 0;
    followCooldownMs_ = cooldownMs;
    enterMotion(Motion::FOLLOW_LINE);
  }

  // A spin stops as soon as the middle sensors touch the new line, i.e. ~0.3 quarter BEFORE the robot
  // is aligned: it still points a little short of the line, so the line lies on the side it spun
  // toward. If the bar loses the line before it has seen it again, that is where to look - spin back
  // toward it - instead of calling it a dead end (which sent the robot off in the wrong direction).
  void seedLineSide() { lastLinePos_ = 1.5f * turnDir_; }

  void beginApproach(bool left, bool right) {
    approachPos_ = posFilt_;                     // where the line was just before the junction
    leftTicks_  = left  ? NODE_CONFIRM_TICKS : 0;   // the follow state already saw it this long
    rightTicks_ = right ? NODE_CONFIRM_TICKS : 0;
    onBlack_ = false;
    clearTicks_ = straightTicks_ = 0;
    enterMotion(Motion::APPROACH_NODE);
  }

  bool edgeOverrun() {                           // missed a node? stop instead of wandering
    const float limit = expectNode_ != NO_NODE ? 2.0f * maze_.node(fromNode_).len[fromDir_] + 300.0f : float(MAX_EDGE_MM);
    if (edgeMm_ <= limit) return false;
    fault(expectNode_ != NO_NODE ? PSTR("drove far past the expected node") : PSTR("edge too long - no node found"));
    return true;
  }

  void fault(const char* reasonP) {              // reasonP is a PSTR
    motors_.brake();
    char b[64];
    strncpy_P(b, reasonP, sizeof b - 1);
    b[sizeof b - 1] = '\0';
    LOG("\n! FAULT: %s  (mission %s, at/after node %u)", b, missionName(mission_), cur_);
    if (APP_TELEMETRY) LOG("@F,%s", b);
    LOG("  Map kept. Place the robot on the START circle facing its line, then press 'r' to resume or 't' for a new map.");
    maze_.print();
    setMission(Mission::FAULT);
    startArmed_ = startHolding_ = false;
    enterMotion(Motion::STOPPED);
  }

  void stopByUser() {
    motors_.brake();
    io.println(F("Stop."));
    atStartFacingIn_ = false;
    setMission(Mission::NONE);
    startArmed_ = startHolding_ = false;
    enterMotion(Motion::STOPPED);
  }

  // ----------------------------------------------------------------- helpers --
  static Observation makeObs(bool l, bool s, bool r, bool circle, bool pre, Move m) {
    Observation o;
    o.left = l; o.straight = s; o.right = r; o.circle = circle; o.preTurned = pre; o.preMove = m;
    return o;
  }

  bool missionActive() const {
    return mission_ == Mission::EXPLORING || mission_ == Mission::BACKTRACKING ||
           mission_ == Mission::RETURNING || mission_ == Mission::SOLVING;
  }

  static const char* motionName(Motion m) {
    switch (m) {
      case Motion::IDLE: return "IDLE";               case Motion::SENSOR_MONITOR: return "SENSOR_MONITOR";
      case Motion::LEAVE_START: return "LEAVE_START"; case Motion::FOLLOW_LINE: return "FOLLOW_LINE";
      case Motion::APPROACH_NODE: return "APPROACH_NODE"; case Motion::TURNING: return "TURNING";
      case Motion::WAIT_SOLVE: return "WAIT_SOLVE";
      case Motion::STOPPED: return "STOPPED";
    }
    return "?";
  }
  static const char* missionName(Mission m) {
    switch (m) {
      case Mission::NONE: return "NONE";             case Mission::EXPLORING: return "EXPLORING";
      case Mission::BACKTRACKING: return "BACKTRACKING"; case Mission::RETURNING: return "RETURNING";
      case Mission::SOLVING: return "SOLVING";       case Mission::DONE: return "DONE";
      case Mission::FAULT: return "FAULT";
    }
    return "?";
  }

  void enterMotion(Motion s) {
    motion_ = s;
    stateSinceMs_ = nowMs_;
    segMm_ = 0;
    if (VERBOSE_MOTION || (s != Motion::FOLLOW_LINE && s != Motion::APPROACH_NODE && s != Motion::TURNING))
      LOG("[%lu ms] %s", (unsigned long)nowMs_, motionName(s));
  }

  void setMission(Mission m) {
    if (m == mission_) return;
    mission_ = m;
    LOG("[%lu ms] MISSION -> %s", (unsigned long)nowMs_, missionName(m));
  }

  uint32_t timeInState() const { return nowMs_ - stateSinceMs_; }

  bool checkAutoStart(const LineReading& r) {    // start when the bar is on black (disc) for START_HOLD_MS
    if (!AUTO_START_ON_CIRCLE) return false;
    // Re-arm only after ~100 ms of (mostly) white: one flickering sensor must not re-arm it.
    if (r.count() <= 2) { if (armTicks_ < 255) ++armTicks_; if (armTicks_ >= 25) startArmed_ = true; }
    else armTicks_ = 0;
    if (r.count() < 4) { if (r.count() <= 2) startHolding_ = false; return false; }   // 4 of 5 = on the disc
    if (!startArmed_) return false;              // e.g. still sitting on the finish circle
    if (!startHolding_) { startHolding_ = true; startHoldSinceMs_ = nowMs_; return false; }
    return nowMs_ - startHoldSinceMs_ >= START_HOLD_MS;
  }

  void updateLed() {        // fast = about to start, slow = waiting, very fast = fault, solid = running
    bool on = true;
    if (startHolding_)                                         on = (nowMs_ / 100) & 1;
    else if (mission_ == Mission::FAULT)                       on = (nowMs_ / 50) & 1;
    else if (motion_ == Motion::WAIT_SOLVE)                    on = (nowMs_ / 250) & 1;
    else if (motion_ == Motion::IDLE || motion_ == Motion::STOPPED) on = (nowMs_ / 500) & 1;
    digitalWrite(PIN_LED, on);
  }

  void handleSerial() {
    while (io.available() > 0) {
      const char c = char(tolower(io.read()));
      const bool busy = missionActive() || motion_ == Motion::WAIT_SOLVE;
      switch (c) {
        case 't': if (!busy) startTraining(true); break;
        case 'r': if (!busy) startTraining(maze_.count() <= 1); break;
        case 'g': if (!busy) startSolve(atStartFacingIn_); break;   // waiting on the circle after training: U-turn first
        case 'x': stopByUser(); break;
        case 's': if (!busy) enterMotion(motion_ == Motion::SENSOR_MONITOR ? Motion::IDLE : Motion::SENSOR_MONITOR); break;
        case 'm': if (!busy) runMotorTest(); break;
        case 'p': maze_.print(); break;
        case 'o': if (maze_.complete() && computeRoute()) printRoute(); else io.println(F("no complete map")); break;
        case 'w': if (maze_.complete()) { maze_.save(); io.println(F("map saved")); } else io.println(F("only complete maps are saved")); break;
        case 'l': if (!busy) { if (maze_.load()) LOG("map loaded (%u nodes, finish = node %u)", maze_.count(), maze_.finish());
                               else io.println(F("no valid map in EEPROM")); } break;
        case 'c': if (!busy) { maze_.reset(); setMission(Mission::NONE); io.println(F("map cleared")); } break;
        case 'h': case '?': printHelp(); break;
        default: break;                          // newlines etc.
      }
    }
  }

  // Bench test (blocking on purpose, robot is lifted): wheel directions, odometry, quarter turn.
  void runMotorTest() {
    const int16_t steps[][3] = {{SPEED_BASE, 0, 1000}, {0, SPEED_BASE, 1000},
                                {SPEED_BASE, SPEED_BASE, 1500}, {SPEED_TURN, -SPEED_TURN, int16_t(TURN_90_MS)},
                                {-SPEED_TURN, SPEED_TURN, int16_t(TURN_90_MS)}};
    io.println(F("\nMotor test (lift the robot or give it 80 cm): 1) left fwd 2) right fwd"));
    io.println(F("3) both fwd 1.5 s: measure mm   4) spin RIGHT TURN_90_MS: should be 90 deg   5) spin LEFT"));
    for (const auto& s : steps) { motors_.drive(s[0], s[1]); delay(s[2]); motors_.brake(); delay(400); }
    motors_.coast();
    LOG("ODOM_MM_PER_S_AT_255 = (step 3 mm) / 1.5 * 255 / %d     (now %d)", int(Motors::effective(SPEED_BASE)), int(ODOM_MM_PER_S_AT_255));
    LOG("quarter-turn estimate now %d ms", int(quarterMs_));
    lastTickUs_ = micros();
  }

  static void printHelp() {
    io.println(F("\nECNG 4504 maze robot - Phase 1 (explore -> map -> shortest path -> solve)"));
    io.println(F("  t train(new map)  r resume training  g solve  x stop  s sensors  m motor test"));
    io.println(F("  p map  o route  w save  l load  c clear  h help"));
    if (AUTO_START_ON_CIRCLE)
      LOG("Place the robot on the start circle facing its line: after %u ms it trains (or solves if a complete map exists).", START_HOLD_MS);
    else
      io.println(F("The robot only moves when told: place it on the start circle facing its line, then press t (train) or g (solve)."));
  }

  static const bool VERBOSE_MOTION = true;      // true = log every FOLLOW/APPROACH/TURNING entry

  // ------------------------------------------------------------------- data --
  Motors        motors_;
  PidController pid_;
  MazeMap       maze_;

  Motion   motion_ = Motion::IDLE;
  Mission  mission_ = Mission::NONE;
  uint32_t stateSinceMs_ = 0, nowMs_ = 0, lastTickUs_ = 0, missionStartMs_ = 0;
  float    stepMm_ = 0, segMm_ = 0;              // distance this tick / since entering the motion state

  // where we are in the graph
  uint8_t  cur_ = 0;                             // last node reached
  uint8_t  fromNode_ = 0, expectNode_ = NO_NODE; // edge being driven: from node, and expected end (NO_NODE = new edge)
  Dir      fromDir_ = NORTH;
  float    edgeMm_ = 0;                          // distance driven on the current edge
  uint8_t  pathNode_[MAX_NODES], pathDir_[MAX_NODES];                 // scratch plan
  uint8_t  routeNode_[MAX_NODES], routeDir_[MAX_NODES], routeLen_ = 0, routeIdx_ = 0;   // solving route
  uint32_t routeCost_ = 0;
  uint16_t runs_ = 0;                            // finished solving runs since the last training

  // FOLLOW_LINE
  float    lastLinePos_ = 0, posFilt_ = 0;   // posFilt_ = smoothed plain-line position
  uint8_t  branchTicks_ = 0, edgeTicks_ = 0, plainTicks_ = 0;
  bool     lineLost_ = false;
  uint32_t lineLostSinceMs_ = 0, lastLeftSeenMs_ = 0, lastRightSeenMs_ = 0;
  uint16_t followCooldownMs_ = NODE_COOLDOWN_MS;

  // LEAVE_START / APPROACH_NODE
  uint8_t  clearTicks_ = 0, straightTicks_ = 0;
  uint8_t  lastBits_ = 0;                        // the latest sensor reading (for log lines)
  uint8_t  leftTicks_ = 0, rightTicks_ = 0;
  bool     onBlack_ = false;
  uint32_t blackSinceMs_ = 0;
  float    approachPos_ = 0;

  // TURNING
  TurnKind  turnKind_ = TurnKind::NODE;
  TurnPhase turnPhase_ = TurnPhase::BRAKE_IN;
  uint32_t  turnPhaseSinceMs_ = 0;
  int8_t    turnDir_ = 0;                        // -1 left, +1 right
  uint8_t   turnQuarters_ = 1, turnLines_ = 1, lineCount_ = 0, blackTicks_ = 0, whiteTicks_ = 0;
  Dir       turnTarget_ = NORTH, turnStartHeading_ = NORTH;
  bool      edgeRecentre_ = false, searchKnownEdge_ = false;   // recentring spin / lost the line on a known edge
  bool      armed_ = false, searching_ = false, turnToUnexplored_ = false, replanAfterTurn_ = false, startOnLine_ = false;
  bool      skipFirst_ = false, straightExists_ = false;
  LineReading preBrakeReading_ = {0};
  uint32_t  startExitMs_ = 0, lastEntryMs_ = 0, lastSpinLogMs_ = 0;
  float     turnResultQ_ = 0, quarterMs_ = TURN_90_MS;

  // auto start
  bool     atStartFacingIn_ = false;             // waiting on the start circle after training, facing INTO it
  bool     startArmed_ = true, startHolding_ = false;
  uint8_t  armTicks_ = 0;
  uint32_t startHoldSinceMs_ = 0, lastMonitorMs_ = 0, lastTelemetryMs_ = 0;
};

// ============================= 9. ARDUINO ENTRY POINTS =========================
Robot robot;

void setup() { robot.begin(); }
void loop()  { robot.update(); }