// =============================================================================
//  ESP32_BLE_Bridge.ino - wireless link between the maze robot (Arduino Mega) and the PC viewer
//
//  The ESP32 is a transparent bridge:   Mega Serial1 (115200)  <-->  ESP32 UART  <-->  BLE  <-->  PC
//  It advertises as "MazeRobot" with the Nordic UART service, which maze_viewer.py (BLE mode) uses.
//  The Mega sketch needs NO change: it already mirrors everything to Serial1 at 115200 (BT_BAUD).
//
//  Wiring (classic ESP32 dev board; for an ESP32-S3 / C3 change PIN_RX / PIN_TX below):
//
//      Mega pin 18 (TX1) --[10k]--+-- ESP32 GPIO16 (RX2)        <- 5 V -> 3.3 V divider, REQUIRED
//                                 |
//                               [20k]
//                                 |
//                                GND
//      Mega pin 19 (RX1) <-------------- ESP32 GPIO17 (TX2)    (3.3 V into the Mega is fine, direct wire)
//      Mega GND ---------------------- ESP32 GND               (common ground, REQUIRED)
//      ESP32 power: its own USB cable for now (later: its own battery, see the notes in the chat)
//
//  Arduino IDE: install "esp32 by Espressif Systems" in the Boards Manager, choose the board
//  "ESP32 Dev Module", upload. The USB Serial Monitor (115200) shows connect / disconnect messages.
//
//  Only ONE device can be connected at a time: close phone BLE apps before using the viewer.
// =============================================================================
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ---- settings
const char*    BLE_NAME  = "MazeRobot";   // must match BLE_NAME in maze_viewer.py
const int      PIN_RX    = 16;            // ESP32 receives here  <- Mega TX1 (through the divider)
const int      PIN_TX    = 17;            // ESP32 sends from here -> Mega RX1
const uint32_t UART_BAUD = 115200;        // must equal BT_BAUD in MazeRobot_Phase1.ino
const size_t   CHUNK     = 20;            // bytes per BLE notification (safe for every BLE version)
const uint32_t PACE_MS   = 10;            // minimum gap between notifications (20 B / 10 ms = 2 KB/s)
const size_t   BUF_SIZE  = 8192;          // holds a whole map printout while it trickles out

// Nordic UART service
#define NUS_SERVICE "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_RX      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"   // PC -> robot (write)
#define NUS_TX      "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"   // robot -> PC (notify)

BLECharacteristic* txChar = nullptr;
volatile bool      connected = false;
volatile bool      needAdvertise = false;
volatile uint32_t  disconnectedAtMs = 0;

static uint8_t buf[BUF_SIZE];             // ring buffer: Mega -> PC
static size_t  head = 0, tail = 0;
static uint32_t lastSendMs = 0;
static uint32_t rxTotal = 0, txTotal = 0, lastReportMs = 0;   // debug counters (bytes)

class ServerCb : public BLEServerCallbacks {
  void onConnect(BLEServer*) override {
    connected = true;
    Serial.println("BLE: PC connected");
  }
  void onDisconnect(BLEServer*) override {
    connected = false;
    needAdvertise = true;                 // start advertising again from loop()
    disconnectedAtMs = millis();
    Serial.println("BLE: PC disconnected");
  }
};

class RxCb : public BLECharacteristicCallbacks {   // bytes written by the PC -> straight to the Mega
  void onWrite(BLECharacteristic* c) override {
    auto v = c->getValue();
    for (size_t i = 0; i < v.length(); ++i) Serial2.write((uint8_t)v[i]);
  }
};

void setup() {
  Serial.begin(115200);                   // USB debug only
  Serial2.begin(UART_BAUD, SERIAL_8N1, PIN_RX, PIN_TX);

  BLEDevice::init(BLE_NAME);
  BLEServer* server = BLEDevice::createServer();
  server->setCallbacks(new ServerCb());

  BLEService* svc = server->createService(NUS_SERVICE);
  txChar = svc->createCharacteristic(NUS_TX, BLECharacteristic::PROPERTY_NOTIFY);
  txChar->addDescriptor(new BLE2902());
  BLECharacteristic* rxChar = svc->createCharacteristic(
      NUS_RX, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rxChar->setCallbacks(new RxCb());
  svc->start();

  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(NUS_SERVICE);
  adv->setScanResponse(true);             // the 128-bit UUID leaves no room for the name in the main packet
  BLEDevice::startAdvertising();
  Serial.printf("BLE bridge ready: advertising as \"%s\", UART %lu baud on GPIO%d (RX) / GPIO%d (TX)\n",
                BLE_NAME, (unsigned long)UART_BAUD, PIN_RX, PIN_TX);
}

void loop() {
  // 1) Mega -> ring buffer. Always drained so the UART never overflows; if the buffer is full the
  //    newest byte is dropped (the viewer skips a garbled line, and @P poses repeat 10x a second).
  while (Serial2.available()) {
    const uint8_t b = (uint8_t)Serial2.read();
    const size_t nx = (head + 1) % BUF_SIZE;
    if (nx != tail) { buf[head] = b; head = nx; }
    ++rxTotal;
  }

  if (millis() - lastReportMs >= 1000) {   // USB Serial Monitor: is the Mega talking? is BLE carrying it?
    lastReportMs = millis();
    Serial.printf("from Mega: %lu bytes | sent over BLE: %lu bytes | PC connected: %s\n",
                  (unsigned long)rxTotal, (unsigned long)txTotal, connected ? "yes" : "no");
  }

  if (connected) {
    // 2) ring buffer -> BLE notifications, paced so the stack is never flooded
    if (head != tail && millis() - lastSendMs >= PACE_MS) {
      uint8_t chunk[CHUNK];
      size_t n = 0;
      while (n < CHUNK && head != tail) { chunk[n++] = buf[tail]; tail = (tail + 1) % BUF_SIZE; }
      txChar->setValue(chunk, n);
      txChar->notify();
      txTotal += n;
      lastSendMs = millis();
    }
  } else {
    head = tail = 0;                      // nobody listening: do not keep stale data
    if (needAdvertise && millis() - disconnectedAtMs > 300) {
      needAdvertise = false;
      BLEDevice::startAdvertising();      // let the PC (or a reconnect) find us again
      Serial.println("BLE: advertising again");
    }
  }
}
