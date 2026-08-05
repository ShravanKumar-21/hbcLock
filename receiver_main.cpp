#include <Arduino.h>
#include <NimBLEDevice.h>

// ─────────────────────────────────────────────
// BLE UUIDs — must match transmitter exactly
// ─────────────────────────────────────────────
#define SERVICE_UUID        "12345678-1234-1234-1234-123456789abc"
#define CHARACTERISTIC_UUID "abcd1234-ab12-cd34-ef56-abcdef123456"
#define TARGET_DEVICE_NAME  "hbcLock-TX"

// ─────────────────────────────────────────────
// SERIAL ROUTING
//   Serial  (USB)        → BINARY encrypted ECG ONLY  → serial_rx.py
//   Serial1 (GPIO17 TX)  → ASCII debug logs           → optional adapter
//
// Keeping the two streams on separate UARTs prevents
// debug text from corrupting the binary ECG byte stream.
// ─────────────────────────────────────────────
#define DBG_TX_PIN   17        // GPIO17 → USB-serial adapter RX (debug only)
#define DBG_BAUD     115200
#define DBG          Serial1   // alias for all debug prints

// ─────────────────────────────────────────────
// GLOBALS
// ─────────────────────────────────────────────
static NimBLEClient* pClient       = nullptr;
static NimBLEAddress targetAddress = NimBLEAddress("");  // copy — safe after scan stops
volatile bool        connected     = false;
volatile bool        doConnect     = false;
volatile bool        doScan        = false;

// ─────────────────────────────────────────────
// NOTIFY CALLBACK
// Writes raw encrypted ECG bytes to USB Serial.
// NOTHING else is ever written to Serial — keeps
// the stream pure binary for serial_rx.py.
// ─────────────────────────────────────────────
void notifyCallback(
  NimBLERemoteCharacteristic* pChar,
  uint8_t* pData,
  size_t   length,
  bool     isNotify)
{
  Serial.write(pData, length);   // BINARY ONLY — do not print here
}

// ─────────────────────────────────────────────
// CLIENT CALLBACKS
// ─────────────────────────────────────────────
class ClientCallbacks : public NimBLEClientCallbacks {

  void onConnect(NimBLEClient* pC) override {
    pC->updateConnParams(12, 12, 0, 200);
    DBG.println("[BLE] onConnect — params updated");
  }

  void onDisconnect(NimBLEClient* pC) override {
    DBG.println("[BLE] Disconnected — scheduling rescan");
    connected = false;
    NimBLEDevice::deleteClient(pC);
    pClient = nullptr;
    doScan  = true;
  }

  bool onConnParamsUpdateRequest(
    NimBLEClient* pC,
    const ble_gap_upd_params* params) override
  {
    return true;
  }
};

// ─────────────────────────────────────────────
// SCAN CALLBACKS
// Copies the BLE address instead of holding a
// raw pointer (which dangles once scan frees results)
// ─────────────────────────────────────────────
class ScanCallbacks : public NimBLEAdvertisedDeviceCallbacks {
  void onResult(NimBLEAdvertisedDevice* advertisedDevice) override {
    if (advertisedDevice->getName() == TARGET_DEVICE_NAME) {
      DBG.printf("[SCAN] Found hbcLock-TX at %s — stopping scan\n",
                 advertisedDevice->getAddress().toString().c_str());

      targetAddress = advertisedDevice->getAddress();
      NimBLEDevice::getScan()->stop();
      doConnect = true;
    }
  }
};

// ─────────────────────────────────────────────
// HELPER — start or restart scan
// ─────────────────────────────────────────────
static void startScan() {
  DBG.println("[SCAN] Starting scan for hbcLock-TX...");
  NimBLEScan* pScan = NimBLEDevice::getScan();
  pScan->setActiveScan(true);
  pScan->setInterval(45);
  pScan->setWindow(15);
  pScan->start(0);   // 0 = scan indefinitely
}

// ─────────────────────────────────────────────
// CONNECT FUNCTION
// ─────────────────────────────────────────────
bool connectToTransmitter() {
  DBG.printf("[BLE] Connecting to %s ...\n",
             targetAddress.toString().c_str());

  pClient = NimBLEDevice::createClient();
  pClient->setClientCallbacks(new ClientCallbacks(), false);
  pClient->setConnectTimeout(10);

  if (!pClient->connect(targetAddress)) {
    DBG.println("[BLE] Connection FAILED");
    NimBLEDevice::deleteClient(pClient);
    pClient = nullptr;
    return false;
  }
  DBG.println("[BLE] Connected!");

  NimBLERemoteService* pService = pClient->getService(SERVICE_UUID);
  if (pService == nullptr) {
    DBG.println("[BLE] Service NOT found");
    NimBLEDevice::deleteClient(pClient);
    pClient = nullptr;
    return false;
  }
  DBG.println("[BLE] Service found");

  NimBLERemoteCharacteristic* pChar =
    pService->getCharacteristic(CHARACTERISTIC_UUID);
  if (pChar == nullptr) {
    DBG.println("[BLE] Characteristic NOT found");
    NimBLEDevice::deleteClient(pClient);
    pClient = nullptr;
    return false;
  }
  DBG.println("[BLE] Characteristic found");

  if (!pChar->canNotify()) {
    DBG.println("[BLE] Characteristic cannot notify!");
    NimBLEDevice::deleteClient(pClient);
    pClient = nullptr;
    return false;
  }

  if (!pChar->subscribe(true, notifyCallback, true)) {
    DBG.println("[BLE] Subscribe FAILED");
    NimBLEDevice::deleteClient(pClient);
    pClient = nullptr;
    return false;
  }

  DBG.println("[BLE] Subscribed — receiving encrypted ECG");
  return true;
}

// ─────────────────────────────────────────────
// SETUP
// ─────────────────────────────────────────────
void setup() {
  // USB Serial → laptop: BINARY encrypted ECG ONLY (serial_rx.py reads this)
  Serial.begin(921600);

  // Second UART → debug logs only. TX on GPIO17, RX unused (-1).
  Serial1.begin(DBG_BAUD, SERIAL_8N1, -1, DBG_TX_PIN);

  delay(500);
  DBG.println("\n=== hbcLock RECEIVER ===");
  DBG.println("[INFO] USB Serial = binary ECG, GPIO17 = debug");

  NimBLEDevice::init("hbcLock-RX");
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);

  NimBLEScan* pScan = NimBLEDevice::getScan();
  pScan->setAdvertisedDeviceCallbacks(new ScanCallbacks());

  startScan();
}

// ─────────────────────────────────────────────
// LOOP — callbacks only set flags; all action here
// ─────────────────────────────────────────────
void loop() {

  if (doConnect) {
    doConnect = false;
    connected = connectToTransmitter();
    if (!connected) {
      DBG.println("[BLE] Connect failed — rescanning");
      doScan = true;
    }
  }

  if (doScan) {
    doScan = false;
    startScan();
  }

  delay(100);
}
