#include <Arduino.h>
#include <NimBLEDevice.h>

// ─────────────────────────────────────────────
// PIN DEFINITIONS
// ─────────────────────────────────────────────
#define ECG_PIN       34    // AD8232 OUTPUT
#define LO_PLUS       32    // AD8232 LO+
#define LO_MINUS      33    // AD8232 LO-
#define OOK_PIN       25    // HBC electrode
#define LED_PIN       2     // onboard LED — mirrors OOK state

// ─────────────────────────────────────────────
// HBC / OOK SETTINGS
// ─────────────────────────────────────────────
#define CARRIER_FREQ    50000
#define LEDC_CHANNEL    0
#define LEDC_RESOLUTION 8

// Baud rate for OOK key transmission.
// ets_delay_us() is inaccurate on ESP32 FreeRTOS (~5x too fast).
// Use vTaskDelay(pdMS_TO_TICKS(BIT_MS)) instead — FreeRTOS tick
// is hardware-accurate to 1ms resolution.
// 2ms/bit = 500 baud. Python demodulate_key.py must use HBC_BAUD=500.
#define BIT_MS   2                        // ms per OOK bit — DO NOT change
                                          // without updating HBC_BAUD in Python

// ─────────────────────────────────────────────
// ENCRYPTION KEY + FRAMING
// ─────────────────────────────────────────────
#define KEY_BYTE   0xA7    // XOR encryption key
#define SYNC_BYTE  0xAA    // 10101010 — sync pattern

// ─────────────────────────────────────────────
// BLE UUIDs
// ─────────────────────────────────────────────
#define SERVICE_UUID        "12345678-1234-1234-1234-123456789abc"
#define CHARACTERISTIC_UUID "abcd1234-ab12-cd34-ef56-abcdef123456"

// ─────────────────────────────────────────────
// GLOBALS
// ─────────────────────────────────────────────
QueueHandle_t         ecgQueue;
NimBLECharacteristic* pCharacteristic = nullptr;
volatile bool         deviceConnected = false;
hw_timer_t*           sampleTimer     = nullptr;
volatile bool         doSample        = false;

// ─────────────────────────────────────────────
// BLE SERVER CALLBACKS
// ─────────────────────────────────────────────
class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* pServer) override {
    deviceConnected = true;
    Serial.println("[BLE] Client connected");
  }
  void onDisconnect(NimBLEServer* pServer) override {
    deviceConnected = false;
    NimBLEDevice::startAdvertising();
    Serial.println("[BLE] Disconnected — advertising restarted");
  }
};

// ─────────────────────────────────────────────
// TIMER ISR — sets flag only, never blocks
// ─────────────────────────────────────────────
void IRAM_ATTR onSampleTimer() {
  doSample = true;
}

// ─────────────────────────────────────────────
// OOK BIT — uses vTaskDelay for accurate timing
// vTaskDelay(pdMS_TO_TICKS(2)) = exactly 2ms per bit
// = 500 baud — matches HBC_BAUD=500 in Python
// ─────────────────────────────────────────────
void sendBit(uint8_t bit) {
  ledcWrite(LEDC_CHANNEL, bit ? 128 : 0);
  digitalWrite(LED_PIN, bit);
  vTaskDelay(pdMS_TO_TICKS(BIT_MS));   // accurate 2ms delay via FreeRTOS
}

void ookSendByte(uint8_t data) {
  sendBit(0);                          // start bit — carrier OFF
  for (int i = 0; i < 8; i++) {
    sendBit((data >> i) & 1);          // 8 data bits, LSB first
  }
  sendBit(1);                          // stop bit  — carrier ON
}

// ─────────────────────────────────────────────
// OOK PACKET — [SYNC][SYNC][KEY][KEY]
// Total: 4 bytes × 10 bits × 2ms = 80ms per packet
// + 50ms idle gap = 130ms per packet = ~7.7 packets/sec
// ─────────────────────────────────────────────
void ookSendPacket() {
  ookSendByte(SYNC_BYTE);   // 0xAA
  ookSendByte(SYNC_BYTE);   // 0xAA
  ookSendByte(KEY_BYTE);    // 0xA7
  ookSendByte(KEY_BYTE);    // 0xA7

  // Idle gap — carrier ON, feeds watchdog
  ledcWrite(LEDC_CHANNEL, 128);
  digitalWrite(LED_PIN, HIGH);
  vTaskDelay(pdMS_TO_TICKS(50));
}

// ─────────────────────────────────────────────
// HBC TASK — Core 1
// ─────────────────────────────────────────────
void hbcTask(void* param) {
  Serial.println("[HBC] Task started on Core 1");
  while (true) {
    // Check for ECG sample flag before each packet
    // (packet takes 80ms — check at start of each)
    if (doSample) {
      doSample = false;
      uint8_t raw = 0;
      if (!digitalRead(LO_PLUS) && !digitalRead(LO_MINUS)) {
        raw = (uint8_t)(analogRead(ECG_PIN) >> 4);
      }
      uint8_t encrypted = raw ^ KEY_BYTE;
      xQueueSend(ecgQueue, &encrypted, 0);
    }
    ookSendPacket();
  }
}

// ─────────────────────────────────────────────
// BLE TASK — Core 0
// ─────────────────────────────────────────────
void bleTask(void* param) {
  Serial.println("[BLE] Task started on Core 0");
  uint8_t buffer[20];
  uint8_t idx = 0;

  while (true) {
    uint8_t sample;
    if (xQueueReceive(ecgQueue, &sample, pdMS_TO_TICKS(100))) {
      buffer[idx++] = sample;
      if (idx >= 20) {
        if (deviceConnected && pCharacteristic) {
          pCharacteristic->setValue(buffer, idx);
          pCharacteristic->notify();
        }
        idx = 0;
      }
    } else {
      if (idx > 0 && deviceConnected && pCharacteristic) {
        pCharacteristic->setValue(buffer, idx);
        pCharacteristic->notify();
        idx = 0;
      }
    }
  }
}

// ─────────────────────────────────────────────
// SETUP
// ─────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  Serial.println("\n=== hbcLock TRANSMITTER v4 ===");

  // ADC
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  pinMode(LO_PLUS,  INPUT);
  pinMode(LO_MINUS, INPUT);
  pinMode(LED_PIN,  OUTPUT);
  Serial.println("[ADC] GPIO34, 12-bit, 11dB");

  // OOK carrier
  ledcSetup(LEDC_CHANNEL, CARRIER_FREQ, LEDC_RESOLUTION);
  ledcAttachPin(OOK_PIN, LEDC_CHANNEL);
  ledcWrite(LEDC_CHANNEL, 128);   // idle — carrier ON
  Serial.printf("[OOK] %d Hz carrier on GPIO%d\n", CARRIER_FREQ, OOK_PIN);
  Serial.printf("[OOK] %d ms/bit = %d baud\n", BIT_MS, 1000/BIT_MS);
  Serial.printf("[OOK] Packet: [0x%02X][0x%02X][0x%02X][0x%02X]\n",
                SYNC_BYTE, SYNC_BYTE, KEY_BYTE, KEY_BYTE);

  // Queue
  ecgQueue = xQueueCreate(128, sizeof(uint8_t));
  if (!ecgQueue) {
    Serial.println("[ERROR] Queue creation failed!");
    while (true) {}
  }

  // BLE
  NimBLEDevice::init("hbcLock-TX");
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);
  NimBLEServer* pServer = NimBLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());
  NimBLEService* pService = pServer->createService(SERVICE_UUID);
  pCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID, NIMBLE_PROPERTY::NOTIFY);
  pService->start();
  NimBLEDevice::startAdvertising();
  Serial.println("[BLE] Advertising as 'hbcLock-TX'");

  // 500 Hz ECG sample timer
  sampleTimer = timerBegin(0, 80, true);
  timerAttachInterrupt(sampleTimer, &onSampleTimer, true);
  timerAlarmWrite(sampleTimer, 2000, true);   // 2ms = 500Hz
  timerAlarmEnable(sampleTimer);
  Serial.println("[TIMER] 500 Hz ECG sampling armed");

  // Tasks
  xTaskCreatePinnedToCore(hbcTask, "HBC_TX", 4096, nullptr, 2, nullptr, 1);
  xTaskCreatePinnedToCore(bleTask, "BLE_TX", 4096, nullptr, 1, nullptr, 0);

  Serial.println("[BOOT] Setup complete — running");
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}