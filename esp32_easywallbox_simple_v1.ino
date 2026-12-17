/*
 * CONTROLLER FIAT 500e + EASYWALLBOX — VERSIONE SEMPLIFICATA
 * File: esp32_easywallbox_simple_v1.ino
 *
 * - SoC iniziale e ritardo di avvio impostati con encoder
 * - Stima energia per arrivare al target dell'80%
 * - Conteggio avviato solo quando inizia la ricarica
 * - Energia letta dal campo AD 22 (0,1 kWh)
 * - Tempo stimato dalla potenza letta dal campo AD 11
 * - STOP automatico al raggiungimento dell'energia stimata
 * - Fine sessione dopo ACK STOP e conferma corrente a zero
 * - Spegnimento OLED dopo 180 secondi di inattività
 * - Nessuna gestione DPM/FPM
 *
 * I valori NET_BATTERY_KWH e AC_ENERGY_FACTOR possono essere
 * calibrati confrontando le stime con le sessioni reali.
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <NimBLEDevice.h>

#define FIRMWARE_VERSION "1.1.0-rc.1"

#define EWB_MAC_ADDR "60:a4:23:7c:af:b1"
#define EWB_BLE_PIN "9093"
#define EWB_PAIRING_CODE 1234UL

static NimBLEUUID serviceUUID("331a36f5-2459-45ea-9d95-6142f0c4b307");
static NimBLEUUID charWriteUUID("a9da6040-0823-4995-94ec-9ce41ca28833");
static NimBLEUUID charNotifyUUID("a73e9a10-628f-4494-a099-12efaf72258f");
static NimBLEUUID charStatusUUID("75a9f022-af03-4e41-b4bc-9de90a47d50b");

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define SCREEN_ADDRESS 0x3C
#define ENC_CLK 32
#define ENC_DT 33
#define ENC_SW 25

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

const float NET_BATTERY_KWH = 37.3f;
const int TARGET_SOC = 80;
const float AC_ENERGY_FACTOR = 0.98f;

const unsigned long AUTH_DELAY_MS = 8000UL;
const unsigned long AD_POLL_INTERVAL_MS = 10000UL;
const unsigned long STOP_CONFIRM_TIMEOUT_MS = 30000UL;
const unsigned long AD_FRESHNESS_TIMEOUT_MS = 2UL * AD_POLL_INTERVAL_MS;
const unsigned long BUTTON_DEBOUNCE_MS = 80UL;
const unsigned long DISPLAY_TIMEOUT_MS = 180000UL;
const uint8_t ZERO_CURRENT_CONFIRM_FRAMES = 2;
const uint16_t CHARGE_DELAY_STEP_MINUTES = 5;
const uint16_t CHARGE_DELAY_MAX_MINUTES = 240;

enum SystemState {
  STATE_SELECT_SOC,
  STATE_SELECT_DELAY,
  STATE_ARMED,
  STATE_CHARGING,
  STATE_STOPPING,
  STATE_COMPLETED,
  STATE_INTERRUPTED
};

SystemState currentState = STATE_SELECT_SOC;
int startSoC = 45;
uint16_t chargeDelayMinutes = 0;
int lastCLKState = HIGH;

bool buttonIsDown = false;
unsigned long buttonDownAt = 0;

float targetEnergyKwh = 0.0f;
float sessionStartKwh = -1.0f;
float deliveredKwh = 0.0f;
float wallboxSessionKwh = 0.0f;
float liveCurrentA = 0.0f;
float wallboxPowerKw = 0.0f;

bool hasEnergyData = false;
bool hasPowerData = false;
bool chargeWasObserved = false;
bool targetStopRequested = false;
bool stopAckReceived = false;
bool pendingStop = false;
uint8_t zeroCurrentFrames = 0;
unsigned long stopRequestedAt = 0;
unsigned long lastAdPollMillis = 0;
unsigned long lastReconnectAttempt = 0;
unsigned long lastValidAdFrameMillis = 0;

NimBLEClient* pClient = nullptr;
NimBLERemoteCharacteristic* pCharWrite = nullptr;
NimBLERemoteCharacteristic* pCharNotify = nullptr;
NimBLERemoteCharacteristic* pCharStatus = nullptr;

bool bleConnected = false;
bool bleAuthenticated = false;
bool screenNeedsUpdate = true;
bool displayIsOn = true;
String bleRxBuffer;
unsigned long lastDisplayActivityMillis = 0;

class WallboxClientCallbacks : public NimBLEClientCallbacks {
public:
  void onPassKeyEntry(NimBLEConnInfo& connInfo) override {
    NimBLEDevice::injectPassKey(connInfo, EWB_PAIRING_CODE);
  }
};

static WallboxClientCallbacks wallboxClientCallbacks;

String getCsvField(const String& data, int targetIndex) {
  int fieldIdx = 0;
  int startPos = 0;
  int len = data.length();
  for (int i = 0; i <= len; i++) {
    if (i == len || data.charAt(i) == ',') {
      if (fieldIdx == targetIndex) return data.substring(startPos, i);
      fieldIdx++;
      startPos = i + 1;
    }
  }
  return "";
}

bool isUnsignedInteger(const String& value) {
  if (value.length() == 0) return false;
  for (int i = 0; i < value.length(); i++) {
    if (!isDigit(value.charAt(i))) return false;
  }
  return true;
}

bool sendBLECommand(const String& cmd) {
  if (!bleConnected || pCharWrite == nullptr) {
    Serial.printf("[EWB TX] non inviato, BLE non connesso: %s\n", cmd.c_str());
    return false;
  }
  String fullCmd = cmd + "\n";
  bool ok = pCharWrite->writeValue((uint8_t*)fullCmd.c_str(), fullCmd.length(), false);
  if (!ok) ok = pCharWrite->writeValue((uint8_t*)fullCmd.c_str(), fullCmd.length(), true);
  Serial.printf("[EWB TX] %s -> %s\n", cmd.c_str(), ok ? "OK" : "ERR");
  return ok;
}

bool telemetryIsFresh() {
  return lastValidAdFrameMillis != 0 &&
         millis() - lastValidAdFrameMillis <= AD_FRESHNESS_TIMEOUT_MS;
}

float estimateRemainingHours(float energyKwh) {
  if (!hasPowerData || wallboxPowerKw <= 0.05f) return -1.0f;
  return energyKwh / wallboxPowerKw;
}

String formatDuration(float hours) {
  if (hours < 0.0f) return "N/D";
  unsigned long totalMinutes = (unsigned long)(hours * 60.0f + 0.5f);
  unsigned long h = totalMinutes / 60UL;
  unsigned long m = totalMinutes % 60UL;
  if (h == 0) return String(m) + " min";
  return String(h) + "h " + String(m) + "m";
}

void wakeDisplay() {
  lastDisplayActivityMillis = millis();
  if (!displayIsOn) {
    display.ssd1306_command(SSD1306_DISPLAYON);
    displayIsOn = true;
  }
  screenNeedsUpdate = true;
}

void beginSession() {
  if (currentState != STATE_SELECT_DELAY) return;
  if (!bleConnected || !bleAuthenticated || !telemetryIsFresh() || !hasEnergyData) {
    Serial.println("[SESSIONE] Conferma rifiutata: BLE o dati AD non disponibili");
    screenNeedsUpdate = true;
    return;
  }

  unsigned long delaySeconds = (unsigned long)chargeDelayMinutes * 60UL;
  String startCommand = String("$CMD,CHARGE,START,") + String(delaySeconds);
  if (!sendBLECommand(startCommand)) {
    Serial.println("[SESSIONE] Avvio non inviato: controlla la connessione BLE");
    screenNeedsUpdate = true;
    return;
  }

  float batteryEnergy = ((float)(TARGET_SOC - startSoC) / 100.0f) * NET_BATTERY_KWH;
  targetEnergyKwh = batteryEnergy * AC_ENERGY_FACTOR;
  deliveredKwh = 0.0f;
  sessionStartKwh = -1.0f;
  chargeWasObserved = false;
  targetStopRequested = false;
  stopAckReceived = false;
  pendingStop = false;
  zeroCurrentFrames = 0;
  currentState = STATE_ARMED;

  Serial.printf("[SESSIONE] Armata: SoC %d%%, target %.1f kWh, ritardo %u min (%lu s)\n",
                startSoC, targetEnergyKwh, chargeDelayMinutes, delaySeconds);
  screenNeedsUpdate = true;
}

void resetForNextSession() {
  currentState = STATE_SELECT_SOC;
  chargeDelayMinutes = 0;
  targetEnergyKwh = 0.0f;
  sessionStartKwh = -1.0f;
  deliveredKwh = 0.0f;
  chargeWasObserved = false;
  targetStopRequested = false;
  stopAckReceived = false;
  pendingStop = false;
  zeroCurrentFrames = 0;
  screenNeedsUpdate = true;
}

void requestStop(bool targetReached) {
  if (pendingStop || currentState == STATE_COMPLETED) return;
  if (!bleConnected || !bleAuthenticated) {
    Serial.println("[STOP] Non inviato: wallbox non autenticata");
    screenNeedsUpdate = true;
    return;
  }

  targetStopRequested = targetReached;
  stopAckReceived = false;
  pendingStop = true;
  zeroCurrentFrames = 0;
  stopRequestedAt = millis();

  if (!sendBLECommand("$CMD,CHARGE,STOP,0")) {
    pendingStop = false;
    currentState = STATE_INTERRUPTED;
  } else {
    currentState = STATE_STOPPING;
  }
  screenNeedsUpdate = true;
}

void finishStopIfConfirmed() {
  if (currentState != STATE_STOPPING || !pendingStop) return;
  if (!stopAckReceived || zeroCurrentFrames < ZERO_CURRENT_CONFIRM_FRAMES) return;

  pendingStop = false;
  currentState = STATE_COMPLETED;
  Serial.printf("[SESSIONE] Terminata: %.1f kWh ricaricati\n", deliveredKwh);
  screenNeedsUpdate = true;
}

void processWallboxLine(String resp) {
  resp.trim();
  if (resp.length() == 0) return;
  Serial.println("[EWB RX] " + resp);

  if (resp.indexOf("$CMD,CHARGE,STOP,OK") >= 0) {
    stopAckReceived = true;
    finishStopIfConfirmed();
  }

  if (resp.indexOf("$BLE,AUTH,OK") >= 0) {
    bleAuthenticated = true;
    lastAdPollMillis = millis() - AD_POLL_INTERVAL_MS;
  } else if (resp.indexOf("$BLE,AUTH,FAIL") >= 0 || resp.indexOf("$ERR,") >= 0) {
    bleAuthenticated = false;
  }

  if (!resp.startsWith("$DATA,READ,AD,")) return;

  String stateField = getCsvField(resp, 7);
  String currentField = getCsvField(resp, 10);
  String powerField = getCsvField(resp, 11);
  String energyField = getCsvField(resp, 22);

  if (!isUnsignedInteger(stateField) || !isUnsignedInteger(currentField)) return;

  int stateVal = stateField.toInt();
  lastValidAdFrameMillis = millis();
  liveCurrentA = currentField.toFloat() / 10.0f;

  if (isUnsignedInteger(energyField)) {
    wallboxSessionKwh = energyField.toFloat() / 10.0f;
    hasEnergyData = true;
  }
  if (isUnsignedInteger(powerField)) {
    wallboxPowerKw = powerField.toFloat() / 1000.0f;
    hasPowerData = wallboxPowerKw > 0.0f;
  } else {
    wallboxPowerKw = 0.0f;
    hasPowerData = false;
  }

  if (currentState == STATE_STOPPING) {
    if (liveCurrentA < 0.5f) {
      if (zeroCurrentFrames < ZERO_CURRENT_CONFIRM_FRAMES) zeroCurrentFrames++;
      finishStopIfConfirmed();
    } else {
      zeroCurrentFrames = 0;
    }
  // Stato 8: ricarica in corso secondo il protocollo usato dalla versione attuale.
  } else if (stateVal == 8) {
    if (currentState == STATE_ARMED && hasEnergyData) {
      currentState = STATE_CHARGING;
      chargeWasObserved = true;
      sessionStartKwh = wallboxSessionKwh;
      deliveredKwh = 0.0f;
      zeroCurrentFrames = 0;
      Serial.printf("[SESSIONE] Ricarica iniziata da %.1f kWh\n", sessionStartKwh);
    } else if (currentState == STATE_CHARGING && sessionStartKwh >= 0.0f && hasEnergyData) {
      deliveredKwh = wallboxSessionKwh - sessionStartKwh;
      if (deliveredKwh < 0.0f) {
        // Protezione nel caso il contatore della wallbox venga azzerato.
        deliveredKwh = wallboxSessionKwh;
        sessionStartKwh = 0.0f;
      }
    }
  } else if (currentState == STATE_CHARGING && chargeWasObserved) {
    if (liveCurrentA < 0.5f) {
      if (zeroCurrentFrames < ZERO_CURRENT_CONFIRM_FRAMES) zeroCurrentFrames++;
      if (zeroCurrentFrames >= ZERO_CURRENT_CONFIRM_FRAMES) {
        currentState = STATE_INTERRUPTED;
        Serial.println("[SESSIONE] Ricarica interrotta prima del target");
      }
    } else {
      zeroCurrentFrames = 0;
    }
  }

  if (currentState == STATE_CHARGING && hasEnergyData &&
      targetEnergyKwh > 0.0f && deliveredKwh >= targetEnergyKwh) {
    requestStop(true);
  }
  screenNeedsUpdate = true;
}

void notifyCallback(NimBLERemoteCharacteristic* characteristic, uint8_t* data,
                    size_t length, bool isNotify) {
  (void)characteristic;
  (void)isNotify;
  for (size_t i = 0; i < length; i++) {
    char c = (char)data[i];
    if (c == '\r') continue;
    if (c == '\n') {
      processWallboxLine(bleRxBuffer);
      bleRxBuffer = "";
    } else if (bleRxBuffer.length() < 512) {
      bleRxBuffer += c;
    }
  }
}

bool connectToWallbox() {
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setActiveScan(true);
  scan->setInterval(100);
  scan->setWindow(99);
  NimBLEScanResults results = scan->getResults(2000, false);
  const NimBLEAdvertisedDevice* target = nullptr;

  for (int i = 0; i < results.getCount(); i++) {
    const NimBLEAdvertisedDevice* dev = results.getDevice(i);
    String address = String(dev->getAddress().toString().c_str());
    address.toLowerCase();
    if (address == EWB_MAC_ADDR) {
      target = dev;
      break;
    }
  }

  if (target == nullptr) {
    scan->clearResults();
    return false;
  }

  if (pClient == nullptr) pClient = NimBLEDevice::createClient();
  pClient->setClientCallbacks(&wallboxClientCallbacks, false);
  if (!pClient->connect(target)) {
    scan->clearResults();
    bleConnected = false;
    bleAuthenticated = false;
    return false;
  }
  scan->clearResults();

  if (!pClient->secureConnection()) {
    pClient->disconnect();
    bleConnected = false;
    bleAuthenticated = false;
    return false;
  }

  NimBLERemoteService* service = pClient->getService(serviceUUID);
  if (service == nullptr) {
    pClient->disconnect();
    bleConnected = false;
    return false;
  }

  pCharWrite = service->getCharacteristic(charWriteUUID);
  pCharNotify = service->getCharacteristic(charNotifyUUID);
  pCharStatus = service->getCharacteristic(charStatusUUID);
  if (pCharWrite == nullptr) {
    pClient->disconnect();
    bleConnected = false;
    return false;
  }

  if (pCharNotify != nullptr && pCharNotify->canNotify()) {
    pCharNotify->subscribe(true, notifyCallback, true);
  }
  if (pCharStatus != nullptr && pCharStatus->canNotify()) {
    pCharStatus->subscribe(true, notifyCallback, true);
  }

  bleConnected = true;
  bleAuthenticated = false;
  bleRxBuffer = "";

  unsigned long waitStart = millis();
  while (millis() - waitStart < AUTH_DELAY_MS) delay(5);
  if (!pClient->isConnected()) {
    bleConnected = false;
    return false;
  }
  sendBLECommand(String("$BLE,AUTH,") + EWB_BLE_PIN);
  return true;
}

void drawHeader() {
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print(bleConnected ? (bleAuthenticated ? "BLE: OK" : "BLE: AUTH...") : "BLE: --");
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);
}

void drawSelectScreen() {
  drawHeader();
  display.setCursor(0, 14);
  display.print("Imposta SoC attuale");
  display.setCursor(0, 25);
  display.print("Fiat 500e");
  display.setTextSize(2);
  display.setCursor(0, 36);
  display.printf("%d%%", startSoC);
  display.setTextSize(1);
  display.setCursor(48, 42);
  display.print("premi ENTER");
  if (!bleAuthenticated) {
    display.setCursor(0, 56);
    display.print("In attesa wallbox BLE");
  }
}

void drawDelayScreen() {
  drawHeader();
  display.setCursor(0, 14);
  display.print("Ritardo ricarica?");
  display.setCursor(0, 26);
  display.print("Ruota per scegliere");
  display.setTextSize(2);
  display.setCursor(0, 36);
  display.printf("%02u:%02u",
                 (unsigned int)(chargeDelayMinutes / 60),
                 (unsigned int)(chargeDelayMinutes % 60));
  display.setTextSize(1);
  display.setCursor(74, 42);
  display.print("ENTER=OK");
  if (!bleAuthenticated) {
    display.setCursor(0, 56);
    display.print("In attesa wallbox BLE");
  }
}

void drawArmedScreen() {
  drawHeader();
  display.setCursor(0, 14);
  display.print("Ricarica armata");
  display.setCursor(0, 27);
  display.printf("Energia: %.1f kWh", targetEnergyKwh);
  float hours = estimateRemainingHours(targetEnergyKwh);
  display.setCursor(0, 40);
  display.printf("Stima: %s", formatDuration(hours).c_str());
  display.setCursor(0, 54);
  if (chargeDelayMinutes > 0) {
    display.printf("Ritardo: %02u:%02u",
                   (unsigned int)(chargeDelayMinutes / 60),
                   (unsigned int)(chargeDelayMinutes % 60));
  } else {
    display.print("In attesa dell'auto");
  }
}

void drawChargingScreen() {
  drawHeader();
  display.setCursor(0, 14);
  display.printf("Ricarica %.1f kW", wallboxPowerKw);
  display.setCursor(0, 26);
  display.printf("Caricati: %.1f/%.1f", deliveredKwh, targetEnergyKwh);

  float remaining = targetEnergyKwh - deliveredKwh;
  if (remaining < 0.0f) remaining = 0.0f;
  display.setCursor(0, 39);
  display.printf("Tempo: %s", formatDuration(estimateRemainingHours(remaining)).c_str());

  display.setCursor(0, 53);
  display.printf("Corrente: %.1f A", liveCurrentA);
}

void drawStoppingScreen() {
  drawHeader();
  display.setCursor(0, 15);
  display.print("STOP inviato");
  display.setCursor(0, 28);
  display.print(stopAckReceived ? "Comando confermato" : "Attendo ACK wallbox");
  display.setCursor(0, 41);
  display.printf("Verifica corrente: %.1f A", liveCurrentA);
  display.setCursor(0, 55);
  display.printf("Ricaricati %.1f kWh", deliveredKwh);
}

void drawCompletedScreen() {
  drawHeader();
  display.setCursor(0, 15);
  display.print("Sessione terminata");
  display.setCursor(0, 30);
  display.printf("Ricaricati %.1f kWh", deliveredKwh);
  display.setCursor(0, 48);
  display.print("Premi per ripartire");
}

void drawInterruptedScreen() {
  drawHeader();
  display.setCursor(0, 15);
  display.print("Ricarica interrotta");
  display.setCursor(0, 30);
  display.printf("Ricaricati %.1f kWh", deliveredKwh);
  display.setCursor(0, 48);
  display.print("Premi per nuova sessione");
}

void updateDisplay() {
  if (!displayIsOn) {
    screenNeedsUpdate = false;
    return;
  }

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setTextWrap(false);

  switch (currentState) {
    case STATE_SELECT_SOC: drawSelectScreen(); break;
    case STATE_SELECT_DELAY: drawDelayScreen(); break;
    case STATE_ARMED: drawArmedScreen(); break;
    case STATE_CHARGING: drawChargingScreen(); break;
    case STATE_STOPPING: drawStoppingScreen(); break;
    case STATE_COMPLETED: drawCompletedScreen(); break;
    case STATE_INTERRUPTED: drawInterruptedScreen(); break;
  }
  display.display();
  screenNeedsUpdate = false;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.printf("Firmware EasyWallbox semplice v%s\n", FIRMWARE_VERSION);

  pinMode(ENC_CLK, INPUT_PULLUP);
  pinMode(ENC_DT, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);
  lastCLKState = digitalRead(ENC_CLK);

  Wire.begin(21, 22);
  if (!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
    Serial.println("[OLED] Errore inizializzazione");
  }
  display.clearDisplay();
  display.display();

  NimBLEDevice::init("ESP32_500e_Controller");
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);
  NimBLEDevice::setSecurityAuth(true, true, true);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_KEYBOARD_ONLY);

  updateDisplay();
  lastDisplayActivityMillis = millis();
}

void loop() {
  unsigned long now = millis();

  if (displayIsOn && now - lastDisplayActivityMillis >= DISPLAY_TIMEOUT_MS) {
    display.ssd1306_command(SSD1306_DISPLAYOFF);
    displayIsOn = false;
  }

  if (pendingStop && now - stopRequestedAt > STOP_CONFIRM_TIMEOUT_MS) {
    pendingStop = false;
    currentState = STATE_INTERRUPTED;
    Serial.println("[SESSIONE] Timeout conferma STOP; controlla la wallbox");
    screenNeedsUpdate = true;
  }

  int currentCLK = digitalRead(ENC_CLK);
  if (currentCLK != lastCLKState && currentCLK == LOW) {
    wakeDisplay();
    if (currentState == STATE_SELECT_SOC) {
      startSoC += (digitalRead(ENC_DT) != currentCLK) ? 1 : -1;
      startSoC = constrain(startSoC, 5, TARGET_SOC - 1);
      screenNeedsUpdate = true;
    } else if (currentState == STATE_SELECT_DELAY) {
      int nextDelay = (int)chargeDelayMinutes +
                      ((digitalRead(ENC_DT) != currentCLK)
                           ? CHARGE_DELAY_STEP_MINUTES
                           : -(int)CHARGE_DELAY_STEP_MINUTES);
      chargeDelayMinutes = (uint16_t)constrain(
          nextDelay, 0, (int)CHARGE_DELAY_MAX_MINUTES);
      screenNeedsUpdate = true;
    }
  }
  lastCLKState = currentCLK;

  bool buttonReading = digitalRead(ENC_SW) == LOW;
  if (buttonReading && !buttonIsDown) {
    buttonIsDown = true;
    buttonDownAt = now;
    wakeDisplay();
  } else if (!buttonReading && buttonIsDown) {
    buttonIsDown = false;

    if (now - buttonDownAt >= BUTTON_DEBOUNCE_MS) {
      if (currentState == STATE_SELECT_SOC) {
        currentState = STATE_SELECT_DELAY;
        chargeDelayMinutes = 0;
        screenNeedsUpdate = true;
      } else if (currentState == STATE_SELECT_DELAY) {
        beginSession();
      } else if (currentState == STATE_ARMED) {
        resetForNextSession();
      } else if (currentState == STATE_CHARGING) {
        requestStop(false);
      } else if (currentState == STATE_COMPLETED || currentState == STATE_INTERRUPTED) {
        resetForNextSession();
      }
    }
  }

  if (pClient == nullptr || !pClient->isConnected()) {
    if (bleConnected) {
      bleConnected = false;
      bleAuthenticated = false;
      pCharWrite = nullptr;
      pCharNotify = nullptr;
      pCharStatus = nullptr;
      screenNeedsUpdate = true;
    }
    if (now - lastReconnectAttempt > 7000UL) {
      lastReconnectAttempt = now;
      connectToWallbox();
      screenNeedsUpdate = true;
    }
  }

  if (bleConnected && bleAuthenticated && now - lastAdPollMillis >= AD_POLL_INTERVAL_MS) {
    lastAdPollMillis = now;
    sendBLECommand("$DATA,READ,AD");
  }

  if (screenNeedsUpdate) updateDisplay();
}
