#include "fm7_bluetooth.h"
#include "fm7_sync_protocol.h"

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <esp_random.h>
#include <nvs.h>

namespace {
constexpr char kServiceUuid[] = "f7310001-6f7a-4be6-b612-6f7c66540001";
constexpr char kRequestUuid[] = "f7310002-6f7a-4be6-b612-6f7c66540001";
constexpr char kDataUuid[] = "f7310003-6f7a-4be6-b612-6f7c66540001";
constexpr uint32_t kCheckIntervalMs = 30000;
constexpr uint32_t kRetryIntervalMs = 5000;
constexpr size_t kMaxPeers = 15;

struct Peer {
  uint8_t group;
  uint8_t type;
  uint8_t address[6];
};

struct Request {
  uint16_t connection = BLE_HS_CONN_HANDLE_NONE;
  uint16_t offset = 0;
};

SemaphoreHandle_t mutex;
QueueHandle_t peerQueue;
Fm7BluetoothStatus status{};
Fm7ProgramTables published{};
Fm7ProgramTables received{};
uint32_t publishedHash;
uint32_t generation;
uint32_t enteredPin;
bool pinSubmitted;
bool pendingUpdate;
bool publishedValid;
uint8_t forgetGroups;
uint8_t activeRadioMode = UINT8_MAX;
Peer knownPeers[kMaxPeers]{};
uint8_t knownPeerCount;
NimBLEServer *server;
NimBLECharacteristic *dataCharacteristic;
Request requests[CONFIG_BT_NIMBLE_MAX_CONNECTIONS];
char deviceSuffix[7];

void lock() { xSemaphoreTake(mutex, portMAX_DELAY); }
void unlock() { xSemaphoreGive(mutex); }

bool samePeer(const Peer &peer, uint8_t group, const NimBLEAddress &address) {
  return peer.group == group && peer.type == address.getType() &&
         memcmp(peer.address, address.getNative(), sizeof(peer.address)) == 0;
}

void refreshPeersLocked() {
  status.betaCount = 0;
  for (size_t i = 0; i < kMaxPeers; ++i) status.betas[i][0] = '\0';
  if (status.mode < 6) return;
  const uint8_t group = status.mode - 5;
  for (uint8_t i = 0; i < knownPeerCount; ++i) {
    if (knownPeers[i].group != group) continue;
    if (status.betaCount < kMaxPeers) {
      const Peer &peer = knownPeers[i];
      fm7BluetoothFormatPeer(status.betas[status.betaCount], sizeof(status.betas[0]), 'b',
                             group, peer.address);
    }
    ++status.betaCount;
  }
}

bool loadKnownPeers() {
  nvs_handle_t nvs;
  esp_err_t err = nvs_open("fm7-hmi", NVS_READONLY, &nvs);
  if (err == ESP_ERR_NVS_NOT_FOUND) return true;
  if (err != ESP_OK) {
    Serial.printf("Bluetooth peer list open failed: %s\n", esp_err_to_name(err));
    return false;
  }
  Peer records[kMaxPeers]{};
  size_t length = sizeof(records);
  err = nvs_get_blob(nvs, "bt-betas-v1", records, &length);
  nvs_close(nvs);
  if (err == ESP_ERR_NVS_NOT_FOUND) return true;
  if (err != ESP_OK || length % sizeof(Peer) != 0 || length > sizeof(records)) {
    Serial.printf("Bluetooth peer list load failed: %s\n",
                  esp_err_to_name(err == ESP_OK ? ESP_ERR_INVALID_SIZE : err));
    return false;
  }
  for (size_t i = 0; i < length / sizeof(Peer); ++i) {
    if (records[i].group < 1 || records[i].group > 5) {
      Serial.println("Bluetooth peer list contains an invalid group");
      return false;
    }
  }
  lock();
  memcpy(knownPeers, records, length);
  knownPeerCount = length / sizeof(Peer);
  refreshPeersLocked();
  unlock();
  return true;
}

bool saveKnownPeer(const Peer &peer) {
  Peer records[kMaxPeers];
  uint8_t count;
  lock();
  count = knownPeerCount;
  memcpy(records, knownPeers, sizeof(records));
  unlock();
  for (uint8_t i = 0; i < count; ++i) {
    if (records[i].group == peer.group && records[i].type == peer.type &&
        memcmp(records[i].address, peer.address, sizeof(peer.address)) == 0) return true;
  }
  if (count >= kMaxPeers) {
    Serial.println("Bluetooth peer list is full");
    return false;
  }
  records[count++] = peer;
  nvs_handle_t nvs;
  esp_err_t err = nvs_open("fm7-hmi", NVS_READWRITE, &nvs);
  if (err == ESP_OK) {
    err = nvs_set_blob(nvs, "bt-betas-v1", records, count * sizeof(Peer));
    if (err == ESP_OK) err = nvs_commit(nvs);
    nvs_close(nvs);
  }
  if (err != ESP_OK) {
    Serial.printf("Bluetooth peer list save failed: %s\n", esp_err_to_name(err));
    return false;
  }
  lock();
  memcpy(knownPeers, records, sizeof(records));
  knownPeerCount = count;
  refreshPeersLocked();
  unlock();
  return true;
}

bool loadBoundPeer(uint8_t group, Peer &peer, bool &found) {
  char key[12];
  snprintf(key, sizeof(key), "bt-alpha%u", static_cast<unsigned>(group));
  nvs_handle_t nvs;
  esp_err_t err = nvs_open("fm7-hmi", NVS_READONLY, &nvs);
  if (err == ESP_ERR_NVS_NOT_FOUND) { found = false; return true; }
  if (err != ESP_OK) {
    Serial.printf("Bluetooth binding open failed: %s\n", esp_err_to_name(err));
    return false;
  }
  size_t length = sizeof(peer);
  err = nvs_get_blob(nvs, key, &peer, &length);
  nvs_close(nvs);
  if (err == ESP_ERR_NVS_NOT_FOUND) { found = false; return true; }
  if (err != ESP_OK || length != sizeof(peer) || peer.group != group) {
    Serial.printf("Bluetooth binding load failed: %s\n",
                  esp_err_to_name(err == ESP_OK ? ESP_ERR_INVALID_SIZE : err));
    return false;
  }
  found = true;
  return true;
}

bool saveBoundPeer(const Peer &peer) {
  char key[12];
  snprintf(key, sizeof(key), "bt-alpha%u", static_cast<unsigned>(peer.group));
  nvs_handle_t nvs;
  esp_err_t err = nvs_open("fm7-hmi", NVS_READWRITE, &nvs);
  if (err == ESP_OK) {
    err = nvs_set_blob(nvs, key, &peer, sizeof(peer));
    if (err == ESP_OK) err = nvs_commit(nvs);
    nvs_close(nvs);
  }
  if (err != ESP_OK)
    Serial.printf("Bluetooth binding save failed: %s\n", esp_err_to_name(err));
  return err == ESP_OK;
}

bool forgetBoundPeer(uint8_t group) {
  char key[12];
  snprintf(key, sizeof(key), "bt-alpha%u", static_cast<unsigned>(group));
  nvs_handle_t nvs;
  esp_err_t err = nvs_open("fm7-hmi", NVS_READWRITE, &nvs);
  if (err == ESP_OK) {
    err = nvs_erase_key(nvs, key);
    if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
    if (err == ESP_OK) err = nvs_commit(nvs);
    nvs_close(nvs);
  }
  if (err != ESP_OK)
    Serial.printf("Bluetooth binding removal failed: %s\n", esp_err_to_name(err));
  return err == ESP_OK;
}

void setState(uint32_t expected, Fm7BluetoothState state) {
  lock();
  if (generation == expected) status.state = state;
  unlock();
}

class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *, ble_gap_conn_desc *desc) override {
    lock();
    for (Request &request : requests) {
      if (request.connection == BLE_HS_CONN_HANDLE_NONE) {
        request.connection = desc->conn_handle;
        request.offset = 0;
        break;
      }
    }
    unlock();
  }

  void onDisconnect(NimBLEServer *, ble_gap_conn_desc *desc) override {
    lock();
    for (Request &request : requests)
      if (request.connection == desc->conn_handle)
        request.connection = BLE_HS_CONN_HANDLE_NONE;
    unlock();
  }

  void onAuthenticationComplete(ble_gap_conn_desc *desc) override {
    if (!desc->sec_state.encrypted || !desc->sec_state.authenticated ||
        !desc->sec_state.bonded) return;
    Peer peer{};
    lock();
    if (status.mode >= 6 && activeRadioMode == status.mode) peer.group = status.mode - 5;
    unlock();
    if (!peer.group) return;
    const NimBLEAddress address(desc->peer_id_addr);
    peer.type = address.getType();
    memcpy(peer.address, address.getNative(), sizeof(peer.address));
    if (xQueueSend(peerQueue, &peer, 0) != pdTRUE) {
      Serial.println("Bluetooth peer queue is full");
      lock();
      status.state = Fm7BluetoothState::Error;
      unlock();
    }
  }
};

class RequestCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *characteristic, ble_gap_conn_desc *desc) override {
    NimBLEAttValue value = characteristic->getValue();
    if (value.size() != 2 || !desc->sec_state.authenticated ||
        !desc->sec_state.encrypted) return;
    const uint16_t offset = fm7SyncGet16(value.data());
    lock();
    for (Request &request : requests)
      if (request.connection == desc->conn_handle) request.offset = offset;
    unlock();
  }
};

class DataCallbacks : public NimBLECharacteristicCallbacks {
  void onRead(NimBLECharacteristic *characteristic, ble_gap_conn_desc *desc) override {
    uint8_t packet[kFm7SyncHeaderSize + kFm7SyncChunkSize];
    size_t size = 0;
    lock();
    if (status.mode >= 6 && activeRadioMode == status.mode && publishedValid &&
        desc->sec_state.authenticated &&
        desc->sec_state.encrypted) {
      for (const Request &request : requests)
        if (request.connection == desc->conn_handle) {
          size = fm7SyncMakeChunk(published, publishedHash, request.offset,
                                  packet, sizeof(packet));
          break;
        }
    }
    unlock();
    characteristic->setValue(packet, size);
  }
};

class ClientCallbacks : public NimBLEClientCallbacks {
  uint32_t onPassKeyRequest() override {
    lock();
    const uint32_t pin = enteredPin;
    unlock();
    return pin;
  }
};

ServerCallbacks serverCallbacks;
RequestCallbacks requestCallbacks;
DataCallbacks dataCallbacks;
ClientCallbacks clientCallbacks;

bool configureRadio(uint8_t mode) {
  lock();
  activeRadioMode = UINT8_MAX;
  unlock();
  server->advertiseOnDisconnect(false);
  NimBLEDevice::stopAdvertising();
  for (uint16_t connection : server->getPeerDevices()) server->disconnect(connection);
  const uint32_t deadline = millis() + 2000;
  while (server->getConnectedCount() && static_cast<int32_t>(deadline - millis()) > 0)
    vTaskDelay(pdMS_TO_TICKS(20));
  if (server->getConnectedCount()) {
    Serial.println("Bluetooth peers did not disconnect during role change");
    return false;
  }
  NimBLEDevice::setSecurityIOCap(mode >= 6 ? BLE_HS_IO_DISPLAY_ONLY : BLE_HS_IO_KEYBOARD_ONLY);
  char name[16];
  snprintf(name, sizeof(name), "%c%u-%s", mode >= 6 ? 'a' : 'b',
           static_cast<unsigned>(mode >= 6 ? mode - 5 : mode), deviceSuffix);
  NimBLEDevice::setDeviceName(name);
  NimBLEAdvertising *advertising = NimBLEDevice::getAdvertising();
  advertising->reset();
  NimBLEAdvertisementData data;
  data.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
  data.setName(name);
  advertising->setAdvertisementData(data);
  NimBLEAdvertisementData scanResponse;
  if (mode >= 6) scanResponse.setCompleteServices(NimBLEUUID(kServiceUuid));
  advertising->setScanResponseData(scanResponse);
  lock();
  strncpy(status.identifier, name, sizeof(status.identifier) - 1);
  status.identifier[sizeof(status.identifier) - 1] = 0;
  status.alpha[0] = 0;
  refreshPeersLocked();
  unlock();
  server->advertiseOnDisconnect(true);
  const bool started = advertising->start();
  lock();
  if (started && status.mode == mode) activeRadioMode = mode;
  unlock();
  return started;
}

bool current(uint32_t expected, uint8_t mode) {
  lock();
  bool match = generation == expected && status.mode == mode;
  unlock();
  return match;
}

bool transfer(NimBLEClient *client, uint32_t expected, uint8_t mode,
              const NimBLEAddress &address, bool newlyPaired) {
  if (!client->secureConnection()) return false;
  NimBLEConnInfo info = client->getConnInfo();
  if (!info.isEncrypted() || !info.isAuthenticated() || !info.isBonded()) return false;
  if (!current(expected, mode)) return false;
  if (newlyPaired) {
    Peer peer{};
    peer.group = mode;
    peer.type = address.getType();
    memcpy(peer.address, address.getNative(), sizeof(peer.address));
    if (!saveBoundPeer(peer)) return false;
  }
  NimBLERemoteService *service = client->getService(kServiceUuid);
  if (!service) return false;
  NimBLERemoteCharacteristic *request = service->getCharacteristic(kRequestUuid);
  NimBLERemoteCharacteristic *data = service->getCharacteristic(kDataUuid);
  if (!request || !data || !request->canWrite() || !data->canRead()) return false;

  Fm7SyncReceiver receiver;
  receiver.reset();
  while (!receiver.complete() && current(expected, mode)) {
    uint8_t offset[2];
    fm7SyncPut16(offset, receiver.offset());
    if (!request->writeValue(offset, sizeof(offset), true)) return false;
    NimBLEAttValue packet = data->readValue();
    if (packet.size() == 0 || !receiver.accept(packet.data(), packet.size())) return false;
  }
  if (!receiver.complete() || !current(expected, mode)) return false;
  lock();
  if (generation != expected || status.mode != mode) { unlock(); return false; }
  if (memcmp(&published, &receiver.tables(), sizeof(published)) != 0) {
    received = receiver.tables();
    pendingUpdate = true;
    status.state = Fm7BluetoothState::UpdatePending;
  } else {
    pendingUpdate = false;
    status.state = Fm7BluetoothState::Synced;
  }
  unlock();
  return true;
}

bool checkAlpha(uint8_t mode, uint32_t expected) {
  Peer bound{};
  bool foundBound = false;
  if (!loadBoundPeer(mode, bound, foundBound)) {
    setState(expected, Fm7BluetoothState::Error);
    return false;
  }
  setState(expected, Fm7BluetoothState::Searching);
  NimBLEScan *scan = NimBLEDevice::getScan();
  scan->setActiveScan(true);
  scan->clearResults();
  NimBLEScanResults results = scan->start(3, false);
  if (!current(expected, mode)) return false;
  int selected = -1;
  unsigned matches = 0;
  char prefix[4];
  snprintf(prefix, sizeof(prefix), "a%u-", static_cast<unsigned>(mode));
  for (int i = 0; i < results.getCount(); ++i) {
    NimBLEAdvertisedDevice device = results.getDevice(i);
    if (!device.haveName() || device.getName().compare(0, 3, prefix) != 0 ||
        !device.isAdvertisingService(NimBLEUUID(kServiceUuid))) continue;
    if (foundBound && !samePeer(bound, mode, device.getAddress())) continue;
    selected = i;
    ++matches;
  }
  if (matches == 0) return false;
  if (matches > 1) { setState(expected, Fm7BluetoothState::Conflict); return false; }
  NimBLEAdvertisedDevice device = results.getDevice(selected);
  NimBLEAddress address = device.getAddress();
  lock();
  if (generation != expected || status.mode != mode) { unlock(); return false; }
  snprintf(status.alpha, sizeof(status.alpha), "%s", device.getName().c_str());
  if (!foundBound) {
    status.state = Fm7BluetoothState::NeedPin;
    pinSubmitted = false;
  }
  unlock();
  while (!foundBound && current(expected, mode)) {
    lock();
    const bool ready = pinSubmitted;
    unlock();
    if (ready) break;
    vTaskDelay(pdMS_TO_TICKS(100));
  }
  if (!current(expected, mode)) return false;
  if (!foundBound && NimBLEDevice::isBonded(address) && !NimBLEDevice::deleteBond(address)) {
    setState(expected, Fm7BluetoothState::Error);
    return false;
  }
  setState(expected, Fm7BluetoothState::Connecting);
  NimBLEClient *client = NimBLEDevice::createClient(address);
  if (!client) { setState(expected, Fm7BluetoothState::Error); return false; }
  client->setClientCallbacks(&clientCallbacks, false);
  client->setConnectTimeout(5);
  bool ok = client->connect(address) && transfer(client, expected, mode, address, !foundBound);
  if (client->isConnected()) client->disconnect();
  if (!NimBLEDevice::deleteClient(client)) {
    Serial.println("Bluetooth client cleanup failed");
    ok = false;
  }
  if (!ok) {
    Serial.println("Bluetooth pairing or synchronization failed");
    setState(expected, foundBound ? Fm7BluetoothState::Retrying : Fm7BluetoothState::Error);
  }
  return ok;
}

void task(void *) {
  NimBLEDevice::init("");
  if (!NimBLEDevice::getInitialized()) {
    lock(); status.state = Fm7BluetoothState::Error; unlock();
    vTaskDelete(nullptr);
    return;
  }
  NimBLEDevice::setSecurityAuth(true, true, true);
  lock();
  status.alphaPin = esp_random() % 1000000;
  const uint32_t alphaPin = status.alphaPin;
  unlock();
  NimBLEDevice::setSecurityPasskey(alphaPin);
  if (NimBLEDevice::setMTU(247) != 0) Serial.println("Bluetooth MTU negotiation unavailable");
  std::string address = NimBLEDevice::getAddress().toString();
  size_t pos = 0;
  for (size_t i = 0; i < address.size(); ++i)
    if (address[i] != ':' && address.size() - i <= 8 && pos < 6)
      deviceSuffix[pos++] = address[i];
  deviceSuffix[pos] = 0;
  server = NimBLEDevice::createServer();
  if (!server) {
    lock(); status.state = Fm7BluetoothState::Error; unlock();
    vTaskDelete(nullptr);
    return;
  }
  server->setCallbacks(&serverCallbacks, false);
  server->advertiseOnDisconnect(true);
  NimBLEService *service = server->createService(kServiceUuid);
  if (!service) {
    Serial.println("Bluetooth service creation failed");
    lock(); status.state = Fm7BluetoothState::Error; unlock();
    vTaskDelete(nullptr);
    return;
  }
  NimBLECharacteristic *request = service->createCharacteristic(
      kRequestUuid, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_AUTHEN);
  dataCharacteristic = service->createCharacteristic(
      kDataUuid, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::READ_AUTHEN);
  if (!request || !dataCharacteristic) {
    Serial.println("Bluetooth characteristic creation failed");
    lock(); status.state = Fm7BluetoothState::Error; unlock();
    vTaskDelete(nullptr);
    return;
  }
  request->setCallbacks(&requestCallbacks);
  dataCharacteristic->setCallbacks(&dataCallbacks);
  if (!service->start()) {
    Serial.println("Bluetooth service start failed");
    lock(); status.state = Fm7BluetoothState::Error; unlock();
    vTaskDelete(nullptr);
    return;
  }
  const bool peersLoaded = loadKnownPeers();
  uint32_t activeGeneration = UINT32_MAX;
  uint32_t lastCheck = 0;
  uint32_t checkInterval = kCheckIntervalMs;
  uint32_t retryInterval = kRetryIntervalMs;
  bool radioReady = false;
  for (;;) {
    lock();
    const uint8_t mode = status.mode;
    const uint32_t version = generation;
    const uint8_t groupsToForget = forgetGroups;
    forgetGroups = 0;
    unlock();
    if (version != activeGeneration) {
      activeGeneration = version;
      bool forgotten = true;
      for (uint8_t group = 1; group <= 5; ++group)
        if ((groupsToForget & (1u << group)) && !forgetBoundPeer(group)) forgotten = false;
      const bool configured = configureRadio(mode);
      radioReady = forgotten && peersLoaded && configured;
      if (!radioReady) {
        lock();
        activeRadioMode = UINT8_MAX;
        unlock();
        server->advertiseOnDisconnect(false);
        NimBLEDevice::stopAdvertising();
      }
      setState(version, !radioReady ? Fm7BluetoothState::Error
                                               : mode >= 6 ? Fm7BluetoothState::Advertising
                                               : mode == 0 ? Fm7BluetoothState::Disabled
                                                           : Fm7BluetoothState::Searching);
      lastCheck = millis() - kCheckIntervalMs;
      checkInterval = kCheckIntervalMs;
      retryInterval = kRetryIntervalMs;
    }
    Peer peer{};
    while (xQueueReceive(peerQueue, &peer, 0) == pdTRUE) {
      if (!saveKnownPeer(peer)) setState(activeGeneration, Fm7BluetoothState::Error);
    }
    if (radioReady && mode > 0 && mode <= 5 && millis() - lastCheck >= checkInterval) {
      lastCheck = millis();
      if (checkAlpha(mode, version)) {
        checkInterval = kCheckIntervalMs;
        retryInterval = kRetryIntervalMs;
      } else {
        checkInterval = retryInterval;
        retryInterval = retryInterval < kCheckIntervalMs / 2
                          ? retryInterval * 2 : kCheckIntervalMs;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}
}  // namespace

bool fm7BluetoothBegin(uint8_t mode, const Fm7ProgramTables &tables, bool tablesAvailable) {
  mutex = xSemaphoreCreateMutex();
  peerQueue = xQueueCreate(kMaxPeers, sizeof(Peer));
  if (!mutex || !peerQueue) {
    Serial.println("Bluetooth resources unavailable");
    return false;
  }
  status = {};
  status.mode = mode;
  status.state = Fm7BluetoothState::Starting;
  published = tables;
  publishedValid = tablesAvailable && fm7ValidProgramTables(published);
  publishedHash = fm7SyncHash(&published, sizeof(published));
  if (xTaskCreatePinnedToCore(task, "fm7-ble", 12288, nullptr, 1, nullptr, 0) != pdPASS) {
    Serial.println("Bluetooth task creation failed");
    status.state = Fm7BluetoothState::Error;
    return false;
  }
  return true;
}

void fm7BluetoothSetMode(uint8_t mode) {
  lock();
  if (status.mode != mode) {
    status.mode = mode;
    status.state = Fm7BluetoothState::Starting;
    pinSubmitted = false;
    pendingUpdate = false;
    ++generation;
  }
  unlock();
}

void fm7BluetoothForgetAlpha() {
  lock();
  if (status.mode > 0 && status.mode <= 5) {
    forgetGroups |= 1u << status.mode;
    status.state = Fm7BluetoothState::Starting;
    status.alpha[0] = 0;
    pinSubmitted = false;
    pendingUpdate = false;
    ++generation;
  }
  unlock();
}

void fm7BluetoothPublish(const Fm7ProgramTables &tables) {
  lock();
  published = tables;
  publishedValid = fm7ValidProgramTables(tables);
  publishedHash = fm7SyncHash(&published, sizeof(published));
  unlock();
}

void fm7BluetoothGetStatus(Fm7BluetoothStatus &out) {
  lock();
  out = status;
  unlock();
}

bool fm7BluetoothSubmitPin(uint32_t pin) {
  lock();
  bool accepted = status.state == Fm7BluetoothState::NeedPin && pin <= 999999;
  if (accepted) {
    enteredPin = pin;
    pinSubmitted = true;
    status.state = Fm7BluetoothState::Connecting;
  }
  unlock();
  return accepted;
}

bool fm7BluetoothTakeUpdate(Fm7ProgramTables &tables, uint8_t mode) {
  lock();
  bool available = pendingUpdate && status.mode == mode && mode > 0 && mode <= 5;
  if (available) {
    tables = received;
    pendingUpdate = false;
  }
  unlock();
  return available;
}

void fm7BluetoothUpdateResult(bool saved) {
  lock();
  status.state = saved ? Fm7BluetoothState::Synced : Fm7BluetoothState::Error;
  unlock();
}
