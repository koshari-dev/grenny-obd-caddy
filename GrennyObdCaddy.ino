// ESP32 <-> vLinker (BLE). Needs NimBLE-Arduino 2.x.
// Serial Monitor: 115200 baud, line ending "Newline".
#include <NimBLEDevice.h>

NimBLEClient* client = nullptr;
NimBLERemoteCharacteristic* tx = nullptr;  // commands to adapter
NimBLERemoteCharacteristic* rx = nullptr;  // replies from adapter
volatile bool gotPrompt = false;
String reply;
bool quiet = false;

void onReply(NimBLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
  for (size_t i = 0; i < len; i++) {
    char c = data[i]; reply += c;
    if (!quiet) Serial.print(c == '\r' ? '\n' : c);
    if (c == '>') gotPrompt = true;
  }
}

void sendCmd(String cmd, uint32_t timeoutMs = 5000) {
  if (!quiet) Serial.printf("\n>> %s\n", cmd.c_str());
  cmd += '\r';
  gotPrompt = false; reply = "";
  tx->writeValue((const uint8_t*)cmd.c_str(), cmd.length(), !tx->canWriteNoResponse());
  uint32_t start = millis();
  while (!gotPrompt && millis() - start < timeoutMs) delay(10);
}

void scanModules() {
  const char* m[][3] = {
    {"ACM","688","608"}, {"BCM","681","601"}, {"CCU","689","609"},
    {"ENGINE","692","612"}, {"EHPS","6AA","62A"}, {"ESC","6A9","629"},
    {"ETGW","682","602"}, {"HU","683","603"}, {"PDC","686","606"},
    {"RVC","687","607"}, {"SCM","69A","61A"}, {"TRM","6BB","63B"},
    {"TTC","690","610"}};
  for (auto& x : m) {
    Serial.printf("\n===== %s =====", x[0]);
    sendCmd(String("ATSH") + x[1]);
    sendCmd(String("ATCRA") + x[2]);   // reply address
    sendCmd(String("ATFCSH") + x[1]);  // flow control for long replies
    sendCmd("ATFCSD300000");
    sendCmd("ATFCSM1");
    sendCmd("19020C", 10000);          // read faults
  }
  sendCmd("ATFCSM0");                  // restore defaults
  sendCmd("ATCRA");
  sendCmd("ATSH7DF");
  Serial.println("\n===== SCAN DONE =====");
}

bool findChannels() {
  tx = rx = nullptr;
  NimBLERemoteService* svc = client->getService("18f0");
  if (!svc) return false;
  tx = svc->getCharacteristic("2af1");
  rx = svc->getCharacteristic("2af0");
  return tx && rx && rx->subscribe(true, onReply);
}

bool connectAdapter() {
  Serial.println("\nScanning...");
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setActiveScan(true);
  NimBLEScanResults results = scan->getResults(6000, false);

  for (int i = 0; i < results.getCount(); i++) {
    const NimBLEAdvertisedDevice* dev = results.getDevice(i);
    String name = dev->getName().c_str();
    if (name.indexOf("vLinker") < 0) continue;

    Serial.printf("Connecting to %s\n", name.c_str());
    if (!client) client = NimBLEDevice::createClient();
    if (client->connect(dev) && findChannels()) return true;
    client->disconnect();
    Serial.println("Connection failed");
  }
  return false;
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  NimBLEDevice::init("");
  while (!connectAdapter()) delay(3000);

  sendCmd("ATZ");    // reset adapter
  sendCmd("ATE0");   // echo off
  sendCmd("ATSP6");  // CAN 11-bit, 500k
  Serial.println("\nReady. Type scan, or a command.");
}

void loop() {
  if (!client->isConnected()) {
    Serial.println("Disconnected, restarting");
    delay(2000);
    ESP.restart();
  }
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.equalsIgnoreCase("scan")) scanModules();
    else if (cmd.equalsIgnoreCase("tpms")) tpmsRead();
    else if (cmd.equalsIgnoreCase("dpf")) dpfMonitor();
    else if (cmd.length()) sendCmd(cmd, 10000);
  }
}