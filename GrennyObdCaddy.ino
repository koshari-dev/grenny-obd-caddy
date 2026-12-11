// Grenny OBD Caddy: ESP32 <-> vLinker (BLE). NimBLE-Arduino 2.x.
// Serial Monitor: 115200, "Newline". Commands: scan, dpf, tpms
#include <NimBLEDevice.h>

NimBLEClient* client = nullptr;
NimBLERemoteCharacteristic* tx = nullptr;
NimBLERemoteCharacteristic* rx = nullptr;
volatile bool gotPrompt = false;
String reply;
bool quiet = false;

void onReply(NimBLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
  for (size_t i = 0; i < len; i++) {
    char c = data[i];
    reply += c;
    if (!quiet) Serial.print(c == '\r' ? '\n' : c);
    if (c == '>') gotPrompt = true;
  }
}

void sendCmd(String cmd, uint32_t timeoutMs = 5000) {
  if (!quiet) Serial.printf("\n>> %s\n", cmd.c_str());
  cmd += '\r';
  gotPrompt = false;
  reply = "";
  tx->writeValue((const uint8_t*)cmd.c_str(), cmd.length(), !tx->canWriteNoResponse());
  uint32_t start = millis();
  while (!gotPrompt && millis() - start < timeoutMs) delay(10);
}

// Pull the hex bytes out of the last reply
int replyBytes(uint8_t* b, int maxLen) {
  int n = 0, start = 0;
  for (int i = 0; i <= (int)reply.length() && n < maxLen; i++) {
    if (i == (int)reply.length() || strchr(" \r\n>", reply[i])) {
      String t = reply.substring(start, i);
      start = i + 1;
      if (t.length() == 2 && t[1] != ':') b[n++] = strtol(t.c_str(), nullptr, 16);
    }
  }
  return n;
}

void selectModule(const char* send, const char* recv) {
  sendCmd(String("ATSH") + send);
  sendCmd(String("ATCRA") + recv);
  sendCmd(String("ATFCSH") + send);
  sendCmd("ATFCSD300000");
  sendCmd("ATFCSM1");
}

void restoreDefaults() {
  sendCmd("ATFCSM0");
  sendCmd("ATCRA");
  sendCmd("ATSH7DF");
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
    selectModule(x[1], x[2]);
    sendCmd("19020C", 10000);
  }
  restoreDefaults();
  Serial.println("\n===== SCAN DONE =====");
}

bool readPid(uint8_t pid, uint8_t* out) {
  char cmd[5];
  snprintf(cmd, sizeof(cmd), "01%02X", pid);
  sendCmd(cmd);
  uint8_t b[64];
  int n = replyBytes(b, 64);
  for (int i = 0; i + 9 <= n; i++) {
    if (b[i] == 0x41 && b[i + 1] == pid) {
      memcpy(out, b + i + 2, 7);
      return true;
    }
  }
  return false;
}

void dpfMonitor() {
  sendCmd("ATSH7DF");
  Serial.println("\nDPF monitor. Send any text to stop.");
  quiet = true;
  uint8_t d[7];
  while (!Serial.available() && client->isConnected()) {
    if (readPid(0x7A, d) && (d[0] & 1))
      Serial.printf("Pressure %.2f kPa", (int16_t)(d[1] << 8 | d[2]) / 100.0);
    else
      Serial.print("Pressure --");
    if (readPid(0x8B, d))
      Serial.printf(" | Regen trigger %.0f%% | Regen %s\n",
                    d[2] * 100 / 255.0, (d[1] & 1) ? "ACTIVE" : "off");
    else
      Serial.println(" | Regen --");
    delay(2000);
  }
  while (Serial.available()) Serial.read();
  quiet = false;
  Serial.println("Stopped.");
}

bool readDid(uint16_t did, uint8_t* out, int len) {
  char cmd[7];
  snprintf(cmd, sizeof(cmd), "22%04X", did);
  sendCmd(cmd, 10000);
  uint8_t b[96];
  int n = replyBytes(b, 96);
  for (int i = 0; i + 3 + len <= n; i++) {
    if (b[i] == 0x62 && b[i + 1] == (did >> 8) && b[i + 2] == (did & 0xFF)) {
      memcpy(out, b + i + 3, len);
      return true;
    }
  }
  return false;
}

void tpmsRead() {
  const char* wheel[] = {"Front left ", "Front right", "Rear left  ", "Rear right ", "Spare      "};
  selectModule("681", "601");
  sendCmd("3E00");         // tester present
  sendCmd("1003", 10000);  // extended diagnostic session
  uint8_t id[18], pt[10];
  bool haveId = readDid(0x08B4, id, 18);
  bool havePt = readDid(0x081C, pt, 10);
  sendCmd("1001");         // back to default session
  restoreDefaults();

  String hex;
  for (int i = 0; haveId && i < 18; i++) {
    char h[3];
    snprintf(h, sizeof(h), "%02X", id[i]);
    hex += h;
  }
  Serial.println("\n===== TPMS =====");
  for (int w = 0; w < 5; w++) {
    Serial.printf("%s  ID %s", wheel[w], haveId ? hex.substring(w * 7, w * 7 + 7).c_str() : "-------");
    if (havePt && pt[w * 2] != 255) Serial.printf("  %d kPa", pt[w * 2] * 2);
    if (havePt && pt[w * 2 + 1] != 255) Serial.printf("  %d C", pt[w * 2 + 1] - 40);
    Serial.println();
  }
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
    if (client->connect(dev)) {
      NimBLERemoteService* svc = client->getService("18f0");
      if (svc) {
        tx = svc->getCharacteristic("2af1");
        rx = svc->getCharacteristic("2af0");
        if (tx && rx && rx->subscribe(true, onReply)) return true;
      }
    }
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
  sendCmd("ATZ");
  sendCmd("ATE0");
  sendCmd("ATSP6");
  Serial.println("\nReady. Type scan, dpf, tpms, or a command.");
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
    else if (cmd.equalsIgnoreCase("dpf")) dpfMonitor();
    else if (cmd.equalsIgnoreCase("tpms")) tpmsRead();
    else if (cmd.length()) sendCmd(cmd, 10000);
  }
}