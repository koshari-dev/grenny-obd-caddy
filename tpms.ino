// Read `len` data bytes of a BCM identifier into out
bool readDid(uint16_t did, uint8_t* out, int len) {
  char cmd[7];
  snprintf(cmd, sizeof(cmd), "22%04X", did);
  sendCmd(cmd, 10000);

  uint8_t b[96];
  int n = 0, start = 0;
  for (int i = 0; i <= (int)reply.length() && n < 96; i++) {
    if (i == (int)reply.length() || strchr(" \r\n>", reply[i])) {
      String t = reply.substring(start, i);
      start = i + 1;
      if (t.length() == 2 && t[1] != ':') b[n++] = strtol(t.c_str(), nullptr, 16);
    }
  }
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
  sendCmd("ATSH681");
  sendCmd("ATCRA601");
  sendCmd("ATFCSH681");
  sendCmd("ATFCSD300000");
  sendCmd("ATFCSM1");
  uint8_t id[18], pt[10];
  bool haveId = readDid(0x08B4, id, 18);
  bool havePt = readDid(0x081C, pt, 10);
  sendCmd("ATFCSM0");
  sendCmd("ATCRA");
  sendCmd("ATSH7DF");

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
