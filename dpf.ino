// Read a mode 01 PID and return its 7 data bytes
bool readPid(uint8_t pid, uint8_t* out) {
  char cmd[5];
  snprintf(cmd, sizeof(cmd), "01%02X", pid);
  sendCmd(cmd);

  uint8_t b[64];
  int n = 0, start = 0;
  for (int i = 0; i <= (int)reply.length() && n < 64; i++) {
    if (i == (int)reply.length() || strchr(" \r\n>", reply[i])) {
      String t = reply.substring(start, i);
      start = i + 1;
      if (t.length() == 2 && t[1] != ':') b[n++] = strtol(t.c_str(), nullptr, 16);
    }
  }
  for (int i = 0; i + 8 < n; i++) {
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
