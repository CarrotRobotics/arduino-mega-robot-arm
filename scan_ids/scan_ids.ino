// scan_ids.ino — 只读：问 0..40 号每个 ID 的当前位置，看谁回话；6、7 号再用长等待时间试一次
const byte EN_PIN = 2;
bool readPos(byte id, int16_t &pos, unsigned int waitMs) {
  byte tx[7] = { 0x07, 0x03, 0x00, id, 0x2C, 0x02, 0x00 };
  for (int i = 0; i < 6; i++) tx[6] += tx[i];
  while (Serial1.available()) Serial1.read();
  digitalWrite(EN_PIN, HIGH); Serial1.write(tx, 7); Serial1.flush(); digitalWrite(EN_PIN, LOW);
  byte rx[7]; byte k = 0; unsigned long t0 = millis();
  while (k < 7 && millis() - t0 < waitMs) if (Serial1.available()) rx[k++] = Serial1.read();
  if (k == 7 && rx[1] == 0x83) { pos = (int16_t)(rx[4] | (rx[5] << 8)); return true; }
  if (k > 0) { Serial.print("  id "); Serial.print(id); Serial.print(" partial "); Serial.println(k); }
  return false;
}
void scan() {
  Serial.println("--- scan 0..40 ---");
  for (byte id = 0; id <= 40; id++) {
    int16_t p;
    if (readPos(id, p, 30)) { Serial.print("ID "); Serial.print(id); Serial.print(" pos "); Serial.println(p); }
    delay(5);
  }
  Serial.println("--- retry 6,7 with 200ms wait ---");
  for (byte id = 6; id <= 7; id++) {
    int16_t p;
    if (readPos(id, p, 200)) { Serial.print("ID "); Serial.print(id); Serial.print(" pos "); Serial.println(p); }
    else { Serial.print("ID "); Serial.print(id); Serial.println(" no reply"); }
  }
  Serial.println("END");
}
void setup() {
  Serial.begin(115200);
  pinMode(EN_PIN, OUTPUT); digitalWrite(EN_PIN, LOW);
  Serial1.begin(115200, SERIAL_8N1);
  delay(300);
  Serial.println("SCAN ready: send S");
}
void loop() { if (Serial.available()) { char c = Serial.read(); if (c == 'S' || c == 's') scan(); } }
