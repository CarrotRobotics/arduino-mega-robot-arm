// read_pos.ino (raw diag) — 不用 ICS 库，直接收发；只发 READ，不发任何运动/模式指令
const byte EN_PIN = 2;
const int16_t REST[12] = { 4000, 13000, -3100, 16626, -11007, -2102, 2045, -10500, -11000, -11500, 16700, -4000 };

void readOne(byte id) {
  byte tx[7] = { 0x07, 0x03, 0x00, id, 0x2C, 0x02, 0x00 };
  for (int i = 0; i < 6; i++) tx[6] += tx[i];
  while (Serial1.available()) Serial1.read();          // 清掉旧数据
  digitalWrite(EN_PIN, HIGH);                           // 发送
  Serial1.write(tx, 7);
  Serial1.flush();
  digitalWrite(EN_PIN, LOW);                            // 接收
  int nEcho = Serial1.available();                      // 发送期间收到的（回声）
  unsigned long t0 = millis();
  while (millis() - t0 < 30) {}                         // 等 30ms
  int n = Serial1.available();
  Serial.print(id); Serial.print(" echo="); Serial.print(nEcho);
  Serial.print(" got="); Serial.print(n); Serial.print(" : ");
  byte rx[16]; int k = 0;
  while (Serial1.available() && k < 16) { rx[k] = Serial1.read(); Serial.print(rx[k], HEX); Serial.print(' '); k++; }
  for (int s = 0; s + 6 < k; s++) {                     // 找回话帧 07 83 xx id L H sum
    if (rx[s] == 0x07 && rx[s + 1] == 0x83 && rx[s + 3] == id) {
      int16_t p = (int16_t)(rx[s + 4] | (rx[s + 5] << 8));
      Serial.print(" -> pos="); Serial.print(p);
      Serial.print(" REST="); Serial.print(REST[id - 1]);
      Serial.print(" diff(deg)="); Serial.print((p - REST[id - 1]) / 100.0, 1);
      break;
    }
  }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  pinMode(EN_PIN, OUTPUT); digitalWrite(EN_PIN, LOW);
  Serial1.begin(115200, SERIAL_8N1);
  delay(300);
  Serial.println("RAW READ ready: send R");
}

void loop() {
  if (Serial.available()) { char c = Serial.read(); if (c == 'R' || c == 'r') { for (byte id = 1; id <= 12; id++) readOne(id); Serial.println("END"); } }
}
