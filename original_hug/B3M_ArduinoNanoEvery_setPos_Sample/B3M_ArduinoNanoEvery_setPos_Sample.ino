#include <IcsHardSerialClass.h>

const byte EN_PIN = 2;
const long BAUDRATE = 115200;
const int TIMEOUT = 1000;

IcsHardSerialClass B3M(&Serial1, EN_PIN, BAUDRATE, TIMEOUT);

// ----------------------------
// 函数声明
// ----------------------------
int B3M_WriteCmd(byte id, byte TxData, byte Address);

int B3M_setPosMulti12(byte id1,  int pos1,
                      byte id2,  int pos2,
                      byte id3,  int pos3,
                      byte id4,  int pos4,
                      byte id5,  int pos5,
                      byte id6,  int pos6,
                      byte id7,  int pos7,
                      byte id8,  int pos8,
                      byte id9,  int pos9,
                      byte id10, int pos10,
                      byte id11, int pos11,
                      byte id12, int pos12,
                      int timeMs);

void moveToPosition1();
void moveToPosition2();
void movePosition1ToPosition2();

void setup() {
  B3M.begin();
  Serial1.begin(115200, SERIAL_8N1);
  Serial.begin(115200);

  // ---------- 初始化 12 个电机 ----------
  for (byte id = 0x01; id <= 0x0C; id++) {
    B3M_WriteCmd(id, 0x02, 0x28);   // Free
    B3M_WriteCmd(id, 0x01, 0x29);   // Even
    B3M_WriteCmd(id, 0x00, 0x5C);   // Gain preset No.0
    B3M_WriteCmd(id, 0x00, 0x28);   // Normal
    delay(20);
  }

  delay(500);

  Serial.println("Ready.");
  Serial.println("Send 1: move to Position 1");
  Serial.println("Send 2: move Position 1 -> Position 2");
}

void loop() {
  if (Serial.available() > 0) {
    char cmd = Serial.read();

    // 忽略换行、回车、空格
    if (cmd == '\n' || cmd == '\r' || cmd == ' ') {
      return;
    }

    if (cmd == '1') {
      Serial.println("Command 1 received: move to Position 1");

      moveToPosition1();
      

      Serial.println("Position 1 done.");
    }
    else if (cmd == '2') {
      Serial.println("Command 2 received: move Position 1 -> Position 2");

      
      movePosition2ToPosition3();
      delay(2000);
      Serial.println("hug done");
    }
    else {
      Serial.println("Unknown command.");
      Serial.println("Please send 1 or 2.");
    }

    // 清空串口缓存，避免换行符再次触发
    while (Serial.available() > 0) {
      Serial.read();
    }
  }
}

// ----------------------------
// 位置 1
// ----------------------------
void moveToPosition1() {
  B3M_setPosMulti12(
    0x01,   4000,
    0x02,  13000,
    0x03,  -3100,
    0x04,  16626,
    0x05, -11007,
    0x06,  -2102,
    0x07,   2045,
    0x08, -10500,
    0x09, -11000,
    0x0A, -11500,
    0x0B,  16700,
    0x0C,  -4000,
    3000
  );
}

// ----------------------------
// 位置 2
// ----------------------------
void moveToPosition2() {
  B3M_setPosMulti12(
    0x01,   4000,
    0x02,  13000 - 17000,
    0x03,  -3100 + 8000,
    0x04,  16626,
    0x05, -11007,
    0x06,  -2102,
    0x07,   2045,
    0x08, -10500,
    0x09, -11000 + 17000,
    0x0A, -11500 - 8000,
    0x0B,  16700,
    0x0C,  -4000,
    3000
  );
}
void moveToPosition3() {
  B3M_setPosMulti12(
    0x01,   4000,
    0x02,  13000 - 14000,
    0x03,  -3100 + 11000,
    0x04,  16626,
    0x05, -11007,
    0x06,  -2102,
    0x07,   2045,
    0x08, -10500,
    0x09, -11000 + 14000,
    0x0A, -11500 - 11000,
    0x0B,  16700,
    0x0C,  -4000,
    3000
  );
}

// ----------------------------
// 从位置 1 运动到位置 2
// ----------------------------
void movePosition1ToPosition2() {
  moveToPosition1();
  delay(3000);   // 运动时间 3000ms，加一点缓冲

 
}
void movePosition2ToPosition3() {
  moveToPosition2();
  delay(3200);   // 运动时间 3000ms，加一点缓冲

  moveToPosition3();
  delay(3200);   
}


// ----------------------------
// Write command，写 1 byte 参数
// ----------------------------
int B3M_WriteCmd(byte id, byte TxData, byte Address) {
  byte txCmd[8];
  byte rxCmd[5];
  unsigned int reData;
  bool flg;

  txCmd[0] = 0x08;
  txCmd[1] = 0x04;
  txCmd[2] = 0x00;
  txCmd[3] = id;
  txCmd[4] = TxData;
  txCmd[5] = Address;
  txCmd[6] = 0x01;
  txCmd[7] = 0x00;

  for (int i = 0; i < 7; i++) {
    txCmd[7] += txCmd[i];
  }

  flg = B3M.synchronize(txCmd, sizeof(txCmd), rxCmd, sizeof(rxCmd));
  if (!flg) return -1;

  reData = rxCmd[2];
  return reData;
}

// ----------------------------
// Multi-position command for 12 servos
// 同一帧发送，12 台电机同时开始运动
// ----------------------------
int B3M_setPosMulti12(byte id1,  int pos1,
                      byte id2,  int pos2,
                      byte id3,  int pos3,
                      byte id4,  int pos4,
                      byte id5,  int pos5,
                      byte id6,  int pos6,
                      byte id7,  int pos7,
                      byte id8,  int pos8,
                      byte id9,  int pos9,
                      byte id10, int pos10,
                      byte id11, int pos11,
                      byte id12, int pos12,
                      int timeMs) {
  byte txCmd[42];
  byte rxDummy[1];

  int16_t p1  = (int16_t)pos1;
  int16_t p2  = (int16_t)pos2;
  int16_t p3  = (int16_t)pos3;
  int16_t p4  = (int16_t)pos4;
  int16_t p5  = (int16_t)pos5;
  int16_t p6  = (int16_t)pos6;
  int16_t p7  = (int16_t)pos7;
  int16_t p8  = (int16_t)pos8;
  int16_t p9  = (int16_t)pos9;
  int16_t p10 = (int16_t)pos10;
  int16_t p11 = (int16_t)pos11;
  int16_t p12 = (int16_t)pos12;
  uint16_t t  = (uint16_t)timeMs;

  txCmd[0] = 0x2A;   // SIZE = 42
  txCmd[1] = 0x06;   // CMD = POSITION
  txCmd[2] = 0x00;   // OPTION

  txCmd[3]  = id1;
  txCmd[4]  = (byte)(p1 & 0xFF);
  txCmd[5]  = (byte)((p1 >> 8) & 0xFF);

  txCmd[6]  = id2;
  txCmd[7]  = (byte)(p2 & 0xFF);
  txCmd[8]  = (byte)((p2 >> 8) & 0xFF);

  txCmd[9]  = id3;
  txCmd[10] = (byte)(p3 & 0xFF);
  txCmd[11] = (byte)((p3 >> 8) & 0xFF);

  txCmd[12] = id4;
  txCmd[13] = (byte)(p4 & 0xFF);
  txCmd[14] = (byte)((p4 >> 8) & 0xFF);

  txCmd[15] = id5;
  txCmd[16] = (byte)(p5 & 0xFF);
  txCmd[17] = (byte)((p5 >> 8) & 0xFF);

  txCmd[18] = id6;
  txCmd[19] = (byte)(p6 & 0xFF);
  txCmd[20] = (byte)((p6 >> 8) & 0xFF);

  txCmd[21] = id7;
  txCmd[22] = (byte)(p7 & 0xFF);
  txCmd[23] = (byte)((p7 >> 8) & 0xFF);

  txCmd[24] = id8;
  txCmd[25] = (byte)(p8 & 0xFF);
  txCmd[26] = (byte)((p8 >> 8) & 0xFF);

  txCmd[27] = id9;
  txCmd[28] = (byte)(p9 & 0xFF);
  txCmd[29] = (byte)((p9 >> 8) & 0xFF);

  txCmd[30] = id10;
  txCmd[31] = (byte)(p10 & 0xFF);
  txCmd[32] = (byte)((p10 >> 8) & 0xFF);

  txCmd[33] = id11;
  txCmd[34] = (byte)(p11 & 0xFF);
  txCmd[35] = (byte)((p11 >> 8) & 0xFF);

  txCmd[36] = id12;
  txCmd[37] = (byte)(p12 & 0xFF);
  txCmd[38] = (byte)((p12 >> 8) & 0xFF);

  txCmd[39] = (byte)(t & 0xFF);
  txCmd[40] = (byte)((t >> 8) & 0xFF);

  txCmd[41] = 0x00;
  for (int i = 0; i < 41; i++) {
    txCmd[41] += txCmd[i];
  }

  bool flg = B3M.synchronize(txCmd, sizeof(txCmd), rxDummy, 0);
  if (!flg) return -1;

  return 0;
}