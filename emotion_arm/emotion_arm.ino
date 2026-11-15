// emotion_arm.ino — 12 个近藤 B3M 伺服的双臂，按情绪做动作
//
// 基于原来的 B3M_ArduinoNanoEvery_setPos_Sample.ino（休息姿势 + 拥抱），接线和设置不变：
//   Mega Serial1 (TX1=18, RX1=19) → RS-485 小板，方向控制 EN = 2 号脚，115200 bps，伺服 ID 1–12
//
// USB 串口命令（115200，每条一行，以换行结束）：
//   HOME            回到休息姿势（原来的 Position 1）
//   ACT <情绪>      happy / surprise / sad / angry / neutral
//   STOP            停止剩下的动作步骤（伺服停在当前目标）
//   FREE            紧急放松：所有伺服断力（手臂会因重力下垂，慎用）
//   PING            回复 PONG
// 回复：READY、OK <命令>、DONE <动作名>、ERR <原因>
//
// 安全：
//   1) 每个伺服的角度被限制在“原程序已经用过的范围”内（休息姿势、拥抱的两个姿势），外加很小的余量。
//      没有在原程序里动过的伺服（ID 1,4,5,6,7,8,11,12）固定在休息姿势。
//   2) 每一段运动的速度不超过原程序最快的那一段（约 17000 / 3000ms），时间太短会被自动拉长。
//   3) 开机后不会自己动，要等收到 HOME 或 ACT 才动。

#include <IcsHardSerialClass.h>

const byte EN_PIN = 2;
const long BAUDRATE = 115200;
const int TIMEOUT = 1000;
IcsHardSerialClass B3M(&Serial1, EN_PIN, BAUDRATE, TIMEOUT);

const byte N = 12;                     // ID 1..12 → 下标 0..11
// ---- 原程序里的三个姿势（单位 0.01°）----
const int16_t REST[N]  = { 4000, 13000,         -3100,        16626, -11007, -2102, 2045, -10500, -11000,         -11500,         16700, -4000 };
const int16_t HUG_A[N] = { 4000, 13000 - 17000, -3100 + 8000,  16626, -11007, -2102, 2045, -10500, -11000 + 17000, -11500 - 8000,  16700, -4000 };
const int16_t HUG_B[N] = { 4000, 13000 - 14000, -3100 + 11000, 16626, -11007, -2102, 2045, -10500, -11000 + 14000, -11500 - 11000, 16700, -4000 };

// 原程序里动过的四个伺服：ID 2、3 是一侧手臂，ID 9、10 是另一侧（左右对称）
const byte SIDE_A[2] = { 2, 3 };
const byte SIDE_B[2] = { 9, 10 };

const int16_t MARGIN = 200;            // 安全范围外加 2°
const float MAX_SPEED = 6.0f;          // 每毫秒最多转 6 个单位（0.06°/ms），原程序最快约 5.7
const int MIN_TIME = 300;

int16_t lim_lo[N], lim_hi[N];
int16_t cur[N];                        // 最近一次发出的目标姿势
bool firstMove = true;                 // 开机后第一次运动：不知道手臂实际在哪，固定用 4 秒慢慢走

// ---------------- 动作 = 一串步骤 ----------------
// 每一步：两侧手臂各自往 HUG_A 方向走多少（0 = 休息，1 = 拥抱第一姿势），
// 或者直接用 HUG_B（拥抱第二姿势）；以及运动时间和停留时间。
struct Step { float a; float b; bool hugB; uint16_t ms; uint16_t holdMs; };

const Step M_NEUTRAL[]  = { {0, 0, false, 1500, 0} };
// 开心：两臂抬起一半，上下摆两次，再放下
const Step M_HAPPY[]    = { {0.5, 0.5, false, 1200, 0}, {0.3, 0.3, false, 500, 0}, {0.5, 0.5, false, 500, 0},
                            {0.3, 0.3, false, 500, 0},  {0.5, 0.5, false, 500, 300}, {0, 0, false, 1500, 0} };
// 惊讶：一只手抬起来（暂用 ID 9/10 这一侧；“捂嘴”需要肘部关节，等确认关节对应关系后再改）
const Step M_SURPRISE[] = { {0, 0.6, false, 1200, 1200}, {0, 0, false, 1500, 0} };
// 伤心：原程序的拥抱（Position 2 → Position 3），抱一会儿再放开
const Step M_SAD[]      = { {1, 1, false, 3000, 200}, {1, 1, true, 3000, 1500}, {0, 0, false, 3000, 0} };
// 生气（“冷静一下”）：两臂稍微抬起，慢慢往下压两次
const Step M_ANGRY[]    = { {0.35, 0.35, false, 1200, 0}, {0.15, 0.15, false, 900, 0}, {0.35, 0.35, false, 900, 0},
                            {0.15, 0.15, false, 900, 300}, {0, 0, false, 1200, 0} };

struct Motion { const char* name; const Step* steps; byte n; };
const Motion MOTIONS[] = {
  { "neutral",  M_NEUTRAL,  sizeof(M_NEUTRAL)  / sizeof(Step) },
  { "happy",    M_HAPPY,    sizeof(M_HAPPY)    / sizeof(Step) },
  { "surprise", M_SURPRISE, sizeof(M_SURPRISE) / sizeof(Step) },
  { "sad",      M_SAD,      sizeof(M_SAD)      / sizeof(Step) },
  { "angry",    M_ANGRY,    sizeof(M_ANGRY)    / sizeof(Step) },
};
const byte N_MOTIONS = sizeof(MOTIONS) / sizeof(Motion);

// 正在执行的动作
const Motion* running = nullptr;
byte stepIdx = 0;
unsigned long stepEnd = 0;

// ---------------- B3M 通信（和原程序相同） ----------------
int B3M_WriteCmd(byte id, byte TxData, byte Address) {
  byte tx[8] = { 0x08, 0x04, 0x00, id, TxData, Address, 0x01, 0x00 };
  byte rx[5];
  for (int i = 0; i < 7; i++) tx[7] += tx[i];
  if (!B3M.synchronize(tx, sizeof(tx), rx, sizeof(rx))) return -1;
  return rx[2];
}

// 12 个伺服同一帧同时开始运动（原程序的 B3M_setPosMulti12，改成数组参数）
int B3M_setPosAll(const int16_t pos[N], uint16_t timeMs) {
  byte tx[42];
  tx[0] = 0x2A; tx[1] = 0x06; tx[2] = 0x00;
  for (byte i = 0; i < N; i++) {
    tx[3 + i * 3] = i + 1;
    tx[4 + i * 3] = (byte)(pos[i] & 0xFF);
    tx[5 + i * 3] = (byte)((pos[i] >> 8) & 0xFF);
  }
  tx[39] = (byte)(timeMs & 0xFF);
  tx[40] = (byte)((timeMs >> 8) & 0xFF);
  tx[41] = 0;
  for (int i = 0; i < 41; i++) tx[41] += tx[i];
  byte rxDummy[1];
  return B3M.synchronize(tx, sizeof(tx), rxDummy, 0) ? 0 : -1;
}

// ---------------- 姿势计算 + 安全限制 ----------------
bool inSide(byte id, const byte side[2]) { return id == side[0] || id == side[1]; }

void makePose(const Step& s, int16_t out[N]) {
  for (byte i = 0; i < N; i++) {
    byte id = i + 1;
    float lam = inSide(id, SIDE_A) ? s.a : inSide(id, SIDE_B) ? s.b : 0;
    if (lam < 0) lam = 0;
    if (lam > 1) lam = 1;
    const int16_t* target = s.hugB ? HUG_B : HUG_A;
    long p = REST[i] + (long)(lam * (target[i] - REST[i]));
    if (p < lim_lo[i]) p = lim_lo[i];
    if (p > lim_hi[i]) p = lim_hi[i];
    out[i] = (int16_t)p;
  }
}

uint16_t safeTime(const int16_t to[N], uint16_t ms) {
  long maxDelta = 0;
  for (byte i = 0; i < N; i++) maxDelta = max(maxDelta, labs((long)to[i] - cur[i]));
  long need = (long)(maxDelta / MAX_SPEED);
  long t = max((long)ms, max(need, (long)MIN_TIME));
  return (uint16_t)min(t, 60000L);
}

void goPose(const int16_t pose[N], uint16_t ms, unsigned long holdMs) {
  uint16_t t = safeTime(pose, ms);
  if (firstMove) { t = max(t, (uint16_t)4000); firstMove = false; }
  B3M_setPosAll(pose, t);
  for (byte i = 0; i < N; i++) cur[i] = pose[i];
  stepEnd = millis() + t + holdMs;
}

void startStep() {
  int16_t pose[N];
  const Step& s = running->steps[stepIdx];
  makePose(s, pose);
  goPose(pose, s.ms, s.holdMs);
}

// ---------------- 命令 ----------------
String line;

void handle(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  String up = cmd; up.toUpperCase();
  if (up == "PING") { Serial.println("PONG"); return; }
  if (up == "STOP") { running = nullptr; Serial.println("OK STOP"); return; }
  if (up == "FREE") {
    running = nullptr;
    for (byte id = 1; id <= N; id++) B3M_WriteCmd(id, 0x02, 0x28);
    Serial.println("OK FREE");
    return;
  }
  if (up == "HOME") cmd = "ACT neutral";
  if (cmd.startsWith("ACT ") || cmd.startsWith("act ")) {
    String name = cmd.substring(4); name.trim(); name.toLowerCase();
    for (byte k = 0; k < N_MOTIONS; k++) {
      if (name == MOTIONS[k].name) {
        if (running) Serial.println(String("ERR busy ") + running->name);
        else {
          running = &MOTIONS[k]; stepIdx = 0; startStep();
          Serial.println(String("OK ") + name);
        }
        return;
      }
    }
    Serial.println(String("ERR unknown motion ") + name);
    return;
  }
  Serial.println(String("ERR unknown command ") + cmd);
}

void setup() {
  Serial.begin(115200);
  B3M.begin();
  Serial1.begin(BAUDRATE, SERIAL_8N1);

  // 安全范围 = 原程序三个姿势的最小值/最大值 ± 余量
  for (byte i = 0; i < N; i++) {
    int16_t lo = min(REST[i], min(HUG_A[i], HUG_B[i]));
    int16_t hi = max(REST[i], max(HUG_A[i], HUG_B[i]));
    lim_lo[i] = lo - MARGIN; lim_hi[i] = hi + MARGIN;
    cur[i] = REST[i];
  }

  // 和原程序一样的初始化：Free → 运动模式 Even → 增益预设 0 → Normal
  for (byte id = 1; id <= N; id++) {
    B3M_WriteCmd(id, 0x02, 0x28);
    B3M_WriteCmd(id, 0x01, 0x29);
    B3M_WriteCmd(id, 0x00, 0x5C);
    B3M_WriteCmd(id, 0x00, 0x28);
    delay(20);
  }
  Serial.println("READY");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { handle(line); line = ""; }
    else if (line.length() < 40) line += c;
  }
  if (running && (long)(millis() - stepEnd) >= 0) {
    stepIdx++;
    if (stepIdx >= running->n) {
      Serial.println(String("DONE ") + running->name);
      running = nullptr;
    } else startStep();
  }
}
