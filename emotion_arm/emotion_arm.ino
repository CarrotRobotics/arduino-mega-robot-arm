// emotion_arm.ino v2 — 12 个近藤 B3M 伺服的双臂，按情绪做动作
// v6 (2026-11-16)：休息姿势 = 写死的 USER_REST（用户手摆、开机读出）；开机原地定住不跳，第一次动作慢慢回到休息姿势；读不到的伺服不控制。
//
// 接线（不变）：Mega Serial1 (TX1=18, RX1=19) → 转换小板（红色开关拨在“能回读”的一侧），方向控制 EN = 2 号脚，115200 bps
//
// USB 串口命令（115200，每条一行，以换行结束）：
//   ACT <情绪>      happy / surprise / sad / angry / neutral
//   HOME            回到休息姿势（= 开机时读到的姿势）
//   SCALE <0~1>     动作幅度（默认 0.3 = 原动作的 30%，先小后大）
//   POS             重新读一遍所有伺服角度并打印（不动）
//   SETREST         临时把“现在的姿势”设为休息姿势（只在内存里，重启后恢复 USER_REST）
//   STOP            停止剩下的动作步骤
//   FREE            紧急放松：所有伺服断力（手臂会因重力下垂，慎用）
//   JOG <id> <度>   只动一个伺服：在当前位置上转 <度>（每次最多 ±20°，累计离开休息姿势最多 ±180°）
//   DELTA           打印每个伺服“当前目标 − 休息姿势”（单位 0.01°），用来记录新姿势
//   TEACH [id ...]  放松这些伺服（默认右手 1 2 3 4 5），用手摆姿势；先托住手臂！
//   HOLD            读出放松伺服的当前位置，原地定住（不跳），之后用 DELTA 读姿势
//   RELAX ON|OFF    动作做完后放松（默认 ON）。流程：定住 → 回休息姿势定住 → 动作 → 3 秒慢慢回休息姿势 → 放松
//   PING            回复 PONG
// 回复：READY / OK ... / DONE <动作> / ERR ...
//
// 安全：
//   1) 开机先读角度 → 把读到的值写成目标位置 → 再进入出力模式，所以上电不跳。
//   2) 读不到角度的伺服（例如 6、7 号）完全不发指令。抱抱用的 2、3、9、10 号缺任何一个就拒绝动作。
//   3) 动作 = 休息姿势 + 原程序的角度变化 × SCALE；每个伺服限制在“休息/拥抱姿势”的范围 ±2° 内。
//   4) 速度不超过原程序最快的一段；开机后第一次运动至少 4 秒。

const byte EN_PIN = 2;
const long BAUDRATE = 115200;
const byte N = 12;

// ---- 原程序的三个姿势（只用来算“角度变化”）----
const int16_t REST0[N]  = { 4000, 13000,         -3100,        16626, -11007, -2102, 2045, -10500, -11000,         -11500,         16700, -4000 };
const int16_t HUGA0[N]  = { 4000, 13000 - 17000, -3100 + 8000,  16626, -11007, -2102, 2045, -10500, -11000 + 17000, -11500 - 8000,  16700, -4000 };
const int16_t HUGB0[N]  = { 4000, 13000 - 14000, -3100 + 11000, 16626, -11007, -2102, 2045, -10500, -11000 + 14000, -11500 - 11000, 16700, -4000 };

// 用户手摆的休息姿势（2026-11-16 多次开机读到的值；6、7 号不存在）
const int16_t USER_REST[N] = { 4077, 13133, -2961, 16535, -11053, 0, 0, 6862, -10981, 7388, 8683, 1054 };
const long REST_SANITY = 18500;        // 开机时离休息姿势超过 185° 就拒绝动作（JOG 最多 180°，再多就可能是被重装过）

// 右手“竖大拇指”（2026-11-16 用 JOG 摆出、DELTA 读出；相对休息姿势，单位 0.01°）
const int16_t THUMB_D[N] = { -3000, -6000, 2000, -8000, 9000, 0, 0, 0, 0, 0, 0, 0 };
// 右手放到胸口（惊讶；2026-11-16 用 TEACH 手摆、DELTA 读出；左手下沉的小值不计）
const int16_t CHEST_D[N] = { -4797, -17046, 14017, -6304, 13517, 0, 0, 0, 0, 0, 0, 0 };
const int16_t* const POSES[] = { THUMB_D, CHEST_D };

const byte SIDE_A[2] = { 2, 3 };
const byte SIDE_B[2] = { 9, 10 };
const byte NEEDED[4] = { 2, 3, 9, 10 };

const int16_t MARGIN = 200;
const float MAX_SPEED = 6.0f;
const int MIN_TIME = 300;
const uint16_t RETURN_MIN_MS = 3000;   // 动作最后“回到休息姿势”这一步至少 3 秒（慢慢回）
const int16_t JOG_STEP_MAX = 2000;     // 一次 JOG 最多 20°
const long JOG_TOTAL_MAX = 18000;      // 累计离开休息姿势最多 180°

int16_t rest[N];          // 休息姿势 = 开机读到的
bool present[N];          // 是否读到了
int16_t lim_lo[N], lim_hi[N];
int16_t cur[N];
bool firstMove = true;
bool armOK = false;
float scaleAmp = 1.0f;
bool teachMask[N];       // 正在 TEACH（放松）的伺服
bool teaching = false;
bool relaxIdle = true;   // 动作做完、慢慢回到休息姿势后再放松（开机时不放松，避免从任意姿势掉下来）
bool relaxed = false;    // 现在是否处于放松状态
bool preRest = false;    // 动作开始前，先回到休息姿势这一步   // 拥抱和竖大拇指都在 100% 下验证过

// ---------------- 动作 ----------------
struct Step { float a; float b; bool hugB; uint16_t ms; uint16_t holdMs; const int16_t* pose; };  // pose 非空：休息姿势 + pose
const Step M_NEUTRAL[]  = { {0, 0, false, 1500, 0, nullptr} };
// 开心：右手竖大拇指（2 秒摆好，保持 1.5 秒，2 秒放下）
const Step M_HAPPY[]    = { {0, 0, false, 2000, 1500, THUMB_D}, {0, 0, false, 2000, 0, nullptr} };
// 惊讶：右手放到胸口（受速度上限约 2.8 秒到位），保持 1.5 秒，再放下
const Step M_SURPRISE[] = { {0, 0, false, 1000, 1500, CHEST_D}, {0, 0, false, 2000, 0, nullptr} };
const Step M_SAD[]      = { {1, 1, false, 3000, 200}, {1, 1, true, 3000, 1500}, {0, 0, false, 3000, 0} };
const Step M_ANGRY[]    = { {0.7, 0.7, false, 1500, 0}, {0.35, 0.35, false, 900, 0}, {0.7, 0.7, false, 900, 0},
                            {0.35, 0.35, false, 900, 300}, {0, 0, false, 3000, 0} };
struct Motion { const char* name; const Step* steps; byte n; };
const Motion MOTIONS[] = {
  { "neutral",  M_NEUTRAL,  sizeof(M_NEUTRAL)  / sizeof(Step) },
  { "happy",    M_HAPPY,    sizeof(M_HAPPY)    / sizeof(Step) },
  { "surprise", M_SURPRISE, sizeof(M_SURPRISE) / sizeof(Step) },
  { "sad",      M_SAD,      sizeof(M_SAD)      / sizeof(Step) },
  { "angry",    M_ANGRY,    sizeof(M_ANGRY)    / sizeof(Step) },
};
const byte N_MOTIONS = sizeof(MOTIONS) / sizeof(Motion);
const Motion* running = nullptr;
byte stepIdx = 0;
unsigned long stepEnd = 0;

// ---------------- B3M 通信（直接收发，不用 ICS 库） ----------------
void busSend(const byte* tx, byte len) {
  while (Serial1.available()) Serial1.read();
  digitalWrite(EN_PIN, HIGH);
  Serial1.write(tx, len);
  Serial1.flush();
  digitalWrite(EN_PIN, LOW);
}

// 等待 len 字节，最多 ms 毫秒；返回收到的字节数
byte busRecv(byte* rx, byte len, unsigned int ms) {
  unsigned long t0 = millis();
  byte k = 0;
  while (k < len && millis() - t0 < ms) {
    if (Serial1.available()) rx[k++] = Serial1.read();
  }
  return k;
}

bool b3mReadPos(byte id, int16_t& pos) {
  byte tx[7] = { 0x07, 0x03, 0x00, id, 0x2C, 0x02, 0x00 };
  for (int i = 0; i < 6; i++) tx[6] += tx[i];
  for (byte attempt = 0; attempt < 3; attempt++) {
    busSend(tx, 7);
    byte rx[7];
    if (busRecv(rx, 7, 30) == 7 && rx[0] == 0x07 && rx[1] == 0x83 && rx[3] == id) {
      byte sum = 0; for (int i = 0; i < 6; i++) sum += rx[i];
      if (sum == rx[6]) { pos = (int16_t)(rx[4] | (rx[5] << 8)); return true; }
    }
    delay(5);
  }
  return false;
}

// WRITE 1 字节
void b3mWrite1(byte id, byte data, byte addr) {
  byte tx[8] = { 0x08, 0x04, 0x00, id, data, addr, 0x01, 0x00 };
  for (int i = 0; i < 7; i++) tx[7] += tx[i];
  busSend(tx, 8);
  byte rx[5]; busRecv(rx, 5, 20);
}

// WRITE 2 字节（int16，例如目标位置 0x2A）
void b3mWrite2(byte id, int16_t v, byte addr) {
  byte tx[9] = { 0x09, 0x04, 0x00, id, (byte)(v & 0xFF), (byte)((v >> 8) & 0xFF), addr, 0x01, 0x00 };
  for (int i = 0; i < 8; i++) tx[8] += tx[i];
  busSend(tx, 9);
  byte rx[5]; busRecv(rx, 5, 20);
}

// 多个伺服同一帧开始运动（只发给 present 的伺服）
void b3mSetPosPresent(const int16_t pos[N], uint16_t timeMs) {
  byte tx[6 + 3 * N];
  byte n = 0;
  tx[1] = 0x06; tx[2] = 0x00;
  for (byte i = 0; i < N; i++) {
    if (!present[i]) continue;
    tx[3 + n * 3] = i + 1;
    tx[4 + n * 3] = (byte)(pos[i] & 0xFF);
    tx[5 + n * 3] = (byte)((pos[i] >> 8) & 0xFF);
    n++;
  }
  if (n == 0) return;
  byte len = 6 + 3 * n;
  tx[0] = len;
  tx[3 + n * 3] = (byte)(timeMs & 0xFF);
  tx[4 + n * 3] = (byte)((timeMs >> 8) & 0xFF);
  byte sum = 0; for (byte i = 0; i < len - 1; i++) sum += tx[i];
  tx[len - 1] = sum;
  busSend(tx, len);           // 多 ID 指令没有回话
}

// 单个伺服 SET POSITION（有回话）
void b3mSetPos1(byte id, int16_t pos, uint16_t timeMs) {
  byte tx[9] = { 0x09, 0x06, 0x00, id, (byte)(pos & 0xFF), (byte)((pos >> 8) & 0xFF), (byte)(timeMs & 0xFF), (byte)((timeMs >> 8) & 0xFF), 0x00 };
  for (int i = 0; i < 8; i++) tx[8] += tx[i];
  busSend(tx, 9);
  byte rx[5]; busRecv(rx, 5, 20);
}

// ---------------- 姿势 ----------------
bool inSide(byte id, const byte side[2]) { return id == side[0] || id == side[1]; }

void computeLimits() {
  for (byte i = 0; i < N; i++) {
    long a = rest[i];
    long b = rest[i] + (long)(scaleAmp * (HUGA0[i] - REST0[i]));
    long c = rest[i] + (long)(scaleAmp * (HUGB0[i] - REST0[i]));
    long lo = min(a, min(b, c)), hi = max(a, max(b, c));
    for (byte k = 0; k < sizeof(POSES) / sizeof(POSES[0]); k++) {
      long d = rest[i] + (long)(scaleAmp * POSES[k][i]);
      lo = min(lo, d); hi = max(hi, d);
    }
    lo -= MARGIN; hi += MARGIN;
    lim_lo[i] = (int16_t)max(lo, -32000L);
    lim_hi[i] = (int16_t)min(hi, 32000L);
  }
}

void makePose(const Step& s, int16_t out[N]) {
  if (s.pose) {
    for (byte i = 0; i < N; i++) {
      long p = rest[i] + (long)(scaleAmp * s.pose[i]);
      if (p < lim_lo[i]) p = lim_lo[i];
      if (p > lim_hi[i]) p = lim_hi[i];
      out[i] = (int16_t)p;
    }
    return;
  }
  for (byte i = 0; i < N; i++) {
    byte id = i + 1;
    float lam = inSide(id, SIDE_A) ? s.a : inSide(id, SIDE_B) ? s.b : 0;
    if (lam < 0) lam = 0;
    if (lam > 1) lam = 1;
    const int16_t* tgt = s.hugB ? HUGB0 : HUGA0;
    long p = rest[i] + (long)(lam * scaleAmp * (tgt[i] - REST0[i]));
    if (p < lim_lo[i]) p = lim_lo[i];
    if (p > lim_hi[i]) p = lim_hi[i];
    out[i] = (int16_t)p;
  }
}

uint16_t safeTime(const int16_t to[N], uint16_t ms) {
  long maxDelta = 0;
  for (byte i = 0; i < N; i++) if (present[i]) maxDelta = max(maxDelta, labs((long)to[i] - cur[i]));
  long need = (long)(maxDelta / MAX_SPEED);
  long t = max((long)ms, max(need, (long)MIN_TIME));
  return (uint16_t)min(t, 60000L);
}

void goPose(const int16_t pose[N], uint16_t ms, unsigned long holdMs) {
  uint16_t t = safeTime(pose, ms);
  if (firstMove) { t = max(t, (uint16_t)4000); firstMove = false; }
  b3mSetPosPresent(pose, t);
  for (byte i = 0; i < N; i++) cur[i] = pose[i];
  stepEnd = millis() + t + holdMs;
}

void startStep() {
  int16_t pose[N];
  makePose(running->steps[stepIdx], pose);
  uint16_t ms = running->steps[stepIdx].ms;
  if (stepIdx == running->n - 1 && ms < RETURN_MIN_MS) ms = RETURN_MIN_MS;   // 最后一步慢慢回到休息姿势
  goPose(pose, ms, running->steps[stepIdx].holdMs);
}

// 读所有角度到 out[]，更新 present[]；打印
void readAll(int16_t out[N], bool updatePresent) {
  for (byte i = 0; i < N; i++) {
    int16_t p;
    bool ok = b3mReadPos(i + 1, p);
    if (updatePresent) present[i] = ok;
    if (ok) out[i] = p;
    Serial.print("POS "); Serial.print(i + 1); Serial.print(' ');
    if (ok) Serial.println(p); else Serial.println("none");
  }
}

bool checkNeeded() {
  for (byte k = 0; k < 4; k++) if (!present[NEEDED[k] - 1]) return false;
  return true;
}

// 放松所有读得到的伺服
void relaxAll() {
  for (byte i = 0; i < N; i++) if (present[i]) b3mWrite1(i + 1, 0x02, 0x28);   // Free
  relaxed = true;
  Serial.println("RELAXED");
}

// 从放松状态恢复：读当前位置 → 目标 = 当前 → Normal（不跳）
void wakeAll() {
  if (!relaxed) return;
  for (byte i = 0; i < N; i++) {
    if (!present[i]) continue;
    int16_t p;
    if (b3mReadPos(i + 1, p)) cur[i] = p;
    b3mWrite2(i + 1, cur[i], 0x2A);
    b3mWrite1(i + 1, 0x00, 0x28);   // Normal
  }
  relaxed = false;
}

// ---------------- 命令 ----------------
String line;

void handle(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  String up = cmd; up.toUpperCase();
  if (up == "PING") { Serial.println("PONG"); return; }
  if (up == "STOP") { running = nullptr; preRest = false; Serial.println("OK STOP"); return; }
  if (up == "FREE") {
    running = nullptr;
    for (byte id = 1; id <= N; id++) if (present[id - 1]) b3mWrite1(id, 0x02, 0x28);
    armOK = false;
    Serial.println("OK FREE (reset the board to use again)");
    return;
  }
  if (up == "POS") { int16_t tmp[N]; readAll(tmp, false); Serial.println("OK POS"); return; }
  if (up.startsWith("SCALE")) {
    if (running) { Serial.println("ERR busy"); return; }
    float s = cmd.substring(5).toFloat();
    if (s < 0.05f || s > 1.0f) { Serial.println("ERR scale must be 0.05..1"); return; }
    scaleAmp = s; computeLimits();
    Serial.print("OK SCALE "); Serial.println(scaleAmp, 2);
    return;
  }
  if (up == "SETREST") {
    if (running) { Serial.println("ERR busy"); return; }
    int16_t tmp[N]; readAll(tmp, false);
    for (byte i = 0; i < N; i++) if (present[i]) { rest[i] = tmp[i]; cur[i] = tmp[i]; }
    computeLimits();
    armOK = checkNeeded();
    Serial.println("OK SETREST (RAM only, lost on reset)");
    return;
  }
  if (up.startsWith("JOG")) {
    if (!armOK) { Serial.println("ERR arm not ready"); return; }
    if (teaching) { Serial.println("ERR teaching: send HOLD first"); return; }
    if (running) { Serial.println("ERR busy"); return; }
    String rest_ = cmd.substring(3); rest_.trim();
    int sp = rest_.indexOf(' ');
    if (sp < 0) { Serial.println("ERR usage: JOG id deg"); return; }
    int id = rest_.substring(0, sp).toInt();
    float deg = rest_.substring(sp + 1).toFloat();
    if (id < 1 || id > N || !present[id - 1]) { Serial.println("ERR no such servo"); return; }
    long d = (long)(deg * 100.0f);
    if (d > JOG_STEP_MAX || d < -JOG_STEP_MAX) { Serial.println("ERR max 20 deg per JOG"); return; }
    wakeAll();
    long tgt = (long)cur[id - 1] + d;
    if (labs(tgt - rest[id - 1]) > JOG_TOTAL_MAX) { Serial.println("ERR would exceed 180 deg from rest"); return; }
    uint16_t t = (uint16_t)max((long)500, (long)(labs(d) / MAX_SPEED));
    b3mSetPos1(id, (int16_t)tgt, t);
    cur[id - 1] = (int16_t)tgt;
    firstMove = false;
    Serial.print("OK JOG "); Serial.print(id); Serial.print(" delta "); Serial.println((int)(tgt - rest[id - 1]));
    return;
  }
  if (up.startsWith("TEACH")) {
    if (!armOK) { Serial.println("ERR arm not ready"); return; }
    if (running) { Serial.println("ERR busy"); return; }
    wakeAll();
    for (byte i = 0; i < N; i++) teachMask[i] = false;
    String ids = cmd.substring(5); ids.trim();
    if (ids.length() == 0) ids = "1 2 3 4 5";
    int count = 0;
    while (ids.length() > 0) {
      int sp = ids.indexOf(' ');
      String tok = sp < 0 ? ids : ids.substring(0, sp);
      ids = sp < 0 ? String("") : ids.substring(sp + 1); ids.trim();
      int id = tok.toInt();
      if (id >= 1 && id <= N && present[id - 1]) { teachMask[id - 1] = true; count++; }
    }
    if (count == 0) { Serial.println("ERR no valid servo"); return; }
    for (byte i = 0; i < N; i++) if (teachMask[i]) b3mWrite1(i + 1, 0x02, 0x28);   // Free
    teaching = true;
    Serial.print("OK TEACH free:");
    for (byte i = 0; i < N; i++) if (teachMask[i]) { Serial.print(' '); Serial.print(i + 1); }
    Serial.println();
    return;
  }
  if (up == "HOLD") {
    if (!teaching) { Serial.println("ERR not teaching"); return; }
    for (byte i = 0; i < N; i++) {
      if (!teachMask[i]) continue;
      int16_t p;
      if (!b3mReadPos(i + 1, p)) { Serial.print("ERR read "); Serial.println(i + 1); continue; }
      b3mWrite2(i + 1, p, 0x2A);          // 目标 = 当前
      b3mWrite1(i + 1, 0x00, 0x28);       // Normal
      long lim = rest[i] + JOG_TOTAL_MAX;  // 记录（超出 ±180° 也照样定住，但提示）
      if (labs((long)p - rest[i]) > JOG_TOTAL_MAX) { Serial.print("WARN "); Serial.print(i + 1); Serial.println(" is >180 deg from rest"); }
      (void)lim;
      cur[i] = p;
    }
    teaching = false;
    firstMove = false;
    Serial.println("OK HOLD");
    return;
  }
  if (up == "RELAX ON")  { relaxIdle = true;  if (!running && !teaching) relaxAll(); Serial.println("OK RELAX ON"); return; }
  if (up == "RELAX OFF") { relaxIdle = false; wakeAll(); Serial.println("OK RELAX OFF"); return; }
  if (up == "DELTA") {
    Serial.print("DELTA");
    for (byte i = 0; i < N; i++) { Serial.print(' '); if (present[i]) Serial.print((int)(cur[i] - rest[i])); else Serial.print('x'); }
    Serial.println();
    return;
  }
  if (up == "HOME") cmd = "ACT neutral";
  if (cmd.startsWith("ACT ") || cmd.startsWith("act ")) {
    if (!armOK) { Serial.println("ERR arm not ready (servo 2/3/9/10 not readable)"); return; }
    if (teaching) { Serial.println("ERR teaching: send HOLD first"); return; }
    String name = cmd.substring(4); name.trim(); name.toLowerCase();
    for (byte k = 0; k < N_MOTIONS; k++) {
      if (name == MOTIONS[k].name) {
        if (running) Serial.println(String("ERR busy ") + running->name);
        else {
          // 固定流程：读当前位置并原地定住 → 慢慢回到休息姿势 → 做动作 → 回到休息姿势 → 放松
          wakeAll();
          running = &MOTIONS[k]; stepIdx = 0;
          long maxd = 0;
          for (byte i = 0; i < N; i++) if (present[i]) maxd = max(maxd, labs((long)cur[i] - rest[i]));
          if (maxd > 100) { preRest = true; goPose(rest, 1500, 300); }   // 偏离休息姿势超过 1° 才需要
          else { preRest = false; startStep(); }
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
  pinMode(EN_PIN, OUTPUT); digitalWrite(EN_PIN, LOW);
  Serial1.begin(BAUDRATE, SERIAL_8N1);
  delay(500);

  // 1) 读开机姿势；休息姿势用写死的 USER_REST（不再用开机姿势），开机先原地定住
  int16_t now[N];
  readAll(now, true);
  armOK = checkNeeded();
  for (byte i = 0; i < N; i++) {
    rest[i] = USER_REST[i];
    cur[i] = present[i] ? now[i] : USER_REST[i];
    if (present[i] && labs((long)now[i] - USER_REST[i]) > REST_SANITY) {
      Serial.print("ERR servo "); Serial.print(i + 1); Serial.println(" is >185 deg from USER_REST -> motions disabled");
      armOK = false;
    }
  }

  // 2) 读到的伺服：先 Free → 目标位置 = 当前位置 → 运动模式 → 增益 → Normal（出力），所以不会跳
  for (byte id = 1; id <= N; id++) {
    if (!present[id - 1]) continue;
    b3mWrite1(id, 0x02, 0x28);              // Free
    b3mWrite2(id, cur[id - 1], 0x2A);       // 目标位置 = 当前位置（不跳）
    b3mWrite1(id, 0x01, 0x29);              // 运动模式 Even（同原程序）
    b3mWrite1(id, 0x00, 0x5C);              // 增益预设 0（同原程序）
    b3mWrite1(id, 0x00, 0x28);              // Normal
    delay(20);
  }
  computeLimits();

  if (armOK) Serial.println("READY");
  else Serial.println("READY but motions disabled (see ERR above)");
  Serial.print("SCALE "); Serial.println(scaleAmp, 2);
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { handle(line); line = ""; }
    else if (line.length() < 40) line += c;
  }
  if (running && (long)(millis() - stepEnd) >= 0) {
    if (preRest) { preRest = false; startStep(); return; }
    stepIdx++;
    if (stepIdx >= running->n) { Serial.println(String("DONE ") + running->name); running = nullptr; if (relaxIdle && !teaching) relaxAll(); }
    else startStep();
  }
}
