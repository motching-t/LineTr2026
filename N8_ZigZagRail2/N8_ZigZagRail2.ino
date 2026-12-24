// N8_ZigZagRail2  (改良版: S1で開始 / 外側センサでゴール停止)
// 保存時は、フォルダ名とファイル名を同名にする(空白・先頭数字なし)

// ---------- ピン・定数 ----------
const int LED_PIN  = 13;
const int M1_D_PIN = 4;    // M1 方向
const int M1_S_PIN = 5;    // M1 速度
const int M2_S_PIN = 6;    // M2 速度
const int M2_D_PIN = 7;    // M2 方向
const int PB_PIN   = 7;    // ボタン用アナログ入力 A7

const int S_CL_PIN = 12;   // 内側 左
const int S_CR_PIN = 11;   // 内側 右
const int S_OL_PIN = 10;   // 外側 左
const int S_OR_PIN = 9;    // 外側 右

const int WHITE = HIGH;    // 明 -> HIGH
const int BLACK = LOW;     // 暗 -> LOW

const int SPEED_H = 255;
const int SPEED_M = 100;
const int SPEED_Z = 0;
const int FWD = 1;
const int BWD = -1;
const int MOTOR_L = 2;
const int MOTOR_R = 1;

const int GOAL_COUNT = 3;  // 外側が黒黒になる連続回数(実機で調整)
int goalCount = 0;

// ---------- 用意された関数(テキストのまま) ----------
void ledBlinkN(int count, int onTime, int offTime) {
  int i;
  for (i = 0; i < count; i++) {
    digitalWrite(LED_PIN, HIGH);
    delay(onTime);
    digitalWrite(LED_PIN, LOW);
    delay(offTime);
  }
}

void moveM(int motor, int dir, int speed) {
  static int oldM_dir[2]   = {0, 0};
  static int oldM_speed[2] = {0, 0};
  int M_S_PIN[2];
  int M_D_PIN[2];
  M_S_PIN[0] = M1_S_PIN;
  M_S_PIN[1] = M2_S_PIN;
  M_D_PIN[0] = M1_D_PIN;
  M_D_PIN[1] = M2_D_PIN;

  if ((oldM_dir[motor] != dir) &&
      (oldM_speed[motor] != SPEED_Z) &&
      (speed != SPEED_Z)) {   // 逆転するときは一旦停止
    analogWrite(M_S_PIN[motor], SPEED_Z);
    delay(100);
  }
  digitalWrite(M_D_PIN[motor], dir);
  analogWrite(M_S_PIN[motor], speed);
  oldM_dir[motor]   = dir;
  oldM_speed[motor] = speed;
}

int getPB() {
  const int KEY_SENS_V[6] = {0, 30, 150, 360, 535, 760};
  const int KEY_KEEP = 100;
  int keyVolt;
  int i = 6;
  int oldI = 0;

  while (i != oldI) {
    oldI = i;
    delay(KEY_KEEP);
    keyVolt = analogRead(PB_PIN);
    for (i = 1; i < 6; i++) {
      if (keyVolt < KEY_SENS_V[i]) {
        break;
      }
    }
  }
  if (i == 6) {
    i = 0;
  }
  return i;
}

int wakeUp(int s) {
  int keyIn;
  while (true) {
    ledBlinkN(1, 250, 250);   // 待機中はLED点滅
    keyIn = getPB();
    if (keyIn == 0) {
      continue;
    }
    if (keyIn <= s) {
      break;
    }
  }
  return keyIn;
}

// ---------- 本体 ----------
void setup() {
  pinMode(LED_PIN, OUTPUT);
  pinMode(M1_D_PIN, OUTPUT);
  pinMode(M2_D_PIN, OUTPUT);
  pinMode(S_CR_PIN, INPUT);
  pinMode(S_CL_PIN, INPUT);
  pinMode(S_OR_PIN, INPUT);   // 追加
  pinMode(S_OL_PIN, INPUT);   // 追加
  wakeUp(1);                  // 追加: S1 で走行開始
}

void loop() {
  int readSCR = digitalRead(S_CR_PIN);
  int readSCL = digitalRead(S_CL_PIN);
  int readSOR = digitalRead(S_OR_PIN);
  int readSOL = digitalRead(S_OL_PIN);

  // ゴール判定: 外側が両方黒の状態が連続したら停止
  if (readSOR == BLACK && readSOL == BLACK) {
    goalCount++;
  } else {
    goalCount = 0;
  }
  if (goalCount >= GOAL_COUNT) {
    moveM(MOTOR_L, FWD, SPEED_Z);
    moveM(MOTOR_R, FWD, SPEED_Z);
    ledBlinkN(5, 500, 500);
    while (true) {
      ledBlinkN(1, 2000, 1000);   // 停止したまま待機
    }
  }

  // ライントレース
  if (readSCR == WHITE && readSCL == BLACK) {
    moveM(MOTOR_L, FWD, SPEED_Z);
    moveM(MOTOR_R, FWD, SPEED_H);
  }
  else if (readSCR == BLACK && readSCL == WHITE) {
    moveM(MOTOR_R, FWD, SPEED_Z);
    moveM(MOTOR_L, FWD, SPEED_H);
  }
  else {                          // 白白: 直進 / 黒黒: 直進
    moveM(MOTOR_L, FWD, SPEED_H);
    moveM(MOTOR_R, FWD, SPEED_H);
  }
}