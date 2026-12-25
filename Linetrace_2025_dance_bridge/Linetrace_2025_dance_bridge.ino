// N10veru + Bridge#1 ショートカット
//
// 追加した動作 (それ以外は元の Linetrace_2025_dance.ino と同じ):
//   Phase 0: 左ラインを上り、Bridge#1 の左端(右側にだけ横線)で右折して橋へ入る
//   Phase 1: 橋を走り、右端(縦ラインにぶつかり4つとも黒)で右折して南へ
//   Phase 2: 以降は元のループ処理 + ゴール(全黒)でダンス → 停止
//   Phase 0, 1 の間は元の switch 処理(ループ判定・全黒でダンス)を使わない。

const int LED_PIN  = 13;  //LED Pin
const int M1_D_PIN  = 4;  //M1 Direction Pin
const int M1_S_PIN  = 5;  //M1 Speed Pin
const int M2_S_PIN  = 6;  //M2 Speed Pin
const int M2_D_PIN  = 7;  //M2 Direction Pin
const int S_CR_PIN  =11;  //Sensor CenterR Pin
const int S_CL_PIN  =12;  //Sensor CenterL Pin
const int S_OR_PIN  = 9;  //Sensor OuterR Pin
const int S_OL_PIN = 10;  //Sensor OuterL Pin
const int SPEED_H = 255;
const int SPEED_M = 100;
const int SPEED_Z   = 0;
const int FWD       = HIGH; //LOW  if it go reverse 
const int BWD       = LOW;  //HIGH if it goes reverse
const int MOTOR_L   = 1;    //Motor selection parameter Left
const int MOTOR_R   = 0;    //Motor selection parameter Right
const int BLACK   = LOW;
const int WHITE  = HIGH;

const int PB_PIN      =  7;
int stopflag = 0;
int cntLoop = 0;
// 元のスケッチは cntLoop == 2 (3つ目の分岐)を「左コーナー」として左へ曲がる処理にしていた。
// このコースの3つ目の分岐は Branch#1 (左に出る行き止まりの枝)なので、左へ曲がると枝に入ってしまう。
// そのため特別扱いを無効にして、他のループと同じ「回避」処理にする。(元の動作に戻すなら 2)
const int CORNER_LOOP = -1;
// loop#2 を通過してから Branch#1 を通過するまで cntLoop はこの値になる
const int BRANCH_LOOP = 2;
// loop#3 通過前(Branch#1 通過後)の cntLoop の値
const int LOOP3_COUNT = 2;
// Branch#1 を通過してから、この時間が過ぎたら右センサを無視する(接点で内側右だけが先に黒になっても右へ曲がらない)
// 短すぎると corner#7 の右カーブの途中で右センサを無視してコースアウトする。長すぎると効果がない。
const unsigned long LOOP3_ARM_MS = 1200;
// 右側に接するループ(loop#2, loop#3)の付け根の回避用
const int RLOOP_A_COUNT = 1;                    // loop#2 通過前の cntLoop の値
const int RLOOP_B_COUNT = 3;                    // loop#3 通過前の cntLoop の値
const unsigned long RLOOP_WINDOW_MS = 600;      // 0101 を見てから 0110 を待つ有効時間
boolean rightLoopSeen = false;                  // 0101 を検出済みか
unsigned long rightLoopTime = 0;                // 最後に 0101 / 0110 を見た時刻
int prevCntLoop = 0;                            // cntLoop の変化検出用
unsigned long cntChangeTime = 0;                // cntLoop が最後に変わった時刻
// loop#1 (左側に接するループ) 用
const int LOOP1_COUNT = 0;                      // loop#1 通過前の cntLoop の値
const unsigned long LOOP1_ARM_MS = 600;         // 橋を出てからこの時間(corner#5 を抜けるまで)は loop#1 の処理をしない
unsigned long mainStartTime = 0;                // 橋を出た時刻
int flgL[] = {0, 0};
int flgR[] = {0, 0};
int flgCorner = 0;

 int sensorValue;

 int readSCR;
 int readSCL;
 int readSOR;
 int readSOL;
 int flgCR = 0;
 int flgCL = 0;
 int leftcornervalue = 0;

// !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
const int DIRECT = 1;  // CHECK !!!!!!!!!!!
const int LOOP = 2;

int initialB;
int lineP;
int modeTRACK;

const int M_RH = 1;
const int M_LH = 2;

// ---------- Bridge#1 ショートカット用 ----------
const int PH_TO_BRIDGE = 0;   // 左ラインを上って橋の左端を探す
const int PH_ON_BRIDGE = 1;   // 橋を走って右端を探す
const int PH_MAIN      = 2;   // 橋のあと(元の処理)
int bridgePhase = PH_TO_BRIDGE;
int tCount = 0;               // T字検出の連続回数

// 調整用パラメータ
const int PREROLL_SPEED = 150;                 // 右折前に少し前進する速度
const int PREROLL_MS    = 80;                  // 前進時間 (センサ列から車軸までの距離ぶん)
const int PIVOT_SPEED   = 255;                 // その場右旋回の速度
const unsigned long PIVOT_TIMEOUT_MS = 700;    // 旋回の最大時間
const unsigned long T_WAIT_MS = 3000;          // T字路で停止して待つ時間 [ms]
const int T_CONFIRM     = 3;                 // T字検出に必要な連続検出回数

unsigned long loop3time;
const unsigned long LOOP3_TIME_MS = 8000;

// ledBlinkN
// const int LED_PIN = 13;
// pinMode (LED_PIN, OUTPUT);

int  getPB ()  {             // Sense Key in pin and get number
  const int KEY_SENS_V[6]   ={0, 30, 150, 360, 535, 760}; // threshold voltage
  const int KEY_KEEP  = 100;  //Key button must be kept for 100ms 
  int       keyVolt;
  int       i     = 6;        //initial value not to exit loop at first time 
  int       oldI  = 0;        //initial value not to exit loop at first time

  while (i != oldI) {         //loop until i equals to previous i (oldI) 
    oldI = i;                 // memorize key num candidate in oldI
    delay (KEY_KEEP);         // supress chattering
    keyVolt = analogRead(PB_PIN);     // read Volt from the button
    for (i = 1; i < 6; i++)   {       // 1- 5 out of 0 -5
      if (keyVolt < KEY_SENS_V[i]) {      //key number is identified  
        break;  
      }
    }                         // exit after key num is identified as i  
  }                           // exit when i=oldI  (key_num is kept for delay)
  if (i == 6) {               // PB is not pushed
    i = 0;
  }
  return i;                    
}

void ledBlinkN(int count, int onTime, int offTime) {
 int i;
 for (i = 0; i < count; i++) {
    digitalWrite (LED_PIN, HIGH);
    delay (onTime);
    digitalWrite (LED_PIN, LOW);
    delay (offTime);
  }
}

void moveM (int motor, int dir, int speed) {
 static int oldM_dir[2] = {0, 0};
 static int oldM_speed[2] = {0, 0};
 int M_S_PIN[2];
 int M_D_PIN[2];
 M_S_PIN[0] = M1_S_PIN;
 M_S_PIN[1] = M2_S_PIN;
 M_D_PIN[0] = M1_D_PIN;
 M_D_PIN[1] = M2_D_PIN;
 if ((oldM_dir[motor] != dir) &&
    (oldM_speed[motor] != SPEED_Z) &&
    (speed != SPEED_Z)) { // dir change then pause
      analogWrite (M_S_PIN[motor], SPEED_Z);
      delay (10);
  }
 digitalWrite (M_D_PIN[motor], dir);
 analogWrite (M_S_PIN[motor], speed) ;
 oldM_dir[motor] = dir;
 oldM_speed[motor] = speed;
}

int wakeUp (int s) {
 int keyIn;
 while (true) { // loop
    ledBlinkN (1, 250, 250); // Waiting LED flushing)
    keyIn = getPB( );
    // Serial.println("Key value  ");
    // Serial.println(keyIn);
    if (keyIn == 0) { // not pressed
      continue;
    }
    if (keyIn >= s) { // Key is propper
    break;
    }
  } // end -while
 return keyIn;
} 

// ※ 以下 4 関数は戻り値を使っていないので void に変更(動作は同じ)
void outR(void) {                // Outer Right Loop
  if (cntLoop != CORNER_LOOP) {
    if( flgR[0] == 0 && flgR[1] == 0 ) {
      if( cntLoop == LOOP3_COUNT){
        loop3time = millis();
      }
      flgR[0] = 1;
      flgR[1] = 0;
    }
    else if(flgR[0] == 1 && flgR[1] == 1 ) {
      flgR[0] = 0;
      flgR[1] = 1;
    }  
  }
  else if( flgR[0] == 0 && flgR[1] == 0 ) {
      flgCorner = 1;
      digitalWrite(LED_PIN, HIGH);
      flgR[0] = 1;
      flgR[1] = 0;
    }
    else if(flgR[0] == 1 && flgR[1] == 1 ) {
      flgR[0] = 0;
      flgR[1] = 1;
    }
}

void outRtrans(void) {             // Outer Right Loop Line End
  if( flgR[0] == 1 && flgR[1] == 0 ) {
    flgR[0] = 1;
    flgR[1] = 1;
  }
  else if(flgR[0] == 0 && flgR[1] == 1 ) {
    flgR[0] = 0;
    flgR[1] = 0;
    cntLoop = cntLoop + 1;
    flgCorner = 0;
    digitalWrite(LED_PIN, LOW);
  }  
}

void outL(void) {                  // Outer Left Loop
  if (cntLoop != CORNER_LOOP) {
    if( flgL[0] == 0 && flgL[1] == 0 ) {
      flgL[0] = 1;
      flgL[1] = 0;
    }
    else if(flgL[0] == 1 && flgL[1] == 1 ) {
      flgL[0] = 0;
      flgL[1] = 1;
    }  
  }
  else if( flgL[0] == 0 && flgL[1] == 0 ) {
      flgCorner = 1;
      digitalWrite(LED_PIN, HIGH);
      flgL[0] = 1;
      flgL[1] = 0;  
  }
    else if(flgL[0] == 1 && flgL[1] == 1 ) {
      flgL[0] = 0;
      flgL[1] = 1;
    }
}

void outLtrans(void) {               // Outer Left Loop Line End
  if( flgL[0] == 1 && flgL[1] == 0 ) {
    flgL[0] = 1;
    flgL[1] = 1;
  }
  else if(flgL[0] == 0 && flgL[1] == 1 ) {
    flgL[0] = 0;
    flgL[1] = 0;
    cntLoop = cntLoop + 1;
    flgCorner = 0;
    digitalWrite(LED_PIN, LOW);
  }
}

int leftcorner(void) {
  if ((flgCorner == 1 && flgCR == 0) || (flgCorner == 1 && flgR[0] == 0 && flgR[1] == 1))
    return 1;
  else  
    return 0;  
}

// ---------- Bridge#1 : T字路での右折 ----------
// 1) 少し前進して車軸をT字の中心へ  2) その場で右旋回
// 3) 外側右センサが「黒→白→黒」と変化し、そのあと左内側センサが黒を検出するまで旋回を続ける
void turnRightAtT() {
  digitalWrite(LED_PIN, HIGH);
  moveM (MOTOR_L,FWD,SPEED_Z);          // T字路に当たったら停止して待つ
  moveM (MOTOR_R,FWD,SPEED_Z);
  delay(T_WAIT_MS);
  moveM (MOTOR_L,FWD,PREROLL_SPEED);
  moveM (MOTOR_R,FWD,PREROLL_SPEED);
  delay(PREROLL_MS);

  moveM (MOTOR_L,FWD,PIVOT_SPEED);     // 左輪 前進
  moveM (MOTOR_R,BWD,PIVOT_SPEED);     // 右輪 後進 → その場で右旋回
  unsigned long t0 = millis();
  int stage = 0;   // 0: 外側右が白になるのを待つ  1: 再び黒になるのを待つ  2: 左内側が黒になるのを待つ
  while ((millis() - t0) < PIVOT_TIMEOUT_MS) {
    if (stage == 0) {
      if (digitalRead(S_OR_PIN) == WHITE) {
        stage = 1;
      }
    }
    else if (stage == 1) {
      if (digitalRead(S_OR_PIN) == BLACK) {
        stage = 2;
      }
    }
    else {
      if (digitalRead(S_CL_PIN) == BLACK) {
        break;
      }
    }
  }
  moveM (MOTOR_R,FWD,SPEED_H);
  moveM (MOTOR_L,FWD,SPEED_H);
  digitalWrite(LED_PIN, LOW);
}

// ---------- Bridge#1 : Phase 0, 1 の処理 ----------
void bridgeControl(void) {
  if (bridgePhase == PH_TO_BRIDGE) {
    // 橋の左端: 右側にだけ横線が出る (外側右・内側右が黒、外側左が白)
    if (readSOR == BLACK && readSCR == BLACK && readSOL == WHITE) {
      tCount++;
    }
    else {
      tCount = 0;
    }
  }
  else {
    // 橋の右端: 縦ラインにぶつかり4つとも黒
    if (readSOL == BLACK && readSCL == BLACK && readSCR == BLACK && readSOR == BLACK) {
      tCount++;
    }
    else {
      tCount = 0;
    }
  }

  if (tCount >= T_CONFIRM) {
    tCount = 0;
    turnRightAtT();
    bridgePhase = bridgePhase + 1;
    if (bridgePhase == PH_MAIN) {
      mainStartTime = millis();      // 橋を出た時刻 (loop#1 の検出開始時刻の起点)
    }
    return;
  }

  // 通常のライントレース (ラインを内側左右センサではさむ)
  if (readSCL == BLACK && readSCR == WHITE) {          // 左へ
    moveM (MOTOR_R,FWD,SPEED_H);
    moveM (MOTOR_L,FWD,SPEED_Z);
  }
  else if (readSCR == BLACK && readSCL == WHITE) {     // 右へ
    moveM (MOTOR_R,FWD,SPEED_Z);
    moveM (MOTOR_L,FWD,SPEED_H);
  }
  else {                                               // 直進
    moveM (MOTOR_R,FWD,SPEED_H);
    moveM (MOTOR_L,FWD,SPEED_H);
  }
}

void setup() {
 // Serial.begin(115200);             //
 // while (!Serial);                  //
 // println("start");    
 pinMode (LED_PIN, OUTPUT);
 pinMode (M1_D_PIN, OUTPUT);
 pinMode (M2_D_PIN, OUTPUT);
 pinMode (S_CR_PIN, INPUT);
 pinMode (S_CL_PIN, INPUT);
 pinMode (S_OR_PIN, INPUT);
 pinMode (S_OL_PIN, INPUT);
 initialB = wakeUp (3);
 stopflag = 0;
 lineP = initialB;
 if (initialB == 3) {
    lineP = DIRECT;
 }
}

void loop() {

 readSOR = digitalRead(S_OR_PIN);
 readSOL = digitalRead(S_OL_PIN);
 readSCR = digitalRead(S_CR_PIN);
 readSCL = digitalRead(S_CL_PIN);

 // 橋に入るまで(Phase 0, 1)は専用の処理を使い、元の switch 処理は使わない
 if (bridgePhase != PH_MAIN) {
   bridgeControl();
   return;
 }

 if (cntLoop != prevCntLoop) {          // 分岐を1つ通過した時刻を記録
   prevCntLoop = cntLoop;
   cntChangeTime = millis();
 }

 if(flgCR == 1) {
   digitalWrite(LED_PIN, LOW);
 }

 if (cntLoop == LOOP3_COUNT){
   digitalWrite(LED_PIN, HIGH);
 }

 // loop#1: 左の内側・外側センサがともに黒(右内側は白)になったら、右へ曲がらず直進する
 // (元の case 12 は右へ曲がるため、ループ側ではなくコース外へ出てしまう)
 if (cntLoop == LOOP1_COUNT && (millis() - mainStartTime) >= LOOP1_ARM_MS
     && readSOL == BLACK && readSCL == BLACK && readSCR == WHITE) {
   // 分岐カウントの更新は元の case 12 / 13 と同じ
   if (readSOR == BLACK) {
     outR();
   }
   else {
     outRtrans();
   }
   outL();
   moveM (MOTOR_R,FWD,SPEED_H);     // 直進
   moveM (MOTOR_L,FWD,SPEED_H);
   return;
 }

 // loop#2 を通過したあと(cntLoop == BRANCH_LOOP)、内側センサ2つが黒になったら右へ曲がる
 // (Branch#1 の枝に入らず、corner#7 の本来のラインを進む)
 // 外側2つも黒の「全黒」はゴールなので対象外。
 if (cntLoop == BRANCH_LOOP && readSCL == BLACK && readSCR == BLACK
     && !(readSOL == BLACK && readSOR == BLACK)) {
   // 分岐カウントの更新は元の case 6 / 7 / 14 と同じ
   if (readSOR == BLACK) {
     outR();
   }
   else {
     outRtrans();
   }
   if (readSOL == BLACK) {
     outL();
   }
   else {
     outLtrans();
   }
   moveM (MOTOR_R,FWD,SPEED_Z);     // 右へ曲がる (左輪 全速、右輪 停止)
   moveM (MOTOR_L,FWD,SPEED_H);
   return;
 }
 
 // 右側のループ(loop#2, loop#3)の付け根の回避:
 //   0101 (白黒白黒 = 内左と外右が黒) を検出 → 右外側にループを発見
 //   そのあと 0110 (白黒黒白 = 内左と内右が黒) を検出 → ループの付け根なので、左へ舵を切って入らない
// {
//   boolean rightLoopZone = (cntLoop == RLOOP_A_COUNT || cntLoop == RLOOP_B_COUNT);
//   boolean v0101 = (readSOL == WHITE && readSCL == BLACK && readSCR == WHITE && readSOR == BLACK);
//   boolean v0110 = (readSOL == WHITE && readSCL == BLACK && readSCR == BLACK && readSOR == WHITE);
//   unsigned long nowMs = millis();
//
//   if (!rightLoopZone) {
//     rightLoopSeen = false;
//   }
//   else {
//     if (v0101) {                         // ループを発見
//       rightLoopSeen = true;
//       rightLoopTime = nowMs;
//     }
//     if (rightLoopSeen && (nowMs - rightLoopTime) > RLOOP_WINDOW_MS) {
//       rightLoopSeen = false;             // 時間切れ
//     }
//     if (rightLoopSeen && v0110) {        // 付け根 → 左へ舵を切る
//       rightLoopTime = nowMs;             // 付け根を通過中は有効期限を延ばす
//       outRtrans();                       // 分岐カウントの更新は元の case 6 と同じ
//       outLtrans();
//       moveM (MOTOR_R,FWD,SPEED_H);       // 左へ曲がる (右輪 全速、左輪 停止)
//       moveM (MOTOR_L,FWD,SPEED_Z);
//       delay (1000);  // 付け根を通過するまで舵を切ったままにする
//       return;
//     }
//   }
// }

 // loop#3 (corner#8 の左カーブの外側=右に接するループ):
//   元の処理は「右外側が黒のとき直進」なので、左へ曲がるカーブで直進してループ側へ出てしまう。
//   通過中は右側のセンサ(内側右・外側右)を無視し、左内側センサだけでラインの縁をたどる。
// if (cntLoop == LOOP3_COUNT &&
//    (readSOR == BLACK || flgR[0] == 1 || flgR[1] == 1
//     || (millis() - cntChangeTime) >= LOOP3_ARM_MS)) {
//   // 分岐カウントの更新は元の各 case と同じ
//   if (readSOR == BLACK) {
//     outR();
//   }
//   else {
//     outRtrans();
//   }
//   if (readSOL == BLACK) {
//     outL();
//   }
//   else {
//     outLtrans();
//   }
//   if (readSCL == BLACK) {            // 左内側が黒 → 左へ曲がる
//     moveM (MOTOR_R,FWD,SPEED_H);
//     moveM (MOTOR_L,FWD,SPEED_Z);
//   }
//   else {                             // 白 → 直進
//     moveM (MOTOR_R,FWD,SPEED_H);
//     moveM (MOTOR_L,FWD,SPEED_H);
//   }
//   return;
// }

 sensorValue = (readSOL != HIGH) *8 + (readSCL != HIGH)  *4 + (readSCR != HIGH) *2 + (readSOR != HIGH) *1;
 switch (sensorValue) {

   case 0:                        // 0000 All White 
    outRtrans();
    outLtrans();
    if (leftcorner() == 1)   {
      moveM (MOTOR_L,FWD,SPEED_Z);
      moveM (MOTOR_R,FWD,SPEED_H);     
    }
    else {
    moveM (MOTOR_L,FWD,SPEED_H);
    moveM (MOTOR_R,FWD,SPEED_H);     
    }
   break;

   case 1:                        // 0001 O_R BLACK
    outLtrans();
    outR();
    if ((cntLoop == LOOP3_COUNT)  && (millis() - loop3time < LOOP3_TIME_MS)){
      moveM (MOTOR_R,FWD,SPEED_H);
      moveM (MOTOR_L,FWD,SPEED_Z); 
    }
    else {
      if( leftcorner() == 1) {
        moveM (MOTOR_R,FWD,SPEED_H);     
        moveM (MOTOR_L,FWD,SPEED_Z);
      }
      else {
        moveM (MOTOR_R,FWD,SPEED_H);
        moveM (MOTOR_L,FWD,SPEED_H);  
      }
    }
   break; 

   case 2:                        // 0010 C_R BLACK
    outRtrans();
    outLtrans();
    if (leftcorner() == 1) {  
      moveM (MOTOR_R,FWD,SPEED_H);
      moveM (MOTOR_L,FWD,SPEED_Z);
      flgCR = flgR[1];     
    }
    else { 
      if (flgCorner == 1 && flgR[1] == 1) {
        moveM (MOTOR_R,FWD,SPEED_H);
        moveM (MOTOR_L,FWD,SPEED_H);
      }
      else {
        if(flgR[0] == 1 ) {
          moveM (MOTOR_R,FWD,SPEED_H);
          moveM (MOTOR_L,FWD,SPEED_H);
        }
        else {
        moveM (MOTOR_R,FWD,SPEED_Z);
        moveM (MOTOR_L,FWD,SPEED_H); 
        }
      }
    }
      if((cntLoop == LOOP3_COUNT)  && (millis() - loop3time < LOOP3_TIME_MS)){
      moveM (MOTOR_R,FWD,SPEED_H);
      moveM (MOTOR_L,FWD,SPEED_Z); 
    }
   break;
    
   case 3:                       // 0011 C_R O_R BLACK
    outLtrans();
    outR();
    if (leftcorner() == 1) {  
      moveM (MOTOR_R,FWD,SPEED_H);
      moveM (MOTOR_L,FWD,SPEED_H);   
      flgCR = flgR[1];  
    }
    else { 
      if (flgCorner == 1 && flgR[1] == 1) {
        moveM (MOTOR_R,FWD,SPEED_H);
        moveM (MOTOR_L,FWD,SPEED_H);
      }
      else {
        if(flgR[0] == 1 || flgR[1] == 1) {
          moveM (MOTOR_R,FWD,SPEED_H);
          moveM (MOTOR_L,FWD,SPEED_H);
        }
        else {
          moveM (MOTOR_R,FWD,SPEED_Z);
          moveM (MOTOR_L,FWD,SPEED_H); 
        }
      }
    }
   break;

   case 4:                      // 0100 C_L BLACK
    outRtrans();
    outLtrans();
    if (leftcorner() == 1) {  
      moveM (MOTOR_R,FWD,SPEED_H);
      moveM (MOTOR_L,FWD,SPEED_Z);  
    }
    else {  
      if (flgL[0] == 1 || flgL[1] == 1 ) {
        moveM (MOTOR_R,FWD,SPEED_H);
        moveM (MOTOR_L,FWD,SPEED_Z);
      }
      else {
        moveM (MOTOR_R,FWD,SPEED_H);
        moveM (MOTOR_L,FWD,SPEED_Z);
      }
    }
    if((cntLoop == LOOP3_COUNT)  && (millis() - loop3time < LOOP3_TIME_MS)){
      moveM (MOTOR_R,FWD,SPEED_H);
      moveM (MOTOR_L,FWD,SPEED_Z); 
    }
   break;

   case 5:                       // 0101 C_L O_R BLACK
    outR();
    outLtrans();
    if (leftcorner() == 1) {  
      moveM (MOTOR_R,FWD,SPEED_H);
      moveM (MOTOR_L,FWD,SPEED_Z); 
    }    
    else { 
      if(flgL[0] == 1 ) {
        moveM (MOTOR_R,FWD,SPEED_H);
        moveM (MOTOR_L,FWD,SPEED_H);
      }
      else {
        moveM (MOTOR_R,FWD,SPEED_H);     
        moveM (MOTOR_L,FWD,SPEED_Z);
      }
    }
    if((cntLoop == LOOP3_COUNT)  && (millis() - loop3time < LOOP3_TIME_MS)){
      moveM (MOTOR_R,FWD,SPEED_H);
      moveM (MOTOR_L,FWD,SPEED_Z); 
    }
   break; 

   case 6:                      // 0110 C_L C_R BLACK
    outRtrans();
    outLtrans();
    if (leftcorner() == 1) {  
      moveM (MOTOR_R,FWD,SPEED_H);
      moveM (MOTOR_L,FWD,SPEED_Z);    
      flgCR = flgR[1];
    }    
    else { 
      if(flgCorner == 1  ) {   
        moveM (MOTOR_R,FWD,SPEED_H);
        moveM (MOTOR_L,FWD,SPEED_H);
      }
      else {
        if(flgL[0] == 1 || flgL[1] == 1 ) {    
        moveM (MOTOR_R,FWD,SPEED_Z);
        moveM (MOTOR_L,FWD,SPEED_H);
        }
        else if(flgR[0] == 1 || flgR[1] == 1) {  
          moveM (MOTOR_R,FWD,SPEED_H);
          moveM (MOTOR_L,FWD,SPEED_Z);
      }
      else {
        moveM (MOTOR_R,FWD,SPEED_H);     
        moveM (MOTOR_L,FWD,SPEED_H);   
      }
      }
    }
    if((cntLoop == LOOP3_COUNT)  && (millis() - loop3time < LOOP3_TIME_MS)){
      moveM (MOTOR_R,FWD,SPEED_H);
      moveM (MOTOR_L,FWD,SPEED_Z); 
    }
   break;

   case 7:                      // 0111 C_L C_R O_R BLACK
    outR();
    outLtrans();
    if (leftcorner() == 1) {  
      moveM (MOTOR_R,FWD,SPEED_H);
      moveM (MOTOR_L,FWD,SPEED_Z);  
      flgCR = flgR[1];    
    }    
    else {    
      moveM (MOTOR_R,FWD,SPEED_H);     
      moveM (MOTOR_L,FWD,SPEED_H);
    }
      if((cntLoop == LOOP3_COUNT)  && (millis() - loop3time < LOOP3_TIME_MS)){
      moveM (MOTOR_R,FWD,SPEED_H);
      moveM (MOTOR_L,FWD,SPEED_Z); 
    }
   break;

   case 8:   sensorValue = 8;   // 1000 O_L BLACK
    outL();
    outRtrans();
    if (leftcorner() == 1) {  
      moveM (MOTOR_R,FWD,SPEED_H);     
      moveM (MOTOR_L,FWD,SPEED_Z);
    }    
    else { 
      moveM (MOTOR_R,FWD,SPEED_H);     
      moveM (MOTOR_L,FWD,SPEED_H);
    }
    break;

   case 9:   sensorValue = 9;   // 1001 O_L O_R BLACK
    outR();
    outL();
    if (leftcorner() == 1) {  
      moveM (MOTOR_R,FWD,SPEED_H);     
      moveM (MOTOR_L,FWD,SPEED_Z);
    }    
    else {   
      moveM (MOTOR_R,FWD,SPEED_H);     
      moveM (MOTOR_L,FWD,SPEED_H);
    }
   break; 

   case 10:  sensorValue =10;   //1010 O_L C_R BLACK
    outRtrans();
    outL();
    moveM (MOTOR_R,FWD,SPEED_Z);
    moveM (MOTOR_L,FWD,SPEED_H); 
    delay(500); 
    if (leftcorner() == 1) {
      moveM (MOTOR_R,FWD,SPEED_H);     
      moveM (MOTOR_L,FWD,SPEED_Z);
      flgCR = flgR[1];
    }
    else {   
      moveM (MOTOR_R,FWD,SPEED_Z);
      moveM (MOTOR_L,FWD,SPEED_H);
    }
   break;

   case 11:  sensorValue =11;   //1011 O_L C_R O_R BLACK
    outR();
    outL();
    if( leftcorner() == 1) {
      moveM (MOTOR_R,FWD,SPEED_H);
      moveM (MOTOR_L,FWD,SPEED_Z);
      flgCR = flgR[1];
    }
    else {   
      moveM (MOTOR_R,FWD,SPEED_Z);
      moveM (MOTOR_L,FWD,SPEED_H);
    }
   break; 

   case 12:  sensorValue =12;   //1100 O_L C_L BLACK
    outRtrans();
    outL();
    if (leftcorner() == 1) {  
      moveM (MOTOR_R,FWD,SPEED_H);     
      moveM (MOTOR_L,FWD,SPEED_Z);
    }    
    else   {  
      moveM (MOTOR_R,FWD,SPEED_Z);
      moveM (MOTOR_L,FWD,SPEED_H);
    }
    if((cntLoop == LOOP3_COUNT)  && (millis() - loop3time < LOOP3_TIME_MS)){
      moveM (MOTOR_R,FWD,SPEED_H);
      moveM (MOTOR_L,FWD,SPEED_Z); 
    }
   break;

   case 13:  sensorValue =13;   //1101 O_L C_L O_R BLACK
    outR();
    outL();
    if( leftcorner() == 1) {  
      moveM (MOTOR_R,FWD,SPEED_H);     
      moveM (MOTOR_L,FWD,SPEED_Z);
    }    
    else   {  
      moveM (MOTOR_R,FWD,SPEED_H);
      moveM (MOTOR_L,FWD,SPEED_Z);
    } 
   break; 

   case 14:  sensorValue =14;   //1110 O_L C_L C_R BLACK
    outRtrans();
    outL();
    moveM (MOTOR_R,FWD,SPEED_Z);
    moveM (MOTOR_L,FWD,SPEED_H); 
    delay(500); 
    if (leftcorner() == 1) {  
      moveM (MOTOR_R,FWD,SPEED_H);     
      moveM (MOTOR_L,FWD,SPEED_Z);
      flgCR = flgR[1];
    }    
    else   {  
      moveM (MOTOR_R,FWD,SPEED_H);     
      moveM (MOTOR_L,FWD,SPEED_H);
    }
   break;

   case 15:  sensorValue =15;   //1111 All Black  -> STOP
    moveM (MOTOR_R,FWD,SPEED_Z);
    moveM (MOTOR_L,FWD,SPEED_Z);
    delay(1000);
    moveM (MOTOR_R,BWD,SPEED_H);      // 
    moveM (MOTOR_L,BWD,SPEED_H);
    delay(1000);
    moveM (MOTOR_R,BWD,SPEED_Z);      // dance
    moveM (MOTOR_L,FWD,SPEED_Z);
    delay(1000);
    moveM (MOTOR_R,BWD,SPEED_H);      // 
    moveM (MOTOR_L,FWD,SPEED_H);
    delay(3000);
    moveM (MOTOR_R,FWD,SPEED_Z);      
    moveM (MOTOR_L,BWD,SPEED_Z);
    delay(100);
    moveM (MOTOR_R,FWD,SPEED_H);      // 
    moveM (MOTOR_L,BWD,SPEED_H);
    delay(6000);
    moveM (MOTOR_R,BWD,SPEED_Z);      // dance
    moveM (MOTOR_L,FWD,SPEED_Z);
    delay(100);
    moveM (MOTOR_R,BWD,SPEED_H);      // 
    moveM (MOTOR_L,FWD,SPEED_H);
    delay(6000);
    moveM (MOTOR_R,FWD,SPEED_Z);      // 
    moveM (MOTOR_L,BWD,SPEED_Z);
    delay(3000);
    ledBlinkN (10, 100, 100);
    stopflag = 1;
   break;

  default:
    moveM (MOTOR_R,FWD,SPEED_H);
    moveM (MOTOR_L,FWD,SPEED_Z);
    break;  

 }


if (stopflag == 1) {
    while (true) {
      delay (1000);
    }
  }
}
