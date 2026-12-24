// Linetrace_202412_02  (Linetrace_202412_01 を基にした改良版)
// 変更点:
//   (1) 外周の本線のみを走る: 起動時に lineP = DIRECT 固定 (ループへは入らない)
//   (2) 外側センサが両方黒になる状態が GOAL_COUNT 回連続したらゴール停止
//   (3) ゴール後は停止したまま LED を点滅 (2周目へは進まない)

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
const int GOAL_COUNT = 3;   // ゴール判定の連続回数 (実機で調整)
int goalCount = 0;



// !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
const int DIRECT = 1;  // CHECK !!!!!!!!!!!
const int LOOP = 2;

int initialB;
int lineP;
int modeTRACK;

const int M_RH = 1;
const int M_LH = 2;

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
      delay (100);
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
 initialB = wakeUp (1);   // 押されたボタンで走行開始
 goalCount = 0;
 lineP = DIRECT;          // 外周の本線だけを走る
}

void loop() {
 int readSCR;
 int readSCL;
 int readSOR;
 int readSOL;
 readSOR = digitalRead(S_OR_PIN);
 readSOL = digitalRead(S_OL_PIN);
 readSCR = digitalRead(S_CR_PIN);
 readSCL = digitalRead(S_CL_PIN);
 // ゴール判定: 外側センサが両方黒の状態が連続したら停止
 if (readSOR == BLACK && readSOL == BLACK) {
    goalCount++;
    if (goalCount >= GOAL_COUNT) {
      moveM (MOTOR_L,FWD,SPEED_Z);
      moveM (MOTOR_R,FWD,SPEED_Z);
      ledBlinkN (5, 500, 500);
      while (true) {
        ledBlinkN (1, 2000, 1000);   // 停止したまま待機
      }
    }
    return;                          // 判定中は直前の動作を継続
 }
 goalCount = 0;
 {
    if (readSOL == BLACK) {
      if (lineP == DIRECT) {
        modeTRACK = M_RH ;
      }
      if (lineP == LOOP) {
        modeTRACK = M_LH;
      }
    }
    if (readSOR == BLACK) {
      if (lineP == DIRECT) {
      modeTRACK = M_LH ;
      }
      if (lineP == LOOP) {
        modeTRACK = M_RH;
      }
    }
    // WHITE – WHITE -> GO  FWD
    if(readSCR==WHITE&& readSCL==WHITE) {
      digitalWrite (LED_PIN, LOW);
      moveM (MOTOR_L,FWD,SPEED_H);
      moveM (MOTOR_R,FWD,SPEED_H);
    }
    // WHITE – BLACK -> TURN TO BLACK
    if (readSCR==WHITE && readSCL==BLACK) {
      digitalWrite (LED_PIN, LOW);
      moveM (MOTOR_L,FWD,SPEED_Z);
      moveM (MOTOR_R,FWD,SPEED_H);
    }
    // BLACK - WHITE -> TURN TO BLACK
    if (readSCR==BLACK && readSCL==WHITE) {
      digitalWrite (LED_PIN, LOW);
      moveM (MOTOR_R,FWD,SPEED_Z);
      moveM (MOTOR_L,FWD,SPEED_H);
    }
    // BLACK – BLACK -> TURN as modeTRACK
    if (readSCR==BLACK && readSCL==BLACK){
      digitalWrite (LED_PIN, HIGH);
      if (modeTRACK == M_RH) {
        moveM (MOTOR_R,FWD,SPEED_Z);
        moveM (MOTOR_L,FWD,SPEED_H);
        delay (10);
      }
      if (modeTRACK == M_LH) {
        moveM (MOTOR_L,FWD,SPEED_Z);
        moveM (MOTOR_R,FWD,SPEED_H);
        delay (10);
      }
    }
  }
}
