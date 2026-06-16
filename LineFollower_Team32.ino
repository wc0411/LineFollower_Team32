#include <Arduino.h>

// ========================
// 馬達腳位
// ========================
const int IN1 = 25;  // 左馬達 A
const int IN2 = 26;  // 左馬達 B
const int IN3 = 12;  // 右馬達 A
const int IN4 = 13;  // 右馬達 B

const bool SWAP_MOTOR_OUTPUT = false;

// ========================
// 五路循跡感測器
// ========================
const int SENSOR_1 = 16; // S1 最左 
const int SENSOR_2 = 18; // S2 中左 
const int SENSOR_3 = 14; // S3 中央 (目標回正點)
const int SENSOR_4 = 32; // S4 中右 
const int SENSOR_5 = 17; // S5 最右 

// 💡 亮線判定訊號：感測器踩到黑線時若指示燈會亮，實體訊號一般為 LOW
const int LINE_ON = LOW; 

// ========================
// 四腳按鈕與安全腳位
// ========================
const int BUTTON_PIN = 2;
const int EBS_PIN = 19;
volatile bool ebsInterruptFlag = false;

// ========================
// RGB LED 腳位
// ========================
const int LED_R = 21;
const int LED_G = 22;
const int LED_B = 23;
const bool COMMON_ANODE_LED = false;

// ========================
// ⚡ 動力與級距角度調校參數
// ========================
// 1. 🔧【關鍵修正 1】：調降直走基礎速度
// 降速進場，能直接增加感測器踩在直角線上的「 dwell time (停留偵測時間)」！
// (等直角彎過得很順之後，再慢慢集體往上加)
const int BASE_L = 100;  
const int BASE_R = 115;  

// 2. 找不到黑線（全暗）時的左輪搜尋速度 (保持低速滑行找線)
const int SEARCH_LEFT_SPEED = 75; 

// ========================
// 🧠 歷史記憶與穩定變數
// ========================
int last_side = 0;       
int s3_stable_count = 0; 
bool searchActive = false;

const unsigned long DEBOUNCE_TIME = 50;
bool lastButtonReading = HIGH;
bool buttonStableState = HIGH;
unsigned long lastDebounceTime = 0;

enum RobotState { WAIT_START, RUNNING, STOPPED, EMERGENCY };
RobotState robotState = WAIT_START;

// ========================
// 函式宣告
// ========================
void IRAM_ATTR triggerEBS();
void handleButton();
void onButtonPressed();
void runLineFollow();
void resetMemory();
void setMotors(int leftSpeed, int rightSpeed);
void writeRawMotors(int motorA, int motorB);
void motorStop();
void applyLED();
void setLED(bool r, bool g, bool b);
void writeLED(int pin, bool on);

void setup() {
  Serial.begin(115200);

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(SENSOR_1, INPUT); pinMode(SENSOR_2, INPUT);
  pinMode(SENSOR_3, INPUT); pinMode(SENSOR_4, INPUT); pinMode(SENSOR_5, INPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_R, OUTPUT); pinMode(LED_G, OUTPUT); pinMode(LED_B, OUTPUT);
  
  pinMode(EBS_PIN, INPUT_PULLDOWN);
  attachInterrupt(digitalPinToInterrupt(EBS_PIN), triggerEBS, RISING);

  motorStop();
  resetMemory();
  applyLED();
  
  Serial.println("✅ 直角特化：邊緣反轉點煞與低速進場演算法啟動！");
}

void loop() {
  handleButton();

  if (ebsInterruptFlag) {
    ebsInterruptFlag = false;
    robotState = EMERGENCY;
    motorStop();
    resetMemory();
    Serial.println("🚨 EBS 觸發停止");
  }

  if (robotState == RUNNING) {
    runLineFollow();
  } else {
    motorStop();
  }

  applyLED();
  delay(1); 
}

// ========================
// 🧠 核心邏輯：動態級距修正 + 歷史軌跡回正
// ========================
void runLineFollow() {
  int s1 = digitalRead(SENSOR_1);
  int s2 = digitalRead(SENSOR_2);
  int s3 = digitalRead(SENSOR_3);
  int s4 = digitalRead(SENSOR_4);
  int s5 = digitalRead(SENSOR_5);

  bool S1_ON = (s1 == LINE_ON);
  bool S2_ON = (s2 == LINE_ON);
  bool S3_ON = (s3 == LINE_ON);
  bool S4_ON = (s4 == LINE_ON);
  bool S5_ON = (s5 == LINE_ON);

  // 1. 【全暗判定】：找不到黑線時，低速動左邊馬達，右邊馬達鎖死
  if (!S1_ON && !S2_ON && !S3_ON && !S4_ON && !S5_ON) {
    setMotors(SEARCH_LEFT_SPEED, 0);
    s3_stable_count = 0; 
    searchActive = true;
    return;
  }

  // 2. 當只要有一個感應器亮起來，就不用尋找黑線
  if (searchActive) {
    searchActive = false;
    last_side = 1; // 從盲尋抓回線，高機率是右轉姿態，注入歷史記憶
    Serial.println("🎯 抓回黑線！中斷搜尋");
  }

  // 3. 軌跡大腦歷史更新
  if (S1_ON || S2_ON) {
    last_side = -1; // 記錄：一開始先左轉 (偏左)
  } else if (S4_ON || S5_ON) {
    last_side = 1;  // 記錄：一開始先右轉 (偏右)
  }

  int leftSpeed = BASE_L;
  int rightSpeed = BASE_R;

  // ========================================================
  // 4. 🚀 🔧【關鍵修正 2】：直角彎煞車級距調校
  // 當最外側感測器亮起的瞬間，讓另一輪強制吐出「負數」倒退煞車！
  // ========================================================
  if (S1_ON) {
    // S1 亮起 (極端左直角彎)：左馬達奮力前進，右馬達「強制倒退」！
    // 這會讓車子迴轉半徑縮小到接近 0，原地原軸狠甩過去，絕對不會衝出線！
    leftSpeed = BASE_L + 90;
    rightSpeed = -65;          // 🔴 變更為負數！強制倒退拉住慣性
    s3_stable_count = 0; 
  } 
  else if (S5_ON) {
    // S5 亮起 (極端右直角彎)：右馬達奮力前進，左馬達「強制倒退」！
    leftSpeed = -65;           // 🔴 變更為負數！強制倒退拉住慣性
    rightSpeed = BASE_R + 90;
    s3_stable_count = 0;
  } 
  else if (S2_ON) {
    // S2 亮起 (普通大彎)：維持原本的前進速差，不觸發倒退
    leftSpeed = BASE_L + 45;
    rightSpeed = BASE_R - 35;
    s3_stable_count = 0;
  } 
  else if (S4_ON) {
    // S4 亮起 (普通大彎)：維持原本的前進速差，不觸發倒退
    leftSpeed = BASE_L - 35;
    rightSpeed = BASE_R + 45;
    s3_stable_count = 0;
  } 
  else if (S3_ON) {
    // ========================================================
    // 5. 當只有 S3 亮起時：依據歷史軌跡強力回正
    // ========================================================
    if (last_side == -1) {
      leftSpeed = BASE_L + 30;   
      rightSpeed = BASE_R - 25;  
    } 
    else if (last_side == 1) {
      leftSpeed = BASE_L - 25;   
      rightSpeed = BASE_R + 30;  
    } 
    else {
      leftSpeed = BASE_L;
      rightSpeed = BASE_R;
    }

    s3_stable_count++;
    if (s3_stable_count > 25) {
      last_side = 0; 
    }
  }

  // 限制馬達輸出範圍
  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  setMotors(leftSpeed, rightSpeed);
}

// ========================
// 按鈕與底層控制 (略，維持原本的高效能驅動)
// ========================
void handleButton() {
  bool reading = digitalRead(BUTTON_PIN);
  if (reading != lastButtonReading) lastDebounceTime = millis();
  if ((millis() - lastDebounceTime) > DEBOUNCE_TIME) {
    if (reading != buttonStableState) {
      buttonStableState = reading;
      if (buttonStableState == LOW) onButtonPressed();
    }
  }
  lastButtonReading = reading;
}
void onButtonPressed() {
  if (robotState == EMERGENCY || robotState == RUNNING) { robotState = STOPPED; motorStop(); resetMemory(); }
  else { robotState = RUNNING; resetMemory(); }
}
void resetMemory() { last_side = 0; s3_stable_count = 0; searchActive = false; }
void IRAM_ATTR triggerEBS() { ebsInterruptFlag = true; }
void setMotors(int leftSpeed, int rightSpeed) {
  if (SWAP_MOTOR_OUTPUT) writeRawMotors(rightSpeed, leftSpeed);
  else writeRawMotors(leftSpeed, rightSpeed);
}
void writeRawMotors(int motorA, int motorB) {
  motorA = constrain(motorA, -255, 255); motorB = constrain(motorB, -255, 255);
  if (motorA >= 0) { analogWrite(IN1, motorA); analogWrite(IN2, 0); } 
  else { analogWrite(IN1, 0); analogWrite(IN2, abs(motorA)); }
  if (motorB >= 0) { analogWrite(IN3, motorB); analogWrite(IN4, 0); } 
  else { analogWrite(IN3, 0); analogWrite(IN4, abs(motorB)); }
}
void motorStop() { writeRawMotors(0, 0); }
void applyLED() {
  if (robotState == RUNNING) setLED(true, false, false);
  else if (robotState == STOPPED || robotState == EMERGENCY) setLED(false, true, false);
  else if (robotState == WAIT_START) setLED(false, false, true);
}
void setLED(bool r, bool g, bool b) { writeLED(LED_R, r); writeLED(LED_G, g); writeLED(LED_B, b); }
void writeLED(int pin, bool on) {
  if (COMMON_ANODE_LED) digitalWrite(pin, on ? LOW : HIGH);
  else digitalWrite(pin, on ? HIGH : LOW);
}