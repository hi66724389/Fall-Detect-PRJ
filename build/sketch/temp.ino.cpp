#include <Arduino.h>
#line 1 "D:\\code\\temp\\temp.ino"
// 程式架構說明：
// 現在代碼執行的動作：
// 1. 初始化 BMI160 感測器和 SPI 通訊。
// 2. 從 BMI160 感測器讀取加速度、角速度和溫度數據。
// 3. 在主循環中顯示實時數據到 Serial。
// 4. 計算並顯示傾角。

#include <Wire.h>             // 一般通訊
#include <SPI.h>              // 通訊 SPI
#include <BMI160Gen.h>        // BMI160 程式庫
#include <math.h>             // 數學函式庫，用於計算角度
#include <WiFi.h>             // WiFi
#include <HTTPClient.h>       // HTTP 客戶端
#include <Preferences.h>      // NVS 儲存
#include <LiquidCrystal_I2C.h> // LCD1602 I2C
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#define FREERTOS_FEATURE_ENABLED 1
#define WIFI_FEATURE_ENABLED 1
#define WIFI_CONFIG_STORAGE_ENABLED 1
#define LCD1602_FEATURE_ENABLED 1

// 定義 I2C 引腳-[&I2CBus]
#define I2C_SDA 23 // 更改為你想使用的 SDA 引腳
#define I2C_SCL 22 // 更改為你想使用的 SCL 引腳

// 定義 SPI 引腳-[SPI]
#define SPI_MISO 18 // SPI 主機輸入從機輸出
#define SPI_MOSI 19 // SPI 主機輸出從機輸入
#define SPI_SCK  5  // SPI 時鐘線

// 定義片選引腳
#define BMI160_CS 32 // BMI160 晶片選擇引腳

// SPI 設置：時鐘頻率 1MHz，數據高位在前，SPI 模式 3
SPISettings bmi160SpiSettings(1000000, MSBFIRST, SPI_MODE0);

// 宣告 BMI160 感測器物件
BMI160GenClass bmi160;

// BMI160 感測器
bool bmi160_available = false;  // 用來追踪 BMI160 的狀態

// 宣告 BMI160 感測器數據變數
int16_t accel_x, accel_y, accel_z;   // 加速度 (原始值)
int16_t gyro_x, gyro_y, gyro_z;      // 角速度 (原始值)
int16_t temp;                         // 溫度   (原始值)

float angle_x, angle_y, angle_z;      // 傾角 (浮點)
int angle_x_ra, angle_y_ra, angle_z_ra; // 傾角 (整數)

// ===== 卡爾曼濾波設定（Kalman Filter）=====
// 卡爾曼濾波參數（反應快速設定）
const float KALMAN_Q = 0.5;      // 過程噪聲協方差（Q大=更信任新數據=反應快）
const float KALMAN_R = 5.0;      // 測量噪聲協方差（R小=更信任測量值）

// 傾角濾波狀態變數
float angle_x_filtered, angle_y_filtered, angle_z_filtered;  // 卡爾曼濾波後的角度
int angle_x_filtered_ra, angle_y_filtered_ra, angle_z_filtered_ra;

// 卡爾曼濾波器內部狀態（每個軸各自的狀態協方差和增益）
float kalman_p_x = 1.0, kalman_p_y = 1.0, kalman_p_z = 1.0;  // 估計誤差協方差
bool kalman_initialized = false;

// ===== 角度擊發（Trigger）設定 =====
int ANGLE_TRIGGER_VALUE = 35;  // 可變的擊發門檻值（度數）
const unsigned long TRIGGER_DELAY_MS = 3000;  // 維持3秒後才算觸發

bool trigger_in_range_x = false;  // 當前是否在觸發範圍內
bool trigger_in_range_y = false;
bool trigger_in_range_z = false;

bool trigger_activated_x = false;  // 是否已經觸發（超過3秒延遲）
bool trigger_activated_y = false;
bool trigger_activated_z = false;

unsigned long trigger_enter_time_x = 0;  // 進入觸發範圍的時間戳
unsigned long trigger_enter_time_y = 0;
unsigned long trigger_enter_time_z = 0;

// ===== HTTP 觸發設定 =====
#define SERVER_URL "http://192.168.0.156:5000/trigger/fall"  // 伺服器 IP:Port
unsigned long last_http_trigger_ms = 0;
const unsigned long HTTP_TRIGGER_COOLDOWN_MS = 10000;  // 10秒冷卻時間，防止重複觸發

// ===== WiFi 與串口命令設定 =====
String wifiSsid = "TBC-131";
String wifiPassword = "036672432";
bool wifiConnected = false;
String serialLineBuffer = "";

#if WIFI_CONFIG_STORAGE_ENABLED
Preferences wifiPrefs;
#endif
bool wifiPrefsReady = false;

unsigned long lastSampleMs = 0;
unsigned long lastNoSensorMsgMs = 0;
const unsigned long SENSOR_SAMPLE_INTERVAL_MS = 200;
const unsigned long NO_SENSOR_LOG_INTERVAL_MS = 2000;
const unsigned long SERIAL_WAIT_TIMEOUT_MS = 2000;
const unsigned long SERIAL_OUTPUT_INTERVAL_MS = 1000;

const uint16_t SERIAL_CMD_MAX_LEN = 200;
const uint8_t SERIAL_CMD_QUEUE_LEN = 8;
const unsigned long SERIAL_CMD_IDLE_EXEC_MS = 800;
const unsigned long SYSTEM_TASK_INTERVAL_MS = 50;
unsigned long serialLastCharMs = 0;

struct SerialCommandMessage {
  char text[SERIAL_CMD_MAX_LEN + 1];
};

#if FREERTOS_FEATURE_ENABLED
QueueHandle_t serialCmdQueue = NULL;
TaskHandle_t serialCmdTaskHandle = NULL;
TaskHandle_t sensorTaskHandle = NULL;
TaskHandle_t displayTaskHandle = NULL;
TaskHandle_t systemTaskHandle = NULL;
SemaphoreHandle_t i2cMutex = NULL;
#endif
bool serialCmdTaskReady = false;
bool appTasksReady = false;

#if LCD1602_FEATURE_ENABLED
const bool LCD1602_FORCE_BIND_ENABLED = true;
const uint8_t LCD1602_FORCED_ADDR = 0x26;
const uint8_t LCD1602_SCAN_START = 0x20;
const uint8_t LCD1602_SCAN_END = 0x27;
uint8_t lcd1602AddrDetected = 0;
LiquidCrystal_I2C *lcd1602 = nullptr;
#endif
bool lcd1602Ready = false;
unsigned long lastLcdUpdateMs = 0;
const unsigned long LCD_UPDATE_INTERVAL_MS = 1000;
const unsigned long LCD_TASK_TICK_MS = 50;
unsigned long lastSerialOutputMs = 0;

void updateMovingAverage();
void updateKalmanFilter();
void sendHTTPTrigger();
void processSerialCommands();
void submitSerialCommand(const String &cmd);
void handleSerialCommand(const String &cmd);
void printSerialCommandHelp();
bool connectWiFi(unsigned long timeoutMs = 10000);
void disconnectWiFi();
void printWiFiStatus();
void checkWifiStatus();
void initWiFiStorage();
void loadWiFiConfig();
void saveWiFiConfig();
void clearWiFiConfig();
float normalizeAngle180(float angleDeg);
int normalizeAngle180Int(int angleDeg);
bool checkAngleTrigger(int angle, int triggerValue);
void initLcd1602();
void updateLcd1602();
int scanLcd1602Address();
void scanI2CBus();
void processSerialCommandQueue();
void createAppTasks();
bool lockI2CBus(uint32_t timeoutMs);
void unlockI2CBus();
#if FREERTOS_FEATURE_ENABLED
void serialCommandTask(void *pvParameters);
void sensorTask(void *pvParameters);
void displayTask(void *pvParameters);
void systemTask(void *pvParameters);
#endif

///////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////
// 初始化設置函數，包括 SPI、I2C 和 BMI160 感測器的設置
#line 178 "D:\\code\\temp\\temp.ino"
void setup();
#line 277 "D:\\code\\temp\\temp.ino"
void loop();
#line 359 "D:\\code\\temp\\temp.ino"
void readBMI160Data();
#line 369 "D:\\code\\temp\\temp.ino"
float applyKalmanFilter(float measurement, float &state_variance);
#line 426 "D:\\code\\temp\\temp.ino"
void calculateAngles();
#line 635 "D:\\code\\temp\\temp.ino"
void displayData();
#line 1062 "D:\\code\\temp\\temp.ino"
bool connectWiFi(unsigned long timeoutMs);
#line 178 "D:\\code\\temp\\temp.ino"
void setup() {
  Serial.begin(115200); // 初始化 Serial 通訊
  unsigned long serialWaitStart = millis();
  while (!Serial && (millis() - serialWaitStart < SERIAL_WAIT_TIMEOUT_MS)) {
    delay(10);
  }

  // 初始化 SPI 總線
  SPI.begin(SPI_SCK, SPI_MISO, SPI_MOSI);
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));  // 設定 SPI 速度為 1 MHz

  // 初始化 I2C 總線
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(50000); // 50kHz 進一步降低 LCD I2C 雜訊風險

#if FREERTOS_FEATURE_ENABLED
  i2cMutex = xSemaphoreCreateMutex();
  if (i2cMutex == NULL) {
    Serial.println("I2C mutex create failed.");
  }
#endif

  // 設置片選引腳為輸出模式，並默認設為高電平（未選中狀態）
  pinMode(BMI160_CS, OUTPUT);
  digitalWrite(BMI160_CS, HIGH);

  delay(2000);

  // 初始化 BMI160 感測器
  Serial.println("Initializing BMI160 sensor...");

  if (bmi160.begin(BMI160GenClass::SPI_MODE, BMI160_CS)) {
    Serial.println("BMI160 initialized successfully");
    bmi160_available = true;
  } else {
    Serial.println("BMI160 not found");
    bmi160_available = false;
  }

  Serial.println("BMI160 initialization complete.");
  Serial.println("Noise filter ready: Moving Average + Angle EMA");

  Serial.println("Boot init: LCD");
  initLcd1602();

  Serial.println("Boot init: WiFi");
  initWiFiStorage();
  loadWiFiConfig();

#if FREERTOS_FEATURE_ENABLED
  serialCmdQueue = xQueueCreate(SERIAL_CMD_QUEUE_LEN, sizeof(SerialCommandMessage));
  if (serialCmdQueue != NULL) {
    BaseType_t taskResult = xTaskCreatePinnedToCore(
      serialCommandTask,
      "SerialCmdTask",
      4096,
      NULL,
      1,
      &serialCmdTaskHandle,
      tskNO_AFFINITY
    );

    if (taskResult == pdPASS) {
      serialCmdTaskReady = true;
      Serial.println("FreeRTOS serial command task started.");
    } else {
      serialCmdTaskReady = false;
      Serial.println("Failed to create serial command task.");
    }
  } else {
    serialCmdTaskReady = false;
    Serial.println("Failed to create serial command queue.");
  }
#endif

  printSerialCommandHelp();
  bool wifiInitOk = connectWiFi(10000);

#if LCD1602_FEATURE_ENABLED
  if (lcd1602Ready && lcd1602 != nullptr) {
    char statusLine0[17];
    char statusLine1[17];
    snprintf(statusLine0, sizeof(statusLine0), "LCD:OK Addr:0x%02X", lcd1602AddrDetected);
    snprintf(statusLine1, sizeof(statusLine1), "WiFi:%s", wifiInitOk ? "Connected" : "Failed");
    if (lockI2CBus(200)) {
      lcd1602->clear();
      lcd1602->setCursor(0, 0);
      lcd1602->print(statusLine0);
      lcd1602->setCursor(0, 1);
      lcd1602->print(statusLine1);
      unlockI2CBus();
    }
  }
#endif

  createAppTasks();
}

// ===== 主循環 =====
void loop() {
#if FREERTOS_FEATURE_ENABLED
  if (appTasksReady) {
    vTaskDelay(1000 / portTICK_PERIOD_MS);
    return;
  }
#endif

  if (!serialCmdTaskReady) {
    // Fallback: 非 FreeRTOS 或 task 建立失敗時，仍可在 loop 偵測指令
    processSerialCommands();
  }
  processSerialCommandQueue();
  checkWifiStatus();
  updateLcd1602();

  unsigned long now = millis();

  if (bmi160_available) {
    if (now - lastSampleMs >= SENSOR_SAMPLE_INTERVAL_MS) {
      lastSampleMs = now;
      readBMI160Data();
      calculateAngles();
    }

    if (now - lastSerialOutputMs >= SERIAL_OUTPUT_INTERVAL_MS) {
      lastSerialOutputMs = now;
      displayData();
    }
  } else {
    if (now - lastNoSensorMsgMs >= NO_SENSOR_LOG_INTERVAL_MS) {
      lastNoSensorMsgMs = now;
      Serial.println("BMI160 sensor not available!");
    }
  }
}

void createAppTasks() {
#if FREERTOS_FEATURE_ENABLED
  BaseType_t sensorTaskResult = xTaskCreatePinnedToCore(
    sensorTask,
    "SensorTask",
    4096,
    NULL,
    1,
    &sensorTaskHandle,
    tskNO_AFFINITY
  );

  BaseType_t displayTaskResult = xTaskCreatePinnedToCore(
    displayTask,
    "DisplayTask",
    4096,
    NULL,
    1,
    &displayTaskHandle,
    tskNO_AFFINITY
  );

  BaseType_t systemTaskResult = xTaskCreatePinnedToCore(
    systemTask,
    "SystemTask",
    4096,
    NULL,
    1,
    &systemTaskHandle,
    tskNO_AFFINITY
  );

  appTasksReady = (sensorTaskResult == pdPASS) && (displayTaskResult == pdPASS) && (systemTaskResult == pdPASS);

  if (appTasksReady) {
    Serial.println("FreeRTOS app tasks started (sensor/display/system).");
  } else {
    Serial.println("FreeRTOS app task create failed, fallback to loop mode.");
  }
#else
  appTasksReady = false;
#endif
}

// ===== 讀取 BMI160 數據 =====
void readBMI160Data() {
  // 讀取加速度和角速度數據（6軸）
  bmi160.getMotion6(&accel_x, &accel_y, &accel_z, 
                    &gyro_x, &gyro_y, &gyro_z);
  updateKalmanFilter();
  temp = 0; // BMI160Gen 庫未直接支持溫度讀取
}

// ===== 更新滑動平均 =====
// ===== 卡爾曼濾波 1D 實現（用於單軸角度） =====
float applyKalmanFilter(float measurement, float &state_variance) {
  // 預測步驟：預期的狀態協方差 = 當前協方差 + 過程噪聲
  float predicted_variance = state_variance + KALMAN_Q;
  
  // 計算卡爾曼增益：決定新測量值的影響力
  float kalman_gain = predicted_variance / (predicted_variance + KALMAN_R);
  
  // 更新狀態協方差
  state_variance = (1.0 - kalman_gain) * predicted_variance;
  
  return kalman_gain;
}

void updateKalmanFilter() {
  // 使用原始加速度值直接計算測量角度
  float angle_x_measured = atan2((float)accel_y, (float)accel_z) * 180.0 / PI;
  float angle_y_measured = atan2((float)accel_x, (float)accel_z) * 180.0 / PI;
  float angle_z_measured = atan2((float)accel_x, (float)accel_y) * 180.0 / PI;

  angle_x_measured = normalizeAngle180(angle_x_measured);
  angle_y_measured = normalizeAngle180(angle_y_measured);
  angle_z_measured = normalizeAngle180(angle_z_measured);

  // 初始化卡爾曼濾波器
  if (!kalman_initialized) {
    angle_x_filtered = angle_x_measured;
    angle_y_filtered = angle_y_measured;
    angle_z_filtered = angle_z_measured;
    kalman_initialized = true;
  }

  // 應用卡爾曼濾波
  float gain_x = applyKalmanFilter(angle_x_measured, kalman_p_x);
  float gain_y = applyKalmanFilter(angle_y_measured, kalman_p_y);
  float gain_z = applyKalmanFilter(angle_z_measured, kalman_p_z);

  // 更新濾波後的估計值
  angle_x_filtered = angle_x_filtered + gain_x * (angle_x_measured - angle_x_filtered);
  angle_y_filtered = angle_y_filtered + gain_y * (angle_y_measured - angle_y_filtered);
  angle_z_filtered = angle_z_filtered + gain_z * (angle_z_measured - angle_z_filtered);

  // 正規化角度
  angle_x_filtered = normalizeAngle180(angle_x_filtered);
  angle_y_filtered = normalizeAngle180(angle_y_filtered);
  angle_z_filtered = normalizeAngle180(angle_z_filtered);

  // 轉換為整數
  angle_x_filtered_ra = normalizeAngle180Int((int)round(angle_x_filtered));
  angle_y_filtered_ra = normalizeAngle180Int((int)round(angle_y_filtered));
  angle_z_filtered_ra = normalizeAngle180Int((int)round(angle_z_filtered));
}

void updateMovingAverage() {
  // 已由 updateKalmanFilter() 替代
}

// ===== 計算傾角（已由卡爾曼濾波器處理） =====
void calculateAngles() {
  // 卡爾曼濾波已在 updateKalmanFilter() 中完成
  // 這個函數現在只做狀態轉移
  angle_x = angle_x_filtered;
  angle_y = angle_y_filtered;
  angle_z = angle_z_filtered;
  
  angle_x_ra = angle_x_filtered_ra;
  angle_y_ra = angle_y_filtered_ra;
  angle_z_ra = angle_z_filtered_ra;
}

float normalizeAngle180(float angleDeg) {
  while (angleDeg > 180.0f) {
    angleDeg -= 360.0f;
  }
  while (angleDeg < -180.0f) {
    angleDeg += 360.0f;
  }
  return angleDeg;
}

int normalizeAngle180Int(int angleDeg) {
  while (angleDeg > 180) {
    angleDeg -= 360;
  }
  while (angleDeg < -180) {
    angleDeg += 360;
  }
  return angleDeg;
}

// ===== 角度擊發判斷函數 =====
// 判斷角度是否在擊發範圍內：
// 1. 中心區間：-TRIGGER_VALUE ~ +TRIGGER_VALUE
// 2. 邊界區間：±(180-TRIGGER_VALUE) ~ ±180
bool checkAngleTrigger(int angle, int triggerValue) {
  int absAngle = (angle < 0) ? -angle : angle;
  
  // 中心區間判斷
  if (absAngle <= triggerValue) {
    return true;
  }
  
  // 邊界區間判斷 (180 的地方)
  if (absAngle >= (180 - triggerValue)) {
    return true;
  }
  
  return false;
}

bool lockI2CBus(uint32_t timeoutMs) {
#if FREERTOS_FEATURE_ENABLED
  if (i2cMutex == NULL) {
    return true;
  }
  return xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(timeoutMs)) == pdTRUE;
#else
  (void)timeoutMs;
  return true;
#endif
}

void unlockI2CBus() {
#if FREERTOS_FEATURE_ENABLED
  if (i2cMutex != NULL) {
    xSemaphoreGive(i2cMutex);
  }
#endif
}

void initLcd1602() {
#if LCD1602_FEATURE_ENABLED
  if (!lockI2CBus(300)) {
    lcd1602Ready = false;
    Serial.println("LCD1602 init failed: I2C bus busy.");
    return;
  }

  int detectedAddress = -1;

  if (LCD1602_FORCE_BIND_ENABLED) {
    detectedAddress = (int)LCD1602_FORCED_ADDR;
    Wire.beginTransmission((uint8_t)detectedAddress);
    uint8_t error = Wire.endTransmission();
    if (error != 0) {
      lcd1602Ready = false;
      Serial.print("LCD1602 forced address 0x");
      Serial.print((uint8_t)detectedAddress, HEX);
      Serial.println(" no response.");
      unlockI2CBus();
      return;
    }
    Serial.print("LCD1602 force bind address: 0x");
    Serial.println((uint8_t)detectedAddress, HEX);
  } else {
    unlockI2CBus();
    detectedAddress = scanLcd1602Address();
    if (!lockI2CBus(300)) {
      lcd1602Ready = false;
      Serial.println("LCD1602 init failed: I2C bus busy.");
      return;
    }
  }

  if (detectedAddress < 0) {
    lcd1602Ready = false;
    Serial.println("LCD1602 not found in range 0x20~0x27.");
    unlockI2CBus();
    return;
  }

  lcd1602AddrDetected = (uint8_t)detectedAddress;

  if (lcd1602 != nullptr) {
    delete lcd1602;
    lcd1602 = nullptr;
  }

  lcd1602 = new LiquidCrystal_I2C(lcd1602AddrDetected, 16, 2);
  if (lcd1602 == nullptr) {
    lcd1602Ready = false;
    Serial.println("LCD1602 allocate failed.");
    unlockI2CBus();
    return;
  }

  delay(20);
  lcd1602->init();
  lcd1602->backlight();
  lcd1602->clear();
  delay(5);
  lcd1602->setCursor(0, 0);
  lcd1602->print("BMI160 Monitor");
  lcd1602->setCursor(0, 1);
  lcd1602->print("LCD1602 Ready");
  lcd1602Ready = true;
  lastLcdUpdateMs = millis();
  Serial.print("LCD1602 initialized (I2C 0x");
  Serial.print(lcd1602AddrDetected, HEX);
  Serial.println(").");
  unlockI2CBus();
#else
  lcd1602Ready = false;
  Serial.println("LCD1602 library not found, skip LCD display.");
#endif
}

int scanLcd1602Address() {
#if !LCD1602_FEATURE_ENABLED
  return -1;
#else
  if (!lockI2CBus(300)) {
    return -1;
  }

  int result = -1;
  for (uint8_t addr = LCD1602_SCAN_START; addr <= LCD1602_SCAN_END; addr++) {
    Wire.beginTransmission(addr);
    uint8_t error = Wire.endTransmission();
    if (error == 0) {
      result = (int)addr;
      break;
    }
  }
  unlockI2CBus();
  return result;
#endif
}

void updateLcd1602() {
#if !LCD1602_FEATURE_ENABLED
  return;
#else
  if (!lcd1602Ready || lcd1602 == nullptr) {
    return;
  }

  unsigned long now = millis();
  if (now - lastLcdUpdateMs < LCD_UPDATE_INTERVAL_MS) {
    return;
  }
  lastLcdUpdateMs = now;

  char line0[32];
  char line1[32];

  if (!bmi160_available) {
    snprintf(line0, sizeof(line0), "BMI160 Not Found");
    snprintf(line1, sizeof(line1), "Check SPI/CS pin");
  } else {
    // 加入 X: Y: Z: 標頭
    snprintf(line0, sizeof(line0), "X:%d Y:%d Z:%d", angle_x_ra, angle_y_ra, angle_z_ra);
    snprintf(line1, sizeof(line1), "X:%d Y:%d Z:%d", angle_x_filtered_ra, angle_y_filtered_ra, angle_z_filtered_ra);
  }

  if (lockI2CBus(100)) {
    lcd1602->clear(); // 依據要求加回 clear() 以解決字元偏移與殘留問題
    lcd1602->setCursor(0, 0);
    lcd1602->print(line0);
    lcd1602->setCursor(0, 1);
    lcd1602->print(line1);
    unlockI2CBus();
  }
#endif
}

// ===== 顯示數據到 Serial =====
void displayData() {
  Serial.println("BMI160 Realtime | Kalman Filter");

  Serial.print("WiFi: ");
  if (wifiConnected) {
    Serial.print("CONNECTED | SSID=");
    Serial.print(wifiSsid);
    Serial.print(" | IP=");
#if WIFI_FEATURE_ENABLED
    Serial.println(WiFi.localIP());
#else
    Serial.println("N/A");
#endif
  } else {
    Serial.println("DISCONNECTED");
  }

  // 原始加速度
  Serial.print("Accel Raw (LSB): X=");
  Serial.print(accel_x);
  Serial.print(" Y=");
  Serial.print(accel_y);
  Serial.print(" Z=");
  Serial.println(accel_z);

  // 原始角速度
  Serial.print("Gyro Raw  (LSB): X=");
  Serial.print(gyro_x);
  Serial.print(" Y=");
  Serial.print(gyro_y);
  Serial.print(" Z=");
  Serial.println(gyro_z);

  // 傾角 - 直接顯示卡爾曼濾波結果
  Serial.print("Angle Kalman(deg, -180~180): X=");
  Serial.print(angle_x_filtered_ra);
  Serial.print(" Y=");
  Serial.print(angle_y_filtered_ra);
  Serial.print(" Z=");
  Serial.print(angle_z_filtered_ra);
  Serial.println();

  Serial.println("Temp: N/A (BMI160Gen no direct temperature API)");

  // ===== 角度擊發判斷邏輯（僅監測 Y 軸卡爾曼濾波，3秒延遲觸發）=====
  unsigned long now = millis();
  
  // Y 軸（僅監測 Y 軸進行觸發）
  bool in_range_y = checkAngleTrigger(angle_y_filtered_ra, ANGLE_TRIGGER_VALUE);
  if (in_range_y && !trigger_in_range_y) {
    trigger_in_range_y = true;
    trigger_enter_time_y = now;
    trigger_activated_y = false;
  } else if (!in_range_y && trigger_in_range_y) {
    trigger_in_range_y = false;
    trigger_activated_y = false;
  }
  if (trigger_in_range_y && !trigger_activated_y && (now - trigger_enter_time_y >= TRIGGER_DELAY_MS)) {
    trigger_activated_y = true;
    Serial.println("[TRIGGER] Y-axis ACTIVATED (held for 3 sec)!");
    // 調用 HTTP 觸發
    sendHTTPTrigger();
  }
  
  // ===== 串口顯示邏輯：只監測 Y 軸觸發範圍 =====
  if (trigger_in_range_y) {
    // 在觸發範圍內，顯示 Y 軸持續時間
    Serial.print("[IN_TRIGGER_RANGE] Y-Angle Duration(ms): ");
    Serial.println(now - trigger_enter_time_y);
  }
}

// ===== 串口命令處理 =====
void processSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\r' || c == '\n') {
      String cmd = serialLineBuffer;
      serialLineBuffer = "";
      cmd.trim();

      if (cmd.length() > 0) {
        submitSerialCommand(cmd);
      }
    } else {
      if (serialLineBuffer.length() < SERIAL_CMD_MAX_LEN) {
        serialLineBuffer += c;
        serialLastCharMs = millis();
      }
    }
  }

  // 支援「無行尾」模式：輸入停止一段時間後自動執行
  if (serialLineBuffer.length() > 0) {
    unsigned long now = millis();
    if (now - serialLastCharMs >= SERIAL_CMD_IDLE_EXEC_MS) {
      String cmd = serialLineBuffer;
      serialLineBuffer = "";
      cmd.trim();
      if (cmd.length() > 0) {
        submitSerialCommand(cmd);
      }
    }
  }
}

void submitSerialCommand(const String &cmd) {
  bool queued = false;

#if FREERTOS_FEATURE_ENABLED
  if (serialCmdQueue != NULL) {
    SerialCommandMessage msg;
    cmd.toCharArray(msg.text, sizeof(msg.text));
    if (xQueueSend(serialCmdQueue, &msg, 0) == pdPASS) {
      queued = true;
    } else {
      Serial.println("Command queue full, drop command.");
    }
  }
#endif

  if (!queued) {
    handleSerialCommand(cmd);
  }
}

void processSerialCommandQueue() {
#if FREERTOS_FEATURE_ENABLED
  if (serialCmdQueue == NULL) {
    return;
  }

  SerialCommandMessage msg;
  while (xQueueReceive(serialCmdQueue, &msg, 0) == pdPASS) {
    handleSerialCommand(String(msg.text));
  }
#endif
}

#if FREERTOS_FEATURE_ENABLED
void serialCommandTask(void *pvParameters) {
  (void)pvParameters;

  for (;;) {
    processSerialCommands();
    vTaskDelay(10 / portTICK_PERIOD_MS);
  }
}

void sensorTask(void *pvParameters) {
  (void)pvParameters;

  unsigned long localNoSensorMsgMs = 0;
  for (;;) {
    if (bmi160_available) {
      readBMI160Data();
      calculateAngles();
    } else {
      unsigned long now = millis();
      if (now - localNoSensorMsgMs >= NO_SENSOR_LOG_INTERVAL_MS) {
        localNoSensorMsgMs = now;
        Serial.println("BMI160 sensor not available!");
      }
    }

    vTaskDelay(SENSOR_SAMPLE_INTERVAL_MS / portTICK_PERIOD_MS);
  }
}

void displayTask(void *pvParameters) {
  (void)pvParameters;

  for (;;) {
    unsigned long now = millis();

    if (bmi160_available && (now - lastSerialOutputMs >= SERIAL_OUTPUT_INTERVAL_MS)) {
      lastSerialOutputMs = now;
      displayData();
    }

    updateLcd1602();

    vTaskDelay(LCD_TASK_TICK_MS / portTICK_PERIOD_MS);
  }
}

void systemTask(void *pvParameters) {
  (void)pvParameters;

  for (;;) {
    checkWifiStatus();
    processSerialCommandQueue();

    vTaskDelay(SYSTEM_TASK_INTERVAL_MS / portTICK_PERIOD_MS);
  }
}
#endif

void handleSerialCommand(const String &cmd) {
  String cmdUpper = cmd;
  cmdUpper.toUpperCase();

  if (cmdUpper == "HELP" || cmdUpper == "WIFI HELP") {
    printSerialCommandHelp();
    return;
  }

  if (cmdUpper == "WIFI STATUS" || cmdUpper == "WIFI SHOW") {
    printWiFiStatus();
    return;
  }

  if (cmdUpper == "I2C SCAN") {
    scanI2CBus();
    return;
  }

  if (cmdUpper == "WIFI CONNECT") {
    connectWiFi(10000);
    return;
  }

  if (cmdUpper == "WIFI DISCONNECT") {
    disconnectWiFi();
    return;
  }

  if (cmdUpper == "WIFI SAVE") {
    saveWiFiConfig();
    return;
  }

  if (cmdUpper == "WIFI CLEAR") {
    clearWiFiConfig();
    return;
  }

  if (cmdUpper.startsWith("WIFI SETSSID ")) {
    String value = cmd.substring(13);
    value.trim();

    if (value.length() == 0) {
      Serial.println("SSID is empty. Usage: WIFI SETSSID <ssid>");
      return;
    }

    wifiSsid = value;
    Serial.print("SSID updated: ");
    Serial.println(wifiSsid);
    saveWiFiConfig();
    return;
  }

  if (cmdUpper.startsWith("WIFI SETPASS ")) {
    String value = cmd.substring(13);
    value.trim();

    wifiPassword = value;
    Serial.println("Password updated.");
    saveWiFiConfig();
    return;
  }

  if (cmdUpper.startsWith("WIFI SET ")) {
    String payload = cmd.substring(9);
    payload.trim();

    int sep = payload.indexOf(',');
    if (sep < 0) {
      sep = payload.indexOf(' ');
    }

    if (sep <= 0 || sep >= payload.length() - 1) {
      Serial.println("Usage: WIFI SET <ssid>,<password>");
      Serial.println("Example: WIFI SET MyAP,12345678");
      return;
    }

    String newSsid = payload.substring(0, sep);
    String newPass = payload.substring(sep + 1);
    newSsid.trim();
    newPass.trim();

    if (newSsid.length() == 0) {
      Serial.println("SSID is empty.");
      return;
    }

    wifiSsid = newSsid;
    wifiPassword = newPass;
    Serial.print("WiFi credentials updated. SSID: ");
    Serial.println(wifiSsid);
    saveWiFiConfig();
    Serial.println("Run WIFI CONNECT to reconnect.");
    return;
  }

  Serial.print("Unknown command: ");
  Serial.println(cmd);
  Serial.println("Type HELP for command list.");
}

void printSerialCommandHelp() {
  Serial.println("Serial Command Help:");
  Serial.println("HELP");
  Serial.println("I2C SCAN");
  Serial.println("WIFI STATUS");
  Serial.println("WIFI CONNECT");
  Serial.println("WIFI DISCONNECT");
  Serial.println("WIFI SAVE");
  Serial.println("WIFI CLEAR");
  Serial.println("WIFI SET <ssid>,<password>");
  Serial.println("WIFI SETSSID <ssid>");
  Serial.println("WIFI SETPASS <password>");
}

void scanI2CBus() {
  Serial.println("I2C scan start (0x03~0x77)...");

  if (!lockI2CBus(500)) {
    Serial.println("I2C scan failed: bus busy.");
    return;
  }

  uint8_t foundCount = 0;

  for (uint8_t addr = 0x03; addr <= 0x77; addr++) {
    Wire.beginTransmission(addr);
    uint8_t error = Wire.endTransmission();

    if (error == 0) {
      Serial.print("Found device at 0x");
      if (addr < 0x10) {
        Serial.print("0");
      }
      Serial.println(addr, HEX);
      foundCount++;
    }
  }

  unlockI2CBus();

  if (foundCount == 0) {
    Serial.println("No I2C device found.");
  } else {
    Serial.print("I2C scan done, found ");
    Serial.print(foundCount);
    Serial.println(" device(s).");
  }

#if LCD1602_FEATURE_ENABLED
  if (lcd1602Ready) {
    Serial.print("Current LCD address: 0x");
    if (lcd1602AddrDetected < 0x10) {
      Serial.print("0");
    }
    Serial.println(lcd1602AddrDetected, HEX);
  }
#endif
}

void initWiFiStorage() {
#if WIFI_CONFIG_STORAGE_ENABLED
  if (wifiPrefs.begin("wifi_cfg", false)) {
    wifiPrefsReady = true;
    Serial.println("WiFi NVS storage ready.");
  } else {
    wifiPrefsReady = false;
    Serial.println("WiFi NVS init failed.");
  }
#else
  wifiPrefsReady = false;
#endif
}

void loadWiFiConfig() {
#if WIFI_CONFIG_STORAGE_ENABLED
  if (!wifiPrefsReady) {
    Serial.println("WiFi NVS not ready, using default credentials.");
    return;
  }

  String storedSsid = wifiPrefs.getString("ssid", "");
  String storedPass = wifiPrefs.getString("pass", "");

  if (storedSsid.length() > 0) {
    wifiSsid = storedSsid;
    wifiPassword = storedPass;
    Serial.print("Loaded WiFi config from NVS. SSID: ");
    Serial.println(wifiSsid);
  } else {
    Serial.println("No saved WiFi config in NVS, using defaults.");
  }
#endif
}

void saveWiFiConfig() {
#if WIFI_CONFIG_STORAGE_ENABLED
  if (!wifiPrefsReady) {
    Serial.println("WiFi NVS not ready, cannot save.");
    return;
  }

  wifiPrefs.putString("ssid", wifiSsid);
  wifiPrefs.putString("pass", wifiPassword);
  Serial.println("WiFi config saved to NVS.");
#else
  Serial.println("WiFi NVS unavailable on this build target.");
#endif
}

void clearWiFiConfig() {
#if WIFI_CONFIG_STORAGE_ENABLED
  if (!wifiPrefsReady) {
    Serial.println("WiFi NVS not ready, cannot clear.");
    return;
  }

  wifiPrefs.remove("ssid");
  wifiPrefs.remove("pass");
  Serial.println("Saved WiFi config cleared from NVS.");
#else
  Serial.println("WiFi NVS unavailable on this build target.");
#endif
}

bool connectWiFi(unsigned long timeoutMs) {
#if !WIFI_FEATURE_ENABLED
  (void)timeoutMs;
  wifiConnected = false;
  Serial.println("WiFi not available on this build target.");
  return false;
#else
  if (wifiSsid.length() == 0) {
    Serial.println("WiFi SSID is empty. Use WIFI SETSSID first.");
    return false;
  }

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);

  Serial.print("Connecting to WiFi SSID: ");
  Serial.println(wifiSsid);

  WiFi.begin(wifiSsid.c_str(), wifiPassword.c_str());

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - start) < timeoutMs) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    wifiConnected = true;
    Serial.print("WiFi connected. IP: ");
    Serial.println(WiFi.localIP());
    return true;
  }

  wifiConnected = false;
  Serial.println("WiFi connect failed or timeout.");
  Serial.println("Check SSID/PASS and run WIFI CONNECT again.");
  return false;
#endif
}

void disconnectWiFi() {
#if WIFI_FEATURE_ENABLED
  WiFi.disconnect(true, false);
#endif
  wifiConnected = false;
  Serial.println("WiFi disconnected.");
}

void printWiFiStatus() {
  Serial.println("WiFi Status:");
  Serial.print("SSID: ");
  Serial.println(wifiSsid);
  Serial.print("Connected: ");
  Serial.println(wifiConnected ? "YES" : "NO");

#if WIFI_FEATURE_ENABLED
  if (wifiConnected) {
    Serial.print("IP: ");
    Serial.println(WiFi.localIP());
    Serial.print("RSSI: ");
    Serial.print(WiFi.RSSI());
    Serial.println(" dBm");
  }
#else
  Serial.println("WiFi stack unavailable for current target.");
#endif
}

void checkWifiStatus() {
#if WIFI_FEATURE_ENABLED
  bool currentConnected = (WiFi.status() == WL_CONNECTED);

  if (currentConnected != wifiConnected) {
    wifiConnected = currentConnected;

    if (wifiConnected) {
      Serial.print("[WiFi] connected, IP: ");
      Serial.println(WiFi.localIP());
    } else {
      Serial.println("[WiFi] disconnected");
    }
  }
#else
  wifiConnected = false;
#endif
}

// ===== HTTP 觸發函數 =====
void sendHTTPTrigger() {
  if (!wifiConnected || (millis() - last_http_trigger_ms < HTTP_TRIGGER_COOLDOWN_MS)) {
    if (!wifiConnected) {
      Serial.println("[HTTP] WiFi not connected, skipping trigger.");
    } else {
      Serial.println("[HTTP] Cooldown active, skipping trigger.");
    }
    return;
  }

  HTTPClient http;
  
  // 建立 JSON 負載
  String duration = String(millis() - trigger_enter_time_y);
  String angle = String(angle_y_filtered_ra);
  String timestamp = String(millis());
  
  String jsonPayload = "{\"triggered\":true,\"duration_ms\":" + duration + 
                       ",\"y_angle\":" + angle + 
                       ",\"timestamp\":" + timestamp + 
                       ",\"device_id\":\"ESP32_001\"}";
  
  Serial.print("[HTTP] Sending to ");
  Serial.print(SERVER_URL);
  Serial.print(" | Payload: ");
  Serial.println(jsonPayload);
  
  http.begin(SERVER_URL);
  http.addHeader("Content-Type", "application/json");
  
  int httpResponseCode = http.POST(jsonPayload);
  
  if (httpResponseCode > 0) {
    Serial.print("[HTTP] Response Code: ");
    Serial.println(httpResponseCode);
    
    if (httpResponseCode == 200) {
      String response = http.getString();
      Serial.print("[HTTP] ✓ Trigger sent successfully. Response: ");
      Serial.println(response);
    } else {
      Serial.println("[HTTP] ✗ Server responded with non-200 status.");
    }
  } else {
    Serial.print("[HTTP] ✗ Error: ");
    Serial.println(http.errorToString(httpResponseCode));
  }
  
  http.end();
  last_http_trigger_ms = millis();
}

