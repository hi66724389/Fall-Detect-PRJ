// 程式架構說明：
// 現在代碼執行的動作：
// 1. 初始化 OLED 顯示屏、BMI160 感測器和 WiFi 連接。
// 2. 若 WiFi 連接成功，蜂鳴器發出提示音。
// 3. 提供網頁介面以修改 WiFi、REST API 和 ThingSpeak 設定。
// 4. 在主循環中：
//    - 從每個 BMI160 感測器讀取加速度、角速度和溫度數據。
//    - 顯示每顆感測器的數據。
//    - 將讀取的數據上傳至 ThingSpeak。
//    - 提供 HTTP 伺服器處理網頁設定請求。

#include <Wire.h>             //一般通訊
#include <SoftwareSerial.h>   //通訊PC
#include <SPI.h>              //通訊SPI
#include <WiFi.h>             //網路
#include <HTTPClient.h>       //聯網API
#include <Adafruit_GFX.h>     //小螢幕-圖像顯示
#include <Adafruit_SSD1306.h> //小螢幕
//#include <FastIMU.h>        //BMI160程式庫
#include <BMI160Gen.h>        //BMI160程式庫
#include <math.h>             //數學函式庫，用於計算角度
#include <WebServer.h>        //網頁伺服器
#include <ArduinoJson.h>      //Json格式資料

// OLED 顯示屏
#define OLED_RESET -1
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
TwoWire I2CBus = TwoWire(0);  // 宣告 I2C 物件_在非I2C名時須使用_自訂不用
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &I2CBus, OLED_RESET);

// 定義 I2C 引腳-[&I2CBus]
#define I2C_SDA 23 // 更改為你想使用的 SDA 引腳
#define I2C_SCL 22 // 更改為你想使用的 SCL 引腳

// 定義 SPI 引腳-[SPI]
#define SPI_MISO 18 // SPI 主機輸入從機輸出
#define SPI_MOSI 19 // SPI 主機輸出從機輸入
#define SPI_SCK 5  // SPI 時鐘線

// 定義震動模塊的控制引腳
#define VIBRATION_1 14
#define VIBRATION_2 12
#define VIBRATION_3 13
#define VIBRATION_4 17
#define VIBRATION_5 16

// 定義片選引腳
#define BMI160_CS_1 32
#define BMI160_CS_2 33
#define BMI160_CS_3 25
#define BMI160_CS_4 26
//#define BMI160_CS_5 27

// 任務句柄
TaskHandle_t Task1Handle = NULL;
TaskHandle_t Task2Handle = NULL;
TaskHandle_t Task3Handle = NULL;
TaskHandle_t Task4Handle = NULL;
TaskHandle_t Task5Handle = NULL;
TaskHandle_t Task6Handle = NULL;
TaskHandle_t Task7Handle = NULL;
TaskHandle_t Task8Handle = NULL;

// SPI 設置：時鐘頻率 1MHz，數據高位在前，SPI 模式 0
SPISettings bmi160SpiSettings(1000000, MSBFIRST, SPI_MODE0);

// WiFi 憑證
String ssid = "TBC-131";
String password = "036672432";
String ssid_def = ssid;
String password_def = password;

//google apps script url
const char* google_apps_script_URL = "https://script.google.com/macros/s/AKfycbxC07UR_jWnlJy5CTOfkPmdarFlWJF0PBtBq7tNhf1p3XwaTMfMsNWBAaUkfnMHElx57Q/exec";

// REST API 端點
String serverUrl = "http://your_flask_server_address:5000/data";

/*
// ThingSpeak API 端點和 API 密鑰
String thingspeakUrl = "http://api.thingspeak.com/update";
String apiKey = "your_thingspeak_api_key";
*/

bool isWifiConnected = false;      // 用來追踪 WiFi 連接狀態
bool isDataUploaded = false;       // 用來追踪數據是否成功上傳

WebServer server(80);

// 公共變數宣告，用於設定延遲時間，以分鐘為單位
int delay_time_minutes = 5;  // 延遲時間，以分鐘為單位

// 轉換公式：將分鐘轉換為毫秒
int delay_time_ms = delay_time_minutes * 60 * 1000;

// 創建停止偵測 bool
bool stopDetection = false;

//calData bmi160_cal;  // 創建校準數據物件
//bmi160_cal.valid = true;  // 設置校準數據有效

/*
// 在全域中定義並初始化校準數據
//calData bmi160_cal = {true};  // 創建並設置校準數據有效
calData bmi160_cal = { 0 };  // 創建並設置校準數據有效
AccelData accelData;    //Sensor data
GyroData gyroData;
MagData magData;
*/

// 宣告每一個 BMI160 感測器物件
// 創建感測器物件
/*
BMI160 bmi160_1;
BMI160 bmi160_2;
BMI160 bmi160_3;
BMI160 bmi160_4;
BMI160 bmi160_5;
*/

BMI160GenClass bmi160_1;
BMI160GenClass bmi160_2;
BMI160GenClass bmi160_3;
BMI160GenClass bmi160_4;
//BMI160GenClass bmi160_5;

// BMI160 感測器
//debug-bool
bool bmi160_1_available = false;  // 用來追踪 BMI160-1 的狀態
bool bmi160_2_available = false;  // 用來追踪 BMI160-2 的狀態
bool bmi160_3_available = false;  // 用來追踪 BMI160-3 的狀態
bool bmi160_4_available = false;  // 用來追踪 BMI160-4 的狀態
//bool bmi160_5_available = false;  // 用來追踪 BMI160-5 的狀態

/*
// 宣告各 BMI160 感測器數據變數
float bmi160_1_accel_x, bmi160_1_accel_y, bmi160_1_accel_z;
float bmi160_1_gyro_x, bmi160_1_gyro_y, bmi160_1_gyro_z;
float bmi160_1_temp;

float bmi160_2_accel_x, bmi160_2_accel_y, bmi160_2_accel_z;
float bmi160_2_gyro_x, bmi160_2_gyro_y, bmi160_2_gyro_z;
float bmi160_2_temp;

float bmi160_3_accel_x, bmi160_3_accel_y, bmi160_3_accel_z;
float bmi160_3_gyro_x, bmi160_3_gyro_y, bmi160_3_gyro_z;
float bmi160_3_temp;

float bmi160_4_accel_x, bmi160_4_accel_y, bmi160_4_accel_z;
float bmi160_4_gyro_x, bmi160_4_gyro_y, bmi160_4_gyro_z;
float bmi160_4_temp;

float bmi160_5_accel_x, bmi160_5_accel_y, bmi160_5_accel_z;
float bmi160_5_gyro_x, bmi160_5_gyro_y, bmi160_5_gyro_z;
float bmi160_5_temp;
*/

// 宣告各 BMI160 感測器數據變數
int16_t bmi160_1_accel_x, bmi160_1_accel_y, bmi160_1_accel_z;
int16_t bmi160_1_gyro_x, bmi160_1_gyro_y, bmi160_1_gyro_z;
int16_t bmi160_1_temp;

float bmi160_1_angle_x, bmi160_1_angle_y, bmi160_1_angle_z;
int bmi160_1_angle_x_ra, bmi160_1_angle_y_ra, bmi160_1_angle_z_ra;

int16_t bmi160_2_accel_x, bmi160_2_accel_y, bmi160_2_accel_z;
int16_t bmi160_2_gyro_x, bmi160_2_gyro_y, bmi160_2_gyro_z;
int16_t bmi160_2_temp;

float bmi160_2_angle_x, bmi160_2_angle_y, bmi160_2_angle_z;
int bmi160_2_angle_x_ra, bmi160_2_angle_y_ra, bmi160_2_angle_z_ra;

int16_t bmi160_3_accel_x, bmi160_3_accel_y, bmi160_3_accel_z;
int16_t bmi160_3_gyro_x, bmi160_3_gyro_y, bmi160_3_gyro_z;
int16_t bmi160_3_temp;

float bmi160_3_angle_x, bmi160_3_angle_y, bmi160_3_angle_z;
int bmi160_3_angle_x_ra, bmi160_3_angle_y_ra, bmi160_3_angle_z_ra;

int16_t bmi160_4_accel_x, bmi160_4_accel_y, bmi160_4_accel_z;
int16_t bmi160_4_gyro_x, bmi160_4_gyro_y, bmi160_4_gyro_z;
int16_t bmi160_4_temp;

float bmi160_4_angle_x, bmi160_4_angle_y, bmi160_4_angle_z;
int bmi160_4_angle_x_ra, bmi160_4_angle_y_ra, bmi160_4_angle_z_ra;

/*
int16_t bmi160_5_accel_x, bmi160_5_accel_y, bmi160_5_accel_z;
int16_t bmi160_5_gyro_x, bmi160_5_gyro_y, bmi160_5_gyro_z;
int16_t bmi160_5_temp;

float bmi160_5_angle_x, bmi160_5_angle_y, bmi160_5_angle_z;
int bmi160_5_angle_x_ra, bmi160_5_angle_y_ra, bmi160_5_angle_z_ra;
*/

unsigned long start_time_inside = 0; // 紀錄條件成立的開始時間
bool condition_met_inside = false;   // 條件是否成立的旗標
const unsigned long SUSTAIN_TIME_inside = 5000; // 條件需維持的時間（以毫秒為單位）

unsigned long start_time_down = 0; // 紀錄 BMI160 2 條件成立的開始時間
bool condition_met_down = false;   // 條件是否成立的旗標
const unsigned long SUSTAIN_TIME_down = 5000; // 條件需維持的時間（以毫秒為單位）

unsigned long start_time_side_L = 0; // 紀錄 BMI160 1 條件成立的開始時間（範圍 180 ~ -80）
bool condition_met_side_L = false;   // 條件是否成立的旗標（範圍 180 ~ -80）

unsigned long start_time_side_R = 0; // 紀錄 BMI160 1 條件成立的開始時間（範圍 -100 ~ -180）
bool condition_met_side_R = false;   // 條件是否成立的旗標（範圍 -100 ~ -180）

const unsigned long SUSTAIN_TIME_side_LR = 5000; // 條件需維持的時間（以毫秒為單位）

unsigned long start_time_up = 0; // 紀錄 BMI160 2 條件成立的開始時間（範圍 -100 ~ -180）
bool condition_met_up = false;   // 條件是否成立的旗標（範圍 -100 ~ -180）

const unsigned long SUSTAIN_TIME_up = 5000; // 條件需維持的時間（以毫秒為單位）

// 狀態累積數(單事件累積數)
unsigned long maintain_time_inside = 0;  // 儲存維持時間（毫秒）
unsigned long maintain_time_down = 0;    // 儲存維持時間（毫秒）
unsigned long maintain_time_side_LR = 0;  // 儲存維持時間（毫秒）
unsigned long maintain_time_side_L = 0;  // 儲存維持時間（毫秒）
unsigned long maintain_time_side_R = 0;  // 儲存維持時間（毫秒）
unsigned long maintain_time_up = 0;      // 儲存維持時間（毫秒）
// 狀態累積數(五分內累積多事件統整時數)
unsigned long maintain_time_inside_COUNT = 0;  // 儲存維持時間（毫秒）
unsigned long maintain_time_down_COUNT = 0;    // 儲存維持時間（毫秒）
unsigned long maintain_time_side_LR_COUNT = 0;  // 儲存維持時間（毫秒）
unsigned long maintain_time_side_L_COUNT = 0;  // 儲存維持時間（毫秒）
unsigned long maintain_time_side_R_COUNT = 0;  // 儲存維持時間（毫秒）
unsigned long maintain_time_up_COUNT = 0;      // 儲存維持時間（毫秒）
// 狀態累積數(單事件顯示結束不被5分鐘upload重置數)
unsigned long maintain_time_inside_COUNT2 = 0;  // 儲存維持時間（毫秒）
unsigned long maintain_time_down_COUNT2 = 0;    // 儲存維持時間（毫秒）
unsigned long maintain_time_side_LR_COUNT2 = 0;  // 儲存維持時間（毫秒）
unsigned long maintain_time_side_L_COUNT2 = 0;  // 儲存維持時間（毫秒）
unsigned long maintain_time_side_R_COUNT2 = 0;  // 儲存維持時間（毫秒）
unsigned long maintain_time_up_COUNT2 = 0;      // 儲存維持時間（毫秒）

// 公共變數宣告，用於儲存轉換後的時間字串
String maintain_time_down_cov;
String maintain_time_inside_cov;
String maintain_time_side_LR_cov;
String maintain_time_side_L_cov;
String maintain_time_side_R_cov;
String maintain_time_up_cov;
String timestamp_cov;

// 狀態累積數(五分內累積事件時數的字串轉換)
String maintain_time_down_COUNT_cov;
String maintain_time_inside_COUNT_cov;
String maintain_time_side_LR_COUNT_cov;
String maintain_time_side_L_COUNT_cov;
String maintain_time_side_R_COUNT_cov;
String maintain_time_up_COUNT_cov;

// 狀態累積數(單事件顯示結束不被5分鐘upload重置數的字串轉換)
String maintain_time_down_COUNT2_cov;
String maintain_time_inside_COUNT2_cov;
String maintain_time_side_LR_COUNT2_cov;
String maintain_time_side_L_COUNT2_cov;
String maintain_time_side_R_COUNT2_cov;
String maintain_time_up_COUNT2_cov;

// 公用變數
String timestamp_cov;

String convertMillisToTimeString(unsigned long millis) {
  unsigned long totalSeconds = millis / 1000;
  unsigned int hours = totalSeconds / 3600;
  unsigned int minutes = (totalSeconds % 3600) / 60;
  unsigned int seconds = totalSeconds % 60;

  char timeString[9]; // 格式為 "HH:MM:SS"，總長度為 8 字元 + 1 個結束符
  sprintf(timeString, "%02u:%02u:%02u", hours, minutes, seconds);
  return String(timeString);
}

/*
// 狀態有無int
int DECT_angle_inside_buzz_V23_TRIG = 0;
int DECT_angle_down_buzz_V45_TRIG = 0;
int DECT_angle_side_LR_buzz_V45_TRIG = 0;
int DECT_angle_side_L_buzz_V45_TRIG = 0;
int DECT_angle_side_R_buzz_V45_TRIG = 0;
int DECT_angle_up_buzz_V145_TRIG = 0;
*/

// 定義過濾係數（使用平均數算法）
#define FILTER_WINDOW 10
float angleXBuffer[FILTER_WINDOW] = {0};
float angleYBuffer[FILTER_WINDOW] = {0};
float angleZBuffer[FILTER_WINDOW] = {0};
int filterIndex = 0;
float sumAngleX = 0;
float sumAngleY = 0;
float sumAngleZ = 0;

///////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////
// 初始化設置函數，包括 OLED 顯示屏、SPI、I2C、WiFi 連接和 WebServer 的設置
void setup() {
  Serial.begin(921600); // 初始化 Serial 通訊
  while (!Serial);      // 等待串口打開

  // 初始化 SPI 總線
  SPI.begin(SPI_SCK, SPI_MISO, SPI_MOSI);
  SPI.beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE3));  // 設定 SPI 速度為 1 MHz

  // 初始化 I2C 總線
  I2CBus.begin(I2C_SDA, I2C_SCL);

  // 初始化震動模塊引腳
  pinMode(VIBRATION_1, OUTPUT);
  pinMode(VIBRATION_2, OUTPUT);
  pinMode(VIBRATION_3, OUTPUT);
  pinMode(VIBRATION_4, OUTPUT);
  pinMode(VIBRATION_5, OUTPUT);

  // 初始化時將所有震動模塊關閉
  digitalWrite(VIBRATION_1, LOW);
  digitalWrite(VIBRATION_2, LOW);
  digitalWrite(VIBRATION_3, LOW);
  digitalWrite(VIBRATION_4, LOW);
  digitalWrite(VIBRATION_5, LOW);

  // #test
  // 初始化時將所有震動模塊關閉
  digitalWrite(VIBRATION_1, HIGH);
  digitalWrite(VIBRATION_2, HIGH);
  digitalWrite(VIBRATION_3, HIGH);
  digitalWrite(VIBRATION_4, HIGH);
  digitalWrite(VIBRATION_5, HIGH);
  
  // 設置所有片選引腳為輸出模式，並默認設為高電平（未選中狀態）
  pinMode(BMI160_CS_1, OUTPUT);
  pinMode(BMI160_CS_2, OUTPUT);
  pinMode(BMI160_CS_3, OUTPUT);
  pinMode(BMI160_CS_4, OUTPUT);
  //pinMode(BMI160_CS_5, OUTPUT);

  digitalWrite(BMI160_CS_1, HIGH);
  digitalWrite(BMI160_CS_2, HIGH);
  digitalWrite(BMI160_CS_3, HIGH);
  digitalWrite(BMI160_CS_4, HIGH);
  //digitalWrite(BMI160_CS_5, HIGH);
/*
  bmi160_1.init(bmi160_cal, BMI160_CS_1);
  bmi160_2.init(bmi160_cal, BMI160_CS_2);
  bmi160_3.init(bmi160_cal, BMI160_CS_3);
  bmi160_4.init(bmi160_cal, BMI160_CS_4);
  bmi160_5.init(bmi160_cal, BMI160_CS_5);
*/
/*
  int result = bmi160_1.init(bmi160_cal, BMI160_CS_1);
  Serial.print("BMI160-1 init result: ");
  Serial.println(result);
*/
  delay(2000);

  // 初始化每個 BMI160 感測器
  Serial.println("Initializing BMI160 sensors...");

  if (bmi160_1.begin(BMI160GenClass::SPI_MODE, BMI160_CS_1)) {
    Serial.println("BMI160-1 initialized successfully");
    bmi160_1_available = true;
  } else {
    Serial.println("BMI160-1 not found");
    bmi160_1_available = false;
  }

  if (bmi160_2.begin(BMI160GenClass::SPI_MODE, BMI160_CS_2)) {
    Serial.println("BMI160-2 initialized successfully");
    bmi160_2_available = true;
  } else {
    Serial.println("BMI160-2 not found");
    bmi160_2_available = false;
  }

  if (bmi160_3.begin(BMI160GenClass::SPI_MODE, BMI160_CS_3)) {
    Serial.println("BMI160-3 initialized successfully");
    bmi160_3_available = true;
  } else {
    Serial.println("BMI160-3 not found");
    bmi160_3_available = false;
  }

  if (bmi160_4.begin(BMI160GenClass::SPI_MODE, BMI160_CS_4)) {
    Serial.println("BMI160-4 initialized successfully");
    bmi160_4_available = true;
  } else {
    Serial.println("BMI160-4 not found");
    bmi160_4_available = false;
  }
/*
  if (bmi160_5.begin(BMI160GenClass::SPI_MODE, BMI160_CS_5)) {
    Serial.println("BMI160-5 initialized successfully");
    bmi160_5_available = true;
  } else {
    Serial.println("BMI160-5 not found");
    bmi160_5_available = false;
  }
*/
  Serial.println("BMI160 initialization complete.");
  
/*
  // 初始化 BMI160-1
  if (bmi160_1.init(bmi160_cal, BMI160_CS_1) == 0) {
    Serial.println("BMI160-1 initialized successfully");
    bmi160_1_available = true;
  } else {
    Serial.println("BMI160-1 not found");
    bmi160_1_available = false;
  }

  // 初始化 BMI160-2
  if (bmi160_2.init(bmi160_cal, BMI160_CS_2) == 0) {
    Serial.println("BMI160-2 initialized successfully");
    bmi160_2_available = true;
  } else {
    Serial.println("BMI160-2 not found");
    bmi160_2_available = false;
  }

  // 初始化 BMI160-3
  if (bmi160_3.init(bmi160_cal, BMI160_CS_3) == 0) {
    Serial.println("BMI160-3 initialized successfully");
    bmi160_3_available = true;
  } else {
    Serial.println("BMI160-3 not found");
    bmi160_3_available = false;
  }

  // 初始化 BMI160-4
  if (bmi160_4.init(bmi160_cal, BMI160_CS_4) == 0) {
    Serial.println("BMI160-4 initialized successfully");
    bmi160_4_available = true;
  } else {
    Serial.println("BMI160-4 not found");
    bmi160_4_available = false;
  }

  // 初始化 BMI160-5
  if (bmi160_5.init(bmi160_cal, BMI160_CS_5) == 0) {
    Serial.println("BMI160-5 initialized successfully");
    bmi160_5_available = true;
  } else {
    Serial.println("BMI160-5 not found");
    bmi160_5_available = false;
  }

  */

/*
  // Initialize display
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("OLED allocation failed");
    for (;;);
  }
  display.display();
  delay(2000);
  display.clearDisplay();
*/


// Initialize display
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
  Serial.println("OLED allocation failed");
  // 可以嘗試進行一些其他操作，如重試，或者允許程序繼續運行
} else {
  display.display();
  delay(2000);
  display.clearDisplay();
}

/*
  // 初始化 OLED 顯示屏
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("SSD1306 allocation failed");
    for (;;);
  }
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.display();
*/

  // WiFi 連接
  WiFi.begin(ssid.c_str(), password.c_str());
  unsigned long wifiStartTime = millis();
  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - wifiStartTime > 10000) { // 10秒超時
      display.clearDisplay();
      display.setTextSize(1);
      display.setTextColor(SSD1306_WHITE);
      display.setCursor(0, 0);
      display.println("WiFi connection failed");
      display.display();
      delay(2000);
      break;
    }
    Serial.println("Connecting to WiFi...");
    delay(500);
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("Connected to WiFi");
  }

  // 初始化 WebServer
  server.on("/", handleRoot);
  server.on("/save", HTTP_POST, handleSave);
  server.begin();
  Serial.println("HTTP server started");
  checkWifiStatus();
  uploadToThingSpeak();
  // 顯示狀態到 OLED 屏幕
  displayStatus();

  //delay(3000);

  // 創建兩個任務
  xTaskCreatePinnedToCore(Task1, "Task 1", 10000, NULL, 1, &Task1Handle, 0);
  xTaskCreatePinnedToCore(Task2, "Task 2", 10000, NULL, 1, &Task2Handle, 1);
  xTaskCreatePinnedToCore(Task3, "Task 3", 10000, NULL, 1, &Task3Handle, tskNO_AFFINITY);
  xTaskCreatePinnedToCore(Task4, "Task 4", 10000, NULL, 1, &Task4Handle, tskNO_AFFINITY);
  xTaskCreatePinnedToCore(Task5, "Task 5", 10000, NULL, 1, &Task5Handle, tskNO_AFFINITY);
  xTaskCreatePinnedToCore(Task6, "Task 6", 10000, NULL, 1, &Task6Handle, tskNO_AFFINITY);
  xTaskCreatePinnedToCore(Task7, "Task 7", 10000, NULL, 1, &Task7Handle, tskNO_AFFINITY);
  xTaskCreatePinnedToCore(Task8, "Task 8", 10000, NULL, 1, &Task8Handle, tskNO_AFFINITY);

  // 開始主要進程
  //mainProcess();
}

// 任務 1
void Task1(void *pvParameters) {
  stopDetection = false;

  while (true) {
    server.handleClient();
    DETC_Data();//
    display_showup();//
    DETC_DataShowOut();//
    //uploadToThingSpeak();
  }
}

// 任務 2
void Task2(void *pvParameters) {
  while (true)
  {
    //uploadToThingSpeak();
  }
}

// 任務 3
void Task3(void *pvParameters) {
  while (true)
  {
    DECT_angle_inside_buzz_V23();
    vTaskDelay(1); // 添加延遲
  }
}

// 任務 4
void Task4(void *pvParameters) {
  while (true)
  {
    DECT_angle_down_buzz_V45();
  }
}

// 任務 5
void Task5(void *pvParameters) {
  while (true)
  {
    DECT_angle_side_LR_buzz_V45();
    vTaskDelay(1); // 添加延遲
  }
}

// 任務 6
void Task6(void *pvParameters) {
  while (true)
  {
    DECT_angle_up_buzz_V145();
    vTaskDelay(1); // 添加延遲
  }
}

/*
// 任務 7
void Task7(void *pvParameters) {
  while (true)
  {
    delay(delay_time_ms);
    upload_to_google_sheets();
  }
}
*/

// 任務 7
void Task7(void *pvParameters) {
  while (true)
  {
    vTaskDelay(delay_time_ms / portTICK_PERIOD_MS);
    upload_to_google_sheets();
  }
}

// 任務 8
void Task8(void *pvParameters) {
  while (true)
  {
    updateMaintainTimeCounts();

    updateConvertedTimes();
    updateConvertedTimes_COUNT();
    updateConvertedTimes_COUNT2();
    vTaskDelay(30); // 添加延遲
  }
}

void mainProcess() {
  stopDetection = false;

  while (true) {
    server.handleClient();
    DETC_Data();
    display_showup();
    DETC_DataShowOut();
    uploadToThingSpeak();
  }
    //#test
/*
    unsigned long previousMillis1 = 0;
    unsigned long previousMillis2 = 0;

    const long interval1 = 10;  // 間隔1，500毫秒
    const long interval2 = 100; // 間隔2，1000毫秒

    
    unsigned long currentMillis = millis();

    // 迴圈1的邏輯，每500毫秒執行一次
    if (currentMillis - previousMillis1 >= interval1) {
        previousMillis1 = currentMillis;
        server.handleClient();
        DETC();
        uploadToThingSpeak();
        // 監測 WiFi 狀態
        checkWifiStatus();
        display_showup();
    }

    // 迴圈2的邏輯，每1000毫秒執行一次
    if (currentMillis - previousMillis2 >= interval2) {
        previousMillis2 = currentMillis;
        DETC_DataShowOut();
        }
    }
*/

/*
    server.handleClient();
    DETC();
    DETC_DataShowOut();
    uploadToThingSpeak();
    // 監測 WiFi 狀態
    checkWifiStatus();

    // 顯示狀態到 OLED 屏幕
    displayStatus();
*/
}

// 主循環函數，不再執行主要進程，只處理 HTTP 伺服器的請求
void loop() {
  //Serial.println("loop");
  // 空的循環函數，因為主要進程只需執行一次
  //server.handleClient(); // 處理 HTTP 請求，允許用戶隨時更新設置

  // 監測 WiFi 狀態
  //checkWifiStatus();

  // 顯示狀態到 OLED 屏幕
  //displayStatus();
  //DETC();
  // 其他程式運行
  //delay(2000);  // 每 2 秒更新一次顯示
}

// 網頁設定處理函數
void handleRoot() {
  String html = "<html><body>"
                "<h1>ESP32 Configuration Page</h1>"
                "<form action='/save' method='POST'>"
                "<label>WiFi SSID:</label><input type='text' name='ssid' value='" + ssid + "'><br>"
                "<label>WiFi Password:</label><input type='text' name='password' value='" + password + "'><br>"
                "<label>Google Apps-Script Endpoint:</label><input type='text' name='google_apps_script_URL' value='" + google_apps_script_URL + "'><br>"
                //"<label>ThingSpeak API URL:</label><input type='text' name='thingspeakUrl' value='" + thingspeakUrl + "'><br>"
                //"<label>ThingSpeak API Key:</label><input type='text' name='apiKey' value='" + apiKey + "'><br>"
                "<input type='submit' value='Save and Run'>"
                "</form>"
                "</body></html>";
  server.send(200, "text/html", html);
}

// 保存設定處理函數
void handleSave() {
  if (server.hasArg("ssid")) {
    ssid = server.arg("ssid");
  }
  if (server.hasArg("password")) {
    password = server.arg("password");
  }
  if (server.hasArg("serverUrl")) {
    serverUrl = server.arg("serverUrl");
  }
  if (server.hasArg("thingspeakUrl")) {
    thingspeakUrl = server.arg("thingspeakUrl");
  }
  if (server.hasArg("apiKey")) {
    apiKey = server.arg("apiKey");
  }
  server.send(200, "text/html", "<html><body><h1>Settings Saved</h1><p>Restarting main process...</p></body></html>");

  // 停止偵測，然後重新啟動主要進程
  stopDetection = true;
  delay(1000); // 等待偵測迴圈停止
  stopDetection = false;
  mainProcess(); // 重新啟動主要程式
}

//上傳至ThingSpeak的暫時代碼
void uploadToThingSpeak() {
  if (WiFi.status() == WL_CONNECTED) {
    HTTPClient http;

    String url = thingspeakUrl + "?api_key=" + apiKey + "&field1=" + bmi160_1_accel_x + "&field2=" + bmi160_1_accel_y + "&field3=" + bmi160_1_accel_z;
    http.begin(url);
    int httpResponseCode = http.GET();

    if (httpResponseCode > 0) {
      Serial.println("Data uploaded successfully: " + String(httpResponseCode));
      isDataUploaded = true;
    } else {
      Serial.print("Error on sending GET: ");
      Serial.println(httpResponseCode);
      isDataUploaded = false;
    }
    http.end();
  } else {
    Serial.println("Error: WiFi not connected");
    isDataUploaded = false;
  }
}

// BMI160-1 資料偵測函數
void bmi160_1_data() {
  // 讀取加速度和角速度數據
  bmi160_1.getMotion6(&bmi160_1_accel_x, &bmi160_1_accel_y, &bmi160_1_accel_z, &bmi160_1_gyro_x, &bmi160_1_gyro_y, &bmi160_1_gyro_z);

  // 將加速度計數據轉換為角度（以水平的 0 度為基準）
  bmi160_1_angle_x = atan2(bmi160_1_accel_y, bmi160_1_accel_z) * 180 / PI;
  bmi160_1_angle_y = atan2(bmi160_1_accel_x, bmi160_1_accel_z) * 180 / PI;
  bmi160_1_angle_z = atan2(bmi160_1_accel_x, bmi160_1_accel_y) * 180 / PI;

  // 將計算的角度數據四捨五入，並保存至對應變數
  bmi160_1_angle_x_ra = round(bmi160_1_angle_x);
  bmi160_1_angle_y_ra = round(bmi160_1_angle_y);
  bmi160_1_angle_z_ra = round(bmi160_1_angle_z);
//#test
/*
  Serial.print("Sensor 1 - Filtered Angle X: ");
  Serial.print(bmi160_1_angle_x_ra);
  Serial.print(" Y: ");
  Serial.print(bmi160_1_angle_y_ra);
  Serial.print(" Z: ");
  Serial.println(bmi160_1_angle_z_ra);
*/
/*
  AccelData accel;
  GyroData gyro;

  // 更新數據
  bmi160_1.update();

  // 讀取加速度數據
  bmi160_1.getAccel(&accel);
  bmi160_1_accel_x = accel.accelX;
  bmi160_1_accel_y = accel.accelY;
  bmi160_1_accel_z = accel.accelZ;

  // 讀取角速度數據
  bmi160_1.getGyro(&gyro);
  bmi160_1_gyro_x = gyro.gyroX;
  bmi160_1_gyro_y = gyro.gyroY;
  bmi160_1_gyro_z = gyro.gyroZ;

  // 讀取溫度數據
  bmi160_1_temp = bmi160_1.getTemp();
*/
}

// BMI160-1 資料顯示函數
void bmi160_1_DSO() {
  Serial.println("BMI160-1 Data:");

  // 顯示加速度數據
  Serial.print("Acceleration: X=");
  Serial.print(bmi160_1_accel_x); //(bmi160_1_accel_x, 2) 顯示小數點後兩位
  Serial.print(" g, Y=");
  Serial.print(bmi160_1_accel_y);
  Serial.print(" g, Z=");
  Serial.print(bmi160_1_accel_z);
  Serial.println(" g");

  // 顯示角速度數據
  Serial.print("Angular Velocity: X=");
  Serial.print(bmi160_1_gyro_x);
  Serial.print(" °/s, Y=");
  Serial.print(bmi160_1_gyro_y);
  Serial.print(" °/s, Z=");
  Serial.print(bmi160_1_gyro_z);
  Serial.println(" °/s");

  // 顯示角度數據（VARD）
  Serial.print("VARD: X=");
  Serial.print(bmi160_1_angle_x_ra);
  Serial.print(" °/s, Y=");
  Serial.print(bmi160_1_angle_y_ra);
  Serial.print(" °/s, Z=");
  Serial.print(bmi160_1_angle_z_ra);
  Serial.println(" °/s");

  // 顯示溫度
  Serial.print("Temperature: ");
  Serial.print(bmi160_1_temp);
  Serial.println(" °C");
/*
  Serial.println("BMI160-1 Data:");
  Serial.printf("Acceleration: X=%.2f g, Y=%.2f g, Z=%.2f g\n", bmi160_1_accel_x, bmi160_1_accel_y, bmi160_1_accel_z);
  Serial.printf("Angular Velocity: X=%.2f °/s, Y=%.2f °/s, Z=%.2f °/s\n", bmi160_1_gyro_x, bmi160_1_gyro_y, bmi160_1_gyro_z);
  Serial.printf("VARD: X=%.2f °/s, Y=%.2f °/s, Z=%.2f °/s\n", bmi160_1_angle_x_ra, bmi160_1_angle_y_ra, bmi160_1_angle_z_ra);
  Serial.printf("Temperature: %.2f °C\n", bmi160_1_temp);
*/
}

// BMI160-2 資料偵測函數
void bmi160_2_data() {
  // 讀取加速度和角速度數據
  bmi160_2.getMotion6(&bmi160_2_accel_x, &bmi160_2_accel_y, &bmi160_2_accel_z, &bmi160_2_gyro_x, &bmi160_2_gyro_y, &bmi160_2_gyro_z);

  // 將加速度計數據轉換為角度（以水平的 0 度為基準）
  bmi160_2_angle_x = atan2(bmi160_2_accel_y, bmi160_2_accel_z) * 180 / PI;
  bmi160_2_angle_y = atan2(bmi160_2_accel_x, bmi160_2_accel_z) * 180 / PI;
  bmi160_2_angle_z = atan2(bmi160_2_accel_x, bmi160_2_accel_y) * 180 / PI;

  // 將計算的角度數據四捨五入，並保存至對應變數
  bmi160_2_angle_x_ra = round(bmi160_2_angle_x);
  bmi160_2_angle_y_ra = round(bmi160_2_angle_y);
  bmi160_2_angle_z_ra = round(bmi160_2_angle_z);

/*
  AccelData accel;
  GyroData gyro;

  // 更新數據
  bmi160_2.update();

  // 讀取加速度數據
  bmi160_2.getAccel(&accel);
  bmi160_2_accel_x = accel.accelX;
  bmi160_2_accel_y = accel.accelY;
  bmi160_2_accel_z = accel.accelZ;

  // 讀取角速度數據
  bmi160_2.getGyro(&gyro);
  bmi160_2_gyro_x = gyro.gyroX;
  bmi160_2_gyro_y = gyro.gyroY;
  bmi160_2_gyro_z = gyro.gyroZ;

  // 讀取溫度數據
  bmi160_2_temp = bmi160_2.getTemp();
*/
}

// BMI160-2 資料顯示函數
void bmi160_2_DSO() {
  Serial.println("BMI160-2 Data:");

  // 顯示加速度數據
  Serial.print("Acceleration: X=");
  Serial.print(bmi160_2_accel_x); //(bmi160_2_accel_x, 2) 顯示小數點後兩位
  Serial.print(" g, Y=");
  Serial.print(bmi160_2_accel_y);
  Serial.print(" g, Z=");
  Serial.print(bmi160_2_accel_z);
  Serial.println(" g");

  // 顯示角速度數據
  Serial.print("Angular Velocity: X=");
  Serial.print(bmi160_2_gyro_x);
  Serial.print(" °/s, Y=");
  Serial.print(bmi160_2_gyro_y);
  Serial.print(" °/s, Z=");
  Serial.print(bmi160_2_gyro_z);
  Serial.println(" °/s");

  // 顯示角度數據（VARD）
  Serial.print("VARD: X=");
  Serial.print(bmi160_2_angle_x_ra);
  Serial.print(" °/s, Y=");
  Serial.print(bmi160_2_angle_y_ra);
  Serial.print(" °/s, Z=");
  Serial.print(bmi160_2_angle_z_ra);
  Serial.println(" °/s");

  // 顯示溫度
  Serial.print("Temperature: ");
  Serial.print(bmi160_2_temp);
  Serial.println(" °C");
/*
  Serial.println("BMI160-2 Data:");
  Serial.printf("Acceleration: X=%.2f g, Y=%.2f g, Z=%.2f g\n", bmi160_2_accel_x, bmi160_2_accel_y, bmi160_2_accel_z);
  Serial.printf("Angular Velocity: X=%.2f °/s, Y=%.2f °/s, Z=%.2f °/s\n", bmi160_2_gyro_x, bmi160_2_gyro_y, bmi160_2_gyro_z);
  Serial.printf("VARD: X=%.2f °/s, Y=%.2f °/s, Z=%.2f °/s\n", bmi160_2_angle_x_ra, bmi160_2_angle_y_ra, bmi160_2_angle_z_ra);
  Serial.printf("Temperature: %.2f °C\n", bmi160_2_temp);
*/
}

// BMI160-3 資料偵測函數
void bmi160_3_data() {
  // 讀取加速度和角速度數據
  bmi160_3.getMotion6(&bmi160_3_accel_x, &bmi160_3_accel_y, &bmi160_3_accel_z, &bmi160_3_gyro_x, &bmi160_3_gyro_y, &bmi160_3_gyro_z);

  // 將加速度計數據轉換為角度（以水平的 0 度為基準）
  bmi160_3_angle_x = atan2(bmi160_3_accel_y, bmi160_3_accel_z) * 180 / PI;
  bmi160_3_angle_y = atan2(bmi160_3_accel_x, bmi160_3_accel_z) * 180 / PI;
  bmi160_3_angle_z = atan2(bmi160_3_accel_x, bmi160_3_accel_y) * 180 / PI;

  // 將計算的角度數據四捨五入，並保存至對應變數
  bmi160_3_angle_x_ra = round(bmi160_3_angle_x);
  bmi160_3_angle_y_ra = round(bmi160_3_angle_y);
  bmi160_3_angle_z_ra = round(bmi160_3_angle_z);

/*
  AccelData accel;
  GyroData gyro;

  // 更新數據
  bmi160_3.update();

  // 讀取加速度數據
  bmi160_3.getAccel(&accel);
  bmi160_3_accel_x = accel.accelX;
  bmi160_3_accel_y = accel.accelY;
  bmi160_3_accel_z = accel.accelZ;

  // 讀取角速度數據
  bmi160_3.getGyro(&gyro);
  bmi160_3_gyro_x = gyro.gyroX;
  bmi160_3_gyro_y = gyro.gyroY;
  bmi160_3_gyro_z = gyro.gyroZ;

  // 讀取溫度數據
  bmi160_3_temp = bmi160_3.getTemp();
*/
}

// BMI160-3 資料顯示函數
void bmi160_3_DSO() {
  Serial.println("BMI160-3 Data:");

  // 顯示加速度數據
  Serial.print("Acceleration: X=");
  Serial.print(bmi160_3_accel_x); //(bmi160_3_accel_x, 2) 顯示小數點後兩位
  Serial.print(" g, Y=");
  Serial.print(bmi160_3_accel_y);
  Serial.print(" g, Z=");
  Serial.print(bmi160_3_accel_z);
  Serial.println(" g");

  // 顯示角速度數據
  Serial.print("Angular Velocity: X=");
  Serial.print(bmi160_3_gyro_x);
  Serial.print(" °/s, Y=");
  Serial.print(bmi160_3_gyro_y);
  Serial.print(" °/s, Z=");
  Serial.print(bmi160_3_gyro_z);
  Serial.println(" °/s");

  // 顯示角度數據（VARD）
  Serial.print("VARD: X=");
  Serial.print(bmi160_3_angle_x_ra);
  Serial.print(" °/s, Y=");
  Serial.print(bmi160_3_angle_y_ra);
  Serial.print(" °/s, Z=");
  Serial.print(bmi160_3_angle_z_ra);
  Serial.println(" °/s");

  // 顯示溫度
  Serial.print("Temperature: ");
  Serial.print(bmi160_3_temp);
  Serial.println(" °C");
/*
  Serial.println("BMI160-3 Data:");
  Serial.printf("Acceleration: X=%.2f g, Y=%.2f g, Z=%.2f g\n", bmi160_3_accel_x, bmi160_3_accel_y, bmi160_3_accel_z);
  Serial.printf("Angular Velocity: X=%.2f °/s, Y=%.2f °/s, Z=%.2f °/s\n", bmi160_3_gyro_x, bmi160_3_gyro_y, bmi160_3_gyro_z);
  Serial.printf("VARD: X=%.2f °/s, Y=%.2f °/s, Z=%.2f °/s\n", bmi160_3_angle_x_ra, bmi160_3_angle_y_ra, bmi160_3_angle_z_ra);
  Serial.printf("Temperature: %.2f °C\n", bmi160_3_temp);
*/
}

// BMI160-4 資料偵測函數
void bmi160_4_data() {
  // 讀取加速度和角速度數據
  bmi160_4.getMotion6(&bmi160_4_accel_x, &bmi160_4_accel_y, &bmi160_4_accel_z, &bmi160_4_gyro_x, &bmi160_4_gyro_y, &bmi160_4_gyro_z);

  // 將加速度計數據轉換為角度（以水平的 0 度為基準）
  bmi160_4_angle_x = atan2(bmi160_4_accel_y, bmi160_4_accel_z) * 180 / PI;
  bmi160_4_angle_y = atan2(bmi160_4_accel_x, bmi160_4_accel_z) * 180 / PI;
  bmi160_4_angle_z = atan2(bmi160_4_accel_x, bmi160_4_accel_y) * 180 / PI;

  // 將計算的角度數據四捨五入，並保存至對應變數
  bmi160_4_angle_x_ra = round(bmi160_4_angle_x);
  bmi160_4_angle_y_ra = round(bmi160_4_angle_y);
  bmi160_4_angle_z_ra = round(bmi160_4_angle_z);

/*
  AccelData accel;
  GyroData gyro;

  // 更新數據
  bmi160_4.update();

  // 讀取加速度數據
  bmi160_4.getAccel(&accel);
  bmi160_4_accel_x = accel.accelX;
  bmi160_4_accel_y = accel.accelY;
  bmi160_4_accel_z = accel.accelZ;

  // 讀取角速度數據
  bmi160_4.getGyro(&gyro);
  bmi160_4_gyro_x = gyro.gyroX;
  bmi160_4_gyro_y = gyro.gyroY;
  bmi160_4_gyro_z = gyro.gyroZ;

  // 讀取溫度數據
  bmi160_4_temp = bmi160_4.getTemp();
*/
}

// BMI160-4 資料顯示函數
void bmi160_4_DSO() {
  Serial.println("BMI160-4 Data:");

  // 顯示加速度數據
  Serial.print("Acceleration: X=");
  Serial.print(bmi160_4_accel_x); //(bmi160_4_accel_x, 2) 顯示小數點後兩位
  Serial.print(" g, Y=");
  Serial.print(bmi160_4_accel_y);
  Serial.print(" g, Z=");
  Serial.print(bmi160_4_accel_z);
  Serial.println(" g");

  // 顯示角速度數據
  Serial.print("Angular Velocity: X=");
  Serial.print(bmi160_4_gyro_x);
  Serial.print(" °/s, Y=");
  Serial.print(bmi160_4_gyro_y);
  Serial.print(" °/s, Z=");
  Serial.print(bmi160_4_gyro_z);
  Serial.println(" °/s");

  // 顯示角度數據（VARD）
  Serial.print("VARD: X=");
  Serial.print(bmi160_4_angle_x_ra);
  Serial.print(" °/s, Y=");
  Serial.print(bmi160_4_angle_y_ra);
  Serial.print(" °/s, Z=");
  Serial.print(bmi160_4_angle_z_ra);
  Serial.println(" °/s");

  // 顯示溫度
  Serial.print("Temperature: ");
  Serial.print(bmi160_4_temp);
  Serial.println(" °C");
/*
  Serial.println("BMI160-4 Data:");
  Serial.printf("Acceleration: X=%.2f g, Y=%.2f g, Z=%.2f g\n", bmi160_4_accel_x, bmi160_4_accel_y, bmi160_4_accel_z);
  Serial.printf("Angular Velocity: X=%.2f °/s, Y=%.2f °/s, Z=%.2f °/s\n", bmi160_4_gyro_x, bmi160_4_gyro_y, bmi160_4_gyro_z);
  Serial.printf("VARD: X=%.2f °/s, Y=%.2f °/s, Z=%.2f °/s\n", bmi160_4_angle_x_ra, bmi160_4_angle_y_ra, bmi160_4_angle_z_ra);
  Serial.printf("Temperature: %.2f °C\n", bmi160_4_temp);
*/
}

// BMI160-5 資料偵測函數
/*
void bmi160_5_data() {
  // 讀取加速度和角速度數據
  bmi160_5.getMotion6(&bmi160_5_accel_x, &bmi160_5_accel_y, &bmi160_5_accel_z, &bmi160_5_gyro_x, &bmi160_5_gyro_y, &bmi160_5_gyro_z);

  // 將加速度計數據轉換為角度（以水平的 0 度為基準）
  bmi160_5_angle_x = atan2(bmi160_5_accel_y, bmi160_5_accel_z) * 180 / PI;
  bmi160_5_angle_y = atan2(bmi160_5_accel_x, bmi160_5_accel_z) * 180 / PI;
  bmi160_5_angle_z = atan2(bmi160_5_accel_x, bmi160_5_accel_y) * 180 / PI;

  // 將計算的角度數據四捨五入，並保存至對應變數
  bmi160_5_angle_x_ra = round(bmi160_5_angle_x);
  bmi160_5_angle_y_ra = round(bmi160_5_angle_y);
  bmi160_5_angle_z_ra = round(bmi160_5_angle_z);

/*
  AccelData accel;
  GyroData gyro;

  // 更新數據
  bmi160_5.update();

  // 讀取加速度數據
  bmi160_5.getAccel(&accel);
  bmi160_5_accel_x = accel.accelX;
  bmi160_5_accel_y = accel.accelY;
  bmi160_5_accel_z = accel.accelZ;

  // 讀取角速度數據
  bmi160_5.getGyro(&gyro);
  bmi160_5_gyro_x = gyro.gyroX;
  bmi160_5_gyro_y = gyro.gyroY;
  bmi160_5_gyro_z = gyro.gyroZ;

  // 讀取溫度數據
  bmi160_5_temp = bmi160_5.getTemp();
*/
//}

// BMI160-5 資料顯示函數
/*
void bmi160_5_DSO() {
  Serial.println("BMI160-5 Data:");

  // 顯示加速度數據
  Serial.print("Acceleration: X=");
  Serial.print(bmi160_5_accel_x); //(bmi160_5_accel_x, 2) 顯示小數點後兩位
  Serial.print(" g, Y=");
  Serial.print(bmi160_5_accel_y);
  Serial.print(" g, Z=");
  Serial.print(bmi160_5_accel_z);
  Serial.println(" g");

  // 顯示角速度數據
  Serial.print("Angular Velocity: X=");
  Serial.print(bmi160_5_gyro_x);
  Serial.print(" °/s, Y=");
  Serial.print(bmi160_5_gyro_y);
  Serial.print(" °/s, Z=");
  Serial.print(bmi160_5_gyro_z);
  Serial.println(" °/s");

  // 顯示角度數據（VARD）
  Serial.print("VARD: X=");
  Serial.print(bmi160_5_angle_x_ra);
  Serial.print(" °/s, Y=");
  Serial.print(bmi160_5_angle_y_ra);
  Serial.print(" °/s, Z=");
  Serial.print(bmi160_5_angle_z_ra);
  Serial.println(" °/s");

  // 顯示溫度
  Serial.print("Temperature: ");
  Serial.print(bmi160_5_temp);
  Serial.println(" °C");
/*
  Serial.println("BMI160-5 Data:");
  Serial.printf("Acceleration: X=%.2f g, Y=%.2f g, Z=%.2f g\n", bmi160_5_accel_x, bmi160_5_accel_y, bmi160_5_accel_z);
  Serial.printf("Angular Velocity: X=%.2f °/s, Y=%.2f °/s, Z=%.2f °/s\n", bmi160_5_gyro_x, bmi160_5_gyro_y, bmi160_5_gyro_z);
  Serial.printf("VARD: X=%.2f °/s, Y=%.2f °/s, Z=%.2f °/s\n", bmi160_5_angle_x_ra, bmi160_5_angle_y_ra, bmi160_5_angle_z_ra);
  Serial.printf("Temperature: %.2f °C\n", bmi160_5_temp);
*/
//}

// 偵測所有感測器數據的函數
void DETC_Data() {
  if (stopDetection) return;
/*
  if (bmi160_1_available) {
  bmi160_1.getMotion6(&bmi160_1_accel_x, &bmi160_1_accel_y, &bmi160_1_accel_z, &bmi160_1_gyro_x, &bmi160_1_gyro_y, &bmi160_1_gyro_z);
  }
  if (bmi160_2_available) {
  bmi160_2.getMotion6(&bmi160_2_accel_x, &bmi160_2_accel_y, &bmi160_2_accel_z, &bmi160_2_gyro_x, &bmi160_2_gyro_y, &bmi160_2_gyro_z);
  }
  if (bmi160_3_available) {
  bmi160_3.getMotion6(&bmi160_3_accel_x, &bmi160_3_accel_y, &bmi160_3_accel_z, &bmi160_3_gyro_x, &bmi160_3_gyro_y, &bmi160_3_gyro_z);
  }
  if (bmi160_4_available) {
  bmi160_4.getMotion6(&bmi160_4_accel_x, &bmi160_4_accel_y, &bmi160_4_accel_z, &bmi160_4_gyro_x, &bmi160_4_gyro_y, &bmi160_4_gyro_z);
  }
  if (bmi160_5_available) {
  bmi160_5.getMotion6(&bmi160_5_accel_x, &bmi160_5_accel_y, &bmi160_5_accel_z, &bmi160_5_gyro_x, &bmi160_5_gyro_y, &bmi160_5_gyro_z);
  }
*/
  if (bmi160_1_available) {
    bmi160_1_data();
  }
  if (bmi160_2_available) {
    bmi160_2_data();
  }
  if (bmi160_3_available) {
    bmi160_3_data();
  }
  if (bmi160_4_available) {
    bmi160_4_data();
  }
  /*
  if (bmi160_5_available) {
    bmi160_5_data();
  }
  */
}

/*
// 顯示所有感測器數據的函數
void DETC_DataShowOut() {
  if (stopDetection) return;

  if (bmi160_1_available) {
    bmi160_1_DSO();
    delay(1000);
  }
  if (bmi160_2_available) {
    bmi160_2_DSO();
    delay(1000);
  }
  if (bmi160_3_available) {
    bmi160_3_DSO();
    delay(1000);
  }
  if (bmi160_4_available) {
    bmi160_4_DSO();
    delay(1000);
  }
  if (bmi160_5_available) {
    bmi160_5_DSO();
    delay(1000);
  }
}
*/

// 顯示所有感測器數據的函數
void DETC_DataShowOut() {
  bmi160_1_DSO();
  bmi160_2_DSO();
  bmi160_3_DSO();
  bmi160_4_DSO();
  //bmi160_5_DSO();
/*
  bool bmi160_available[] = {bmi160_1_available, bmi160_2_available, bmi160_3_available, bmi160_4_available, bmi160_5_available};

  // 定義一個函數指標陣列來儲存各個感測器的資料顯示函數
  void (*bmi160_DSO_functions[])() = {bmi160_1_DSO, bmi160_2_DSO, bmi160_3_DSO, bmi160_4_DSO, bmi160_5_DSO};

  for (int i = 0; i < 5; i++) {
      if (bmi160_available[i]) {
         bmi160_DSO_functions[i]();  // 呼叫對應的 DSO 函數
         delay(20);
      }
  }
*/
}

//debug-display 
void displayStatus() {
  display.clearDisplay();               // 清除顯示
  display.setTextSize(1);               // 設置字體大小
  display.setTextColor(SSD1306_WHITE);  // 設置字體顏色
  display.setCursor(0, 0);              // 設置游標位置

  // 顯示感測器狀態
  display.print("BMI160-1: ");
  display.println(bmi160_1_available ? "OK" : "NOT FOUND");

  display.print("BMI160-2: ");
  display.println(bmi160_2_available ? "OK" : "NOT FOUND");

  display.print("BMI160-3: ");
  display.println(bmi160_3_available ? "OK" : "NOT FOUND");

  display.print("BMI160-4: ");
  display.println(bmi160_4_available ? "OK" : "NOT FOUND");
/*
  display.print("BMI160-5: ");
  display.println(bmi160_5_available ? "OK" : "NOT FOUND");
*/
  // 顯示 WiFi 連接狀態
  display.print("WiFi: ");
  display.println(isWifiConnected ? "Connected" : "Disconnected");

  // 顯示數據上傳狀態
  display.print("Data Upload: ");
  display.println(isDataUploaded ? "Success" : "Failed");

  display.display();  // 更新顯示

  // 加入延遲確保顯示屏有足夠的時間更新
  delay(2000);  // 200 毫秒的延遲可以視情況調整
}

void display_showup() {
/*
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
*/
  display.clearDisplay();
  display.setCursor(0, 0);
  display.print("X:");
  display.print(bmi160_1_angle_x_ra);
  display.print(" Y:");
  display.print(bmi160_1_angle_y_ra);
  display.print(" Z:");
  display.print(bmi160_1_angle_z_ra);

  display.setCursor(0, 10);
  display.print("X:");
  display.print(bmi160_2_angle_x_ra);
  display.print(" Y:");
  display.print(bmi160_2_angle_y_ra);
  display.print(" Z:");
  display.print(bmi160_2_angle_z_ra);

  display.setCursor(0, 20);
  display.print("X:");
  display.print(bmi160_3_angle_x_ra);
  display.print(" Y:");
  display.print(bmi160_3_angle_y_ra);
  display.print(" Z:");
  display.print(bmi160_3_angle_z_ra);

  display.setCursor(0, 30);
  display.print("X:");
  display.print(bmi160_4_angle_x_ra);
  display.print(" Y:");
  display.print(bmi160_4_angle_y_ra);
  display.print(" Z:");
  display.print(bmi160_4_angle_z_ra);
/*
  display.setCursor(0, 40);
  display.print("X:");
  display.print(bmi160_5_angle_x_ra);
  display.print(" Y:");
  display.print(bmi160_5_angle_y_ra);
  display.print(" Z:");
  display.print(bmi160_5_angle_z_ra);
*/
  display.display();
  // 加入延遲確保顯示屏有足夠的時間更新
  delay(50);  // 200 毫秒的延遲可以視情況調整
}

// 角度偵測-圓肩
void DECT_angle_inside_buzz_V23() {
  // 計算角度差值
  int angle_difference = abs(bmi160_3_angle_x_ra - bmi160_4_angle_x_ra);

  // 檢查角度差是否超過門檻值
  if (angle_difference > 10) {
    if (!condition_met_inside) {
      // 如果條件剛成立，開始計時
      start_time_inside = millis();
      condition_met_inside = true;
    } else if (millis() - start_time_inside >= SUSTAIN_TIME_inside) {
      // 如果條件持續達到設定時間
      digitalWrite(VIBRATION_2, HIGH);
      digitalWrite(VIBRATION_3, HIGH);
      
      // 開始計算維持時間
      maintain_time_inside = millis() - start_time_inside;
    }
  } else {
    // 如果條件不成立，重置計時和旗標
    condition_met_inside = false;
    start_time_inside = 0;
    digitalWrite(VIBRATION_2, LOW);
    digitalWrite(VIBRATION_3, LOW);

    // 儲存維持時間
    if (maintain_time_inside > 0) {
      Serial.print("Angle inside condition maintained for: ");
      Serial.print(maintain_time_inside);
      Serial.println(" ms");
      Show_inside_conti_time_COUNT2();
      maintain_time_inside_COUNT2 = 0; // 重置維持時間
      maintain_time_inside = 0; // 重置維持時間
    }
  }

  vTaskDelay(10 / portTICK_PERIOD_MS); // 加入小延遲以避免過度佔用 CPU 資源
}

// 角度偵測-腰部_前傾後腰空
void DECT_angle_down_buzz_V45() {
  // 判斷角度是否落在範圍內
  if ((bmi160_2_angle_y_ra >= 180 || bmi160_2_angle_y_ra <= -80) && 
      (bmi160_2_angle_y_ra >= -180 || bmi160_2_angle_y_ra <= -100)) {
    if (!condition_met_down) {
      // 如果條件剛成立，開始計時
      start_time_down = millis();
      condition_met_down = true;
    } else if (millis() - start_time_down >= SUSTAIN_TIME_down) {
      // 如果條件持續達到設定時間
      digitalWrite(VIBRATION_4, HIGH);
      digitalWrite(VIBRATION_5, HIGH);

      // 開始計算維持時間
      maintain_time_down = millis() - start_time_down;
    }
  } else {
    // 如果條件不成立，重置計時和旗標
    condition_met_down = false;
    start_time_down = 0;
    digitalWrite(VIBRATION_4, LOW);
    digitalWrite(VIBRATION_5, LOW);

    // 儲存維持時間
    if (maintain_time_down > 0) {
      Serial.print("Angle down condition maintained for: ");
      Serial.print(maintain_time_down);
      Serial.println(" ms");
      Show_down_conti_time_COUNT2();
      maintain_time_down_COUNT2 = 0; // 重置維持時間
      maintain_time_down = 0; // 重置維持時間
    }
  }
  
  vTaskDelay(10 / portTICK_PERIOD_MS); // 加入小延遲以避免過度佔用 CPU 資源
}

// 角度偵測-腰部_左右傾斜
void DECT_angle_side_LR_buzz_V45() {
  // 檢查是否在範圍 180 ~ -80，觸發 VIBRATION_4
  if (bmi160_1_angle_z_ra >= 180 || bmi160_1_angle_z_ra <= -80) {
    if (!condition_met_side_L) {
      // 條件剛成立，開始計時
      start_time_side_L = millis();
      condition_met_side_L = true;
    } else if (millis() - start_time_side_L >= SUSTAIN_TIME_side_LR) {
      // 條件持續達到設定時間
      digitalWrite(VIBRATION_4, HIGH);

      // 開始計算維持時間
      maintain_time_side_L = millis() - start_time_side_L;
      maintain_time_side_LR = millis() - start_time_side_L;
    }
  } else {
    // 條件不成立，重置計時與旗標
    condition_met_side_L = false;
    start_time_side_L = 0;
    digitalWrite(VIBRATION_4, LOW);

    // 儲存維持時間
    if (maintain_time_side_L > 0) {
      Serial.print("Angle side left condition maintained for: ");
      Serial.print(maintain_time_side_L);
      Serial.println(" ms");
      Show_side_L_conti_time_COUNT2();
      maintain_time_side_L_COUNT2 = 0; // 重置維持時間
      maintain_time_side_L = 0; // 重置維持時間
    }

    if (maintain_time_side_LR > 0) {
      Serial.print("Angle side right condition maintained for: ");
      Serial.print(maintain_time_side_LR);
      Serial.println(" ms");
      Show_side_LR_conti_time_COUNT2();
      maintain_time_side_LR_COUNT2 = 0; // 重置維持時間
      maintain_time_side_LR = 0; // 重置維持時間
    }
  }

  // 檢查是否在範圍 -100 ~ -180，觸發 VIBRATION_5
  if (bmi160_1_angle_z_ra <= -100 && bmi160_1_angle_z_ra >= -180) {
    if (!condition_met_side_R) {
      // 條件剛成立，開始計時
      start_time_side_R = millis();
      condition_met_side_R = true;
    } else if (millis() - start_time_side_R >= SUSTAIN_TIME_side_LR) {
      // 條件持續達到設定時間
      digitalWrite(VIBRATION_5, HIGH);

      // 開始計算維持時間
      maintain_time_side_R = millis() - start_time_side_R;
      maintain_time_side_LR = millis() - start_time_side_R;
    }
  } else {
    // 條件不成立，重置計時與旗標
    condition_met_side_R = false;
    start_time_side_R = 0;
    digitalWrite(VIBRATION_5, LOW);

    if (maintain_time_side_R > 0) {
      Serial.print("Angle side right condition maintained for: ");
      Serial.print(maintain_time_side_R);
      Serial.println(" ms");
      Show_side_R_conti_time_COUNT2();
      maintain_time_side_R_COUNT2 = 0; // 重置維持時間
      maintain_time_side_R = 0; // 重置維持時間
    }

    if (maintain_time_side_LR > 0) {
      Serial.print("Angle side right condition maintained for: ");
      Serial.print(maintain_time_side_LR);
      Serial.println(" ms");
      Show_side_LR_conti_time_COUNT2();
      maintain_time_side_LR_COUNT2 = 0; // 重置維持時間
      maintain_time_side_LR = 0; // 重置維持時間
    }
  }
  
  vTaskDelay(10 / portTICK_PERIOD_MS); // 加入小延遲以避免過度佔用 CPU 資源
}

// 角度偵測-董事長座
void DECT_angle_up_buzz_V145() {
  // 檢查是否在範圍 -100 ~ -180
  if (bmi160_2_angle_y_ra <= -100 && bmi160_2_angle_y_ra >= -180) {
    if (!condition_met_up) {
      // 條件剛成立，開始計時
      start_time_up = millis();
      condition_met_up = true;
    } else if (millis() - start_time_up >= SUSTAIN_TIME_up) {
      // 條件持續達到設定時間
      digitalWrite(VIBRATION_1, HIGH);
      digitalWrite(VIBRATION_4, HIGH);
      digitalWrite(VIBRATION_5, HIGH);
      
      // 開始計算維持時間
      maintain_time_up = millis() - start_time_up;
    }
  } else {
    // 條件不成立，重置計時與旗標
    condition_met_up = false;
    start_time_up = 0;
    digitalWrite(VIBRATION_1, LOW); // 關閉震動
    digitalWrite(VIBRATION_4, LOW); // 關閉震動
    digitalWrite(VIBRATION_5, LOW); // 關閉震動

    // 儲存維持時間
    if (maintain_time_up > 0) {
      Serial.print("Angle up condition maintained for: ");
      Serial.print(maintain_time_up);
      Serial.println(" ms");
      Show_up_conti_time_COUNT2();
      maintain_time_up_COUNT2 = 0; // 重置維持時間
      maintain_time_up = 0; // 重置維持時間
    }
  }
  
  vTaskDelay(10 / portTICK_PERIOD_MS); // 加入小延遲以避免過度佔用 CPU 資源
}

void upload_to_google_sheets() {

  updateConvertedTimes();

  const size_t capacity = JSON_OBJECT_SIZE(8);
  DynamicJsonDocument jsonDoc(capacity);

  jsonDoc["maintain_time_inside_COUNT_cov"] = maintain_time_inside_COUNT_cov;
  jsonDoc["maintain_time_down_COUNT_cov"] = maintain_time_down_COUNT_cov;
  jsonDoc["maintain_time_side_LR_COUNT_cov"] = maintain_time_side_LR_COUNT_cov;
  jsonDoc["maintain_time_side_L_COUNT_cov"] = maintain_time_side_L_COUNT_cov;
  jsonDoc["maintain_time_side_R_COUNT_cov"] = maintain_time_side_R_COUNT_cov;
  jsonDoc["maintain_time_up_COUNT_cov"] = maintain_time_up_COUNT_cov;
  jsonDoc["timestamp_cov"] = timestamp_cov;
  jsonDoc["timestamp"] = millis();

  String requestBody;
  serializeJson(jsonDoc, requestBody);

  HTTPClient http;
  http.begin(google_apps_script_URL);
  http.addHeader("Content-Type", "application/json");
  int httpResponseCode = http.POST(requestBody);

  Show_all_conti_time_COUNT();
  Reset_all_maintain_time();
  Reset_all_maintain_time_COUNT();

  if (httpResponseCode > 0) {
    String response = http.getString();
    Serial.println("HTTP Response code: " + String(httpResponseCode));
    Serial.println("Response: " + response);
  } else {
    Serial.print("Error on sending POST: ");
    Serial.println(httpResponseCode);
  }

  http.end();
}

void Reset_all_maintain_time() {
  maintain_time_inside = 0; // 重置維持時間
  maintain_time_down = 0; // 重置維持時間
  maintain_time_side_LR = 0; // 重置維持時間
  maintain_time_side_L = 0; // 重置維持時間
  maintain_time_side_R = 0; // 重置維持時間
  maintain_time_up = 0; // 重置維持時間
}

void Reset_all_maintain_time_COUNT() {
  maintain_time_inside_COUNT = 0; // 重置維持時間
  maintain_time_down_COUNT = 0; // 重置維持時間
  maintain_time_side_LR_COUNT = 0; // 重置維持時間
  maintain_time_side_L_COUNT = 0; // 重置維持時間
  maintain_time_side_R_COUNT = 0; // 重置維持時間
  maintain_time_up_COUNT = 0; // 重置維持時間
}

void Reset_all_maintain_time_COUNT2() {
  maintain_time_inside_COUNT2 = 0; // 重置維持時間
  maintain_time_down_COUNT2 = 0; // 重置維持時間
  maintain_time_side_LR_COUNT2 = 0; // 重置維持時間
  maintain_time_side_L_COUNT2 = 0; // 重置維持時間
  maintain_time_side_R_COUNT2 = 0; // 重置維持時間
  maintain_time_up_COUNT2 = 0; // 重置維持時間
}

void updateConvertedTimes() {
  maintain_time_inside_cov = convertMillisToTimeString(maintain_time_inside);
  maintain_time_down_cov = convertMillisToTimeString(maintain_time_down);
  maintain_time_side_LR_cov = convertMillisToTimeString(maintain_time_side_LR);
  maintain_time_side_L_cov = convertMillisToTimeString(maintain_time_side_L);
  maintain_time_side_R_cov = convertMillisToTimeString(maintain_time_side_R);
  maintain_time_up_cov = convertMillisToTimeString(maintain_time_up);
  timestamp_cov = convertMillisToTimeString(maintain_time_up);
}

// 更新維持時間的字串轉換（五分鐘累積）
void updateConvertedTimes_COUNT() {
  maintain_time_inside_COUNT_cov = convertMillisToTimeString(maintain_time_inside_COUNT);
  maintain_time_down_COUNT_cov = convertMillisToTimeString(maintain_time_down_COUNT);
  maintain_time_side_LR_COUNT_cov = convertMillisToTimeString(maintain_time_side_LR_COUNT);
  maintain_time_side_L_COUNT_cov = convertMillisToTimeString(maintain_time_side_L_COUNT);
  maintain_time_side_R_COUNT_cov = convertMillisToTimeString(maintain_time_side_R_COUNT);
  maintain_time_up_COUNT_cov = convertMillisToTimeString(maintain_time_up_COUNT);
  timestamp_cov = convertMillisToTimeString(maintain_time_up_COUNT);
}

// 更新維持時間的字串轉換（單事件累積，不被重置）
void updateConvertedTimes_COUNT2() {
  maintain_time_inside_COUNT2_cov = convertMillisToTimeString(maintain_time_inside_COUNT2);
  maintain_time_down_COUNT2_cov = convertMillisToTimeString(maintain_time_down_COUNT2);
  maintain_time_side_LR_COUNT2_cov = convertMillisToTimeString(maintain_time_side_LR_COUNT2);
  maintain_time_side_L_COUNT2_cov = convertMillisToTimeString(maintain_time_side_L_COUNT2);
  maintain_time_side_R_COUNT2_cov = convertMillisToTimeString(maintain_time_side_R_COUNT2);
  maintain_time_up_COUNT2_cov = convertMillisToTimeString(maintain_time_up_COUNT2);
  timestamp_cov = convertMillisToTimeString(maintain_time_up_COUNT2);
}

// 維持時間顯示
void Show_all_conti_time_COUNT() {
  // 將轉換後的時間字串輸出到序列埠（或其他用途）
  Serial.println("Converted maintain_time_down: " + maintain_time_down_COUNT_cov);
  Serial.println("Converted maintain_time_inside: " + maintain_time_inside_COUNT_cov);
  Serial.println("Converted maintain_time_side_LR: " + maintain_time_side_LR_COUNT_cov);
  Serial.println("Converted maintain_time_side_L: " + maintain_time_side_L_COUNT_cov);
  Serial.println("Converted maintain_time_side_R: " + maintain_time_side_R_COUNT_cov);
  Serial.println("Converted maintain_time_up: " + maintain_time_up_COUNT_cov);
  Serial.println("Converted timestamp: " + timestamp_cov);
} 

// 維持時間顯示(IS)
void Show_inside_conti_time_COUNT2() {
  // 將轉換後的時間字串輸出到序列埠（或其他用途）
  Serial.println("Converted maintain_time_inside: " + maintain_time_inside_COUNT2_cov);
  Serial.println("Converted timestamp: " + timestamp_cov);
} 

// 維持時間顯示(DN)
void Show_down_conti_time_COUNT2() {
  // 將轉換後的時間字串輸出到序列埠（或其他用途）
  Serial.println("Converted maintain_time_down: " + maintain_time_down_COUNT2_cov);
  Serial.println("Converted timestamp: " + timestamp_cov);
} 

// 維持時間顯示(SL)
void Show_side_L_conti_time_COUNT2() {
  // 將轉換後的時間字串輸出到序列埠（或其他用途）
  Serial.println("Converted maintain_time_side_LR: " + maintain_time_side_LR_COUNT2_cov);
  Serial.println("Converted maintain_time_side_L: " + maintain_time_side_L_COUNT2_cov);
  Serial.println("Converted timestamp: " + timestamp_cov);
} 

// 維持時間顯示(SR)
void Show_side_R_conti_time_COUNT2() {
  // 將轉換後的時間字串輸出到序列埠（或其他用途）
  Serial.println("Converted maintain_time_side_LR: " + maintain_time_side_LR_COUNT2_cov);
  Serial.println("Converted maintain_time_side_R: " + maintain_time_side_R_COUNT2_cov);
  Serial.println("Converted timestamp: " + timestamp_cov);
} 

// 維持時間顯示()
void Show_up_conti_time_COUNT2() {
  // 將轉換後的時間字串輸出到序列埠（或其他用途）
  Serial.println("Converted maintain_time_up: " + maintain_time_up_COUNT2_cov);
  Serial.println("Converted timestamp: " + timestamp_cov);
} 

// 同步累積維持時間（單事件累積、五分鐘累積、單事件不被重置累積）
void updateMaintainTimeCounts() {
  // 累加每個狀態的維持時間到對應的累積數中

  // 狀態 - inside
  maintain_time_inside_COUNT += maintain_time_inside;
  maintain_time_inside_COUNT2 += maintain_time_inside;

  // 狀態 - down
  maintain_time_down_COUNT += maintain_time_down;
  maintain_time_down_COUNT2 += maintain_time_down;

  // 狀態 - side_LR
  maintain_time_side_LR_COUNT += maintain_time_side_LR;
  maintain_time_side_LR_COUNT2 += maintain_time_side_LR;

  // 狀態 - side_L
  maintain_time_side_L_COUNT += maintain_time_side_L;
  maintain_time_side_L_COUNT2 += maintain_time_side_L;

  // 狀態 - side_R
  maintain_time_side_R_COUNT += maintain_time_side_R;
  maintain_time_side_R_COUNT2 += maintain_time_side_R;

  // 狀態 - up
  maintain_time_up_COUNT += maintain_time_up;
  maintain_time_up_COUNT2 += maintain_time_up;
}

//debug-wifi
void checkWifiStatus() {
  if (WiFi.status() == WL_CONNECTED) {
    if (!isWifiConnected) {
      Serial.println("WiFi connected");
      isWifiConnected = true;
    }
  } else {
    if (isWifiConnected) {
      Serial.println("WiFi disconnected");
      isWifiConnected = false;
    }
  }
}