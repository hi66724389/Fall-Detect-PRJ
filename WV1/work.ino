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

// 定義 I2C 引腳-[&I2CBus]
#define I2C_SDA 23 // 更改為你想使用的 SDA 引腳
#define I2C_SCL 22 // 更改為你想使用的 SCL 引腳

// 定義 SPI 引腳-[SPI]
#define SPI_MISO 18 // SPI 主機輸入從機輸出
#define SPI_MOSI 19 // SPI 主機輸出從機輸入
#define SPI_SCK  5  // SPI 時鐘線

// 定義片選引腳
#define BMI160_CS 32 // BMI160 晶片選擇引腳

// SPI 設置：時鐘頻率 10MHz，數據高位在前，SPI 模式 3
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

///////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////
// 初始化設置函數，包括 SPI、I2C 和 BMI160 感測器的設置
void setup() {
  Serial.begin(115200); // 初始化 Serial 通訊
  while (!Serial);      // 等待串口打開

  // 初始化 SPI 總線
  SPI.begin(SPI_SCK, SPI_MISO, SPI_MOSI);
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));  // 設定 SPI 速度為 10 MHz

  // 初始化 I2C 總線
  Wire.begin(I2C_SDA, I2C_SCL);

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
}

// ===== 主循環 =====
void loop() {
  if (bmi160_available) {
    readBMI160Data();
    calculateAngles();
    displayData();
    delay(500);
  } else {
    Serial.println("BMI160 sensor not available!");
    delay(2000);
  }
}

// ===== 讀取 BMI160 數據 =====
void readBMI160Data() {
  // 讀取加速度和角速度數據（6軸）
  bmi160.getMotion6(&accel_x, &accel_y, &accel_z, 
                    &gyro_x, &gyro_y, &gyro_z);
  temp = 0; // BMI160Gen 庫未直接支持溫度讀取
}

// ===== 計算傾角 =====
void calculateAngles() {
  // 使用加速度數據計算傾角
  angle_x = atan2(accel_y, accel_z) * 180 / PI;
  angle_y = atan2(accel_x, accel_z) * 180 / PI;
  angle_z = atan2(accel_x, accel_y) * 180 / PI;

  // 四捨五入到整數
  angle_x_ra = round(angle_x);
  angle_y_ra = round(angle_y);
  angle_z_ra = round(angle_z);
}

// ===== 顯示數據到 Serial =====
void displayData() {
  Serial.println("─────────────────────────────────────────────────────");
  
  // 加速度數據
  Serial.print("Acceleration: X=");
  Serial.print(accel_x);
  Serial.print(" Y=");
  Serial.print(accel_y);
  Serial.print(" Z=");
  Serial.println(accel_z);

  // 角速度數據
  Serial.print("Angular Vel:  X=");
  Serial.print(gyro_x);
  Serial.print(" Y=");
  Serial.print(gyro_y);
  Serial.print(" Z=");
  Serial.println(gyro_z);

  // 傾角數據
  Serial.print("Angle:        X=");
  Serial.print(angle_x_ra);
  Serial.print("° Y=");
  Serial.print(angle_y_ra);
  Serial.print("° Z=");
  Serial.print(angle_z_ra);
  Serial.println("°");
  
  Serial.println("─────────────────────────────────────────────────────");
}
