#include <SPI.h>
#include <Wire.h>
#include <math.h>
#include <BMI160Gen.h>

// 定義 SPI 引腳（依照 code-v4）
#define SPI_MISO 18
#define SPI_MOSI 19
#define SPI_SCK 5

// 定義 BMI160 片選引腳（依照 code-v4）
#define BMI160_CS_1 32

// 串口波特率
#define BAUD_RATE 115200
#define AVG_WINDOW 10

// 參考 code-v4 的 SPI 設定寫法
SPISettings bmi160SpiSettings(1000000, MSBFIRST, SPI_MODE3);

// 測量範圍設定（需與 BMI160.set*Range 一致）
#define ACC_RANGE_G 2.0f
#define GYRO_RANGE_DPS 250.0f

bool bmi160_1_available = false;
BMI160GenClass bmi160_1;

int activeSck = SPI_SCK;
int activeMiso = SPI_MISO;
int activeMosi = SPI_MOSI;
int activeCs = BMI160_CS_1;
uint8_t activeSpiMode = SPI_MODE3;

uint8_t readBMI160RegRaw(uint8_t reg) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, activeSpiMode));
  digitalWrite(activeCs, LOW);
  SPI.transfer(reg | 0x80);
  SPI.transfer(0x00); // dummy byte
  uint8_t value = SPI.transfer(0x00);
  digitalWrite(activeCs, HIGH);
  SPI.endTransaction();
  return value;
}

bool probeBMI160(int sck, int miso, int mosi, int cs, uint8_t mode, uint8_t &chipId) {
  activeSck = sck;
  activeMiso = miso;
  activeMosi = mosi;
  activeCs = cs;
  activeSpiMode = mode;

  pinMode(activeCs, OUTPUT);
  digitalWrite(activeCs, HIGH);

  SPI.begin(activeSck, activeMiso, activeMosi);
  SPI.setFrequency(1000000);
  SPI.setBitOrder(MSBFIRST);
  SPI.setDataMode(activeSpiMode);
  delay(10);

  chipId = readBMI160RegRaw(0x00);
  return chipId == 0xD1;
}

// 數據結構
struct {
  int16_t accel_x, accel_y, accel_z;
  int16_t gyro_x, gyro_y, gyro_z;
  
  // 平均值缓冲區（保留最近 AVG_WINDOW 筆數據）
  float accel_x_buffer[AVG_WINDOW], accel_y_buffer[AVG_WINDOW], accel_z_buffer[AVG_WINDOW];
  float gyro_x_buffer[AVG_WINDOW], gyro_y_buffer[AVG_WINDOW], gyro_z_buffer[AVG_WINDOW];
  int buffer_index = 0;
  
  // 平均值
  float accel_x_avg, accel_y_avg, accel_z_avg;
  float gyro_x_avg, gyro_y_avg, gyro_z_avg;
  
  // 角度（從加速度計計算）
  float roll_angle, pitch_angle;
} sensor_data;

// BMI160 初始化
void bmi160_init() {
  Serial.println("=====================================");
  Serial.println("初始化 EmotiBit BMI160 函式庫...");
  Serial.println("=====================================");

  uint8_t chipId = 0x00;
  bool found = false;

  const int sckCandidates[] = {5, 18};
  const int csCandidates[] = {32, 21, 5};
  const int ioPairs[][2] = {
    {18, 19},
    {19, 18},
    {19, 23},
    {23, 19},
    {4, 2},
    {2, 4}
  };
  const uint8_t modeCandidates[] = {SPI_MODE3, SPI_MODE0};

  for (int si = 0; si < 2 && !found; si++) {
    for (int ci = 0; ci < 3 && !found; ci++) {
      for (int pi = 0; pi < 6 && !found; pi++) {
        for (int mi = 0; mi < 2 && !found; mi++) {
          int sck = sckCandidates[si];
          int cs = csCandidates[ci];
          int miso = ioPairs[pi][0];
          int mosi = ioPairs[pi][1];
          uint8_t mode = modeCandidates[mi];

          found = probeBMI160(sck, miso, mosi, cs, mode, chipId);
          Serial.print("Probe SCK=");
          Serial.print(sck);
          Serial.print(" MISO=");
          Serial.print(miso);
          Serial.print(" MOSI=");
          Serial.print(mosi);
          Serial.print(" CS=");
          Serial.print(cs);
          Serial.print(" MODE=");
          Serial.print(mode == SPI_MODE3 ? "3" : "0");
          Serial.print(" -> 0x");
          Serial.println(chipId, HEX);
        }
      }
    }
  }

  if (!found) {
    Serial.println("錯誤：所有探測組合都不是 0xD1，請檢查接線與供電");
    Serial.println("建議先確認：3V3/GND、CS、以及 SCL/SDA/SAO 對應");
    bmi160_1_available = false;
    return;
  }

  Serial.print("已找到 BMI160，使用 SPI 設定：SCK=");
  Serial.print(activeSck);
  Serial.print(" MISO=");
  Serial.print(activeMiso);
  Serial.print(" MOSI=");
  Serial.print(activeMosi);
  Serial.print(" CS=");
  Serial.print(activeCs);
  Serial.print(" MODE=");
  Serial.println(activeSpiMode == SPI_MODE3 ? "3" : "0");

  if (bmi160_1.begin(BMI160GenClass::SPI_MODE, Wire, activeCs, -1)) {
    Serial.println("BMI160-1 initialized successfully");
    bmi160_1_available = true;
  } else {
    Serial.println("BMI160-1 not found");
    bmi160_1_available = false;
    return;
  }

  bmi160_1.setAccelerometerRange((int)ACC_RANGE_G); // ±2g
  bmi160_1.setGyroRange((int)GYRO_RANGE_DPS);       // ±250 dps
  bmi160_1.setAccelerometerRate(100.0f);
  bmi160_1.setGyroRate(100);

  int chip_id = bmi160_1.getDeviceID();
  Serial.print("芯片 ID: 0x");
  Serial.println(chip_id, HEX);
  
  Serial.println("BMI160 初始化完成！");
  Serial.println("");
}

// 讀取加速度計和陀螺儀數據
void read_sensor_data() {
  int ax, ay, az, gx, gy, gz;
  bmi160_1.readMotionSensor(ax, ay, az, gx, gy, gz);

  sensor_data.accel_x = (int16_t)ax;
  sensor_data.accel_y = (int16_t)ay;
  sensor_data.accel_z = (int16_t)az;
  sensor_data.gyro_x = (int16_t)gx;
  sensor_data.gyro_y = (int16_t)gy;
  sensor_data.gyro_z = (int16_t)gz;
}

// 更新平均值緩衝區
void update_average() {
  // 由原始值換算物理量
  float accel_scale = (ACC_RANGE_G * 9.81f) / 32768.0f;    // m/s^2 per LSB
  float gyro_scale = (GYRO_RANGE_DPS) / 32768.0f;          // deg/s per LSB
  
  // 存儲到緩衝區
  sensor_data.accel_x_buffer[sensor_data.buffer_index] = sensor_data.accel_x * accel_scale;
  sensor_data.accel_y_buffer[sensor_data.buffer_index] = sensor_data.accel_y * accel_scale;
  sensor_data.accel_z_buffer[sensor_data.buffer_index] = sensor_data.accel_z * accel_scale;
  
  sensor_data.gyro_x_buffer[sensor_data.buffer_index] = sensor_data.gyro_x * gyro_scale;
  sensor_data.gyro_y_buffer[sensor_data.buffer_index] = sensor_data.gyro_y * gyro_scale;
  sensor_data.gyro_z_buffer[sensor_data.buffer_index] = sensor_data.gyro_z * gyro_scale;
  
  // 移動緩衝區索引
  sensor_data.buffer_index = (sensor_data.buffer_index + 1) % AVG_WINDOW;
  
  // 計算平均值
  sensor_data.accel_x_avg = 0, sensor_data.accel_y_avg = 0, sensor_data.accel_z_avg = 0;
  sensor_data.gyro_x_avg = 0, sensor_data.gyro_y_avg = 0, sensor_data.gyro_z_avg = 0;
  
  for (int i = 0; i < AVG_WINDOW; i++) {
    sensor_data.accel_x_avg += sensor_data.accel_x_buffer[i];
    sensor_data.accel_y_avg += sensor_data.accel_y_buffer[i];
    sensor_data.accel_z_avg += sensor_data.accel_z_buffer[i];
    
    sensor_data.gyro_x_avg += sensor_data.gyro_x_buffer[i];
    sensor_data.gyro_y_avg += sensor_data.gyro_y_buffer[i];
    sensor_data.gyro_z_avg += sensor_data.gyro_z_buffer[i];
  }
  
  sensor_data.accel_x_avg /= AVG_WINDOW;
  sensor_data.accel_y_avg /= AVG_WINDOW;
  sensor_data.accel_z_avg /= AVG_WINDOW;
  
  sensor_data.gyro_x_avg /= AVG_WINDOW;
  sensor_data.gyro_y_avg /= AVG_WINDOW;
  sensor_data.gyro_z_avg /= AVG_WINDOW;
}

// 計算絕對角度（從加速度計）
void calculate_angles() {
  // Roll（繞 X 軸）: atan2(accel_y, accel_z)
  // Pitch（繞 Y 軸）: atan2(-accel_x, sqrt(accel_y² + accel_z²))
  
  sensor_data.roll_angle = atan2(sensor_data.accel_y_avg, sensor_data.accel_z_avg) * 180.0 / M_PI;
  
  float pitch_denominator = sqrt(sensor_data.accel_y_avg * sensor_data.accel_y_avg + 
                                 sensor_data.accel_z_avg * sensor_data.accel_z_avg);
  sensor_data.pitch_angle = atan2(-sensor_data.accel_x_avg, pitch_denominator) * 180.0 / M_PI;
}

// 打印數據
void print_data() {
  Serial.println("╔════════════════════════════════════════════╗");
  Serial.println("║          原始傳感器數據（Raw Values）       ║");
  Serial.println("╚════════════════════════════════════════════╝");
  
  Serial.print("加速度計  - X: ");
  Serial.print(sensor_data.accel_x);
  Serial.print(" Y: ");
  Serial.print(sensor_data.accel_y);
  Serial.print(" Z: ");
  Serial.println(sensor_data.accel_z);
  
  Serial.print("陀螺儀    - X: ");
  Serial.print(sensor_data.gyro_x);
  Serial.print(" Y: ");
  Serial.print(sensor_data.gyro_y);
  Serial.print(" Z: ");
  Serial.println(sensor_data.gyro_z);
  
  Serial.println("\n╔════════════════════════════════════════════╗");
  Serial.println("║       平均值（Average - 10 次採樣）        ║");
  Serial.println("╚════════════════════════════════════════════╝");
  
  Serial.print("加速度計(m/s²) - X: ");
  Serial.print(sensor_data.accel_x_avg, 3);
  Serial.print(" Y: ");
  Serial.print(sensor_data.accel_y_avg, 3);
  Serial.print(" Z: ");
  Serial.println(sensor_data.accel_z_avg, 3);
  
  Serial.print("陀螺儀(°/s)   - X: ");
  Serial.print(sensor_data.gyro_x_avg, 2);
  Serial.print(" Y: ");
  Serial.print(sensor_data.gyro_y_avg, 2);
  Serial.print(" Z: ");
  Serial.println(sensor_data.gyro_z_avg, 2);
  
  Serial.println("\n╔════════════════════════════════════════════╗");
  Serial.println("║     絕對角度（Absolute Angles - 度）       ║");
  Serial.println("╚════════════════════════════════════════════╝");
  
  Serial.print("Roll（滾轉角）  - X軸: ");
  Serial.print(sensor_data.roll_angle, 2);
  Serial.println("°");
  
  Serial.print("Pitch（俯仰角）- Y軸: ");
  Serial.print(sensor_data.pitch_angle, 2);
  Serial.println("°");
  
  Serial.println("═══════════════════════════════════════════════\n");
}

void setup() {
  // 初始化串口
  Serial.begin(BAUD_RATE);
  delay(1000);
  
  Serial.println("\n\n");
  Serial.println("╔═══════════════════════════════════════════╗");
  Serial.println("║      ESP32 + BMI160 SPI 通信              ║");
  Serial.println("║         用於加速度計數據調試              ║");
  Serial.println("╚═══════════════════════════════════════════╝");
  
  // 設置 GPIO
  pinMode(BMI160_CS_1, OUTPUT);
  digitalWrite(BMI160_CS_1, HIGH);
  pinMode(21, OUTPUT);
  digitalWrite(21, HIGH);
  pinMode(5, OUTPUT);
  digitalWrite(5, HIGH);

  // 先用 code-v4 預設，後續由探測流程自動校正
  SPI.begin(activeSck, activeMiso, activeMosi);
  SPI.setFrequency(1000000);
  SPI.setBitOrder(MSBFIRST);
  SPI.setDataMode(activeSpiMode);
  
  delay(500);
  
  // 初始化 BMI160
  bmi160_init();
  
  delay(1000);
}

void loop() {
  if (!bmi160_1_available) {
    Serial.println("BMI160 未就緒，等待 1 秒後重試...");
    delay(1000);
    return;
  }

  // 讀取傳感器數據
  read_sensor_data();
  
  // 更新平均值
  update_average();
  
  // 計算角度
  calculate_angles();
  
  // 打印數據
  print_data();
  
  // 延遲 500ms
  delay(500);
}
