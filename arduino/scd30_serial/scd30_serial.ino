#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_SCD30.h>

Adafruit_SCD30 scd30;

constexpr unsigned long DATA_POLL_MS = 200;
constexpr uint8_t MAX_READ_ERRORS = 10;
constexpr uint16_t MEASUREMENT_INTERVAL_SEC = 2;

uint8_t read_error_count = 0;

bool initScd30() {
  if (!scd30.begin()) {
    return false;
  }
  scd30.setMeasurementInterval(MEASUREMENT_INTERVAL_SEC);
  scd30.selfCalibrationEnabled(false);  // 가스 실험 중 기준선 자동 보정 비활성화
  read_error_count = 0;
  return true;
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);  // I2C 버스 무한 대기 방지
#endif

  if (!initScd30()) {
    Serial.println("SCD30_INIT_ERROR");
  }
}

void loop() {
  if (scd30.dataReady()) {
    if (!scd30.read()) {
      read_error_count++;
      if (read_error_count >= MAX_READ_ERRORS) {
        Serial.println("SCD30_RECOVER");
        initScd30();
      }
      delay(DATA_POLL_MS);
      return;
    }

    read_error_count = 0;
    int co2_ppm = (int)round(scd30.CO2);
    if (co2_ppm > 0 && co2_ppm < 40000) {
      // ROS 2 브리지(line.isdigit) 호환을 위해 정수만 한 줄로 출력
      Serial.println(co2_ppm);
    }
  }
  delay(DATA_POLL_MS);
}
