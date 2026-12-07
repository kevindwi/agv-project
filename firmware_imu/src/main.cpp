#include <Arduino.h>
#include <Wire.h>
#include <stdio.h>

#include "bno055.h"
#include "config.h"

namespace {
Bno055Driver imu(Wire);
unsigned long lastPublishMs = 0;
unsigned long lastReconnectMs = 0;

/**
 * @brief Mengirim baris ASCII ke UART0 (`Serial`) dan USB-CDC (`USBSerial`) secara non-blocking.
 *
 * `USBSerial` hanya ditulis saat host terhubung (dengan `setTxTimeoutMs(0)` pada setup())
 * agar kabel USB yang tidak terpasang tidak memblokir siklus pembacaan IMU 50 Hz.
 */
void sendLine(const char *line) {
  Serial.println(line);
#if defined(CONFIG_IDF_TARGET_ESP32S3) && defined(ARDUINO_USB_MODE) &&         \
    ARDUINO_USB_MODE && !ARDUINO_USB_CDC_ON_BOOT
  if (USBSerial.isConnected()) {
    USBSerial.println(line);
  }
#endif
}

void reportI2cScan() {
  char buf[96] = "S,I2C_SCAN:";
  size_t pos = strlen(buf);
  bool foundAny = false;
  for (uint8_t addr = 1; addr < 127; ++addr) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission(true) == 0) {
      int n = snprintf(buf + pos, sizeof(buf) - pos, "%s0x%02X",
                       foundAny ? "," : "", addr);
      if (n > 0 && pos + (size_t)n < sizeof(buf)) {
        pos += (size_t)n;
      }
      foundAny = true;
    }
  }
  if (!foundAny) {
    snprintf(buf + pos, sizeof(buf) - pos, "NONE");
  }
  sendLine(buf);
}

/**
 * @brief Menangani perintah karakter tunggal dari host SBC (`'R'`/`'r'` = reset heading IMU).
 *
 * Memanggil ulang `imu.begin()` untuk mereset referensi orientasi 6-DOF `IMUPLUS`.
 * @warning Sebaiknya hanya dipicu saat robot diam karena perubahan referensi heading
 *          mendadak saat bergerak dapat memengaruhi estimasi sudut manuver belok.
 */
void processCommandChar(char c) {
  if (c == 'R' || c == 'r') {
    if (imu.begin(BNO055_ADDR_PRIMARY, BNO055_ADDR_ALT)) {
      sendLine("S,RESET_OK");
    } else {
      sendLine("S,ERR_NO_SENSOR");
    }
  }
}

void handleHostCommands() {
  while (Serial.available() > 0) {
    processCommandChar((char)Serial.read());
  }
#if defined(CONFIG_IDF_TARGET_ESP32S3) && defined(ARDUINO_USB_MODE) &&         \
    ARDUINO_USB_MODE && !ARDUINO_USB_CDC_ON_BOOT
  while (USBSerial.available() > 0) {
    processCommandChar((char)USBSerial.read());
  }
#endif
}
} // namespace

void setup() {
  Serial.begin(SERIAL_BAUD_RATE);
#if defined(CONFIG_IDF_TARGET_ESP32S3) && defined(ARDUINO_USB_MODE) &&         \
    ARDUINO_USB_MODE && !ARDUINO_USB_CDC_ON_BOOT
  USBSerial.setTxTimeoutMs(0);
  USBSerial.begin();
#endif

  delay(700); // Beri waktu BNO055 selesai boot internal (~650 ms)

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_CLOCK_HZ);
  Wire.setTimeOut(50);

  char statusBuf[48];
  if (imu.begin(BNO055_ADDR_PRIMARY, BNO055_ADDR_ALT)) {
    snprintf(statusBuf, sizeof(statusBuf), "S,BNO055_READY,0x%02X",
             imu.address());
    sendLine(statusBuf);
  } else {
    sendLine("S,ERR_BNO055_NOT_FOUND");
    reportI2cScan();
  }
}

/**
 * @brief Loop utama streaming IMU 50 Hz (`PUBLISH_PERIOD_MS = 20 ms`) dengan auto-reconnect I2C.
 *
 * - Saat sensor terputus (`!imu.isConnected()`): menghentikan pengiriman frame `I,...`
 *   (sehingga `OdometryNode` di SBC otomatis beralih ke fallback encoder roda) dan
 *   mencoba inisialisasi ulang tiap `RECONNECT_INTERVAL_MS` (1000 ms).
 * - Saat terhubung: membaca sampel valid via `imu.readSample()` dan menerbitkan frame
 *   `I,qx,qy,qz,qw,gx,gy,gz,ax,ay,az,calSys,calGyro,calAccel` ke SBC.
 */
void loop() {
  handleHostCommands();

  const unsigned long now = millis();

  if (!imu.isConnected()) {
    if (now - lastReconnectMs >= RECONNECT_INTERVAL_MS) {
      lastReconnectMs = now;
      char statusBuf[48];
      if (imu.begin(BNO055_ADDR_PRIMARY, BNO055_ADDR_ALT)) {
        snprintf(statusBuf, sizeof(statusBuf), "S,BNO055_RECONNECTED,0x%02X",
                 imu.address());
        sendLine(statusBuf);
      } else {
        sendLine("S,ERR_BNO055_NOT_FOUND");
        reportI2cScan();
      }
    }
    return;
  }

  if (now - lastPublishMs < PUBLISH_PERIOD_MS) {
    return;
  }
  lastPublishMs = now;

  Bno055Sample s{};
  if (!imu.readSample(s)) {
    return;
  }

  // Format frame serial ke ROS 2:
  // I,qx,qy,qz,qw,gx,gy,gz,ax,ay,az,calSys,calGyro,calAccel
  char frame[160];
  snprintf(frame, sizeof(frame),
           "I,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%u,%u,%u",
           s.qx, s.qy, s.qz, s.qw, s.gx, s.gy, s.gz, s.ax, s.ay, s.az,
           s.calSys, s.calGyro, s.calAccel);
  sendLine(frame);
}
