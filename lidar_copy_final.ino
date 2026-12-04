#include <Arduino.h>
#include <string.h>

// LiDAR: ESP32-P4 GPIO 38 RX, GPIO 37 TX.
// Uno link: ESP32-P4 GPIO 21 RX, GPIO 20 TX.
static constexpr int LIDAR_TX_PIN = 37;
static constexpr int LIDAR_RX_PIN = 38;
static constexpr uint32_t LIDAR_BAUD = 460800;

static constexpr int UNO_TX_PIN = 20;
static constexpr int UNO_RX_PIN = 21;
static constexpr uint32_t UNO_BAUD = 9600;

// The ESP32-P4 uses UART1 for Serial1 (Uno) and UART2 for Serial2 (LiDAR).
static constexpr uint8_t CMD_SYNC = 0xA5;
static constexpr uint8_t CMD_GET_INFO = 0x50;
static constexpr uint8_t CMD_GET_HEALTH = 0x52;
static constexpr uint8_t CMD_SCAN = 0x20;

static constexpr uint8_t RESP_INFO = 0x04;
static constexpr uint8_t RESP_HEALTH = 0x06;
static constexpr uint8_t RESP_MEASUREMENT = 0x81;

static constexpr size_t INFO_PAYLOAD_SIZE = 20;
static constexpr size_t HEALTH_PAYLOAD_SIZE = 3;
static constexpr size_t MEASUREMENT_SIZE = 5;

static constexpr uint32_t INFO_TIMEOUT_MS = 1200;
static constexpr uint32_t HEALTH_TIMEOUT_MS = 1200;
static constexpr uint32_t SCAN_DESCRIPTOR_TIMEOUT_MS = 2500;
static constexpr uint32_t DATA_TIMEOUT_MS = 2000;
static constexpr uint32_t SCAN_TIMEOUT_MS = 500;
static constexpr uint32_t RECONNECT_INTERVAL_MS = 3000;
static constexpr uint32_t STATS_INTERVAL_MS = 1000;

static constexpr uint16_t MAX_ANGLE_Q6 = 360 * 64;
static constexpr uint16_t FULL_CIRCLE_Q6 = 360 * 64;

// Filtering settings. Adjust these for your sensor/environment.
static constexpr uint8_t MIN_QUALITY = 10;
static constexpr uint16_t MIN_DISTANCE_MM = 50;
static constexpr uint16_t MAX_DISTANCE_MM = 12000;
static constexpr uint16_t MAX_DISTANCE_Q2 = MAX_DISTANCE_MM * 4;

static constexpr uint16_t UNKNOWN_DISTANCE_MM = 9999;
static constexpr size_t SECTOR_COUNT = 5;

enum Sector : uint8_t {
  FRONT,
  FRONT_LEFT,
  FRONT_RIGHT,
  LEFT,
  RIGHT
};

struct ResponseDescriptor {
  uint32_t payloadSize;
  uint8_t sendMode;
  uint8_t dataType;
};

struct Measurement {
  uint8_t quality;
  bool startOfScan;
  uint16_t angleQ6;
  uint16_t distanceQ2;
};

// Serial2 is UART2, used for the LiDAR.
// Serial1 is UART1, used for the Uno.
static HardwareSerial &LidarSerial = Serial2;

static uint8_t syncBuffer[16];
static size_t syncCount = 0;
static bool measurementStreamSynchronized = false;

static uint16_t sectorMinDistanceQ2[SECTOR_COUNT];
static uint32_t validMeasurementsThisScan = 0;
static uint32_t currentScanStartMs = 0;
static bool scanActive = false;

static uint32_t measurementsThisSecond = 0;
static uint32_t filteredMeasurementsThisSecond = 0;
static uint32_t zeroDistanceThisSecond = 0;
static uint32_t malformedBytesThisSecond = 0;
static uint32_t scanStartsThisSecond = 0;
static uint32_t incompleteScansThisSecond = 0;

static uint32_t lastScanStartUs = 0;
static float scanFrequencyHz = 0.0f;

static uint32_t lastStatsMs = 0;
static uint32_t lastValidDataMs = 0;
static uint32_t lastReconnectAttemptMs = 0;

static bool scanning = false;

static bool readByteWithTimeout(uint8_t &value, uint32_t timeoutMs)
{
  const uint32_t started = millis();

  while (static_cast<uint32_t>(millis() - started) < timeoutMs) {
    if (LidarSerial.available() > 0) {
      const int received = LidarSerial.read();
      if (received >= 0) {
        value = static_cast<uint8_t>(received);
        return true;
      }
    }
    delay(1);
  }

  return false;
}

static bool readExact(uint8_t *destination, size_t length, uint32_t timeoutMs)
{
  const uint32_t started = millis();
  size_t received = 0;

  while (received < length &&
         static_cast<uint32_t>(millis() - started) < timeoutMs) {
    if (LidarSerial.available() > 0) {
      const int value = LidarSerial.read();
      if (value >= 0) {
        destination[received++] = static_cast<uint8_t>(value);
      }
    } else {
      delay(1);
    }
  }

  return received == length;
}

static void drainPendingInput()
{
  while (LidarSerial.available() > 0) {
    if (LidarSerial.read() < 0) {
      break;
    }
  }
}

static bool sendCommand(uint8_t command)
{
  const uint8_t packet[2] = {CMD_SYNC, command};
  const size_t written = LidarSerial.write(packet, sizeof(packet));
  LidarSerial.flush();
  return written == sizeof(packet);
}

static bool readResponseDescriptor(ResponseDescriptor &descriptor,
                                   uint32_t timeoutMs)
{
  bool sawFirstSync = false;
  uint8_t headerTail[5];
  const uint32_t started = millis();

  while (static_cast<uint32_t>(millis() - started) < timeoutMs) {
    uint8_t value;
    if (!readByteWithTimeout(value, 20)) {
      continue;
    }

    if (!sawFirstSync) {
      sawFirstSync = (value == 0xA5);
      continue;
    }

    if (value != 0x5A) {
      sawFirstSync = (value == 0xA5);
      continue;
    }

    if (!readExact(headerTail, sizeof(headerTail), timeoutMs)) {
      return false;
    }

    const uint32_t sizeAndMode =
        static_cast<uint32_t>(headerTail[0]) |
        (static_cast<uint32_t>(headerTail[1]) << 8) |
        (static_cast<uint32_t>(headerTail[2]) << 16) |
        (static_cast<uint32_t>(headerTail[3]) << 24);

    descriptor.payloadSize = sizeAndMode & 0x3FFFFFFFUL;
    descriptor.sendMode = static_cast<uint8_t>(sizeAndMode >> 30);
    descriptor.dataType = headerTail[4];
    return true;
  }

  return false;
}

static bool requestResponse(uint8_t command,
                            uint8_t expectedType,
                            uint8_t expectedMode,
                            size_t expectedLength,
                            uint8_t *payload,
                            uint32_t timeoutMs)
{
  drainPendingInput();

  if (!sendCommand(command)) {
    Serial.printf("Command 0x%02X transmit failed\n", command);
    return false;
  }

  ResponseDescriptor descriptor;
  if (!readResponseDescriptor(descriptor, timeoutMs)) {
    Serial.printf("Timeout waiting for response to command 0x%02X\n", command);
    return false;
  }

  if (descriptor.dataType != expectedType ||
      descriptor.sendMode != expectedMode ||
      descriptor.payloadSize != expectedLength) {
    Serial.printf(
        "Unexpected descriptor: type=0x%02X mode=%u length=%lu\n",
        descriptor.dataType,
        descriptor.sendMode,
        static_cast<unsigned long>(descriptor.payloadSize));
    return false;
  }

  if (!readExact(payload, expectedLength, timeoutMs)) {
    Serial.printf("Timeout reading %u-byte response payload\n",
                  static_cast<unsigned>(expectedLength));
    return false;
  }

  return true;
}

static bool readDeviceInfo()
{
  uint8_t payload[INFO_PAYLOAD_SIZE];

  Serial.println("Requesting GET_INFO...");
  if (!requestResponse(CMD_GET_INFO, RESP_INFO, 0,
                       sizeof(payload), payload, INFO_TIMEOUT_MS)) {
    Serial.println("GET_INFO FAILED");
    return false;
  }

  const uint16_t firmware =
      static_cast<uint16_t>(payload[1]) |
      (static_cast<uint16_t>(payload[2]) << 8);

  Serial.println("GET_INFO SUCCESS");
  Serial.printf("Model: 0x%02X\n", payload[0]);
  Serial.printf("Firmware: %u.%u\n",
                static_cast<unsigned>(firmware >> 8),
                static_cast<unsigned>(firmware & 0xFF));
  Serial.printf("Hardware: %u\n", static_cast<unsigned>(payload[3]));

  Serial.print("Serial number: ");
  for (size_t i = 4; i < INFO_PAYLOAD_SIZE; ++i) {
    Serial.printf("%02X", payload[i]);
  }
  Serial.println();

  return true;
}

static bool readHealth()
{
  uint8_t payload[HEALTH_PAYLOAD_SIZE];

  Serial.println("Requesting GET_HEALTH...");
  if (!requestResponse(CMD_GET_HEALTH, RESP_HEALTH, 0,
                       sizeof(payload), payload, HEALTH_TIMEOUT_MS)) {
    Serial.println("GET_HEALTH FAILED");
    return false;
  }

  const uint16_t errorCode =
      static_cast<uint16_t>(payload[1]) |
      (static_cast<uint16_t>(payload[2]) << 8);

  Serial.printf("GET_HEALTH: status=%u error=0x%04X\n",
                static_cast<unsigned>(payload[0]),
                static_cast<unsigned>(errorCode));

  if (payload[0] == 2) {
    Serial.println("LiDAR reports an error; scan will not be started.");
    return false;
  }

  if (payload[0] == 1) {
    Serial.println("LiDAR health warning reported.");
  }

  return true;
}

static bool decodeMeasurement(const uint8_t *packet, Measurement &out)
{
  const uint8_t start = packet[0] & 0x01;
  const uint8_t invertedStart = (packet[0] >> 1) & 0x01;

  if (start == invertedStart || (packet[1] & 0x01) == 0) {
    return false;
  }

  const uint16_t angleQ6 =
      static_cast<uint16_t>(packet[1] >> 1) |
      (static_cast<uint16_t>(packet[2]) << 7);

  if (angleQ6 > MAX_ANGLE_Q6) {
    return false;
  }

  out.quality = packet[0] >> 2;
  out.startOfScan = start != 0;
  out.angleQ6 = angleQ6;
  out.distanceQ2 =
      static_cast<uint16_t>(packet[3]) |
      (static_cast<uint16_t>(packet[4]) << 8);

  return true;
}

static void discardSyncBytes(size_t count)
{
  if (count >= syncCount) {
    syncCount = 0;
    return;
  }

  memmove(syncBuffer, syncBuffer + count, syncCount - count);
  syncCount -= count;
}

static void resetSectorAccumulators()
{
  for (size_t i = 0; i < SECTOR_COUNT; ++i) {
    sectorMinDistanceQ2[i] = UINT16_MAX;
  }
  validMeasurementsThisScan = 0;
}

static bool sectorForAngle(uint16_t angleQ6, Sector &sector)
{
  const uint16_t rawAngle = angleQ6 % FULL_CIRCLE_Q6;
  const uint16_t angle = (FULL_CIRCLE_Q6 - rawAngle) % FULL_CIRCLE_Q6;

  if (angle >= 330 * 64 || angle < 30 * 64) {
    sector = FRONT;          // 330°–30°
  } else if (angle < 60 * 64) {
    sector = FRONT_LEFT;     // 30°–60°
  } else if (angle < 90 * 64) {
    sector = LEFT;           // 60°–90°
  } else if (angle >= 270 * 64 && angle < 300 * 64) {
    sector = RIGHT;          // 270°–300°
  } else if (angle >= 300 * 64 && angle < 330 * 64) {
    sector = FRONT_RIGHT;    // 300°–330°
  } else {
    return false;            // Ignore rear angles
  }

  return true;
}

static bool passesFilters(const Measurement &measurement)
{
  if (measurement.quality < MIN_QUALITY) {
    return false;
  }

  if (measurement.distanceQ2 == 0 ||
      measurement.distanceQ2 < MIN_DISTANCE_MM * 4 ||
      measurement.distanceQ2 > MAX_DISTANCE_Q2) {
    return false;
  }

  return true;
}

static uint16_t distanceForSectorMm(Sector sector)
{
  const uint16_t q2 = sectorMinDistanceQ2[sector];
  if (q2 == UINT16_MAX) {
    return UNKNOWN_DISTANCE_MM;
  }

  // Round quarter-millimetre values to the nearest whole millimetre.
  return static_cast<uint16_t>((q2 + 2) / 4);
}

static void sendCompletedScan(uint32_t scanDurationMs)
{
  const uint16_t front = distanceForSectorMm(FRONT);
  const uint16_t frontLeft = distanceForSectorMm(FRONT_LEFT);
  const uint16_t frontRight = distanceForSectorMm(FRONT_RIGHT);
  const uint16_t left = distanceForSectorMm(LEFT);
  const uint16_t right = distanceForSectorMm(RIGHT);

  char line[40];
  const int length = snprintf(
      line, sizeof(line), "$L,%u,%u,%u,%u,%u\n",
      static_cast<unsigned>(front),
      static_cast<unsigned>(frontLeft),
      static_cast<unsigned>(frontRight),
      static_cast<unsigned>(left),
      static_cast<unsigned>(right));

  if (length <= 0 || static_cast<size_t>(length) >= sizeof(line)) {
    Serial.println("Failed to format sector report.");
    return;
  }

  Serial1.write(reinterpret_cast<const uint8_t *>(line),
                static_cast<size_t>(length));

  Serial.printf(
      "Scan %.2f Hz | %lu valid measurements | "
      "FRONT:%u FRONT_LEFT:%u FRONT_RIGHT:%u LEFT:%u RIGHT:%u mm\n",
      scanFrequencyHz,
      static_cast<unsigned long>(validMeasurementsThisScan),
      static_cast<unsigned>(front),
      static_cast<unsigned>(frontLeft),
      static_cast<unsigned>(frontRight),
      static_cast<unsigned>(left),
      static_cast<unsigned>(right));
  Serial.print("UART SENT: ");
  Serial.print(line);
  (void)scanDurationMs;
}

static void beginMeasurementScan(uint32_t nowMs)
{
  resetSectorAccumulators();
  currentScanStartMs = nowMs;
  scanActive = true;
}

static void processMeasurement(const Measurement &measurement)
{
  const uint32_t nowMs = millis();
  ++measurementsThisSecond;
  lastValidDataMs = nowMs;

  if (measurement.distanceQ2 == 0) {
    ++zeroDistanceThisSecond;
  }

  if (measurement.startOfScan) {
    ++scanStartsThisSecond;

    const uint32_t nowUs = micros();
    if (lastScanStartUs != 0) {
      const uint32_t periodUs = nowUs - lastScanStartUs;
      if (periodUs > 0 && periodUs < 1000000UL) {
        scanFrequencyHz = 1000000.0f / periodUs;
      }
    }
    lastScanStartUs = nowUs;

    if (scanActive) {
      const uint32_t scanDurationMs = nowMs - currentScanStartMs;
      if (scanDurationMs <= SCAN_TIMEOUT_MS) {
        sendCompletedScan(scanDurationMs);
      } else {
        ++incompleteScansThisSecond;
      }
    }

    beginMeasurementScan(nowMs);
  }

  if (!scanActive || !passesFilters(measurement)) {
    return;
  }

  Sector sector;
if (!sectorForAngle(measurement.angleQ6, sector)) {
  return;
}
  if (measurement.distanceQ2 < sectorMinDistanceQ2[sector]) {
    sectorMinDistanceQ2[sector] = measurement.distanceQ2;
  }

  ++validMeasurementsThisScan;
  ++filteredMeasurementsThisSecond;
}

static void parseMeasurementBuffer()
{
  while (true) {
    if (measurementStreamSynchronized) {
      if (syncCount < MEASUREMENT_SIZE) {
        return;
      }

      Measurement measurement;
      if (decodeMeasurement(syncBuffer, measurement)) {
        discardSyncBytes(MEASUREMENT_SIZE);
        processMeasurement(measurement);
        continue;
      }

      measurementStreamSynchronized = false;
    }

    // Require two valid adjacent nodes to avoid false alignment.
    if (syncCount < MEASUREMENT_SIZE * 2) {
      return;
    }

    Measurement first;
    Measurement second;
    if (decodeMeasurement(syncBuffer, first) &&
        decodeMeasurement(syncBuffer + MEASUREMENT_SIZE, second)) {
      measurementStreamSynchronized = true;
      discardSyncBytes(MEASUREMENT_SIZE);
      processMeasurement(first);
      continue;
    }

    discardSyncBytes(1);
    ++malformedBytesThisSecond;
  }
}

static void feedMeasurementByte(uint8_t value)
{
  if (syncCount >= sizeof(syncBuffer)) {
    discardSyncBytes(1);
    measurementStreamSynchronized = false;
    ++malformedBytesThisSecond;
  }

  syncBuffer[syncCount++] = value;
  parseMeasurementBuffer();
}

static bool startNormalScan()
{
  drainPendingInput();
  syncCount = 0;
  measurementStreamSynchronized = false;
  scanActive = false;
  resetSectorAccumulators();

  if (!sendCommand(CMD_SCAN)) {
    Serial.println("SCAN command transmit failed");
    return false;
  }

  ResponseDescriptor descriptor;
  if (!readResponseDescriptor(descriptor, SCAN_DESCRIPTOR_TIMEOUT_MS)) {
    Serial.println("Timeout waiting for scan response descriptor");
    return false;
  }

  if (descriptor.dataType != RESP_MEASUREMENT ||
      descriptor.sendMode != 1 ||
      descriptor.payloadSize != MEASUREMENT_SIZE) {
    Serial.printf(
        "Unexpected scan descriptor: type=0x%02X mode=%u length=%lu\n",
        descriptor.dataType,
        descriptor.sendMode,
        static_cast<unsigned long>(descriptor.payloadSize));
    return false;
  }

  Serial.println("SCANNING STARTED");
  scanning = true;
  lastValidDataMs = millis();
  lastStatsMs = millis();
  lastScanStartUs = 0;
  scanFrequencyHz = 0.0f;
  return true;
}

static bool initializeLidar()
{
  scanning = false;

  if (!readDeviceInfo() || !readHealth() || !startNormalScan()) {
    Serial.println("LiDAR initialization failed; will retry.");
    return false;
  }

  Serial.println("LiDAR connected: YES");
  return true;
}

static void printStatistics(uint32_t nowMs)
{
  const uint32_t elapsedMs = nowMs - lastStatsMs;
  if (elapsedMs < STATS_INTERVAL_MS) {
    return;
  }

  const float measurementRate =
      1000.0f * measurementsThisSecond / elapsedMs;
  const float filteredRate =
      1000.0f * filteredMeasurementsThisSecond / elapsedMs;

  Serial.printf(
      "Stats: %.1f decoded/s, %.1f filtered/s, scan=%.2f Hz, "
      "zero-distance=%lu, malformed=%lu, incomplete scans=%lu\n",
      measurementRate,
      filteredRate,
      scanFrequencyHz,
      static_cast<unsigned long>(zeroDistanceThisSecond),
      static_cast<unsigned long>(malformedBytesThisSecond),
      static_cast<unsigned long>(incompleteScansThisSecond));

  measurementsThisSecond = 0;
  filteredMeasurementsThisSecond = 0;
  zeroDistanceThisSecond = 0;
  malformedBytesThisSecond = 0;
  scanStartsThisSecond = 0;
  incompleteScansThisSecond = 0;
  lastStatsMs = nowMs;
}

void setup()
{
  Serial.begin(9600);
  delay(300);

  Serial.println("\nESP32-P4 LiDAR PROCESSOR STARTED");

  // Uno link: ESP32-P4 GPIO20 TX -> Uno pin 6 RX.
  // ESP32-P4 GPIO21 RX <- Uno pin 7 TX through a voltage divider.
  Serial1.begin(UNO_BAUD, SERIAL_8N1, UNO_RX_PIN, UNO_TX_PIN);

  // LiDAR link: GPIO38 RX and GPIO37 TX.
  LidarSerial.begin(LIDAR_BAUD, SERIAL_8N1,
                    LIDAR_RX_PIN, LIDAR_TX_PIN);

  lastReconnectAttemptMs = millis();
  initializeLidar();
}

void loop()
{
  if (scanning) {
    while (LidarSerial.available() > 0) {
      const int value = LidarSerial.read();
      if (value < 0) {
        break;
      }
      feedMeasurementByte(static_cast<uint8_t>(value));
    }

    const uint32_t nowMs = millis();

    // Discard a scan that never reached its next start-of-scan marker.
    if (scanActive &&
        static_cast<uint32_t>(nowMs - currentScanStartMs) > SCAN_TIMEOUT_MS) {
      scanActive = false;
      resetSectorAccumulators();
      ++incompleteScansThisSecond;
    }

    if (static_cast<uint32_t>(nowMs - lastValidDataMs) >= DATA_TIMEOUT_MS) {
      Serial.println("LiDAR data timeout; marking disconnected.");
      scanning = false;
      scanActive = false;
      resetSectorAccumulators();
      lastReconnectAttemptMs = nowMs;
    }

    printStatistics(nowMs);
  } else {
    const uint32_t nowMs = millis();
    if (static_cast<uint32_t>(nowMs - lastReconnectAttemptMs) >=
        RECONNECT_INTERVAL_MS) {
      lastReconnectAttemptMs = nowMs;
      initializeLidar();
    }
  }

  delay(1);
}