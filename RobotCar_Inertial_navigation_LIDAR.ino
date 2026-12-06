#include <Arduino.h>
#include <math.h>
#include <Wire.h>
#include <SoftwareSerial.h>
#include <string.h>
#include <stdlib.h>

#include "MecanumCar_v2.h"
#include "ICM20600.h"
#include "AK09918.h"

// =====================================================
// Hardware & Navigation Constants
// =====================================================
// I2C (Uno A4 = SDA, A5 = SCL): ICM20600 IMU + AK09918 magnetometer
// LiDAR UART (SoftwareSerial): ESP32-P4 GPIO20 TX -> Uno pin 6 RX,
//   Uno pin 7 TX -> ESP32-P4 GPIO21 RX (via voltage divider / level shifter)
const uint8_t LIDAR_RX_PIN = 6;
const uint8_t LIDAR_TX_PIN = 7;
SoftwareSerial lidarLink(LIDAR_RX_PIN, LIDAR_TX_PIN);

AK09918 mag;
ICM20600 icm20600(true);
mecanumCar mecanumCar(3, 2);

// Calibrated open-loop forward & reverse speeds at baseSpeed = 50 (cm/s)
const float RAW_CM_PER_SECOND = 36.0f;
const float WAYPOINT_CM_PER_SECOND = 35.0f;
const float REVERSE_CM_PER_SECOND = 24.0f;
const float BACKUP_LEG_CM = 16.0f;

// Chassis dimensions & asymmetric left protrusion (cm)
// Looking from back: 16.0 cm base width + 5.0 cm extra width on left, 20.0 cm length
const float CAR_WIDTH = 16.0f;
const float CAR_LENGTH = 20.0f;
const float LEFT_EXTRA_WIDTH_CM = 5.0f;
const float LEFT_HALF_WIDTH_CM = (CAR_WIDTH * 0.5f) + LEFT_EXTRA_WIDTH_CM; // 13.0 cm
const float RIGHT_HALF_WIDTH_CM = CAR_WIDTH * 0.5f;                        //  8.0 cm
const float CHASSIS_BUFFER_CM = 3.5f;
const float PASSING_MARGIN_CM = 4.0f;

// Detection, clearance & shorter leg distance thresholds (cm)
const float FRONT_EMERGENCY_BACKUP_CM = 20.0f;
const float FRONT_BLOCK_CM = 36.0f;
const float FRONT_DIAG_BLOCK_CM = 32.0f;
const float MIN_CLEARANCE_CM = 18.0f;
const float MIN_DRIVE_LEG_CM = 14.0f;
const float MAX_DRIVE_LEG_CM = 38.0f;
const float LEG_DISTANCE_FACTOR = 0.55f;
const float MAX_SENSOR_RANGE_CM = 300.0f;

// Scoring weights: balance most net clearance with fastest route toward waypoint
const float CLEARANCE_WEIGHT = 1.0f;
const float GOAL_ANGLE_PENALTY_PER_DEG = 0.75f;
const float LEFT_PROTRUSION_PENALTY_CM = 5.0f;

// Waypoint & heading control thresholds
const float WAYPOINT_TOLERANCE_CM = 5.0f;
const float HEADING_TURN_DEADBAND_DEG = 4.0f;
const float BAD_TURN_RECOVER_DEG = 18.0f;
const unsigned long HEADING_RECALC_MS = 200;
const unsigned long LIDAR_STALE_MS = 1500;
const unsigned long LIDAR_STARTUP_WAIT_MS = 5000;

// Torque-safe wheel PWM bounds [40..100]
const uint8_t MIN_WHEEL_SPEED = 40;
const uint8_t MAX_WHEEL_SPEED = 100;

float baseSpeed = 50.0f;
float headingKp = 1.5f;
float maxCorrection = 12.0f;

// 3-zone discrete turn speeds & tolerances
int turnFastSpeed = 50;
int turnMediumSpeed = 42;
int turnSlowSpeed = 40;
float turnMediumZone = 25.0f;
float turnSlowZone = 10.0f;
float turnTolerance = 1.5f;

// =====================================================
// 5-Sector LiDAR Definitions & State
// =====================================================
// ESP32 stream format: $L,front,front-left,front-right,left,right\n (mm; 9999 = none)
// Sector middle angles relative to current heading (+ = left/CCW, - = right/CW)
enum LidarSector : uint8_t
{
    SEC_FRONT = 0,
    SEC_FRONT_LEFT,
    SEC_FRONT_RIGHT,
    SEC_LEFT,
    SEC_RIGHT,
    SEC_COUNT
};

const float SECTOR_MID_REL_DEG[SEC_COUNT] = {
    0.0f,
    45.0f,
    -45.0f,
    75.0f,
    -75.0f
};

const uint16_t LIDAR_NO_RETURN_MM = 9999;
const uint8_t LIDAR_MEDIAN_N = 3;

float lidarHistCm[SEC_COUNT][LIDAR_MEDIAN_N];
uint8_t lidarHistIdx[SEC_COUNT] = {0};
uint8_t lidarHistCount[SEC_COUNT] = {0};

char lidarRxBuf[48];
uint8_t lidarRxLen = 0;
unsigned long lastLidarFrameMs = 0;
bool hasLidarFrame = false;

// =====================================================
// Inertial & Dead-Reckoning State
// =====================================================
// 0 deg = +Y (forward at startup), 90 deg = +X (right)
// Turn_Left() / CCW = positive gyroAngle (+gz)
// Turn_Right() / CW = negative gyroAngle (-gz)
float heading = 0.0f;
float gyroAngle = 0.0f;
float gyroBias = 0.0f;
unsigned long lastTime = 0;

float posX = 0.0f;
float posY = 0.0f;
float currentTargetX = 0.0f;
float currentTargetY = 0.0f;
bool hasRun = false;

struct SectorRouteChoice
{
    bool valid;
    uint8_t sector;
    float turnAngleDeg; // middle angle of chosen sector relative to current heading
    float driveCm;
};

void updateGyro();
void pollLidar();

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

// =====================================================
// Angle & Coordinate Math
// =====================================================
void normalizeHeadingValue(float &angleDeg)
{
    while (angleDeg < 0.0f)
        angleDeg += 360.0f;
    while (angleDeg >= 360.0f)
        angleDeg -= 360.0f;
}

void normalizeHeading()
{
    normalizeHeadingValue(heading);
}

float shortestAngleDiffDeg(float targetDeg, float currentDeg)
{
    float diff = targetDeg - currentDeg;
    while (diff > 180.0f)
        diff -= 360.0f;
    while (diff < -180.0f)
        diff += 360.0f;
    return diff;
}

float computeHeadingToPoint(float fromX, float fromY, float toX, float toY)
{
    float dx = toX - fromX;
    float dy = toY - fromY;
    float angleDeg = atan2(dx, dy) * 180.0f / PI;
    normalizeHeadingValue(angleDeg);
    return angleDeg;
}

float distanceToPointCm(float fromX, float fromY, float toX, float toY)
{
    return hypot(toX - fromX, toY - fromY);
}

float getCurrentHeading()
{
    float h = heading + gyroAngle;
    normalizeHeadingValue(h);
    return h;
}

// =====================================================
// Gyro Calibration, Integration & Committing
// =====================================================
void resetTurn()
{
    gyroAngle = 0.0f;
    lastTime = micros();
}

void updateGyro()
{
    unsigned long now = micros();
    float dt = (now - lastTime) / 1000000.0f;
    lastTime = now;

    if (dt <= 0.0f || dt > 0.5f)
        return;

    float gz = icm20600.getGyroscopeZ() - gyroBias;
    if (fabs(gz) < 0.5f)
        gz = 0.0f;

    gyroAngle += gz * dt;
}

void settleAfterTurn()
{
    unsigned long start = millis();
    while (millis() - start < 150)
    {
        updateGyro();
        pollLidar();
        delay(5);
    }
}

void commitGyroToHeading()
{
    updateGyro();
    heading += gyroAngle;
    normalizeHeading();
    resetTurn();
}

void calibrateGyroFast()
{
    gyroBias = 0.0f;
    delay(300);

    const int samples = 200;
    for (int i = 0; i < samples; i++)
    {
        gyroBias += icm20600.getGyroscopeZ();
        delay(3);
    }

    gyroBias /= (float)samples;
    lastTime = micros();
}

void updatePositionFromMotion(float signedDistanceCm)
{
    float radians = getCurrentHeading() * PI / 180.0f;
    posX += signedDistanceCm * sin(radians);
    posY += signedDistanceCm * cos(radians);
}

// =====================================================
// 5-Sector LiDAR Input & Median-of-3 Filter
// =====================================================
float mmToCappedCm(uint16_t mm)
{
    if (mm == 0 || mm == LIDAR_NO_RETURN_MM)
        return MAX_SENSOR_RANGE_CM;
    float cm = mm / 10.0f;
    return (cm > MAX_SENSOR_RANGE_CM) ? MAX_SENSOR_RANGE_CM : cm;
}

void pushSectorSample(uint8_t sec, float cm)
{
    if (sec >= SEC_COUNT)
        return;
    uint8_t idx = lidarHistIdx[sec];
    lidarHistCm[sec][idx] = cm;
    lidarHistIdx[sec] = (uint8_t)((idx + 1) % LIDAR_MEDIAN_N);
    if (lidarHistCount[sec] < LIDAR_MEDIAN_N)
        lidarHistCount[sec]++;
}

float medianOf3(float a, float b, float c)
{
    if (a > b) { float t = a; a = b; b = t; }
    if (b > c) { float t = b; b = c; c = t; }
    if (a > b) { float t = a; a = b; b = t; }
    return b;
}

float getSectorCm(uint8_t sec)
{
    if (sec >= SEC_COUNT || lidarHistCount[sec] == 0)
        return MAX_SENSOR_RANGE_CM;

    if (lidarHistCount[sec] < LIDAR_MEDIAN_N)
    {
        float sum = 0.0f;
        for (uint8_t i = 0; i < lidarHistCount[sec]; ++i)
            sum += lidarHistCm[sec][i];
        return sum / (float)lidarHistCount[sec];
    }

    return medianOf3(lidarHistCm[sec][0], lidarHistCm[sec][1], lidarHistCm[sec][2]);
}

bool parseSectorFrame(char *line)
{
    uint16_t vals[SEC_COUNT];
    char *tok = strtok(line, ",");
    if (tok == NULL || strcmp(tok, "$L") != 0)
        return false;

    for (uint8_t i = 0; i < SEC_COUNT; ++i)
    {
        tok = strtok(NULL, ",");
        if (tok == NULL || tok[0] < '0' || tok[0] > '9')
            return false;

        char *endPtr = NULL;
        unsigned long raw = strtoul(tok, &endPtr, 10);
        if (endPtr == tok || *endPtr != '\0' || raw > 12000UL)
            return false;

        vals[i] = (uint16_t)raw;
    }

    if (strtok(NULL, ",") != NULL)
        return false;

    for (uint8_t i = 0; i < SEC_COUNT; ++i)
    {
        pushSectorSample(i, mmToCappedCm(vals[i]));
    }

    lastLidarFrameMs = millis();
    hasLidarFrame = true;
    return true;
}

void pollLidar()
{
    uint8_t budget = 24;
    while (lidarLink.available() > 0 && budget-- > 0)
    {
        updateGyro();
        char c = (char)lidarLink.read();
        if (c == '\r')
            continue;

        if (c == '\n')
        {
            lidarRxBuf[lidarRxLen] = '\0';
            if (lidarRxLen > 0)
                parseSectorFrame(lidarRxBuf);
            lidarRxLen = 0;
        }
        else if (lidarRxLen < sizeof(lidarRxBuf) - 1)
        {
            lidarRxBuf[lidarRxLen++] = c;
        }
        else
        {
            lidarRxLen = 0;
        }
    }
}

bool lidarFresh()
{
    return hasLidarFrame &&
           (unsigned long)(millis() - lastLidarFrameMs) <= LIDAR_STALE_MS;
}

void waitForInitialLidarFrame(unsigned long timeoutMs)
{
    unsigned long start = millis();
    while ((unsigned long)(millis() - start) < timeoutMs)
    {
        pollLidar();
        updateGyro();
        if (lidarFresh())
            return;
        delay(5);
    }
}

// =====================================================
// Wheel Speeds, Heading Hold & Discrete Turns
// =====================================================
uint8_t clampWheelPwm(float pwm)
{
    return (uint8_t)constrain((int)lroundf(pwm), (int)MIN_WHEEL_SPEED, (int)MAX_WHEEL_SPEED);
}

void setAllWheelSpeeds(uint8_t speed)
{
    uint8_t safe = clampWheelPwm((float)speed);
    speed_Upper_L = safe;
    speed_Lower_L = safe;
    speed_Upper_R = safe;
    speed_Lower_R = safe;
}

void correctDrivingToHeading(float desiredHeadingDeg)
{
    float error = shortestAngleDiffDeg(desiredHeadingDeg, getCurrentHeading());
    float correction = constrain(headingKp * error, -maxCorrection, maxCorrection);

    uint8_t leftSpeed = clampWheelPwm(baseSpeed - correction);
    uint8_t rightSpeed = clampWheelPwm(baseSpeed + correction);

    speed_Upper_L = leftSpeed;
    speed_Lower_L = leftSpeed;
    speed_Upper_R = rightSpeed;
    speed_Lower_R = rightSpeed;
}

void turnByDegrees(float targetAngle)
{
    mecanumCar.Stop();
    commitGyroToHeading();

    unsigned long startTime = millis();
    const int MAX_CORRECTIONS = 6;

    for (int attempt = 0; attempt < MAX_CORRECTIONS; attempt++)
    {
        float previousError = targetAngle - gyroAngle;

        while (true)
        {
            updateGyro();
            pollLidar();
            float error = targetAngle - gyroAngle;

            if (fabs(error) <= turnTolerance)
                break;

            if ((previousError > 0.0f && error < 0.0f) ||
                (previousError < 0.0f && error > 0.0f))
                break;

            float remaining = fabs(error);
            int turnSpeed;
            if (remaining > turnMediumZone)
                turnSpeed = turnFastSpeed;
            else if (remaining > turnSlowZone)
                turnSpeed = turnMediumSpeed;
            else
                turnSpeed = turnSlowSpeed;

            setAllWheelSpeeds((uint8_t)turnSpeed);

            if (error > 0.0f)
                mecanumCar.Turn_Left();
            else
                mecanumCar.Turn_Right();

            if (millis() - startTime > 8000)
                break;

            previousError = error;
            delay(5);
        }

        mecanumCar.Stop();
        settleAfterTurn();

        float finalError = targetAngle - gyroAngle;
        if (fabs(finalError) <= turnTolerance || millis() - startTime > 8000)
            break;
    }

    mecanumCar.Stop();
    settleAfterTurn();
    commitGyroToHeading();
}

// =====================================================
// 5-Sector Clearance + Fastest Route to Waypoint Planner
// =====================================================
bool isFrontUnder20Cm()
{
    if (!lidarFresh())
        return false;
    return getSectorCm(SEC_FRONT) < FRONT_EMERGENCY_BACKUP_CM;
}

bool isForwardBlocked()
{
    if (!lidarFresh())
        return false;

    if (getSectorCm(SEC_FRONT) < FRONT_BLOCK_CM)
        return true;
    if (getSectorCm(SEC_FRONT_LEFT) < (FRONT_DIAG_BLOCK_CM + LEFT_EXTRA_WIDTH_CM))
        return true;
    if (getSectorCm(SEC_FRONT_RIGHT) < FRONT_DIAG_BLOCK_CM)
        return true;

    return false;
}

float computeNetSectorClearanceCm(uint8_t sec)
{
    float rawCm = getSectorCm(sec);
    bool leftSide = (sec == SEC_FRONT_LEFT || sec == SEC_LEFT);
    float sideWidthCm = leftSide ? LEFT_HALF_WIDTH_CM : RIGHT_HALF_WIDTH_CM;
    float extraLeftCm = leftSide ? LEFT_EXTRA_WIDTH_CM : 0.0f;

    return rawCm - sideWidthCm - extraLeftCm - CHASSIS_BUFFER_CM - PASSING_MARGIN_CM;
}

SectorRouteChoice chooseBestSectorRoute()
{
    SectorRouteChoice choice;
    choice.valid = false;
    choice.sector = SEC_FRONT;
    choice.turnAngleDeg = 0.0f;
    choice.driveCm = MIN_DRIVE_LEG_CM;

    float curHdg = getCurrentHeading();
    float goalHdg = computeHeadingToPoint(posX, posY, currentTargetX, currentTargetY);
    float remGoalCm = distanceToPointCm(posX, posY, currentTargetX, currentTargetY);

    float bestScore = -1e9f;
    uint8_t bestSec = SEC_RIGHT;
    float bestRawCm = MAX_SENSOR_RANGE_CM;
    bool foundClearSector = false;

    for (uint8_t sec = 0; sec < SEC_COUNT; ++sec)
    {
        float rawCm = getSectorCm(sec);
        float netCm = computeNetSectorClearanceCm(sec);

        if (netCm < MIN_CLEARANCE_CM)
            continue;

        float sectorAbsHdg = curHdg + SECTOR_MID_REL_DEG[sec];
        normalizeHeadingValue(sectorAbsHdg);
        float angleToGoalDeg = fabsf(shortestAngleDiffDeg(goalHdg, sectorAbsHdg));

        bool leftSide = (sec == SEC_FRONT_LEFT || sec == SEC_LEFT);
        float leftPenalty = leftSide ? LEFT_PROTRUSION_PENALTY_CM : 0.0f;

        float score = (netCm * CLEARANCE_WEIGHT) -
                      (angleToGoalDeg * GOAL_ANGLE_PENALTY_PER_DEG) -
                      leftPenalty;

        if (!foundClearSector || score > bestScore)
        {
            foundClearSector = true;
            bestScore = score;
            bestSec = sec;
            bestRawCm = rawCm;
        }
    }

    if (!foundClearSector)
    {
        float bestNet = -1e9f;
        for (uint8_t sec = 0; sec < SEC_COUNT; ++sec)
        {
            float netCm = computeNetSectorClearanceCm(sec);
            if (netCm > bestNet)
            {
                bestNet = netCm;
                bestSec = sec;
                bestRawCm = getSectorCm(sec);
            }
        }
    }

    // Shorter leg scaled from sector distance, floored to clear past obstacle without undershooting
    float sideHalfWidthCm = (bestSec == SEC_FRONT_LEFT || bestSec == SEC_LEFT)
                                ? LEFT_HALF_WIDTH_CM
                                : RIGHT_HALF_WIDTH_CM;
    float minClearPastCm = CAR_LENGTH + sideHalfWidthCm + CHASSIS_BUFFER_CM + PASSING_MARGIN_CM;
    if (minClearPastCm < MIN_DRIVE_LEG_CM)
        minClearPastCm = MIN_DRIVE_LEG_CM;

    float usableRangeCm = bestRawCm - CHASSIS_BUFFER_CM - PASSING_MARGIN_CM;
    float legCm = usableRangeCm * LEG_DISTANCE_FACTOR;
    legCm = clampf(legCm, minClearPastCm, MAX_DRIVE_LEG_CM);

    if (remGoalCm > minClearPastCm && legCm > remGoalCm)
        legCm = remGoalCm;

    choice.valid = true;
    choice.sector = bestSec;
    choice.turnAngleDeg = SECTOR_MID_REL_DEG[bestSec];
    choice.driveCm = legCm;
    return choice;
}

void reverseShortLeg(float reverseCm)
{
    mecanumCar.Stop();
    settleAfterTurn();
    commitGyroToHeading();

    float targetRevCm = clampf(reverseCm, 6.0f, 24.0f);
    float lockHeading = getCurrentHeading();
    unsigned long maxMs = (unsigned long)((targetRevCm / REVERSE_CM_PER_SECOND) * 1000.0f) + 120UL;
    unsigned long startMs = millis();
    unsigned long lastStepMs = startMs;
    float backedCm = 0.0f;

    setAllWheelSpeeds((uint8_t)turnMediumSpeed);
    mecanumCar.Back();

    while ((unsigned long)(millis() - startMs) < maxMs && backedCm < targetRevCm)
    {
        updateGyro();
        pollLidar();

        unsigned long now = millis();
        float dt = (now - lastStepMs) / 1000.0f;
        lastStepMs = now;

        float stepCm = REVERSE_CM_PER_SECOND * dt;
        if (backedCm + stepCm > targetRevCm)
            stepCm = targetRevCm - backedCm;

        updatePositionFromMotion(-stepCm);
        backedCm += stepCm;

        correctDrivingToHeading(lockHeading);
        mecanumCar.Back();
        delay(12);
    }

    mecanumCar.Stop();
    settleAfterTurn();
    commitGyroToHeading();
}

void driveForwardAlongSector(float distanceCm)
{
    float targetCm = clampf(distanceCm, MIN_DRIVE_LEG_CM, MAX_DRIVE_LEG_CM);
    float legHeading = getCurrentHeading();
    unsigned long maxMs = (unsigned long)((targetCm / RAW_CM_PER_SECOND) * 1000.0f) + 150UL;
    unsigned long startMs = millis();
    unsigned long lastStepMs = startMs;
    unsigned long lastCheckMs = 0;
    float drivenCm = 0.0f;

    setAllWheelSpeeds((uint8_t)baseSpeed);
    mecanumCar.Advance();

    while ((unsigned long)(millis() - startMs) < maxMs && drivenCm < targetCm)
    {
        updateGyro();
        pollLidar();

        unsigned long now = millis();
        float dt = (now - lastStepMs) / 1000.0f;
        lastStepMs = now;

        float stepCm = RAW_CM_PER_SECOND * dt;
        if (drivenCm + stepCm > targetCm)
            stepCm = targetCm - drivenCm;

        updatePositionFromMotion(stepCm);
        drivenCm += stepCm;

        if (distanceToPointCm(posX, posY, currentTargetX, currentTargetY) <= WAYPOINT_TOLERANCE_CM)
            break;

        if ((now - lastCheckMs) >= 70)
        {
            lastCheckMs = now;
            if (isFrontUnder20Cm())
                break;
            if (drivenCm >= MIN_DRIVE_LEG_CM && lidarFresh() && getSectorCm(SEC_FRONT) < MIN_CLEARANCE_CM)
                break;
        }

        correctDrivingToHeading(legHeading);
        mecanumCar.Advance();
        delay(12);
    }

    mecanumCar.Stop();
    settleAfterTurn();
    commitGyroToHeading();
}

void executeSectorAvoidance()
{
    mecanumCar.Stop();
    settleAfterTurn();
    pollLidar();

    if (isFrontUnder20Cm())
    {
        reverseShortLeg(BACKUP_LEG_CM);
        pollLidar();
    }

    SectorRouteChoice choice = chooseBestSectorRoute();
    if (!choice.valid)
        return;

    if (fabsf(choice.turnAngleDeg) > HEADING_TURN_DEADBAND_DEG)
    {
        turnByDegrees(choice.turnAngleDeg);
    }

    pollLidar();
    if (isFrontUnder20Cm())
    {
        reverseShortLeg(BACKUP_LEG_CM);
        return;
    }

    driveForwardAlongSector(choice.driveCm);
}

// =====================================================
// Waypoint Navigation (Discrete Turn + Straight Leg)
// =====================================================
void driveToWaypoint(float targetX, float targetY)
{
    currentTargetX = targetX;
    currentTargetY = targetY;

    while (true)
    {
        updateGyro();
        pollLidar();

        float remainingCm = distanceToPointCm(posX, posY, targetX, targetY);
        if (remainingCm <= WAYPOINT_TOLERANCE_CM)
            break;

        if (isFrontUnder20Cm())
        {
            reverseShortLeg(BACKUP_LEG_CM);
            continue;
        }

        float desiredHeading = computeHeadingToPoint(posX, posY, targetX, targetY);
        float turnNeeded = shortestAngleDiffDeg(desiredHeading, getCurrentHeading());

        if (fabs(turnNeeded) > HEADING_TURN_DEADBAND_DEG)
        {
            turnByDegrees(turnNeeded);
        }

        if (isFrontUnder20Cm() || isForwardBlocked())
        {
            executeSectorAvoidance();
            continue;
        }

        commitGyroToHeading();

        unsigned long lastUpdate = millis();
        unsigned long lastRecalc = millis();
        unsigned long lastLidarCheck = 0;
        bool needOuterRecalc = false;

        setAllWheelSpeeds((uint8_t)baseSpeed);
        mecanumCar.Advance();

        while (true)
        {
            updateGyro();
            pollLidar();

            unsigned long now = millis();
            float dt = (now - lastUpdate) / 1000.0f;
            lastUpdate = now;

            float stepCm = WAYPOINT_CM_PER_SECOND * dt;
            updatePositionFromMotion(stepCm);

            remainingCm = distanceToPointCm(posX, posY, targetX, targetY);
            if (remainingCm <= WAYPOINT_TOLERANCE_CM)
            {
                mecanumCar.Stop();
                settleAfterTurn();
                commitGyroToHeading();
                return;
            }

            if (now - lastRecalc >= HEADING_RECALC_MS)
            {
                lastRecalc = now;
                desiredHeading = computeHeadingToPoint(posX, posY, targetX, targetY);
                float err = shortestAngleDiffDeg(desiredHeading, getCurrentHeading());
                if (fabs(err) > BAD_TURN_RECOVER_DEG)
                {
                    mecanumCar.Stop();
                    settleAfterTurn();
                    commitGyroToHeading();
                    needOuterRecalc = true;
                    break;
                }
            }

            correctDrivingToHeading(desiredHeading);
            mecanumCar.Advance();

            if ((now - lastLidarCheck) >= 70)
            {
                lastLidarCheck = now;
                if (isFrontUnder20Cm() || isForwardBlocked())
                {
                    mecanumCar.Stop();
                    settleAfterTurn();
                    commitGyroToHeading();

                    executeSectorAvoidance();
                    needOuterRecalc = true;
                    break;
                }
            }

            delay(12);
        }

        if (needOuterRecalc)
        {
            commitGyroToHeading();
        }
    }

    mecanumCar.Stop();
}

// =====================================================
// Setup & Main Loop
// =====================================================
void setup()
{
    mecanumCar.Init();
    setAllWheelSpeeds((uint8_t)baseSpeed);

    Wire.begin();
    icm20600.initialize();
    mag.initialize();

    calibrateGyroFast();

    lidarLink.begin(9600);
    lidarLink.listen();

    waitForInitialLidarFrame(LIDAR_STARTUP_WAIT_MS);
}

void loop()
{
    if (hasRun)
        return;

    driveToWaypoint(0.0f, 200.0f);
    driveToWaypoint(100.0f, 200.0f);
    driveToWaypoint(100.0f, 0.0f);

    mecanumCar.Stop();
    hasRun = true;
}