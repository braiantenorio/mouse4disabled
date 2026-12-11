#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <BleMouse.h>

float MIN_SENSITIVITY = 25.0;
float MAX_SENSITIVITY = 35.0;
float ACCEL_THRESHOLD = 2.0;
float SMOOTHING_ALPHA = 0.2;
float GYRO_DEADZONE = 0.01;
bool INVERT_X = true;
bool INVERT_Y = false;

const float DELTA_TIME = 0.01;
const float START_THRESHOLD = 1.0;
const float CLICK_ANGLE = 18.0;
const float RETURN_ANGLE = 5.0;
const float RETURN_SPEED = -0.3;
const float DOMINANCE_FACTOR = 1.25;
const unsigned long CLICK_COOLDOWN = 1000;
const unsigned long ENABLE_MOVEMENT_AFTER = 1500;

Adafruit_MPU6050 mpu;
BleMouse bleMouse("ESP32 Air Mouse");

float gyroX_offset = 0;
float gyroY_offset = 0;
float gyroZ_offset = 0;

float rawX = 0;
float rawY = 0;
float rawZ = 0;

float smoothX = 0;
float smoothY = 0;


enum GestureState {
  IDLE,
  ROTATING,
  WAIT_RETURN
};

GestureState gestureState = IDLE;

float gestureAngle = 0.0;
int gestureDirection = 0;

unsigned long lastClickTime = 0;

unsigned long buttonHoldStartTime = 0;

enum MouseAction {
  NONE,
  LEFT_PRESS,
  LEFT_RELEASE,
  RIGHT_PRESS,
  RIGHT_RELEASE
};

struct MouseOutput {
  int moveX;
  int moveY;
  MouseAction action;
};

volatile MouseOutput mouseOutput = {
  0,
  0,
  NONE
};

float mapFloat(float x, float in_min, float in_max, float out_min, float out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

void calibrateGyro() {
  float sumX = 0, sumY = 0, sumZ = 0;
  int samples = 500;

  for (int i = 0; i < samples; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    sumX += g.gyro.x;
    sumY += g.gyro.y;
    sumZ += g.gyro.z;

    delay(3);
  }

  gyroX_offset = sumX / samples;
  gyroY_offset = sumY / samples;
  gyroZ_offset = sumZ / samples;
}

void dataCollectionTask(void *pvParameters) {

  
    TickType_t xNextWakeTime  = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(10);
  while (true) {

    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    rawX = g.gyro.x - gyroX_offset;
    rawY = g.gyro.y - gyroY_offset;
    rawZ = g.gyro.z - gyroZ_offset;

    if (abs(rawX) < GYRO_DEADZONE) rawX = 0;
    if (abs(rawY) < GYRO_DEADZONE) rawY = 0;
    if (abs(rawZ) < GYRO_DEADZONE) rawZ = 0;

    //vTaskDelay(pdMS_TO_TICKS(10));
        vTaskDelayUntil( &xNextWakeTime, xPeriod);

  }
}

void processingTask(void *pvParameters) {
  
    TickType_t xNextWakeTime  = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(10);
  while (true) {

    bool yDominant =
      abs(rawY) > START_THRESHOLD && abs(rawY) > abs(rawX) * DOMINANCE_FACTOR && abs(rawY) > abs(rawZ) * DOMINANCE_FACTOR;

    switch (gestureState) {
      case IDLE:
        if (yDominant) {
          gestureDirection = (rawY > 0) ? 1 : -1;
          gestureAngle = 0;
          gestureState = ROTATING;
        }

        break;

      case ROTATING:
        gestureAngle += abs(rawY) * DELTA_TIME * 180.0 / PI;

        if (!yDominant) {
          gestureState = IDLE;
          break;
        }

        if (gestureAngle >= CLICK_ANGLE && millis() - lastClickTime >= CLICK_COOLDOWN) {

          if (gestureDirection > 0)
            mouseOutput.action = LEFT_PRESS;
          else
            mouseOutput.action = RIGHT_PRESS;

          lastClickTime = millis();


          buttonHoldStartTime = millis();

          gestureState = WAIT_RETURN;
        }

        break;

      case WAIT_RETURN:

        if (yDominant) {
          gestureAngle -= abs(rawY) * DELTA_TIME * 180.0 / PI;
        }

        bool returned = false;

        if (gestureDirection > 0) {
          // El gesto fue positivo, el regreso debe ser negativo.
          if (gestureAngle <= RETURN_ANGLE && rawY < RETURN_SPEED) {
            returned = true;
          }
        } else {
          // El gesto fue negativo, el regreso debe ser positivo.
          if (gestureAngle <= RETURN_ANGLE && rawY > -RETURN_SPEED) {
            returned = true;
          }
        }

        if (returned) {

          if (gestureDirection > 0)
            mouseOutput.action = LEFT_RELEASE;
          else
            mouseOutput.action = RIGHT_RELEASE;


          gestureState = IDLE;
        }

        break;
    }

    float activeX = 0, activeY = 0;

    bool allowMovement = (gestureState == IDLE);

    // Si el botón lleva mantenido suficiente tiempo,
    // permitimos mover el mouse aunque siga presionado.
    if (gestureState == WAIT_RETURN && millis() - buttonHoldStartTime >= ENABLE_MOVEMENT_AFTER) {
      allowMovement = true;
    }

    if (allowMovement) {
      activeX = rawZ;
      activeY = rawX;
    }

    float velocity = sqrt(activeX * activeX + activeY * activeY);
    float sensitivity = MIN_SENSITIVITY;
    if (velocity > 0.1) {
      sensitivity = mapFloat(velocity, 0, ACCEL_THRESHOLD,
                             MIN_SENSITIVITY, MAX_SENSITIVITY);
      if (sensitivity > MAX_SENSITIVITY) sensitivity = MAX_SENSITIVITY;
    }

    float targetMoveX = activeX * sensitivity;
    float targetMoveY = activeY * sensitivity;

    smoothX = (SMOOTHING_ALPHA * targetMoveX) + ((1.0 - SMOOTHING_ALPHA) * smoothX);
    smoothY = (SMOOTHING_ALPHA * targetMoveY) + ((1.0 - SMOOTHING_ALPHA) * smoothY);

    int finalX = (int)smoothX;
    int finalY = (int)smoothY;

    if (INVERT_X) finalX = -finalX;
    if (INVERT_Y) finalY = -finalY;

    mouseOutput.moveX = finalX;
    mouseOutput.moveY = finalY;

    //vTaskDelay(pdMS_TO_TICKS(10));
    vTaskDelayUntil( &xNextWakeTime, xPeriod);
  
  }
}


void sendTask(void *pvParameters) {

    TickType_t xNextWakeTime  = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(10);

  while (true) {
    if (!bleMouse.isConnected()) {
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }

    if (mouseOutput.moveX != 0 || mouseOutput.moveY != 0) {
      bleMouse.move(
        mouseOutput.moveX,
        mouseOutput.moveY);
    }

    switch (mouseOutput.action) {

      case LEFT_PRESS:
        bleMouse.press(MOUSE_LEFT);
        mouseOutput.action = NONE;
        break;

      case LEFT_RELEASE:
        bleMouse.release(MOUSE_LEFT);
        mouseOutput.action = NONE;
        break;

      case RIGHT_PRESS:
        bleMouse.press(MOUSE_RIGHT);
        mouseOutput.action = NONE;
        break;

      case RIGHT_RELEASE:
        bleMouse.release(MOUSE_RIGHT);
        mouseOutput.action = NONE;
        break;

      case NONE:
        break;
    }

    //vTaskDelay(pdMS_TO_TICKS(10));
    vTaskDelayUntil( &xNextWakeTime, xPeriod);

  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);

  if (!mpu.begin()) {
    Serial.println("MPU6050 not found!");
    while (1) delay(10);
  }

  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setGyroRange(MPU6050_RANGE_2000_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  Serial.println("Calibrating... Keep STILL.");
  delay(1000);

  calibrateGyro();

  bleMouse.begin();

  xTaskCreatePinnedToCore(
    dataCollectionTask,
    "DataCollectionTask",
    2048,
    NULL,
    1,
    NULL,
    1);

  xTaskCreatePinnedToCore(
    processingTask,
    "ProcessingTask",
    4096,
    NULL,
    1,
    NULL,
    1);

  xTaskCreatePinnedToCore(
    sendTask,
    "SendTask",
    4096,
    NULL,
    1,
    NULL,
    1);
}


void loop() {
}