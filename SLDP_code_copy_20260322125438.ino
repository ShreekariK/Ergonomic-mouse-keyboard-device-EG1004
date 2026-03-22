#include <Wire.h>
#include <Mouse.h>
#include <Keyboard.h>
#include <SPI.h>
#include <math.h>








// ------------------ MPU6050 / MOUSE ------------------








const int MPU_addr = 0x68;








// Raw sensor readings
int16_t AcX, AcY, AcZ, Tmp, GyX, GyY, GyZ;








// Offsets from calibration
float accX_offset = 0, accY_offset = 0, accZ_offset = 0;
float gyroX_offset = 0, gyroY_offset = 0, gyroZ_offset = 0;








float pitch = 0, roll = 0;
float alpha = 0.96;
float dt = 0.01; // 100 Hz loop








float sensitivity = 2.0; // cursor speed factor
float deadzone = 1.7;    // ignore small changes








// ------------------ KEYBOARD & JOYSTICK ------------------








// Flick buttons (6)
const int flickPins[6] = {4, 5, 6, 7, 8, 9}; // physical buttons








// Mouse click buttons
const int leftClickPin  = 0;
const int rightClickPin = 1;








// Auxiliary buttons
const int auxDelete = 10;   // Backspace
const int auxEnter  = 11;   // Enter key
const int auxEsc    = 12;   // Escape key








// Joystick
const int joyX = A0;
const int joyY = A1;
const int joyButton = 13; // Joystick press → SPACE








// Debounce
unsigned long debounceDelay = 200;
unsigned long lastKeyTime = 0;








// Flick mapping
struct FlickKeyMap {
  char center;
  char up;
  char down;
  char left;
  char right;
};








// Correct key mapping
FlickKeyMap flickMap[6] = {
  {'A', 'B', 'D', 'E', 'C'},
  {'F', 'G', 'I', 'J', 'H'},
  {'K', 'L', 'N', 'O', 'M'},
  {'U', 'V', 'X', 'Y', 'W'},
  {'P', 'Q', 'S', 'T', 'R'},
  {'Z', '.', '?', '!', ','}
};








// ------------------ SETUP ------------------








void setup() {
  Wire.begin();
  Serial.begin(115200);
  Mouse.begin();
  Keyboard.begin();








  // Wake up MPU6050
  Wire.beginTransmission(MPU_addr);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);
  delay(1000);








  // Calibrate MPU
  Serial.println("Calibrating... keep the sensor still.");
  calibrateSensor(3000);
  Serial.println("Calibration done!");
  delay(500);








  // Pins
  for (int i = 0; i < 6; i++) pinMode(flickPins[i], INPUT_PULLUP);
  pinMode(leftClickPin, INPUT_PULLUP);
  pinMode(rightClickPin, INPUT_PULLUP);
  pinMode(auxDelete, INPUT_PULLUP);
  pinMode(auxEnter, INPUT_PULLUP);
  pinMode(auxEsc, INPUT_PULLUP);
  pinMode(joyButton, INPUT_PULLUP);
}








// ------------------ LOOP ------------------








void loop() {
  unsigned long now = millis();








  // --- MPU6050 / MOUSE ---
  readSensor();








  float ax = AcX / 16384.0 - accX_offset;
  float ay = AcY / 16384.0 - accY_offset;
  float az = AcZ / 16384.0 - accZ_offset;








  float gx = GyX / 131.0 - gyroX_offset;
  float gy = GyY / 131.0 - gyroY_offset;








  float pitchAcc = atan2(ay, sqrt(ax * ax + az * az)) * 180 / PI;
  float rollAcc  = atan2(-ax, az) * 180 / PI;








  pitch = alpha * (pitch + gy * dt) + (1 - alpha) * pitchAcc;
  roll  = alpha * (roll + gx * dt) + (1 - alpha) * rollAcc;








  int moveX = 0, moveY = 0;
  if (abs(roll) > deadzone) moveX = -roll * sensitivity;
  if (abs(pitch) > deadzone) moveY = -pitch * sensitivity;








  Mouse.move(moveX, moveY);








  // --- KEYBOARD / JOYSTICK ---
  int dir = getJoystickDirection();








  // Joystick press → SPACE
  if (!digitalRead(joyButton) && (now - lastKeyTime > debounceDelay)) {
    Keyboard.write(' ');
    lastKeyTime = now;
  }








  // Flick buttons
  for (int i = 0; i < 6; i++) {
    if (!digitalRead(flickPins[i]) && (now - lastKeyTime > debounceDelay)) {
      char keyToSend;
      switch (dir) {
        case 1: keyToSend = flickMap[i].right; break;
        case 2: keyToSend = flickMap[i].left;  break;
        case 3: keyToSend = flickMap[i].up;    break;
        case 4: keyToSend = flickMap[i].down;  break;
        default: keyToSend = flickMap[i].center; break;
      }
      Keyboard.write(keyToSend);
      lastKeyTime = now;
    }
  }








  // Auxiliary buttons
  if (!digitalRead(auxDelete) && (now - lastKeyTime > debounceDelay)) {
    Keyboard.write(KEY_BACKSPACE);
    lastKeyTime = now;
  }
  if (!digitalRead(auxEnter) && (now - lastKeyTime > debounceDelay)) {
    Keyboard.write(KEY_RETURN);
    lastKeyTime = now;
  }
  if (!digitalRead(auxEsc) && (now - lastKeyTime > debounceDelay)) {
    Keyboard.write(KEY_ESC);
    lastKeyTime = now;
  }








  // Mouse clicks
  if (!digitalRead(leftClickPin) && (now - lastKeyTime > debounceDelay)) {
    Mouse.click(MOUSE_LEFT);
    lastKeyTime = now;
  }
  if (!digitalRead(rightClickPin) && (now - lastKeyTime > debounceDelay)) {
    Mouse.click(MOUSE_RIGHT);
    lastKeyTime = now;
  }








  delay(10);
}








// ------------------ HELPER FUNCTIONS ------------------








int getJoystickDirection() {
  int x = analogRead(joyX);
  int y = analogRead(joyY);
  if (x > 800) return 1; // right
  if (x < 200) return 2; // left
  if (y > 800) return 3; // up
  if (y < 200) return 4; // down
  return 0;
}








void readSensor() {
  Wire.beginTransmission(MPU_addr);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_addr, 14, true);








  AcX = Wire.read() << 8 | Wire.read();
  AcY = Wire.read() << 8 | Wire.read();
  AcZ = Wire.read() << 8 | Wire.read();
  Tmp = Wire.read() << 8 | Wire.read();
  GyX = Wire.read() << 8 | Wire.read();
  GyY = Wire.read() << 8 | Wire.read();
  GyZ = Wire.read() << 8 | Wire.read();
}
       






void calibrateSensor(int samples) {
  long accX_sum = 0, accY_sum = 0, accZ_sum = 0;
  long gyroX_sum = 0, gyroY_sum = 0, gyroZ_sum = 0;








  for (int i = 0; i < samples; i++) {
    readSensor();
    accX_sum += AcX;
    accY_sum += AcY;
    accZ_sum += AcZ;
    gyroX_sum += GyX;
    gyroY_sum += GyY;
    gyroZ_sum += GyZ;
    delay(2);
  }








  accX_offset = (accX_sum / (float)samples) / 16384.0;
  accY_offset = (accY_sum / (float)samples) / 16384.0;
  accZ_offset = (accZ_sum / (float)samples) / 16384.0 - 1.0;








  gyroX_offset = (gyroX_sum / (float)samples) / 131.0;
  gyroY_offset = (gyroY_sum / (float)samples) / 131.0;
  gyroZ_offset = (gyroZ_sum / (float)samples) / 131.0;
}



