#include <Wire.h>
#include <Servo.h> // servo control

// ==========================================
// I2C SETTINGS
// ==========================================
#define MY_I2C_ADDRESS 0x08   // Must match ESP32 code!

// I2C Commands received from ESP32
#define CMD_GRAB    0x01
#define CMD_RELEASE 0x02
#define CMD_HOME    0x03

// I2C Responses sent back to ESP32
#define RESPONSE_DONE  0x01
#define RESPONSE_ERROR 0x02
#define RESPONSE_IDLE  0x00

// ==========================================
// SERVO PINS
// ==========================================
const int ServoBase_Pin     = 3;
const int ServoShoulder_Pin = 5;
const int ServoElbow_Pin    = 6;
const int ServoWrist_Pin    = 9;
const int ServoGripper_Pin  = 10;

// ==========================================
// ULTRASONIC PINS
// ==========================================
const int TRIG_PIN = 7;
const int ECHO_PIN = 8;

// ==========================================
// SERVO OBJECTS
// ==========================================
Servo ServoBase;
Servo ServoShoulder;
Servo ServoElbow;
Servo ServoWrist;
Servo ServoGripper;

// ==========================================
// SERVO POSITIONS
// Adjust to match your physical arm!
// ==========================================
// Home position
int homeBase      = 90;
int homeShoulder  = 45;
int homeElbow     = 45;
int homeWrist     = 90;
int homeGripper   = 0;    // open

// Extended toward object
int extBase       = 90;
int extShoulder   = 120;
int extElbow      = 110;
int extWrist      = 90;
int extGripper    = 0;    // open

// Grab position
int grabBase      = 90;
int grabShoulder  = 140;
int grabElbow     = 130;
int grabWrist     = 90;
int grabGripper   = 90;   // closed

// Place/drop position
int placeBase     = 0;
int placeShoulder = 100;
int placeElbow    = 90;
int placeWrist    = 90;
int placeGripper  = 0;    // open

// ==========================================
// STATE
// ==========================================
volatile byte receivedCmd  = 0x00;  // Command from ESP32
byte responseToESP32       = RESPONSE_IDLE;
bool commandPending        = false;

// Detection threshold
const float DETECT_DIST = 20.0;  // cm

// ==========================================
void setup() {
  // Attach servos
  ServoBase.attach(ServoBase_Pin);
  ServoShoulder.attach(ServoShoulder_Pin);
  ServoElbow.attach(ServoElbow_Pin);
  ServoWrist.attach(ServoWrist_Pin);
  ServoGripper.attach(ServoGripper_Pin);

  // Ultrasonic pins
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  // Start I2C as SLAVE
  Wire.begin(MY_I2C_ADDRESS);

  // Register callback functions
  Wire.onReceive(receiveFromESP32);  // Called when ESP32 sends
  Wire.onRequest(sendToESP32);       // Called when ESP32 asks

  Serial.begin(9600);

  // Go to home position
  moveToHome();
  Serial.println("Nano ARM ready");
}

// ==========================================
void loop() {
  // Process pending command from ESP32
  if (commandPending) {
    commandPending = false;

    switch (receivedCmd) {

      case CMD_GRAB:
        Serial.println("CMD: GRAB");
        responseToESP32 = RESPONSE_IDLE;  // busy
        doGrabSequence();
        responseToESP32 = RESPONSE_DONE;  // finished
        break;

      case CMD_RELEASE:
        Serial.println("CMD: RELEASE");
        responseToESP32 = RESPONSE_IDLE;
        doReleaseSequence();
        responseToESP32 = RESPONSE_DONE;
        break;

      case CMD_HOME:
        Serial.println("CMD: HOME");
        moveToHome();
        responseToESP32 = RESPONSE_DONE;
        break;

      default:
        Serial.println("Unknown command!");
        responseToESP32 = RESPONSE_ERROR;
        break;
    }
  }
}

// ==========================================
// I2C RECEIVE — called automatically
// when ESP32 sends a command
// ==========================================
void receiveFromESP32(int numBytes) {
  if (Wire.available()) {
    receivedCmd    = Wire.read();   // Read the command
    commandPending = true;          // Flag for loop() to process
  }
}

// ==========================================
// I2C SEND — called automatically
// when ESP32 requests a response
// ==========================================
void sendToESP32() {
  Wire.write(responseToESP32);    // Send status back
}

// ==========================================
// GRAB SEQUENCE
// ==========================================
void doGrabSequence() {
  Serial.println("Starting grab sequence...");

  // Step 1 — Check if object is in front
  float distance = getDistance();
  Serial.print("Object distance: ");
  Serial.println(distance);

  if (distance <= 0 || distance > DETECT_DIST) {
    Serial.println("No object detected!");
    responseToESP32 = RESPONSE_ERROR;
    return;
  }

  // Step 2 — Extend arm toward object
  Serial.println("Extending arm...");
  moveArm(extBase, extShoulder,
          extElbow, extWrist, extGripper);

  // Step 3 — Lower arm to grab level
  Serial.println("Lowering to grab...");
  slowServo(ServoShoulder, extShoulder, grabShoulder, 15);
  slowServo(ServoElbow,    extElbow,    grabElbow,    15);
  delay(300);

  // Step 4 — Close gripper slowly
  Serial.println("Closing gripper...");
  slowServo(ServoGripper, homeGripper, grabGripper, 10);
  delay(500);

  // Step 5 — Lift arm back up with object
  Serial.println("Lifting object...");
  slowServo(ServoShoulder, grabShoulder, extShoulder, 15);
  delay(300);

  Serial.println("Grab complete!");
}

// ==========================================
// RELEASE SEQUENCE
// ==========================================
void doReleaseSequence() {
  Serial.println("Starting release sequence...");

  // Step 1 — Rotate to drop zone
  Serial.println("Rotating to drop zone...");
  slowServo(ServoBase, grabBase, placeBase, 15);
  delay(300);

  // Step 2 — Lower arm to place position
  Serial.println("Lowering to place...");
  slowServo(ServoShoulder, extShoulder, placeShoulder, 15);
  slowServo(ServoElbow,    extElbow,    placeElbow,    15);
  delay(300);

  // Step 3 — Open gripper to release
  Serial.println("Opening gripper...");
  slowServo(ServoGripper, grabGripper, homeGripper, 10);
  delay(500);

  // Step 4 — Return to home
  Serial.println("Returning home...");
  moveToHome();

  Serial.println("Release complete!");
}

// ==========================================
// ULTRASONIC DISTANCE
// ==========================================
float getDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 30000);
  return duration * 0.034 / 2;
}

// ==========================================
// MOVE ALL SERVOS AT ONCE
// ==========================================
void moveArm(int base, int shoulder,
             int elbow, int wrist, int gripper) {
  ServoBase.write(base);
  ServoShoulder.write(shoulder);
  ServoElbow.write(elbow);
  ServoWrist.write(wrist);
  ServoGripper.write(gripper);
  delay(800);
}

// ==========================================
// MOVE ONE SERVO SLOWLY
// ==========================================
void slowServo(Servo &srv, int fromPos,
               int toPos, int speedDelay) {
  if (fromPos < toPos) {
    for (int pos = fromPos; pos <= toPos; pos++) {
      srv.write(pos);
      delay(speedDelay);
    }
  } else {
    for (int pos = fromPos; pos >= toPos; pos--) {
      srv.write(pos);
      delay(speedDelay);
    }
  }
}

// ==========================================
// MOVE ARM TO HOME
// ==========================================
void moveToHome() {
  moveArm(homeBase, homeShoulder,
          homeElbow, homeWrist, homeGripper);
}