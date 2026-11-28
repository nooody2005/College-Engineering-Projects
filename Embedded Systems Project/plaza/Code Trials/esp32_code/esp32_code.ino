#include "BluetoothSerial.h"
#include <Ultrasonic.h>
#include <Wire.h>              // I2C library


// it connects to the arduino through only 2 wires( SDA and SCL)


// ==========================================
// I2C SETTINGS
// ==========================================
#define NANO_I2C_ADDRESS 0x08  // Arduino Nano I2C address and must match
                                

// I2C Commands sent to Nano
#define CMD_GRAB    0x01       // grab
#define CMD_DROP 0x02       // release
#define CMD_HOME    0x03       // Tell Nano to go home?? and we don't need it here

// ==========================================
// PIN DEFINITIONS 
// ==========================================
const int UltraForward_t = 5;
const int UltraForward_e = 18;
const int UltraRear_t    = 19;
const int UltraRear_e    = 39;

const int MotorRFF = 25;
const int MotorRRF = 26;
const int MotorLFF = 27;
const int MotorLRF = 14;
const int MotorRFR = 32;
const int MotorRRR = 33;
const int MotorLFR = 22;
const int MotorLRR = 23;

Ultrasonic FrontS(UltraForward_t, UltraForward_e);
Ultrasonic RearS(UltraRear_t, UltraRear_e);
BluetoothSerial SerialBT;

char cmd = 'S';
bool armBusy = false;   // Is arm currently working?

enum STATE { AUTO, MANUAL };
STATE state = AUTO;

// ==========================================
void setup() {
  // Motor pins
  pinMode(MotorRFF, OUTPUT);
  pinMode(MotorRRF, OUTPUT);
  pinMode(MotorLFF, OUTPUT);
  pinMode(MotorLRF, OUTPUT);
  pinMode(MotorRFR, OUTPUT);
  pinMode(MotorRRR, OUTPUT);
  pinMode(MotorLFR, OUTPUT);
  pinMode(MotorLRR, OUTPUT);

  // Ultrasonic pins
  pinMode(UltraForward_t, OUTPUT);
  pinMode(UltraRear_t,    OUTPUT);
  pinMode(UltraForward_e, INPUT);
  pinMode(UltraRear_e,    INPUT);

  Serial.begin(115200);

  // Start I2C as MASTER(the one that starts conversation)
  //master has no address
  // ESP32 default I2C: SDA=GPIO21, SCL=GPIO22
  Wire.begin();
  Serial.println("I2C Master started");

  // Start Bluetooth
  SerialBT.begin("Maze_Robot");
  delay(2000);
  Serial.println("Robot Ready!");
}

// ==========================================
void loop() {

  // 1. Check for Nano response 
  checkNanoResponse();

  // 2. Read Bluetooth command
  if (SerialBT.available()) {
    cmd = SerialBT.read();

    // Toggle AUTO/MANUAL
    if (cmd == 'x' && !armBusy) {
      if (state == AUTO) {
        state = MANUAL;
        STOP_MOTOR();
      } else {
        state = AUTO;
      }
    }
  }

  // 3. State machine
  if (!armBusy) {
    if (state == AUTO) {
      autoNavigate();
    } else {
      handleBluetoothCommand();
    }
  }
  // If armBusy → freeze motors, wait for Nano to finish
}

// ==========================================
// AUTO NAVIGATION
// ==========================================
void autoNavigate() {
  int FDest = FrontS.read();
  delay(20);
  int LDest = RearS.read();
  delay(20);

  if (FDest < 15) {
    STOP_MOTOR();
    if (LDest < 30) {
      MOTOR_TURN_RIGHT();
    } else {
      MOTOR_TURN_LEFT();
    }
  } else {
    MOTOR_FORWARD();
  }
}

// ==========================================
// BLUETOOTH COMMAND HANDLER
// ==========================================
void arm_move() {
  STOP_MOTOR();      // Always stop motors first
  armBusy = true;    // Lock motor control

  if (cmd == 'G') {
    Serial.println("Sending GRAB to Nano...");
    sendToNano(CMD_GRAB);
  }

  if (cmd == 'D') {
    Serial.println("Sending RELEASE to Nano...");
    sendToNano(CMD_DROP);
  }
}

void handleBluetoothCommand() {
  switch (cmd) {
    case 'F': MOTOR_FORWARD();    break;
    case 'B': MOTOR_BACKWARD();   break;
    case 'L': MOTOR_TURN_LEFT();  break;
    case 'R': MOTOR_TURN_RIGHT(); break;
    case 'S': STOP_MOTOR();       break;
    case 'G':
    case 'D': arm_move();         break;
  }
}

// ==========================================
// I2C SEND COMMAND TO NANO
// ==========================================
void sendToNano(byte command) {
  Wire.beginTransmission(NANO_I2C_ADDRESS); // connects to nano using address
  Wire.write(command); // this sends the actual data to nano               
  byte error = Wire.endTransmission();

  if (error == 0) { // no errors
    Serial.println("Command sent to Nano OK");
  } else {
    Serial.print("I2C Error: ");
    Serial.println(error);
    // could be data too long
    //address not found
    //nano rejected transmission
    // prob wrong in connections
    armBusy = false;   // Release lock if failed
  }
}

// ==========================================
// CHECK IF NANO FINISHED
// ==========================================
void checkNanoResponse() {
  // Request 1 byte from Nano
  Wire.requestFrom(NANO_I2C_ADDRESS, 1); // asks nano to send back 1 byte

  if (Wire.available()) {
    byte response = Wire.read(); //because nano won't respond if its busy
//0x00 means it is busy
    if (response == 0x01) { 
      //DONE
      Serial.println("Nano finished! Resuming control.");
      armBusy = false;
      cmd = 'S';        // Reset command to Stop
    }

    if (response == 0x02) {
      // Nano says ERROR
      Serial.println("Nano reported error!");
      armBusy = false;
    }
  }
}

// ==========================================
// MOTOR FUNCTIONS (your existing code)
// ==========================================
void STOP_MOTOR() {
  digitalWrite(MotorRFF, LOW);
  digitalWrite(MotorRRF, LOW);
  digitalWrite(MotorLFF, LOW);
  digitalWrite(MotorLRF, LOW);
  digitalWrite(MotorRFR, LOW);
  digitalWrite(MotorRRR, LOW);
  digitalWrite(MotorLFR, LOW);
  digitalWrite(MotorLRR, LOW);
}

void MOTOR_FORWARD() {
  digitalWrite(MotorRFF, HIGH);
  digitalWrite(MotorRRF, LOW);
  digitalWrite(MotorLFF, HIGH);
  digitalWrite(MotorLRF, LOW);
  digitalWrite(MotorRFR, HIGH);
  digitalWrite(MotorRRR, LOW);
  digitalWrite(MotorLFR, HIGH);
  digitalWrite(MotorLRR, LOW);
}

void MOTOR_BACKWARD() {
  digitalWrite(MotorRFF, LOW);
  digitalWrite(MotorRRF, HIGH);
  digitalWrite(MotorLFF, LOW);
  digitalWrite(MotorLRF, HIGH);
  digitalWrite(MotorRFR, LOW);
  digitalWrite(MotorRRR, HIGH);
  digitalWrite(MotorLFR, LOW);
  digitalWrite(MotorLRR, HIGH);
}

void MOTOR_TURN_RIGHT() {
  digitalWrite(MotorRFF, LOW);
  digitalWrite(MotorRRF, HIGH);
  digitalWrite(MotorLFF, HIGH);
  digitalWrite(MotorLRF, LOW);
  digitalWrite(MotorRFR, LOW);
  digitalWrite(MotorRRR, HIGH);
  digitalWrite(MotorLFR, HIGH);
  digitalWrite(MotorLRR, LOW);
}

void MOTOR_TURN_LEFT() {
  digitalWrite(MotorRFF, HIGH);
  digitalWrite(MotorRRF, LOW);
  digitalWrite(MotorLFF, LOW);
  digitalWrite(MotorLRF, HIGH);
  digitalWrite(MotorRFR, HIGH);
  digitalWrite(MotorRRR, LOW);
  digitalWrite(MotorLFR, LOW);
  digitalWrite(MotorLRR, HIGH);
}