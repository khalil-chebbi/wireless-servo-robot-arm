#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>

// ---------------- RADIO ----------------
RF24 radio(9, 10); // CE, CSN
const byte address[6] = "ARM01";

// ---------------- CONSTANTS ----------------
#define DEADZONE 40
#define MAX_SPEED 100

// Buttons (INPUT_PULLUP)
#define joyLeftB     3
#define joyRightB    2

// Joysticks
#define JOY_Left_Y   A0
#define JOY_Left_X   A1
#define JOY_Right_Y  A4
#define JOY_Right_X  A5

// ---------------- DATA STRUCTURES ----------------
struct ControlPacket {
  int8_t vx;
  int8_t vy;
  int8_t vz;
  int8_t wrist;
  int8_t end_angle;
  bool mode;
  bool grip;
};

ControlPacket packet;


// ---------------- HELPERS ----------------
void counter_angle_check(int8_t &counter) {
  counter++;
  if (counter > 2) counter = 0;
}

// ---------------- SETUP ----------------
void setup() {
  Serial.begin(9600);

  pinMode(joyLeftB, INPUT_PULLUP);
  pinMode(joyRightB, INPUT_PULLUP);

  if (!radio.begin()) {
    Serial.println("NRF24 NOT detected");
    while (1);
  }

  radio.setPALevel(RF24_PA_LOW);
  radio.setDataRate(RF24_250KBPS);
  radio.setChannel(108);
  radio.openWritingPipe(address);
  radio.stopListening();

  Serial.println("Controller Transmitter Ready");
}

// ---------------- LOOP ----------------
void loop() {

  // -------- READ JOYSTICKS --------
  int rawLX = analogRead(JOY_Left_X);
  int rawLY = analogRead(JOY_Left_Y);
  int rawRX = analogRead(JOY_Right_X);
  int rawRY = analogRead(JOY_Right_Y);

  // Center around 0 and invert Y axes
  int jlx = rawLX - 512;
  int jly = 512 - rawLY;
  int jrx = rawRX - 512;
  int jry = 512 - rawRY;

  // Deadzone
  if (abs(jlx) < DEADZONE) jlx = 0;
  if (abs(jly) < DEADZONE) jly = 0;
  if (abs(jrx) < DEADZONE) jrx = 0;
  if (abs(jry) < DEADZONE) jry = 0;

  // -------- LEFT JOYSTICK: XY VECTOR --------
  float magnitude = sqrt(jlx * jlx + jly * jly);
  packet.vx = 0;
  packet.vy = 0;

  if (magnitude > 0) {
    float dx = jlx / magnitude;
    float dy = jly / magnitude;
    float speed = map(magnitude, 0, 512, 0, MAX_SPEED);

    packet.vx = dx * speed;
    packet.vy = dy * speed;
  }

  // -------- RIGHT JOYSTICK: ONE AXIS ONLY --------
  // whichever axis is stronger wins
  if (abs(jrx) > abs(jry)) {
    packet.vz = map(jrx, -512, 512, -MAX_SPEED, MAX_SPEED);
    packet.wrist = 0;
  } else {
    packet.vz = 0;
    packet.wrist = map(jry, -512, 512, -MAX_SPEED, MAX_SPEED);
  }

  // -------- END ANGLE BUTTON --------
  static int8_t endAngle = 0;
  static bool lastRightB = HIGH;

  if (lastRightB == HIGH && digitalRead(joyRightB) == LOW) {
    counter_angle_check(endAngle);
  }
  lastRightB = digitalRead(joyRightB);
  packet.end_angle = endAngle;

  // -------- TOGGLE BUTTONS --------
  static bool lastLeftB = HIGH;
  static bool gripState = false;
  static bool modeState = false;

  if (lastLeftB == HIGH && digitalRead(joyLeftB) == LOW) {
    gripState = !gripState;
  }
  lastLeftB = digitalRead(joyLeftB);

  packet.grip = gripState;
  packet.mode = modeState;

  

  radio.write(&packet, sizeof(packet));

  // -------- DEBUG OUTPUT --------
  Serial.print("VX: "); Serial.print(packet.vx);
  Serial.print(" VY: "); Serial.print(packet.vy);
  Serial.print(" VZ: "); Serial.print(packet.vz);
  Serial.print(" Wrist: "); Serial.print(packet.wrist);
  Serial.print(" EndAngle: "); Serial.print(packet.end_angle);
  Serial.print(" Grip: "); Serial.print(packet.grip);
  Serial.print(" Mode: "); Serial.println(packet.mode);

  delay(20);
}
