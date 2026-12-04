#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <cmath>

struct ControlPacket {
  int8_t vx;
  int8_t vy;
  int8_t vz;
  int8_t wrist;
  int8_t end_angle;
  uint8_t mode;     // 0 car, 1 arm, 2 save, 3 play
  int8_t grip;
  int8_t action;    // 0 none, 1 save, 2 clear
};

class Robot
{
private:
  enum : uint8_t {
    MODE_CAR  = 0,
    MODE_ARM  = 1,
    MODE_SAVE = 2,
    MODE_PLAY = 3
  };

  enum : int8_t {
    ACTION_NONE  = 0,
    ACTION_SAVE  = 1,
    ACTION_CLEAR = 2
  };

  struct SavedMove {
    float px;
    float py;
    float pz;
    int8_t end_angle;
    float wristDeg;
    float gripDeg;
  };

  static constexpr uint8_t MAX_MOVES = 15;
  SavedMove savedMoves[MAX_MOVES];
  uint8_t savedCount = 0;
  uint8_t playIndex = 0;

  // ---------------- Radio ----------------
  static constexpr uint8_t RF_CE  = 9;
  static constexpr uint8_t RF_CSN = 10;

  RF24 radio{RF_CE, RF_CSN};
  const byte address[6] = "ARM01";
  ControlPacket packet{};

  // ---------------- PWM ----------------
  Adafruit_PWMServoDriver pwm{0x40};

  // ---------------- Geometry ----------------
  static constexpr uint8_t JOINTS = 4;

  const float L0x = 14.0f;
  const float L0z = 36.0f;
  const float L1  = 120.0f;
  const float L2  = 120.0f;
  const float L3  = 100.0f;

  // ---------------- Safety ----------------
  const float GROUND_Z = -40.0f;
  const float BODY_Y_HALF = 75.0f;
  const float BODY_X_MAX  = 60.0f;

  // ---------------- State ----------------
  float px_cmd = 0.0f;
  float py_cmd = 0.0f;
  float pz_cmd = 0.0f;

  float px = 0.0f;
  float py = 0.0f;
  float pz = 0.0f;

  float t1 = 0.0f;
  float t2 = 0.0f;
  float t3 = 0.0f;
  float t4 = 0.0f;
  float phi = 0.0f;

  float wristServoDeg = 90.0f;
  float gripServoDeg  = 90.0f;

  bool elbow_up = true;

  uint8_t lastMode = MODE_ARM;
  int8_t lastAction = ACTION_NONE;

  // ---------------- Time-based replay tuning ----------------
  const float PLAY_SPEED_MM_S = 80.0f;
  const float PLAY_SPEED_WRIST_DEG_S = 90.0f;
  const float PLAY_SPEED_GRIP_DEG_S  = 120.0f;

  uint32_t lastPlayMs = 0;

  // ---------------- Servo config ----------------
  uint8_t servo_offs[JOINTS] = {102, 60, 90, 90};

  uint16_t servoMax_ticks[JOINTS] = {650, 650, 650, 550};
  uint16_t servoMin_ticks[JOINTS] = { 80,  80,  80, 120};

  uint16_t servoMax_ang[JOINTS] = {225, 225, 225, 180};
  uint16_t servoMin_ang = 0;

  static constexpr uint8_t wrist_zero = 90;
  static constexpr uint8_t gripper_open = 180;
  static constexpr uint8_t gripper_closed = 90;

  int8_t phis_math[3] = {0, -45, -90};
  int16_t home_config[JOINTS] = {0, 110, -100, -55};

  struct ClampPointResult {
    float px, py, pz;
    bool hit_body;
  };

  struct ClampTargetResult {
    float px, py, pz;
    float wx, wy, wz;
    bool clamped_workspace;
    bool hit_ground;
    bool hit_body;
  };

  void radioSetup()
  {
    if (!radio.begin())
    {
      Serial.println("NRF24 not detected!");
      while (1) {}
    }

    radio.setPALevel(RF24_PA_LOW);
    radio.setDataRate(RF24_250KBPS);
    radio.setChannel(108);
    radio.openReadingPipe(0, address);
    radio.startListening();

    Serial.println("Receiver Ready!");
    Serial.print("Packet size = ");
    Serial.println(sizeof(ControlPacket));
  }

  void pwmSetup()
  {
    Wire.begin();
    pwm.begin();
    pwm.setPWMFreq(50);
    delay(10);
  }

  bool readInput()
  {
    if (!radio.available()) return false;

    while (radio.available())
    {
      radio.read(&packet, sizeof(packet));
    }
    return true;
  }

  float deg2rad(float deg) { return deg * (float)M_PI / 180.0f; }
  float rad2deg(float rad) { return rad * 180.0f / (float)M_PI; }

  float clampf(float v, float lo, float hi)
  {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
  }

  int clampi(int v, int lo, int hi)
  {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
  }

  float computeReplayDt()
  {
    uint32_t now = millis();

    if (lastPlayMs == 0)
    {
      lastPlayMs = now;
      return 0.02f;
    }

    float dt = (now - lastPlayMs) * 0.001f;
    lastPlayMs = now;

    return clampf(dt, 0.001f, 0.05f);
  }

  int deg2ticks(float angle, uint8_t ch)
  {
    angle = clampf(angle, (float)servoMin_ang, (float)servoMax_ang[ch]);

    float t = (angle - (float)servoMin_ang) / (float)(servoMax_ang[ch] - servoMin_ang);
    float ticksF = (float)servoMin_ticks[ch] + t * (float)(servoMax_ticks[ch] - servoMin_ticks[ch]);

    int ticks = (int)(ticksF + 0.5f);
    return clampi(ticks, servoMin_ticks[ch], servoMax_ticks[ch]);
  }

  float math2servo(float math_deg, float off, int sign)
  {
    return off + sign * math_deg;
  }

  float endAngleToPhi(int8_t ea)
  {
    if (ea < 0) ea = 0;
    if (ea > 2) ea = 2;
    return deg2rad((float)phis_math[ea]);
  }

  float gripInputToDeg(int8_t grip)
  {
    float grip01 = ((float)grip + 100.0f) * 0.5f / 100.0f;
    float gripDeg = gripper_closed + grip01 * (gripper_open - gripper_closed);
    return clampf(gripDeg, (float)gripper_closed, (float)gripper_open);
  }

  float moveToward1D(float current, float target, float maxStep)
  {
    float err = target - current;
    if (fabsf(err) <= maxStep) return target;
    return current + (err > 0.0f ? maxStep : -maxStep);
  }

  void moveTowardXYZ(float& x, float& y, float& z,
                     float tx, float ty, float tz, float maxStep)
  {
    float dx = tx - x;
    float dy = ty - y;
    float dz = tz - z;

    float dist = sqrtf(dx * dx + dy * dy + dz * dz);

    if (dist <= maxStep || dist < 1e-6f)
    {
      x = tx;
      y = ty;
      z = tz;
      return;
    }

    float s = maxStep / dist;
    x += dx * s;
    y += dy * s;
    z += dz * s;
  }

  void calcPosition(float& out_px, float& out_py, float& out_pz)
  {
    float a23  = t2 + t3;
    float a234 = t2 + t3 + t4;

    float r = L0x
            + L1 * cosf(t2)
            + L2 * cosf(a23)
            + L3 * cosf(a234);

    out_px = r * cosf(t1);
    out_py = r * sinf(t1);
    out_pz = L0z
           + L1 * sinf(t2)
           + L2 * sinf(a23)
           + L3 * sinf(a234);
  }

  void eeToWrist(float px_in, float py_in, float pz_in, float phi_in,
                 float& wx, float& wy, float& wz)
  {
    float th1 = atan2f(py_in, px_in);
    wx = px_in - L3 * cosf(phi_in) * cosf(th1);
    wy = py_in - L3 * cosf(phi_in) * sinf(th1);
    wz = pz_in - L3 * sinf(phi_in);
  }

  bool insideBodyFootprintXY(float x, float y)
  {
    return (0.0f <= x && x <= BODY_X_MAX) &&
           (-BODY_Y_HALF <= y && y <= BODY_Y_HALF);
  }

  bool insideBodyVolume(float x, float y, float z)
  {
    return insideBodyFootprintXY(x, y) &&
           (GROUND_Z <= z && z <= 0.0f);
  }

  ClampPointResult clampPointToBodyLimits(float px_in, float py_in, float pz_in)
  {
    bool hit_body = false;

    if (px_in < 0.0f)
    {
      px_in = 0.0f;
      hit_body = true;
    }

    if (insideBodyVolume(px_in, py_in, pz_in))
    {
      hit_body = true;

      float d_x0 = fabsf(px_in - 0.0f);
      float d_x1 = fabsf(BODY_X_MAX - px_in);
      float d_y0 = fabsf(py_in + BODY_Y_HALF);
      float d_y1 = fabsf(BODY_Y_HALF - py_in);
      float d_z  = fabsf(0.0f - pz_in);

      float dmin = d_x0;
      uint8_t which = 0;

      if (d_x1 < dmin) { dmin = d_x1; which = 1; }
      if (d_y0 < dmin) { dmin = d_y0; which = 2; }
      if (d_y1 < dmin) { dmin = d_y1; which = 3; }
      if (d_z  < dmin) { dmin = d_z;  which = 4; }

      switch (which)
      {
        case 0: px_in = 0.0f; break;
        case 1: px_in = BODY_X_MAX; break;
        case 2: py_in = -BODY_Y_HALF; break;
        case 3: py_in =  BODY_Y_HALF; break;
        default: pz_in = 0.0f; break;
      }
    }

    return {px_in, py_in, pz_in, hit_body};
  }

  ClampTargetResult clampTarget(float px_des, float py_des, float pz_des, float phi_in)
  {
    const float OUTER_R = L1 + L2;
    const float INNER_R = fabsf(L1 - L2);

    if (px_des < 0.0f)
      px_des = 0.0f;

    ClampPointResult body1 = clampPointToBodyLimits(px_des, py_des, pz_des);
    px_des = body1.px;
    py_des = body1.py;
    pz_des = body1.pz;

    float pz_des_ground = fmaxf(pz_des, GROUND_Z);
    bool hit_ground = (pz_des_ground != pz_des);

    float th1 = atan2f(py_des, px_des);

    float wx_des, wy_des, wz_des;
    eeToWrist(px_des, py_des, pz_des_ground, phi_in, wx_des, wy_des, wz_des);

    float rho_w_des = sqrtf(wx_des * wx_des + wy_des * wy_des);
    float rw = rho_w_des - L0x;
    float zw = wz_des - L0z;

    float d = sqrtf(rw * rw + zw * zw);
    bool clamped_workspace = false;

    if (d > OUTER_R)
    {
      float scale = OUTER_R / d;
      rw *= scale;
      zw *= scale;
      clamped_workspace = true;
    }
    else if (d < INNER_R)
    {
      if (d < 1e-9f)
      {
        rw = INNER_R;
        zw = 0.0f;
      }
      else
      {
        float scale = INNER_R / d;
        rw *= scale;
        zw *= scale;
      }
      clamped_workspace = true;
    }

    float rho_w = L0x + rw;
    float z_w   = L0z + zw;

    float wx = rho_w * cosf(th1);
    float wy = rho_w * sinf(th1);
    float wz = z_w;

    float rho_ee = rho_w + L3 * cosf(phi_in);
    float z_ee   = z_w   + L3 * sinf(phi_in);

    float px_out = rho_ee * cosf(th1);
    float py_out = rho_ee * sinf(th1);
    float pz_out = z_ee;

    if (px_out < 0.0f)
      px_out = 0.0f;

    if (pz_out < GROUND_Z)
    {
      pz_out = GROUND_Z;
      hit_ground = true;
    }

    ClampPointResult body2 = clampPointToBodyLimits(px_out, py_out, pz_out);
    px_out = body2.px;
    py_out = body2.py;
    pz_out = body2.pz;

    bool hit_body = body1.hit_body || body2.hit_body;

    eeToWrist(px_out, py_out, pz_out, phi_in, wx, wy, wz);

    return {px_out, py_out, pz_out, wx, wy, wz, clamped_workspace, hit_ground, hit_body};
  }

  void updateManualTarget()
  {
    const float STEP_XY = 3.0f;
    const float STEP_Z  = 3.0f;
    const float STEP_WRIST = 4.0f;

    px_cmd += ((float)packet.vy / 100.0f) * STEP_XY;
    py_cmd -= ((float)packet.vx / 100.0f) * STEP_XY;
    pz_cmd += ((float)packet.vz / 100.0f) * STEP_Z;

    phi = endAngleToPhi(packet.end_angle);

    wristServoDeg += ((float)packet.wrist / 100.0f) * STEP_WRIST;
    wristServoDeg = clampf(wristServoDeg, 0.0f, 180.0f);

    gripServoDeg = gripInputToDeg(packet.grip);
  }

  void writeAuxServos()
  {
    pwm.setPWM(4, 0, deg2ticks(wristServoDeg, 3));
    pwm.setPWM(5, 0, deg2ticks(gripServoDeg, 3));
  }

  bool solveIK(float target_x, float target_y, float target_z, float target_phi,
               float& out_t1, float& out_t2, float& out_t3, float& out_t4)
  {
    float th1 = atan2f(target_y, target_x);
    float rho = sqrtf(target_x * target_x + target_y * target_y);

    float rw = (rho - L0x) - L3 * cosf(target_phi);
    float zw = (target_z - L0z) - L3 * sinf(target_phi);

    float den = 2.0f * L1 * L2;
    if (fabsf(den) < 1e-6f) return false;

    float D = (rw * rw + zw * zw - L1 * L1 - L2 * L2) / den;
    if (D < -1.0f || D > 1.0f) return false;

    float s3 = sqrtf(fmaxf(0.0f, 1.0f - D * D));

    float th3 = elbow_up ? atan2f(-s3, D) : atan2f(+s3, D);
    float th2 = atan2f(zw, rw) - atan2f(L2 * sinf(th3), L1 + L2 * cosf(th3));
    float th4 = target_phi - th2 - th3;

    out_t1 = th1;
    out_t2 = th2;
    out_t3 = th3;
    out_t4 = th4;
    return true;
  }

  void writeJointServos(float jt1, float jt2, float jt3, float jt4)
  {
    float t1_deg = rad2deg(jt1);
    float t2_deg = rad2deg(jt2);
    float t3_deg = rad2deg(jt3);
    float t4_deg = rad2deg(jt4);

    float s0 = math2servo(t1_deg, servo_offs[0], +1);
    float s1 = math2servo(t2_deg, servo_offs[1], +1);
    float s2 = math2servo(t3_deg, servo_offs[2], -1);
    float s3 = math2servo(t4_deg, servo_offs[3], +1);

    pwm.setPWM(0, 0, deg2ticks(s0, 0));
    pwm.setPWM(1, 0, deg2ticks(s1, 1));
    pwm.setPWM(2, 0, deg2ticks(s2, 2));
    pwm.setPWM(3, 0, deg2ticks(s3, 3));
  }

  bool solveAndWrite(const ClampTargetResult& target)
  {
    float nt1, nt2, nt3, nt4;
    if (!solveIK(target.px, target.py, target.pz, phi, nt1, nt2, nt3, nt4))
    {
      Serial.println("IK FAILED");
      return false;
    }

    t1 = nt1;
    t2 = nt2;
    t3 = nt3;
    t4 = nt4;

    writeJointServos(t1, t2, t3, t4);
    writeAuxServos();
    return true;
  }

  void performSaveWarning()
  {
    pwm.setPWM(5, 0, deg2ticks(gripper_closed, 3));
    delay(250);
    pwm.setPWM(5, 0, deg2ticks(gripper_open, 3));
    delay(250);
    pwm.setPWM(5, 0, deg2ticks((int)gripServoDeg, 3));
    delay(150);
  }

  void clearSequence()
  {
    savedCount = 0;
    playIndex = 0;
    Serial.println("Sequence cleared");
  }

  void saveCurrentMove()
  {
    if (savedCount >= MAX_MOVES)
    {
      Serial.println("Sequence full");
      return;
    }

    savedMoves[savedCount].px = px;
    savedMoves[savedCount].py = py;
    savedMoves[savedCount].pz = pz;
    savedMoves[savedCount].end_angle = packet.end_angle;
    savedMoves[savedCount].wristDeg = wristServoDeg;
    savedMoves[savedCount].gripDeg = gripServoDeg;

    savedCount++;
    Serial.print("Saved move count = ");
    Serial.println(savedCount);
  }

  void startPlayMode()
  {
    if (savedCount == 0)
    {
      Serial.println("No saved moves");
      return;
    }

    playIndex = 0;
    lastPlayMs = millis();
    Serial.println("Play mode started");
  }

  void updatePlayMode()
  {
    if (savedCount == 0) return;

    float dt = computeReplayDt();

    SavedMove& m = savedMoves[playIndex];

    moveTowardXYZ(
      px_cmd, py_cmd, pz_cmd,
      m.px, m.py, m.pz,
      PLAY_SPEED_MM_S * dt
    );

    wristServoDeg = moveToward1D(
      wristServoDeg, m.wristDeg,
      PLAY_SPEED_WRIST_DEG_S * dt
    );

    gripServoDeg = moveToward1D(
      gripServoDeg, m.gripDeg,
      PLAY_SPEED_GRIP_DEG_S * dt
    );

    phi = endAngleToPhi(m.end_angle);

    ClampTargetResult target = clampTarget(px_cmd, py_cmd, pz_cmd, phi);

    px_cmd = target.px;
    py_cmd = target.py;
    pz_cmd = target.pz;

    px = target.px;
    py = target.py;
    pz = target.pz;

    if (!solveAndWrite(target)) return;

    float ex = m.px - px_cmd;
    float ey = m.py - py_cmd;
    float ez = m.pz - pz_cmd;
    float posErr = sqrtf(ex * ex + ey * ey + ez * ez);

    float wristErr = fabsf(m.wristDeg - wristServoDeg);
    float gripErr  = fabsf(m.gripDeg - gripServoDeg);

    bool reached = (posErr < 3.0f) && (wristErr < 2.0f) && (gripErr < 2.0f);

    if (reached)
    {
      playIndex++;
      if (playIndex >= savedCount) playIndex = 0;

      Serial.print("Next play index = ");
      Serial.println(playIndex);
    }
  }

  void handleModeTransition()
  {
    if (packet.mode != lastMode)
    {
      Serial.print("Mode changed to ");
      Serial.println(packet.mode);

      if (packet.mode == MODE_SAVE)
      {
        performSaveWarning();
      }

      if (packet.mode == MODE_PLAY)
      {
        startPlayMode();
      }

      if (packet.mode != MODE_PLAY)
      {
        lastPlayMs = 0;
      }

      lastMode = packet.mode;
    }
  }

  void handleActionPulse()
  {
    if (packet.action != lastAction)
    {
      if (packet.action == ACTION_SAVE && packet.mode == MODE_SAVE)
      {
        saveCurrentMove();
      }
      else if (packet.action == ACTION_CLEAR && packet.mode == MODE_SAVE)
      {
        clearSequence();
      }

      lastAction = packet.action;
    }

    if (packet.action == ACTION_NONE)
    {
      lastAction = ACTION_NONE;
    }
  }

public:
  void init()
  {
    Serial.begin(115200);
    radioSetup();
    pwmSetup();
    home();
  }

  void home()
  {
    float ang1 = math2servo(home_config[0], servo_offs[0], +1);
    float ang2 = math2servo(home_config[1], servo_offs[1], +1);
    float ang3 = math2servo(home_config[2], servo_offs[2], -1);
    float ang4 = math2servo(home_config[3], servo_offs[3], +1);

    pwm.setPWM(0, 0, deg2ticks(ang1, 0));
    delay(300);
    pwm.setPWM(1, 0, deg2ticks(ang2, 1));
    delay(300);
    pwm.setPWM(2, 0, deg2ticks(ang3, 2));
    delay(300);
    pwm.setPWM(3, 0, deg2ticks(ang4, 3));
    delay(300);

    wristServoDeg = wrist_zero;
    gripServoDeg = gripper_closed;

    pwm.setPWM(4, 0, deg2ticks(wrist_zero, 3));
    delay(200);
    pwm.setPWM(5, 0, deg2ticks(gripper_closed, 3));
    delay(200);

    t1 = deg2rad(home_config[0]);
    t2 = deg2rad(home_config[1]);
    t3 = deg2rad(home_config[2]);
    t4 = deg2rad(home_config[3]);

    calcPosition(px, py, pz);
    phi = t2 + t3 + t4;

    px_cmd = px;
    py_cmd = py;
    pz_cmd = pz;

    Serial.println("---- HOME DONE ----");
  }

  void update()
  {
    if (!readInput()) return;

    handleModeTransition();
    handleActionPulse();

    if (packet.mode == MODE_CAR)
      return;

    if (packet.mode == MODE_ARM || packet.mode == MODE_SAVE)
    {
      updateManualTarget();

      ClampTargetResult target = clampTarget(px_cmd, py_cmd, pz_cmd, phi);

      px_cmd = target.px;
      py_cmd = target.py;
      pz_cmd = target.pz;

      px = target.px;
      py = target.py;
      pz = target.pz;

      solveAndWrite(target);
    }
    else if (packet.mode == MODE_PLAY)
    {
      updatePlayMode();
    }
  }

  void setElbowUp(bool state)
  {
    elbow_up = state;
  }

  void toggleElbow()
  {
    elbow_up = !elbow_up;
  }
};