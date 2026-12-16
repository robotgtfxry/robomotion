#include "Robot.h"

void Robot::begin() {
  refresh();
  torque_ = true;
}

void Robot::refresh() {
  for (int i = 0; i < JOINT_COUNT; i++) online_[i] = bus_.ping(JOINTS[i].id);
}

int Robot::onlineCount() const {
  int n = 0;
  for (int i = 0; i < JOINT_COUNT; i++) n += online_[i];
  return n;
}

int Robot::find(const char* name) const {
  for (int i = 0; i < JOINT_COUNT; i++)
    if (strcasecmp(JOINTS[i].name, name) == 0) return i;
  return -1;
}

float Robot::clamp(int i, float deg) const {
  return constrain(deg, JOINTS[i].minDeg, JOINTS[i].maxDeg);
}

int16_t Robot::toRaw(int i, float deg) const {
  const JointConfig& j = JOINTS[i];
  long raw = lroundf(j.center + j.dir * clamp(i, deg) * STEPS_PER_DEG);
  return constrain(raw, 0L, 4095L);
}

float Robot::toDeg(int i, int raw) const {
  const JointConfig& j = JOINTS[i];
  return (raw - j.center) * j.dir / STEPS_PER_DEG;
}

void Robot::write(const float* deg) {
  uint8_t ids[MAX_JOINTS];
  int16_t pos[MAX_JOINTS];
  uint8_t n = 0;
  for (int i = 0; i < JOINT_COUNT; i++) {
    if (!online_[i]) continue;
    ids[n] = JOINTS[i].id;
    pos[n] = toRaw(i, deg[i]);
    n++;
  }
  if (n) bus_.syncWritePositions(ids, pos, n, SERVO_MAX_SPEED, 0);
}

bool Robot::read(float* deg) {
  bool ok = true;
  for (int i = 0; i < JOINT_COUNT; i++) {
    if (!online_[i]) continue;
    int raw = bus_.readPosition(JOINTS[i].id);
    if (raw == StsBus::POS_ERROR) {
      ok = false;
      continue;
    }
    deg[i] = toDeg(i, raw);
  }
  return ok;
}

void Robot::torque(bool on, uint32_t mask) {
  if (on) {
    // Najpierw ustaw cel = aktualna pozycja, żeby serwa nie skoczyły.
    float deg[MAX_JOINTS] = {};
    read(deg);
    write(deg);
  }
  for (int i = 0; i < JOINT_COUNT; i++)
    if (online_[i] && (mask & (1u << i))) bus_.setTorque(JOINTS[i].id, on);
  torque_ = on;
}
