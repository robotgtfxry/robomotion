#pragma once
#include "StsBus.h"
#include "config.h"

// Robot = zbiór stawów opisanych w config.h. Pracuje w stopniach.
class Robot {
 public:
  explicit Robot(StsBus& bus) : bus_(bus) {}

  void begin();     // sprawdza, które serwa odpowiadają
  void refresh();   // ponowne sprawdzenie

  int  count() const { return JOINT_COUNT; }
  const JointConfig& joint(int i) const { return JOINTS[i]; }
  int  find(const char* name) const;  // -1 jeśli brak
  bool online(int i) const { return online_[i]; }
  int  onlineCount() const;

  float   clamp(int i, float deg) const;
  int16_t toRaw(int i, float deg) const;
  float   toDeg(int i, int raw) const;

  void write(const float* deg);  // wszystkie stawy jednym pakietem
  bool read(float* deg);         // czyta enkodery; przy błędzie zostawia starą wartość
  int  readRaw(int i) { return bus_.readPosition(JOINTS[i].id); }

  void torque(bool on, uint32_t mask = 0xFFFFFFFFu);  // mask = które stawy (bit i = staw i)
  bool torqueOn() const { return torque_; }

  StsBus& bus() { return bus_; }

 private:
  StsBus& bus_;
  bool online_[MAX_JOINTS] = {};
  bool torque_ = false;
};
