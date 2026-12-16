#pragma once
#include <vector>
#include "Robot.h"

// Ruch = lista klatek kluczowych. Format tekstowy (linie lub średniki):
//
//   <czas_ms>  staw=stopnie  staw=stopnie ...   # komentarz
//
// Stawy niewymienione w klatce zostają tam, gdzie były.  "*=0" ustawia wszystkie.
// Klatka bez stawów (np. "300") to pauza.  Między klatkami ruch jest płynny.
struct Keyframe {
  uint16_t ms;
  uint32_t mask;
  float    deg[MAX_JOINTS];
};

class MotionPlayer {
 public:
  explicit MotionPlayer(Robot& robot) : robot_(robot) {}

  void syncFromRobot();                                  // bieżąca pozycja = enkodery
  bool parse(const char* script, std::vector<Keyframe>& out, String& msg) const;
  bool play(const char* script, int repeats, String& msg);  // repeats <= 0 => w kółko
  void moveJoint(int joint, float deg, uint16_t ms);
  void moveTo(const float* deg, uint16_t ms);           // wszystkie stawy naraz
  void setCurrent(const float* deg) { memcpy(current_, deg, sizeof(float) * JOINT_COUNT); }
  void stop() { busy_ = false; }
  bool busy() const { return busy_; }
  void update();                                         // wołaj w loop()
  const float* current() const { return current_; }

 private:
  void startSegment(uint32_t now);

  Robot& robot_;
  std::vector<Keyframe> frames_;
  float current_[MAX_JOINTS] = {};
  float from_[MAX_JOINTS] = {};
  float to_[MAX_JOINTS] = {};
  size_t idx_ = 0;
  int repeatsLeft_ = 0;
  uint32_t segStart_ = 0;
  uint32_t lastTick_ = 0;
  bool busy_ = false;
};
