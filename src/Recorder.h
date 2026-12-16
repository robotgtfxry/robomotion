#pragma once
#include <vector>
#include "Motion.h"

// Nagrywanie ruchu ręką: serwa luźne, enkodery próbkowane np. 25 razy/s,
// potem płynne odtworzenie (interpolacja liniowa między próbkami).
class Recorder {
 public:
  Recorder(Robot& robot, MotionPlayer& player) : robot_(robot), player_(player) {}

  // hz – częstotliwość próbkowania; looseMask – które stawy rozluźnić (reszta trzyma pozycję)
  void startRecording(uint16_t hz, uint32_t looseMask, uint16_t countdownMs);
  bool replay(int repeats, float speed);  // repeats <= 0 => w kółko; speed 1.0 = oryginalnie
  void stop();
  void update();  // wołaj w loop()

  bool idle() const { return state_ == IDLE; }
  bool recording() const { return state_ == COUNTDOWN || state_ == RECORDING; }
  size_t samples() const { return data_.size() / JOINT_COUNT; }
  float seconds() const { return samples() * periodMs_ / 1000.0f; }

  bool save();
  bool load();
  void clear() { data_.clear(); }

 private:
  enum State { IDLE, COUNTDOWN, RECORDING, APPROACH, PLAYING };
  void sample(size_t i, float* out) const;
  void finishRecording();
  void finishPlayback(const char* why);

  Robot& robot_;
  MotionPlayer& player_;
  std::vector<int16_t> data_;  // [próbka][staw], dziesiąte części stopnia
  uint16_t periodMs_ = 40;
  State state_ = IDLE;
  uint32_t t0_ = 0, lastTick_ = 0;
  int lastCountdown_ = -1;
  int repeatsLeft_ = 0;
  float speed_ = 1.0f;
};
