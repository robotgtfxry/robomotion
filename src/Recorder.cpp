#include "Recorder.h"
#include <LittleFS.h>
#include "Console.h"

namespace {
const char* REC_FILE = "/ruch.bin";
constexpr uint32_t REC_MAGIC = 0x52454331;  // "REC1"
}  // namespace

void Recorder::startRecording(uint16_t hz, uint32_t looseMask, uint16_t countdownMs) {
  stop();
  player_.stop();
  hz = constrain(hz, 5, 50);
  periodMs_ = 1000 / hz;
  data_.clear();
  data_.reserve((size_t)MAX_REC_SECONDS * hz * JOINT_COUNT);
  robot_.torque(false, looseMask);
  t0_ = millis() + countdownMs;
  lastCountdown_ = -1;
  state_ = COUNTDOWN;
  Out.printf("Nagrywanie %d Hz – startuje za %d s. Chwyc robota.\n", hz, (countdownMs + 999) / 1000);
}

void Recorder::sample(size_t i, float* out) const {
  const int16_t* s = &data_[i * JOINT_COUNT];
  for (int j = 0; j < JOINT_COUNT; j++) out[j] = s[j] / 10.0f;
}

void Recorder::finishRecording() {
  state_ = IDLE;
  float last[MAX_JOINTS];
  if (samples()) {
    sample(samples() - 1, last);
    player_.setCurrent(last);
  }
  Out.printf("■ Koniec nagrania: %u probek, %.1f s. `replay` = odtworz, `record save` = zapisz.\n",
                (unsigned)samples(), seconds());
}

void Recorder::finishPlayback(const char* why) {
  state_ = IDLE;
  player_.stop();
  player_.syncFromRobot();
  Out.println(why);
}

bool Recorder::replay(int repeats, float speed) {
  stop();
  if (samples() < 2) {
    Out.println(F("Brak nagrania – najpierw `record`"));
    return false;
  }
  if (!robot_.torqueOn()) {
    robot_.torque(true);
    player_.syncFromRobot();
  }
  repeatsLeft_ = repeats <= 0 ? -1 : repeats;
  speed_ = constrain(speed, 0.1f, 4.0f);
  float first[MAX_JOINTS];
  sample(0, first);
  player_.moveTo(first, 1000);  // spokojnie do pozycji startowej
  state_ = APPROACH;
  Out.printf("▶ Odtwarzam %.1f s nagrania (x%.2f)\n", seconds(), speed_);
  return true;
}

void Recorder::stop() {
  if (recording()) finishRecording();
  else if (state_ == APPROACH || state_ == PLAYING) finishPlayback("■ Zatrzymano");
}

void Recorder::update() {
  const uint32_t now = millis();
  switch (state_) {
    case IDLE:
      return;

    case COUNTDOWN: {
      int32_t left = (int32_t)(t0_ - now);
      if (left <= 0) {
        state_ = RECORDING;
        lastTick_ = now - periodMs_;
        Out.println(F("● NAGRYWAM – ruszaj robotem. Enter albo `record stop` = koniec."));
      } else if ((left + 999) / 1000 != lastCountdown_) {
        lastCountdown_ = (left + 999) / 1000;
        Out.printf("  %d...\n", lastCountdown_);
      }
      return;
    }

    case RECORDING: {
      if (now - lastTick_ < periodMs_) return;
      lastTick_ = (now - lastTick_ > 2u * periodMs_) ? now : lastTick_ + periodMs_;
      float deg[MAX_JOINTS];
      if (samples()) sample(samples() - 1, deg);  // przy błędzie odczytu zostaje poprzednia
      else memcpy(deg, player_.current(), sizeof(deg));
      robot_.read(deg);
      for (int j = 0; j < JOINT_COUNT; j++) data_.push_back((int16_t)lroundf(deg[j] * 10));
      if (seconds() >= MAX_REC_SECONDS) {
        Out.println(F("Osiagnieto maksymalna dlugosc nagrania"));
        finishRecording();
      }
      return;
    }

    case APPROACH:
      if (!player_.busy()) {
        state_ = PLAYING;
        t0_ = now;
        lastTick_ = 0;
      }
      return;

    case PLAYING: {
      if (now - lastTick_ < MOTION_TICK_MS) return;
      lastTick_ = now;
      const float pos = (now - t0_) * speed_ / periodMs_;
      const size_t n = samples();
      size_t i = (size_t)pos;
      float a[MAX_JOINTS], b[MAX_JOINTS];
      if (i >= n - 1) {
        sample(n - 1, a);
        robot_.write(a);
        player_.setCurrent(a);
        if (repeatsLeft_ > 0 && --repeatsLeft_ == 0) {
          finishPlayback("■ Koniec odtwarzania");
          return;
        }
        sample(0, b);
        player_.moveTo(b, 600);  // płynny powrót na początek i kolejne powtórzenie
        state_ = APPROACH;
        return;
      }
      sample(i, a);
      sample(i + 1, b);
      const float f = pos - i;
      for (int j = 0; j < JOINT_COUNT; j++) a[j] += (b[j] - a[j]) * f;
      robot_.write(a);
      return;
    }
  }
}

bool Recorder::save() {
  File f = LittleFS.open(REC_FILE, "w");
  if (!f) return false;
  const uint32_t magic = REC_MAGIC, count = samples();
  const uint8_t joints = JOINT_COUNT;
  f.write((const uint8_t*)&magic, 4);
  f.write(&joints, 1);
  f.write((const uint8_t*)&periodMs_, 2);
  f.write((const uint8_t*)&count, 4);
  f.write((const uint8_t*)data_.data(), data_.size() * sizeof(int16_t));
  f.close();
  return true;
}

bool Recorder::load() {
  File f = LittleFS.open(REC_FILE, "r");
  if (!f) return false;
  uint32_t magic = 0, count = 0;
  uint8_t joints = 0;
  uint16_t period = 0;
  f.read((uint8_t*)&magic, 4);
  f.read(&joints, 1);
  f.read((uint8_t*)&period, 2);
  f.read((uint8_t*)&count, 4);
  if (magic != REC_MAGIC || joints != JOINT_COUNT || period == 0 || count > 100000) {
    f.close();
    return false;  // inny format albo zmieniona liczba stawów
  }
  data_.resize((size_t)count * JOINT_COUNT);
  size_t bytes = data_.size() * sizeof(int16_t);
  bool ok = f.read((uint8_t*)data_.data(), bytes) == bytes;
  f.close();
  if (!ok) data_.clear();
  else periodMs_ = period;
  return ok;
}
