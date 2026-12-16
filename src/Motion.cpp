#include "Motion.h"

void MotionPlayer::syncFromRobot() {
  robot_.read(current_);
}

bool MotionPlayer::parse(const char* script, std::vector<Keyframe>& out, String& msg) const {
  out.clear();
  String s(script);
  int pos = 0, lineNo = 0;
  while (pos < (int)s.length()) {
    int end = pos;
    while (end < (int)s.length() && s[end] != '\n' && s[end] != ';') end++;
    String line = s.substring(pos, end);
    pos = end + 1;
    lineNo++;

    int hash = line.indexOf('#');
    if (hash >= 0) line = line.substring(0, hash);
    line.trim();
    if (line.length() == 0) continue;

    std::vector<char> buf(line.c_str(), line.c_str() + line.length() + 1);
    char* save = nullptr;
    char* tok = strtok_r(buf.data(), " \t", &save);
    char* endp = nullptr;
    long ms = strtol(tok, &endp, 10);
    if (*endp || ms < 0 || ms > 60000) {
      msg = "Linia " + String(lineNo) + ": zly czas '" + tok + "'";
      return false;
    }
    Keyframe kf{};
    kf.ms = static_cast<uint16_t>(ms);

    while ((tok = strtok_r(nullptr, " \t", &save))) {
      char* eq = strchr(tok, '=');
      if (!eq) {
        msg = "Linia " + String(lineNo) + ": oczekiwano staw=stopnie, jest '" + tok + "'";
        return false;
      }
      *eq = 0;
      float v = strtof(eq + 1, &endp);
      if (endp == eq + 1 || *endp) {
        msg = "Linia " + String(lineNo) + ": zla liczba przy '" + tok + "'";
        return false;
      }
      if (strcmp(tok, "*") == 0) {
        for (int i = 0; i < robot_.count(); i++) kf.deg[i] = v;
        kf.mask = (robot_.count() >= 32) ? 0xFFFFFFFFu : ((1u << robot_.count()) - 1);
        continue;
      }
      int j = robot_.find(tok);
      if (j < 0) {
        msg += "Uwaga: nieznany staw '" + String(tok) + "' (pomijam)\n";
        continue;
      }
      kf.deg[j] = v;
      kf.mask |= (1u << j);
    }
    out.push_back(kf);
  }
  if (out.empty()) {
    msg += "Pusty ruch";
    return false;
  }
  return true;
}

bool MotionPlayer::play(const char* script, int repeats, String& msg) {
  std::vector<Keyframe> frames;
  if (!parse(script, frames, msg)) return false;
  frames_ = std::move(frames);
  idx_ = 0;
  repeatsLeft_ = repeats <= 0 ? -1 : repeats;
  busy_ = true;
  lastTick_ = 0;
  startSegment(millis());
  return true;
}

void MotionPlayer::moveJoint(int joint, float deg, uint16_t ms) {
  Keyframe kf{};
  kf.ms = ms;
  kf.deg[joint] = deg;
  kf.mask = 1u << joint;
  frames_.assign(1, kf);
  idx_ = 0;
  repeatsLeft_ = 1;
  busy_ = true;
  startSegment(millis());
}

void MotionPlayer::moveTo(const float* deg, uint16_t ms) {
  Keyframe kf{};
  kf.ms = ms;
  for (int i = 0; i < robot_.count(); i++) {
    kf.deg[i] = deg[i];
    kf.mask |= 1u << i;
  }
  frames_.assign(1, kf);
  idx_ = 0;
  repeatsLeft_ = 1;
  busy_ = true;
  startSegment(millis());
}

void MotionPlayer::startSegment(uint32_t now) {
  const Keyframe& kf = frames_[idx_];
  for (int i = 0; i < robot_.count(); i++) {
    from_[i] = current_[i];
    to_[i] = (kf.mask & (1u << i)) ? robot_.clamp(i, kf.deg[i]) : current_[i];
  }
  segStart_ = now;
}

void MotionPlayer::update() {
  if (!busy_) return;
  const uint32_t now = millis();
  if (now - lastTick_ < MOTION_TICK_MS) return;
  lastTick_ = now;

  const Keyframe& kf = frames_[idx_];
  float t = kf.ms ? min(1.0f, (now - segStart_) / static_cast<float>(kf.ms)) : 1.0f;
  float e = 0.5f - 0.5f * cosf(PI * t);  // łagodny start i koniec
  for (int i = 0; i < robot_.count(); i++) current_[i] = from_[i] + (to_[i] - from_[i]) * e;
  robot_.write(current_);

  if (t < 1.0f) return;
  if (++idx_ >= frames_.size()) {
    if (repeatsLeft_ > 0 && --repeatsLeft_ == 0) {
      busy_ = false;
      return;
    }
    idx_ = 0;
  }
  startSegment(now);
}
