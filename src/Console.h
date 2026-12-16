#pragma once
#include <Arduino.h>
#include <WiFi.h>

// Wyjście konsoli: pisze naraz na USB i do podłączonego klienta WiFi.
class TeeOut : public Print {
 public:
  void setClient(WiFiClient* c) { client_ = c; }
  size_t write(uint8_t b) override { return write(&b, 1); }
  size_t write(const uint8_t* buf, size_t n) override {
    Serial.write(buf, n);
    if (client_ && client_->connected()) client_->write(buf, n);
    return n;
  }

 private:
  WiFiClient* client_ = nullptr;
};

extern TeeOut Out;
