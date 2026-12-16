#include "StsBus.h"
#include "config.h"

namespace {
constexpr uint8_t INST_PING       = 0x01;
constexpr uint8_t INST_READ       = 0x02;
constexpr uint8_t INST_WRITE      = 0x03;
constexpr uint8_t INST_SYNC_WRITE = 0x83;
}  // namespace

void StsBus::begin(HardwareSerial& serial, uint32_t baud, int rxPin, int txPin) {
  ser_ = &serial;
  ser_->begin(baud, SERIAL_8N1, rxPin, txPin);
}

void StsBus::sendPacket(uint8_t id, uint8_t instr, const uint8_t* params, uint8_t n) {
  uint8_t buf[256 + 6];
  const uint8_t len = n + 2;
  buf[0] = 0xFF;
  buf[1] = 0xFF;
  buf[2] = id;
  buf[3] = len;
  buf[4] = instr;
  uint8_t sum = id + len + instr;
  for (uint8_t i = 0; i < n; i++) {
    buf[5 + i] = params[i];
    sum += params[i];
  }
  buf[5 + n] = ~sum;

  while (ser_->available()) ser_->read();  // wyrzuć stare śmieci
  ser_->write(buf, 6 + n);
  ser_->flush();

  if (SERVO_BUS_ECHO) {
    uint32_t start = micros();
    uint8_t b;
    for (int i = 0; i < 6 + n; i++)
      if (!readByte(b, start)) break;
  }
}

bool StsBus::readByte(uint8_t& b, uint32_t startUs) {
  while (!ser_->available()) {
    if (micros() - startUs > timeoutUs_) return false;
  }
  b = ser_->read();
  return true;
}

int StsBus::readResponse(uint8_t id, uint8_t* data, uint8_t len) {
  const uint32_t start = micros();
  uint8_t b, prev = 0;
  for (;;) {  // szukaj nagłówka FF FF
    if (!readByte(b, start)) return -1;
    if (prev == 0xFF && b == 0xFF) break;
    prev = b;
  }
  uint8_t rid;
  do {
    if (!readByte(rid, start)) return -1;
  } while (rid == 0xFF);

  uint8_t rlen, err;
  if (!readByte(rlen, start) || !readByte(err, start)) return -1;
  if (rid != id || rlen != len + 2) return -1;

  uint8_t sum = rid + rlen + err;
  for (uint8_t i = 0; i < len; i++) {
    if (!readByte(data[i], start)) return -1;
    sum += data[i];
  }
  uint8_t chk;
  if (!readByte(chk, start)) return -1;
  if (static_cast<uint8_t>(~sum) != chk) return -1;
  return err;
}

bool StsBus::ping(uint8_t id) {
  sendPacket(id, INST_PING, nullptr, 0);
  return readResponse(id, nullptr, 0) >= 0;
}

bool StsBus::read(uint8_t id, uint8_t addr, uint8_t* out, uint8_t len) {
  const uint8_t params[2] = {addr, len};
  sendPacket(id, INST_READ, params, 2);
  return readResponse(id, out, len) >= 0;
}

bool StsBus::write(uint8_t id, uint8_t addr, const uint8_t* data, uint8_t len) {
  uint8_t params[255];
  if (len > 250) return false;
  params[0] = addr;
  memcpy(params + 1, data, len);
  sendPacket(id, INST_WRITE, params, len + 1);
  if (id == BROADCAST_ID) return true;
  return readResponse(id, nullptr, 0) >= 0;
}

void StsBus::syncWritePositions(const uint8_t* ids, const int16_t* positions, uint8_t count,
                                uint16_t speed, uint8_t acc) {
  constexpr uint8_t DATA_LEN = 7;  // ACC, POS_L, POS_H, TIME_L, TIME_H, SPEED_L, SPEED_H
  uint8_t params[2 + MAX_JOINTS * (DATA_LEN + 1)];
  if (count > MAX_JOINTS) count = MAX_JOINTS;
  uint8_t n = 0;
  params[n++] = REG_ACC;
  params[n++] = DATA_LEN;
  for (uint8_t i = 0; i < count; i++) {
    int16_t p = positions[i];
    uint16_t raw = p < 0 ? (static_cast<uint16_t>(-p) | 0x8000) : static_cast<uint16_t>(p);
    params[n++] = ids[i];
    params[n++] = acc;
    params[n++] = raw & 0xFF;
    params[n++] = raw >> 8;
    params[n++] = 0;
    params[n++] = 0;
    params[n++] = speed & 0xFF;
    params[n++] = speed >> 8;
  }
  sendPacket(BROADCAST_ID, INST_SYNC_WRITE, params, n);
}

int StsBus::readPosition(uint8_t id) {
  uint8_t b[2];
  if (!read(id, REG_PRESENT_POS, b, 2)) return POS_ERROR;
  uint16_t raw = b[0] | (b[1] << 8);
  return (raw & 0x8000) ? -static_cast<int>(raw & 0x7FFF) : raw;
}

bool StsBus::calibrateCenter(uint8_t id) {
  writeByte(id, REG_LOCK, 0);
  bool ok = writeByte(id, REG_TORQUE, 128);
  delay(20);
  writeByte(id, REG_LOCK, 1);
  return ok;
}

bool StsBus::changeId(uint8_t oldId, uint8_t newId) {
  if (!writeByte(oldId, REG_LOCK, 0)) return false;
  writeByte(oldId, REG_ID, newId);
  delay(20);
  return writeByte(newId, REG_LOCK, 1);
}

bool StsBus::readStatus(uint8_t id, float& volts, int& tempC) {
  uint8_t b[2];
  if (!read(id, REG_VOLTAGE, b, 2)) return false;
  volts = b[0] / 10.0f;
  tempC = b[1];
  return true;
}
