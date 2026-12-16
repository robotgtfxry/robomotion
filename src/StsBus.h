#pragma once
#include <Arduino.h>

// Protokół Feetech STS / SCS (serwa Waveshare ST3215 itp.).
// Pakiet: FF FF ID LEN INSTR PARAM... CHECKSUM,  CHECKSUM = ~(ID+LEN+INSTR+PARAM...)
class StsBus {
 public:
  // Rejestry STS (ST3215)
  static constexpr uint8_t REG_ID         = 5;
  static constexpr uint8_t REG_TORQUE     = 40;  // 0 = wył, 1 = wł, 128 = ustaw obecną pozycję jako środek
  static constexpr uint8_t REG_ACC        = 41;  // od tego rejestru: ACC, POS(2), TIME(2), SPEED(2)
  static constexpr uint8_t REG_LOCK       = 55;  // 0 = odblokuj EEPROM
  static constexpr uint8_t REG_PRESENT_POS = 56;
  static constexpr uint8_t REG_VOLTAGE    = 62;
  static constexpr uint8_t REG_TEMP       = 63;
  static constexpr uint8_t BROADCAST_ID   = 0xFE;

  void begin(HardwareSerial& serial, uint32_t baud, int rxPin, int txPin);

  bool ping(uint8_t id);
  bool read(uint8_t id, uint8_t addr, uint8_t* out, uint8_t len);
  bool write(uint8_t id, uint8_t addr, const uint8_t* data, uint8_t len);
  bool writeByte(uint8_t id, uint8_t addr, uint8_t value) { return write(id, addr, &value, 1); }

  // Jeden pakiet ustawiający pozycje wielu serw naraz (ruch zsynchronizowany).
  void syncWritePositions(const uint8_t* ids, const int16_t* positions, uint8_t count,
                          uint16_t speed, uint8_t acc);

  int  readPosition(uint8_t id);  // -32768 przy błędzie
  bool setTorque(uint8_t id, bool on) { return writeByte(id, REG_TORQUE, on ? 1 : 0); }
  bool calibrateCenter(uint8_t id);  // obecna pozycja staje się 2048
  bool changeId(uint8_t oldId, uint8_t newId);
  bool readStatus(uint8_t id, float& volts, int& tempC);

  static constexpr int POS_ERROR = -32768;

 private:
  void sendPacket(uint8_t id, uint8_t instr, const uint8_t* params, uint8_t n);
  int  readResponse(uint8_t id, uint8_t* data, uint8_t len);  // bajt błędu lub -1
  bool readByte(uint8_t& b, uint32_t startUs);

  HardwareSerial* ser_ = nullptr;
  uint32_t timeoutUs_ = 5000;
};
