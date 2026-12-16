#pragma once
#include <Arduino.h>

// ---------------------------------------------------------------------------
// Sprzęt: Waveshare "Servo Driver with ESP32" / "General Driver for Robots"
// Serwa ST3215 / STS (Feetech) – magistrala szeregowa half-duplex, NIE I2C.
// ---------------------------------------------------------------------------
constexpr int      SERVO_RX_PIN    = 18;
constexpr int      SERVO_TX_PIN    = 19;
constexpr uint32_t SERVO_BAUD      = 1000000;
constexpr bool     SERVO_BUS_ECHO  = false;  // true, jeśli adapter odsyła echo nadanych bajtów
constexpr uint16_t SERVO_MAX_SPEED = 3400;   // kroki/s
constexpr float    STEPS_PER_DEG   = 4096.0f / 360.0f;  // ST3215: 4096 kroków na obrót

// WiFi: robot tworzy własną sieć. Panel łączy się z 192.168.4.1, port WIFI_TCP_PORT.
constexpr bool        WIFI_ENABLED  = true;
constexpr const char* WIFI_AP_SSID  = "Robomotion";
constexpr const char* WIFI_AP_PASS  = "robot1234";  // min. 8 znaków
constexpr uint16_t    WIFI_TCP_PORT = 23;

constexpr int I2C_SDA_PIN = 21;  // OLED na płytce Waveshare
constexpr int I2C_SCL_PIN = 22;

constexpr bool AUTO_STAND = true;     // po starcie powoli przejdź do pozycji "stand"
constexpr int  MOTION_TICK_MS = 20;   // 50 Hz – częstotliwość wysyłania pozycji
constexpr int  MAX_REC_SECONDS = 120; // maks. długość nagrania ruchu ręką

// ---------------------------------------------------------------------------
// Stawy robota. TO JEST PRZYKŁAD – dopasuj do swojego robota. Najprościej: opisz robota w
// panel/robot.json i w panelu użyj menu Robot → Generuj tabelę stawów do config.h.
//   name   – nazwa używana w komendach i ruchach (bez spacji / polskich znaków)
//   id     – ID serwa na magistrali (sprawdź komendą `scan`)
//   center – surowa pozycja (0..4095) odpowiadająca 0° (2048 po komendzie `zero`)
//   dir    – +1 lub -1 (odwraca kierunek, np. dla lustrzanych stawów)
//   minDeg / maxDeg – limity bezpieczeństwa w stopniach
// ---------------------------------------------------------------------------
struct JointConfig {
  const char* name;
  uint8_t     id;
  int16_t     center;
  int8_t      dir;
  float       minDeg;
  float       maxDeg;
};

static const JointConfig JOINTS[] = {
  // name        id  center dir  min   max
  {"bark_L",     1,  2048,  +1, -90,  90},
  {"lokiec_L",   2,  2048,  +1, -90,  90},
  {"bark_P",     3,  2048,  -1, -90,  90},
  {"lokiec_P",   4,  2048,  -1, -90,  90},
  {"biodro_L",   5,  2048,  +1, -45,  45},
  {"kolano_L",   6,  2048,  +1, -60,  60},
  {"biodro_P",   7,  2048,  -1, -45,  45},
  {"kolano_P",   8,  2048,  -1, -60,  60},
};

constexpr int MAX_JOINTS  = 24;
constexpr int JOINT_COUNT = sizeof(JOINTS) / sizeof(JOINTS[0]);
static_assert(JOINT_COUNT <= MAX_JOINTS, "Za dużo stawów – zwiększ MAX_JOINTS");
