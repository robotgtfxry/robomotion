// Robomotion – sterowanie robotem na serwach Waveshare ST/STS z ESP32.
// Komendy przez port szeregowy USB (115200), wpisz `help`.
#include <Arduino.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <WiFi.h>
#include <Wire.h>

#include "Console.h"
#include "Motion.h"
#include "Recorder.h"
#include "Robot.h"
#include "StsBus.h"
#include "config.h"
#include "moves.h"

TeeOut Out;
static WiFiServer server(WIFI_TCP_PORT);
static WiFiClient client;
static String usbLine, wifiLine;

static StsBus bus;
static Robot robot(bus);
static MotionPlayer player(robot);
static Recorder recorder(robot, player);
static Preferences prefs;
static String recording;

static void printHelp() {
  Out.println(F(
      "\n=== Robomotion – komendy ===\n"
      "scan                 szukaj serw (ID 1-253) i urzadzen I2C\n"
      "list                 stan stawow: pozycja, napiecie, temperatura\n"
      "torque on|off        wlacz/wylacz trzymanie (off = mozna ruszac reka)\n"
      "set <staw> <st> [ms] ustaw jeden staw, np. set bark_L 45 800\n"
      "moves                lista gotowych ruchow\n"
      "play <ruch> [n]      odtworz ruch n razy (0 = w kolko), np. play dance 0\n"
      "run <klatki>         ruch inline, np. run 500 bark_L=40; 500 bark_L=0\n"
      "stop                 zatrzymaj ruch\n"
      "pose                 wypisz aktualna poze (z enkoderow) jako klatke\n"
      "rec <ms>             dopisz aktualna poze do nagrania (czas dojscia w ms)\n"
      "rec show|clear|save  pokaz / wyczysc / zapisz nagranie w pamieci flash\n"
      "play rec [n]         odtworz nagranie\n"
      "-- nagrywanie ruchu reka (enkodery) --\n"
      "record [hz] [staw..] po 3 s nagrywa ruch prowadzony reka (domyslnie 25 Hz,\n"
      "                     wszystkie stawy luzne; podaj stawy, by luzne byly tylko one)\n"
      "record stop | Enter  koniec nagrywania\n"
      "replay [n] [tempo]   odtworz n razy (0 = w kolko), tempo np. 0.5 = wolniej\n"
      "record save|info     zapisz we flash (wczytuje sie przy starcie) / info\n"
      "zero <staw>|all      obecna pozycja = 0 stopni (kalibracja w serwie)\n"
      "setid <stare> <nowe> zmien ID serwa (podlacz tylko jedno!)\n"
      "wifi                 stan WiFi robota\n"
      "-- dla aplikacji: joints, getpose, go <klatki> (jak run, bez odpowiedzi)\n"));
}

static const char* findMove(const String& name) {
  if (name.equalsIgnoreCase("rec")) return recording.c_str();
  for (int i = 0; i < MOVE_COUNT; i++)
    if (name.equalsIgnoreCase(MOVES[i].name)) return MOVES[i].script;
  return nullptr;
}

static String poseLine(const String& head) {
  float deg[MAX_JOINTS];
  memcpy(deg, player.current(), sizeof(deg));
  robot.read(deg);
  String s(head);
  for (int i = 0; i < robot.count(); i++) {
    if (!robot.online(i)) continue;
    s += ' ';
    s += robot.joint(i).name;
    s += '=';
    s += String(deg[i], 1);
  }
  return s;
}

static void ensureTorque() {
  if (robot.torqueOn()) return;
  robot.torque(true);
  player.syncFromRobot();
}

static void startMotion(const char* script, int repeats) {
  ensureTorque();
  String msg;
  bool ok = player.play(script, repeats, msg);
  if (msg.length()) Out.println(msg);
  Out.println(ok ? F("OK") : F("BLAD"));
}

static void cmdScan() {
  player.stop();
  Out.println(F("Serwa na magistrali:"));
  int found = 0;
  String machine("@SCAN");  // wynik dla panelu: @SCAN id:pozycja id:pozycja ...
  for (int id = 1; id <= 253; id++) {
    if (!bus.ping(id)) continue;
    found++;
    int raw = bus.readPosition(id);
    int j = -1;
    for (int i = 0; i < robot.count(); i++)
      if (robot.joint(i).id == id) j = i;
    Out.printf("  ID %3d  pozycja %5d  %s\n", id, raw, j >= 0 ? robot.joint(j).name : "(brak w config.h)");
    machine += ' ';
    machine += String(id);
    machine += ':';
    machine += String(raw);
  }
  Out.printf("Znaleziono serw: %d\n", found);
  Out.println(machine);

  Out.println(F("Urzadzenia I2C:"));
  int i2c = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Out.printf("  0x%02X%s\n", a, a == 0x3C ? "  (OLED)" : "");
      i2c++;
    }
  }
  if (!i2c) Out.println(F("  brak"));
  robot.refresh();
}

static void cmdList() {
  float deg[MAX_JOINTS];
  memcpy(deg, player.current(), sizeof(deg));
  robot.read(deg);
  for (int i = 0; i < robot.count(); i++) {
    const JointConfig& j = robot.joint(i);
    if (!robot.online(i)) {
      Out.printf("  %-12s ID %3d  OFFLINE\n", j.name, j.id);
      continue;
    }
    float v = 0;
    int t = 0;
    bus.readStatus(j.id, v, t);
    Out.printf("  %-12s ID %3d  %7.1f st  (%5.0f..%4.0f)  %4.1f V  %d C\n", j.name, j.id, deg[i],
                  j.minDeg, j.maxDeg, v, t);
  }
  Out.printf("Torque: %s\n", robot.torqueOn() ? "ON" : "OFF");
}

static void handleCommand(String line) {
  line.trim();
  int sp = line.indexOf(' ');
  String cmd = sp < 0 ? line : line.substring(0, sp);
  String args = sp < 0 ? String() : line.substring(sp + 1);
  args.trim();
  cmd.toLowerCase();

  // Komendy ruchu przerywaja nagrywanie / odtwarzanie nagrania.
  static const char* STOPPERS[] = {"play", "run", "go", "set", "torque", "zero", "setid", "scan", "stop"};
  if (!recorder.idle())
    for (const char* s : STOPPERS)
      if (cmd == s) {
        recorder.stop();
        break;
      }

  if (cmd == "help" || cmd == "?") {
    printHelp();
  } else if (cmd == "scan") {
    cmdScan();
  } else if (cmd == "list") {
    cmdList();
  } else if (cmd == "torque") {
    player.stop();
    bool on = args.equalsIgnoreCase("on");
    robot.torque(on);
    if (on) player.syncFromRobot();
    Out.println(on ? F("Torque ON") : F("Torque OFF – mozesz ukladac robota reka"));
  } else if (cmd == "set") {
    char name[32];
    float deg;
    int ms = 500;
    if (sscanf(args.c_str(), "%31s %f %d", name, &deg, &ms) < 2) {
      Out.println(F("Uzycie: set <staw> <stopnie> [ms]"));
      return;
    }
    int j = robot.find(name);
    if (j < 0) {
      Out.println(F("Nieznany staw"));
      return;
    }
    ensureTorque();
    player.moveJoint(j, deg, constrain(ms, 0, 60000));
    Out.println(F("OK"));
  } else if (cmd == "moves") {
    for (int i = 0; i < MOVE_COUNT; i++) Out.printf("  %s\n", MOVES[i].name);
    if (recording.length()) Out.println(F("  rec"));
  } else if (cmd == "play") {
    int sp2 = args.indexOf(' ');
    String name = sp2 < 0 ? args : args.substring(0, sp2);
    int repeats = sp2 < 0 ? 1 : args.substring(sp2 + 1).toInt();
    const char* script = findMove(name);
    if (!script || !*script) {
      Out.println(F("Nie ma takiego ruchu (wpisz `moves`)"));
      return;
    }
    startMotion(script, repeats);
  } else if (cmd == "run") {
    startMotion(args.c_str(), 1);
  } else if (cmd == "go") {  // szybkie sterowanie na zywo z aplikacji, bez "OK"
    ensureTorque();
    String msg;
    if (!player.play(args.c_str(), 1, msg)) Out.println(msg);
  } else if (cmd == "joints") {
    String s("@JOINTS");
    for (int i = 0; i < robot.count(); i++) {
      const JointConfig& j = robot.joint(i);
      s += ' ';
      s += j.name;
      s += ':' + String(j.minDeg, 0) + ':' + String(j.maxDeg, 0) + ':' + (robot.online(i) ? '1' : '0');
      s += ':';
      s += String(j.id);
    }
    Out.println(s);
  } else if (cmd == "getpose") {
    Out.println(poseLine("@POSE"));
  } else if (cmd == "stop") {
    player.stop();
    Out.println(F("Stop"));
  } else if (cmd == "pose") {
    Out.println(poseLine(String(500)));
  } else if (cmd == "rec") {
    if (args == "show") {
      Out.println(recording.length() ? recording : String("(puste)"));
    } else if (args == "clear") {
      recording = "";
      Out.println(F("Nagranie wyczyszczone"));
    } else if (args == "save") {
      prefs.putString("rec", recording);
      Out.println(F("Zapisano we flash"));
    } else {
      int ms = args.length() ? args.toInt() : 500;
      String l = poseLine(String(constrain(ms, 0, 60000)));
      recording += l + "\n";
      Out.println("+ " + l);
    }
  } else if (cmd == "record") {
    if (args.equalsIgnoreCase("stop")) {
      recorder.stop();
    } else if (args.equalsIgnoreCase("save")) {
      Out.println(recorder.save() ? F("Nagranie zapisane we flash") : F("BLAD zapisu"));
    } else if (args.equalsIgnoreCase("info")) {
      Out.printf("Nagranie: %u probek, %.1f s\n", (unsigned)recorder.samples(), recorder.seconds());
    } else {
      int hz = 25;
      uint32_t mask = 0;
      std::vector<char> buf(args.c_str(), args.c_str() + args.length() + 1);
      char* save = nullptr;
      for (char* t = strtok_r(buf.data(), " ", &save); t; t = strtok_r(nullptr, " ", &save)) {
        if (isdigit((unsigned char)t[0])) {
          hz = atoi(t);
        } else {
          int j = robot.find(t);
          if (j < 0) {
            Out.printf("Nieznany staw: %s\n", t);
            return;
          }
          mask |= 1u << j;
        }
      }
      recorder.startRecording(hz, mask ? mask : 0xFFFFFFFFu, 3000);
    }
  } else if (cmd == "replay") {
    int n = 1;
    float speed = 1.0f;
    sscanf(args.c_str(), "%d %f", &n, &speed);
    recorder.replay(n, speed);
  } else if (cmd == "wifi") {
    if (!WIFI_ENABLED) {
      Out.println(F("WiFi wylaczone w config.h"));
    } else {
      Out.printf("WiFi: siec \"%s\", adres %s, port %d, urzadzen w sieci: %d, panel: %s\n", WIFI_AP_SSID,
                 WiFi.softAPIP().toString().c_str(), WIFI_TCP_PORT, WiFi.softAPgetStationNum(),
                 client.connected() ? "polaczony" : "brak");
    }
  } else if (cmd == "zero") {
    player.stop();
    for (int i = 0; i < robot.count(); i++) {
      if (!args.equalsIgnoreCase("all") && !args.equalsIgnoreCase(robot.joint(i).name)) continue;
      bool ok = robot.online(i) && bus.calibrateCenter(robot.joint(i).id);
      Out.printf("  %s: %s\n", robot.joint(i).name, ok ? "OK" : "BLAD");
    }
    player.syncFromRobot();
    Out.println(F("Pamietaj: center w config.h = 2048 dla skalibrowanych stawow"));
  } else if (cmd == "setid") {
    int a, b;
    if (sscanf(args.c_str(), "%d %d", &a, &b) != 2 || a < 0 || a > 253 || b < 0 || b > 253) {
      Out.println(F("Uzycie: setid <stare> <nowe>"));
      return;
    }
    player.stop();
    Out.println(bus.changeId(a, b) ? F("OK") : F("BLAD"));
    robot.refresh();
  } else {
    Out.println(F("Nieznana komenda – wpisz `help`"));
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  bus.begin(Serial1, SERVO_BAUD, SERVO_RX_PIN, SERVO_TX_PIN);
  prefs.begin("robomotion", false);
  if (LittleFS.begin(true) && recorder.load())
    Out.printf("Wczytano nagranie ruchu: %.1f s\n", recorder.seconds());
  recording = prefs.getString("rec", "");

  if (WIFI_ENABLED) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);
    server.begin();
    server.setNoDelay(true);
    Out.printf("WiFi: siec \"%s\" (haslo \"%s\"), panel: %s port %d\n", WIFI_AP_SSID, WIFI_AP_PASS,
               WiFi.softAPIP().toString().c_str(), WIFI_TCP_PORT);
  }

  robot.begin();
  Out.printf("\nRobomotion: %d/%d serw odpowiada\n", robot.onlineCount(), robot.count());
  for (int i = 0; i < robot.count(); i++)
    if (!robot.online(i)) Out.printf("  brak: %s (ID %d)\n", robot.joint(i).name, robot.joint(i).id);

  player.syncFromRobot();
  if (AUTO_STAND && robot.onlineCount() > 0) {
    String msg;
    player.play(findMove("stand"), 1, msg);
  }
  printHelp();
}

// Czyta znaki z USB albo WiFi i wykonuje pełne linie.
static void handleInput(Stream& in, String& line) {
  while (in.available()) {
    char c = in.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (line.length()) handleCommand(line);
      else if (!recorder.idle()) recorder.stop();  // sam Enter = stop
      line = "";
    } else if (line.length() < 1024) {
      line += c;
    }
  }
}

static void handleWifi() {
  if (server.hasClient()) {
    WiFiClient fresh = server.accept();
    if (client.connected()) client.stop();  // jeden panel naraz – nowy zastępuje starego
    client = fresh;
    client.setNoDelay(true);
    Out.setClient(&client);
    wifiLine = "";
    Out.println(F("Robomotion WiFi: polaczono"));
  }
  if (client.connected()) handleInput(client, wifiLine);
}

void loop() {
  player.update();
  recorder.update();
  handleInput(Serial, usbLine);
  if (WIFI_ENABLED) handleWifi();
}
