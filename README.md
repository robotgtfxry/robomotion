# Robomotion

Oprogramowanie ESP32 do robota na serwach Waveshare ST3215 / STS (magistrala szeregowa, nie I2C).

## Wgrywanie

```sh
~/.platformio-venv/bin/pio run -t upload        # kompilacja + wgranie
~/.platformio-venv/bin/pio device monitor       # konsola (115200), wpisz: help
```

## Pierwsze uruchomienie

1. `scan`: sprawdza, jakie ID mają serwa.
2. Wpisz ich ID i nazwy w `include/config.h` (tablica `JOINTS`) i wgraj program jeszcze raz.
3. `torque off`, ułóż robota ręcznie w pozycji neutralnej, `zero all`.
4. `set <staw> 20`: sprawdź kierunek każdego stawu. Jeśli jest odwrotny, ustaw w config `dir = -1`.
5. Ustaw rozsądne limity `minDeg`/`maxDeg`.

## Własne ruchy i tańce

Ruchy nagrywa się ręcznie, a enkodery w serwach odczytują pozycję:

```
torque off          # robot luźny
(ułóż pozę)  rec 500
(ułóż pozę)  rec 300
...
play rec 0          # odtwarzaj w kółko
rec save            # zapisz we flash
rec show            # tekst do wklejenia w src/moves.h jako nowy ruch
```

Format ruchu: każda linia to `czas_ms staw=stopnie staw=stopnie ...`, a `*=0` ustawia wszystkie stawy.

## Nagrywanie ruchu ręką (enkodery)

```
record              # 3 s na przygotowanie, potem serwa luźne i nagrywanie (25 razy/s)
(prowadź robota ręką)
Enter               # koniec
replay              # robot powtarza ruch;  replay 0 = w kółko,  replay 1 0.5 = wolniej
record save         # zapis w pamięci ESP32, wczytuje się sam po włączeniu
record 25 bark_L lokiec_L   # luźne tylko te stawy, reszta trzyma pozycję
```

To samo jest w panelu (`panel/robomotion_panel.py`) w wierszu „Nagrywanie ręką”.

## Panel na komputerze (Tkinter)

```sh
~/robomotion/.venv/bin/python ~/robomotion/panel/robomotion_panel.py
```

Model 3D robota (przeciąganie myszką obraca stawy), suwaki, sterowanie na żywo, oś czasu tańca,
nagrywanie ruchu ręką. Do portu USB potrzebne uprawnienia: `sudo usermod -aG uucp $USER` (potem przeloguj się).
Klatki osi czasu zapisują się w `~/.config/robomotion/klatki.json`.

## WiFi

Robot po włączeniu tworzy własną sieć WiFi: **Robomotion**, hasło **robot1234**
(zmienisz w `include/config.h`: `WIFI_AP_SSID`, `WIFI_AP_PASS`).

1. Połącz komputer z siecią „Robomotion”.
2. W panelu wybierz **WiFi**, adres `192.168.4.1`, port `23`, kliknij **Połącz**.

Działają wszystkie te same komendy co przez USB. Z konsoli można też tak: `nc 192.168.4.1 23`.

## Inny robot: więcej serw, inne rozmieszczenie

Robota opisuje plik JSON: domyślnie `panel/robot.json` (humanoid, 8 serw), przykład pająka z 12 serwami
jest w `panel/przyklady/pajak.json`. W panelu: menu **Robot → Otwórz model robota…**.

### Kroki
0. **Ile serw jest podłączonych?** Po połączeniu panel sam skanuje magistralę (przycisk **SKANUJ SERWA** robi to ponownie).
   Okno pokazuje każde serwo: ID, pozycję i czy jest w `config.h`. Nowe serwa można dopisać do modelu przyciskiem
   **DODAJ NOWE DO MODELU**; na pasku stanu `BUS` to liczba serw na magistrali.
1. **ID serw.** Nowe serwa Waveshare mają zwykle ID 1. Podłączaj je **po jednym** i nadawaj kolejne ID:
   `scan` (pokaże ID), potem np. `setid 1 9`. Na końcu podłącz wszystkie i sprawdź `scan`.
2. **Model.** Skopiuj `panel/robot.json`, opisz w nim swoje stawy (format niżej) i otwórz go w panelu.
3. **ESP32.** Menu **Robot → Generuj tabelę stawów do config.h**. Wklej wynik w `include/config.h`
   w miejsce tablicy `JOINTS` i wgraj program. Maksymalnie 24 serwa (`MAX_JOINTS`).
4. **Kalibracja.** `torque off`, ułóż robota w pozycji zerowej, `zero all`. Ruszaj każdym stawem w panelu.
   Jeśli robot kręci w przeciwną stronę niż model, zmień `dir` w `config.h` na `-1`.

### Format pliku

```json
{
  "name": "moj-robot",
  "body":   [ {"box": [x, y, z], "size": [sx, sy, sz]},  {"line": [[x1,y1,z1], [x2,y2,z2]]} ],
  "joints": [
    {"name": "bark_L", "id": 1, "min": -90, "max": 90, "pos": [0.7, 2.7, 0], "axis": "z", "len": 0.75},
    {"name": "lokiec_L", "id": 2, "parent": "bark_L", "axis": "z", "len": 0.65, "tip": "ball"}
  ]
}
```

| pole     | znaczenie |
|----------|-----------|
| `name`   | nazwa stawu, taka sama jak w `config.h` |
| `id`, `min`, `max` | ID serwa i limity w stopniach (używane przez generator `config.h`) |
| `parent` | staw, na którego końcu siedzi ten staw. Brak = przymocowany do korpusu |
| `pos`    | bez `parent`: położenie w świecie. Z `parent`: przesunięcie od końca rodzica (w jego układzie) |
| `yaw`    | stały obrót wokół osi Y przed stawem, w stopniach (np. nogi pająka rozstawione na ukos) |
| `axis`   | oś obrotu serwa: `x`, `y`, `z`, a `-x`, `-y`, `-z` odwracają kierunek |
| `dir`, `len` | kierunek i długość ogniwa za stawem (domyślnie `[0, -1, 0]`, czyli w dół) |
| `tip`    | zakończenie: `"ball"` albo wektor `[x, y, z]` (np. stopa) |

Układ: Y w górę, robot patrzy w stronę +Z, jego lewa strona to +X. Jednostki dowolne, kamera dopasowuje się sama.
Stawy muszą być w pliku po swoim rodzicu. Stawy, których nie ma w modelu, i tak dostają suwak w panelu.

## Panel jako program (.exe) na dowolny komputer

Panel można zbudować jako jeden plik, który działa bez instalowania Pythona:

- **Windows (.exe):** na GitHubie zakładka **Actions → Panel – exe → Run workflow**, a po kilku minutach
  pobierz `RobomotionPanel-Windows` z sekcji *Artifacts*. Albo wydanie: `git tag v0.1 && git push --tags`
  i plik pojawi się w **Releases**.
- **Linux:** to samo (`RobomotionPanel-Linux`), albo lokalnie: `.venv/bin/pip install pyinstaller && .venv/bin/python panel/build_exe.py`
  → `dist/RobomotionPanel`.

Przy pierwszym uruchomieniu program kopiuje `robot.json` i przykłady do `~/.config/robomotion/modele/`
(na Windows: `C:\Users\<nazwa>\.config\robomotion\modele\`) – tam je edytujesz.
Na Windows ESP32 pojawi się jako port `COMx`; może być potrzebny sterownik USB (CH340 / CP210x) dla płytki.
