#pragma once
// Gotowe ruchy. PRZYKŁADY dla stawów z config.h – dopasuj do swojego robota.
// Najprościej nagrać własne: `torque off`, ułóż robota ręką, `rec 500`, powtórz,
// potem `rec show` i wklej wynik tutaj jako nowy ruch.

struct Move {
  const char* name;
  const char* script;
};

static const Move MOVES[] = {
  {"stand", R"(
    1500 *=0
  )"},

  {"wave", R"(
    500  bark_P=80 lokiec_P=0
    300  lokiec_P=40
    300  lokiec_P=-20
    300  lokiec_P=40
    300  lokiec_P=-20
    600  bark_P=0 lokiec_P=0
  )"},

  {"dance", R"(
    # kołysanie biodrami + machanie rękami do rytmu (~120 BPM)
    500  biodro_L=15 biodro_P=-15 bark_L=60 bark_P=-30 lokiec_L=45
    500  biodro_L=-15 biodro_P=15 bark_L=-30 bark_P=60 lokiec_P=45 lokiec_L=0
    500  biodro_L=15 biodro_P=-15 bark_L=60 bark_P=-30 lokiec_L=45 lokiec_P=0
    500  biodro_L=-15 biodro_P=15 bark_L=-30 bark_P=60 lokiec_P=45 lokiec_L=0
    250  kolano_L=30 kolano_P=30 bark_L=80 bark_P=80
    250  kolano_L=0 kolano_P=0
    250  kolano_L=30 kolano_P=30
    250  kolano_L=0 kolano_P=0 bark_L=0 bark_P=0 lokiec_P=0
  )"},

  {"walk", R"(
    # szkic chodu – trzeba dostroić do geometrii robota
    400  biodro_L=20 kolano_L=30 biodro_P=-10 bark_L=-20 bark_P=20
    400  kolano_L=0
    400  biodro_P=20 kolano_P=30 biodro_L=-10 bark_L=20 bark_P=-20
    400  kolano_P=0
  )"},
};

constexpr int MOVE_COUNT = sizeof(MOVES) / sizeof(MOVES[0]);
