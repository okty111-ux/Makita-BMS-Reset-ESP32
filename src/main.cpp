#include <Arduino.h>
/*
  Reseter BMS Makita LXT (BL1830 / BL1830B) wbudowany w ladowarke
  Plytka: ESP32 D1 Mini (ESP32-WROOM-32)
  Bez zewnetrznych bibliotek - obsluga 1-Wire wbudowana (klasa MiniOneWire).

  Protokol na podstawie projektu Open Battery Information (mnh-jansson).

  Dzialanie:
    - normalnie przekaznik jest w spoczynku -> ladowarka rozmawia z bateria jak fabrycznie
    - przycisk -> przekaznik przelacza linie DATA i ENABLE baterii na ESP32
    - ESP32 rozpoznaje typ BMS, czyta napiecia ogniw, sprawdza je
    - jesli ogniwa OK -> kasuje bledy BMS
    - przekaznik wraca, ladowarka znow ma baterie

  Diody:
    zielona swieci 5 s          -> bledy skasowane
    czerwona swieci 5 s         -> ogniwa poza zakresem, NIC nie skasowano
    czerwona miga               -> brak komunikacji z bateria
    zielona miga                -> (diagnoza po wlozeniu) ogniwa OK, nic nie zmieniano
    zielona/czerwona na zmiane  -> starszy BMS (F0513): odczyt OK, reset nieobslugiwany

  przygotowal Okty
*/

#include "driver/gpio.h"
#include "esp_sleep.h"
#include "driver/rtc_io.h"

// ---------- PINY (ESP32 D1 Mini) ----------
#define PIN_OW      16   // linia 1-Wire (DATA) -> przez konwerter poziomow do baterii
#define PIN_EN      17   // ENABLE baterii      -> przez konwerter poziomow
#define PIN_RELAY   26   // sterowanie przekaznikiem (przez tranzystor)
#define PIN_BUTTON  27   // przycisk do GND
#define PIN_LED_G   32
#define PIN_LED_R   33

// Jesli uzywasz gotowego modulu przekaznika sterowanego stanem niskim, zamien na LOW
#define RELAY_ON    HIGH
#define RELAY_OFF   (!RELAY_ON)

// Automatyczna diagnoza po wlozeniu baterii (tylko odczyt, nic nie kasuje).
// Jesli ladowarka po diagnozie zglasza blad - ustaw false.
#define AUTO_DIAG   true

// ---------- PROGI BEZPIECZENSTWA ----------
const uint16_t MIN_CELL_MV = 3000;   // ponizej - nie kasujemy (ogniwo zbyt rozladowane)
const uint16_t MAX_CELL_MV = 4250;   // powyzej - podejrzany odczyt
const uint16_t MAX_DIFF_MV = 100;    // max roznica miedzy ogniwami

// ---------- WBUDOWANE 1-WIRE (standardowe czasy Dallas) ----------
class MiniOneWire {
  gpio_num_t pin;
  portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
  inline void low()  { gpio_set_level(pin, 0); }
  inline void rel()  { gpio_set_level(pin, 1); }   // open-drain: 1 = zwolnij linie
  inline int  get()  { return gpio_get_level(pin); }
public:
  explicit MiniOneWire(uint8_t p) : pin((gpio_num_t)p) {}
  void begin() {
    gpio_reset_pin(pin);
    gpio_set_direction(pin, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_pull_mode(pin, GPIO_FLOATING);         // podciaganie zewnetrzne 4,7k/10k
    rel();
  }
  // zwraca 1, gdy urzadzenie odpowiedzialo impulsem obecnosci
  uint8_t reset() {
    rel();
    for (int i = 0; i < 125 && !get(); i++) delayMicroseconds(2);
    if (!get()) return 0;                            // linia zwarta do masy
    low(); delayMicroseconds(480);
    portENTER_CRITICAL(&mux);
    rel(); delayMicroseconds(70);
    uint8_t r = !get();
    portEXIT_CRITICAL(&mux);
    delayMicroseconds(410);
    return r;
  }
  void writeBit(uint8_t b) {
    portENTER_CRITICAL(&mux);
    if (b) { low(); delayMicroseconds(6);  rel(); delayMicroseconds(64); }
    else   { low(); delayMicroseconds(60); rel(); delayMicroseconds(10); }
    portEXIT_CRITICAL(&mux);
  }
  uint8_t readBit() {
    portENTER_CRITICAL(&mux);
    low(); delayMicroseconds(3);
    rel(); delayMicroseconds(10);
    uint8_t r = get();
    portEXIT_CRITICAL(&mux);
    delayMicroseconds(53);
    return r;
  }
  void write(uint8_t v) { for (uint8_t i = 0; i < 8; i++) writeBit((v >> i) & 1); }
  uint8_t read() { uint8_t v = 0; for (uint8_t i = 0; i < 8; i++) if (readBit()) v |= 1 << i; return v; }
};

MiniOneWire ow(PIN_OW);

enum BmsType { BMS_NONE, BMS_STD, BMS_F0513 };

// ---------- NISKI POZIOM (timingi jak w ArduinoOBI) ----------

static bool allSame(const uint8_t *b, uint8_t n, uint8_t v) {
  for (uint8_t i = 0; i < n; i++) if (b[i] != v) return false;
  return true;
}

// Komendy z prefiksem 0x33: reset, 0x33, odczyt 8 bajtow ROM, komenda, odpowiedz
bool cmd33(const uint8_t *cmd, uint8_t len, uint8_t *rom, uint8_t *rsp, uint8_t rspLen) {
  if (!ow.reset()) return false;
  delayMicroseconds(400);
  ow.write(0x33);
  for (uint8_t i = 0; i < 8; i++) { delayMicroseconds(90); rom[i] = ow.read(); }
  for (uint8_t i = 0; i < len; i++) { delayMicroseconds(90); ow.write(cmd[i]); }
  for (uint8_t i = 0; i < rspLen; i++) { delayMicroseconds(90); rsp[i] = ow.read(); }
  return true;
}

// Komendy z prefiksem 0xCC (skip ROM)
bool cmdCC(const uint8_t *cmd, uint8_t len, uint8_t *rsp, uint8_t rspLen) {
  if (!ow.reset()) return false;
  delayMicroseconds(400);
  ow.write(0xCC);
  for (uint8_t i = 0; i < len; i++) { delayMicroseconds(90); ow.write(cmd[i]); }
  for (uint8_t i = 0; i < rspLen; i++) { delayMicroseconds(90); rsp[i] = ow.read(); }
  return true;
}

// Starszy BMS F0513: reset, CC 99, 400 ms, reset, komenda (0x31 model / 0x32 wersja), 2 bajty
bool f0513Read(uint8_t cmd, uint16_t *out) {
  if (!ow.reset()) return false;
  delayMicroseconds(400);
  ow.write(0xCC);
  delayMicroseconds(90);
  ow.write(0x99);
  delay(400);
  if (!ow.reset()) return false;
  delayMicroseconds(400);
  ow.write(cmd);
  uint8_t lo, hi;
  delayMicroseconds(90); hi = ow.read();
  delayMicroseconds(90); lo = ow.read();
  *out = ((uint16_t)hi << 8) | lo;
  return true;
}

// ---------- WYSOKI POZIOM ----------

BmsType detectBms() {
  uint8_t rom[8], msg[32];
  const uint8_t READ_MSG[] = { 0xAA, 0x00 };
  if (cmd33(READ_MSG, 2, rom, msg, 32) &&
      !allSame(rom, 8, 0xFF) && !allSame(msg, 32, 0xFF)) {
    Serial.print("ROM: ");
    for (uint8_t i = 0; i < 8; i++) Serial.printf("%02X ", rom[i]);
    Serial.println();
    return BMS_STD;
  }
  uint16_t model;
  if (f0513Read(0x31, &model) && model != 0xFFFF && model != 0x0000) {
    Serial.printf("F0513, model: 0x%04X\n", model);
    return BMS_F0513;
  }
  return BMS_NONE;
}

bool enterTestMode() {
  uint8_t rom[8], rsp[1];
  const uint8_t c[] = { 0xD9, 0x96, 0xA5 };
  return cmd33(c, 3, rom, rsp, 1);
}

bool exitTestMode() {
  uint8_t rsp[1];
  const uint8_t c[] = { 0xD9, 0xFF, 0xFF };
  return cmdCC(c, 3, rsp, 1);
}

// v[0] = cala bateria, v[1..5] = ogniwa (mV)
bool readCells(uint16_t v[6]) {
  uint8_t rsp[13];
  const uint8_t c[] = { 0xD7, 0x00, 0x00, 0x0C };
  if (!cmdCC(c, 4, rsp, 13)) return false;
  if (allSame(rsp, 12, 0xFF)) return false;
  for (uint8_t i = 0; i < 6; i++) v[i] = rsp[2 * i] | (rsp[2 * i + 1] << 8);
  return true;
}

bool resetErrors() {
  uint8_t rom[8], rsp[1];
  const uint8_t c[] = { 0xDA, 0x04 };
  return cmd33(c, 2, rom, rsp, 1);
}

bool cellsOk(const uint16_t v[6]) {
  uint16_t mn = 0xFFFF, mx = 0;
  for (uint8_t i = 1; i <= 5; i++) {
    Serial.printf("Ogniwo %d: %u mV\n", i, v[i]);
    if (v[i] < mn) mn = v[i];
    if (v[i] > mx) mx = v[i];
  }
  Serial.printf("Bateria: %u mV, min %u, max %u, roznica %u mV\n", v[0], mn, mx, mx - mn);
  return mn >= MIN_CELL_MV && mx <= MAX_CELL_MV && (mx - mn) <= MAX_DIFF_MV;
}

// ---------- SYGNALIZACJA ----------

void leds(bool g, bool r) { digitalWrite(PIN_LED_G, g); digitalWrite(PIN_LED_R, r); }

void showResult(int code) {
  unsigned long t0 = millis();
  while (millis() - t0 < 5000) {
    bool ph = ((millis() - t0) / 250) % 2;
    switch (code) {
      case 0: leds(1, 0); break;        // reset OK
      case 1: leds(0, 1); break;        // ogniwa zle
      case 2: leds(0, ph); break;       // brak komunikacji
      case 3: leds(ph, !ph); break;     // F0513 - tylko odczyt
      case 4: leds(ph, 0); break;       // diagnoza: ogniwa OK
    }
    delay(10);
  }
  leds(0, 0);
}

// ---------- GLOWNA PROCEDURA ----------

int runReset(bool doReset) {
  Serial.println(doReset ? "\n=== RESET ===" : "\n=== DIAGNOZA ===");
  digitalWrite(PIN_RELAY, RELAY_ON);   // przejmij linie od ladowarki
  delay(300);
  digitalWrite(PIN_EN, HIGH);          // wybudz interfejs BMS
  delay(400);

  int result = 2;
  BmsType t = detectBms();

  if (t == BMS_STD) {
    uint16_t v[6];
    enterTestMode();
    delay(50);
    if (!readCells(v)) {
      Serial.println("Nie udalo sie odczytac ogniw");
      result = 2;
    } else if (!cellsOk(v)) {
      Serial.println("Ogniwa poza zakresem - NIE kasuje bledow");
      result = 1;
    } else if (!doReset) {
      Serial.println("Ogniwa OK (diagnoza - nic nie kasuje)");
      result = 4;
    } else {
      bool ok = resetErrors();
      Serial.println(ok ? "Bledy skasowane" : "Reset nie powiodl sie");
      result = ok ? 0 : 2;
    }
    exitTestMode();
  } else if (t == BMS_F0513) {
    Serial.println("Starszy BMS F0513 - reset nieobslugiwany");
    result = 3;
  } else {
    Serial.println("Brak odpowiedzi z baterii");
  }

  digitalWrite(PIN_EN, LOW);
  delay(100);
  digitalWrite(PIN_RELAY, RELAY_OFF);  // oddaj linie ladowarce
  Serial.println("=== KONIEC - jesli ladowarka nie ruszy, wyjmij i wloz baterie ===");
  return result;
}

// Gleboki sen: ESP32 pobiera ulamek mA, wiec stabilizator 7805 sie nie grzeje.
// Budzi go przycisk (IO27 do GND).
void goSleep() {
  Serial.println("Uspienie - czekam na przycisk");
  Serial.flush();
  rtc_gpio_pullup_en((gpio_num_t)PIN_BUTTON);
  rtc_gpio_pulldown_dis((gpio_num_t)PIN_BUTTON);
  esp_sleep_enable_ext0_wakeup((gpio_num_t)PIN_BUTTON, 0);
  esp_deep_sleep_start();
}

void setup() {
  Serial.begin(115200);
  ow.begin();
  pinMode(PIN_RELAY, OUTPUT);
  digitalWrite(PIN_RELAY, RELAY_OFF);
  pinMode(PIN_EN, OUTPUT);
  digitalWrite(PIN_EN, LOW);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_LED_G, OUTPUT);
  pinMode(PIN_LED_R, OUTPUT);

  if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0) {
    while (digitalRead(PIN_BUTTON) == LOW) delay(10);   // czekaj na puszczenie
    showResult(runReset(true));
  } else {
    leds(1, 1); delay(300); leds(0, 0);  // test diod po wlozeniu baterii
    Serial.println("Reseter BMS Makita gotowy");
    if (AUTO_DIAG) { delay(500); showResult(runReset(false)); }
  }
  goSleep();
}

void loop() {
  // nieuzywane - wszystko dzieje sie w setup(), potem gleboki sen
}
