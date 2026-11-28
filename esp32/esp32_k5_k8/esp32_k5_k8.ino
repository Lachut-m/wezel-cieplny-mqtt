/*
 * ============================================================================
 *  ESP32 #2 – węzeł pomiarowy K5–K8 (ESP32-WROOM-32 DevKit, Arduino/C++)
 *  Praca inżynierska: Model układu sterowania wymiennikowego węzła cieplnego
 * ----------------------------------------------------------------------------
 *  Kanały (wszystkie ADC1 – działają przy włączonym Wi-Fi):
 *    K5  temperatura      GPIO35 (ADC1_CH7)  bocznik 152 Ω
 *    K6  temperatura      GPIO34 (ADC1_CH6)  bocznik 151 Ω
 *    K7  przepływ-w       GPIO33 (ADC1_CH5)  bocznik ~155 Ω (ifm SM7020)
 *    K8  przepływ-p       GPIO32 (ADC1_CH4)  bocznik ~155 Ω (ifm SM7020)
 *  Tor: pętla 4–20 mA -> bocznik do GND -> 1 kΩ szeregowo -> pin ESP32.
 *
 *  Publikacja co 1000 ms, czysty tekst ASCII (bez JSON):
 *    lab/esp32/kN/mv  – napięcie na boczniku [mV], liczba całkowita, np. "1824"
 *    lab/esp32/kN/ma  – prąd pętli [mA], np. "12.000" (diagnostyka, MQTT Explorer)
 *    lab/esp32/status – "online"/"offline" (retained, LWT)
 *    lab/esp32/pomiary – KONCENTRATOR: jedna wiadomość ze wszystkimi pomiarami
 *        "ai0;ai1;ai2;ai3;di;k5;k6;k7;k8;hb"  (liczby całkowite, ';' separator)
 *        hb – ostatni heartbeat PLC (0..9) odebrany przez ten węzeł; PLC
 *        sprawdza po nim, czy jego własne publikacje docierają do brokera
 *        ai0..ai3, di – ostatnie wartości z kasety obiektowej (lab/kaseta/...),
 *        k5..k8 – napięcia [mV] tego węzła. Pole puste = brak świeżych danych.
 *  PLC subskrybuje tylko lab/esp32/pomiary i lab/esp32/status. Powód:
 *  LMQTT_Client w S7-1200 gubi wiadomości przychodzące seriami (kaseta wysyła
 *  5 tematów naraz) – jedna zbiorcza wiadomość na sekundę eliminuje problem
 *  bez zmian w oprogramowaniu kasety obiektowej.
 *
 *  Watchdog sterownika (opcjonalny, WATCHDOG_PLC_WLACZONY):
 *    PLC publikuje co ok. 0,5 s "lab/plc/heartbeat". Jeśli po pierwszym
 *    odebraniu heartbeatu zabraknie go przez WATCHDOG_TIMEOUT_MS, węzeł
 *    wysyła bajt 0x00 na "lab/kaseta/dq_all" (wyłączenie pieca i wentylatorów).
 *    Zabezpiecza przypadek, w którym PLC traci połączenie, a kaseta
 *    obiektowa nadal działa i trzyma ostatni stan wyjść.
 * ============================================================================
 */
#include <WiFi.h>
#include <PubSubClient.h>

// ============================== SIEĆ I MQTT =================================
const char*    WIFI_SSID      = "Lab_MQTT";
const char*    WIFI_PASSWORD  = "WPISZ_HASLO_WIFI";   // hasło usunięte z wersji publicznej
const char*    MQTT_SERVER    = "192.168.0.210";
constexpr uint16_t MQTT_PORT  = 1883;
const char*    MQTT_CLIENT_ID = "ESP32_K5_K8";     // unikalny (PLC: PLC_Pub_1, kaseta: ESP32_Lab)
constexpr uint16_t MQTT_KEEPALIVE_S = 15;

const char* TOPIC_STATUS        = "lab/esp32/status";
const char* TOPIC_PLC_HEARTBEAT = "lab/plc/heartbeat";
const char* TOPIC_KASETA_DQ     = "lab/kaseta/dq_all";
const char* TOPIC_KASETA_AI     = "lab/kaseta/ai/";     // + "0".."3"
const char* TOPIC_KASETA_DI     = "lab/kaseta/di_all";
const char* TOPIC_POMIARY       = "lab/esp32/pomiary";

// ============================ PRZYPISANIE PINÓW =============================
// Zamiana przepływomierzy przy uruchomieniu: zamień wartości dwóch stałych
// PIN_PRZEPLYW_W i PIN_PRZEPLYW_P (oraz ewentualnie R_PRZEPLYW_W / R_PRZEPLYW_P).
constexpr uint8_t PIN_K5         = 35;   // ADC1_CH7, tylko wejście (potwierdzone 27.11.2026)
constexpr uint8_t PIN_K6         = 34;   // ADC1_CH6, tylko wejście (potwierdzone 27.11.2026)
constexpr uint8_t PIN_PRZEPLYW_W = 33;   // K7, ADC1_CH5 (potwierdzone 27.11.2026)
constexpr uint8_t PIN_PRZEPLYW_P = 32;   // K8, ADC1_CH4 (potwierdzone 27.11.2026)

// ======================= REZYSTORY BOCZNIKOWE [Ω] ===========================
constexpr float R_K5         = 152.0f;
constexpr float R_K6         = 151.0f;
constexpr float R_PRZEPLYW_W = 155.0f;   // TODO: wpisać zmierzoną wartość
constexpr float R_PRZEPLYW_P = 155.0f;   // TODO: wpisać zmierzoną wartość

// ============================= PARAMETRY POMIARU ============================
constexpr uint32_t OKRES_PUBLIKACJI_MS = 1000;
constexpr uint32_t WIEK_MAX_KASETY_MS  = 3000;  // starsze dane kasety -> pole puste
constexpr int      LICZBA_PROBEK       = 18;    // średnia z odrzuceniem min i max -> 16 próbek
constexpr uint32_t ODSTEP_PROBEK_US    = 500;

// Progi diagnostyczne (tylko komunikaty w konsoli – decyzje podejmuje PLC)
constexpr float    PROG_PRZERWA_MA      = 3.5f;    // < 3,5 mA: przerwa w pętli
constexpr uint32_t PROG_LINIOWOSC_MV    = 2450;    // powyżej: ADC poza zakresem liniowym (11 dB)
constexpr uint32_t PROG_NASYCENIE_MV    = 3100;    // powyżej: nasycenie ADC

// ================================ WATCHDOG PLC ==============================
constexpr bool     WATCHDOG_PLC_WLACZONY   = true;
constexpr uint32_t WATCHDOG_TIMEOUT_MS     = 5000;
constexpr uint32_t WATCHDOG_POWTORZENIE_MS = 5000;

// ================================ KANAŁY ====================================
struct Kanal {
  const char* nazwa;
  uint8_t     pin;
  float       rBocznikOhm;
  const char* tematMv;
  const char* tematMa;
  // Opcjonalna korekcja dwupunktowa (multimetr vs ESP32): U = gain * U_adc + offset
  float       korekcjaGain;
  float       korekcjaOffsetMv;
  // Ostatni wynik
  uint32_t    mv;
  float       ma;
};

Kanal kanaly[] = {
  {"K5 temperatura", PIN_K5,         R_K5,         "lab/esp32/k5/mv", "lab/esp32/k5/ma", 1.0f, 0.0f, 0, 0.0f},
  {"K6 temperatura", PIN_K6,         R_K6,         "lab/esp32/k6/mv", "lab/esp32/k6/ma", 1.0f, 0.0f, 0, 0.0f},
  {"K7 przeplyw-w",  PIN_PRZEPLYW_W, R_PRZEPLYW_W, "lab/esp32/k7/mv", "lab/esp32/k7/ma", 1.0f, 0.0f, 0, 0.0f},
  {"K8 przeplyw-p",  PIN_PRZEPLYW_P, R_PRZEPLYW_P, "lab/esp32/k8/mv", "lab/esp32/k8/ma", 1.0f, 0.0f, 0, 0.0f},
};
constexpr size_t LICZBA_KANALOW = sizeof(kanaly) / sizeof(kanaly[0]);

// ================================ ZMIENNE ===================================
WiFiClient   espClient;
PubSubClient mqttClient(espClient);

unsigned long ostatniaPublikacjaMs   = 0;
unsigned long ostatniaProbaMqttMs    = 0;
unsigned long ostatniaProbaWifiMs    = 0;
unsigned long ostatniHeartbeatMs     = 0;
unsigned long ostatnieZerowanieDqMs  = 0;
bool          plcWidziany            = false;   // watchdog uzbraja się po 1. heartbeacie
bool          watchdogAktywny        = false;

// Ostatnie dane kasety obiektowej (-1 = jeszcze nie odebrano)
int32_t       kasetaAi[4]   = {-1, -1, -1, -1};
unsigned long kasetaAiMs[4] = {0, 0, 0, 0};
int32_t       kasetaDi      = -1;
unsigned long kasetaDiMs    = 0;
int32_t       plcHb         = -1;   // ostatni heartbeat PLC (echo dla PLC)
unsigned long plcHbMs       = 0;

// ============================== POMIAR ADC ==================================
// Średnia z LICZBA_PROBEK pomiarów z odrzuceniem wartości min i max
// (tłumi pojedyncze zakłócenia od nadajnika Wi-Fi).
uint32_t odczytajMv(uint8_t pin) {
  uint32_t suma = 0;
  uint32_t mn = UINT32_MAX;
  uint32_t mx = 0;
  for (int i = 0; i < LICZBA_PROBEK; ++i) {
    uint32_t v = analogReadMilliVolts(pin);   // korekcja fabryczna eFuse
    suma += v;
    if (v < mn) mn = v;
    if (v > mx) mx = v;
    delayMicroseconds(ODSTEP_PROBEK_US);
  }
  return (suma - mn - mx) / (LICZBA_PROBEK - 2);
}

void zmierzKanal(Kanal& k) {
  float mvSkor = k.korekcjaGain * static_cast<float>(odczytajMv(k.pin)) + k.korekcjaOffsetMv;
  if (mvSkor < 0.0f) mvSkor = 0.0f;
  k.mv = static_cast<uint32_t>(mvSkor + 0.5f);
  k.ma = mvSkor / k.rBocznikOhm;               // mV / Ω = mA
}

// ============================== WI-FI / MQTT ================================
void obslugaWifi() {
  if (WiFi.status() == WL_CONNECTED) return;
  unsigned long teraz = millis();
  if (teraz - ostatniaProbaWifiMs < 10000) return;   // bez blokowania pętli
  ostatniaProbaWifiMs = teraz;
  Serial.println("[Wi-Fi] Ponowne laczenie...");
  WiFi.disconnect();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

// Tekst ASCII -> liczba całkowita (-1 = brak liczby)
int32_t parsujLiczbe(const byte* dane, unsigned int dlugosc) {
  int32_t v = 0;
  bool jest = false;
  for (unsigned int i = 0; i < dlugosc; ++i) {
    if (dane[i] >= '0' && dane[i] <= '9') {
      v = v * 10 + (dane[i] - '0');
      jest = true;
      if (v > 99999) return -1;
    } else if (jest) {
      break;
    }
  }
  return jest ? v : -1;
}

void odbiorMqtt(char* temat, byte* dane, unsigned int dlugosc) {
  const size_t lenAi = strlen(TOPIC_KASETA_AI);
  if (strncmp(temat, TOPIC_KASETA_AI, lenAi) == 0 && temat[lenAi + 1] == '\0') {
    int idx = temat[lenAi] - '0';
    if (idx >= 0 && idx <= 3) {
      int32_t v = parsujLiczbe(dane, dlugosc);
      if (v >= 0 && v <= 4095) {
        kasetaAi[idx] = v;
        kasetaAiMs[idx] = millis();
      }
    }
    return;
  }
  if (strcmp(temat, TOPIC_KASETA_DI) == 0) {
    if (dlugosc >= 1) {
      kasetaDi = dane[0];
      kasetaDiMs = millis();
    }
    return;
  }
  if (strcmp(temat, TOPIC_PLC_HEARTBEAT) == 0) {
    ostatniHeartbeatMs = millis();
    plcHb = parsujLiczbe(dane, dlugosc);
    plcHbMs = ostatniHeartbeatMs;
    if (!plcWidziany) {
      Serial.println("[WATCHDOG] Odebrano pierwszy heartbeat PLC - watchdog uzbrojony.");
    }
    if (watchdogAktywny) {
      Serial.println("[WATCHDOG] Heartbeat PLC wrocil - koniec zerowania DQ.");
    }
    plcWidziany = true;
    watchdogAktywny = false;
  }
}

void obslugaMqtt() {
  if (WiFi.status() != WL_CONNECTED || mqttClient.connected()) return;
  unsigned long teraz = millis();
  if (teraz - ostatniaProbaMqttMs < 2000) return;
  ostatniaProbaMqttMs = teraz;

  Serial.print("[MQTT] Laczenie z brokerem... ");
  // LWT: broker opublikuje "offline" (retained), gdy węzeł zniknie bez rozłączenia
  if (mqttClient.connect(MQTT_CLIENT_ID, TOPIC_STATUS, 0, true, "offline")) {
    Serial.println("OK");
    mqttClient.publish(TOPIC_STATUS, "online", true);
    mqttClient.subscribe("lab/kaseta/ai/+");
    mqttClient.subscribe(TOPIC_KASETA_DI);
    mqttClient.subscribe(TOPIC_PLC_HEARTBEAT);   // watchdog + echo dla PLC
    if (WATCHDOG_PLC_WLACZONY) {
      ostatniHeartbeatMs = millis();   // pełny czas na pierwszy heartbeat po połączeniu
    }
  } else {
    Serial.printf("blad, stan = %d\n", mqttClient.state());
  }
}

// ================================ WATCHDOG ==================================
void obslugaWatchdoga() {
  if (!WATCHDOG_PLC_WLACZONY || !plcWidziany || !mqttClient.connected()) return;

  unsigned long teraz = millis();
  if (teraz - ostatniHeartbeatMs < WATCHDOG_TIMEOUT_MS) return;

  if (!watchdogAktywny || teraz - ostatnieZerowanieDqMs >= WATCHDOG_POWTORZENIE_MS) {
    const uint8_t zero = 0x00;   // DQ0..DQ7 = 0: piec (DQ6), FAN_1 (DQ5), FAN_2 (DQ4) wyłączone
    mqttClient.publish(TOPIC_KASETA_DQ, &zero, 1, false);
    ostatnieZerowanieDqMs = teraz;
    if (!watchdogAktywny) {
      Serial.println("[WATCHDOG] Brak heartbeatu PLC - wyslano dq_all = 0x00.");
    }
    watchdogAktywny = true;
  }
}

// ============================== PUBLIKACJA ==================================
void publikujKanal(const Kanal& k) {
  char bufMv[12];
  char bufMa[12];
  snprintf(bufMv, sizeof(bufMv), "%lu", static_cast<unsigned long>(k.mv));
  snprintf(bufMa, sizeof(bufMa), "%.3f", k.ma);
  mqttClient.publish(k.tematMv, bufMv);
  mqttClient.publish(k.tematMa, bufMa);
}

void wypiszKanal(const Kanal& k) {
  const char* uwaga = "";
  if (k.ma < PROG_PRZERWA_MA)         uwaga = "  [< 3,5 mA: przerwa petli / brak czujnika]";
  else if (k.mv >= PROG_NASYCENIE_MV) uwaga = "  [nasycenie ADC]";
  else if (k.mv > PROG_LINIOWOSC_MV)  uwaga = "  [poza zakresem liniowym ADC]";
  Serial.printf("%-15s GPIO%-2u  %4lu mV  %6.3f mA%s\n",
                k.nazwa, k.pin, static_cast<unsigned long>(k.mv), k.ma, uwaga);
}

// Pole wiadomości zbiorczej: liczba albo puste (brak świeżych danych)
size_t dodajPole(char* buf, size_t n, size_t rozmiar, int32_t v, bool swiezy, bool ostatnie) {
  if (swiezy && v >= 0 && n < rozmiar) {
    n += snprintf(buf + n, rozmiar - n, "%ld", static_cast<long>(v));
  }
  if (!ostatnie && n < rozmiar - 1) {
    buf[n++] = ';';
    buf[n] = '\0';
  }
  return n;
}

void publikujPomiary() {
  char buf[96];
  size_t n = 0;
  buf[0] = '\0';
  unsigned long teraz = millis();
  for (int i = 0; i < 4; ++i) {
    bool swiezy = (kasetaAi[i] >= 0) && (teraz - kasetaAiMs[i] <= WIEK_MAX_KASETY_MS);
    n = dodajPole(buf, n, sizeof(buf), kasetaAi[i], swiezy, false);
  }
  bool diSwiezy = (kasetaDi >= 0) && (teraz - kasetaDiMs <= WIEK_MAX_KASETY_MS);
  n = dodajPole(buf, n, sizeof(buf), kasetaDi, diSwiezy, false);
  for (size_t i = 0; i < LICZBA_KANALOW; ++i) {
    n = dodajPole(buf, n, sizeof(buf), static_cast<int32_t>(kanaly[i].mv), true, false);
  }
  bool hbSwiezy = (plcHb >= 0) && (teraz - plcHbMs <= WIEK_MAX_KASETY_MS);
  n = dodajPole(buf, n, sizeof(buf), plcHb, hbSwiezy, true);
  mqttClient.publish(TOPIC_POMIARY, buf);
  Serial.printf("pomiary: %s\n", buf);
}

// ================================ SETUP / LOOP ==============================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\nESP32 #2 - wezel pomiarowy K5-K8");

  analogReadResolution(12);
  for (const Kanal& k : kanaly) {
    analogSetPinAttenuation(k.pin, ADC_11db);   // zakres do ok. 3,1 V
  }

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  ostatniaProbaWifiMs = millis();

  mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
  mqttClient.setKeepAlive(MQTT_KEEPALIVE_S);
  mqttClient.setCallback(odbiorMqtt);
}

void loop() {
  obslugaWifi();
  obslugaMqtt();
  mqttClient.loop();
  obslugaWatchdoga();

  unsigned long teraz = millis();
  if (teraz - ostatniaPublikacjaMs < OKRES_PUBLIKACJI_MS) return;
  ostatniaPublikacjaMs = teraz;

  for (Kanal& k : kanaly) {
    zmierzKanal(k);
    mqttClient.loop();   // obsługa ruchu MQTT między kanałami
  }

  if (mqttClient.connected()) {
    publikujPomiary();                               // dla PLC
    for (const Kanal& k : kanaly) publikujKanal(k);  // diagnostyka (MQTT Explorer)
  }

  for (const Kanal& k : kanaly) wypiszKanal(k);
  Serial.printf("Wi-Fi: %s | MQTT: %s | watchdog PLC: %s\n---\n",
                WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "brak",
                mqttClient.connected() ? "OK" : "brak",
                !WATCHDOG_PLC_WLACZONY ? "wylaczony"
                  : (watchdogAktywny ? "ZEROWANIE DQ" : (plcWidziany ? "uzbrojony" : "czeka na PLC")));
}
