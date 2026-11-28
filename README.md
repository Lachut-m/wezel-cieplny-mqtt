# System sterowania węzłem cieplnym z wykorzystaniem kaset oddalonych i protokołu MQTT

Kod źródłowy do pracy dyplomowej inżynierskiej (Politechnika Wrocławska, Wydział Informatyki i Telekomunikacji, 2026).

## Zawartość

| Katalog | Opis |
|---|---|
| `plc/` | Program sterownika Siemens S7-1200 (CPU 1215C, TIA Portal V16, język SCL): sieci 1, 3 i 4 bloku `Main [OB1]` oraz bloki danych `DB1` i `DB17`. Sieć 2 to wyłącznie wywołanie bloku bibliotecznego `LMQTT_Client` (biblioteka Siemens LMQTT). |
| `esp32/esp32_k5_k8/` | Węzeł pomiarowy ESP32 #2 (Arduino/C++, biblioteka PubSubClient): akwizycja torów K5–K8, koncentrator pomiarów, watchdog sterownika, LWT. |

## Wersje

- `OB1_Network1_maszyna_stanow.scl` – v0.5
- `OB1_Network3_pomiary_K1_K8.scl` – v0.5
- `OB1_Network4_sterowanie.scl` – v0.3.2
- `DB1_Dane_MQTT_publish_1.db`, `DB17_Regulacja.db` – v0.5 / v0.3
- `esp32_k5_k8.ino` – v0.5

## Uwagi

- Hasło sieci Wi-Fi zostało usunięte z kodu ESP32 (`WIFI_PASSWORD`).
