// Listens on one Wi-Fi channel without a break and sends every beacon, probe response and action frame to the PC over USB.
// Drones put Remote ID and DroneID in these frames, most often on channel 6. It never transmits.
//
// Board: any ESP32, ESP32-S3 or ESP32-C3 (Arduino core 2.x or 3.x). S3 and C3 with native USB: set "USB CDC On Boot" to Enabled.
// Serial speed 921600. One line per frame:  W,channel,rssi,<the whole frame and a CRC-32, in hex>
// To change the channel while it runs, send its number and Enter, for example 6. Send 0 to step through all 13, 200 ms each.
#include <WiFi.h>
#include "esp_wifi.h"
#include "esp_rom_crc.h"

struct Item { uint16_t len; int8_t rssi; uint8_t ch; uint8_t b[512]; };
static QueueHandle_t q;
static volatile uint32_t lost = 0;
static uint8_t channel = 6;
static bool sweep = false;

static void IRAM_ATTR heard(void *buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_MGMT) return;
  const wifi_promiscuous_pkt_t *p = (const wifi_promiscuous_pkt_t *)buf;
  uint16_t n = p->rx_ctrl.sig_len;                       // includes the 4-byte checksum
  if (n < 28 || n > sizeof(((Item *)0)->b) || p->rx_ctrl.rx_state != 0) return;
  uint8_t kind = p->payload[0] >> 4;                     // 8 beacon, 5 probe response, 13 action (Remote ID over NAN)
  if (kind != 8 && kind != 5 && kind != 13) return;
  static Item it;                                        // this runs in one task only, so one copy is enough
  it.len = n; it.rssi = p->rx_ctrl.rssi; it.ch = p->rx_ctrl.channel;
  memcpy(it.b, p->payload, n - 4);
  uint32_t c = esp_rom_crc32_le(0, it.b, n - 4);         // the radio has already dropped damaged frames. This checksum covers the way to the PC
  memcpy(it.b + n - 4, &c, 4);
  if (xQueueSend(q, &it, 0) != pdTRUE) lost++;
}

void setup() {
  Serial.setTxBufferSize(4096);
  Serial.begin(921600);
  q = xQueueCreate(24, sizeof(Item));
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_ps(WIFI_PS_NONE);
  wifi_promiscuous_filter_t f = { .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT };
  esp_wifi_set_promiscuous_filter(&f);
  esp_wifi_set_promiscuous_rx_cb(heard);
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
}

void loop() {
  static Item it;
  static char line[1100];
  static const char hex[] = "0123456789abcdef";
  static uint32_t stepAt = 0;
  if (Serial.available()) {
    int c = Serial.parseInt();
    while (Serial.available()) Serial.read();
    if (c >= 0 && c <= 13) {
      sweep = c == 0;
      if (c) { channel = c; esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE); }
    }
  }
  if (sweep && millis() - stepAt > 200) {
    stepAt = millis();
    channel = channel % 13 + 1;
    esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
  }
  if (xQueueReceive(q, &it, pdMS_TO_TICKS(20)) == pdTRUE) {
    int k = snprintf(line, 24, "W,%u,%d,", it.ch, it.rssi);
    for (uint16_t i = 0; i < it.len; i++) { line[k++] = hex[it.b[i] >> 4]; line[k++] = hex[it.b[i] & 15]; }
    line[k++] = '\n';
    Serial.write((uint8_t *)line, k);
  }
}
