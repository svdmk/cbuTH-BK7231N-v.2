#include <Arduino.h>
#include <math.h>
#include <string.h>
#include <WiFi.h>
#include <WebServer.h>
#include <libretiny.h>
#include "cht8310.h"
#include "adc_scan.h"
#include "deep_sleep.h"
#include "mqtt_qos1.h"
#include "wifi_config.h"

// ===== Пинове (Tuya TH01 / BK7231N, CHT8310) =====
// ===== Pins (Tuya TH01 / BK7231N, CHT8310) =====
#define LED_PIN 16      // активен HIGH (през транзисторен ключ) / active HIGH (via transistor switch)
#define SCL_PIN 20      // CHT8310 SCL
#define SDA_PIN 22      // CHT8310 SDA
#define BUTTON_PIN 14   // към GND, INPUT_PULLUP / to GND, INPUT_PULLUP
#define ALERT_PIN 7     // CHT8310 ALERT (active low, събужда от deep sleep) / CHT8310 ALERT (active low, wakes from deep sleep)

// Събуждане от deep sleep: ALERT (P7) или бутон (P14); и двата са active low.
// Wake from deep sleep: ALERT (P7) or button (P14); both are active low.
#define WAKE_PINS ((1UL << ALERT_PIN) | (1UL << BUTTON_PIN))

// ===== Стойности по подразбиране (при първо пускане или изтрит флаш) =====
// ===== Default values (first boot or erased flash) =====
#define DEVICE_ID_DEFAULT "cht8310"
#define DEVICE_IP_LAST_DEFAULT 33
#define SLEEP_MODE_DEFAULT 2
#define TEMP_CHANGE_DEFAULT 0.5f
#define HUM_CHANGE_DEFAULT 5.0f

#define WIFI_SSID_DEFAULT "wifi"
#define WIFI_PASS_DEFAULT "password"

#define MQTT_HOST_DEFAULT "192.168.1.20"
#define MQTT_PORT_DEFAULT 1883
#define MQTT_USER_DEFAULT "user"
#define MQTT_PASS_DEFAULT "pass"

// ===== Конфигурационен режим (задържан бутон при wake) =====
// ===== Configuration mode (button held at wake) =====
#define CONFIG_PORTAL_TIMEOUT_MS 600000UL
#define AP_SSID "TH01"
#define AP_PASSWORD ""  // празно = отворена мрежа / empty = open network

// ===== Профили: sleep_mode вече избира интервала на heartbeat =====
// (задължителен доклад без промяна): 1 = 4 ч, 2 = 2 ч, 3 = 1 ч, 4 = 1 мин (тест).
// Измерването е непрекъснато във фонов режим на CHT8310, а промяната се
// засича чрез ALERT пина, който събужда MCU веднага.
// ===== Profiles: sleep_mode now selects the heartbeat interval =====
// (mandatory report without change): 1 = 4 h, 2 = 2 h, 3 = 1 h, 4 = 1 min (test).
// Measurement is continuous in CHT8310 background mode, and changes are
// detected via the ALERT pin, which wakes the MCU immediately.
static const uint32_t HEARTBEAT_MS[5] = {
    0,
    4UL * 3600UL * 1000UL,
    2UL * 3600UL * 1000UL,
    1UL * 3600UL * 1000UL,
    60UL * 1000UL,
};

#define SENSOR_INTERVAL_DEFAULT 1  // 1 = 10 s

// Избор на интервал на измерване на CHT8310 (индекс 1..3 от портала).
// CHT8310 measurement interval selection (index 1..3 from the portal).
static const uint16_t SENSOR_CR[4] = {
    CHT8310_CR_10S,   // 0 - стар конфиг/default / 0 - legacy config/default
    CHT8310_CR_10S,   // 1: 10 s
    CHT8310_CR_60S,   // 2: 60 s
    CHT8310_CR_120S,  // 3: 120 s
};

#define WIFI_TIMEOUT_MS 20000       // колко да чака свързване към рутера / how long to wait for router connection
#define MQTT_QOS 1                  // QoS1 за данните (чака PUBACK) / QoS1 for data (waits for PUBACK)
#define MQTT_RETAIN 1               // задържани стойности в брокера / retained values in the broker
#define MQTT_PUB_TIMEOUT_MS 3000    // таймаут за едно публикуване / timeout for a single publish
#define RETRY_INTERVAL_MS 1800000UL // 30 min при неуспешно свързване/публикуване / 30 min on failed connection/publish

DeviceConfig cfg;  // runtime конфигурация, заредена от флаша / runtime configuration loaded from flash

// DEVICE_ID влиза в client_id, MQTT темите и discovery -> трябва да е уникално за всяко устройство
// DEVICE_ID is used in client_id, MQTT topics and discovery -> must be unique per device
char mqtt_client_id[40];
char topic_temp[48];
char topic_hum[48];
char topic_bat[48];



float current_temp = 0;
float current_hum = 0;
float current_bat = 0;

WiFiClient wifiClient;

static void ledSet(bool on) {
  // LED се управлява през транзисторен ключ: HIGH = включен.
  // LED is driven via a transistor switch: HIGH = on.
  digitalWrite(LED_PIN, on ? HIGH : LOW);
}

static bool buttonIsHeld() {
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  delay(20);
  if (digitalRead(BUTTON_PIN) != LOW) return false;
  for (int i = 0; i < 15; i++) {
    delay(10);
    if (digitalRead(BUTTON_PIN) != LOW) return false;
  }
  return true;
}

// ===== OTA през уеб портала =====
// Качва се firmware.uf2 (същият файл, който се флашва). uf2ota записва само
// блоковете за device:download в OTA партишъна (0x12A000) и игнорира
// flasher блоковете. Накрая lt_reboot() кара bootloader-а да приложи образа.
// ===== OTA via the web portal =====
// firmware.uf2 is uploaded (the same file used for flashing). uf2ota writes only
// the device:download blocks into the OTA partition (0x12A000) and ignores
// the flasher blocks. Finally lt_reboot() makes the bootloader apply the image.
static lt_ota_ctx_t otaCtx;
static bool otaActive = false;  // има започнато качване / an upload has started
static bool otaOk = false;      // всички блокове са записани успешно / all blocks were written successfully

static String htmlEscape(const char *s) {
  String out;
  while (s && *s) {
    switch (*s) {
      case '&': out += "&amp;"; break;
      case '<': out += "&lt;"; break;
      case '>': out += "&gt;"; break;
      case '"': out += "&quot;"; break;
      case '\'': out += "&#39;"; break;
      default: out += *s;
    }
    s++;
  }
  return out;
}

static void setConfigDefaults(DeviceConfig *c) {
  memset(c, 0, sizeof(*c));
  strncpy(c->ssid, WIFI_SSID_DEFAULT, sizeof(c->ssid) - 1);
  strncpy(c->pass, WIFI_PASS_DEFAULT, sizeof(c->pass) - 1);
  strncpy(c->device_id, DEVICE_ID_DEFAULT, sizeof(c->device_id) - 1);
  strncpy(c->mqtt_host, MQTT_HOST_DEFAULT, sizeof(c->mqtt_host) - 1);
  strncpy(c->mqtt_user, MQTT_USER_DEFAULT, sizeof(c->mqtt_user) - 1);
  strncpy(c->mqtt_pass, MQTT_PASS_DEFAULT, sizeof(c->mqtt_pass) - 1);
  c->mqtt_port = MQTT_PORT_DEFAULT;
  c->ip[0] = 192;
  c->ip[1] = 168;
  c->ip[2] = 110;
  c->ip[3] = DEVICE_IP_LAST_DEFAULT;
  c->sleep_mode = SLEEP_MODE_DEFAULT;
  c->sensor_interval = SENSOR_INTERVAL_DEFAULT;
  c->temp_change = TEMP_CHANGE_DEFAULT;
  c->hum_change = HUM_CHANGE_DEFAULT;
  c->alert_debounce = 0;
}

static bool parseIp(const char *s, uint8_t out[4]) {
  unsigned a, b, c, d;
  char extra;
  if (sscanf(s, "%u.%u.%u.%u%c", &a, &b, &c, &d, &extra) != 4) return false;
  if (a > 255 || b > 255 || c > 255 || d > 255) return false;
  if (a == 0 || a == 255 || d == 0 || d == 255) return false;
  out[0] = (uint8_t)a;
  out[1] = (uint8_t)b;
  out[2] = (uint8_t)c;
  out[3] = (uint8_t)d;
  return true;
}

static bool validDeviceId(const char *s) {
  size_t n = strlen(s);
  if (n == 0 || n >= WIFI_CONFIG_ID_LEN) return false;
  for (size_t i = 0; i < n; i++) {
    char c = s[i];
    if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
          (c >= '0' && c <= '9') || c == '_' || c == '-'))
      return false;
  }
  return true;
}

// Сглобява MQTT имената от DEVICE_ID; вика се след зареждане на конфигурацията
// Builds MQTT names from DEVICE_ID; called after loading the configuration
static void buildRuntimeStrings() {
  snprintf(mqtt_client_id, sizeof(mqtt_client_id), "LibreTiny_bk7231n_%s", cfg.device_id);
  snprintf(topic_temp, sizeof(topic_temp), "%s/current_temp", cfg.device_id);
  snprintf(topic_hum, sizeof(topic_hum), "%s/current_hum", cfg.device_id);
  snprintf(topic_bat, sizeof(topic_bat), "%s/current_bat", cfg.device_id);
}

// Уеб портал за конфигурация. Влиза се само при задържан бутон при wake.
// AP по подразбиране в LibreTiny е 192.168.43.1; тук изрично го правим 192.168.4.1.
// Web configuration portal. Entered only when the button is held at wake.
// The default AP in LibreTiny is 192.168.43.1; here we explicitly set it to 192.168.4.1.
static void startConfigPortal() {
  ledSet(true);
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1),
                    IPAddress(255, 255, 255, 0));
  const char *apPass = AP_PASSWORD[0] ? AP_PASSWORD : nullptr;
  if (!WiFi.softAP(AP_SSID, apPass)) {
    WiFi.mode(WIFI_OFF);
    ledSet(false);
    return;
  }

  WebServer server(80);

  server.on("/", HTTP_GET, [&server]() {
    char ipbuf[16];
    char tbuf[16];
    char hbuf[16];
    char portbuf[8];
    snprintf(ipbuf, sizeof(ipbuf), "%u.%u.%u.%u", cfg.ip[0], cfg.ip[1], cfg.ip[2], cfg.ip[3]);
    int tc = (int)(cfg.temp_change * 100.0f + 0.5f);
    snprintf(tbuf, sizeof(tbuf), "%d.%02d", tc / 100, tc % 100);
    int hc = (int)(cfg.hum_change * 100.0f + 0.5f);
    snprintf(hbuf, sizeof(hbuf), "%d.%02d", hc / 100, hc % 100);
    snprintf(portbuf, sizeof(portbuf), "%u", (unsigned)cfg.mqtt_port);

    String page;
    page.reserve(2000);
    page += "<!DOCTYPE html><html><head><meta charset='utf-8'>";
    page += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
    page += "<title>TH01</title></head><body style='font-family:sans-serif;max-width:460px;margin:auto;padding:16px'>";
    page += "<h2>TH01 настройки</h2><form method='post' action='/save'>";
    page += "<p>WiFi мрежа (SSID)<br><input name='ssid' maxlength='32' required style='width:100%;padding:8px' value='";
    page += htmlEscape(cfg.ssid);
    page += "'></p>";
    page += "<p>WiFi парола<br><input name='pass' type='password' maxlength='64' placeholder='(непроменена)' style='width:100%;padding:8px'></p>";
    page += "<p><label><input type='checkbox' name='open' value='1'> Отворена мрежа (без парола)</label></p>";
    page += "<h3>MQTT брокер</h3>";
    page += "<p>MQTT IP / host<br><input name='mqtt_host' maxlength='63' required style='width:100%;padding:8px' value='";
    page += htmlEscape(cfg.mqtt_host);
    page += "'></p>";
    page += "<p>MQTT порт<br><input name='mqtt_port' type='number' min='1' max='65535' required style='width:100%;padding:8px' value='";
    page += portbuf;
    page += "'></p>";
    page += "<p>MQTT потребител<br><input name='mqtt_user' maxlength='32' style='width:100%;padding:8px' value='";
    page += htmlEscape(cfg.mqtt_user);
    page += "'></p>";
    page += "<p>MQTT парола<br><input name='mqtt_pass' type='password' maxlength='64' placeholder='(непроменена)' style='width:100%;padding:8px'></p>";
    page += "<p>IP адрес<br><input name='ip' maxlength='15' required style='width:100%;padding:8px' value='";
    page += ipbuf;
    page += "'></p>";
    page += "<p>DEVICE_ID<br><input name='device_id' maxlength='20' required style='width:100%;padding:8px' value='";
    page += htmlEscape(cfg.device_id);
    page += "'></p>";
    page += "<p>Интервал на доклад (без промяна)<br><select name='sleep_mode' style='width:100%;padding:8px'>";
    for (int m = 1; m <= 4; m++) {
      page += "<option value='";
      page += m;
      page += "'";
      if (m == cfg.sleep_mode) page += " selected";
      page += ">";
      if (m == 1) page += "1 - 4 ч";
      else if (m == 2) page += "2 - 2 ч";
      else if (m == 3) page += "3 - 1 ч";
      else page += "4 - 1 мин (тест)";
      page += "</option>";
    }
    page += "</select></p>";
    page += "<p>Интервал на измерване (CHT8310)<br><select name='sensor_interval' style='width:100%;padding:8px'>";
    for (int m = 1; m <= 3; m++) {
      page += "<option value='";
      page += m;
      page += "'";
      if (m == cfg.sensor_interval) page += " selected";
      page += ">";
      if (m == 1) page += "10 сек";
      else if (m == 2) page += "60 сек";
      else page += "120 сек";
      page += "</option>";
    }
    page += "</select></p>";
    page += "<p>TEMP_CHANGE (°C, ALERT праг)<br><input name='temp_change' type='number' step='0.1' min='0.1' max='20' required style='width:100%;padding:8px' value='";
    page += tbuf;
    page += "'></p>";
    page += "<p>HUM_CHANGE (%RH, ALERT праг)<br><input name='hum_change' type='number' step='0.1' min='0.5' max='50' required style='width:100%;padding:8px' value='";
    page += hbuf;
    page += "'></p>";
    page += "<p><label><input type='checkbox' name='alert_debounce' value='1'";
    if (cfg.alert_debounce) page += " checked";
    page += "> ALERT debounce (2 последователни нарушения)</label></p>";
    page += "<p><button type='submit' style='padding:10px 24px'>Запази</button></p></form>";
    page += "<p><a href='/ota'>Обновяване на фърмуера (OTA)</a></p>";
    page += "<p style='color:#666'>AP: TH01 | IP: 192.168.4.1</p></body></html>";
    server.send(200, "text/html", page);
  });

  server.on("/save", HTTP_POST, [&server]() {
    String ssid = server.arg("ssid");
    String id = server.arg("device_id");
    String ip = server.arg("ip");
    String pass = server.arg("pass");
    String temp = server.arg("temp_change");
    String hum = server.arg("hum_change");
    String mqttHost = server.arg("mqtt_host");
    String mqttUser = server.arg("mqtt_user");
    String mqttPass = server.arg("mqtt_pass");
    bool openNet = server.hasArg("open");
    ssid.trim();
    id.trim();
    ip.trim();
    mqttHost.trim();
    mqttUser.trim();

    DeviceConfig next = cfg;
    bool ok = ssid.length() > 0 && ssid.length() <= 32 && validDeviceId(id.c_str()) &&
              parseIp(ip.c_str(), next.ip);
    int mode = server.arg("sleep_mode").toInt();
    int sensorInt = server.arg("sensor_interval").toInt();
    int mqttPort = server.arg("mqtt_port").toInt();
    float tc = temp.toFloat();
    float hc = hum.toFloat();
    if (mode < 1 || mode > 4 || !(tc > 0.0f) || tc > 20.0f) ok = false;
    if (!(hc >= 0.5f) || hc > 50.0f) ok = false;
    if (sensorInt < 1 || sensorInt > 3) ok = false;
    if (mqttHost.length() == 0 || mqttHost.length() >= WIFI_CONFIG_HOST_LEN) ok = false;
    if (mqttUser.length() >= WIFI_CONFIG_USER_LEN) ok = false;
    if (mqttPort < 1 || mqttPort > 65535) ok = false;
    if (mqttPass.length() >= WIFI_CONFIG_PASS_LEN) ok = false;
    if (!ok) {
      server.send(200, "text/html",
                  "<html><body style='font-family:sans-serif'><h3>Невалидни данни.</h3>"
                  "<a href='/'>Назад</a></body></html>");
      return;
    }

    strncpy(next.ssid, ssid.c_str(), sizeof(next.ssid) - 1);
    next.ssid[sizeof(next.ssid) - 1] = 0;
    if (openNet) {
      memset(next.pass, 0, sizeof(next.pass));
    } else if (pass.length() > 0) {
      if (pass.length() > 64) {
        server.send(200, "text/html",
                    "<html><body style='font-family:sans-serif'><h3>Невалидна парола.</h3>"
                    "<a href='/'>Назад</a></body></html>");
        return;
      }
      strncpy(next.pass, pass.c_str(), sizeof(next.pass) - 1);
      next.pass[sizeof(next.pass) - 1] = 0;
    }
    strncpy(next.device_id, id.c_str(), sizeof(next.device_id) - 1);
    next.device_id[sizeof(next.device_id) - 1] = 0;
    strncpy(next.mqtt_host, mqttHost.c_str(), sizeof(next.mqtt_host) - 1);
    next.mqtt_host[sizeof(next.mqtt_host) - 1] = 0;
    strncpy(next.mqtt_user, mqttUser.c_str(), sizeof(next.mqtt_user) - 1);
    next.mqtt_user[sizeof(next.mqtt_user) - 1] = 0;
    if (mqttPass.length() > 0) {
      strncpy(next.mqtt_pass, mqttPass.c_str(), sizeof(next.mqtt_pass) - 1);
      next.mqtt_pass[sizeof(next.mqtt_pass) - 1] = 0;
    }
    next.mqtt_port = (uint16_t)mqttPort;
    next.sleep_mode = (uint8_t)mode;
    next.sensor_interval = (uint8_t)sensorInt;
    next.temp_change = roundf(tc * 100.0f) / 100.0f;
    next.hum_change = roundf(hc * 100.0f) / 100.0f;
    next.alert_debounce = server.hasArg("alert_debounce") ? 1 : 0;

    if (!wifiConfigSave(&next)) {
      server.send(200, "text/html",
                  "<html><body style='font-family:sans-serif'><h3>Грешка при запис.</h3>"
                  "<a href='/'>Назад</a></body></html>");
      return;
    }

    cfg = next;
    server.send(200, "text/html",
                "<html><body style='font-family:sans-serif'><h3>Запазено. Рестартиране...</h3></body></html>");
    delay(500);
    server.stop();
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_OFF);
    ledSet(false);
    lt_reboot();
  });

  server.on("/ota", HTTP_GET, [&server]() {
    String page;
    page.reserve(900);
    page += "<!DOCTYPE html><html><head><meta charset='utf-8'>";
    page += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
    page += "<title>TH01 OTA</title></head><body style='font-family:sans-serif;max-width:460px;margin:auto;padding:16px'>";
    page += "<h2>Обновяване на фърмуера</h2>";
    page += "<p>Избери <b>firmware.uf2</b> (същият файл, който се флашва).</p>";
    page += "<form method='post' action='/ota' enctype='multipart/form-data'>";
    page += "<p><input type='file' name='firmware' accept='.uf2' required style='width:100%;padding:8px'></p>";
    page += "<p><button type='submit' style='padding:10px 24px'>Качи и обнови</button></p></form>";
    page += "<p style='color:#666'>Не изключвай захранването по време на обновяването.</p>";
    page += "<p><a href='/'>Назад към настройките</a></p></body></html>";
    server.send(200, "text/html", page);
  });

  server.on("/ota", HTTP_POST,
            // Финален отговор след края на качването
            // Final response after the upload ends
            [&server]() {
              bool ok = otaOk && !otaActive;
              String page;
              page.reserve(700);
              page += "<!DOCTYPE html><html><head><meta charset='utf-8'>";
              page += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
              page += "<title>TH01 OTA</title></head><body style='font-family:sans-serif;max-width:460px;margin:auto;padding:16px'>";
              if (ok) {
                page += "<h3>Обновлението е записано успешно. Рестартиране...</h3>";
              } else {
                page += "<h3 style='color:#b00'>Грешка при обновяването.</h3>";
                page += "<p>Опитай отново с валиден <b>firmware.uf2</b> файл.</p>";
                page += "<p><a href='/ota'>Назад</a></p>";
              }
              page += "</body></html>";
              server.send(200, "text/html", page);
              if (ok) {
                delay(500);
                server.stop();
                WiFi.softAPdisconnect(true);
                WiFi.mode(WIFI_OFF);
                ledSet(false);
                lt_reboot();
              }
            },
            // Извиква се за всяка част от файла, докато се получава
            // Called for each part of the file while it is received
            [&server]() {
              HTTPUpload &up = server.upload();
              if (up.status == UPLOAD_FILE_START) {
                otaActive = false;
                otaOk = false;
                String name = up.filename;
                name.toLowerCase();
                if (!name.endsWith(".uf2")) return;
                lt_ota_begin(&otaCtx, 0);  // размерът се взема от block_count / the size is taken from block_count
                otaActive = true;
                otaOk = true;
              } else if (up.status == UPLOAD_FILE_WRITE) {
                if (otaActive && otaOk) {
                  if (lt_ota_write(&otaCtx, up.buf, up.currentSize) != up.currentSize)
                    otaOk = false;
                }
              } else if (up.status == UPLOAD_FILE_END) {
                if (otaActive) {
                  if (!lt_ota_end(&otaCtx)) otaOk = false;
                  otaActive = false;
                }
              } else if (up.status == UPLOAD_FILE_ABORTED) {
                if (otaActive) {
                  lt_ota_end(&otaCtx);
                  otaActive = false;
                }
                otaOk = false;
              }
            });

  server.onNotFound([&server]() {
    server.sendHeader("Location", "/", true);
    server.send(302, "text/plain", "");
  });

  server.begin();

  unsigned long start = millis();
  while (millis() - start < CONFIG_PORTAL_TIMEOUT_MS) {
    server.handleClient();
    delay(2);
  }

  server.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  ledSet(false);
}

// Статичен IP от конфигурацията; шлюз/DNS се извеждат като x.y.z.1, маска /24
// Static IP from configuration; gateway/DNS are derived as x.y.z.1, mask /24
static bool wifiConnect() {
  IPAddress local_ip(cfg.ip[0], cfg.ip[1], cfg.ip[2], cfg.ip[3]);
  IPAddress gateway(cfg.ip[0], cfg.ip[1], cfg.ip[2], 1);
  IPAddress subnet(255, 255, 255, 0);
  IPAddress dns = gateway;

  WiFi.mode(WIFI_STA);
  WiFi.config(local_ip, gateway, subnet, dns);
  WiFi.begin(cfg.ssid, cfg.pass);

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < WIFI_TIMEOUT_MS) {
    delay(250);
  }
  return WiFi.status() == WL_CONNECTED;
}

static bool mqttConnect() {
  return mqttQos1Connect(wifiClient, cfg.mqtt_host, cfg.mqtt_port, mqtt_client_id,
                         cfg.mqtt_user, cfg.mqtt_pass, 30);
}

// Ръчно форматиране на float (без %f), защото printf във firmware-а е орязан
// Manual float formatting (without %f) because printf in the firmware is trimmed
static bool publishFloat(const char* topic, float value) {
  long scaled = (long)(value * 100.0f + (value >= 0 ? 0.5f : -0.5f));
  long whole = scaled / 100;
  long frac = labs(scaled % 100);
  char buf[16];

  if (scaled < 0 && whole == 0) {
    snprintf(buf, sizeof(buf), "-0.%02ld", frac);
  } else {
    snprintf(buf, sizeof(buf), "%ld.%02ld", whole, frac);
  }

  return mqttQos1Publish(wifiClient, topic, buf, MQTT_QOS, MQTT_RETAIN, MQTT_PUB_TIMEOUT_MS);
}

static bool publishSensors() {
  bool ok = publishFloat(topic_temp, current_temp);
  ok = publishFloat(topic_hum, current_hum) && ok;
  ok = publishFloat(topic_bat, current_bat) && ok;
  return ok;
}

// MQTT Discovery за Home Assistant: QoS0 + retained, за да оцелее след deep sleep.
// MQTT Discovery for Home Assistant: QoS0 + retained to survive deep sleep.
static void publishDiscovery() {
  char payload[448];
  char dev[200];
  char cfg_topic[80];

  snprintf(dev, sizeof(dev),
           "\"device\":{\"identifiers\":[\"%s\"],\"name\":\"TH01 %s\","
           "\"manufacturer\":\"DIY\",\"model\":\"BK7231N CHT8310\"}",
           cfg.device_id, cfg.device_id);

  snprintf(payload, sizeof(payload),
           "{\"name\":\"Temperature\",\"unique_id\":\"%s_temp\","
           "\"state_topic\":\"%s\",\"unit_of_measurement\":\"\\u00b0C\","
           "\"device_class\":\"temperature\",\"state_class\":\"measurement\",%s}",
           cfg.device_id, topic_temp, dev);
  snprintf(cfg_topic, sizeof(cfg_topic), "homeassistant/sensor/%s_temp/config",
           cfg.device_id);
  mqttQos1Publish(wifiClient, cfg_topic, payload, 0, true, MQTT_PUB_TIMEOUT_MS);

  snprintf(payload, sizeof(payload),
           "{\"name\":\"Humidity\",\"unique_id\":\"%s_hum\","
           "\"state_topic\":\"%s\",\"unit_of_measurement\":\"%%\","
           "\"device_class\":\"humidity\",\"state_class\":\"measurement\",%s}",
           cfg.device_id, topic_hum, dev);
  snprintf(cfg_topic, sizeof(cfg_topic), "homeassistant/sensor/%s_hum/config",
           cfg.device_id);
  mqttQos1Publish(wifiClient, cfg_topic, payload, 0, true, MQTT_PUB_TIMEOUT_MS);

  snprintf(payload, sizeof(payload),
           "{\"name\":\"Battery\",\"unique_id\":\"%s_bat\","
           "\"state_topic\":\"%s\",\"unit_of_measurement\":\"V\","
           "\"device_class\":\"voltage\",\"state_class\":\"measurement\","
           "\"suggested_display_precision\":2,%s}",
           cfg.device_id, topic_bat, dev);
  snprintf(cfg_topic, sizeof(cfg_topic), "homeassistant/sensor/%s_bat/config",
           cfg.device_id);
  mqttQos1Publish(wifiClient, cfg_topic, payload, 0, true, MQTT_PUB_TIMEOUT_MS);
}

// 3 one-shot проби за стабилност. Между тях се ползва delayMicroseconds (busy-wait),
// НЕ delay(), за да не отдава RTOS по време на I2C последователността.
// 3 one-shot samples for stability. delayMicroseconds (busy-wait) is used between them,
// NOT delay(), so as not to yield to RTOS during the I2C sequence.
static bool measure(float *temp, float *hum) {
  float temp_sum = 0;
  float hum_sum = 0;
  int count = 0;

  for (int i = 0; i < 3; i++) {
    float t = 0;
    float h = 0;
    if (cht8310Read(&t, &h)) {
      temp_sum += t;
      hum_sum += h;
      count++;
    }
    delayMicroseconds(20000);
  }

  if (count == 0) return false;

  *temp = temp_sum / count;
  *hum = hum_sum / count;
  return true;
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  ledSet(false);  // LED е изгасен, докато не влезем в конфигурационен режим / LED is off until we enter configuration mode
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(ALERT_PIN, INPUT_PULLUP);  // CHT8310 ALERT (active low) / CHT8310 ALERT (active low)

  // BAT_Relay (P8) е активен HIGH; изключваме делителя по подразбиране.
  // BAT_Relay (P8) is active HIGH; the divider is off by default.
  digitalWrite(BAT_RELAY_PIN, LOW);
  pinMode(BAT_RELAY_PIN, OUTPUT);

  // Зареждаме конфигурацията от флаша. Ако липсва/е невалидна -> defaults.
  // Миграция от v2: старите полета се запазват, а MQTT полетата се пълнят с defaults.
  // Load the configuration from flash. If missing/invalid -> defaults.
  // Migration from v2: old fields are preserved, MQTT fields are filled with defaults.
  if (!wifiConfigLoad(&cfg)) {
    setConfigDefaults(&cfg);
  } else if (cfg.mqtt_host[0] == 0) {
    strncpy(cfg.mqtt_host, MQTT_HOST_DEFAULT, sizeof(cfg.mqtt_host) - 1);
    strncpy(cfg.mqtt_user, MQTT_USER_DEFAULT, sizeof(cfg.mqtt_user) - 1);
    strncpy(cfg.mqtt_pass, MQTT_PASS_DEFAULT, sizeof(cfg.mqtt_pass) - 1);
    cfg.mqtt_port = MQTT_PORT_DEFAULT;
  }
  if (cfg.sleep_mode < 1 || cfg.sleep_mode > 4) cfg.sleep_mode = SLEEP_MODE_DEFAULT;
  if (cfg.sensor_interval < 1 || cfg.sensor_interval > 3)
    cfg.sensor_interval = SENSOR_INTERVAL_DEFAULT;
  if (cfg.temp_change < 0.1f) cfg.temp_change = TEMP_CHANGE_DEFAULT;
  if (!(cfg.hum_change >= 0.5f) || cfg.hum_change > 50.0f)
    cfg.hum_change = HUM_CHANGE_DEFAULT;
  cfg.alert_debounce = cfg.alert_debounce ? 1 : 0;
  uint32_t heartbeatMs = HEARTBEAT_MS[cfg.sleep_mode];
  uint16_t convRate = SENSOR_CR[cfg.sensor_interval];
  buildRuntimeStrings();

  cht8310Init(SCL_PIN, SDA_PIN);

  // Задържан бутон при wake -> конфигурационен AP режим вместо мерене/публикуване.
  // Button held at wake -> configuration AP mode instead of measuring/publishing.
  if (buttonIsHeld()) {
    startConfigPortal();
    // Порталът може да е оставил ALERT активен; изчистваме го и презареждаме
    // прозореца, за да не се събудим веднага след заспиване.
    // The portal may have left ALERT active; clear it and reload
    // the window so we do not wake up immediately after sleeping.
    float t = 0;
    float h = 0;
    bool armed = false;
    if (measure(&t, &h)) armed = cht8310Arm(t, cfg.temp_change, h, cfg.hum_change, convRate,
                                 cfg.alert_debounce != 0);
    deepSleepWake(armed ? heartbeatMs : RETRY_INTERVAL_MS, WAKE_PINS, false,
                  1UL << BAT_RELAY_PIN);
    return;
  }

  float temp = 0;
  float hum = 0;
  bool measured = measure(&temp, &hum);
  current_bat = adcScanBatteryVoltage(); // svd

  if (!measured) {
    // Сензорът не отговаря -> опитваме отново след 30 min.
    // Sensor not responding -> retry after 30 min.
    deepSleepWake(RETRY_INTERVAL_MS, WAKE_PINS, false, 1UL << BAT_RELAY_PIN);
    return;
  }

  current_temp = temp;
  current_hum = hum;

  bool sent = false;
  if (wifiConnect()) {
    bool connected = false;
    for (int i = 0; i < 3; i++) {
      connected = mqttConnect();
      if (connected) break;
      delay(1000);
    }
    if (connected) {
      // Батерията се мери СЛЕД свързване: при boot/радиото има спад на напрежението.
      // Захранването е стабилно, затова няма допълнително изчакване;
      // adcScanBatteryVoltage() сам включва BAT_Relay и усреднява 8 проби.
      //current_bat = adcScanBatteryVoltage();  // svd
      // Battery is measured AFTER connecting: at boot/radio there is a voltage drop.
      // The power supply is stable, so there is no additional wait;
      // adcScanBatteryVoltage() itself enables BAT_Relay and averages 8 samples.

      // Discovery е retained; публикуваме го при всеки доклад, за да се
      // възстанови и ако HA/брокерът е бил рестартиран.
      // Discovery is retained; we publish it on every report so that
      // it is restored even if HA/broker was restarted.
      publishDiscovery();
      sent = publishSensors();
      mqttQos1Disconnect(wifiClient);
    }
  }

  WiFi.disconnect();
  delay(100);
  ledSet(false);

  // Задаваме нов прозорец около отчетената температура. При излизане от
  // него CHT8310 дърпа ALERT (P7) LOW и събужда BK7231N.
  // Set a new window around the reported temperature. When leaving
  // it, CHT8310 pulls ALERT (P7) LOW and wakes BK7231N.
  bool armed = cht8310Arm(temp, cfg.temp_change, hum, cfg.hum_change, convRate,
                              cfg.alert_debounce != 0);

  // При успех спим до heartbeat; при неуспех опитваме пак след 30 min.
  // On success sleep until heartbeat; on failure retry after 30 min.
  uint32_t sleepMs = sent ? heartbeatMs : RETRY_INTERVAL_MS;
  if (!armed) sleepMs = RETRY_INTERVAL_MS;
  deepSleepWake(sleepMs, WAKE_PINS, false, 1UL << BAT_RELAY_PIN);
}

void loop() {
  delay(1000);
}
