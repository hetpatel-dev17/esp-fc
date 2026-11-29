#include "Field.h"

#ifdef ESPFC_OCEANLABZ_FIELD
#include "Model.h"
#include "FieldPage.h"
#include <Arduino.h>
#include <esp_bt.h>
#include <esp_bt_main.h>
#include <esp_gap_ble_api.h>
#include <WebServer.h>
#include <WiFi.h>
#include <atomic>
#include <soc/gpio_struct.h>

namespace Espfc::Field {
namespace {

constexpr int BootPin = 0;
constexpr int RgbPin = 48;
constexpr char AccessPoint[] = "ESP-FC Field";

enum class Session { Off, Starting, Active, Stopping };

struct GpsSnapshot
{
  bool present;
  bool fix;
  uint8_t fixType;
  uint8_t satellites;
  int32_t lat;
  int32_t lon;
  int32_t altitude;
  uint32_t accuracy;
};

std::atomic<Session> session{Session::Off};
portMUX_TYPE snapshotLock = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE ledLock = portMUX_INITIALIZER_UNLOCKED;
GpsSnapshot snapshot{};
char password[WirelessConfig::MAX_LEN + 1]{};
bool workerReady = false;

uint32_t cycles()
{
  uint32_t count;
  asm volatile("rsr.ccount %0" : "=a"(count));
  return count;
}

// The four motor outputs can occupy all S3 RMT TX channels. Drive the
// single pixel via GPIO on the radio worker, only while arming is inhibited.
void showLed(bool on)
{
  const uint32_t value = on ? 0x08000c : 0;
  const uint32_t mhz = getCpuFrequencyMhz();
  constexpr uint32_t mask = 1u << (RgbPin - 32);
  portENTER_CRITICAL(&ledLock);
  for(int bit = 23; bit >= 0; --bit)
  {
    const uint32_t start = cycles();
    GPIO.out1_w1ts.val = mask;
    const uint32_t high = mhz * ((value & (1u << bit)) ? 8 : 4) / 10;
    while(cycles() - start < high) {}
    GPIO.out1_w1tc.val = mask;
    while(cycles() - start < mhz * 125 / 100) {}
  }
  portEXIT_CRITICAL(&ledLock);
}

GpsSnapshot readSnapshot()
{
  portENTER_CRITICAL(&snapshotLock);
  const auto result = snapshot;
  portEXIT_CRITICAL(&snapshotLock);
  return result;
}

std::atomic<bool> beaconUp{false};

// Non-connectable BLE announcement. GPS coordinates stay behind WPA2.
void gapEvent(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t* params)
{
  if(event == ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT &&
     session.load() != Session::Stopping && params->adv_data_raw_cmpl.status == ESP_BT_STATUS_SUCCESS)
  {
    static esp_ble_adv_params_t settings{};
    settings.adv_int_min = 0x100;
    settings.adv_int_max = 0x180;
    settings.adv_type = ADV_TYPE_NONCONN_IND;
    settings.own_addr_type = BLE_ADDR_TYPE_PUBLIC;
    settings.channel_map = ADV_CHNL_ALL;
    settings.adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY;
    esp_ble_gap_start_advertising(&settings);
  }
  if(event == ESP_GAP_BLE_ADV_START_COMPLETE_EVT)
    beaconUp.store(params->adv_start_cmpl.status == ESP_BT_STATUS_SUCCESS);
}

void startBeacon()
{
  esp_bt_controller_config_t config = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
  if(esp_bt_controller_init(&config) != ESP_OK ||
     esp_bt_controller_enable(ESP_BT_MODE_BLE) != ESP_OK ||
     esp_bluedroid_init() != ESP_OK ||
     esp_bluedroid_enable() != ESP_OK ||
     esp_ble_gap_register_callback(gapEvent) != ESP_OK) return;

  static uint8_t data[]{2, 0x01, 0x06, 13, 0x09,
    'E','S','P','-','F','C',' ','F','i','e','l','d'};
  esp_ble_gap_config_adv_data_raw(data, sizeof(data));
}

bool stopBeacon()
{
  if(esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_ENABLED && esp_bluedroid_disable() != ESP_OK)
    return false;
  if(esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_INITIALIZED && esp_bluedroid_deinit() != ESP_OK)
    return false;
  if(esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_ENABLED && esp_bt_controller_disable() != ESP_OK)
    return false;
  if(esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_INITED && esp_bt_controller_deinit() != ESP_OK)
    return false;
  beaconUp.store(false);
  return true;
}

void worker(void*)
{
  WebServer web(80);
  web.on("/", HTTP_GET, [&] { web.send_P(200, "text/html; charset=utf-8", FieldPage); });
  web.on("/gps", HTTP_GET, [&] {
    const auto gps = readSnapshot();
    char position[110] = "null";
    if(gps.fix)
    {
      snprintf(position, sizeof(position),
        "{\"latE7\":%ld,\"lonE7\":%ld,\"altMm\":%ld,\"accuracyMm\":%lu}",
        long(gps.lat), long(gps.lon), long(gps.altitude), (unsigned long)gps.accuracy);
    }
    char json[224];
    snprintf(json, sizeof(json),
      "{\"present\":%s,\"fixType\":%u,\"satellites\":%u,\"position\":%s}",
      gps.present ? "true" : "false", unsigned(gps.fixType), unsigned(gps.satellites), position);
    web.sendHeader("Cache-Control", "no-store");
    web.send(200, "application/json", json);
  });

  bool apUp = false;
  uint32_t lastBlink = 0;
  bool lit = false;
  while(true)
  {
    switch(session.load())
    {
      case Session::Starting:
      {
        WiFi.persistent(false);
        apUp = strlen(password) >= 8 && WiFi.softAP(AccessPoint, password);
        if(apUp) web.begin();

        startBeacon();
        session.store(Session::Active);
        break;
      }
      case Session::Active:
        if(apUp) web.handleClient();
        if(millis() - lastBlink >= 300)
        {
          lastBlink = millis();
          lit = !lit;
          showLed(lit && (apUp || beaconUp.load()));
        }
        break;
      case Session::Stopping:
      {
        const bool bluetoothStopped = stopBeacon();
        if(apUp) web.stop();
        apUp = false;
        showLed(false);
        lit = false;
        // Keep arming inhibited until both radio stacks stop.
        const bool wifiStopped = WiFi.getMode() == WIFI_OFF || WiFi.mode(WIFI_OFF);
        if(bluetoothStopped && wifiStopped)
          session.store(Session::Off);
        break;
      }
      case Session::Off:
        break;
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

} // namespace

void begin()
{
  pinMode(BootPin, INPUT_PULLUP);
  pinMode(RgbPin, OUTPUT);
  digitalWrite(RgbPin, LOW);
  workerReady = xTaskCreatePinnedToCore(worker, "field", 8192, nullptr, 1, nullptr, 0) == pdPASS;
}

void update(const Model& model)
{
  if(!workerReady) return;

  static bool held = false;
  static bool handled = false;
  static uint32_t pressedAt = 0;
  if(digitalRead(BootPin) != LOW)
  {
    held = false;
    handled = false;
  }
  else if(!held)
  {
    held = true;
    pressedAt = millis();
    handled = model.isModeActive(MODE_ARMED);
  }
  else if(!handled && millis() - pressedAt >= 2500)
  {
    handled = true;
    const auto current = session.load();
    if(current == Session::Off && !model.isModeActive(MODE_ARMED) &&
       !model.areMotorsRunning() && !model.isFeatureActive(FEATURE_RX_SPI))
    {
      memcpy(password, model.config.wireless.pass, sizeof(password) - 1);
      session.store(Session::Starting);
    }
    else if(current == Session::Active)
    {
      session.store(Session::Stopping);
    }
  }

  if(session.load() == Session::Off) return;

  const auto& gps = model.state.gps;
  const bool fresh = gps.present && gps.lastMsgTs && uint32_t(micros() - gps.lastMsgTs) < 2000000;
  const GpsSnapshot next{
    fresh, fresh && gps.fix && gps.fixType == 3,
    uint8_t(fresh ? gps.fixType : 0), uint8_t(fresh ? gps.numSats : 0),
    gps.location.raw.lat, gps.location.raw.lon, gps.location.raw.height,
    gps.accuracy.horizontal
  };
  portENTER_CRITICAL(&snapshotLock);
  snapshot = next;
  portEXIT_CRITICAL(&snapshotLock);
}

bool inhibitsArming()
{
  return session.load() != Session::Off;
}
}
#endif
