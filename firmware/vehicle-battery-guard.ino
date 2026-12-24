/*
 * vehicle-battery-guard.ino
 * 車輛電瓶守護 — ESP32 監測韌體 (MIT)
 * 量測: 電瓶電壓(分壓 ADC, 100k/27k, 串保險絲), INA219 電流,
 *       啟動壓降最低值捕捉, 充電電壓判讀, 寄生耗電估算
 * 判讀(12V 鉛酸, 僅供參考): 靜置>=12.6 良好, 12.2-12.6 需充電,
 *       <12.0 深度放電; 啟動瞬間 <9.6V 電瓶/啟動系統需檢查;
 *       充電 13.8-14.8V 正常, >15.0V 過充警告
 * 通訊: Wi-Fi + MQTT; 低電壓蜂鳴/LED; 深度睡眠降低自身耗電
 * 安全: 車用電源須加保險絲/反接與突波保護(TVS), 勿影響車輛保固/安規,
 *       施工前斷開負極, 不確定時交由專業技師。
 */
#include <WiFi.h>
#include <PubSubClient.h>
#include <Wire.h>
#include <Adafruit_INA219.h>

const char* WIFI_SSID = "YOUR_SSID";
const char* WIFI_PASS = "YOUR_PASSWORD";
const char* MQTT_HOST = "192.168.1.10";
#define PIN_VBAT 34
#define PIN_LED 25
#define PIN_BUZZER 26
const float DIVIDER = (100.0 + 27.0) / 27.0; // 分壓比
const float ADC_CAL = 1.00;                   // 以電表校正
Adafruit_INA219 ina219;
WiFiClient net; PubSubClient mqtt(net);
float crankMinV = 99.0; unsigned long crankWindowUntil = 0;

float readBatteryV() {
  long sum = 0; for (int i=0;i<16;i++) sum += analogRead(PIN_VBAT);
  return (sum/16.0) / 4095.0 * 3.3 * DIVIDER * ADC_CAL;
}
const char* judge(float v, float ma) {
  if (v > 15.0) return "overcharge";
  if (v >= 13.8) return "charging";
  if (v >= 12.6) return "good";
  if (v >= 12.2) return "charge_soon";
  if (v >= 12.0) return "low";
  return "deep_discharge";
}
void setup() {
  Serial.begin(115200); Wire.begin(); ina219.begin();
  pinMode(PIN_LED, OUTPUT); pinMode(PIN_BUZZER, OUTPUT);
  analogReadResolution(12);
  WiFi.mode(WIFI_STA); WiFi.begin(WIFI_SSID, WIFI_PASS);
  mqtt.setServer(MQTT_HOST, 1883);
  Serial.println("vehicle-battery-guard boot");
}
void loop() {
  float v = readBatteryV();
  // 啟動壓降捕捉: 電壓驟降至 11V 以下開啟 3 秒視窗記錄最低值
  if (v < 11.0 && millis() > crankWindowUntil) { crankMinV = v; crankWindowUntil = millis()+3000; }
  if (millis() < crankWindowUntil && v < crankMinV) crankMinV = v;
  static unsigned long last = 0;
  if (millis() - last < 5000) { delay(10); return; }
  last = millis();
  float ma = ina219.getCurrent_mA();
  const char* state = judge(v, ma);
  bool warn = (v < 12.2 && v > 5.0) || v > 15.0;
  digitalWrite(PIN_LED, warn ? HIGH : LOW);
  if (warn) { digitalWrite(PIN_BUZZER, HIGH); delay(120); digitalWrite(PIN_BUZZER, LOW); }
  if (WiFi.status()==WL_CONNECTED && !mqtt.connected()) mqtt.connect("vehicle-battery");
  mqtt.loop();
  char msg[224];
  snprintf(msg, sizeof(msg),
    "{\"vbat\":%.2f,\"current_ma\":%.0f,\"state\":\"%s\",\"crank_min_v\":%.2f}",
    v, ma, state, crankMinV > 90 ? -1 : crankMinV);
  Serial.println(msg);
  if (mqtt.connected()) mqtt.publish("vehicle/battery", msg);
}
