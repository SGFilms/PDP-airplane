#include "esp_camera.h"
#include "SD_MMC.h"
#include "FS.h"

// ================== ПИНЫ ESP32-CAM (AI-Thinker) ==================
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

#define LED_PIN           33   // Красный светодиод на плате, АКТИВНЫЙ НИЗКИЙ уровень

// ================== ПАРАМЕТРЫ СЪЁМКИ ==================
const unsigned long CAPTURE_INTERVAL_MS = 700;  // интервал между снимками
const int  JPEG_QUALITY    = 10;   // 0-63, меньше = лучше
const int  AEC_VALUE       = 600;  // выдержка (OV3660: 0-1536, OV2640: 0-1200)
const int  AGC_GAIN        = 3;    // усиление (0-30)
const int  WB_MODE         = 2;    // 2 = Cloudy

// ================== СЛУЖЕБНОЕ ==================
int photoCounter = 0;

// ---- Индикация ошибок светодиодом (активный низкий уровень) ----
void ledOn()  { digitalWrite(LED_PIN, LOW);  }
void ledOff() { digitalWrite(LED_PIN, HIGH); }

void fatalBlink(int blinksPerCycle, int periodMs) {
  pinMode(LED_PIN, OUTPUT);
  while (true) {
    for (int i = 0; i < blinksPerCycle; i++) {
      ledOn();  delay(periodMs);
      ledOff(); delay(periodMs);
    }
    delay(1500);
  }
}

// ---- Поиск максимального номера файла на карте (чтобы не перезаписывать) ----
int findMaxPhotoIndex() {
  File root = SD_MMC.open("/");
  if (!root) return -1;

  int maxIdx = -1;
  File f = root.openNextFile();
  while (f) {
    if (!f.isDirectory()) {
      const char *name = f.name();
      // имя может быть "/photo_00042.jpg" или "photo_00042.jpg"
      const char *p = strstr(name, "photo_");
      if (p) {
        int idx = -1;
        if (sscanf(p, "photo_%d.jpg", &idx) == 1 && idx > maxIdx) {
          maxIdx = idx;
        }
      }
    }
    f.close();
    f = root.openNextFile();
  }
  root.close();
  return maxIdx;
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("=== ESP32-CAM autonomous photo logger ===");

  pinMode(LED_PIN, OUTPUT);
  ledOff();

  // ---------------- SD-КАРТА ----------------
  if (!SD_MMC.begin("/sdcard", true)) {   // true = 1-битный режим (надёжнее)
    Serial.println("SD mount FAILED");
    fatalBlink(1, 150);   // 1 короткое мигание = ошибка SD
  }
  Serial.println("SD card mounted");

  // Продолжаем нумерацию с последнего снимка на карте
  int lastIdx = findMaxPhotoIndex();
  photoCounter = (lastIdx >= 0) ? (lastIdx + 1) : 1;
  Serial.printf("Last photo index on card: %d, starting from: %d\n", lastIdx, photoCounter);

  // ---------------- КАМЕРА ----------------
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size   = FRAMESIZE_QXGA;   // 2048x1536 для OV3660
  config.jpeg_quality = JPEG_QUALITY;
  config.fb_count     = 2;
  config.fb_location  = CAMERA_FB_IN_PSRAM;
  config.grab_mode    = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init FAILED 0x%x\n", err);
    fatalBlink(3, 100);   // 3 быстрых мигания = ошибка камеры
  }

  sensor_t *s = esp_camera_sensor_get();
  Serial.printf("Sensor PID: 0x%02X\n", s->id.PID);

  // Если сенсор оказался OV2640 — переключаем на его максимальное разрешение
  if (s->id.PID == OV2640_PID) {
    s->set_framesize(s, FRAMESIZE_UXGA);   // 1600x1200
    Serial.println("OV2640 detected -> FRAMESIZE_UXGA");
  } else if (s->id.PID == OV3660_PID) {
    Serial.println("OV3660 detected -> FRAMESIZE_QXGA");
  } else {
    Serial.println("Unknown sensor, keeping default frame size");
  }

  // ---------------- РУЧНАЯ ЭКСПОЗИЦИЯ И УСИЛЕНИЕ ----------------
  s->set_exposure_ctrl(s, 0);   // AEC выключен -> ручная выдержка
  s->set_aec_value(s, AEC_VALUE);
  s->set_gain_ctrl(s, 0);       // AGC выключен -> ручное усиление
  s->set_agc_gain(s, AGC_GAIN);

  // ---------------- ФИКСИРОВАННЫЙ БАЛАНС БЕЛОГО ----------------
  s->set_awb_gain(s, 1);
  s->set_wb_mode(s, WB_MODE);   // 2 = Cloudy

  // ---------------- ОТКЛЮЧЕНИЕ КОРРЕКЦИЙ ----------------
  s->set_bpc(s, 0);
  s->set_wpc(s, 0);
  s->set_lenc(s, 0);

  // Опционально: ориентация (раскомментируйте при необходимости)
  // s->set_vflip(s, 1);
  // s->set_hmirror(s, 1);

  Serial.println("Camera configured. Capture loop started.");
  ledOn();
  delay(300);
  ledOff();
}

void loop() {
  unsigned long startTime = millis();

  // Имя файла: /photo_00001.jpg (5 цифр -> до 99 999 снимков)
  char filename[32];
  sprintf(filename, "/photo_%05d.jpg", photoCounter);

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("Capture FAILED");
    delay(100);   // не крутимся в холостом цикле слишком быстро
    return;
  }

  File file = SD_MMC.open(filename, FILE_WRITE);
  if (!file) {
    Serial.printf("Open FAILED: %s\n", filename);
  } else {
    size_t written = file.write(fb->buf, fb->len);
    file.close();
    if (written == fb->len) {
      Serial.printf("Saved %s (%u bytes)\n", filename, (unsigned)fb->len);
      photoCounter++;
    } else {
      Serial.printf("Write INCOMPLETE %s (%u/%u)\n",
                    filename, (unsigned)written, (unsigned)fb->len);
    }
  }

  esp_camera_fb_return(fb);

  // Выдерживаем интервал с учётом времени на захват и запись
  unsigned long elapsed = millis() - startTime;
  if (elapsed < CAPTURE_INTERVAL_MS) {
    delay(CAPTURE_INTERVAL_MS - elapsed);
  }
}