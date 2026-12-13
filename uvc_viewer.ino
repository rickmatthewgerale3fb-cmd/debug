// ESP32-S3 SuperMini: USB (UVC) webcam -> 1.44" 128x128 ST7735
// Libraries: ESP32_USB_Stream, JPEGDEC, Adafruit ST7735, Adafruit GFX
// Board: ESP32S3 Dev Module, USB CDC On Boot: Disabled, core 2.0.17 recommended
// Screen: LED=3V3 CS=10 RESET=8 A0=9 SDA=11 SCK=12

#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <JPEGDEC.h>
#include <esp_log.h>
#include <esp_debug_helpers.h>
#include <xtensa/xtensa_context.h>
#include "USB_STREAM.h"

#include <esp_idf_version.h>
#if ESP_IDF_VERSION_MAJOR >= 5
// Core 3.x no longer has this function, but ESP32_USB_Stream still calls it.
// The stub only lets it link; it does not make the library fully compatible.
extern "C" int hcd_port_set_fifo_bias(void *port, int bias) {
  (void)port; (void)bias;
  return 0;  // ESP_OK
}
#endif

#define TFT_CS   10
#define TFT_RST   8
#define TFT_DC    9
#define TFT_MOSI 11
#define TFT_SCK  12

#define BUF_SIZE (40 * 1024)

Adafruit_ST7735 tft(&SPI, TFT_CS, TFT_DC, TFT_RST);
JPEGDEC jpeg;
USB_STREAM *usb;

static uint16_t fb[128 * 128];
static uint8_t *jpgBuf;
static volatile size_t jpgLen = 0;   // non-zero = frame waiting
static int cropX, cropY, cropSide = 128;

// on-screen diagnostics (no serial adapter needed)
static volatile bool camConnected = false;
static volatile uint32_t rawFrames = 0, bigFrames = 0, badFrames = 0, lastBytes = 0;
static uint32_t decodeFails = 0;
static size_t modeCount = 0;
static char modes[4][12];

// Standard Huffman tables; many webcams omit them from MJPEG
static const uint8_t DHT[] = {
  0xFF,0xC4,0x00,0x1F,0x00,0x00,0x01,0x05,0x01,0x01,0x01,0x01,0x01,0x01,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x02,0x03,0x04,0x05,0x06,0x07,0x08,0x09,0x0A,
  0x0B,0xFF,0xC4,0x00,0xB5,0x10,0x00,0x02,0x01,0x03,0x03,0x02,0x04,0x03,0x05,0x05,
  0x04,0x04,0x00,0x00,0x01,0x7D,0x01,0x02,0x03,0x00,0x04,0x11,0x05,0x12,0x21,0x31,
  0x41,0x06,0x13,0x51,0x61,0x07,0x22,0x71,0x14,0x32,0x81,0x91,0xA1,0x08,0x23,0x42,
  0xB1,0xC1,0x15,0x52,0xD1,0xF0,0x24,0x33,0x62,0x72,0x82,0x09,0x0A,0x16,0x17,0x18,
  0x19,0x1A,0x25,0x26,0x27,0x28,0x29,0x2A,0x34,0x35,0x36,0x37,0x38,0x39,0x3A,0x43,
  0x44,0x45,0x46,0x47,0x48,0x49,0x4A,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5A,0x63,
  0x64,0x65,0x66,0x67,0x68,0x69,0x6A,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7A,0x83,
  0x84,0x85,0x86,0x87,0x88,0x89,0x8A,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9A,
  0xA2,0xA3,0xA4,0xA5,0xA6,0xA7,0xA8,0xA9,0xAA,0xB2,0xB3,0xB4,0xB5,0xB6,0xB7,0xB8,
  0xB9,0xBA,0xC2,0xC3,0xC4,0xC5,0xC6,0xC7,0xC8,0xC9,0xCA,0xD2,0xD3,0xD4,0xD5,0xD6,
  0xD7,0xD8,0xD9,0xDA,0xE1,0xE2,0xE3,0xE4,0xE5,0xE6,0xE7,0xE8,0xE9,0xEA,0xF1,0xF2,
  0xF3,0xF4,0xF5,0xF6,0xF7,0xF8,0xF9,0xFA,0xFF,0xC4,0x00,0x1F,0x01,0x00,0x03,0x01,
  0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x02,
  0x03,0x04,0x05,0x06,0x07,0x08,0x09,0x0A,0x0B,0xFF,0xC4,0x00,0xB5,0x11,0x00,0x02,
  0x01,0x02,0x04,0x04,0x03,0x04,0x07,0x05,0x04,0x04,0x00,0x01,0x02,0x77,0x00,0x01,
  0x02,0x03,0x11,0x04,0x05,0x21,0x31,0x06,0x12,0x41,0x51,0x07,0x61,0x71,0x13,0x22,
  0x32,0x81,0x08,0x14,0x42,0x91,0xA1,0xB1,0xC1,0x09,0x23,0x33,0x52,0xF0,0x15,0x62,
  0x72,0xD1,0x0A,0x16,0x24,0x34,0xE1,0x25,0xF1,0x17,0x18,0x19,0x1A,0x26,0x27,0x28,
  0x29,0x2A,0x35,0x36,0x37,0x38,0x39,0x3A,0x43,0x44,0x45,0x46,0x47,0x48,0x49,0x4A,
  0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5A,0x63,0x64,0x65,0x66,0x67,0x68,0x69,0x6A,
  0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7A,0x82,0x83,0x84,0x85,0x86,0x87,0x88,0x89,
  0x8A,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9A,0xA2,0xA3,0xA4,0xA5,0xA6,0xA7,
  0xA8,0xA9,0xAA,0xB2,0xB3,0xB4,0xB5,0xB6,0xB7,0xB8,0xB9,0xBA,0xC2,0xC3,0xC4,0xC5,
  0xC6,0xC7,0xC8,0xC9,0xCA,0xD2,0xD3,0xD4,0xD5,0xD6,0xD7,0xD8,0xD9,0xDA,0xE2,0xE3,
  0xE4,0xE5,0xE6,0xE7,0xE8,0xE9,0xEA,0xF2,0xF3,0xF4,0xF5,0xF6,0xF7,0xF8,0xF9,0xFA,
};

static void onFrame(uvc_frame_t *frame, void *) {
  rawFrames++;
  lastBytes = frame->data_bytes;
  if (frame->data_bytes > BUF_SIZE) { bigFrames++; return; }
  if (jpgLen || frame->data_bytes < 4) return;
  const uint8_t *src = (const uint8_t *)frame->data;
  if (src[0] != 0xFF || src[1] != 0xD8) { badFrames++; return; }

  // walk the headers to find SOS and check for DHT
  size_t i = 2, sos = 0;
  bool hasDht = false;
  while (i + 4 <= frame->data_bytes && src[i] == 0xFF) {
    uint8_t m = src[i + 1];
    if (m == 0xC4) hasDht = true;
    if (m == 0xDA) { sos = i; break; }
    i += 2 + ((src[i + 2] << 8) | src[i + 3]);
  }
  if (!sos) { badFrames++; return; }

  size_t len = frame->data_bytes;
  if (hasDht) {
    memcpy(jpgBuf, src, len);
  } else {
    memcpy(jpgBuf, src, sos);
    memcpy(jpgBuf + sos, DHT, sizeof(DHT));
    memcpy(jpgBuf + sos + sizeof(DHT), src + sos, len - sos);
    len += sizeof(DHT);
  }
  jpgLen = len;
}

// first screen pixel whose source position is at or after `edge`
static int firstDest(int edge, int origin) {
  if (edge <= origin) return 0;
  int d = ((edge - origin) * 128 + cropSide - 1) / cropSide;
  return d > 128 ? 128 : d;
}

// copy each decoded block into the centre-cropped, scaled 128x128 picture
static int drawBlock(JPEGDRAW *p) {
  int yEnd = firstDest(p->y + p->iHeight, cropY);
  int xStart = firstDest(p->x, cropX), xEnd = firstDest(p->x + p->iWidth, cropX);
  for (int dy = firstDest(p->y, cropY); dy < yEnd; dy++) {
    const uint16_t *row = p->pPixels + (cropY + dy * cropSide / 128 - p->y) * p->iWidth;
    for (int dx = xStart; dx < xEnd; dx++)
      fb[dy * 128 + dx] = row[cropX + dx * cropSide / 128 - p->x];
  }
  return 1;
}

static void onState(usb_stream_state_t event, void *) {
  camConnected = (event == STREAM_CONNECTED);
}

static void showDebug() {
  tft.fillScreen(ST77XX_BLACK);
  tft.setCursor(0, 0);
  tft.printf("up: %lus\n", (unsigned long)(millis() / 1000));
  tft.printf("usb: %s\n", camConnected ? "CONNECTED" : "no device");
  tft.printf("frames: %lu\n", (unsigned long)rawFrames);
  tft.printf("last: %lu B\n", (unsigned long)lastBytes);
  tft.printf("too big: %lu\n", (unsigned long)bigFrames);
  tft.printf("bad jpg: %lu\n", (unsigned long)badFrames);
  tft.printf("dec fail: %lu\n", (unsigned long)decodeFails);
  tft.printf("modes: %u\n", (unsigned)modeCount);
  for (size_t i = 0; i < modeCount && i < 4; i++) tft.println(modes[i]);
}

static void status(const char *msg) {
  tft.fillScreen(ST77XX_BLACK);
  tft.setCursor(4, 60);
  tft.print(msg);
  Serial.println(msg);
}

// switch to the smallest mode that is at least 120 px tall
static void pickSmallestMode() {
  size_t count = 0, current = 0;
  usb->uvcCamGetFrameListSize(&count, &current);
  modeCount = count;
  if (!count) return;
  uvc_frame_size_t *list = (uvc_frame_size_t *)malloc(count * sizeof(uvc_frame_size_t));
  if (!list) return;
  usb->uvcCamGetFrameSize(list);
  int best = -1;
  for (size_t i = 0; i < count; i++) {
    Serial.printf("mode %u: %ux%u\n", (unsigned)i, list[i].width, list[i].height);
    if (i < 4) snprintf(modes[i], sizeof(modes[i]), "%ux%u", list[i].width, list[i].height);
    if (list[i].height >= 120 &&
        (best < 0 || list[i].width * list[i].height < list[best].width * list[best].height))
      best = i;
  }
  if (best >= 0 && (size_t)best != current) {
    delay(200);
    usb->uvcCamSuspend(NULL);
    delay(100);
    usb->uvcCamFrameReset(list[best].width, list[best].height, FRAME_INTERVAL_FPS_15);
    usb->uvcCamResume(NULL);
  }
  free(list);
}

// ---------------- crash report (survives reboot) ----------------
#define CRASH_MAGIC 0x55AC0DE5
RTC_NOINIT_ATTR static uint32_t crashMagic;
RTC_NOINIT_ATTR static char lastAbort[128];
RTC_NOINIT_ATTR static char lastErr[2][80];
RTC_NOINIT_ATTR static uint32_t errCount;

RTC_NOINIT_ATTR static uint32_t exCause, exAddr, exBt[10], exDepth;
RTC_NOINIT_ATTR static char exTask[16];

// record where a memory fault happened
static void saveFault(void *p) {
  XtExcFrame *x = (XtExcFrame *)p;
  exCause = x->exccause;
  exAddr = x->excvaddr;
  strlcpy(exTask, pcTaskGetName(NULL), sizeof(exTask));
  esp_backtrace_frame_t f = {};
  f.pc = x->pc;
  f.sp = x->a1;
  f.next_pc = x->a0;
  exDepth = 0;
  while (exDepth < 10) {
    exBt[exDepth++] = (f.pc & 0x3FFFFFFF) | 0x40000000;
    if (!f.next_pc || !esp_backtrace_get_next_frame(&f)) break;
  }
}

extern "C" void __real_xt_unhandled_exception(void *frame);
extern "C" void __wrap_xt_unhandled_exception(void *frame) {
  saveFault(frame);
  __real_xt_unhandled_exception(frame);
}
extern "C" void __real_panicHandler(void *frame);
extern "C" void __wrap_panicHandler(void *frame) {
  saveFault(frame);
  __real_panicHandler(frame);
}

static int captureLog(const char *fmt, va_list args) {
  char line[160];
  int n = vsnprintf(line, sizeof(line), fmt, args);
  const char *p = strstr(line, ") ");
  strlcpy(lastErr[errCount % 2], p ? p + 2 : line, sizeof(lastErr[0]));
  errCount++;
  return n;
}

// used when built with -Wl,--wrap=panic_abort (see build.yml)
extern "C" void __real_panic_abort(const char *details);
extern "C" void __wrap_panic_abort(const char *details) {
  strlcpy(lastAbort, details, sizeof(lastAbort));
  __real_panic_abort(details);
}

static void clearCrash() {
  crashMagic = CRASH_MAGIC;
  lastAbort[0] = lastErr[0][0] = lastErr[1][0] = 0;
  errCount = 0;
  exDepth = exCause = exAddr = 0;
  exTask[0] = 0;
}

static void showLastReset() {
  esp_reset_reason_t r = esp_reset_reason();
  bool crashed = r == ESP_RST_PANIC || r == ESP_RST_BROWNOUT || r == ESP_RST_INT_WDT ||
                 r == ESP_RST_TASK_WDT || r == ESP_RST_WDT || r == ESP_RST_SW;
  if (crashed) {
    tft.fillScreen(ST77XX_BLACK);
    tft.setCursor(0, 0);
    tft.printf("RESET: %s\n", r == ESP_RST_BROWNOUT ? "BROWNOUT" :
                              r == ESP_RST_PANIC ? "CRASH" :
                              r == ESP_RST_SW ? "SOFTWARE" : "WATCHDOG");
    if (crashMagic == CRASH_MAGIC) {
      lastAbort[sizeof(lastAbort) - 1] = 0;
      lastErr[0][sizeof(lastErr[0]) - 1] = 0;
      lastErr[1][sizeof(lastErr[0]) - 1] = 0;
      tft.println(lastAbort);
      tft.println(lastErr[0]);
      tft.println(lastErr[1]);
      if (exDepth && exDepth <= 10) {
        exTask[sizeof(exTask) - 1] = 0;
        tft.printf("task: %s\n", exTask);
        tft.printf("cause %lu @%08lX\n", (unsigned long)exCause, (unsigned long)exAddr);
        for (uint32_t i = 0; i < exDepth; i++)
          tft.printf("%08lX%s", (unsigned long)exBt[i], (i & 1) ? "\n" : " ");
      }
    }
    delay(20000);   // time to take a photo
  }
  clearCrash();
}

void setup() {
  Serial.begin(115200);   // UART on TX/RX pins

  SPI.begin(TFT_SCK, -1, TFT_MOSI, TFT_CS);
  tft.initR(INITR_144GREENTAB);
  tft.setSPISpeed(27000000);
  tft.setRotation(3);      // 90 deg left
  showLastReset();
  esp_log_set_vprintf(captureLog);
  status("Starting...");

  uint8_t *xferA = (uint8_t *)heap_caps_malloc(BUF_SIZE, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  uint8_t *xferB = (uint8_t *)heap_caps_malloc(BUF_SIZE, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  uint8_t *frameBuf = (uint8_t *)malloc(BUF_SIZE);
  jpgBuf = (uint8_t *)malloc(BUF_SIZE + sizeof(DHT));
  if (!xferA || !xferB || !frameBuf || !jpgBuf) {
    status("No memory");
    while (true) delay(1000);
  }

  usb = new USB_STREAM();
  usb->uvcConfiguration(FRAME_RESOLUTION_ANY, FRAME_RESOLUTION_ANY, FRAME_INTERVAL_FPS_15,
                        BUF_SIZE, xferA, xferB, BUF_SIZE, frameBuf);
  usb->uvcCamRegisterCb(&onFrame, NULL);
  usb->registerState(&onState, NULL);
  status("Starting USB");
  usb->start();
  status("USB started");
}

void loop() {
  static uint32_t lastFrame = 0, lastDebug = 0, connectedAt = 0;
  static bool picked = false;

  if (!camConnected) {
    connectedAt = 0;
    picked = false;
  } else if (!connectedAt) {
    connectedAt = millis();
  } else if (!picked && millis() - connectedAt > 1000) {
    picked = true;
    pickSmallestMode();
  }

  if (!jpgLen) {
    // no picture for 3 s: show what the USB side is doing
    if (millis() - lastFrame > 3000 && millis() - lastDebug > 1000) {
      lastDebug = millis();
      showDebug();
    }
    delay(2);
    return;
  }

  if (jpeg.openRAM(jpgBuf, jpgLen, drawBlock)) {
    int w = jpeg.getWidth(), h = jpeg.getHeight();
    // decode as small as possible while keeping at least ~112 px of height
    int shortSide = w < h ? w : h;
    int div = 1, opt = 0;
    if (shortSide / 2 >= 112) { div = 2; opt = JPEG_SCALE_HALF; }
    if (shortSide / 4 >= 112) { div = 4; opt = JPEG_SCALE_QUARTER; }
    if (shortSide / 8 >= 112) { div = 8; opt = JPEG_SCALE_EIGHTH; }
    cropSide = shortSide / div;          // centre square, same scale both ways
    cropX = (w / div - cropSide) / 2;
    cropY = (h / div - cropSide) / 2;
    memset(fb, 0, sizeof(fb));
    if (jpeg.decode(0, 0, opt)) {
      tft.drawRGBBitmap(0, 0, fb, 128, 128);
      lastFrame = millis();
    } else {
      decodeFails++;
    }
    jpeg.close();
  } else {
    decodeFails++;
  }
  jpgLen = 0;
}
