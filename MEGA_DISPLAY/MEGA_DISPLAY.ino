// ============================================================
// TIBURON AUV — Mega TFT Telemetry Dashboard (Receiver, display-only)
// Receives MegaTelemetry packets from Pico over Serial1 (RX1)
//
// SD card has moved to the Pico (which now logs locally in
// PICO_TELEMETRY_TX.ino). The Mega no longer touches SD at all —
// it is purely a receive-and-display node now.
//
// FIXES APPLIED:
//   - Ring-buffer stream parser replaces the fragile
//     `available() >= sizeof(struct)` approach. Old approach
//     dropped packets whenever bytes arrived split across
//     two loop() cycles (very common at 50Hz / 115200 baud).
//   - Checksum math fixed: excludes header (bytes 0-1) AND
//     checksum field itself (last 2 bytes), matching Pico side.
//   - static_assert on struct size catches layout drift at
//     compile time — the earlier "117 byte" crash is impossible
//     to repeat without the assert screaming first.
//   - Baud set to 115200 (was 460800 which corrupted data
//     over a jumper wire acting as an antenna).
//   - RX pin is Mega Serial1 = Pin 19 (RX1). Do NOT remap.
// ============================================================

#include <MCUFRIEND_kbv.h>
#include <Adafruit_GFX.h>

// ==========================================
// 1. HARDWARE SETUP
// ==========================================
MCUFRIEND_kbv tft;

const int RED_PIN   = 44;
const int GREEN_PIN = 45;
const int BLUE_PIN  = 46;

// High-Contrast Color Palette
#define UI_BG         0x0000   // Pure Black
#define UI_BAR_BG     0x4A49   // Mid-Grey
#define UI_MUTED      0xBDF7   // Light Silver
#define UI_CYAN       0x07FF   // Neon Cyan
#define UI_YELLOW     0xFFE0   // Neon Yellow
#define UI_PINK       0xF81F   // Magenta
#define UI_GREEN      0x07E0   // Pure Green
#define UI_RED        0xF800   // Pure Red
#define UI_ORANGE     0xFD20   // Bright Orange

// ==========================================
// 2. PACKET DEFINITION
// Must be byte-for-byte identical to Pico side.
// ==========================================
struct __attribute__((packed)) MegaTelemetry {
  uint16_t header;           // 0xAA55
  float    depth;
  float    yaw, pitch, roll;
  float    u_surge, u_sway, u_heave, u_roll, u_pitch, u_yaw;
  float    kp_arr[6];
  float    ki_arr[6];
  float    kd_arr[6];
  uint8_t  link_ok;
  uint16_t checksum;
};

// If this fires, fix the struct — do NOT just change the number.
static_assert(sizeof(MegaTelemetry) == 117,
  "MegaTelemetry size mismatch! Pico and Mega structs have drifted.");

// ==========================================
// 3. RING-BUFFER STREAM PARSER
// Reads one byte at a time from Serial1.
// Scans for 0xAA 0x55 header, then accumulates
// exactly sizeof(MegaTelemetry) bytes, verifies
// checksum, then copies to auvData.
// Handles any byte-boundary split gracefully.
// ==========================================
static const size_t PKT_SIZE = sizeof(MegaTelemetry);

// Parser state machine
enum ParserState { HUNT_AA, HUNT_55, COLLECT };
static ParserState parserState = HUNT_AA;
static uint8_t     rxBuf[PKT_SIZE];
static size_t      rxIdx = 0;

uint16_t computeChecksum(const uint8_t* buf, size_t len) {
  uint16_t cs = 0;
  for (size_t i = 2; i < len - 2; i++) cs += buf[i];
  return cs;
}

// ==========================================
// 4. GLOBAL STATE
// ==========================================
MegaTelemetry auvData;
uint32_t last_rx_time = 0;
bool     isInitialDraw = true;
uint32_t boot_time    = 0;
uint32_t goodPkts     = 0;
uint32_t badPkts      = 0;

// ==========================================
// 5. HELPERS
// ==========================================
void setLED(int r, int g, int b) {
  analogWrite(RED_PIN, r);
  analogWrite(GREEN_PIN, g);
  analogWrite(BLUE_PIN, b);
}

void printPadded(int num) {
  if (num < 10) tft.print("0");
  tft.print(num);
}

// ==========================================
// 6. SETUP
// ==========================================
void setup() {
  Serial.begin(115200);    // USB debug
  Serial1.begin(115200);   // Pico → Mega link (RX1 = Pin 19)

  pinMode(RED_PIN, OUTPUT);
  pinMode(GREEN_PIN, OUTPUT);
  pinMode(BLUE_PIN, OUTPUT);
  setLED(255, 100, 0);     // Orange = booting

  // TFT init
  uint16_t ID = tft.readID();
  if (ID == 0xD3D3) ID = 0x9486;
  tft.begin(ID);
  tft.setRotation(1);      // Landscape 480×320

  memset(&auvData, 0, sizeof(MegaTelemetry));
  boot_time = millis();

  Serial.print("[MEGA] Packet size: ");
  Serial.println(PKT_SIZE);
  Serial.println("[MEGA] Ready. Waiting for Pico packets on Serial1 (Pin 19).");
}

// ==========================================
// 7. STREAM PARSER — call every loop()
// ==========================================
void parseSerial() {
  while (Serial1.available()) {
    uint8_t b = Serial1.read();

    switch (parserState) {

      case HUNT_AA:
        if (b == 0xAA) {
          rxBuf[0]    = b;
          parserState = HUNT_55;
        }
        break;

      case HUNT_55:
        if (b == 0x55) {
          rxBuf[1]    = b;
          rxIdx       = 2;
          parserState = COLLECT;
        } else if (b == 0xAA) {
          // Could be start of a new header — stay ready
          rxBuf[0] = b;
        } else {
          parserState = HUNT_AA;
        }
        break;

      case COLLECT:
        rxBuf[rxIdx++] = b;
        if (rxIdx == PKT_SIZE) {
          // Full packet received — verify checksum
          uint16_t computed = computeChecksum(rxBuf, PKT_SIZE);
          uint16_t received = rxBuf[PKT_SIZE - 2] | (rxBuf[PKT_SIZE - 1] << 8);

          if (computed == received) {
            memcpy(&auvData, rxBuf, PKT_SIZE);
            last_rx_time = millis();
            goodPkts++;
          } else {
            badPkts++;
            Serial.print("[MEGA] Checksum FAIL. Got=0x");
            Serial.print(received, HEX);
            Serial.print(" Calc=0x");
            Serial.println(computed, HEX);
          }
          parserState = HUNT_AA;  // Always reset after a full frame
        }
        break;
    }
  }
}

// ==========================================
// 8. TUNING MATRIX DASHBOARD
// ==========================================
void drawHealthDashboard() {
  if (isInitialDraw) {
    tft.fillScreen(UI_BG);

    // Header bar
    tft.drawLine(0, 35, 480, 35, UI_BAR_BG);
    tft.setCursor(10, 10);
    tft.setTextColor(UI_PINK);
    tft.setTextSize(2);
    tft.print("TIBURON : 6-DoF TUNING MATRIX");

    // Center divider
    tft.drawLine(200, 35, 200, 290, UI_BAR_BG);

    // Left column label
    tft.setCursor(10, 45);
    tft.setTextColor(UI_MUTED);
    tft.setTextSize(1);
    tft.print("PID EFFORT");

    // DoF row labels (static — drawn once)
    const char* dof_labels[] = {"SUR:", "SWA:", "HEA:", "ROL:", "PIT:", "YAW:"};
    for (int i = 0; i < 6; i++) {
      tft.setCursor(10, 90 + i * 32);
      tft.setTextColor(UI_MUTED);
      tft.setTextSize(2);
      tft.print(dof_labels[i]);
    }

    // Right column label + table headers
    tft.setCursor(215, 45);
    tft.setTextColor(UI_MUTED);
    tft.setTextSize(1);
    tft.print("ACTIVE GAINS");

    tft.setTextSize(2);
    tft.setCursor(235, 60); tft.setTextColor(UI_YELLOW); tft.print("Kp");
    tft.setCursor(320, 60); tft.setTextColor(UI_YELLOW); tft.print("Ki");
    tft.setCursor(405, 60); tft.setTextColor(UI_YELLOW); tft.print("Kd");

    isInitialDraw = false;
  }

  // ── Dynamic updates (flicker-free) ──────────────────────

  // State badge (top right)
  tft.setTextSize(2);
  tft.setCursor(330, 10);
  tft.setTextColor(TFT_WHITE, UI_BG);
  tft.print("D:");
  tft.print(auvData.depth, 1);
  tft.print("m  ");

  // PID effort bars (left column)
  float efforts[6] = {
    auvData.u_surge, auvData.u_sway,  auvData.u_heave,
    auvData.u_roll,  auvData.u_pitch, auvData.u_yaw
  };
  tft.setTextSize(2);
  for (int i = 0; i < 6; i++) {
    tft.setCursor(70, 90 + i * 32);
    tft.setTextColor(efforts[i] >= 0 ? UI_CYAN : UI_ORANGE, UI_BG);
    if (efforts[i] >= 0) tft.print("+");
    tft.print(efforts[i], 2);
    tft.print("   ");
  }

  // Gain matrix (right column)
  tft.setTextSize(2);
  for (int i = 0; i < 6; i++) {
    int y = 90 + i * 32;
    tft.setCursor(220, y); tft.setTextColor(TFT_WHITE, UI_BG);
    tft.print(auvData.kp_arr[i], 2); tft.print("   ");

    tft.setCursor(305, y); tft.setTextColor(TFT_WHITE, UI_BG);
    tft.print(auvData.ki_arr[i], 2); tft.print("   ");

    tft.setCursor(390, y); tft.setTextColor(TFT_WHITE, UI_BG);
    tft.print(auvData.kd_arr[i], 2); tft.print("   ");
  }

  // Footer — link status
  tft.fillRect(0, 290, 480, 30, UI_BG);
  bool mega_link_ok = (millis() - last_rx_time <= 1000);
  tft.setCursor(10, 295);
  tft.setTextSize(1);

  if (!mega_link_ok) {
    tft.setTextColor(UI_RED, UI_BG);
    tft.print("PICO LINK: LOST  ");
  } else if (auvData.link_ok == 0) {
    tft.setTextColor(UI_YELLOW, UI_BG);
    tft.print("PI LINK: LOST    ");
  } else {
    tft.setTextColor(UI_GREEN, UI_BG);
    tft.print("ALL LINKS: OK    ");
  }

  // Packet health counters
  tft.setCursor(180, 295);
  tft.setTextColor(UI_MUTED, UI_BG);
  tft.print("OK:");
  tft.print(goodPkts);
  tft.print(" BAD:");
  tft.print(badPkts);
  tft.print("  ");

  // Uptime clock
  uint32_t uptime = (millis() - boot_time) / 1000;
  tft.setCursor(370, 295);
  tft.setTextColor(UI_MUTED, UI_BG);
  tft.print("T+");
  printPadded(uptime / 3600);
  tft.print(":");
  printPadded((uptime % 3600) / 60);
  tft.print(":");
  printPadded(uptime % 60);
}

// ==========================================
// 9. MAIN LOOP
// ==========================================
void loop() {
  // Parse all available bytes from Serial1 every cycle
  parseSerial();

  // Physical RGB LED
  // (SD status removed — Mega no longer owns the SD card)
  if (millis() - last_rx_time > 1000) {
    setLED(255, 0, 0);        // Red = no data from Pico
  } else {
    setLED(0, 255, 0);        // Green = receiving OK
  }

  // 10 Hz screen refresh (non-blocking)
  static uint32_t last_tft = 0;
  if (millis() - last_tft >= 100) {
    last_tft = millis();
    drawHealthDashboard();
  }
}
