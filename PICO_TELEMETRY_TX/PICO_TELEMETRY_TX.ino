// ============================================================
// TIBURON AUV — Pico Telemetry Transmitter + SD Logger
// Sends MegaTelemetry packets over UART1 (GP8=TX) to Mega,
// and logs the same data locally to an SD card on the Pico.
// (SD card moved from Mega to Pico — Mega is now display-only.)
//
// FIXES APPLIED:
//   - NO watchdog (was causing reboot loops during ESC arming)
//   - Uses Serial2 (UART1 on RP2040) → GP8=TX, GP9=RX
//     GP8 is strictly UART1, not UART0. Using Serial1/UART0
//     on GP8 caused a kernel panic and vanishing COM port.
//   - Checksum computed correctly over payload bytes only
//     (excludes header bytes and checksum field itself)
//   - Packet struct is __attribute__((packed)) and matches
//     Mega side exactly — static_assert guards both sides
//   - Baud rate set to 115200 (safe over jumper wire length)
//     460800 caused signal corruption on unshielded wire
//
// SD LOGGING NOTES:
//   - Uses SdFat over the Pico's default SPI0 pins:
//     GP18=SCK, GP19=MOSI, GP16=MISO, GP17=CS (change SD_CS_PIN
//     below if your wiring differs).
//   - Logging runs on Core 0 in the same loop as the UART send,
//     so it stays in lockstep with what's transmitted to the Mega.
//   - If the SD card fails/is absent, logging is skipped but
//     telemetry TX continues unaffected — SD should never be
//     able to stall the send loop.
// ============================================================

#include <Arduino.h>
#include <SPI.h>
#include "SdFat.h"

// ── Packet Definition ────────────────────────────────────────
// Must be byte-for-byte identical on Mega side.
// static_assert below will catch any mismatch at compile time.
struct __attribute__((packed)) MegaTelemetry {
  uint16_t header;          // Fixed: 0xAA55
  float    depth;
  float    yaw, pitch, roll;
  float    u_surge, u_sway, u_heave, u_roll, u_pitch, u_yaw;
  float    kp_arr[6];
  float    ki_arr[6];
  float    kd_arr[6];
  uint8_t  link_ok;         // 1 = Pi link healthy, 0 = lost
  uint16_t checksum;        // Sum of all bytes between header and checksum
};

// Compile-time size guard — if this fails, struct layout drifted
static_assert(sizeof(MegaTelemetry) == 117,
  "MegaTelemetry size mismatch! Check struct padding/alignment.");

// ── SD Card Setup ─────────────────────────────────────────────
// SD is now physically on the Pico. Uses Pico SPI0 default pins;
// only CS needs a free GPIO — adjust if your wiring differs.
SdFat  sd;
SdFile logFile;
const uint8_t SD_CS_PIN = 17;
bool   sd_ok = false;
uint32_t pktCount = 0;

// ── UART Pin Assignment ──────────────────────────────────────
// Serial2 = UART1 on RP2040
// GP8  → TX  (connect to Mega RX1, Pin 19)
// GP9  → RX  (unused for now, but defined for completeness)
#define MEGA_SERIAL Serial2
#define TX_BAUD     115200

// ── Timing ──────────────────────────────────────────────────
#define SEND_INTERVAL_MS 20   // 50 Hz

// ── Globals ─────────────────────────────────────────────────
MegaTelemetry txPacket;
uint32_t lastSendTime = 0;

// ── Checksum ────────────────────────────────────────────────
// Sums bytes from index 2 (after header) up to but NOT including
// the last 2 checksum bytes.
uint16_t computeChecksum(const uint8_t* buf, size_t len) {
  uint16_t cs = 0;
  // buf[0..1] = header (0xAA, 0x55) → excluded
  // buf[len-2..len-1] = checksum field → excluded
  for (size_t i = 2; i < len - 2; i++) {
    cs += buf[i];
  }
  return cs;
}

// ── Fill packet with real data ───────────────────────────────
// Replace the dummy values below with your actual sensor reads
// and PID outputs from Core 0.
void fillPacket() {
  // ---- State (replace with real sensor values) ----
  txPacket.depth = 1.25f;        // metres
  txPacket.yaw   = 45.0f;        // degrees
  txPacket.pitch = 2.3f;
  txPacket.roll  = -1.1f;

  // ---- PID Efforts (replace with real PID outputs) ----
  txPacket.u_surge = 0.55f;
  txPacket.u_sway  = -0.20f;
  txPacket.u_heave = 0.10f;
  txPacket.u_roll  = 0.02f;
  txPacket.u_pitch = -0.05f;
  txPacket.u_yaw   = 0.33f;

  // ---- Gains (replace with your live PID gain arrays) ----
  for (int i = 0; i < 6; i++) {
    txPacket.kp_arr[i] = 1.0f + i * 0.1f;
    txPacket.ki_arr[i] = 0.05f;
    txPacket.kd_arr[i] = 0.5f + i * 0.05f;
  }

  // ---- Link flag (set to 1 if Pi/ROS link is alive) ----
  txPacket.link_ok = 1;
}

// ── Setup ────────────────────────────────────────────────────
void setup() {
  // Debug serial (USB) — only used for local prints during dev
  Serial.begin(115200);

  // UART1 to Mega — pin assignment must match RP2040 datasheet
  // Serial2 defaults to GP8(TX)/GP9(RX) on arduino-pico core
  MEGA_SERIAL.begin(TX_BAUD);

  // Stamp the header — never changes
  txPacket.header = 0xAA55;

  // SD init — logging now happens locally on the Pico
  if (!sd.begin(SD_CS_PIN, SD_SCK_MHZ(4))) {
    sd_ok = false;
    Serial.println("[PICO] SD init failed. Logging disabled, TX continues.");
  } else {
    sd_ok = true;
    if (logFile.open("tune_log.csv", O_RDWR | O_CREAT | O_AT_END)) {
      if (logFile.fileSize() == 0) {
        logFile.println("Time,Depth,Yaw,Pitch,Roll,"
                        "U_Sur,U_Swa,U_Hea,U_Rol,U_Pit,U_Yaw,"
                        "Kp0,Ki0,Kd0,Link,PktCount");
        logFile.sync();
      }
      Serial.println("[PICO] SD log ready: tune_log.csv");
    } else {
      sd_ok = false;
      Serial.println("[PICO] SD present but failed to open log file.");
    }
  }

  Serial.println("[PICO] Telemetry TX ready. Sending at 50Hz on GP8.");
}

// ── SD Logging ───────────────────────────────────────────────
// Mirrors what's on the wire to Mega, straight to CSV.
void logToSD() {
  if (!sd_ok || !logFile.isOpen()) return;

  logFile.print(millis());              logFile.print(",");
  logFile.print(txPacket.depth, 3);     logFile.print(",");
  logFile.print(txPacket.yaw, 2);       logFile.print(",");
  logFile.print(txPacket.pitch, 2);     logFile.print(",");
  logFile.print(txPacket.roll, 2);      logFile.print(",");
  logFile.print(txPacket.u_surge, 2);   logFile.print(",");
  logFile.print(txPacket.u_sway, 2);    logFile.print(",");
  logFile.print(txPacket.u_heave, 2);   logFile.print(",");
  logFile.print(txPacket.u_roll, 2);    logFile.print(",");
  logFile.print(txPacket.u_pitch, 2);   logFile.print(",");
  logFile.print(txPacket.u_yaw, 2);     logFile.print(",");
  logFile.print(txPacket.kp_arr[0], 3); logFile.print(",");
  logFile.print(txPacket.ki_arr[0], 3); logFile.print(",");
  logFile.print(txPacket.kd_arr[0], 3); logFile.print(",");
  logFile.print(txPacket.link_ok);      logFile.print(",");
  logFile.println(pktCount);
  logFile.sync();
}

// ── Loop ─────────────────────────────────────────────────────
void loop() {
  uint32_t now = millis();

  if (now - lastSendTime >= SEND_INTERVAL_MS) {
    lastSendTime = now;

    // 1. Fill in latest sensor / PID data
    fillPacket();

    // 2. Compute checksum over the packet buffer
    uint8_t* buf = reinterpret_cast<uint8_t*>(&txPacket);
    txPacket.checksum = computeChecksum(buf, sizeof(MegaTelemetry));

    // 3. Blast the raw bytes out
    MEGA_SERIAL.write(buf, sizeof(MegaTelemetry));
    pktCount++;

    // 4. Log the same data locally to SD
    logToSD();

    // 5. Optional debug print (disable in production to save time)
    Serial.print("[PICO] Sent packet #");
    Serial.println(pktCount);
  }

  // Add your Core 0 PID / sensor read tasks here.
  // Keep them non-blocking (no delay()).
}
