/*
  health.h - Declarations for the reliability telemetry in health.ino

  The Arduino builder concatenates the main .ino first and the other .ino
  tabs after it in alphabetical order, and only auto-generates function
  prototypes - not enums or variables. Anything used across tabs (the phase
  enum, the breadcrumb struct and its instance) therefore has to live in a
  header included from the main sketch.
*/

#ifndef HEALTH_H
#define HEALTH_H

#include <stdint.h>

enum healthPhaseId : uint32_t
{
  HEALTH_PHASE_NONE = 0,
  HEALTH_PHASE_SETUP_START,
  HEALTH_PHASE_SD_BEGIN,
  HEALTH_PHASE_SETTINGS_LOADED,
  HEALTH_PHASE_BOOT_RECORDED,
  HEALTH_PHASE_DATA_LOGGING,
  HEALTH_PHASE_SENSORS,
  HEALTH_PHASE_READY,
  HEALTH_PHASE_LOOP,
  HEALTH_PHASE_SD_WRITE,
  HEALTH_PHASE_ROTATE,
  HEALTH_PHASE_POWER_DOWN,
  HEALTH_PHASE_SLEEP,
};

struct struct_healthBreadcrumb
{
  uint32_t magic;          // HEALTH_BREADCRUMB_MAGIC when the contents are meaningful
  uint32_t phase;          // Last healthPhase reached (see healthPhaseName)
  uint32_t beats;          // Heartbeat counter (increments once per loop)
  uint32_t lastBeatMs;     // millis() at the last heartbeat
  uint32_t maxWriteUs;     // Worst single gnssDataFile.write() in this session
  uint32_t writes;         // Number of gnssDataFile.write() calls this session
  uint32_t feeds;          // Watchdog feeds this session
  uint16_t bufferHighWater;// Worst GPS file-buffer fill seen
  uint16_t reserved;
};

// Defined in health.ino in a section that survives resets (not power cycles).
extern struct_healthBreadcrumb healthBreadcrumb;

// Cumulative count of NMEA sentences received with a bad checksum (callbacks.ino)
extern uint32_t healthNmeaBadChecksums;

// Cumulative count of GNSS hard power cycles (Sensors.ino hardResetGNSS)
extern uint32_t healthGnssPowerCycles;

// Result code of the last atomic CFG-GNSS constellation write (Sensors.ino):
// 0=not attempted, 1=poll failed, 2=malformed response, 3=missing blocks,
// 4=over the 3-constellation limit, 5=write ACKed, 6=write NACKed/failed
extern uint8_t healthGnssCfgResult;

// Bitmask of constellations the module reported enabled after configuration
// (bit per u-blox gnssId: GPS=0, SBAS=1, GAL=2, BDS=3, QZSS=5, GLO=6;
//  GPS+GAL+GLO = 0x45)
extern uint8_t healthGnssEnabledMask;

// Same mask re-polled after the post-GAL-change hardware reset (0xFF = no reset)
extern uint8_t healthGnssMaskPostReset;

// UBX-MON-GNSS fields (Sensors.ino readMaxConcurrentGnss): supported and
// enabled bitmasks (bit per gnssId: GPS=0, SBAS=1, GAL=2, BDS=3, QZSS=5, GLO=6)
// and the max concurrent GNSS ('simultaneous')
extern uint8_t healthMonSupported;
extern uint8_t healthMonEnabled;
extern uint8_t healthGnssSimultaneous;

// CFG-GNSS flags word of the Galileo block (gnssId=2), latest poll; and the
// same after the post-GAL-change hardware reset
extern uint32_t healthGalFlags;
extern uint32_t healthGalFlagsPostReset;

// NMEA protocol version byte (UBX-CFG-NMEA payload[1]) as polled/set
extern uint8_t healthNmeaVer;

void healthPhase(uint32_t phase);
void healthArmEarlyWatchdog(void);
void healthOnBoot(void);
void healthTick(void);
void healthNoteWrite(uint32_t elapsedUs, uint16_t bytes);
void healthNoteSync(uint32_t elapsedUs);
void healthNoteBuffer(uint16_t fill);
void healthNoteFeed(void);
void healthMarkSessionOpen(const char *fileName);
void healthMarkSessionClean(void);
uint32_t healthResetStatus(void);
bool healthBreadcrumbValid(uint32_t resetStatus);
const char *healthPhaseName(uint32_t phase);
uint32_t healthFreeRam(void);

#endif // HEALTH_H
