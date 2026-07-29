#pragma once
#include <cstdint>

// SD card (SPI) on the XIAO: MISO=D8/GPIO8, SCK=D9/GPIO9, MOSI=D10/GPIO10,
// CS=D3/GPIO5 (see the pin constants at the top of sdlog.cpp). Mounts FATFS so
// the device can log rides offline, with no phone connected.
namespace motonav::sd {

bool begin();                  // init SPI + mount the card; true if mounted
bool mounted();
uint64_t sizeMB();             // card capacity, MB
void logLine(const char* s);   // append a line to the current ride file
void startRide(uint32_t id);   // open a new ride file (id from a boot counter)
void flush();                  // flush + fsync buffered writes to the card
uint32_t bytesWritten();       // bytes logged to the current ride file
bool writeOk();                // write→fsync→read-back self-test passed
void dumpRides();              // list ride files + print the newest over serial

}  // namespace motonav::sd
