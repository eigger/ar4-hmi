/*  AR4 Robot Control Software - SD Card Header
    Copyright (c) 2024, Chris Annin
    All rights reserved.
*/

#ifndef SDCARD_H
#define SDCARD_H

#include <Arduino.h>
#include <SD.h>
#include <SPI.h>

//=============================================================================
// FUNCTION DECLARATIONS
//=============================================================================

/// Write data to SD card file
void writeSD(String filename, String info);

/// Delete file from SD card
void deleteSD(String filename);

/// Print directory contents to Serial
void printDirectory(File dir, int numTabs);

#endif // SDCARD_H
