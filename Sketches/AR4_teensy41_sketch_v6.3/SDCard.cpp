/*  AR4 Robot Control Software - SD Card Implementation
    Copyright (c) 2024, Chris Annin
    All rights reserved.
*/

#include "SDCard.h"

//=============================================================================
// SD CARD OPERATIONS
//=============================================================================

void writeSD(String filename, String info) {
  SD.begin(BUILTIN_SDCARD);
  const char *fn = filename.c_str();
  File gcFile = SD.open(fn, FILE_WRITE);
  if (gcFile) {
    gcFile.println(info);
    gcFile.close();
  } else {
    Serial.println("EG");
  }
}

void deleteSD(String filename) {
  SD.begin(BUILTIN_SDCARD);
  const char *fn = filename.c_str();
  SD.remove(fn);
}

void printDirectory(File dir, int numTabs) {
  String filesSD;
  while (true) {
    File entry = dir.openNextFile();
    if (!entry) {
      Serial.println(filesSD);
      break;
    }
    if (entry.name() != "System Volume Information") {
      filesSD += entry.name();
      filesSD += ",";
    }
    entry.close();
  }
}
