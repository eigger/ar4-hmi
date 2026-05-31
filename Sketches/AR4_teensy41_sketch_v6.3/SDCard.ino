// SD card helpers: write, delete and list program files.
// (Part of the AR4 sketch - see AR4_config.h for shared declarations.)

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//SD CARD
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

void writeSD(String filename, String info) {
  SD.begin(BUILTIN_SDCARD);
  const char *fn = filename.c_str();
  File gcFile = SD.open(fn, FILE_WRITE);
  if (gcFile) {
    //Serial.print("Writing to test.txt...");
    gcFile.println(info);
    gcFile.close();
    //Serial.println("done.");
  } else {
    // if the file didn't open, print an error:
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
      // no more files
      Serial.println(filesSD);
      break;
    }
    if (strcmp(entry.name(), "System Volume Information") != 0) {
      filesSD += entry.name();
      filesSD += ",";
    }
    entry.close();
  }
}


